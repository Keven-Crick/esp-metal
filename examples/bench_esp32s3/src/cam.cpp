// SPDX-License-Identifier: MIT
// standalone S3 bench; exclusive LCD_CAM, LEDC LS timer/channel 0.
// Waveshare ESP32-S3-Touch-AMOLED-1.8.pdf: leave TP11/TP12 unconnected.
#include <Arduino.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_heap_caps.h"
#include "esp_private/gdma.h"
#include "esp_private/periph_ctrl.h"
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "hal/dma_types.h"
#include "soc/gdma_struct.h"
#include "soc/gpio_sig_map.h"
#include "soc/lcd_cam_struct.h"

extern bool cool();
namespace {
constexpr gpio_num_t clkPin = GPIO_NUM_17, dataPin = GPIO_NUM_18;
constexpr unsigned block = 2048, goal = 32, slots = goal + 8;
constexpr int lo = GPIO_MATRIX_CONST_ZERO_INPUT, hi = GPIO_MATRIX_CONST_ONE_INPUT;
constexpr auto mode = LEDC_LOW_SPEED_MODE;
constexpr auto timer = LEDC_TIMER_0;
constexpr auto channel = LEDC_CHANNEL_0;
inline unsigned cycles() {
    unsigned c;
    asm volatile("rsr.ccount %0" : "=a"(c) :: "memory");
    return c;
}
void route(int signal, int source) {
    esp_rom_gpio_connect_in_signal(source, signal, false);
}
struct Bench {
    gdma_channel_handle_t rx = nullptr;
    dma_descriptor_t *ring = nullptr;
    uint8_t *buf = nullptr;
    int id = -1;
    bool connected = false, clocked = false, timed = false, led = false;
    ledc_timer_config_t tc{};

    esp_err_t setup() {
        constexpr unsigned caps = MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
        ring = static_cast<dma_descriptor_t *>(heap_caps_calloc(slots, sizeof(*ring), caps));
        buf = static_cast<uint8_t *>(heap_caps_malloc(slots * block, caps));
        if (!ring || !buf) return ESP_ERR_NO_MEM;
        gdma_channel_alloc_config_t cfg{};
        cfg.direction = GDMA_CHANNEL_DIRECTION_RX;
        esp_err_t e = gdma_new_ahb_channel(&cfg, &rx);
        if (e) return e;
        e = gdma_connect(rx, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_CAM, 0));
        if (e) return e;
        connected = true;
        int group;
        e = gdma_get_group_channel_id(rx, &group, &id);
        if (e) return e;
        gdma_strategy_config_t strategy{};
        strategy.owner_check = true; // no overwrites even if preempted during capture
        e = gdma_apply_strategy(rx, &strategy);
        if (e) return e;
        tc.speed_mode = mode;
        tc.timer_num = timer;
        tc.duty_resolution = LEDC_TIMER_2_BIT;
        tc.freq_hz = 1000000;
        tc.clk_cfg = LEDC_USE_XTAL_CLK;
        e = ledc_timer_config(&tc);
        if (e) return e;
        timed = true;
        ledc_channel_config_t cc{};
        cc.gpio_num = dataPin;
        cc.speed_mode = mode;
        cc.channel = channel;
        cc.timer_sel = timer;
        cc.duty = 2;
        e = ledc_channel_config(&cc);
        if (e) return e;
        led = true;
        e = gpio_set_direction(dataPin, GPIO_MODE_INPUT_OUTPUT);
        esp_rom_gpio_connect_out_signal(dataPin, LEDC_LS_SIG_OUT0_IDX, false, false);
        if (e) return e;
        periph_module_enable(PERIPH_LCD_CAM_MODULE);
        clocked = true;
        gpio_config_t pins{};
        pins.pin_bit_mask = 1ULL << clkPin;
        pins.mode = GPIO_MODE_INPUT_OUTPUT;
        e = gpio_config(&pins);
        if (e) return e;
        e = gpio_set_drive_capability(clkPin, GPIO_DRIVE_CAP_3);
        if (e) return e;
        esp_rom_gpio_connect_out_signal(clkPin, CAM_CLK_IDX, false, false);
        route(CAM_PCLK_IDX, clkPin);
        route(CAM_DATA_IN0_IDX, dataPin);
        for (int i = 1; i < 16; ++i) route(CAM_DATA_IN0_IDX + i, lo);
        route(CAM_H_SYNC_IDX, hi);
        route(CAM_H_ENABLE_IDX, hi);
        route(CAM_V_SYNC_IDX, hi);
        return ESP_OK;
    }

    esp_err_t take(unsigned div, unsigned stride, bool active) {
        if (!active) {
            esp_err_t e = ledc_stop(mode, channel, 0);
            if (e) return e;
            e = gpio_set_level(dataPin, 0);
            if (e) return e;
            esp_rom_gpio_connect_out_signal(dataPin, SIG_GPIO_OUT_IDX, false, false);
        }
        memset(buf, 0xa5, block * slots);
        for (unsigned i = 0; i < slots; ++i) {
            ring[i] = {};
            ring[i].buffer = buf + block * i;
            ring[i].next = ring + (i + 1) % slots;
            ring[i].dw0.size = block;
            ring[i].dw0.owner = 1;
        }
        auto &a = LCD_CAM.cam_ctrl;
        auto &b = LCD_CAM.cam_ctrl1;
        b.val = 0;
        a.val = 0;
        a.cam_clkm_div_num = div;
        a.cam_clk_sel = 3; // PLL_F160M
        LCD_CAM.cam_rgb_yuv.val = 0;
        b.cam_rec_data_bytelen = block - 1;
        b.cam_2byte_en = stride == 2;
        a.cam_update = 1;
        delayMicroseconds(2);
        b.cam_reset = 1;
        b.cam_reset = 0;
        b.cam_afifo_reset = 1;
        b.cam_afifo_reset = 0;
        auto &in = GDMA.channel[id].in;
        esp_err_t e = gdma_reset(rx);
        if (e) return e;
        in.conf0.indscr_burst_en = 1;
        in.conf0.in_data_burst_en = 1;
        in.int_clr.val = 0x3ff;
        e = gdma_start(rx, reinterpret_cast<intptr_t>(ring));
        if (e) return e;
        volatile dma_descriptor_t *done = ring + goal - 1;
        unsigned flags = 0, ov1 = 0, ov3 = 0;
        auto observe = [&]() {
            const unsigned raw = in.int_raw.val;
            flags |= raw;
            if (raw & (1U << 6)) ++ov1;
            if (raw & (1U << 8)) ++ov3;
            if (raw) in.int_clr.val = raw;
        };
        const int64_t deadline = esp_timer_get_time() + 15000;
        route(CAM_V_SYNC_IDX, lo);
        a.cam_update = 1;
        b.cam_start = 1;
        delayMicroseconds(2);
        const unsigned start = cycles();
        route(CAM_V_SYNC_IDX, hi);
        while (done->dw0.owner && esp_timer_get_time() < deadline) {
            observe();
            if (flags & 0x1c) break; // error EOF, descriptor error or empty
        }
        const unsigned elapsed = cycles() - start;
        const bool reached = !done->dw0.owner;
        b.cam_start = 0;
        a.cam_update = 1;
        e = gdma_stop(rx);
        observe();
        if (e) return e;
        e = gdma_reset(rx);
        if (e) return e;
        // Score only the first 64 KiB. Guard slots absorb stop latency.
        unsigned bytes = 0, edges = 0, ones = 0, bad = 0, eof = 0, prev = 0, total = 0;
        volatile dma_descriptor_t *d = ring;
        for (unsigned i = 0; i < slots && !d[i].dw0.owner; ++i) {
            const unsigned n = d[i].dw0.length;
            if (n > block) return ESP_ERR_INVALID_SIZE;
            total += n;
            if (i >= goal) continue;
            eof += d[i].dw0.suc_eof;
            const uint8_t *p = buf + block * i;
            for (unsigned j = 0; j + stride <= n; j += stride) {
                unsigned bit = p[j] & 1;
                if (bytes || j) edges += bit != prev;
                prev = bit;
                ones += bit;
                bad += (p[j] > 1 || (stride == 2 && p[j+1] != 0));
            }
            bytes += n;
        }
        Serial.printf("{\"test\":\"cam\",\"bits\":%u,\"pll_div\":%u,\"pclk_hz\":%u,\"ledc_hz\":%u,"
                      "\"expected_bytes\":%u,\"actual_bytes\":%u,\"dma_bytes_incl_guard\":%u,"
                      "\"ccount\":%u,\"cpu_mhz\":%u,\"reached\":%u,\"eof\":%u,\"ovf_l1\":%u,"
                      "\"ovf_l3\":%u,\"gdma_raw_or\":%u,\"edges\":%u,\"expected_edges\":%u,"
                      "\"ones\":%u,\"bad_lanes\":%u}\n",
                      stride*8, div, 160000000U/div, active ? 1000000U : 0U,
                      goal*block, bytes, total, elapsed, unsigned(getCpuFrequencyMhz()),
                      unsigned(reached), eof, ov1, ov3, flags, edges,
                      active ? (goal*block/stride*div + 40)/80 : 0U, ones, bad);
        return ESP_OK;
    }

    ~Bench() {
        if (clocked) {
            LCD_CAM.cam_ctrl1.val = 0;
            LCD_CAM.cam_ctrl.val = 0;
            for (int sig = CAM_DATA_IN0_IDX; sig <= CAM_V_SYNC_IDX; ++sig) route(sig, lo);
            gpio_reset_pin(clkPin);
            periph_module_disable(PERIPH_LCD_CAM_MODULE);
        }
        if (connected) {
            gdma_reset(rx);
            gdma_disconnect(rx);
        }
        if (rx) gdma_del_channel(rx);
        if (led) ledc_stop(mode, channel, 0);
        if (timed) {
            gpio_reset_pin(dataPin);
            ledc_timer_pause(mode, timer);
            tc.deconfigure = true;
            ledc_timer_config(&tc);
        }
        heap_caps_free(buf);
        heap_caps_free(ring);
    }
};
}

void cam() {
    constexpr unsigned divs[] = {16, 8, 6, 4, 2};
    for (unsigned stride = 1; stride <= 2; ++stride) {
        for (unsigned div : divs) {
            for (int active = 1; active >= 0; --active) {
                if (!cool()) return;
                Bench bench;
                esp_err_t e = bench.setup();
                if (!e) e = bench.take(div, stride, active != 0);
                if (e) {
                    Serial.printf("{\"test\":\"cam\",\"bits\":%u,\"pll_div\":%u,\"active\":%d,\"error\":%d}\n",
                                  stride*8, div, active, int(e));
                    return;
                }
            }
        }
    }
}
