// SPDX-License-Identifier: MIT
// standalone S3 bench; exclusive LCD_CAM, LEDC LS timer/channel 0.
// Waveshare ESP32-S3-Touch-AMOLED-1.8.pdf: leave TP11/TP12 unconnected.
#include <Arduino.h>
#include "driver/spi_master.h"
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

    int pins4[4]={18,38,39,40};spi_device_handle_t dev=nullptr;
    uint8_t prbs[64],*deep=nullptr;uint32_t seq[slots];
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
        for(int i=0;i<4;i++){
            tc.speed_mode=mode;tc.timer_num=ledc_timer_t(i);tc.duty_resolution=LEDC_TIMER_2_BIT;
            tc.freq_hz=1000000>>i;tc.clk_cfg=LEDC_USE_XTAL_CLK;
            if((e=ledc_timer_config(&tc)))return e;
            ledc_channel_config_t c{};c.gpio_num=pins4[i];c.speed_mode=mode;c.channel=ledc_channel_t(i);c.timer_sel=tc.timer_num;c.duty=2;
            if((e=ledc_channel_config(&c)))return e;
            if((e=gpio_set_direction(gpio_num_t(pins4[i]),GPIO_MODE_INPUT_OUTPUT)))return e;
            esp_rom_gpio_connect_out_signal(pins4[i],LEDC_LS_SIG_OUT0_IDX+i,false,false);
            route(CAM_DATA_IN0_IDX+i,pins4[i]);
        }
        spi_bus_config_t bus{};bus.mosi_io_num=41;bus.sclk_io_num=42;bus.miso_io_num=bus.quadwp_io_num=bus.quadhd_io_num=-1;
        if((e=spi_bus_initialize(SPI2_HOST,&bus,SPI_DMA_DISABLED)))return e;
        spi_device_interface_config_t dc{};dc.clock_speed_hz=1000000;dc.spics_io_num=-1;dc.queue_size=1;
        if((e=spi_bus_add_device(SPI2_HOST,&dc,&dev)))return e;
        for(int i=41;i<=42;i++){
            if((e=gpio_input_enable(gpio_num_t(i))))return e;
            route(CAM_DATA_IN0_IDX+i-37,i);
        }
        route(CAM_DATA_IN0_IDX+6,hi);route(CAM_DATA_IN0_IDX+7,lo);
        uint16_t l=0xace1;
        for(auto &v:prbs){v=l;for(int j=0;j<8;j++)l=(l>>1)^((l&1)?0xb400:0);}
        deep=(uint8_t*)ps_malloc(4194304);if(!deep)return ESP_ERR_NO_MEM;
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
        route(CAM_H_SYNC_IDX, hi);
        route(CAM_H_ENABLE_IDX, hi);
        route(CAM_V_SYNC_IDX, hi);
        return ESP_OK;
    }

    esp_err_t take(unsigned div,unsigned blocks,bool active){
        if(!active)for(int i=0;i<4;i++)ledc_stop(mode,ledc_channel_t(i),0);
        spi_transaction_t tx{};tx.length=512;tx.tx_buffer=prbs;
        for(unsigned i=0;i<slots;i++)seq[i]=i;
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
        b.cam_2byte_en = false;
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
        const int64_t deadline = esp_timer_get_time() + 800000;
        route(CAM_V_SYNC_IDX, lo);
        a.cam_update = 1;
        b.cam_start = 1;
        delayMicroseconds(2);
        const unsigned start = cycles();
        route(CAM_V_SYNC_IDX, hi);
        if(active)e=spi_device_polling_start(dev,&tx,portMAX_DELAY);
        unsigned n=0,gaps=0;
        while(!e && n<blocks && esp_timer_get_time()<deadline){
            observe();if(flags&0x1c)break;
            unsigned i=n%slots;volatile auto &d=ring[i];
            if(d.dw0.owner)continue;
            if(d.dw0.length!=block||!d.dw0.suc_eof||seq[i]!=n){gaps++;break;}
            if(blocks>goal){
                memcpy(deep+n*block,buf+i*block,block);seq[i]+=slots;
                d.dw0.length=0;d.dw0.suc_eof=0;asm volatile("memw":::"memory");d.dw0.owner=1;
            }
            n++;
        }
        const unsigned elapsed = cycles() - start;
        int spierr=e;
        b.cam_start = 0;
        a.cam_update = 1;
        e = gdma_stop(rx);
        observe();
        if (e) return e;
        e = gdma_reset(rx);
        if (e) return e;
        if(active&&!spierr)spierr=spi_device_polling_end(dev,portMAX_DELAY);
        Serial.printf("C %u %u %u %u %u %u %u %u %u %u %d\n",160/div,blocks,active,n,blocks-n,gaps,flags,ov1,ov3,elapsed,spierr);
        uint8_t *src=blocks==goal?buf:deep;
        for(unsigned i=0;i<n;i++){
            if(Serial.write(src+i*block,block)!=block)return ESP_FAIL;
            if(i%32==31)delay(1);
        }
        Serial.flush();return ESP_OK;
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
        if(dev){spi_bus_remove_device(dev);spi_bus_free(SPI2_HOST);}
        for(int i=0;i<4;i++){ledc_stop(mode,ledc_channel_t(i),0);gpio_reset_pin(gpio_num_t(pins4[i]));}
        free(deep);heap_caps_free(buf);heap_caps_free(ring);
    }
};
}
void cam(){
 Serial.printf("RAM %d %u\n",psramFound(),unsigned(ESP.getPsramSize()));
 Bench b;int e=b.setup();if(e){Serial.printf("ERR setup %d\n",e);return;}
 for(int blocks:{32,256,1024,2048,0})for(int div:{16,8,4,2}){
    if(!cool())return;
    if((e=b.take(div,blocks?blocks:32,blocks!=0))){Serial.printf("ERR take %d\n",e);return;}
 }
}
