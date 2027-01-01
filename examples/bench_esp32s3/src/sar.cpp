// SPDX-License-Identifier: MIT
// Waveshare ESP32-S3-Touch-AMOLED-1.8.pdf: GPIO8 -> U9 ES8311
// I2S_DSDIN (codec input, NOT GPIO10/ASDOUT). Audio must be idle, no
// external load. Drive and sample the same RTC pad; no digital mux swap.
#include <Arduino.h>
#include "esp_adc/adc_continuous.h"
#include "driver/rtc_io.h"
#include "hal/rtc_io_ll.h"
#include "soc/apb_saradc_struct.h"
#include "soc/adc_channel.h"
#include "esp_heap_caps.h"

extern bool cool();
namespace {
constexpr gpio_num_t pad = GPIO_NUM_8;
static_assert(ADC1_CHANNEL_7_GPIO_NUM == pad);
using Word = adc_digi_output_data_t;
constexpr unsigned frame = 512, frames = 16, n = frame * frames;
static_assert(sizeof(Word) == 4);
struct Point { unsigned hz, divNum, a, b, target; };
// APB / (1 + NUM + B/A) / (2 * target). Below target=30 the
// conversion may not finish in time. Never infer throughput from target.
constexpr Point sweep[] = {
    {83333,15,0,1,30}, {250000,3,0,1,40}, {500000,1,0,1,40},
    {1000000,1,0,1,20}, {1500000,1,3,2,10}, {2000000,1,0,1,10},
    {3000000,1,3,2,5}
};
static inline __attribute__((always_inline)) uint32_t ticks() {
    uint32_t t;
    asm volatile("rsr.ccount %0" : "=a"(t) :: "memory");
    return t;
}
// The GDMA interrupt is allocated on the calling (pinned Arduino) core.
// Ignore the first, possibly mixed-clock, frame. Copy from EOF, not the
// task ring, so task scheduling and read timeouts cannot pace the samples.
struct Capture {
    Word *data;
    volatile unsigned count, edges, bad;
    volatile uint32_t stamp[frames+1], changes[frames+1];
};
static DRAM_ATTR Capture cap;
bool IRAM_ATTR eofFrame(adc_continuous_handle_t, const adc_continuous_evt_data_t *e, void *) {
    unsigned i = cap.count;
    if (i > frames) return false;
    cap.stamp[i] = ticks();
    cap.changes[i] = cap.edges;
    if (e->size != frame * sizeof(Word)) { cap.bad = 1; return false; }
    if (i) memcpy(cap.data + (i-1)*frame, e->conv_frame_buffer, e->size);
    cap.count = i + 1;
    return false;
}

void stats(const Point &p, unsigned cpu, unsigned half, unsigned clk, unsigned ctrl2) {
    unsigned hist[9] = {}, run = 0, longest = 0, repeats = 0, bad = 0;
    unsigned lo = 4095, hi = 0, edges = 0, high = 0, prev = 0;
    double sum = 0;
    for (unsigned i=0; i<n; ++i) {
        auto w = cap.data[i].type2;
        bad += (w.unit != ADC_UNIT_1 || w.channel != ADC_CHANNEL_7);
        unsigned v = w.data;
        sum += v;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
        high += v >= 2048;
        if (i && (v>=2048) != (prev>=2048)) ++edges;
        if (i && v == prev) ++repeats;
        else if (run) { ++hist[run<9 ? run-1 : 8]; run=0; }
        ++run;
        if (run > longest) longest = run;
        prev = v;
    }
    ++hist[run<9 ? run-1 : 8];
    double mean = sum/n, ac[9] = {};
    for (unsigned i=0; i<n; ++i) {
        double x = cap.data[i].type2.data - mean;
        for (unsigned k=0; k<=8 && k<=i; ++k)
            ac[k] += x * (cap.data[i-k].type2.data - mean);
    }
    unsigned dt = cap.stamp[frames]-cap.stamp[0];
    unsigned driven = cap.changes[frames]-cap.changes[0];
    // Edge parity is evidence of response, not proof that every DMA word
    // is fresh. Fold the measured sample stream at the independent CPU tone:
    // absolute signed square-wave agreement, optimized over unknown phase.
    double lock = 0;
    for (unsigned j=0; j<32; ++j) {
        int score = 0;
        double phase = j/32.0, step = double(dt)/(2.0*half*n);
        for (unsigned i=0; i<n; ++i) {
            score += ((cap.data[i].type2.data >= 2048) == (phase < .5)) ? 1 : -1;
            phase += step;
            phase -= (unsigned)phase;
        }
        if (score > lock) lock = score;
    }
    Serial.printf("{\"test\":\"sar\",\"target_hz\":%u,\"gpio\":8,\"n\":%u,\"cpu_hz\":%u,\"ccount\":%u,"
                  "\"dma_hz\":%.2f,\"clkm\":%u,\"ctrl2\":%u,\"bad_tags\":%u,\"min\":%u,\"max\":%u,\"mean\":%.3f,",
                  p.hz,n,cpu,dt,dt ? double(cpu)*n/dt : 0,clk,ctrl2,bad,lo,hi,mean);
    Serial.printf("\"half_cycles\":%u,\"drive_edges\":%u,\"adc_edges\":%u,\"high_n\":%u,\"tone_lock\":%.5f,"
                  "\"repeat_fraction\":%.6f,\"max_run\":%u,\"runs_1_to_9plus\":[",
                  half,driven,edges,high,lock/n,double(repeats)/(n-1),longest);
    for (unsigned i=0;i<9;++i) Serial.printf("%s%u",i?",":"",hist[i]);
    Serial.printf("],\"ac_lag1_8\":[");
    for (unsigned k=1;k<=8;++k) {
        if (ac[0]) Serial.printf("%s%.6f",k>1?",":"",ac[k]/ac[0]);
        else Serial.printf("%snull",k>1?",":"");
    }
    Serial.printf("],\"eof_cycles\":[");
    for (unsigned i=1;i<=frames;++i) Serial.printf("%s%u",i>1?",":"",unsigned(cap.stamp[i]-cap.stamp[i-1]));
    Serial.printf("]}\n");
}

bool point(const Point &p) {
    adc_continuous_handle_t h = nullptr;
    adc_continuous_handle_cfg_t hc = {};
    hc.conv_frame_size = frame*sizeof(Word);
    hc.max_store_buf_size = 20*hc.conv_frame_size;
    adc_digi_pattern_config_t pat = {};
    pat.atten = ADC_ATTEN_DB_12;
    pat.channel = ADC_CHANNEL_7;
    pat.unit = ADC_UNIT_1;
    pat.bit_width = 12;
    adc_continuous_config_t cfg = {};
    cfg.pattern_num = 1;
    cfg.adc_pattern = &pat;
    cfg.sample_freq_hz = 83333;
    cfg.conv_mode = ADC_CONV_SINGLE_UNIT_1;
    cfg.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
    adc_continuous_evt_cbs_t cb = {};
    cb.on_conv_done = eofFrame;
    cap.count=0; cap.bad=0; cap.edges=0;
    cap.data = static_cast<Word*>(heap_caps_malloc(n*sizeof(Word), MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
    esp_err_t err = cap.data ? adc_continuous_new_handle(&hc,&h) : ESP_ERR_NO_MEM;
    bool configured = !err;
    if (!err) err = adc_continuous_config(h,&cfg);
    if (!err) err = adc_continuous_register_event_callbacks(h,&cb,nullptr);
    if (!err) err = adc_continuous_start(h);
    bool started = !err;
    if (!err) err = rtc_gpio_init(pad);
    if (!err) err = rtc_gpio_set_level(pad,0);
    if (!err) err = rtc_gpio_set_direction(pad,RTC_GPIO_MODE_OUTPUT_ONLY);
    unsigned cpu = getCpuFrequencyMhz()*1000000U;
    unsigned half = (uint64_t(cpu)*27 + 5*p.hz)/(10*p.hz); // 5.4 nominal samples/period
    unsigned clk = 0, ctrl2 = 0;
    if (!err) {
        auto &r = APB_SARADC;
        r.ctrl2.timer_en = 0;
        unsigned saved = r.apb_adc_clkm_conf.val, target = r.ctrl2.timer_target;
        r.apb_adc_clkm_conf.val = (saved & ~0xfffffU) | p.divNum | (p.b<<8) | (p.a<<14);
        r.ctrl2.timer_target = p.target;
        r.ctrl2.timer_en = 1;
        clk = r.apb_adc_clkm_conf.val;
        ctrl2 = r.ctrl2.val;
        uint32_t start = ticks(), next = start + half;
        unsigned level = 0;
        while (cap.count <= frames && !cap.bad) {
            uint32_t now = ticks();
            if (now-start >= cpu/3) { err = ESP_ERR_TIMEOUT; break; }
            if (int32_t(now-next) >= 0) {
                // Skip missed half periods rather than replay edges after ISR latency.
                unsigned periods = 1 + (now-next)/half;
                next += periods*half;
                if (periods & 1) {
                    level ^= 1;
                    rtcio_ll_set_level(8,level);
                    cap.edges = cap.edges + 1;
                }
            }
        }
        r.ctrl2.timer_en = 0;
        r.apb_adc_clkm_conf.val = saved;
        r.ctrl2.timer_target = target;
        if (cap.bad) err = ESP_ERR_INVALID_SIZE;
    }
    esp_err_t stop = started ? adc_continuous_stop(h) : ESP_OK;
    esp_err_t release = configured ? adc_continuous_deinit(h) : ESP_OK;
    esp_err_t off = ESP_OK, mux = ESP_OK;
    if (configured) {
        off = rtc_gpio_set_direction(pad,RTC_GPIO_MODE_DISABLED);
        mux = rtc_gpio_deinit(pad);
    }
    if (err || stop || release || off || mux)
        Serial.printf("{\"test\":\"sar\",\"target_hz\":%u,\"err\":%d,\"stop\":%d,\"deinit\":%d,\"off\":%d,\"mux\":%d,\"eofs\":%u}\n",
                      p.hz,err,stop,release,off,mux,unsigned(cap.count));
    else stats(p,cpu,half,clk,ctrl2);
    if (!release) heap_caps_free(cap.data);
    return !stop && !release && !off && !mux;
}
} // namespace

void sar() {
    for (const auto &p : sweep) {
        if (!cool()) return;
        if (!point(p)) return;
    }
}
