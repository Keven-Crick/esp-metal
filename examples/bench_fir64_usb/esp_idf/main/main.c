/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The benchmark with ESP-IDF and esp-dsp: the usual way, and as fast as we could make it. README.md two folders up says how to run it, and why it is done this way.
 *
 * One letter from the PC starts a test. D measures the filter alone, in two ways, each on one core and on both. The others send for 60.5 s:
 *   C  the usual way: one call of esp-dsp, and ESP-IDF's USB driver with a large buffer
 *   V  16 filters in turns, and the same driver with a transmit buffer of 61 bytes
 *   X  16 filters in turns, and an interrupt of our own in the driver's place
 *   U, W, Y  like C, V and X, but without the filter
 * Small letters take 5.5 s. A byte of 128 + n before V or W makes the small buffer n bytes long.
 *
 * With CONFIG_BENCH_OTG it goes over the other USB controller, with TinyUSB. Then there are only D, C and U, C takes the 16 filters, and Q gives the port back. */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_intr_alloc.h"
#include "esp_timer.h"
#include "soc/interrupts.h"
#include "dsps_fir.h"
#include "dsps_mem.h"
#include "workload.h"

#define SLOTS 16u /* frames between filter and USB, as many as in the other program */
#define MHZ   240u

static bench_frame_t *slot, *one, report; /* slot: the frames between filter and USB. ESP-IDF's driver has its own memory for them, so it only needs one */

static inline u32 cycle(void) { return esp_cpu_get_cycle_count(); }

#if CONFIG_BENCH_OTG
/* vTaskDelay() asks for the task switch with an interrupt. With assertions off it can return a few instructions before that arrives, so what comes next
 * would still run before the pause. This one goes by the clock. */
static void wait_ms(u32 ms)
{
    const int64_t end = esp_timer_get_time() + ms * 1000ll;
    while (esp_timer_get_time() < end) vTaskDelay(1);
}
#endif

/* ---- The filter, in two ways. Both only use esp-dsp. ---- */

/* esp-dsp adds 32,767 before the shift, and this benchmark wants 16,384. Both are only a number that is loaded once per sample. */
static void new_filter(fir_s16_t *f, i16 *taps, i16 *delay, i16 decimation)
{
    ESP_ERROR_CHECK(dsps_fird_init_s16(f, taps, delay, 64, decimation, 0, 0));
    f->rounding_val = 16384;
    f->rounding_buff[0] = 16384;
    f->rounding_buff[1] = 0;
}

/* 1. The plain call: one filter without decimation. It keeps the past by itself. */
typedef struct { fir_s16_t fir; i16 delay[64] __attribute__((aligned(16))); } plain_t;

static IRAM_ATTR void plain(plain_t *p, const i16 *x, i16 *y) { dsps_fird_s16(&p->fir, x, y, BENCH_N); }

/* To take a frame out of order, on the other core: put the 64 samples before it into the delay line. */
static IRAM_ATTR void plain_past(plain_t *p, const i16 *past)
{
    memcpy(p->delay, past, sizeof p->delay);
    p->fir.pos = 0;
}

/* What one core reads and writes while it filters. Each core has its own, in a 64 KB block of the internal SRAM that neither the other core nor the program uses.
 * Otherwise they have to wait for each other: with static arrays, which begin right behind the program, one core needed 88 instead of 63 cycles per sample. */
typedef struct {
    i16 taps[64] __attribute__((aligned(16)));
    i16 x[BENCH_PAST + BENCH_N] __attribute__((aligned(16)));
    i16 y[BENCH_N] __attribute__((aligned(16)));
    plain_t plain;
    fir_s16_t fir[8];
    i16 delay[8][64] __attribute__((aligned(16)));
} part_t;
static part_t *part[2];

/* 2. Sixteen filters that only calculate every 16th sample, each one sample later than the one before. Together they give all samples. In that case esp-dsp
 * loads whole vectors from aligned addresses, which is its fastest way. It needs the input aligned for each of them, so there is a copy for each of the seven
 * other alignments, and the results have to be put in order.
 *
 * This gives the samples 16 m + r of a frame, for r = from, from + 1 ... to - 1, and the same for r + 8. x points to the first sample of the frame, with the 64
 * before it. part[0] has the filters for r = 0 ... 3, part[1] those for 4 ... 7. */
static IRAM_ATTR void woven(const i16 *x, i16 *y, u32 from, u32 to)
{
    i16 copy[BENCH_N + 8u] __attribute__((aligned(16))), some[BENCH_N / 16u] __attribute__((aligned(16)));
    for (u32 r = from; r < to; ++r) {
        const i16 *in = x + r - 15;
        if ((uintptr_t)in & 15u) {
            dsps_memcpy_aes3(copy, in, sizeof copy);
            in = copy;
        }
        for (u32 half = 0u; half < 2u; ++half) {
            dsps_fird_s16(&part[r / 4u]->fir[r % 4u + 4u * half], in + 8u * half, some, BENCH_N / 16u);
            i16 *out = y + r + 8u * half;
            for (u32 k = 0u; k < BENCH_N / 16u; ++k, out += 16) *out = some[k];
        }
    }
}

static void new_filters(void)
{
    for (u32 c = 0u; c < 2u; ++c) {
        part_t *p = part[c];
        memcpy(p->taps, bench_taps, sizeof p->taps);
        dsps_16_array_rev(p->taps, 64); /* as esp-dsp asks. These taps are symmetric */
        new_filter(&p->plain.fir, p->taps, p->plain.delay, 1);
        for (u32 i = 0u; i < 8u; ++i) new_filter(&p->fir[i], p->taps, p->delay[i], 16);
    }
}

static void old_filters(void)
{
    for (u32 c = 0u; c < 2u; ++c) {
        dsps_fird_s16_aexx_free(&part[c]->plain.fir);
        for (u32 i = 0u; i < 8u; ++i) dsps_fird_s16_aexx_free(&part[c]->fir[i]);
    }
}

/* ---- Two tasks: app_main on core 0, and one on core 1 that filters and makes the frames ---- */

enum { DRIVER, DRIVER_SMALL, INTERRUPT }; /* how the frames get to USB. With the last two, they wait in slot[] */
typedef struct { char test; int how; u32 duration; } order_t;
static order_t job;
static volatile u32 jobs, finished; /* given to the worker so far, and done. It is also woken while it sends, so a wake-up alone is no order */
static TaskHandle_t boss, worker;

static void give(order_t order)
{
    job = order;
    ++jobs;
    xTaskNotifyGive(worker);
}

static void wait_for_worker(void) { while (finished != jobs) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)); }

/* ---- D: the filter without USB ---- */

enum { PLAIN, WOVEN };
static volatile u32 ready, go, done, way;

/* With the plain call, core 0 has the even frames and core 1 the odd ones. With the 16 filters, each core has half of them for every frame. */
static IRAM_ATTR void second_half(void)
{
    const u32 rounds = way == PLAIN ? BENCH_ALONE / 2u : BENCH_ALONE;
    for (u32 r = 1u; r <= rounds; ++r) {
        if (way == PLAIN) {
            bench_input_with_past(part[1]->x, 2u * r - 1u);
            plain_past(&part[1]->plain, part[1]->x);
        }
        __asm__ volatile ("memw");
        ready = r;
        while (go != r) {}
        if (way == PLAIN) plain(&part[1]->plain, part[1]->x + BENCH_PAST, part[1]->y); else woven(part[0]->x + BENCH_PAST, part[0]->y, 4u, 8u);
        __asm__ volatile ("memw");
        done = r;
    }
}

typedef struct { u32 one_core, min, max, crc_one, both_cores, crc_both, input, seal; } alone_t;

static IRAM_ATTR void one_core(alone_t *a)
{
    a->min = ~0u;
    new_filters();
    for (u32 k = 0u; k < BENCH_ALONE; ++k) {
        const u32 t0 = cycle();
        bench_input_with_past(part[0]->x, k);
        const u32 t1 = cycle();
        if (way == PLAIN) plain(&part[0]->plain, part[0]->x + BENCH_PAST, part[0]->y); else woven(part[0]->x + BENCH_PAST, part[0]->y, 0u, 8u);
        const u32 t2 = cycle(), took = t2 - t1;
        a->crc_one = bench_crc(a->crc_one, part[0]->y, sizeof part[0]->y);
        a->seal += cycle() - t2;
        a->input += t1 - t0;
        a->one_core += took;
        if (took < a->min) a->min = took;
        if (took > a->max) a->max = took;
    }
    old_filters();
}

static IRAM_ATTR void both_cores(alone_t *a)
{
    new_filters();
    ready = go = done = 0u;
    give((order_t){ .test = 'D' });
    const u32 rounds = way == PLAIN ? BENCH_ALONE / 2u : BENCH_ALONE;
    for (u32 r = 1u; r <= rounds; ++r) {
        bench_input_with_past(part[0]->x, way == PLAIN ? 2u * r - 2u : r - 1u);
        if (way == PLAIN) plain_past(&part[0]->plain, part[0]->x);
        while (ready != r) {}
        __asm__ volatile ("memw");
        const u32 t = cycle();
        go = r;
        if (way == PLAIN) plain(&part[0]->plain, part[0]->x + BENCH_PAST, part[0]->y); else woven(part[0]->x + BENCH_PAST, part[0]->y, 0u, 4u);
        while (done != r) {}
        a->both_cores += cycle() - t;
        a->crc_both = bench_crc(a->crc_both, part[0]->y, sizeof part[0]->y);
        if (way == PLAIN) a->crc_both = bench_crc(a->crc_both, part[1]->y, sizeof part[1]->y);
    }
    wait_for_worker();
    old_filters();
}

/* ---- What is left of the CPU: on each core, the task with the lowest priority adds up the time that it gets ---- */

static volatile u32 idle[2]; /* in units of 1,024 cycles */

static IRAM_ATTR void spare_time(void *core)
{
    u32 rest = 0u;
    for (u32 last = cycle();;) {
        const u32 t = cycle(), took = t - last;
        last = t;
        if (took < 64u) rest += took; /* a round takes about 15 cycles. If it took longer, something else was running */
        if (rest >= 1024u) {
            rest -= 1024u;
            ++idle[(u32)core];
        }
    }
}

/* ---- USB. These define PROGRAM, USB and OTG, and how a frame is sent ---- */

static u32 piece = 61u;           /* bytes of the small transmit buffer. Of 11 sizes from 40 to 63, 61 was the fastest on our PC */
static volatile u32 made, sent;   /* frames in slot[], counted by the side that makes them and the side that sends them */

#if CONFIG_BENCH_OTG
#include "usb_otg.h"
#else
#include "usb_serial.h"
#endif

/* ---- All tests but D ---- */

static IRAM_ATTR void produce(const order_t order)
{
    static u64 in, filter, seal, all;
    u32 high = 0u, gap_min = ~0u, gap_max = 0u, ms = 0u, rest = 0u, k = 0u;
    const int queue = order.how != DRIVER, usual = !queue && !OTG;
    in = filter = seal = all = 0u;
    const u32 idle0 = idle[0], idle1 = idle[1];
    u32 before = cycle();
    for (; ms < order.duration; ++k) {
        if (queue) while (k - sent >= SLOTS) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        bench_frame_t *f = queue ? &slot[k % SLOTS] : one;
        const u32 t1 = cycle();
        bench_input(order.test == 'C' ? part[1]->x + BENCH_PAST : f->data, k * BENCH_N, BENCH_N);
        const u32 t2 = cycle();
        if (order.test == 'C' && usual) {
            plain(&part[1]->plain, part[1]->x + BENCH_PAST, f->data);
        } else if (order.test == 'C') {
            woven(part[1]->x + BENCH_PAST, f->data, 0u, 8u);
            memcpy(part[1]->x, part[1]->x + BENCH_N, 2u * BENCH_PAST); /* the past of the next frame */
        }
        const u32 t3 = cycle();
        bench_seal(f, k, BENCH_SAMPLES, t1);
        const u32 t4 = cycle();
        if (queue) {
            made = k + 1u;
            more(order.how);
        } else if (!driver_send(f)) {
            break;
        }
        const u32 t5 = cycle(), gap = t5 - before;
        before = t5;
        in += t2 - t1;
        filter += t3 - t2;
        seal += t4 - t3;
        all += gap;
        if (t3 - t2 > high) high = t3 - t2;
        for (rest += gap; rest >= 1000u * MHZ; rest -= 1000u * MHZ) ++ms;
        if (k > SLOTS) { /* the first frames fill the queues */
            if (gap > gap_max) gap_max = gap;
            if (gap < gap_min) gap_min = gap;
        }
    }
    const u32 spare0 = idle[0] - idle0, spare1 = idle[1] - idle1;
    bench_text_t t = bench_report(&report, PROGRAM);
    bench_say(&t, "program", "esp-idf");
    bench_say(&t, "usb", order.how == INTERRUPT ? "own_interrupt" : order.how == DRIVER_SMALL ? "driver_small_buffer" : USB);
    bench_say(&t, "test", order.test == 'C' ? "C" : "U");
    if (order.test == 'C') bench_say(&t, "filter", usual ? "plain" : "woven");
    if (order.how == DRIVER_SMALL) bench_tell(&t, "buffer", piece);
    bench_tell(&t, "frames", k);
    bench_tell(&t, "ms", ms);
    bench_tell(&t, "k_all", (u32)(all >> 10));
    bench_tell(&t, "k_input", (u32)(in >> 10));
    bench_tell(&t, "k_filter", (u32)(filter >> 10));
    bench_tell(&t, "k_seal", (u32)(seal >> 10));
    bench_tell(&t, "k_idle_filter_core", spare1);
    bench_tell(&t, "k_idle_usb_core", spare0);
    bench_tell(&t, "filter_max", high);
    bench_tell(&t, "gap_min", gap_min);
    bench_tell(&t, "gap_max", gap_max);
    const u32 memory = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    bench_tell(&t, "heap_used", (u32)(heap_caps_get_total_size(memory) - heap_caps_get_free_size(memory)));
    bench_seal(&report, k, BENCH_REPORT, cycle());
    if (queue) {
        while (k - sent >= SLOTS) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        slot[k % SLOTS] = report;
        made = k + 1u;
        for (more(order.how); sent != made; more(order.how)) vTaskDelay(1);
    } else {
        driver_send(&report);
        driver_drain();
    }
}

static IRAM_ATTR void work(void *unused)
{
    (void)unused;
    for (u32 number = 1u;; ++number) {
        while (jobs != number) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (job.test == 'D') second_half(); else produce(job);
        finished = number;
        xTaskNotifyGive(boss);
    }
}

/* ---- Orders from the PC ---- */

static void stream(char test, int how, u32 duration)
{
    new_filters();
    memset(part[1]->x, 0, 2u * BENCH_PAST);
    if (how != DRIVER) {
        slot = heap_caps_aligned_calloc(16, SLOTS, sizeof *slot, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        made = sent = 0u;
        change_to(how);
    }
    give((order_t){ test, how, duration });
    if (how == DRIVER_SMALL) send_pieces();
    wait_for_worker();
    if (how != DRIVER) {
        change_to(DRIVER);
        heap_caps_free(slot);
    }
    old_filters();
}

static void alone(void)
{
    static const char *const names[2][6] = {
        { "plain_one_core", "plain_min", "plain_max", "plain_both_cores", "plain_crc_one", "plain_crc_both" },
        { "woven_one_core", "woven_min", "woven_max", "woven_both_cores", "woven_crc_one", "woven_crc_both" } };
    bench_text_t t = bench_report(&report, PROGRAM);
    bench_say(&t, "program", "esp-idf");
    bench_say(&t, "test", "D");
    bench_tell(&t, "frames", BENCH_ALONE);
    for (way = PLAIN; way <= WOVEN; ++way) {
        alone_t a = { 0 };
        one_core(&a);
        both_cores(&a);
        const u32 values[6] = { a.one_core, a.min, a.max, a.both_cores, a.crc_one, a.crc_both };
        for (u32 i = 0u; i < 6u; ++i) bench_tell(&t, names[way][i], values[i]);
        if (way == WOVEN) {
            bench_tell(&t, "input", a.input);
            bench_tell(&t, "seal", a.seal);
        }
    }
    bench_seal(&report, 0u, BENCH_REPORT, cycle());
    driver_send(&report);
    driver_drain();
}

static void obey(u8 letter)
{
    if (letter & 128u) {
        piece = letter & 63u;
        return;
    }
    const u32 duration = letter & 32u ? BENCH_SHORT : BENCH_MS;
    switch (letter & ~32u) {
    case 'D': alone(); break;
    case 'C': case 'U': stream((char)(letter & ~32u), DRIVER, duration); break;
#if !OTG
    case 'V': stream('C', DRIVER_SMALL, duration); break;
    case 'W': stream('U', DRIVER_SMALL, duration); break;
    case 'X': stream('C', INTERRUPT, duration); break;
    case 'Y': stream('U', INTERRUPT, duration); break;
#endif
    }
}

void app_main(void)
{
    bench_crc_init();
    for (u32 c = 0u; c < 2u; ++c) part[c] = heap_caps_aligned_calloc(65536, 1, sizeof *part[c], MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    one = heap_caps_aligned_calloc(16, 1, sizeof *one, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    boss = xTaskGetCurrentTaskHandle();
    vTaskPrioritySet(NULL, 20);
    xTaskCreatePinnedToCore(work, "work", 6144, NULL, 20, &worker, 1);
    for (u32 c = 0u; c < 2u; ++c) xTaskCreatePinnedToCore(spare_time, "spare time", 2048, (void *)c, 1, NULL, (BaseType_t)c);
    usb_serve(); /* calls obey() for each letter */
}
