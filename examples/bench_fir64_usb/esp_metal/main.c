/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The benchmark with esp-metal. Filter, second core and USB are the drivers of this repository, and this file only connects them. README.md one folder up says how to
 * run it.
 *
 * Core 1 makes the frames, core 0 sends them. One letter from the PC starts a test: D measures the filter alone, C sends filtered samples for 60.5 s, and U the samples
 * without the filter. Small letters take 5.5 s. With -DBENCH_OTG=75u it goes over the other USB controller, for 75 s at most, and Q gives the port back. */
#include "ebm.h"
#include "cpu1_rt.h"
#include "pie_kernels.h"
#include "usb_packets.h"
#include "workload.h"
#if defined(BENCH_OTG)
#include "dwc2_otg_s3.h"
#define USB     "otg"
#define PIECE   512u
#else
#define USB     "serial"
#define PIECE   EBM_USB_PACKET
#endif
#define PROGRAM "FIR64 esp-metal " USB " "

#define SLOTS 16u /* frames between the cores */

static bench_frame_t slot[SLOTS], report;
/* What a core filters with. Each core has its own, in another 64 KB block of memory, because in the same one they would wait for each other. Core 0 has it here among the
 * variables, and core 1 on its stack. */
typedef struct {
    i16 x[BENCH_PAST + BENCH_N] __attribute__((aligned(16))), y[BENCH_N] __attribute__((aligned(16)));
    u8 table[EBM_PIE_FIR_TABLE(64u)] __attribute__((aligned(16)));
} part_t;
static part_t part0, *part1;
static volatile u32 job, stop, made, sent; /* job: what core 1 has to do. It sets it back to 0 when that is done */
static volatile u32 ready, go, done;
static struct { u64 input, filter, seal, idle; u32 filter_max; } cost; /* of core 1, in CPU cycles */

static u32 thousand(u64 cycles_) { return (u32)(cycles_ >> 10); } /* 1,024 cycles */

/* The result needs the 63 samples before it. */
static void filter(part_t *p, i16 *y) { ebm_pie_fir_run(p->table, p->x + BENCH_PAST - 63u, y, BENCH_N); }

/* ---- Core 1 ---- */

static void produce(u32 test)
{
    for (u32 k = 0u; !stop; ++k) {
        const u32 t0 = cycles();
        while (k - sent >= SLOTS) if (stop) return;
        bench_frame_t *f = &slot[k % SLOTS];
        const u32 t1 = cycles();
        if (test == 'C') bench_input_with_past(part1->x, k); else bench_input(f->data, k * BENCH_N, BENCH_N);
        const u32 t2 = cycles();
        if (test == 'C') filter(part1, f->data);
        const u32 t3 = cycles();
        bench_seal(f, k, BENCH_SAMPLES, t1);
        const u32 t4 = cycles();
        ebm_memw();
        made = k + 1u;
        cost.idle += t1 - t0;
        cost.input += t2 - t1;
        cost.filter += t3 - t2;
        cost.seal += t4 - t3;
        if (t3 - t2 > cost.filter_max) cost.filter_max = t3 - t2;
    }
}

/* D on both cores: core 0 has the even frames, this core the odd ones. */
static void second_half(void)
{
    for (u32 r = 1u; r <= BENCH_ALONE / 2u; ++r) {
        bench_input_with_past(part1->x, 2u * r - 1u);
        ebm_memw();
        ready = r;
        while (go != r) {}
        filter(part1, part1->y);
        ebm_memw();
        done = r;
    }
}

static void core1(void)
{
    part_t mine; /* 5.5 of the 8 KB. This function never returns, so core 0 can read the results there */
    part1 = &mine;
    ebm_pie_dsp_enable();
    ebm_pie_fir_prepare(mine.table, bench_taps, 64u);
    for (;;) {
        while (!job) delay_us(1u); /* not without a pause: each look would hold up core 0, which has its data in the same block */
        if (job == 'D') second_half(); else produce(job);
        ebm_memw();
        job = 0u;
    }
}

/* ---- Core 0 ---- */

static struct { u64 idle, starved, all; u32 gap_min, gap_max, ms, rest; } sender;

static void clear(void *p, u32 n) { for (u8 *b = p; n; --n) *b++ = 0u; }

/* Waits until USB has room for a piece, and counts that as idle. Returns 0 if the PC is gone. */
static int room(void)
{
    const u32 t0 = cycles();
#if defined(BENCH_OTG)
    for (u32 t = t0, before = ebm_otg_room();;) {
        if (!ebm_otg_poll()) return 0;
        const u32 now = ebm_otg_room(), end = cycles();
        if (now == before) sender.idle += end - t; /* the PC has taken nothing: this whole round was only a look */
        if (now >= PIECE) return 1;
        if (end - t0 > 3000000u * CPU_MHZ) return 0;
        before = now;
        t = end;
    }
#else
    while (!can_print()) if (cycles() - t0 > 3000000u * CPU_MHZ) return 0;
    sender.idle += cycles() - t0;
    return 1;
#endif
}

/* Packets do not end with a frame. Only the last one of a stream is allowed to be short. */
static int push(const bench_frame_t *f, int end)
{
    static u32 open; /* bytes in the packet that is being filled */
    const u8 *p = (const u8 *)f;
    for (u32 n = BENCH_BYTES; n;) {
        u32 m = PIECE - open;
        if (m > n) m = n;
        if (!open && !room()) return 0;
        if (!ebm_usb_write(p, m, end && m == n)) return 0;
        p += m;
        n -= m;
        open = end && !n ? 0u : (open + m) % PIECE;
    }
    return 1;
}

static void look_after_usb(void)
{
#if defined(BENCH_OTG)
    (void)ebm_otg_poll();
#endif
}

static void stream(u32 test, u32 duration)
{
    int ok = 1;
    clear(&cost, sizeof cost);
    clear(&sender, sizeof sender);
    sender.gap_min = ~0u;
    made = sent = stop = 0u;
    ebm_memw();
    u32 before = cycles(), k = 0u;
    job = test;
    for (;; ++k) {
        const u32 t0 = cycles();
        while (made == k && job) look_after_usb();
        sender.starved += cycles() - t0;
        if (made == k) break; /* core 1 has stopped, and all is sent */
        if (ok) ok = push(&slot[k % SLOTS], 0);
        ebm_memw();
        sent = k + 1u;
        const u32 now = cycles(), gap = now - before;
        before = now;
        sender.all += gap;
        for (sender.rest += gap; sender.rest >= 1000u * CPU_MHZ; sender.rest -= 1000u * CPU_MHZ) ++sender.ms;
        if (k > SLOTS) { /* the first frames fill the queues */
            if (gap > sender.gap_max) sender.gap_max = gap;
            if (gap < sender.gap_min) sender.gap_min = gap;
        }
        if (sender.ms >= duration || !ok) stop = 1u;
    }
    if (!ok) return;
    bench_text_t t = bench_report(&report, PROGRAM);
    bench_say(&t, "program", "esp-metal");
    bench_say(&t, "usb", USB);
    bench_say(&t, "test", test == 'C' ? "C" : "U");
    bench_tell(&t, "frames", k);
    bench_tell(&t, "ms", sender.ms);
    bench_tell(&t, "k_all", thousand(sender.all));
    bench_tell(&t, "k_input", thousand(cost.input));
    bench_tell(&t, "k_filter", thousand(cost.filter));
    bench_tell(&t, "k_seal", thousand(cost.seal));
    bench_tell(&t, "k_idle_filter_core", thousand(cost.idle));
    bench_tell(&t, "k_idle_usb_core", thousand(sender.idle + sender.starved));
    bench_tell(&t, "filter_max", cost.filter_max);
    bench_tell(&t, "gap_min", sender.gap_min);
    bench_tell(&t, "gap_max", sender.gap_max);
    bench_seal(&report, k, BENCH_REPORT, cycles());
    (void)push(&report, 1);
}

/* The filter without USB: 2,000 frames on this core, then the same on both at once. Both checksums have to be the same, and the PC knows them. */
static void alone(void)
{
    u32 input = 0u, one = 0u, low = ~0u, high = 0u, seal = 0u, crc1 = 0u, both = 0u, crc2 = 0u;
    for (u32 k = 0u; k < BENCH_ALONE; ++k) {
        const u32 t0 = cycles();
        bench_input_with_past(part0.x, k);
        const u32 t1 = cycles();
        filter(&part0, part0.y);
        const u32 t2 = cycles(), took = t2 - t1;
        crc1 = bench_crc(crc1, part0.y, sizeof part0.y);
        seal += cycles() - t2;
        input += t1 - t0;
        one += took;
        if (took < low) low = took;
        if (took > high) high = took;
        look_after_usb();
    }
    ready = go = done = 0u;
    ebm_memw();
    job = 'D';
    for (u32 r = 1u; r <= BENCH_ALONE / 2u; ++r) {
        bench_input_with_past(part0.x, 2u * r - 2u);
        while (ready != r) {}
        const u32 t = cycles();
        go = r;
        filter(&part0, part0.y);
        while (done != r) {}
        both += cycles() - t;
        crc2 = bench_crc(bench_crc(crc2, part0.y, sizeof part0.y), part1->y, sizeof part1->y);
        look_after_usb();
    }
    while (job) {}
    bench_text_t t = bench_report(&report, PROGRAM);
    bench_say(&t, "program", "esp-metal");
    bench_say(&t, "test", "D");
    bench_tell(&t, "frames", BENCH_ALONE);
    bench_tell(&t, "input", input);
    bench_tell(&t, "seal", seal);
    bench_tell(&t, "esp-metal_one_core", one);
    bench_tell(&t, "esp-metal_min", low);
    bench_tell(&t, "esp-metal_max", high);
    bench_tell(&t, "esp-metal_both_cores", both);
    bench_tell(&t, "esp-metal_crc_one", crc1);
    bench_tell(&t, "esp-metal_crc_both", crc2);
    bench_seal(&report, 0u, BENCH_REPORT, cycles());
    (void)push(&report, 1);
}

static void obey(u32 letter)
{
    const u32 test = letter & ~32u;
    if (test == 'D') alone();
    if (test == 'C' || test == 'U') stream(test, letter & 32u ? BENCH_SHORT : BENCH_MS);
}

int main(void)
{
    ebm_pie_dsp_enable();
    bench_crc_init();
    ebm_pie_fir_prepare(part0.table, bench_taps, 64u);
    const int two = ebm_cpu1_start(core1);
#if defined(BENCH_OTG)
    delay_us(2000000u); /* esptool still has the port open when it starts this program */
    if (two && ebm_otg_open(BENCH_OTG)) {
        while (ebm_otg_poll()) {
            const u32 letter = ebm_otg_command();
            if (letter == 'Q') break;
            if (letter) {
                ebm_otg_begin();
                obey(letter);
            }
        }
        ebm_otg_close();
    }
#endif
    for (u32 shown = cycles() - 500000u * CPU_MHZ;;) {
#if !defined(BENCH_OTG)
        u8 letter;
        if (two && try_get(&letter)) {
            flush();
            obey(letter);
            shown = cycles();
        }
#endif
        if (cycles() - shown > 500000u * CPU_MHZ && can_print()) {
#if defined(BENCH_OTG)
            text(PROGRAM "failed to start\n");
#else
            text(two ? PROGRAM "ready\n" : PROGRAM "failed to start\n");
#endif
            shown = cycles();
        }
    }
}
