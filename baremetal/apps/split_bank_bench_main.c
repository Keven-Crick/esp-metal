/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* What a code bank for each core is worth on the classic ESP32. Runs every job of split_bank_jobs.h on
 * one core, on two cores that share SRAM1, and on two cores with the second one's copy in SRAM0.
 * Result lines: job, setup, CPU cycles of the fastest and slowest of five runs, cycles that core 0 and
 * core 1 each needed for their half in the fastest run, and the speedup over one core. */
#include "cpu1_rt.h"
#include "smp_ipc.h"
#include "split_bank.h"
#include "split_bank_jobs.h"

#define RUNS 5u

typedef u32 (*job_fn)(u32 first, u32 last);

/* Every job once in each bank, from the same C function. Grouped by bank, because the assembler then pads
 * branch targets alike and both copies are the same instructions. */
#define SRAM1 __attribute__((noinline, noclone, no_icf, flatten))
#define COPY_OF(job, name, place) place static u32 name(u32 first, u32 last) { return job(first, last); }
COPY_OF(checksum_job, checksum_job_1, SRAM1)
COPY_OF(hash_job, hash_job_1, SRAM1)
COPY_OF(filter_job, filter_job_1, SRAM1)
COPY_OF(parse_job, parse_job_1, SRAM1)
COPY_OF(copy_job, copy_job_1, SRAM1)
COPY_OF(copy_apart_job, copy_apart_job_1, SRAM1)
COPY_OF(straight_job, straight_job_1, SRAM1)
COPY_OF(checksum_job, checksum_job_0, EBM_SRAM0)
COPY_OF(hash_job, hash_job_0, EBM_SRAM0)
COPY_OF(filter_job, filter_job_0, EBM_SRAM0)
COPY_OF(parse_job, parse_job_0, EBM_SRAM0)
COPY_OF(copy_job, copy_job_0, EBM_SRAM0)
COPY_OF(copy_apart_job, copy_apart_job_0, EBM_SRAM0)
COPY_OF(straight_job, straight_job_0, EBM_SRAM0)

/* Still SRAM1, but 16 KiB further on and so in its next 32 KiB bank. */
SRAM1 __attribute__((aligned(16384))) static u32 straight_next_bank(u32 first, u32 last)
{
    return straight_job(first, last);
}

/* The checksum job as drivers/smp_ipc.c has it, in C and in assembly. Both run from SRAM1. */
extern u32 ebm_smp_pic_entry(u32 block);
SRAM1 static u32 smp_c_job(u32 first, u32 last)
{
    u32 all = 0u;
    for (; first < last; ++first) all += ebm_smp_compute_block(first);
    return all;
}
SRAM1 static u32 smp_asm_job(u32 first, u32 last)
{
    u32 all = 0u;
    for (; first < last; ++first) all += ebm_smp_pic_entry(first);
    return all;
}

typedef struct {
    const char *name;
    u32 items, sum;
    job_fn sram1, sram0;
} job_t;

static const job_t jobs[] = {
    { "checksum", CHECKSUM_ITEMS, CHECKSUM_SUM, checksum_job_1, checksum_job_0 },
    { "hash", HASH_ITEMS, HASH_SUM, hash_job_1, hash_job_0 },
    { "filter", FILTER_ITEMS, FILTER_SUM, filter_job_1, filter_job_0 },
    { "parser", PARSE_ITEMS, PARSE_SUM, parse_job_1, parse_job_0 },
    { "copy", COPY_ITEMS, COPY_SUM, copy_job_1, copy_job_0 },
    { "straight", STRAIGHT_ITEMS, STRAIGHT_SUM, straight_job_1, straight_job_0 },
    { "smp_ipc_c", CHECKSUM_ITEMS, CHECKSUM_SUM, smp_c_job, 0 },
    { "smp_ipc_asm", CHECKSUM_ITEMS, CHECKSUM_SUM, smp_asm_job, 0 },
};

static volatile struct {
    job_fn job;
    u32 first, last, go, done, sum, cycles, memctl;
} core1;

static u32 ok = 1u, one_core; /* cycles of the current job on one core */

static inline u32 memctl(void)
{
    u32 v;
    __asm__ volatile ("rsr.memctl %0" : "=a"(v));
    return v;
}

static void core1_main(void)
{
    core1.memctl = memctl();
    while (!core1.go) {}
    u32 t = cycles();
    core1.sum = core1.job(core1.first, core1.last);
    core1.cycles = cycles() - t;
    core1.done = 1u;
}

static void column(const char *before, u32 n)
{
    text(before);
    number(n);
}

/* Time a job with core 0 running f0 and, if there is an f1, core 1 running that on the second half. */
static void measure(const job_t *job, const char *setup, job_fn f0, job_fn f1)
{
    u32 best = ~0u, worst = 0u, best0 = 0u, best1 = 0u;
    for (u32 run = 0u; run < RUNS; ++run) {
        u32 half = f1 ? job->items / 2u : job->items;
        if (f1) {
            core1.job = f1;
            core1.first = half;
            core1.last = job->items;
            core1.go = core1.done = core1.sum = core1.cycles = 0u;
            if (!ebm_cpu1_start(core1_main)) { ok = 0u; text("core 1 did not start"); newline(); return; }
        }
        u32 t = cycles();
        core1.go = 1u;
        u32 sum = f0(0u, half), mine = cycles() - t, all = mine;
        if (f1) {
            while (!core1.done && cycles() - t < 1000000u * CPU_MHZ) {}
            all = cycles() - t;
            sum += core1.sum;
            ebm_cpu1_stop();
        }
        if (sum != job->sum) ok = 0u;
        if (all > worst) worst = all;
        if (all < best) { best = all; best0 = mine; best1 = core1.cycles; }
    }
    if (!f1 && f0 == job->sram1) one_core = best;
    text(job->name);
    text(" ");
    text(setup);
    column(" ", best);
    column("..", worst);
    column(" core0 ", best0);
    column(" core1 ", f1 ? best1 : 0u);
    u32 x = one_core / (best / 1000u); /* speedup in thousandths */
    column(" speedup ", x / 1000u);
    text(".");
    for (u32 unit = 100u; unit; unit /= 10u) number(x / unit % 10u);
    newline();
}

#if HF
/* Read all of the mapped flash page, which fills the whole 32 KiB flash cache of core 0. SRAM0 must
 * still hold what the boot ROM put there: the SRAM0 record of this image, found in the same page. */
static u32 sram0_equals_flash(void)
{
    const volatile u32 *page = (const volatile u32 *)0x3f400000u; /* flash 0, mapped by core/xip.c */
    for (u32 i = 0u; i < 16384u; ++i) (void)page[i];
    const volatile u32 *p = page + 0x1000u / 4u; /* image header: magic, number of records */
    u32 records = (p[0] >> 8) & 255u;
    for (p += 6; records; --records) {
        const volatile u32 *at = (const volatile u32 *)(uptr)p[0];
        u32 words = p[1] / 4u, same = 0u;
        p += 2;
        if ((u32)(uptr)at == 0x40080000u) {
            for (u32 i = 0u; i < words; ++i) same += at[i] == p[i];
            line("sram0_words", words);
            return same == words;
        }
        p += words;
    }
    return 0u;
}
#endif

int main(void)
{
    delay_us(30000u); /* let the loader finish its reply */
    send_log();
    jobs_init();
    line("cache_mux", REG(0x3ff0007cu)); /* 0: the caches use 0x40070000..0x4007ffff */
    line("memctl0", memctl()); /* bit 0: the loop buffer is on */

    for (u32 i = 0u; i < sizeof jobs / sizeof jobs[0]; ++i) {
        const job_t *j = &jobs[i];
        line(j->name, (u32)(uptr)j->sram1);
        measure(j, "one_core", j->sram1, 0);
        measure(j, "same_bank", j->sram1, j->sram1);
        if (j->sram0) {
            line(j->name, (u32)(uptr)j->sram0);
            measure(j, "one_core_sram0", j->sram0, 0);
            measure(j, "own_banks", j->sram1, j->sram0);
        }
        if (j->sram1 == copy_job_1) {
            measure(j, "same_bank_own_data", copy_apart_job_1, copy_apart_job_1);
            measure(j, "own_banks_own_data", copy_apart_job_1, copy_apart_job_0);
        }
        if (j->sram1 == straight_job_1) {
            line(j->name, (u32)(uptr)straight_next_bank);
            measure(j, "own_banks_in_sram1", j->sram1, straight_next_bank);
        }
    }
    line("memctl1", core1.memctl);
#if HF
    u32 intact = sram0_equals_flash();
    line("sram0_equals_flash", intact);
    ok &= intact;
#endif
    line("split_bank_ok", ok);
    text("DONE");
    newline();
    halt();
}
