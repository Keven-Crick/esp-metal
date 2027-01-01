/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* One-shot APPCPU ping and concurrent work check. Mailbox and stacks in internal SRAM; S3 flash app also runs XIP. */
#include "ebm.h"

#if defined(S3) && !defined(LX6)
#define APP_CTRL  0x600c0000u
#define APP_BOOT  0x600c0004u
#define RTC_STALL 0x600080bcu
#define APP_STALL APP_CTRL
#elif defined(LX6) && !defined(S3)
#define APP_RESET 0x3ff0002cu
#define APP_CLOCK 0x3ff00030u
#define APP_STALL 0x3ff00034u
#define APP_BOOT  0x3ff00038u
#define RTC_STALL 0x3ff480acu
#else
#error Select one dual-core target: S3 or LX6
#endif

extern void secondary_entry(void);

/* Single writer per word once CPU1 leaves reset. */
static volatile struct {
    u32 count, prid1, go, done;
#if defined(S3) && HF
    u32 flash_crc;
#endif
    u32 progress[2], sum[2], changes[2];
} box;

static inline void fence(void)
{
    __asm__ volatile ("memw" ::: "memory");
}

static inline u32 prid(void)
{
    u32 id;
    __asm__ volatile ("rsr %0, prid" : "=a"(id));
    return id;
}

static void hold_cpu1(void)
{
#ifdef S3
    REG(APP_CTRL) = 7u; /* reset + clock + runstall */
#else
    REG(APP_STALL) = 1u;
    REG(APP_RESET) = 1u;
    REG(APP_CLOCK) = 1u;
#endif
    fence();
}

/* Count distinct peer advances strictly inside our work interval. */
static inline void work(u32 core)
{
    u32 x = core ? 0xabcdef01u : 0x12345678u;
    u32 last = 0, changes = 0;
    for (u32 block = 1; block <= 256u; ++block) {
        for (u32 i = 0; i < 256u; ++i) {
            if (core) {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
            } else {
                x = x * 1664525u + 1013904223u;
            }
        }
        /* Pin the arithmetic to each sample, even under optimization. */
        __asm__ volatile ("memw" : "+a"(x) :: "memory");
        box.progress[core] = block;
        fence();
        u32 peer = box.progress[core ^ 1u];
        if (block < 256u && peer > last && peer < 256u) {
            if (last != 0u) ++changes;
            last = peer;
        }
    }
    box.sum[core] = x;
    box.changes[core] = changes;
}

void secondary_main(void)
{
    box.prid1 = prid();
    fence();
    ++box.count;
    fence();
    while (!box.go) { }
    fence();
    work(1);
#if defined(S3) && HF
    box.flash_crc=xip_run(0x51a7c0dcu);
#endif
    fence();
    box.done = 1;
    fence();
    for (;;) __asm__ volatile ("nop"); /* CPU0 also asserts RUNSTALL */
}

static int await_one(volatile u32 *word)
{
    u32 start = cycles();
    while (*word == 0u) {
        if (cycles() - start >= 100000u * CPU_MHZ) return 0;
    }
    fence();
    return *word == 1u;
}

int multicore_test(void)
{
    u32 id0 = prid();
    hold_cpu1();
    /* Break the RTC 0x86 stall key via its high six bits alone. */
    REG(RTC_STALL) &= ~(63u << 20);
    REG(APP_BOOT) = (u32)secondary_entry;
    box.count = box.prid1 = box.go = box.done = 0;
    for (u32 k = 0; k < 2; ++k) {
        box.progress[k] = box.sum[k] = box.changes[k] = 0;
    }
    fence();
    delay_us(100);
    u32 pre = box.count;
    line("mc_pre", pre);
    if (pre || REG(APP_BOOT) != (u32)secondary_entry) goto fail;

#ifdef S3
    REG(APP_CTRL) = 3u; /* drop reset under stall */
    fence();
    REG(APP_CTRL) = 2u;
#else
    REG(APP_RESET) = 0;
    fence();
    REG(APP_STALL) = 0;
#endif
    fence();
    if (!await_one(&box.count)) goto fail;
    box.go = 1;
    fence();
    work(0);
    if (!await_one(&box.done)) goto fail;
    REG(APP_STALL) |= 1u;
    fence();
    REG(APP_BOOT) = 0;
    fence();
    line("mc_count", box.count);
    line("mc_prid0", id0);
    line("mc_prid1", box.prid1);
    line("mc_sum0", box.sum[0]);
    line("mc_sum1", box.sum[1]);
    line("mc_adv0", box.changes[0]);
    line("mc_adv1", box.changes[1]);
    int overlap = box.changes[0] != 0u && box.changes[1] != 0u;
    line("mc_overlap", overlap);
#if defined(S3) && HF
    line("cpu1_crc",box.flash_crc);
    if (box.flash_crc!=0xb67e05e6u) return 0;
#endif
    return overlap && box.count == 1u && id0 != box.prid1 &&
           box.progress[0] == 256u && box.progress[1] == 256u &&
           box.sum[0] == 0x36b95678u && box.sum[1] == 0x45d8816bu;

fail:
    hold_cpu1();
    REG(APP_BOOT) = 0;
    fence();
    line("mc_count", box.count);
    line("mc_done", box.done);
    return 0;
}
