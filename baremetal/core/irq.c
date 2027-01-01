/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* CPU0 only. Exclusive ownership of vectors, interrupt enables and TG0/T0. */
#include "ebm.h"

#define BIT32(n) (1u << (n))
#if defined(LX6)
#define MODULE_CLK 0x3ff000c0u
#define MODULE_RST 0x3ff000c4u
#define T0_MAP     0x3ff0013cu
#define TG         0x3ff5f000u
#define INTS       (TG + 0x98u)
#define LEVEL      BIT32(11)
#elif defined(S3) || defined(C3)
#define TG         0x6001f000u
#define INTS       (TG + 0x70u)
#define LEVEL      0u
#ifdef S3
#define MODULE_CLK 0x600c0018u
#define MODULE_RST 0x600c0020u
#define T0_MAP     0x600c20c8u
#else
#define MODULE_CLK 0x600c0010u
#define MODULE_RST 0x600c0018u
#define T0_MAP     0x600c2080u
#endif
#else
#error Select LX6, S3 or C3
#endif

#define CONFIG REG(TG)
#define ENABLE REG(INTS)
#define RAW    REG(INTS + 4u)
#define CLEAR  REG(INTS + 12u)
#define ALARM  BIT32(10)
#define RUN    BIT32(31)
/* APB / 80, count up, reload zero on match. */
#define MODE   (BIT32(30) | BIT32(29) | ((CPU_MHZ==40?40u:80u) << 13) | LEVEL)

extern const unsigned char ebm_vectors[];
volatile u32 ebm_irq_ticks;

#ifdef C3
#define CPU_EN REG(0x600c2104u)
static void mask_cpu(void)
{
    __asm__ volatile ("csrci mstatus, 8" ::: "memory");
    CPU_EN = 0;
}

static void route(void)
{
    __asm__ volatile ("csrw mtvec, %0" :: "r"((u32)ebm_vectors | 1u) : "memory");
    REG(T0_MAP) = 1;
    REG(0x600c2108u) &= ~BIT32(1); /* level */
    REG(0x600c2118u) = 2;          /* priority of CPU interrupt 1 */
    REG(0x600c2194u) = 1;          /* threshold */
    CPU_EN = BIT32(1);
}

static void unmask_cpu(void)
{
    __asm__ volatile ("fence iorw, iorw; csrsi mstatus, 8" ::: "memory");
}

void __attribute__((interrupt("machine"))) ebm_t0_isr(void)
{
    CLEAR = 1;
    CONFIG |= ALARM; /* hardware disarms on match, even with auto-reload */
    ++ebm_irq_ticks;
    __asm__ volatile ("fence iorw, iorw" ::: "memory");
}
#else
static void mask_cpu(void)
{
    u32 old;
    __asm__ volatile ("rsil %0, 15\n\twsr %1, intenable\n\trsync"
                      : "=&a"(old) : "a"(0u) : "memory");
}

static void route(void)
{
    REG(T0_MAP) = 19; /* external level-sensitive interrupt at priority 2 */
    __asm__ volatile ("wsr %0, vecbase\n\twsr %1, intenable\n\trsync"
                      :: "a"(ebm_vectors), "a"(BIT32(19)) : "memory");
}

static void unmask_cpu(void)
{
    /* Privileged call0: EXCM, WOE and INTLEVEL all zero. */
    __asm__ volatile ("memw\n\twsr %0, ps\n\trsync" :: "a"(0u) : "memory");
}
#endif

static void configure(u32 period_us)
{
    mask_cpu();
    REG(MODULE_CLK) |= BIT32(13);
    REG(MODULE_RST) &= ~BIT32(13);
#ifdef C3
    REG(TG + 0xfcu) |= BIT32(30); /* TIMER_CLK_IS_ACTIVE */
#endif
    CONFIG = MODE;
    ENABLE &= ~1u;
    REG(TG + 0x18u) = 0;
    REG(TG + 0x1cu) = 0;
    REG(TG + 0x20u) = 1; /* load now */
    REG(TG + 0x10u) = period_us;
    REG(TG + 0x14u) = 0;
    CLEAR = 1;
    ebm_irq_ticks = 0;
    route();
    ENABLE |= 1u;
}

void irq_start(u32 period_us)
{
    configure(period_us);
    unmask_cpu();
    CONFIG = MODE | RUN | ALARM;
}

void irq_stop(void)
{
    mask_cpu();
    CONFIG = MODE;
    ENABLE &= ~1u;
    CLEAR = 1;
}

u32 irq_count(void)
{
    return ebm_irq_ticks;
}

/* Measure both gates midway between ticks; reject any gate outside
 * [32.5,32.75) periods. Thus floor(elapsed / period) must be 32,
 * without a runtime divide or a +/- one tolerance on delivered ticks. */
static int gate(int deliver)
{
    const u32 target = 32500u * CPU_MHZ;
    u32 begin, elapsed, pending, n, stale;
    configure(1000);
    stale = RAW & 1u;
    if (deliver)
        unmask_cpu();
    begin = cycles();
    CONFIG = MODE | RUN | ALARM;
    while ((u32)(cycles() - begin) < target) { }
    mask_cpu();
    elapsed = cycles() - begin;
    pending = RAW & 1u;
    n = irq_count();
    irq_stop();
    line(deliver ? "irq_cycles" : "mask_cycles", elapsed);
    line(deliver ? "irq_stale" : "mask_stale", stale);
    line(deliver ? "irq_raw" : "mask_raw", pending);
    line(deliver ? "irq_count" : "mask_count", n);
    return elapsed >= target && elapsed < 32750u * CPU_MHZ && !stale &&
           (deliver ? (n == 32u && !pending) : (!n && pending));
}

int irq_test(void)
{
    int positive = gate(1);
    int negative = gate(0);
    line("irq_expected", 32);
    return positive && negative;
}
