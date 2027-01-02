/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. ESP32-C6 TIMG0 T0 1 MHz timer interrupt via INTMTX + PLIC_MX.
 * Public anchors:
 *   - PCR_TIMERGROUP0_CONF_REG (0x6009603C), PCR_TIMERGROUP0_TIMER_CLK_CONF_REG (0x60096040, XTAL=40MHz)
 *   - TIMG0 (0x60008000): T0CONFIG=+0x00 (DIVIDER=40 => 1 MHz), INT_ENA=+0x70, INT_RAW=+0x74, INT_CLR=+0x7C
 *   - PCR_INTMTX_CONF_REG (0x60096090), INTMTX_CORE0_TG0_T0_INTR_MAP_REG (0x600100CC)
 *   - PLIC_MX (0x20001000): ENABLE=+0x00, TYPE=+0x04, PRI1=+0x14, THRESH=+0x90 (soc/plic_reg.h)
 *   - CSR mie (0x304): an interrupt also has to be enabled in the CPU, with its own bit (ESP32-C6 TRM v1.2, page 55) */
#include "ebm_c6.h"

#define TG0_CFG   REG(C6_TIMG0_BASE + 0x00u)
#define TG0_ENA   REG(C6_TIMG0_BASE + 0x70u)
#define TG0_RAW   REG(C6_TIMG0_BASE + 0x74u)
#define TG0_CLR   REG(C6_TIMG0_BASE + 0x7Cu)
#define TG0_ALARM C6_BIT(10)
#define TG0_RUN   C6_BIT(31)
/* XTAL 40 MHz / 40 = 1 MHz (1 us/tick), count up, auto-reload 0 on alarm match. */
#define TG0_MODE  (C6_BIT(30) | C6_BIT(29) | ((u32)XTAL_MHZ << 13))

extern const unsigned char ebm_vectors[];
volatile u32 ebm_irq_ticks;

static void mask_cpu(void)
{
    __asm__ volatile("csrci mstatus, 8; csrwi mie, 0" ::: "memory");
    REG(C6_PLIC_MXINT_ENABLE) = 0u;
    c6_fence();
}

static void route_cpu(void)
{
    __asm__ volatile("csrw mtvec, %0" :: "r"((u32)(uptr)ebm_vectors | 1u) : "memory");
    REG(C6_PCR_INTMTX_CONF) = (REG(C6_PCR_INTMTX_CONF) | C6_BIT(0)) & ~C6_BIT(1);
    REG(C6_INTMTX_TG0_T0_MAP) = 1u;                 /* route TG0_T0 -> CPU intr 1 */
    REG(C6_PLIC_MXINT_TYPE) &= ~C6_BIT(1);          /* level-sensitive */
    REG(C6_PLIC_MXINT_PRI(1u)) = 2u;                /* priority 2 */
    REG(C6_PLIC_MXINT_THRESH) = 1u;                 /* accept priority > 1 */
    REG(C6_PLIC_MXINT_ENABLE) = C6_BIT(1);          /* enable CPU intr 1 */
    __asm__ volatile("csrwi mie, 2" ::: "memory");  /* and once more in the CPU itself. Unlike an ESP32-C3, it has this register */
    c6_fence();
}

static void unmask_cpu(void)
{
    __asm__ volatile("fence iorw, iorw; csrsi mstatus, 8" ::: "memory");
}

void __attribute__((interrupt("machine"))) ebm_t0_isr(void)
{
    TG0_CLR = 1u;
    TG0_CFG |= TG0_ALARM; /* hardware disarms alarm on match even with auto-reload */
    ++ebm_irq_ticks;
    c6_fence();
}

static void configure(u32 period_us)
{
    mask_cpu();
    REG(C6_PCR_TG0_CONF) = (REG(C6_PCR_TG0_CONF) | C6_BIT(0)) & ~C6_BIT(1);
    /* Select XTAL (0) and enable TIMG0 timer function clock (pcr_reg.h:419-434). */
    REG(C6_PCR_TG0_TIMER_CLK_CONF) = (REG(C6_PCR_TG0_TIMER_CLK_CONF) & ~(3u << 20)) | C6_BIT(22);
    REG(C6_TIMG0_BASE + 0xFCu) |= C6_BIT(31) | C6_BIT(30); /* TIMG_CLK_EN | TIMER_CLK_IS_ACTIVE */
    c6_fence();

    TG0_CFG = TG0_MODE | C6_BIT(12); /* reset prescaler divider counter */
    TG0_ENA &= ~1u;
    REG(C6_TIMG0_BASE + 0x18u) = 0u;
    REG(C6_TIMG0_BASE + 0x1Cu) = 0u;
    REG(C6_TIMG0_BASE + 0x20u) = 1u; /* load 0 now */
    REG(C6_TIMG0_BASE + 0x10u) = period_us;
    REG(C6_TIMG0_BASE + 0x14u) = 0u;
    TG0_CLR = 1u;
    ebm_irq_ticks = 0u;
    route_cpu();
    TG0_ENA |= 1u;
    c6_fence();
}

void irq_start(u32 period_us)
{
    configure(period_us);
    unmask_cpu();
    TG0_CFG = TG0_MODE | TG0_RUN | TG0_ALARM;
}

void irq_stop(void)
{
    mask_cpu();
    TG0_CFG = TG0_MODE;
    TG0_ENA &= ~1u;
    TG0_CLR = 1u;
    c6_fence();
}

u32 irq_count(void)
{
    return ebm_irq_ticks;
}

static int gate(int deliver)
{
    const u32 target = 32500u * (u32)CPU_MHZ;
    configure(1000u);
    u32 stale = TG0_RAW & 1u;
    if (deliver) unmask_cpu();
    u32 begin = cycles();
    TG0_CFG = TG0_MODE | TG0_RUN | TG0_ALARM;
    while ((u32)(cycles() - begin) < target) {}
    mask_cpu();
    u32 elapsed = cycles() - begin;
    u32 pending = TG0_RAW & 1u;
    u32 n = irq_count();
    irq_stop();
    line(deliver ? "irq_cycles" : "mask_cycles", elapsed);
    line(deliver ? "irq_stale"  : "mask_stale",  stale);
    line(deliver ? "irq_raw"    : "mask_raw",    pending);
    line(deliver ? "irq_count"  : "mask_count",  n);
    return elapsed >= target && elapsed < 32750u * (u32)CPU_MHZ && !stale &&
           (deliver ? (n == 32u && !pending) : (!n && pending));
}

int irq_test(void)
{
    int positive = gate(1);
    int negative = gate(0);
    line("irq_expected", 32u);
    return positive && negative;
}
