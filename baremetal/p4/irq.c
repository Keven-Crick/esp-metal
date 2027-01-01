/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. ESP32-P4 TIMG0 T0 1 MHz timer interrupt via INTMTX + CLIC.
 * Public ESP-IDF anchors (Copyright Espressif Systems (Shanghai) CO LTD, Apache-2.0):
 *   - components/soc/esp32p4/register/hw_ver3/soc/{hp_sys_clkrst,timer_group,interrupt_core0}_reg.h
 *   - components/soc/esp32p4/include/soc/{clic_reg,interrupt_reg}.h
 *   - components/riscv/include/riscv/csr_clic.h & components/hal/include/hal/interrupt_clic_ll.h */
#include "ebm_p4.h"

#define TG0_CFG   REG(P4_TIMG0_BASE + 0x00u)
#define TG0_ENA   REG(P4_TIMG0_BASE + 0x70u)
#define TG0_RAW   REG(P4_TIMG0_BASE + 0x74u)
#define TG0_CLR   REG(P4_TIMG0_BASE + 0x7Cu)
#define TG0_ALARM P4_BIT(10)
#define TG0_RUN   P4_BIT(31)
/* XTAL 40 MHz / 40 = 1 MHz (1 us/tick), count up, auto-reload 0 on alarm match. */
#define TG0_MODE  (P4_BIT(30) | P4_BIT(29) | ((u32)XTAL_MHZ << 13))

#define P4_CLIC_T0_LINE (P4_CLIC_EXT_OFFSET + 1u) /* CLIC line 17 -> ebm_mtvt_table[17] */

extern const unsigned char ebm_vectors[];
extern const unsigned char ebm_mtvt_table[];
volatile u32 ebm_irq_ticks;

static void clic_set_thresh(u32 level)
{
    /* NLBITS = 3: upper 3 bits carry level, lower 5 bits set to 1 (csr_clic.h:59). */
    u32 byte_val = ((level & 7u) << 5) | 0x1Fu;
    if (((p4_chip_rev() >> 8) & 0xFFu) >= 3u) {
        /* Standard CLIC mintthresh CSR (0x347) on ESP32-P4 rev >= v3 (interrupt_reg.h:39). */
        __asm__ volatile("csrw 0x347, %0" :: "r"(byte_val) : "memory");
    } else {
        /* Non-standard MMIO CLIC_INT_THRESH_REG [31:24] on ESP32-P4 rev < v3 (interrupt_reg.h:31). */
        REG(P4_CLIC_INT_THRESH) = byte_val << 24;
        (void)REG(P4_CLIC_INT_THRESH); /* force write visibility before enabling MIE */
    }
}

static void mask_cpu(void)
{
    __asm__ volatile("csrci mstatus, 8" ::: "memory");
    REG(P4_CLIC_INT_CTRL(P4_CLIC_T0_LINE)) &= ~P4_BIT(8); /* clear CLIC_INT_IE */
    p4_fence();
}

static void route_cpu(void)
{
    /* CLIC mode (mtvec MODE=3) + MTVT pointer table (CSR 0x307; csr_clic.h:22,34). */
    __asm__ volatile("csrw mtvec, %0" :: "r"(((u32)(uptr)ebm_vectors & ~0x3Fu) | 3u) : "memory");
    __asm__ volatile("csrw 0x307, %0" :: "r"((u32)(uptr)ebm_mtvt_table) : "memory");

    /* Enable INTMTX APB clock and release reset (hp_sys_clkrst_reg.h:636,3555). */
    REG(P4_HP_SOC_CLK_CTRL2) |= P4_BIT(4);
    REG(P4_HP_RST_EN2)       &= ~P4_BIT(0);
    p4_fence();

    /* Configure CLIC NLBITS = 3 (rev >= 3: [3:0], rev < 3: [4:1]; clic_reg.h:45-64). */
    if (((p4_chip_rev() >> 8) & 0xFFu) >= 3u) {
        REG(P4_CLIC_INT_CONFIG) = (REG(P4_CLIC_INT_CONFIG) & ~0x0Fu) | 3u;
    } else {
        REG(P4_CLIC_INT_CONFIG) = (REG(P4_CLIC_INT_CONFIG) & ~(0x0Fu << 1)) | (3u << 1);
    }

    /* Route TIMG0 T0 -> CLIC line 17 (interrupt_clic_ll.h:39, interrupt_core0_reg.h:1212). */
    REG(P4_INTMTX_TG0_T0_MAP) = P4_CLIC_T0_LINE & 0x3Fu;

    /* Level-sensitive (TRIG=0), hardware vectored (SHV=BIT16), priority 2 (CTL=[31:24]), IE=BIT8. */
    u32 ctl = ((2u << 5) | 0x1Fu) << 24;
    REG(P4_CLIC_INT_CTRL(P4_CLIC_T0_LINE)) = ctl | (3u << 22) | P4_BIT(16) | P4_BIT(8);
    clic_set_thresh(1u); /* accept priority > 1 */
    p4_fence();
}

static void unmask_cpu(void)
{
    __asm__ volatile("fence iorw, iorw; csrsi mstatus, 8" ::: "memory");
}

void __attribute__((interrupt("machine"), aligned(4))) ebm_t0_isr(void)
{
    TG0_CLR = 1u;
    TG0_CFG |= TG0_ALARM; /* hardware disarms alarm on match even with auto-reload */
    ++ebm_irq_ticks;
    p4_fence();
}

static void configure(u32 period_us)
{
    mask_cpu();
    REG(P4_HP_SOC_CLK_CTRL2) |= P4_BIT(21); /* REG_TIMERGRP0_APB_CLK_EN */
    REG(P4_HP_RST_EN1)       &= ~P4_BIT(6); /* REG_RST_EN_TIMERGRP0 = 0 */
    /* Select XTAL (0) and enable TIMG0 T0 clock (hp_sys_clkrst_reg.h:2384-2394, timer_ll.h:104). */
    REG(P4_HP_PERI_CLK_CTRL20) = (REG(P4_HP_PERI_CLK_CTRL20) & ~(3u << 22)) | P4_BIT(24);
    REG(P4_TIMG0_BASE + 0xFCu) |= P4_BIT(31); /* TIMG_CLK_EN */
    p4_fence();

    TG0_CFG = TG0_MODE | P4_BIT(12); /* reset prescaler divider counter */
    TG0_ENA &= ~1u;
    REG(P4_TIMG0_BASE + 0x18u) = 0u;
    REG(P4_TIMG0_BASE + 0x1Cu) = 0u;
    REG(P4_TIMG0_BASE + 0x20u) = 1u; /* load 0 now */
    REG(P4_TIMG0_BASE + 0x10u) = period_us;
    REG(P4_TIMG0_BASE + 0x14u) = 0u;
    TG0_CLR = 1u;
    ebm_irq_ticks = 0u;
    route_cpu();
    TG0_ENA |= 1u;
    p4_fence();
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
    p4_fence();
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
