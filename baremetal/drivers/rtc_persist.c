/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level RTC_FAST_MEM warm-reset persistence & TG0/T0 waiti/wfi timed wake
 * preserving USB Serial/JTAG (303a:1001) uninterrupted on ESP32-S3 and ESP32-C3. */
#include "rtc_persist.h"
#include "ebm_telemetry.h"

void ebm_rtc_persist_seal(ebm_rtc_persist_t *rec)
{
    if (!rec) return;
    rec->crc32c = ~ebm_crc32c_update(0xffffffffu, (const u8 *)rec, 20u);
}

int ebm_rtc_persist_verify(const ebm_rtc_persist_t *rec)
{
    if (!rec || rec->magic != EBM_RTC_PERSIST_MAGIC) return 0;
    u32 want = ~ebm_crc32c_update(0xffffffffu, (const u8 *)rec, 20u);
    return (rec->crc32c == want) ? 1 : 0;
}

#if !defined(EBM_HOST) && (defined(S3) || defined(C3))

#define RTC_OPTIONS0     EBM_REG(0x60008000u)
#define RTC_RESET_STATE  EBM_REG(0x60008038u)
#define SYSTIMER_CONF    EBM_REG(0x60023000u)
#define SYSTIMER_OP      EBM_REG(0x60023004u)
#define SYSTIMER_LO      EBM_REG(0x60023044u)

#if defined(S3)
#define RTC_FAST_ADDR    0x600ff000u /* Halfway into 8 KiB RTC_FAST_MEM (0x600FE000..0x60100000) */
#define RTC_PWC_REG      EBM_REG(0x60008088u)
#define RTC_SYS_CLK0     EBM_REG(0x600c0018u)
#define RTC_SYS_RST0     EBM_REG(0x600c0020u)
#define RTC_SYS_RST1     EBM_REG(0x600c0024u)
#define RTC_SYS_CPUCONF  EBM_REG(0x600c0060u)
#else /* C3 */
#define RTC_FAST_ADDR    0x50001000u /* Halfway into 8 KiB RTC RAM (0x50000000..0x50002000) */
#define RTC_PWC_REG      EBM_REG(0x60008084u)
#define RTC_SYS_CLK0     EBM_REG(0x600c0010u)
#define RTC_SYS_RST0     EBM_REG(0x600c0018u)
#define RTC_SYS_RST1     EBM_REG(0x600c001cu)
#define RTC_SYS_CPUCONF  EBM_REG(0x600c0058u)
#endif

static void rtc_fastmem_keepalive(void)
{
#if defined(S3)
    /* FASTMEM_FORCE_LPU=1 (bit 8), FASTMEM_FORCE_NOISO=1 (bit 0); clear LPD/FOLW/ISO. */
    u32 v = RTC_PWC_REG;
    v &= ~(EBM_BIT(7) | EBM_BIT(6) | EBM_BIT(1));
    v |= EBM_BIT(8) | EBM_BIT(0);
    RTC_PWC_REG = v;
#else /* C3 */
    /* FASTMEM_FORCE_LPU=1 (bit 16), FASTMEM_FORCE_LPD=0 (bit 15). */
    u32 v = RTC_PWC_REG;
    v &= ~EBM_BIT(15);
    v |= EBM_BIT(16);
    RTC_PWC_REG = v;
#endif
    ebm_memw();
}

static void rtc_read_rec(ebm_rtc_persist_t *dst)
{
    const volatile u32 *p = (const volatile u32 *)(uptr)RTC_FAST_ADDR;
    dst->magic              = p[0];
    dst->boot_seq           = p[1];
    dst->prior_reset_reason = p[2];
    dst->payload_word       = p[3];
    dst->armed_warm         = p[4];
    dst->crc32c             = p[5];
}

static void rtc_write_rec(const ebm_rtc_persist_t *src)
{
    volatile u32 *p = (volatile u32 *)(uptr)RTC_FAST_ADDR;
    p[0] = src->magic;
    p[1] = src->boot_seq;
    p[2] = src->prior_reset_reason;
    p[3] = src->payload_word;
    p[4] = src->armed_warm;
    p[5] = src->crc32c;
    ebm_memw();
}

static u32 systimer_read_lo(void)
{
    RTC_SYS_CLK0 |= EBM_BIT(29);  /* SYSTEM_SYSTIMER_CLK_EN */
    RTC_SYS_RST0 &= ~EBM_BIT(29);
    SYSTIMER_CONF |= EBM_BIT(31) | EBM_BIT(30); /* CLK_EN | UNIT0_WORK_EN */
    SYSTIMER_OP = EBM_BIT(30); /* TIMER_UNIT0_UPDATE */
    u32 t0 = cycles();
    while (!(SYSTIMER_OP & EBM_BIT(29))) {
        if ((u32)(cycles() - t0) > 1000u * (u32)CPU_MHZ) break;
    }
    return SYSTIMER_LO;
}

#if HF
static void trigger_warm_cpu_reset(void) __attribute__((noreturn));
static void trigger_warm_cpu_reset(void)
{
    irq_stop();
    flush();
    delay_us(20000u); /* let host USB Serial/JTAG drain Phase-1 lines cleanly */

#if defined(S3)
    /* Restore ICache & SRAM0 routing to exact ROM-reset state expected by core/xip.c on reboot! */
    EBM_REG(0x600c4060u) = 0u;      /* EXTMEM_ICACHE_CTRL = 0 */
    EBM_REG(0x600c4064u) = 3u;      /* EXTMEM_ICACHE_CTRL1 = 3 (shut I/D bus) */
    EBM_REG(0x600c1014u) = 0x7f7u;  /* SENSITIVE_INTERNAL_SRAM_USAGE_1 */
    EBM_REG(0x600c1004u) = 0x2fu;   /* SENSITIVE_INTERNAL_SRAM_USAGE_0 */
    __asm__ volatile ("memw; isync" ::: "memory");
    /* Cleanly reset crypto/DMA/bus peripherals (NEVER touch USB_SERIAL_JTAG!) */
    RTC_SYS_RST1 |= EBM_BIT(6) | EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(2) | EBM_BIT(1);
    RTC_SYS_RST1 &= ~(EBM_BIT(6) | EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(2) | EBM_BIT(1));
    /* Return CPU clock to XTAL source while keeping BBPLL running so USB 303a:1001 stays alive */
    RTC_SYS_CPUCONF &= ~0xfffu;
    ebm_memw();
    /* Software CPU-only warm reset (PROCPU -> RESET_REASON_CPU0_SW = 0x0C, USB uninterrupted!) */
    RTC_OPTIONS0 |= EBM_BIT(5);
#else /* C3 */
    EBM_REG(0x600c4000u) &= ~1u;
    EBM_REG(0x600c4004u) |= 3u;
    __asm__ volatile ("fence iorw, iorw; fence.i" ::: "memory");
    RTC_SYS_RST1 |= EBM_BIT(6) | EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(2) | EBM_BIT(1);
    RTC_SYS_RST1 &= ~(EBM_BIT(6) | EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(2) | EBM_BIT(1));
    RTC_SYS_CPUCONF &= ~0xfffu;
    ebm_memw();
    RTC_OPTIONS0 |= EBM_BIT(5);
#endif
    for (;;) {}
}
#endif

void ebm_rtc_maybe_warm_reset_phase1(void)
{
    rtc_fastmem_keepalive();
#if HF
    u32 reason = RTC_RESET_STATE & 0x3fu;
    ebm_rtc_persist_t cur;
    rtc_read_rec(&cur);
    int cur_ok = ebm_rtc_persist_verify(&cur);

    /* On a power-on or hard reset (reset_reason != 0x0C SW_PROCPU_RST) that has not already armed a
     * warm reset, seed RTC_FAST_MEM with boot_seq=1 and execute a real CPU-only warm reset! */
    if (reason != 0x0cu && !(cur_ok && cur.armed_warm == EBM_RTC_ARM_SENTINEL)) {
        ebm_rtc_persist_t seed;
        seed.magic              = EBM_RTC_PERSIST_MAGIC;
        seed.boot_seq           = 1u;
        seed.prior_reset_reason = reason;
        seed.payload_word       = EBM_RTC_PERSIST_SEED;
        seed.armed_warm         = EBM_RTC_ARM_SENTINEL;
        ebm_rtc_persist_seal(&seed);
        rtc_write_rec(&seed);

        line("rtc_phase1_reset", reason);
        line("rtc_phase1_prev_ok", (u32)cur_ok);
        line("rtc_phase1_seq", seed.boot_seq);
        line("rtc_phase1_crc", seed.crc32c);
        line("RTC_PHASE1_WARM_RESET", 1u);
        trigger_warm_cpu_reset();
    }
#endif
}

static int waiti_wfi_wake_once(u32 period_us, u32 *out_st_ticks, u32 *out_cpu_cyc, u32 *out_irqs)
{
    u32 st0 = systimer_read_lo();
    u32 c0  = cycles();
    irq_start(period_us);
    while (irq_count() == 0u) {
#if defined(C3)
        __asm__ volatile ("wfi" ::: "memory");
#else
        __asm__ volatile ("waiti 0" ::: "memory");
#endif
    }
    u32 c1  = cycles();
    u32 st1 = systimer_read_lo();
    u32 n   = irq_count();
    irq_stop();

    u32 dt_st = st1 - st0;
    u32 dt_c  = c1 - c0;
    if (out_st_ticks) *out_st_ticks = dt_st;
    if (out_cpu_cyc)  *out_cpu_cyc  = dt_c;
    if (out_irqs)     *out_irqs     = n;

    /* SYSTIMER runs at 16 MHz (16 ticks/us): require exact +-0.5 ms (+-8000 ticks) tolerance! */
    u32 exp_ticks = period_us * 16u;
    u32 tol = 8000u; /* 0.500 ms */
    return (n == 1u && dt_st >= (exp_ticks - tol) && dt_st <= (exp_ticks + tol)) ? 1 : 0;
}

int ebm_rtc_run_suite(ebm_rtc_suite_t *res)
{
    if (!res) return 0;
    rtc_fastmem_keepalive();

    u32 reason = RTC_RESET_STATE & 0x3fu;
    ebm_rtc_persist_t rec;
    rtc_read_rec(&rec);
    int prev_ok = ebm_rtc_persist_verify(&rec);

    res->rtc_mem_addr       = RTC_FAST_ADDR;
    res->reset_reason       = reason;
    res->warm_reset_boot    = (reason == 0x0cu) ? 1 : 0;
    res->prev_valid         = prev_ok;
    res->prev_boot_seq      = prev_ok ? rec.boot_seq : 0u;
    res->prior_reset_reason = prev_ok ? rec.prior_reset_reason : 0u;

    /* Update/increment persistent record and re-seal CRC-32C */
    ebm_rtc_persist_t next;
    next.magic = EBM_RTC_PERSIST_MAGIC;
    if (prev_ok && rec.payload_word == EBM_RTC_PERSIST_SEED) {
        next.boot_seq           = rec.boot_seq + 1u;
        next.prior_reset_reason = rec.prior_reset_reason;
    } else {
        next.boot_seq           = 1u;
        next.prior_reset_reason = reason;
    }
    next.payload_word = EBM_RTC_PERSIST_SEED;
    next.armed_warm   = 0u; /* disarm so the next hard reset starts at Phase 1 */
    ebm_rtc_persist_seal(&next);
    rtc_write_rec(&next);

    /* Read back from RTC_FAST_MEM and verify CRC-32C */
    ebm_rtc_persist_t rb;
    rtc_read_rec(&rb);
    res->crc_ok   = (ebm_rtc_persist_verify(&rb) && rb.boot_seq == next.boot_seq) ? 1 : 0;
    res->boot_seq = rb.boot_seq;

    /* Fail-closed 1-bit CRC corruption negative control */
    rb.payload_word ^= 1u;
    res->neg_crc_caught = (!ebm_rtc_persist_verify(&rb)) ? 1 : 0;

    /* 100 ms + repeatable 20 ms TG0/T0 IRQ wakes from waiti 0 (S3) / wfi (C3) */
    res->wake100_ok = waiti_wfi_wake_once(100000u, &res->wake100_st_ticks,
                                          &res->wake100_cpu_cyc, &res->wake100_irqs);
    res->wake20_ok  = waiti_wfi_wake_once(20000u,  &res->wake20_st_ticks,
                                          NULL, &res->wake20_irqs);

    /* Verify USB Serial/JTAG 303a:1001 SOF frames continue uninterrupted */
    res->usb_sof_cyc = sof_cycles();

#if HF
    /* Mode A (flash): MUST prove warm CPU reset survival boot_seq 1 -> 2 with reset_reason == 0x0C! */
    int persist_ok = (res->warm_reset_boot && res->prev_valid &&
                      res->prev_boot_seq == 1u && res->boot_seq == 2u && res->crc_ok);
#else
    /* Mode B (load-ram): RTC_FAST_MEM read/write/CRC verified without invoking flash warm reset. */
    int persist_ok = (res->crc_ok && res->boot_seq >= 1u);
#endif

    res->all_ok = (persist_ok && res->neg_crc_caught &&
                   res->wake100_ok && res->wake20_ok && res->usb_sof_cyc > 0u) ? 1 : 0;
    return res->all_ok;
}

#else

void ebm_rtc_maybe_warm_reset_phase1(void) {}

int ebm_rtc_run_suite(ebm_rtc_suite_t *res)
{
    if (res) res->all_ok = 0;
    return 0;
}

#endif
