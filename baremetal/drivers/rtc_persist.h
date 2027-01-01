/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level RTC_FAST_MEM warm-reset persistence & TG0/T0 waiti/wfi timed wake
 * preserving USB Serial/JTAG (303a:1001) uninterrupted on ESP32-S3 and ESP32-C3. */
#ifndef EBM_RTC_PERSIST_H
#define EBM_RTC_PERSIST_H

#include "ebm_types.h"

#define EBM_RTC_PERSIST_MAGIC 0x52544331u /* "RTC1" */
#define EBM_RTC_PERSIST_SEED  0x11b05eedu
#define EBM_RTC_ARM_SENTINEL  0x5a5a5a5au

typedef struct {
    u32 magic;
    u32 boot_seq;
    u32 prior_reset_reason;
    u32 payload_word;
    u32 armed_warm;
    u32 crc32c; /* CRC-32C over first 20 bytes */
} ebm_rtc_persist_t;

typedef struct {
    u32 rtc_mem_addr;
    u32 reset_reason;
    int warm_reset_boot;
    int prev_valid;
    u32 prev_boot_seq;
    u32 boot_seq;
    u32 prior_reset_reason;
    int crc_ok;
    int neg_crc_caught;
    u32 wake100_st_ticks;   /* SYSTIMER 16 MHz ticks across 100 ms waiti/wfi */
    u32 wake100_cpu_cyc;    /* CPU cycle counter delta across 100 ms waiti/wfi */
    u32 wake100_irqs;
    int wake100_ok;
    u32 wake20_st_ticks;    /* 2nd repeatable 20 ms waiti/wfi wake */
    u32 wake20_irqs;
    int wake20_ok;
    u32 usb_sof_cyc;        /* Post-wake USB Serial/JTAG SOF proof (>0 == uninterrupted) */
    int all_ok;
} ebm_rtc_suite_t;

/* Pure C99 CRC-32C sealing and fail-closed verification (host-testable) */
void ebm_rtc_persist_seal(ebm_rtc_persist_t *rec);
int  ebm_rtc_persist_verify(const ebm_rtc_persist_t *rec);

/* Target-only: in Mode A (HF=1) on non-SW_CPU reset, initializes RTC_FAST_MEM boot_seq=1
 * and performs a clean USB-preserving SW_PROCPU_RST (does not return).
 * On SW_CPU reset (0x0C) or Mode B (HF=0), verifies/increments RTC_FAST_MEM and returns. */
void ebm_rtc_maybe_warm_reset_phase1(void);

/* Run full RTC_FAST_MEM verification + 100 ms & 20 ms waiti/wfi timed wake suite. */
int ebm_rtc_run_suite(ebm_rtc_suite_t *res);

#endif
