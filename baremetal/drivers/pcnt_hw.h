/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Hardware PCNT Unit 0 Quadrature, Watchpoint Threshold IRQ, and Glitch Filter Driver
 * for ESP32-S3 (0x60017000) and Classic ESP32 LX6 (0x3FF57000). */
#ifndef EBM_PCNT_HW_H
#define EBM_PCNT_HW_H

#include "ebm_types.h"

typedef struct {
    int ok;
    /* 1. 4x Quadrature Decoding */
    i32 quad_fwd_cnt;         /* Expected +400 */
    i32 quad_rev_zero_cnt;    /* Expected    0 */
    i32 quad_rev_neg_cnt;     /* Expected -400 */
    i32 quad_flip_back_cnt;   /* Expected    0 */
    int quad_ok;
    /* 2. Hardware Watchpoint Threshold IRQ (THRES0 = +100) */
    u32 thres_irq_fires;      /* Expected 1 */
    i32 thres_irq_cnt_snap;   /* Expected +100 captured inside ASM ISR */
    u32 thres_irq_status_lat; /* Expected BIT(3) THRES0_LAT set */
    i32 thres_final_cnt;      /* Expected +150 */
    u32 thres_neg_fires;      /* Expected 0 when stopping at +99 < THRES0 */
    int thres_ok;
    /* 3. Hardware Glitch Filter (FILTER_THRES = 400 APB cycles = 5.0 us @ 80 MHz) */
    u32 filter_thres_apb;
    i32 glitch_filtered_cnt;   /* 100 short pulses (~0.2-0.5 us) with filter ON -> expected 0 */
    i32 glitch_unfiltered_cnt; /* Same 100 short pulses with filter OFF -> expected 100 */
    i32 valid_filtered_cnt;    /* 100 valid pulses (12 us > 5 us) with filter ON -> expected 100 */
    int glitch_ok;
} ebm_pcnt_suite_t;

/* Pure C99 quadrature software model (host test parity verifier). */
i32 ebm_pcnt_quad4x_model_step(u8 prev_ab, u8 next_ab);

/* Execute full hardware PCNT Unit 0 suite via internal GPIO-matrix loopback on S3 / LX6. */
int ebm_pcnt_run_suite(u32 pin_a, u32 pin_b, ebm_pcnt_suite_t *out);

#endif
