/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level MCPWM0 (0x6001E000) servo/motor PWM + hardware capture engine for ESP32-S3. */
#ifndef EBM_MCPWM_HW_H
#define EBM_MCPWM_HW_H

#include "ebm_types.h"

typedef struct {
    u32 n_cycles;
    u32 high_min_ticks;
    u32 high_max_ticks;
    u32 high_mean_ticks;
    u32 per_min_ticks;
    u32 per_max_ticks;
    u32 per_mean_ticks;
} ebm_mcpwm_cap_stats_t;

typedef struct {
    u32 n_cycles;
    u32 per_min_ticks, per_max_ticks, per_mean_ticks;
    u32 a_hi_min_ticks, a_hi_max_ticks, a_hi_mean_ticks;
    u32 b_hi_min_ticks, b_hi_max_ticks, b_hi_mean_ticks;
    u32 red_min_ticks, red_max_ticks, red_mean_ticks;
    u32 fed_min_ticks, fed_max_ticks, fed_mean_ticks;
    u32 overlap_errors;
} ebm_mcpwm_hbridge_stats_t;

typedef struct {
    u32 cap_clk_hz;
    u32 cap_cal_ticks;
    u32 cap_cal_cpu_cyc;
    ebm_mcpwm_cap_stats_t servo_1000;
    ebm_mcpwm_cap_stats_t servo_1500;
    ebm_mcpwm_cap_stats_t servo_2000;
    ebm_mcpwm_hbridge_stats_t hbridge_20k;
    u32 muted_cap0_edges;
    u32 muted_cap1_edges;
    int all_ok;
} ebm_mcpwm_suite_t;

/* Pure C99 event-log analyzer for dual-channel complementary PWM + dead-time verification.
 * Each event encodes: ch (0=OUT0A, 1=OUT0B), edge (0=posedge, 1=negedge), ts (capture timer ticks). */
typedef struct {
    u32 ts;
    u8  ch;
    u8  edge;
} ebm_cap_ev_t;

int ebm_mcpwm_analyze_hbridge_log(const ebm_cap_ev_t *evs, u32 n_evs,
                                  ebm_mcpwm_hbridge_stats_t *out);

/* Full real-silicon MCPWM0 verification suite using internal GPIO-matrix loopback
 * (pin_a: OUT0A <-> CAP0, pin_b: OUT0B <-> CAP1, 0 external wires). */
int ebm_mcpwm_run_suite(u32 pin_a, u32 pin_b, ebm_mcpwm_suite_t *out);

#endif
