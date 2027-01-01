/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level TWAI (CAN 2.0B, 0x6002B000) driver for ESP32-S3 and ESP32-C3. */
#ifndef EBM_TWAI_HW_H
#define EBM_TWAI_HW_H

#include "ebm_types.h"

typedef struct {
    u32 id;
    u8  dlc;
    u8  is_ext;
    u8  is_rtr;
    u8  data[8];
} ebm_twai_frame_t;

typedef struct {
    u32 kbps;
    int std_ok;
    u32 std_rx_id;
    u32 std_rx_dlc;
    u32 std_rx_w0;
    u32 std_rx_w1;
    int ext_ok;
    u32 ext_rx_id;
    u32 ext_rx_dlc;
    u32 ext_rx_w0;
    u32 ext_rx_w1;
    u32 tx_err_cnt;
    u32 rx_err_cnt;
    int filt_rej_ok;
    u32 filt_rej_cnt;
    int filt_pass_ok;
    u32 filt_pass_id;
    int all_ok;
} ebm_twai_rate_res_t;

typedef struct {
    ebm_twai_rate_res_t r500k;
    ebm_twai_rate_res_t r1m;
    int all_ok;
} ebm_twai_suite_t;

/* Pure C99 frame buffer encode/decode & SJA1000 single-filter check (host-testable) */
void ebm_twai_format_buf(const ebm_twai_frame_t *f, u8 buf[13]);
void ebm_twai_parse_buf(const u8 buf[13], ebm_twai_frame_t *f);
int  ebm_twai_single_filter_match_std(u32 id, u8 rtr, const u8 acr[4], const u8 amr[4]);

/* Run full TWAI self-test + self-reception suite at 500 kbps & 1 Mbps on pin (0 external transceiver) */
int ebm_twai_run_suite(u32 pin, ebm_twai_suite_t *res);

#endif
