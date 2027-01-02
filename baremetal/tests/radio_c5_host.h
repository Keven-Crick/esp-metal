/* SPDX-License-Identifier: Apache-2.0 */
/* What radio/c5_radio_backend.c calls in c5/rf_rx.c, c5/stream.c and c5/periph.c, for tests/test_radio_c5.c on a PC. The Makefile includes this in front of both. */
#ifndef RADIO_C5_HOST_H
#define RADIO_C5_HOST_H
#include "rf_rx.h"
int c5_rf_rx_init(void);
void c5_rf_rx_deinit(void);
int c5_rfpll_tune_rx_khz(u32 freq_mhz, i32 offset_khz, u8 band_5g, i8 tm7_override, u8 r6_hi, i16 seed_override, u32 sdm_override, c5_rfpll_point_t *out);
int c5_rx_set_lna_vga(u8 band_5g, u32 freq_mhz, int lna_on, u32 lna_mix, u32 vga_therm);
void c5_rx_null_offset(int measure, i32 left[2]);
void c5_rx_iq_prepare(u32 n_samples, u32 words[2]);
int c5_rx_tx_is_clean(void);
u32 c5_rf_tx_touched_count(void);
void c5_rf_tx_touched(void);
u32 c5_tx_power(void);
u32 c5_tx_clock(void);
void c5_tsens_power(int on);
u32 c5_tsens_now(void);
u32 c5_tsens_read_raw(void);
i32 c5_tsens_cal_c_x100(u32 raw);
#endif
