/* SPDX-License-Identifier: Apache-2.0 */
/* The ESP32-C5 as apps/live_sdr_c5_main.c sees it, for tests/test_live_sdr.c on a PC: the clock, the sums of the converter, the USB port and the driver. */
#ifndef LIVE_SDR_HOST_H
#define LIVE_SDR_HOST_H

#include "rf_rx.h"

extern u8 sim_ring[196608];
#define RING sim_ring
#define main live_main

typedef int regs_t;
#define RADIO 0
#define USB   0
u32 now(void);
i32 look_i(regs_t radio);
i32 look_q(regs_t radio);
void window_start(regs_t radio, u32 off, u32 on);
void port_put(regs_t usb, u32 b);
void port_send(regs_t usb);
u32 port_state(regs_t usb);
u32 tx_power(void);
u32 c5_tx_clock(void);

void put(u8 b);
void text(const char *s);
void number(u32 x);
void snumber(i32 x);
void newline(void);
void line(const char *key, u32 x);
void flush(void);
void send_log(void);
void command(u8 expected);
int try_get(u8 *out);
u32 temperature(void);
void delay_us(u32 us);
void ebm_emit_who1(const char *firmware_id, u32 psram_bytes, int rx_experimental);

int c5_rf_rx_init(void);
void c5_rf_rx_deinit(void);
int c5_rfpll_tune_rx_khz(u32 freq_mhz, i32 offset_khz, u8 band_5g, i8 tm7_override, u8 r6_hi, i16 seed_override, u32 sdm_override, c5_rfpll_point_t *out);
int c5_rx_set_lna_vga(u8 band_5g, u32 freq_mhz, int lna_on, u32 lna_mix, u32 vga_therm);
void c5_rx_null_offset(int measure, i32 left[2]);
void c5_rx_iq_prepare(u32 n_samples, u32 words[2]);
int c5_rx_tx_is_clean(void);
u32 c5_rf_tx_touched_count(void);
void c5_rf_tx_touched(void);
void c5_tsens_power(int on);
u32 c5_tsens_now(void);
u32 c5_tsens_raw_too_hot(void);
i32 c5_tsens_cal_c_x100(u32 raw);
int c5_usb_can_write(void);
int c5_usb_drain(void);
extern u32 g_crc_tab[256];
void c5_crc32c_table_init(void);
static inline u32 c5_crc32c_byte(u32 c, u32 b) { return g_crc_tab[(c ^ b) & 255u] ^ (c >> 8); }

#endif
