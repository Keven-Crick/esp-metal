/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level RMT (0x60016000) TX+RX pulse/protocol engine for ESP32-S3 and ESP32-C3.
 * Supports internal GPIO-matrix loopback (0 external wires), NEC 32-bit IR @ 1 MHz (1 us),
 * WS2812B 24-bit RGB @ 40 MHz (25 ns) and 10 MHz (100 ns), and muted fail-closed controls. */
#ifndef EBM_RMT_HW_H
#define EBM_RMT_HW_H

#include "ebm_types.h"

/* Pack one 32-bit RMT symbol: { dur0[14:0], lvl0[15], dur1[30:16], lvl1[31] }. */
static inline u32 ebm_rmt_sym(u32 dur0, u32 lvl0, u32 dur1, u32 lvl1)
{
    return (dur0 & 0x7fffu) | ((lvl0 & 1u) << 15) |
           ((dur1 & 0x7fffu) << 16) | ((lvl1 & 1u) << 31);
}

static inline u32 ebm_rmt_dur0(u32 w) { return w & 0x7fffu; }
static inline u32 ebm_rmt_lvl0(u32 w) { return (w >> 15) & 1u; }
static inline u32 ebm_rmt_dur1(u32 w) { return (w >> 16) & 0x7fffu; }
static inline u32 ebm_rmt_lvl1(u32 w) { return (w >> 31) & 1u; }

typedef struct {
    u32 payload;
    u32 lead_h;
    u32 lead_l;
    u32 b0_l_min;
    u32 b0_l_max;
    u32 b1_l_min;
    u32 b1_l_max;
    u32 mark_min;
    u32 mark_max;
    u32 rx_syms;
    int checksum_ok;
} ebm_nec_result_t;

typedef struct {
    u32 rgb24;
    u32 t0h_min, t0h_max;
    u32 t0l_min, t0l_max;
    u32 t1h_min, t1h_max;
    u32 t1l_min, t1l_max;
    u32 rx_syms;
} ebm_ws2812_result_t;

/* Pure C99 protocol encoders/decoders (tested on both host ASan+UBSan and physical silicon). */
u32 ebm_rmt_nec_encode(u32 payload, u32 *out_syms, u32 max_syms);
int ebm_rmt_nec_decode(const u32 *rx_syms, u32 n_rx, ebm_nec_result_t *res);

u32 ebm_rmt_ws2812_encode(u32 rgb24, u32 t0h, u32 t0l, u32 t1h, u32 t1l,
                          u32 *out_syms, u32 max_syms);
int ebm_rmt_ws2812_decode(const u32 *rx_syms, u32 n_rx, u32 high_thr,
                          ebm_ws2812_result_t *res);

/* Hardware TX->RX internal GPIO-matrix loopback transaction (S3 & C3).
 * Source clock = APB 80 MHz; channel tick = 80 MHz / div_cnt.
 * If mute_tx != 0, arms RX identically for mute_wait_us without firing TX (fail-closed control).
 * Returns 1 on clean completion (TX+RX end for active, 0 errors/0 syms for muted), 0 on error. */
int ebm_rmt_loopback_xfer(u32 pin, u32 div_cnt, u32 idle_thres,
                          const u32 *tx_syms, u32 n_tx,
                          u32 *rx_syms, u32 max_rx, u32 *out_rx_cnt,
                          u32 *out_int_raw, int mute_tx, u32 mute_wait_us);

#endif
