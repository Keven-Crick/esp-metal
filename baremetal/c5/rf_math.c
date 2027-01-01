/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Arithmetic for the receive-only radio of the ESP32-C5: tuning words, lock, power, and what may be written at all. */
#include "rf_rx.h"

/* ESP32-C5 dual-band RFPLL fractional-N SDM word calculation:
 *   f_q18 = (freq_mhz << 18) + (offset_khz << 18) / 1000
 *   2G mode (band_5g == 0, f_VCO = 3 * f_RF):       sdm = floor(3 * f_q18 / xtal_mhz) - 0x01000000
 *   5G mode (band_5g != 0, f_VCO = (4/3) * f_RF):   sdm = floor((4 * f_q18 / 3) / xtal_mhz) - 0x01000000
 * Integer divider N = (sdm >> 18) + 64, so f_VCO = xtal_mhz * (N + frac / 2^18).
 * Measured on one board: the chip ignores bit 0, so an odd word tunes to the frequency of the even word below it. */
u32 c5_rfpll_calc_sdm(u32 freq_mhz, i32 offset_khz, u32 xtal_mhz, u8 band_5g)
{
    if (xtal_mhz == 0u || freq_mhz == 0u) return 0u;
    i64 off_num = (i64)offset_khz * (1LL << 18);
    i32 off_q18;
    if (off_num >= 0) {
        off_q18 = (i32)ebm_udiv64_32((u64)off_num, 1000u);
    } else {
        off_q18 = -(i32)ebm_udiv64_32((u64)(-off_num), 1000u);
    }
    i64 fq18_s = ((i64)freq_mhz << 18) + (i64)off_q18;
    if (fq18_s <= 0) return 0u;
    u64 fq18 = (u64)fq18_s;
    u32 raw;
    if (band_5g) {
        /* floor(floor(4 * fq18 / 3) / xtal_mhz) */
        u32 div3 = ebm_udiv64_32(fq18 << 2, 3u);
        raw = div3 / xtal_mhz;
    } else {
        raw = ebm_udiv64_32(fq18 * 3ULL, xtal_mhz);
    }
    return raw - 0x01000000u;
}

u32 c5_rfpll_calc_vco_mhz_x10(u32 freq_mhz, u8 band_5g)
{
    if (band_5g) {
        /* f_VCO = (4/3) * f_RF => in 0.1 MHz units: (40 * f_RF + 1) / 3 */
        return (freq_mhz * 40u + 1u) / 3u;
    }
    /* f_VCO = 3 * f_RF => in 0.1 MHz units: 30 * f_RF */
    return freq_mhz * 30u;
}

/* On ESP32-C5 I2C_RFPLL (block 0x63), reg 11 values in [125..130] (0x7D..0x82)
 * indicate failed/midpoint VCO cap calibration (retry with flipped tm7). */
int c5_rfpll_cap_in_fail_band(u8 reg11)
{
    return (u8)(reg11 - 125u) <= 5u;
}

/* True VCO lock requires reg11 strictly inside (0, 237), outside 125..130 fail band,
 * and reg10 != 0x40 (railed/unlocked state). */
int c5_rfpll_is_locked(u8 reg10, u8 reg11)
{
    return (!c5_rfpll_cap_in_fail_band(reg11) &&
            reg11 > 0u && reg11 < 237u &&
            reg10 != 0x40u) ? 1 : 0;
}

/* Exact general-N DC-offset-subtracted RX AC power in 1/16th driver units (Q4):
 *   Hardware IQ estimator accumulates over denom = n_samples + 1 samples:
 *     sum_i = 64 * sum(I_k), sum_q = 64 * sum(Q_k), p_sum = sum(I_k^2 + Q_k^2) / 8.
 *   Therefore:
 *     16 * P_tot = floor(128 * p_sum / denom)
 *     16 * P_dc  = floor((sum_i^2 + sum_q^2) / (256 * denom^2))
 *   For denom == 4096 this reduces identically to (p_sum >> 5) - ((i^2 + q^2) >> 32). */
i32 c5_rx_calc_power_q4(i32 sum_i, i32 sum_q, u32 p_sum, u32 denom)
{
    if (denom == 0u || denom > 32768u) return 0;
    u32 p_tot_q4 = ebm_udiv64_32(((u64)p_sum) << 7, denom);
    i64 si = (i64)sum_i;
    i64 sq = (i64)sum_q;
    u64 iq2 = (u64)(si * si) + (u64)(sq * sq);
    u32 n2 = denom * denom; /* <= 2^30 for denom <= 32768 */
    u32 p_dc_q4 = ebm_udiv64_32(iq2 >> 8, n2);
    if (p_tot_q4 <= p_dc_q4) return 0;
    u32 diff = p_tot_q4 - p_dc_q4;
    return (diff > 0x7FFFFFFFu) ? 0x7FFFFFFF : (i32)diff;
}

/* The mean of c5_rx_calc_power_q4() over n windows of 2^m samples. It only needs two sums, sum_p of p_sum and sum_dc2 of
 * (sum_i^2 + sum_q^2) >> 8, so a loop that samples on a time grid never has to divide 64-bit numbers. */
u32 c5_rx_mean_power_q4(u64 sum_p, u64 sum_dc2, u32 m, u32 n)
{
    if (n == 0u || m > 15u) return 0u;
    u32 tot = ebm_udiv64_32((sum_p << 7) >> m, n);
    u32 dc  = ebm_udiv64_32(sum_dc2 >> (2u * m), n);
    return (tot > dc) ? tot - dc : 0u;
}

/* Rational harmonic / subharmonic LO planner for ESP32-C5:
 *   Target mixing relation: f_RF = (harm_num / harm_den) * f_LO
 *   => f_LO = f_RF * harm_den / harm_num.
 *   Checks whether resulting VCO (3 * f_LO on 2G, 4/3 * f_LO on 5G) falls inside the
 *   hardware-verified ESP32-C5 VCO lock span [6288.0, 8488.0] MHz (62880..84880 x 0.1 MHz). */
int c5_rfpll_plan_harmonic_khz(u32 rf_khz, u8 harm_num, u8 harm_den, u8 band_5g,
                               c5_harmonic_plan_t *out)
{
    if (!out || rf_khz == 0u || harm_num == 0u || harm_den == 0u) return 0;
    u64 lo_num = (u64)rf_khz * (u64)harm_den + (u64)(harm_num / 2u);
    u32 lo_khz = ebm_udiv64_32(lo_num, (u32)harm_num);
    u32 lo_mhz = lo_khz / 1000u;
    i32 lo_off = (i32)(lo_khz % 1000u);
    if (lo_off > 500) {
        lo_mhz += 1u;
        lo_off -= 1000;
    }
    u32 vco_x10;
    if (band_5g) {
        /* (4/3) * lo_khz / 100 = (4 * lo_khz + 150) / 300 */
        vco_x10 = ebm_udiv64_32((u64)lo_khz * 4ULL + 150ULL, 300u);
    } else {
        /* 3 * lo_khz / 100 = (3 * lo_khz + 50) / 100 */
        vco_x10 = ebm_udiv64_32((u64)lo_khz * 3ULL + 50ULL, 100u);
    }
    out->rf_khz      = rf_khz;
    out->lo_mhz      = lo_mhz;
    out->lo_off_khz  = lo_off;
    out->vco_mhz_x10 = vco_x10;
    out->sdm_word    = c5_rfpll_calc_sdm(lo_mhz, lo_off, XTAL_MHZ, band_5g);
    out->harm_num    = harm_num;
    out->harm_den    = harm_den;
    out->band_5g     = band_5g ? 1u : 0u;
    out->in_vco_span = (vco_x10 >= 62880u && vco_x10 <= 84880u) ? 1u : 0u;
    return (int)out->in_vco_span;
}

int c5_i2c_block_is_rx_safe(u8 block)
{
    if (block == C5_I2C_BLK_TXRF_FORBIDDEN || block == C5_I2C_BLK_TXTOP_FORBIDDEN) {
        return 0;
    }
    return (block == C5_I2C_BLK_ULP ||
            block == C5_I2C_BLK_RFPLL_SDM ||
            block == C5_I2C_BLK_CKGEN6G ||
            block == C5_I2C_BLK_BBPLL ||
            block == C5_I2C_BLK_CKGEN2G ||
            block == C5_I2C_BLK_SAR_ADC ||
            block == C5_I2C_BLK_BIAS ||
            block == C5_I2C_BLK_BBTOP);
}

int c5_pmu_rf_pwc_is_rx_safe(u32 val)
{
    return (val & (C5_PMU_XPD_TXRF_I2C_FORBIDDEN | C5_PMU_XPD_TC5G_I2C)) == 0u;
}
