/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Strictly RX-only (tx_touched=0) hardware timing & passive beacon/pulse
 * arrival timestamping core. Zero float, zero heap, zero libc, zero libgcc, zero ROM calls. */
#include "rx_timing.h"

/* ---- Zero-libc / zero-libgcc pure-integer helpers ---- */

static void zero_bytes(void *dst, u32 n)
{
    volatile u8 *p = (volatile u8 *)dst;
    for (u32 i = 0u; i < n; ++i) p[i] = 0u;
}

static void copy_bytes(u8 *dst, const u8 *src, u32 n)
{
    for (u32 i = 0u; i < n; ++i) dst[i] = src[i];
}

static int eq_bytes(const u8 *a, const u8 *b, u32 n)
{
    for (u32 i = 0u; i < n; ++i) {
        if (a[i] != b[i]) return 0;
    }
    return 1;
}

static u64 u64_abs_i64(i64 v)
{
    if (v >= 0) return (u64)v;
    return (u64)(-(v + 1)) + 1ull;
}

static void u64_mul128(u64 a, u64 b, u64 *hi, u64 *lo)
{
    u64 a0 = (u32)a, a1 = a >> 32;
    u64 b0 = (u32)b, b1 = b >> 32;
    u64 p00 = a0 * b0;
    u64 p01 = a0 * b1;
    u64 p10 = a1 * b0;
    u64 p11 = a1 * b1;
    u64 mid = (p00 >> 32) + (u32)p01 + (u32)p10;
    *lo = (p00 & 0xffffffffull) | (mid << 32);
    *hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
}

static u64 u64_divmod(u64 num, u64 den, u64 *rem_out)
{
    if (den == 0ull) {
        if (rem_out) *rem_out = 0ull;
        return 0ull;
    }
    u64 q = 0ull, r = 0ull;
    for (int bit = 63; bit >= 0; --bit) {
        r = (r << 1) | ((num >> (u32)bit) & 1ull);
        if (r >= den) {
            r -= den;
            q |= (1ull << (u32)bit);
        }
    }
    if (rem_out) *rem_out = r;
    return q;
}

static void u128_add_u64(u64 *hi, u64 *lo, u64 v)
{
    u64 prev = *lo;
    *lo += v;
    if (*lo < prev) *hi += 1ull;
}

static u64 u128_div_u64_round(u64 hi, u64 lo, u64 den)
{
    if (den == 0ull) return 0ull;
    if (hi >= den) return 0xffffffffffffffffull;
    u64 rem = hi;
    u64 q = 0ull;
    for (int bit = 63; bit >= 0; --bit) {
        u64 carry = rem >> 63;
        rem = (rem << 1) | ((lo >> (u32)bit) & 1ull);
        if (carry || rem >= den) {
            rem -= den;
            q |= (1ull << (u32)bit);
        }
    }
    if (rem >= (den - rem) && q < 0xffffffffffffffffull) {
        q += 1ull;
    }
    return q;
}

/* Compute rounded (num * scale) / den as signed i32 (saturated), zero libgcc/overflow. */
static i32 ratio_to_i32_scaled(i64 num, u64 scale, u64 den)
{
    if (den == 0ull) return 0;
    int neg = (num < 0);
    u64 mag = u64_abs_i64(num);
    u64 hi = 0ull, lo = 0ull;
    u64_mul128(mag, scale, &hi, &lo);
    u64 q = u128_div_u64_round(hi, lo, den);
    if (q > 0x7fffffffull) q = 0x7fffffffull;
    return neg ? -(i32)q : (i32)q;
}

/* Per-sample magnitude cap guaranteeing count * lim^2 < INT64_MAX / 2 for any count >= 2. */
static u64 ols_mag_cap(u32 count)
{
    u64 max_sq = u64_divmod(0x3fffffffffffffffull, (u64)count, 0);
    u64 lim = 10000000ull;
    while (lim > 1ull && lim * lim > max_sq) lim >>= 1;
    return lim;
}

/* Compute rounded (sxy * 1e9 * 2^ys) / (sxx * 2^xs) in signed i32 (saturated)
 * without u64 wraparound or arbitrary shift clamps. */
static i32 ols_slope_ppm_x1000(i64 sxy, u64 sxx, u32 xs, u32 ys)
{
    if (sxx == 0ull) return 0;
    int neg = (sxy < 0);
    u64 mag = u64_abs_i64(sxy);
    u64 hi = 0ull, lo = 0ull;
    u64_mul128(mag, 1000000000ull, &hi, &lo);
    u64 den = sxx;

    if (xs > ys) {
        u32 d = xs - ys;
        while (d > 0u && (den >> 63) == 0ull) {
            den <<= 1;
            d -= 1u;
        }
        while (d > 0u && (hi != 0ull || lo != 0ull)) {
            lo = (lo >> 1) | (hi << 63);
            hi >>= 1;
            d -= 1u;
        }
    } else if (ys > xs) {
        u32 d = ys - xs;
        while (d > 0u) {
            if ((hi >> 63) != 0ull || hi >= den) {
                return neg ? -0x7fffffff : 0x7fffffff;
            }
            hi = (hi << 1) | (lo >> 63);
            lo <<= 1;
            d -= 1u;
        }
    }
    u64 q = u128_div_u64_round(hi, lo, den);
    if (q > 0x7fffffffull) q = 0x7fffffffull;
    return neg ? -(i32)q : (i32)q;
}

static i64 i64_add_u64_in_range(i64 base, u64 delta)
{
    if (base < 0) {
        u64 mag = u64_abs_i64(base);
        return (delta >= mag) ? (i64)(delta - mag) : -(i64)(mag - delta);
    }
    return base + (i64)delta;
}

static u32 u32_sat_u64(u64 v)
{
    return (v > 0xffffffffull) ? 0xffffffffu : (u32)v;
}

static u64 read_le64(const u8 *p)
{
    u64 v = 0ull;
    for (u32 i = 0u; i < 8u; ++i) {
        v |= ((u64)p[i]) << (8u * i);
    }
    return v;
}

/* ---- Pure IEEE 802.11 Beacon fixed-header parser (36 bytes, zero payload inspection) ---- */

int ebm_parse_wifi_beacon(const u8 *frame, u32 frame_len, ebm_beacon_hdr_t *out)
{
    if (!frame || !out || frame_len < 36u) return 0;
    zero_bytes(out, (u32)sizeof(*out));

    /* Frame Control octet 0: Version=00, Type=00 (Mgmt), Subtype=1000 (Beacon) => 0x80. */
    if (frame[0] != 0x80u) return 0;

    u16 bi = (u16)((u32)frame[32] | ((u32)frame[33] << 8));
    if (bi == 0u) return 0;

    copy_bytes(out->src_mac, frame + 10u, 6u);
    copy_bytes(out->bssid, frame + 16u, 6u);
    u16 seq_ctrl = (u16)((u32)frame[22] | ((u32)frame[23] << 8));
    out->seq_num = (u16)((seq_ctrl >> 4) & 0x0fffu);
    out->ap_tsf_us = read_le64(frame + 24u);
    out->beacon_interval_tu = bi;
    out->valid = 1u;
    out->tx_touched = 0u;
    return 1;
}

/* ---- 32-bit rx_ctrl.timestamp (1 us, wraps every 4294.967296 s) unwrapper ---- */

void ebm_ts32_unwrap_init(ebm_ts32_unwrap_t *u)
{
    if (!u) return;
    zero_bytes(u, (u32)sizeof(*u));
}

u64 ebm_ts32_unwrap_push(ebm_ts32_unwrap_t *u, u32 ts32_us)
{
    if (!u) return (u64)ts32_us;
    if (!u->inited) {
        u->inited = 1u;
        u->last_ts32 = ts32_us;
        u->high_us = (u64)ts32_us;
        return u->high_us;
    }
    /* Signed 32-bit difference handles rollover cleanly across 0xFFFFFFFF -> 0x00000000
     * for any inter-packet gap < 2^31 us (~35.79 min). */
    i32 delta = (i32)(ts32_us - u->last_ts32);
    u->last_ts32 = ts32_us;
    if (delta >= 0) {
        u->high_us += (u64)(u32)delta;
    } else {
        u64 back = (u64)(u32)(-(delta + 1)) + 1ull;
        u->high_us = (u->high_us >= back) ? (u->high_us - back) : 0ull;
    }
    return u->high_us;
}

/* ---- Per-AP passive OLS crystal-offset & jitter tracker ---- */

void ebm_ap_timing_init(ebm_ap_timing_t *st, const u8 bssid[6])
{
    if (!st) return;
    zero_bytes(st, (u32)sizeof(*st));
    st->magic = EBM_RX_TIMING_MAGIC;
    if (bssid) copy_bytes(st->bssid, bssid, 6u);
    ebm_ts32_unwrap_init(&st->unwrap);
    st->tx_touched = 0u;
}

static void ap_reanchor(ebm_ap_timing_t *st, u64 ap_tsf_us, u64 mac_us, u64 st52_ticks)
{
    st->win_count = 0u;
    st->win_head = 0u;
    st->bi_jit_count = 0u;
    st->bi_jit_head = 0u;
    st->ap_tsf0_us = ap_tsf_us;
    st->mac0_us = mac_us;
    st->st0_ticks = st52_ticks;
    st->min_st_minus_16mac = (i64)st52_ticks - (i64)(mac_us << 4);
    st->ppm_x1000 = 0;
    st->long_ppm_x1000 = 0;
    st->tsf_resid_mad_us = 0u;
    st->tsf_resid_max_us = 0u;
    st->bi_jitter_mad_us = 0u;
    st->bi_jitter_max_us = 0u;
    st->last_cb_jit_st = 0;
    st->max_cb_jit_st = 0u;
}

static void ap_recompute_ols(ebm_ap_timing_t *st)
{
    u32 n = st->win_count;
    if (n < 2u) {
        st->ppm_x1000 = 0;
        st->tsf_resid_mad_us = 0u;
        st->tsf_resid_max_us = 0u;
        return;
    }

    /* Oldest point in ring is win_oldest; anchor x and y relative to it to keep values small. */
    u32 oldest = (n < EBM_TIMING_WIN) ? 0u : st->win_head;
    u64 x0 = st->win[oldest].ap_tsf_us;
    u64 m0 = st->win[oldest].mac_us;

    u64 x_max = 0ull;
    i64 y_min = 0, y_max = 0;
    for (u32 i = 0u; i < n; ++i) {
        u32 idx = (oldest + i) % EBM_TIMING_WIN;
        u64 xi = st->win[idx].ap_tsf_us - x0;
        i64 yi = (i64)(st->win[idx].mac_us - m0) - (i64)xi;
        if (xi > x_max) x_max = xi;
        if (i == 0u || yi < y_min) y_min = yi;
        if (i == 0u || yi > y_max) y_max = yi;
    }
    if (x_max == 0ull) return;

    u64 sx_hi = 0ull, sx_lo = 0ull;
    u64 sy_hi = 0ull, sy_lo = 0ull;
    for (u32 i = 0u; i < n; ++i) {
        u32 idx = (oldest + i) % EBM_TIMING_WIN;
        u64 xi = st->win[idx].ap_tsf_us - x0;
        i64 yi = (i64)(st->win[idx].mac_us - m0) - (i64)xi;
        u128_add_u64(&sx_hi, &sx_lo, xi);
        u128_add_u64(&sy_hi, &sy_lo, (u64)yi - (u64)y_min);
    }

    u64 x_mean = u128_div_u64_round(sx_hi, sx_lo, (u64)n);
    u64 yrel_mean = u128_div_u64_round(sy_hi, sy_lo, (u64)n);
    i64 y_mean = i64_add_u64_in_range(y_min, yrel_mean);
    u64 y_span = (u64)y_max - (u64)y_min;

    u64 lim = ols_mag_cap(n);
    u32 xs = 0u, ys = 0u;
    while ((x_max >> xs) > lim && xs < 63u) xs++;
    while ((y_span >> ys) > lim && ys < 63u) ys++;

    u64 sxx = 0ull;
    i64 sxy = 0;
    for (u32 i = 0u; i < n; ++i) {
        u32 idx = (oldest + i) % EBM_TIMING_WIN;
        u64 xi = st->win[idx].ap_tsf_us - x0;
        i64 yi = (i64)(st->win[idx].mac_us - m0) - (i64)xi;
        i64 dx = (xi >= x_mean) ? (i64)((xi - x_mean) >> xs)
                                : -(i64)((x_mean - xi) >> xs);
        u64 yrel = (u64)yi - (u64)y_min;
        i64 dy = (yrel >= yrel_mean) ? (i64)((yrel - yrel_mean) >> ys)
                                     : -(i64)((yrel_mean - yrel) >> ys);
        sxx += (u64)(dx * dx);
        sxy += dx * dy;
    }
    if (sxx == 0ull) return;

    st->ppm_x1000 = ols_slope_ppm_x1000(sxy, sxx, xs, ys);

    /* Compute TSF residual jitter around OLS line y_hat = y_mean + slope * (x - x_mean). */
    u64 mad_sum = 0ull;
    u64 max_r = 0ull;
    i64 slope_m = (i64)st->ppm_x1000;
    for (u32 i = 0u; i < n; ++i) {
        u32 idx = (oldest + i) % EBM_TIMING_WIN;
        u64 xi = st->win[idx].ap_tsf_us - x0;
        i64 yi = (i64)(st->win[idx].mac_us - m0) - (i64)xi;
        i64 dx_full = (xi >= x_mean) ? (i64)(xi - x_mean) : -(i64)(x_mean - xi);
        /* pred_delta = (dx_full * slope_m) / 1e9 */
        int pneg = ((dx_full < 0) ^ (slope_m < 0)) ? 1 : 0;
        u64 phi = 0ull, plo = 0ull;
        u64_mul128(u64_abs_i64(dx_full), u64_abs_i64(slope_m), &phi, &plo);
        u64 pabs = u128_div_u64_round(phi, plo, 1000000000ull);
        i64 y_hat = y_mean + (pneg ? -(i64)pabs : (i64)pabs);
        u64 r = u64_abs_i64(yi - y_hat);
        mad_sum += r;
        if (r > max_r) max_r = r;
    }
    st->tsf_resid_mad_us = u32_sat_u64(u64_divmod(mad_sum, (u64)n, 0));
    st->tsf_resid_max_us = u32_sat_u64(max_r);
}

int ebm_ap_timing_push(ebm_ap_timing_t *st, const ebm_beacon_obs_t *obs)
{
    if (!st || !obs || st->magic != EBM_RX_TIMING_MAGIC) return 0;
    if (!obs->hdr.valid || obs->hdr.tx_touched != 0u || obs->tx_touched != 0u) return 0;
    if (st->valid && !eq_bytes(st->bssid, obs->hdr.bssid, 6u)) return 0;

    u64 mac_us = ebm_ts32_unwrap_push(&st->unwrap, obs->mac_ts32_us);
    u64 ap_tsf = obs->hdr.ap_tsf_us;
    u64 st52 = obs->st52_ticks & 0x000fffffffffffffull; /* 52-bit SYSTIMER mask */

    if (!st->valid) {
        copy_bytes(st->bssid, obs->hdr.bssid, 6u);
        st->valid = 1u;
        ap_reanchor(st, ap_tsf, mac_us, st52);
    } else {
        /* Reject duplicate or backward AP TSF, or detect AP reboot/step (>50 ms jump). */
        if (ap_tsf <= st->last_ap_tsf_us) {
            st->resets += 1u;
            ap_reanchor(st, ap_tsf, mac_us, st52);
        } else {
            u64 d_ap = ap_tsf - st->last_ap_tsf_us;
            u64 d_mac = (mac_us >= st->last_mac_us) ? (mac_us - st->last_mac_us) : 0ull;
            u64 step = (d_mac >= d_ap) ? (d_mac - d_ap) : (d_ap - d_mac);
            if (step > (u64)EBM_TIMING_STEP_GUARD_US) {
                st->resets += 1u;
                ap_reanchor(st, ap_tsf, mac_us, st52);
            } else {
                /* Beacon-interval contention jitter (deviation from nearest k * BI * 1024 us). */
                u64 bi_us = (u64)obs->hdr.beacon_interval_tu << 10;
                if (bi_us > 0ull && d_mac > 0ull) {
                    u64 rem = 0ull;
                    (void)u64_divmod(d_mac, bi_us, &rem);
                    u64 jit = (rem <= (bi_us - rem)) ? rem : (bi_us - rem);
                    st->bi_jit_ring[st->bi_jit_head] = u32_sat_u64(jit);
                    st->bi_jit_head = (st->bi_jit_head + 1u) % EBM_TIMING_WIN;
                    if (st->bi_jit_count < EBM_TIMING_WIN) st->bi_jit_count += 1u;

                    u64 jsum = 0ull;
                    u32 jmax = 0u;
                    for (u32 i = 0u; i < st->bi_jit_count; ++i) {
                        u32 v = st->bi_jit_ring[i];
                        jsum += v;
                        if (v > jmax) jmax = v;
                    }
                    st->bi_jitter_mad_us = u32_sat_u64(u64_divmod(jsum, (u64)st->bi_jit_count, 0));
                    st->bi_jitter_max_us = jmax;
                }
            }
        }
    }

    st->channel = obs->channel;
    st->phy_fmt = obs->phy_fmt;
    st->last_rssi = obs->rssi;
    st->last_noise_floor = obs->noise_floor;
    st->beacon_interval_tu = obs->hdr.beacon_interval_tu;
    st->last_seq = obs->hdr.seq_num;
    st->last_ap_tsf_us = ap_tsf;
    st->last_mac_us = mac_us;
    st->last_st52_ticks = st52;
    st->count += 1u;
    st->tx_touched = 0u;

    /* Lock MAC 1 us domain to SYSTIMER 16 MHz domain via minimum-delay lower envelope. */
    i64 st_minus_16mac = (i64)st52 - (i64)(mac_us << 4);
    if (st->win_count == 0u || st_minus_16mac < st->min_st_minus_16mac) {
        st->min_st_minus_16mac = st_minus_16mac;
    }
    i64 cb_jit = st_minus_16mac - st->min_st_minus_16mac;
    st->last_cb_jit_st = (cb_jit > 0x7fffffffll) ? 0x7fffffff : (i32)cb_jit;
    if (cb_jit > 0 && (u64)cb_jit > (u64)st->max_cb_jit_st) {
        st->max_cb_jit_st = u32_sat_u64((u64)cb_jit);
    }

    /* Push into sliding OLS ring buffer. */
    st->win[st->win_head].ap_tsf_us = ap_tsf;
    st->win[st->win_head].mac_us = mac_us;
    st->win[st->win_head].st52_ticks = st52;
    st->win_head = (st->win_head + 1u) % EBM_TIMING_WIN;
    if (st->win_count < EBM_TIMING_WIN) st->win_count += 1u;

    /* Update long-baseline endpoint slope when >= 1 second elapsed since segment anchor. */
    u64 span_ap = ap_tsf - st->ap_tsf0_us;
    if (span_ap >= 1000000ull) {
        i64 y_end = (i64)(mac_us - st->mac0_us) - (i64)span_ap;
        st->long_ppm_x1000 = ratio_to_i32_scaled(y_end, 1000000000ull, span_ap);
    }

    ap_recompute_ols(st);
    return 1;
}

u64 ebm_ap_timing_locked_st52(const ebm_ap_timing_t *st, u64 unwrapped_mac_us)
{
    if (!st || !st->valid) return 0ull;
    i64 locked = (i64)(unwrapped_mac_us << 4) + st->min_st_minus_16mac;
    return (locked > 0) ? ((u64)locked & 0x000fffffffffffffull) : 0ull;
}

/* ---- Multi-board Observatory passive alignment ---- */

int ebm_observatory_align_pair(const ebm_obs_pair_t *pairs, u32 count, ebm_obs_align_t *out)
{
    if (!pairs || !out || count < 2u) return 0;
    zero_bytes(out, (u32)sizeof(*out));

    u64 a0 = pairs[0].board_a_st52;
    u64 b0 = pairs[0].board_b_st52;
    u64 x_max = 0ull;
    i64 y_min = 0, y_max = 0;

    for (u32 i = 0u; i < count; ++i) {
        if (pairs[i].board_a_st52 < a0 || pairs[i].board_b_st52 < b0) return 0;
        u64 xi = pairs[i].board_a_st52 - a0;
        i64 yi = (i64)(pairs[i].board_b_st52 - b0) - (i64)xi;
        if (xi > x_max) x_max = xi;
        if (i == 0u || yi < y_min) y_min = yi;
        if (i == 0u || yi > y_max) y_max = yi;
    }
    if (x_max == 0ull) return 0;

    u64 sx_hi = 0ull, sx_lo = 0ull;
    u64 sy_hi = 0ull, sy_lo = 0ull;
    for (u32 i = 0u; i < count; ++i) {
        u64 xi = pairs[i].board_a_st52 - a0;
        i64 yi = (i64)(pairs[i].board_b_st52 - b0) - (i64)xi;
        u128_add_u64(&sx_hi, &sx_lo, xi);
        u128_add_u64(&sy_hi, &sy_lo, (u64)yi - (u64)y_min);
    }

    u64 x_mean = u128_div_u64_round(sx_hi, sx_lo, (u64)count);
    u64 yrel_mean = u128_div_u64_round(sy_hi, sy_lo, (u64)count);
    i64 y_mean = i64_add_u64_in_range(y_min, yrel_mean);
    u64 y_span = (u64)y_max - (u64)y_min;

    u64 lim = ols_mag_cap(count);
    u32 xs = 0u, ys = 0u;
    while ((x_max >> xs) > lim && xs < 63u) xs++;
    while ((y_span >> ys) > lim && ys < 63u) ys++;

    u64 sxx = 0ull;
    i64 sxy = 0;
    for (u32 i = 0u; i < count; ++i) {
        u64 xi = pairs[i].board_a_st52 - a0;
        i64 yi = (i64)(pairs[i].board_b_st52 - b0) - (i64)xi;
        i64 dx = (xi >= x_mean) ? (i64)((xi - x_mean) >> xs)
                                : -(i64)((x_mean - xi) >> xs);
        u64 yrel = (u64)yi - (u64)y_min;
        i64 dy = (yrel >= yrel_mean) ? (i64)((yrel - yrel_mean) >> ys)
                                     : -(i64)((yrel_mean - yrel) >> ys);
        sxx += (u64)(dx * dx);
        sxy += dx * dy;
    }
    if (sxx == 0ull) return 0;

    i32 rel_ppm = ols_slope_ppm_x1000(sxy, sxx, xs, ys);

    /* Intercept at x=0: y_0 = y_mean - slope * x_mean. */
    i64 slope_m = (i64)rel_ppm;
    u64 ihi = 0ull, ilo = 0ull;
    u64_mul128(x_mean, u64_abs_i64(slope_m), &ihi, &ilo);
    u64 sx_abs = u128_div_u64_round(ihi, ilo, 1000000000ull);
    i64 y0_rel = y_mean - ((slope_m < 0) ? -(i64)sx_abs : (i64)sx_abs);

    /* Residual MAD & max converted from SYSTIMER ticks (62.5 ns = 125/2 ns) to ns. */
    u64 rsum_hi = 0ull, rsum_lo = 0ull, rmax = 0ull;
    for (u32 i = 0u; i < count; ++i) {
        u64 xi = pairs[i].board_a_st52 - a0;
        i64 yi = (i64)(pairs[i].board_b_st52 - b0) - (i64)xi;
        i64 dx_full = (xi >= x_mean) ? (i64)(xi - x_mean) : -(i64)(x_mean - xi);
        int pneg = ((dx_full < 0) ^ (slope_m < 0)) ? 1 : 0;
        u64 phi = 0ull, plo = 0ull;
        u64_mul128(u64_abs_i64(dx_full), u64_abs_i64(slope_m), &phi, &plo);
        u64 pabs = u128_div_u64_round(phi, plo, 1000000000ull);
        i64 y_hat = y_mean + (pneg ? -(i64)pabs : (i64)pabs);
        u64 r_ticks = u64_abs_i64(yi - y_hat);
        /* ticks * 62.5 ns = (ticks * 125 + 1) >> 1 */
        u64 r_ns = (r_ticks * 125ull + 1ull) >> 1;
        u128_add_u64(&rsum_hi, &rsum_lo, r_ns);
        if (r_ns > rmax) rmax = r_ns;
    }

    out->offset_st52_at_t0 = ((i64)b0 - (i64)a0) + y0_rel;
    out->rel_ppm_x1000 = rel_ppm;
    out->resid_mad_ns = u32_sat_u64(u128_div_u64_round(rsum_hi, rsum_lo, (u64)count));
    out->resid_max_ns = u32_sat_u64(rmax);
    out->pairs_used = count;
    out->valid = 1u;
    out->tx_touched = 0u;
    return 1;
}

/* ---- Zero-libc TIME1 report formatter ---- */

typedef struct {
    char *buf;
    u32 pos;
    u32 cap;
} fmt_t;

static void fmt_ch(fmt_t *f, char c)
{
    if (f->pos + 1u < f->cap) f->buf[f->pos++] = c;
}

static void fmt_str(fmt_t *f, const char *s)
{
    if (!s) return;
    while (*s) fmt_ch(f, *s++);
}

static void fmt_u64(fmt_t *f, u64 v)
{
    char tmp[24];
    u32 n = 0u;
    if (v == 0ull) {
        fmt_ch(f, '0');
        return;
    }
    while (v > 0ull && n < 24u) {
        u64 rem = 0ull;
        v = u64_divmod(v, 10ull, &rem);
        tmp[n++] = (char)('0' + (u32)rem);
    }
    while (n > 0u) fmt_ch(f, tmp[--n]);
}

static void fmt_i64(fmt_t *f, i64 v)
{
    if (v < 0) {
        fmt_ch(f, '-');
        fmt_u64(f, u64_abs_i64(v));
    } else {
        fmt_u64(f, (u64)v);
    }
}

static void fmt_hex2(fmt_t *f, u8 b)
{
    static const char hx[] = "0123456789abcdef";
    fmt_ch(f, hx[(b >> 4) & 0x0fu]);
    fmt_ch(f, hx[b & 0x0fu]);
}

u32 ebm_timing_format_line(const ebm_ap_timing_t *st, const char *chip_tag,
                           char out[EBM_TIMING_LINE_MAX])
{
    if (!st || !out) return 0u;
    fmt_t f = { out, 0u, EBM_TIMING_LINE_MAX };
    fmt_str(&f, "TIME1 chip=");
    fmt_str(&f, chip_tag ? chip_tag : "unknown");
    fmt_str(&f, " bssid=");
    for (u32 i = 0u; i < 6u; ++i) {
        if (i) fmt_ch(&f, ':');
        fmt_hex2(&f, st->bssid[i]);
    }
    fmt_str(&f, " ch=");        fmt_u64(&f, st->channel);
    fmt_str(&f, " seq=");       fmt_u64(&f, st->last_seq);
    fmt_str(&f, " rssi=");      fmt_i64(&f, st->last_rssi);
    fmt_str(&f, " ap_tsf=");    fmt_u64(&f, st->last_ap_tsf_us);
    fmt_str(&f, " mac_us=");    fmt_u64(&f, st->last_mac_us);
    fmt_str(&f, " st52=");      fmt_u64(&f, st->last_st52_ticks);
    fmt_str(&f, " ppm_m=");     fmt_i64(&f, st->ppm_x1000);
    fmt_str(&f, " tsf_mad=");   fmt_u64(&f, st->tsf_resid_mad_us);
    fmt_str(&f, " bi_mad=");    fmt_u64(&f, st->bi_jitter_mad_us);
    fmt_str(&f, " cb_jit_st="); fmt_i64(&f, st->last_cb_jit_st);
    fmt_str(&f, " n=");         fmt_u64(&f, st->count);
    fmt_str(&f, " tx=0\n");
    out[f.pos] = '\0';
    return f.pos;
}

/* ---- Deterministic 5-scene self-check (bit-exact on PC and C3/S3/C5/C6 silicon) ---- */

static u32 fnv1a_bytes(u32 h, const u8 *p, u32 n)
{
    for (u32 i = 0u; i < n; ++i) {
        h ^= (u32)p[i];
        h *= 16777619u;
    }
    return h;
}

static u32 fnv1a_u32(u32 h, u32 v)
{
    u8 b[4] = { (u8)v, (u8)(v >> 8), (u8)(v >> 16), (u8)(v >> 24) };
    return fnv1a_bytes(h, b, 4u);
}

static void build_synth_beacon(u8 frame[36], const u8 bssid[6], u16 seq,
                               u64 ap_tsf_us, u16 bi_tu)
{
    zero_bytes(frame, 36u);
    frame[0] = 0x80u; /* Beacon */
    for (u32 i = 4u; i < 10u; ++i) frame[i] = 0xffu; /* DA = broadcast */
    copy_bytes(frame + 10u, bssid, 6u);              /* SA */
    copy_bytes(frame + 16u, bssid, 6u);              /* BSSID */
    u16 sc = (u16)((seq & 0x0fffu) << 4);
    frame[22] = (u8)(sc & 0xffu);
    frame[23] = (u8)(sc >> 8);
    for (u32 i = 0u; i < 8u; ++i) frame[24u + i] = (u8)(ap_tsf_us >> (8u * i));
    frame[32] = (u8)(bi_tu & 0xffu);
    frame[33] = (u8)(bi_tu >> 8);
    frame[34] = 0x01u; /* ESS capability */
}

int ebm_rx_timing_self_check(ebm_rx_timing_check_t *out)
{
    if (!out) return 0;
    zero_bytes(out, (u32)sizeof(*out));

    static const u8 bssid0[6] = { 0x02u, 0x45u, 0x53u, 0x50u, 0x10u, 0x46u };
    ebm_ap_timing_t tr;
    ebm_beacon_obs_t obs;
    u8 raw[36];
    char line_buf[EBM_TIMING_LINE_MAX];
    u32 hash = 2166136261u;
    u32 mask = 0u;

    /* Scene 0: +25.000 ppm local crystal with 0..2400 us CSMA/CA contention jitter.
     * AP TSF cancels CSMA/CA; BI jitter exposes it. */
    ebm_ap_timing_init(&tr, bssid0);
    u32 prng = 0x51a7c0deu;
    u64 base_tsf = 1000000000ull;
    u64 base_mac = 50000000ull;
    u64 base_st = (base_mac << 4) + 12000ull;
    for (u32 k = 0u; k < 64u; ++k) {
        prng ^= prng << 13; prng ^= prng >> 17; prng ^= prng << 5;
        u64 csma_defer = (u64)(prng % 2400u);
        u64 ap_tsf = base_tsf + (u64)k * 102400ull + csma_defer;
        u64 dt_ap = ap_tsf - base_tsf;
        /* +25 ppm => +25 us per 1,000,000 us (rounded) */
        u64 drift_us = u64_divmod(dt_ap * 25ull + 500000ull, 1000000ull, 0);
        u64 mac_u64 = base_mac + dt_ap + drift_us;
        u32 cb_spike_st = (prng >> 16) % 320u; /* 0..20 us FreeRTOS dispatch jitter */
        build_synth_beacon(raw, bssid0, (u16)(100u + k), ap_tsf, 100u);
        zero_bytes(&obs, (u32)sizeof(obs));
        (void)ebm_parse_wifi_beacon(raw, 36u, &obs.hdr);
        obs.mac_ts32_us = (u32)mac_u64;
        obs.st52_ticks = (mac_u64 << 4) + 12000ull + (u64)cb_spike_st;
        obs.channel = 6u;
        obs.rssi = -52;
        obs.noise_floor = -95;
        (void)ebm_ap_timing_push(&tr, &obs);
    }
    u32 llen = ebm_timing_format_line(&tr, "check", line_buf);
    hash = fnv1a_bytes(hash, (const u8 *)line_buf, llen);
    out->scene0_ppm_x1000 = tr.ppm_x1000;
    out->scene0_tsf_mad_us = tr.tsf_resid_mad_us;
    out->scene0_bi_mad_us = tr.bi_jitter_mad_us;
    if (tr.ppm_x1000 >= 24900 && tr.ppm_x1000 <= 25100 &&
        tr.tsf_resid_mad_us <= 1u && tr.bi_jitter_mad_us >= 200u &&
        tr.tx_touched == 0u) {
        mask |= (1u << 0);
    }

    /* Scene 1: -42.500 ppm across 32-bit rx_ctrl.timestamp wrap (0xFFFFF800 -> 0x00600000). */
    ebm_ap_timing_init(&tr, bssid0);
    u64 wrap_start = 0xfffff800ull;
    for (u32 k = 0u; k < 64u; ++k) {
        u64 dt_ap = (u64)k * 102400ull;
        u64 ap_tsf = 5000000ull + dt_ap;
        u64 drift_us = u64_divmod(dt_ap * 425ull + 5000000ull, 10000000ull, 0);
        u64 mac_u64 = wrap_start + dt_ap - drift_us;
        build_synth_beacon(raw, bssid0, (u16)(200u + k), ap_tsf, 100u);
        zero_bytes(&obs, (u32)sizeof(obs));
        (void)ebm_parse_wifi_beacon(raw, 36u, &obs.hdr);
        obs.mac_ts32_us = (u32)(mac_u64 & 0xffffffffull);
        obs.st52_ticks = (mac_u64 << 4) + 8000ull;
        obs.channel = 1u;
        obs.rssi = -60;
        (void)ebm_ap_timing_push(&tr, &obs);
    }
    hash = fnv1a_u32(hash, (u32)tr.ppm_x1000);
    hash = fnv1a_u32(hash, tr.tsf_resid_mad_us);
    out->scene1_ppm_x1000 = tr.ppm_x1000;
    if (tr.ppm_x1000 >= -42600 && tr.ppm_x1000 <= -42400 &&
        tr.tsf_resid_mad_us <= 1u && tr.last_mac_us > 0x100000000ull &&
        tr.resets == 0u) {
        mask |= (1u << 1);
    }

    /* Scene 2: AP TSF reboot mid-stream (jump back to 10000 us) cleanly re-anchors. */
    ebm_ap_timing_init(&tr, bssid0);
    for (u32 k = 0u; k < 20u; ++k) {
        u64 ap_tsf = (k < 10u) ? (90000000ull + (u64)k * 102400ull)
                               : (10000ull + (u64)(k - 10u) * 102400ull);
        u64 mac_u64 = 1000000ull + (u64)k * 102400ull;
        build_synth_beacon(raw, bssid0, (u16)k, ap_tsf, 100u);
        zero_bytes(&obs, (u32)sizeof(obs));
        (void)ebm_parse_wifi_beacon(raw, 36u, &obs.hdr);
        obs.mac_ts32_us = (u32)mac_u64;
        obs.st52_ticks = mac_u64 << 4;
        obs.channel = 11u;
        (void)ebm_ap_timing_push(&tr, &obs);
    }
    hash = fnv1a_u32(hash, tr.resets);
    hash = fnv1a_u32(hash, tr.win_count);
    out->scene2_resets = tr.resets;
    if (tr.resets == 1u && tr.win_count == 10u && tr.ppm_x1000 >= -100 && tr.ppm_x1000 <= 100) {
        mask |= (1u << 2);
    }

    /* Scene 3: Multi-board Observatory passive alignment (Board A +12 ppm, Board B -18 ppm => -30 ppm). */
    ebm_obs_pair_t pairs[32];
    u64 a_base = 800000000ull;
    i64 true_off = 12345678ll;
    for (u32 k = 0u; k < 32u; ++k) {
        u64 dt_us = (u64)k * 102400ull;
        /* Convert to 16 MHz SYSTIMER ticks quantized to 1 us (16 ticks) as from rx_ctrl.timestamp. */
        u64 da_us = dt_us + u64_divmod(dt_us * 12ull + 500000ull, 1000000ull, 0);
        u64 db_us = dt_us - u64_divmod(dt_us * 18ull + 500000ull, 1000000ull, 0);
        pairs[k].ap_tsf_us = 2000000ull + dt_us;
        pairs[k].board_a_st52 = a_base + (da_us << 4);
        pairs[k].board_b_st52 = (u64)((i64)a_base + true_off) + (db_us << 4);
    }
    ebm_obs_align_t al;
    int al_ok = ebm_observatory_align_pair(pairs, 32u, &al);
    hash = fnv1a_u32(hash, (u32)al.rel_ppm_x1000);
    hash = fnv1a_u32(hash, al.resid_mad_ns);
    hash = fnv1a_u32(hash, (u32)al.offset_st52_at_t0);
    out->scene3_rel_ppm_x1000 = al.rel_ppm_x1000;
    out->scene3_resid_mad_ns = al.resid_mad_ns;
    i64 off_err_ticks = al.offset_st52_at_t0 - true_off;
    if (al_ok && al.valid && al.tx_touched == 0u &&
        al.rel_ppm_x1000 >= -30200 && al.rel_ppm_x1000 <= -29800 &&
        u64_abs_i64(off_err_ticks) <= 16ull && al.resid_mad_ns <= 1000u) {
        mask |= (1u << 3);
    }

    /* Scene 4: Fail-closed parser & TX-guard rejection. */
    ebm_beacon_hdr_t bad_hdr;
    build_synth_beacon(raw, bssid0, 1u, 1000ull, 100u);
    raw[0] = 0x40u; /* Probe Request, NOT Beacon */
    int rej_type = !ebm_parse_wifi_beacon(raw, 36u, &bad_hdr);
    raw[0] = 0x80u;
    int rej_short = !ebm_parse_wifi_beacon(raw, 35u, &bad_hdr);
    raw[32] = 0u; raw[33] = 0u; /* BI = 0 invalid */
    int rej_bi = !ebm_parse_wifi_beacon(raw, 36u, &bad_hdr);
    obs.tx_touched = 1u;
    int rej_tx = !ebm_ap_timing_push(&tr, &obs);
    if (rej_type && rej_short && rej_bi && rej_tx) {
        mask |= (1u << 4);
    }
    hash = fnv1a_u32(hash, mask);

    (void)base_st;
    out->passed_mask = mask;
    out->hash = hash;
    out->tx_touched = 0u;
    return (mask == ((1u << EBM_RX_TIMING_CHECK_SCENES) - 1u)) ? 1 : 0;
}

/* ---- Zero-SDK Bare-Metal Hardware Timing Primitives (C3 / S3 / C5 / C6) ---- */

#if !defined(EBM_HOST) && (defined(C3) || defined(S3) || defined(C5) || defined(C6))

static inline void timing_fence(void)
{
#if defined(__riscv)
    __asm__ volatile("fence iorw, iorw" ::: "memory");
#else
    __asm__ volatile("memw" ::: "memory");
#endif
}

#if defined(C3)
#define RT_SYSTIMER_BASE  0x60023000u
#define RT_TIMG0_BASE     0x6001F000u
#define RT_USJ_FRAM_NUM   0x60043024u
#define RT_SYS_CLK_EN0    0x600C0010u
#define RT_SYS_RST_EN0    0x600C0018u
#elif defined(S3)
#define RT_SYSTIMER_BASE  0x60023000u
#define RT_TIMG0_BASE     0x6001F000u
#define RT_USJ_FRAM_NUM   0x60038024u
#define RT_SYS_CLK_EN0    0x600C0018u
#define RT_SYS_RST_EN0    0x600C0020u
#elif defined(C5)
#define RT_SYSTIMER_BASE  0x6000A000u
#define RT_TIMG0_BASE     0x60008000u
#define RT_USJ_FRAM_NUM   0x6000F024u
#define RT_PCR_ST_CONF    0x6009606Cu
#define RT_PCR_ST_FCLK    0x60096070u
#define RT_PCR_TG0_CONF   0x60096054u
#define RT_PCR_TG0_TCLK   0x60096058u
#define RT_TG0_CLK_SEL    2u /* PLL_F80M on ESP32-C5 (pcr_reg.h:637) */
#elif defined(C6)
#define RT_SYSTIMER_BASE  0x6000A000u
#define RT_TIMG0_BASE     0x60008000u
#define RT_USJ_FRAM_NUM   0x6000F024u
#define RT_PCR_ST_CONF    0x60096054u
#define RT_PCR_ST_FCLK    0x60096058u
#define RT_PCR_TG0_CONF   0x6009603Cu
#define RT_PCR_TG0_TCLK   0x60096040u
#define RT_TG0_CLK_SEL    1u /* PLL_F80M on ESP32-C6 (timer_ll.h:78) */
#endif

#define RT_ST_CONF        (RT_SYSTIMER_BASE + 0x00u)
#define RT_ST_UNIT0_OP    (RT_SYSTIMER_BASE + 0x04u)
#define RT_ST_UNIT0_HI    (RT_SYSTIMER_BASE + 0x40u)
#define RT_ST_UNIT0_LO    (RT_SYSTIMER_BASE + 0x44u)

#define RT_TG0_T0CONFIG   (RT_TIMG0_BASE + 0x00u)
#define RT_TG0_T0LO       (RT_TIMG0_BASE + 0x04u)
#define RT_TG0_T0HI       (RT_TIMG0_BASE + 0x08u)
#define RT_TG0_T0UPDATE   (RT_TIMG0_BASE + 0x0Cu)
#define RT_TG0_T0LOADLO   (RT_TIMG0_BASE + 0x18u)
#define RT_TG0_T0LOADHI   (RT_TIMG0_BASE + 0x1Cu)
#define RT_TG0_T0LOAD     (RT_TIMG0_BASE + 0x20u)
#define RT_TG0_REGCLK     (RT_TIMG0_BASE + 0xFCu)

int ebm_rx_timing_hw_init(void)
{
#if defined(C3) || defined(S3)
    /* Enable SYSTIMER (BIT29) and TIMG0 (BIT13) APB clocks, release reset. */
    EBM_REG(RT_SYS_CLK_EN0) |= EBM_BIT(29) | EBM_BIT(13);
    EBM_REG(RT_SYS_RST_EN0) &= ~(EBM_BIT(29) | EBM_BIT(13));
    timing_fence();
#else
    /* C5 / C6: enable SYSTIMER on XTAL (-> fixed 16 MHz) and TIMG0 T0 on PLL_F80M. */
    EBM_REG(RT_PCR_ST_CONF) = (EBM_REG(RT_PCR_ST_CONF) | EBM_BIT(0)) & ~EBM_BIT(1);
    EBM_REG(RT_PCR_ST_FCLK) = (EBM_REG(RT_PCR_ST_FCLK) & ~EBM_BIT(20)) | EBM_BIT(22);
    EBM_REG(RT_PCR_TG0_CONF) = (EBM_REG(RT_PCR_TG0_CONF) | EBM_BIT(0)) & ~EBM_BIT(1);
    EBM_REG(RT_PCR_TG0_TCLK) = (EBM_REG(RT_PCR_TG0_TCLK) & ~(3u << 20)) |
                               (RT_TG0_CLK_SEL << 20) | EBM_BIT(22);
    timing_fence();
#endif

    /* SYSTIMER: CLK_EN (BIT31) | UNIT0_WORK_EN (BIT30), never stall UNIT0. */
    EBM_REG(RT_ST_CONF) = (EBM_REG(RT_ST_CONF) | EBM_BIT(31) | EBM_BIT(30)) &
                          ~(EBM_BIT(28) | EBM_BIT(27));

    /* TIMG0 T0: 54-bit up-counter at 80 MHz / 2 = 40 MHz (25.0 ns/tick). */
#if defined(C3) || defined(C6)
    EBM_REG(RT_TG0_REGCLK) |= EBM_BIT(31) | EBM_BIT(30);
#elif defined(S3)
    EBM_REG(RT_TG0_REGCLK) |= EBM_BIT(31);
#endif
    EBM_REG(RT_TG0_T0CONFIG) = (2u << 13) | EBM_BIT(12) | EBM_BIT(30); /* div=2, rst, up, off */
    EBM_REG(RT_TG0_T0LOADLO) = 0u;
    EBM_REG(RT_TG0_T0LOADHI) = 0u;
    EBM_REG(RT_TG0_T0LOAD) = 1u;
    timing_fence();
    EBM_REG(RT_TG0_T0CONFIG) = (2u << 13) | EBM_BIT(30) | EBM_BIT(31); /* div=2, up, EN=1 */
    timing_fence();

    u64 t = 0ull;
    return ebm_rx_timing_read_systimer52(&t) && ebm_rx_timing_read_timg0_54(&t);
}

int ebm_rx_timing_read_systimer52(u64 *out_ticks)
{
    if (!out_ticks) return 0;
    EBM_REG(RT_ST_UNIT0_OP) = EBM_BIT(30); /* TIMER_UNIT0_UPDATE */
    timing_fence();
    u32 t0 = cycles();
    u32 lim = (u32)CPU_MHZ * 200u; /* 200 us fail-closed ceiling */
    while (!(EBM_REG(RT_ST_UNIT0_OP) & EBM_BIT(29))) {
        if ((u32)(cycles() - t0) >= lim) return 0;
    }
    /* LO/HI/LO loop prevents torn reads if an ISR also updates SYSTIMER. */
    u32 lo = EBM_REG(RT_ST_UNIT0_LO);
    u32 hi = 0u;
    for (u32 tries = 0u; tries < 8u; ++tries) {
        hi = EBM_REG(RT_ST_UNIT0_HI) & 0x000fffffu;
        u32 lo2 = EBM_REG(RT_ST_UNIT0_LO);
        if (lo2 == lo) break;
        lo = lo2;
    }
    *out_ticks = ((u64)hi << 32) | (u64)lo;
    return 1;
}

int ebm_rx_timing_read_timg0_54(u64 *out_ticks)
{
    if (!out_ticks) return 0;
    EBM_REG(RT_TG0_T0UPDATE) = EBM_BIT(31);
    timing_fence();
    u32 t0 = cycles();
    u32 lim = (u32)CPU_MHZ * 200u;
    while (EBM_REG(RT_TG0_T0UPDATE) & EBM_BIT(31)) {
        if ((u32)(cycles() - t0) >= lim) return 0;
    }
    u32 lo = EBM_REG(RT_TG0_T0LO);
    u32 hi = EBM_REG(RT_TG0_T0HI) & 0x003fffffu; /* 54-bit counter: 32 LO + 22 HI */
    *out_ticks = ((u64)hi << 32) | (u64)lo;
    return 1;
}

int ebm_rx_timing_snapshot(ebm_hw_time_snap_t *out)
{
    if (!out) return 0;
    zero_bytes(out, (u32)sizeof(*out));
    out->cpu_cycles = cycles();
    out->st_ok = (u8)ebm_rx_timing_read_systimer52(&out->st52_ticks);
    out->tg0_ok = (u8)ebm_rx_timing_read_timg0_54(&out->tg0_54_ticks);
    out->usb_sof_frame = EBM_REG(RT_USJ_FRAM_NUM) & 0x07ffu;
    out->tx_touched = 0u;
    return (out->st_ok && out->tg0_ok);
}

int ebm_rx_timing_correlate_domains(u32 window_ms, ebm_domain_cal_t *out)
{
    if (!out) return 0;
    zero_bytes(out, (u32)sizeof(*out));
    if (window_ms < 1u || window_ms > 1000u) window_ms = 100u;

    u64 s0 = 0ull, s1 = 0ull, g0 = 0ull, g1 = 0ull;
    if (!ebm_rx_timing_read_systimer52(&s0) || !ebm_rx_timing_read_timg0_54(&g0)) return 0;
    u32 c0 = cycles();
    u64 target_st = (u64)window_ms * 16000ull; /* 16,000 SYSTIMER ticks/ms */
    u32 lim_cyc = (window_ms + 50u) * (u32)CPU_MHZ * 1000u;
    for (;;) {
        if (!ebm_rx_timing_read_systimer52(&s1)) return 0;
        if (s1 - s0 >= target_st) break;
        if ((u32)(cycles() - c0) >= lim_cyc) return 0;
    }
    u32 c1 = cycles();
    if (!ebm_rx_timing_read_timg0_54(&g1)) return 0;

    u64 dst = s1 - s0;
    u64 dtg = g1 - g0;
    u32 dcy = (u32)(c1 - c0);
    if (dst == 0ull) return 0;

    out->window_ms = window_ms;
    out->cpu_cyc_delta = dcy;
    out->st_ticks_delta = u32_sat_u64(dst);
    out->tg0_ticks_delta = u32_sat_u64(dtg);
    out->cpu_per_st_x100 = u32_sat_u64(u64_divmod((u64)dcy * 100ull + (dst >> 1), dst, 0));
    out->tg0_per_st_x100 = u32_sat_u64(u64_divmod(dtg * 100ull + (dst >> 1), dst, 0));
    out->valid = 1u;
    out->tx_touched = 0u;
    return 1;
}

int ebm_rx_timing_measure_usb_sof(u32 sof_frames, ebm_sof_cal_t *out)
{
    if (!out) return 0;
    zero_bytes(out, (u32)sizeof(*out));
    if (sof_frames < 8u || sof_frames > 2048u) sof_frames = 256u;

    /* Wait for first SOF edge to align to boundary (fail-closed if USB suspended/absent). */
    u32 f_prev = EBM_REG(RT_USJ_FRAM_NUM) & 0x07ffu;
    u32 t_wait = cycles();
    u32 edge_lim = (u32)CPU_MHZ * 10000u; /* 10 ms max per SOF edge */
    while ((EBM_REG(RT_USJ_FRAM_NUM) & 0x07ffu) == f_prev) {
        if ((u32)(cycles() - t_wait) >= edge_lim) return 0;
    }
    f_prev = EBM_REG(RT_USJ_FRAM_NUM) & 0x07ffu;

    u64 st_start = 0ull, st_prev = 0ull, st_now = 0ull;
    if (!ebm_rx_timing_read_systimer52(&st_start)) return 0;
    st_prev = st_start;

    u32 mn = 0xffffffffu, mx = 0u;
    for (u32 i = 0u; i < sof_frames; ++i) {
        t_wait = cycles();
        u32 f_cur;
        while ((f_cur = (EBM_REG(RT_USJ_FRAM_NUM) & 0x07ffu)) == f_prev) {
            if ((u32)(cycles() - t_wait) >= edge_lim) return 0;
        }
        if (!ebm_rx_timing_read_systimer52(&st_now)) return 0;
        u32 step = u32_sat_u64(st_now - st_prev);
        if (step < mn) mn = step;
        if (step > mx) mx = step;
        st_prev = st_now;
        f_prev = f_cur;
    }

    u64 meas = st_now - st_start;
    u64 nom = (u64)sof_frames * 16000ull; /* 1 ms * 16 MHz = 16,000 ticks per SOF */
    i64 diff = (i64)meas - (i64)nom;

    out->sof_frames = sof_frames;
    out->st_ticks_measured = meas;
    out->st_ticks_nominal = nom;
    out->ppm_x1000 = ratio_to_i32_scaled(diff, 1000000000ull, nom);
    out->min_frame_st = mn;
    out->max_frame_st = mx;
    out->valid = 1u;
    out->tx_touched = 0u;
    return 1;
}

#else

int ebm_rx_timing_hw_init(void) { return 0; }
int ebm_rx_timing_read_systimer52(u64 *out_ticks) { (void)out_ticks; return 0; }
int ebm_rx_timing_read_timg0_54(u64 *out_ticks) { (void)out_ticks; return 0; }
int ebm_rx_timing_snapshot(ebm_hw_time_snap_t *out) { (void)out; return 0; }
int ebm_rx_timing_correlate_domains(u32 window_ms, ebm_domain_cal_t *out)
{ (void)window_ms; (void)out; return 0; }
int ebm_rx_timing_measure_usb_sof(u32 sof_frames, ebm_sof_cal_t *out)
{ (void)sof_frames; (void)out; return 0; }

#endif
