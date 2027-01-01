/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Pure freestanding C99 math, CRC-32C and ADC statistics for ESP32-C5. Compiles cleanly both for RV32IMAC (-nostdlib -fno-builtin) and host ASan. */
#include "ebm_c5.h"

u32 ebm_udiv64_32(u64 num, u32 den)
{
    if (den == 0u) return 0u;
    u64 rem = 0u;
    u32 q = 0u;
    for (int bit = 63; bit >= 0; --bit) {
        rem = (rem << 1) | ((num >> bit) & 1u);
        if (bit < 32) q <<= 1;
        if (rem >= (u64)den) {
            rem -= (u64)den;
            if (bit < 32) q |= 1u;
            else return 0xFFFFFFFFu;
        }
    }
    return q;
}

u32 c5_crc32c(u32 c, const u8 *b, u32 n)
{
    while (n--) {
        c ^= *b++;
        for (int j = 0; j < 8; ++j) {
            c = (c >> 1) ^ ((0u - (c & 1u)) & 0x82f63b78u);
        }
    }
    return c;
}

int c5_sar_compute_stats(const u16 *samples, u32 count, u8 channel, c5_sar_stats_t *out)
{
    if (!samples || !out || count < 2u || count > 1024u || (count & (count - 1u)) != 0u) {
        return 0;
    }
    u32 shift = 0u;
    while ((1u << shift) < count) shift++;
    u16 mn = 0xFFFFu, mx = 0u;
    u32 sum = 0u;
    for (u32 i = 0u; i < count; ++i) {
        u16 s = samples[i] & 0x0FFFu;
        if (s < mn) mn = s;
        if (s > mx) mx = s;
        sum += (u32)s;
    }
    u32 mean_q8 = (sum << 8) >> shift;
    u64 sum_sq_q16 = 0u;
    for (u32 i = 0u; i < count; ++i) {
        i32 s_q8 = (i32)((u32)(samples[i] & 0x0FFFu) << 8);
        i64 d = (i64)s_q8 - (i64)mean_q8;
        sum_sq_q16 += (u64)(d * d);
    }
    u64 var_q8_64 = sum_sq_q16 >> (8u + shift);
    out->min_code = mn;
    out->max_code = mx;
    out->mean_q8 = mean_q8;
    out->var_q8 = (var_q8_64 > 0xFFFFFFFFu) ? 0xFFFFFFFFu : (u32)var_q8_64;
    out->count = count;
    out->channel = channel;
    out->valid = 1u;
    out->pad = 0u;
    return 1;
}

/* Default TSENS DAC=15 (0xF, offset=0): T(C) = 0.4386 * raw - 20.52 => in 0.01 C units */
i32 c5_tsens_raw_to_c_x100(u32 raw)
{
    return (i32)(((i64)raw * 4386LL - 205200LL) / 100LL);
}
