/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Portable freestanding C99 reference implementations of the four DSP kernels.
 * Zero float, zero heap, zero libgcc. Matches dsp/pie_kernels_s3.S bit-for-bit
 * across all signed 16-bit inputs [-32768, +32767]. */
#include "pie_kernels.h"

static inline i32 asr15_i32(i32 v)
{
    if (v >= 0) return (i32)((u32)v >> 15);
    return (i32)(~((~(u32)v) >> 15));
}

static inline i64 asr15_i64(i64 v)
{
    if (v >= 0) return (i64)((u64)v >> 15);
    return (i64)(~((~(u64)v) >> 15));
}

static inline i16 sat16_i32(i32 v)
{
    if (v > 32767) return (i16)32767;
    if (v < -32768) return (i16)-32768;
    return (i16)v;
}

static inline i16 sat16_i64(i64 v)
{
    if (v > 32767) return (i16)32767;
    if (v < -32768) return (i16)-32768;
    return (i16)v;
}

i64 ebm_c99_dot_i16(const i16 *a, const i16 *b, u32 n)
{
    if (!a || !b || n == 0u) return 0;
    i64 sum = 0;
    for (u32 i = 0u; i < n; ++i) {
        sum += (i64)((i32)a[i] * (i32)b[i]);
    }
    return sum;
}

void ebm_c99_fir_q15(const i16 *x, const i16 *h, i16 *y, u32 n_out, u32 n_taps)
{
    if (!x || !h || !y || n_out == 0u) return;
    for (u32 i = 0u; i < n_out; ++i) {
        i64 acc = 16384; /* +0.5 LSB rounding before >> 15 */
        const i16 *xi = x + i;
        for (u32 k = 0u; k < n_taps; ++k) {
            acc += (i64)((i32)xi[k] * (i32)h[k]);
        }
        y[i] = sat16_i64(asr15_i64(acc));
    }
}

void ebm_c99_cmag2_i16(const i16 *iq, u32 *out_mag2, u32 n_pairs)
{
    if (!iq || !out_mag2 || n_pairs == 0u) return;
    for (u32 k = 0u; k < n_pairs; ++k) {
        i32 re = (i32)iq[2u * k + 0u];
        i32 im = (i32)iq[2u * k + 1u];
        out_mag2[k] = (u32)(re * re) + (u32)(im * im);
    }
}

void ebm_c99_window_q15(const i16 *in, const i16 *win, i16 *out, u32 n)
{
    if (!in || !win || !out || n == 0u) return;
    for (u32 i = 0u; i < n; ++i) {
        i32 p = (i32)in[i] * (i32)win[i];
        out[i] = sat16_i32(asr15_i32(p));
    }
}

/* On non-S3 chips and host test builds, ebm_pie_* dispatch to the exact C99 reference.
 * On ESP32-S3 bare-metal, ebm_pie_* are implemented in hand-written PIE SIMD (pie_kernels_s3.S). */
#if !defined(S3) || defined(EBM_HOST)
i64 ebm_pie_dot_i16(const i16 *a, const i16 *b, u32 n)
{
    return ebm_c99_dot_i16(a, b, n);
}

void ebm_pie_fir_q15(const i16 *x, const i16 *h, i16 *y, u32 n_out, u32 n_taps)
{
    ebm_c99_fir_q15(x, h, y, n_out, n_taps);
}

/* Here the table only holds the taps. */
int ebm_pie_fir_prepare(void *table, const i16 *h, u32 n_taps)
{
    u32 *head = (u32 *)table;
    i16 *taps = (i16 *)table + 2u;
    if (!table || ((unsigned long)table & 15u) || !h || n_taps - 1u > 503u) return 0;
    *head = n_taps;
    for (u32 k = 0u; k < n_taps; ++k) taps[k] = h[k];
    return 1;
}

void ebm_pie_fir_run(void *table, const i16 *x, i16 *y, u32 n_out)
{
    const u32 n_taps = table ? *(const u32 *)table : 0u;
    if (n_taps) ebm_c99_fir_q15(x, (const i16 *)table + 2u, y, n_out, n_taps);
}

void ebm_pie_cmag2_i16(const i16 *iq, u32 *out_mag2, u32 n_pairs)
{
    ebm_c99_cmag2_i16(iq, out_mag2, n_pairs);
}

void ebm_pie_window_q15(const i16 *in, const i16 *win, i16 *out, u32 n)
{
    ebm_c99_window_q15(in, win, out, n);
}
#endif
