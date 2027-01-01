/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Reusable ESP32-S3 Xtensa PIE 128-bit SIMD DSP kernels with exact portable C99 references.
 * Zero SDK, zero heap, zero libgcc. All PIE kernels match their C99 counterparts bit-for-bit
 * across the entire signed 16-bit domain [-32768, +32767], including rail-to-rail saturation
 * boundaries and arbitrary element counts. */
#ifndef EBM_PIE_KERNELS_H
#define EBM_PIE_KERNELS_H

#include "ebm_types.h"

/* Enable the ESP32-S3 PIE coprocessor on the calling CPU core (CPENABLE |= 9; rsync).
 * Must be called before invoking any ebm_pie_* kernel on ESP32-S3 bare-metal.
 * Safe no-op on non-S3 and host builds. */
static inline void ebm_pie_dsp_enable(void)
{
#if defined(S3) && !defined(EBM_HOST)
    u32 cp = 0u;
    __asm__ volatile ("rsr.cpenable %0" : "=a"(cp));
    __asm__ volatile ("wsr.cpenable %0; rsync" :: "a"(cp | 9u) : "memory");
#endif
}

/* 1. Exact signed 16-bit inner product -> 64-bit accumulator:
 *      sum_{i=0}^{n-1} (i64)a[i] * (i64)b[i]
 *    PIE path uses 40-bit ACCX chunked every 496 samples into 64 bits so even
 *    adversarial rail-to-rail (-32768 * -32768) streams of arbitrary length never saturate.
 *    16-byte aligned a and b take the 128-bit PIE fast path; unaligned or tail elements
 *    fall back seamlessly to exact scalar arithmetic. */
i64 ebm_c99_dot_i16(const i16 *a, const i16 *b, u32 n);
i64 ebm_pie_dot_i16(const i16 *a, const i16 *b, u32 n);

/* 2. Q15 FIR filter for any taps, symmetric or not, with rounding and saturation:
 *      y[i] = sat16((16384 + sum_{k=0}^{n_taps-1} (i64)x[i + k] * (i64)h[k]) >> 15)
 *    for i in [0, n_out). x must hold at least (n_out + n_taps - 1) samples; h holds n_taps
 *    coefficients in delay-line order (identical to impulse response for symmetric linear-phase
 *    FIRs; for asymmetric impulse response b[], pass h[k] = b[n_taps - 1 - k]).
 *    x, h and y can begin at any even address, and y can be the same buffer as x.
 *    The PIE path loads whole 16-byte words. If x does not begin or end on a 16-byte boundary, it also reads the other
 *    bytes of the word that holds the first or the last sample. They never change the result.
 *    With at least 8 results and up to 64 taps, it computes eight results at once. For that it makes a table on the stack,
 *    16 bytes for each tap and 480 more. Otherwise it computes one result at a time. That is fast for a 16-byte aligned h
 *    with 8 to 504 taps. For blocks with more than 64 taps, take ebm_pie_fir_run(). */
void ebm_c99_fir_q15(const i16 *x, const i16 *h, i16 *y, u32 n_out, u32 n_taps);
void ebm_pie_fir_q15(const i16 *x, const i16 *h, i16 *y, u32 n_out, u32 n_taps);

/*    The same filter with a table that you keep, for 1 to 504 taps. That is faster for short blocks and for more than 64 taps:
 *      static u8 table[EBM_PIE_FIR_TABLE(128)] __attribute__((aligned(16)));
 *      ebm_pie_fir_prepare(table, h, 128);    once. It returns 0 and does nothing if the table does not begin at 16 bytes,
 *                                             or if there are not 1 to 504 taps
 *      ebm_pie_fir_run(table, x, y, 256);     for each block, as above
 *    Two cores need a table each. */
#define EBM_PIE_FIR_TABLE(n_taps) (16u * ((n_taps) + 26u))
int ebm_pie_fir_prepare(void *table, const i16 *h, u32 n_taps);
void ebm_pie_fir_run(void *table, const i16 *x, i16 *y, u32 n_out);

/* 3. Exact unsigned 32-bit complex magnitude-squared for interleaved {I, Q} FFT bins:
 *      out_mag2[k] = (u32)(I_k * I_k) + (u32)(Q_k * Q_k),   k in [0, n_pairs)
 *    Exact across all 16-bit signed pairs including (-32768, -32768) -> 0x80000000u.
 *    PIE path widens 16x16->32 via EE.VMUL.S16 (SAR=0/16) + EE.VZIP.16 and uses a
 *    bias-and-XOR bijection (-0x40000000 each, EE.VADDS.S32, XOR 0x80000000) to avoid
 *    signed 32-bit saturation at 2^31. */
void ebm_c99_cmag2_i16(const i16 *iq, u32 *out_mag2, u32 n_pairs);
void ebm_pie_cmag2_i16(const i16 *iq, u32 *out_mag2, u32 n_pairs);

/* 4. Q15 window / elementwise multiply-shift with exact Q15 saturation:
 *      out[i] = sat16(((i32)in[i] * (i32)win[i]) >> 15),   i in [0, n)
 *    PIE path uses EE.VMUL.S16.LD.INCP (SAR=15) and saturates the sole wraparound input
 *    pair (-32768, -32768) -> +32767 via EE.VCMP.EQ.S16 + EE.XORQ.
 *    Safe for in-place out == in (and out == win). */
void ebm_c99_window_q15(const i16 *in, const i16 *win, i16 *out, u32 n);
void ebm_pie_window_q15(const i16 *in, const i16 *win, i16 *out, u32 n);

#endif
