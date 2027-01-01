/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Q15 Radix-2 DIT FFT (N=256 and N=1024) with ESP32-S3 PIE 128-bit SIMD
 * and portable C99 scalar fallback (bit-exact across Xtensa S3 PIE, Xtensa S3 scalar,
 * RISC-V C3 scalar, and host C99 builds). */
#ifndef EBM_FFT_H
#define EBM_FFT_H

#include "ebm_types.h"

/* Enable ESP32-S3 PIE coprocessor on the calling CPU core (must be called on BOTH CPU0 and CPU1). */
void ebm_fft_pie_enable(void);

/* Hann windowing: out[i] = (in[i] * hann[i]) >> 15. Buffers must be 16-byte aligned for PIE. */
int ebm_fft_hann_window_scalar(const i16 *in_real, i16 *out_real, u32 n);
int ebm_fft_hann_window_pie(const i16 *in_real, i16 *out_real, u32 n);

/* Full real-input -> complex-interleaved {re, im} Radix-2 DIT Q15 FFT (N in {256, 1024}).
 * out_cplx has 2*N i16 elements (16-byte aligned for PIE).
 * Scaling: 1/2 per stage (total 1/N) with zero-preserving sum-bias cancellation. */
int ebm_fft_q15_scalar(const i16 *in_real, i16 *out_cplx, u32 n, int apply_hann);
int ebm_fft_q15_pie(const i16 *in_real, i16 *out_cplx, u32 n, int apply_hann);

/* Exact integer magnitude spectrum for bins 0..n_half-1: isqrt(re^2 + im^2). */
void ebm_fft_mag_q15(const i16 *cplx, u16 *mag_out, u32 n_half);

/* Find peak bin in [start_bin, end_bin) (exclusive of end_bin). */
u32 ebm_fft_peak_bin(const u16 *mag, u32 start_bin, u32 end_bin, u16 *out_peak);

/* Deterministic zero-float synthetic waveform generator using exact Q15 twiddle table.
 * Generates amp * sin(2*pi*bin*n/N) or cos(...) for N in {256, 1024}. */
int ebm_fft_synth_tone_q15(i16 *out_real, u32 n, u32 bin, i32 amp, int is_cos, int accumulate);

/* Compare two complex FFT outputs (2*N i16 values), returning max |a[i] - b[i]|. */
u32 ebm_fft_max_abs_diff(const i16 *a, const i16 *b, u32 count);

#endif
