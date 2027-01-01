/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Freestanding Q15 Radix-2 DIT FFT (N=256, N=1024) - 0 float, 0 libgcc, 0 SDK.
 * Matches dsp/fft_pie_s3.S bit-for-bit across all inputs. */
#include "ebm_fft.h"
#include "fft_tables.h"

#if defined(S3) && !defined(EBM_HOST)
extern void ebm_pie_hann_mul_q15(const i16 *in_real, const i16 *win, i16 *out_real, u32 n8);
extern void ebm_pie_fft_stage0_q15(i16 *cplx, u32 n_groups8);
extern void ebm_pie_fft_stage1_q15(i16 *cplx, u32 n_groups8, const i16 *tw_stage1);
extern void ebm_pie_fft_stage_ge4_q15(i16 *cplx, u32 n, u32 half, const i16 *tw_stage);
#endif

static i16 g_ebm_hann_256[256] __attribute__((aligned(16)));
static i16 g_ebm_hann_1024[1024] __attribute__((aligned(16)));
static i16 g_ebm_tw_1024[2040] __attribute__((aligned(16)));
static int g_ebm_tables_ready;

static inline i16 qcos_512(u32 k)
{
    /* Exact cos(pi * k / 512) for k in [0..512] from 257-entry quarter-wave table. */
    if (k <= 256u) return g_ebm_qcos_257[k];
    return (i16)(-g_ebm_qcos_257[512u - k]);
}

static inline i16 qneg_sin_512(u32 k)
{
    /* Exact -sin(pi * k / 512) for k in [0..511]. */
    if (k <= 256u) return (i16)(-g_ebm_qcos_257[256u - k]);
    return (i16)(-g_ebm_qcos_257[k - 256u]);
}

static void ebm_fft_ensure_tables(void)
{
    if (g_ebm_tables_ready) return;
    /* Expand Hann windows: round(0.5 * (1 - cos(2*pi*n/N)) * 32767) */
    for (u32 n = 0u; n < 1024u; ++n) {
        u32 p = (n <= 512u) ? n : (1024u - n);
        i32 c = (i32)qcos_512(p);
        g_ebm_hann_1024[n] = (i16)((32767 - c + 1) >> 1);
    }
    for (u32 n = 0u; n < 256u; ++n) {
        g_ebm_hann_256[n] = g_ebm_hann_1024[n << 2];
    }
    /* Expand contiguous per-stage twiddles for half = 4, 8, ..., 512. */
    for (u32 half = 4u; half <= 512u; half <<= 1) {
        u32 stride = 512u / half;
        i16 *dst = &g_ebm_tw_1024[2u * (half - 4u)];
        for (u32 k = 0u; k < half; ++k) {
            u32 idx = k * stride;
            dst[2u * k + 0u] = qcos_512(idx);
            dst[2u * k + 1u] = qneg_sin_512(idx);
        }
    }
    ebm_memw();
    g_ebm_tables_ready = 1;
}

void ebm_fft_pie_enable(void)
{
    ebm_fft_ensure_tables();
#if defined(S3) && !defined(EBM_HOST)
    u32 cp = 0u;
    __asm__ volatile ("rsr.cpenable %0" : "=a"(cp));
    __asm__ volatile ("wsr.cpenable %0; rsync" :: "a"(cp | 9u) : "memory");
#endif
}

static inline i16 sat16(i32 v)
{
    if (v > 32767) return (i16)32767;
    if (v < -32768) return (i16)-32768;
    return (i16)v;
}

static inline i32 asr15(i32 v)
{
    /* Portable arithmetic right shift by 15 matching Xtensa srai / PIE SAR=15. */
    if (v >= 0) return (i32)((u32)v >> 15);
    return (i32)(~((~(u32)v) >> 15));
}

static inline i32 asr16(i32 v)
{
    /* Portable arithmetic right shift by 16 matching Xtensa srai / PIE SAR=16. */
    if (v >= 0) return (i32)((u32)v >> 16);
    return (i32)(~((~(u32)v) >> 16));
}

static inline u32 bitrev_u32(u32 x, u32 bits)
{
    static const u8 rev4[16] = {
        0u, 8u, 4u, 12u, 2u, 10u, 6u, 14u,
        1u, 9u, 5u, 13u, 3u, 11u, 7u, 15u
    };
    u32 r8 = ((u32)rev4[x & 15u] << 4) | (u32)rev4[(x >> 4) & 15u];
    if (bits == 8u) return r8;
    /* bits == 10 */
    u32 hi = (x >> 8) & 3u;
    u32 hi_rev = ((hi & 1u) << 1) | (hi >> 1);
    return (r8 << 2) | hi_rev;
}

static const i16 *select_hann(u32 n)
{
    ebm_fft_ensure_tables();
    if (n == 256u) return g_ebm_hann_256;
    if (n == 1024u) return g_ebm_hann_1024;
    return NULL;
}

int ebm_fft_hann_window_scalar(const i16 *in_real, i16 *out_real, u32 n)
{
    const i16 *win = select_hann(n);
    if (!in_real || !out_real || !win) return 0;
    for (u32 i = 0u; i < n; ++i) {
        i32 p = (i32)in_real[i] * (i32)win[i];
        out_real[i] = (i16)asr15(p);
    }
    return 1;
}

int ebm_fft_hann_window_pie(const i16 *in_real, i16 *out_real, u32 n)
{
    const i16 *win = select_hann(n);
    if (!in_real || !out_real || !win) return 0;
#if defined(S3) && !defined(EBM_HOST)
    if ((((uptr)in_real | (uptr)out_real) & 15u) == 0u) {
        ebm_pie_hann_mul_q15(in_real, win, out_real, n >> 3);
        return 1;
    }
#endif
    return ebm_fft_hann_window_scalar(in_real, out_real, n);
}

static void bitrev_load_real(const i16 *src_real, i16 *out_cplx, u32 n, u32 bits)
{
    for (u32 i = 0u; i < n; ++i) {
        u32 j = bitrev_u32(i, bits);
        out_cplx[2u * j + 0u] = src_real[i];
        out_cplx[2u * j + 1u] = 0;
    }
}

static inline i16 nz_inc16(i16 v)
{
    if (v == 0) return 0;
    return (v == 32767) ? (i16)32767 : (i16)(v + 1);
}

int ebm_fft_q15_scalar(const i16 *in_real, i16 *out_cplx, u32 n, int apply_hann)
{
    if (!in_real || !out_cplx || (n != 256u && n != 1024u)) return 0;
    ebm_fft_ensure_tables();
    u32 bits = (n == 256u) ? 8u : 10u;

    if (apply_hann) {
        const i16 *win = select_hann(n);
        for (u32 i = 0u; i < n; ++i) {
            u32 j = bitrev_u32(i, bits);
            i32 p = (i32)in_real[i] * (i32)win[i];
            out_cplx[2u * j + 0u] = (i16)asr15(p);
            out_cplx[2u * j + 1u] = 0;
        }
    } else {
        bitrev_load_real(in_real, out_cplx, n, bits);
    }

    /* Unified Radix-2 DIT stages half = 1, 2, 4, ..., n/2 (bit-exact match to PIE stages 0/1/ge4). */
    for (u32 half = 1u; half < n; half <<= 1) {
        u32 step = half << 1;
        const i16 *tw = (half >= 4u) ? &g_ebm_tw_1024[2u * (half - 4u)] : g_ebm_tw_stage1;
        for (u32 base = 0u; base < n; base += step) {
            for (u32 k = 0u; k < half; ++k) {
                u32 i0 = base + k;
                u32 i1 = i0 + half;
                i32 wr = (i32)tw[2u * k + 0u];
                i32 wi = (i32)tw[2u * k + 1u];
                i32 ar = asr16((i32)out_cplx[2u * i0 + 0u] * 32767);
                i32 ai = asr16((i32)out_cplx[2u * i0 + 1u] * 32767);
                i32 br = (i32)out_cplx[2u * i1 + 0u];
                i32 bi = (i32)out_cplx[2u * i1 + 1u];
                i32 tr = asr16(br * wr - bi * wi);
                i32 ti = asr16(br * wi + bi * wr);
                out_cplx[2u * i0 + 0u] = nz_inc16(sat16(ar + tr));
                out_cplx[2u * i0 + 1u] = nz_inc16(sat16(ai + ti));
                out_cplx[2u * i1 + 0u] = sat16(ar - tr);
                out_cplx[2u * i1 + 1u] = sat16(ai - ti);
            }
        }
    }
    return 1;
}

int ebm_fft_q15_pie(const i16 *in_real, i16 *out_cplx, u32 n, int apply_hann)
{
    if (!in_real || !out_cplx || (n != 256u && n != 1024u)) return 0;
    ebm_fft_ensure_tables();
#if defined(S3) && !defined(EBM_HOST)
    if ((((uptr)in_real | (uptr)out_cplx) & 15u) == 0u) {
        u32 bits = (n == 256u) ? 8u : 10u;
        if (apply_hann) {
            /* Reuse second half of out_cplx as 16-byte-aligned scratch for windowed real samples. */
            i16 *win_tmp = out_cplx + n;
            ebm_pie_hann_mul_q15(in_real, select_hann(n), win_tmp, n >> 3);
            /* Bit-reverse real samples from win_tmp into complex slots; handle overlap safely by
             * using a local stack buffer? No: avoid stack blowup - copy into out_cplx[0..n-1] first
             * via scratch or bit-reverse in two passes? Wait: win_tmp sits at out_cplx[n..2n-1],
             * so writing out_cplx[2*j] for j >= n/2 WOULD overwrite win_tmp[2*j - n]!
             * Instead, place win_tmp in a small 16-byte-aligned scratch passed or use out_cplx safely:
             * Even simpler: in_real is separate from out_cplx, and if we do 256/1024 in-place
             * bit-reversal on win_tmp (size N) FIRST, then unpack win_tmp backwards from i = n-1 down
             * to 0 into out_cplx[2*i] = win_tmp[i], out_cplx[2*i+1] = 0!
             * Check index invariant: for i = n-1 down to 0, 2*i >= n + i ONLY when i >= n (never),
             * wait: win_tmp[i] is at out_cplx[n + i], while we write out_cplx[2*i] and out_cplx[2*i+1]:
             * Since 2*i + 1 >= n + i  iff  i >= n - 1, as i goes from 0 UP TO n-1:
             * For every i in [0, n-1], 2*i + 1 <= n + i? Wait: for i=0: write 0,1, read n+0.
             * For i=n-1: write 2n-2, 2n-1, read 2n-1 -> we read BEFORE writing!
             * Specifically, for ALL i in [0, n-1]: n + i >= 2*i ALWAYS? No, at i=n-1, n+(n-1) = 2n-1 > 2n-2!
             * Wait: at i = n-1, we read out_cplx[2n-1] = win_tmp[n-1] BEFORE writing out_cplx[2n-2] & [2n-1],
             * and for all k > i, n + k > 2*i + 1 iff n + (i+1) > 2*i + 1 iff n > i (ALWAYS TRUE for i < n!).
             * PROOF: Going FORWARD i = 0..n-1, writing indices {2i, 2i+1} NEVER overwrites any unread
             * win_tmp[k] = out_cplx[n + k] with k > i, because n + k >= n + i + 1 > 2*i + 1 for all i < n! */
            for (u32 i = 0u; i < n; ++i) {
                u32 j = bitrev_u32(i, bits);
                if (i < j) {
                    i16 t = win_tmp[i];
                    win_tmp[i] = win_tmp[j];
                    win_tmp[j] = t;
                }
            }
            for (u32 i = 0u; i < n; ++i) {
                i16 v = win_tmp[i];
                out_cplx[2u * i + 0u] = v;
                out_cplx[2u * i + 1u] = 0;
            }
        } else {
            bitrev_load_real(in_real, out_cplx, n, bits);
        }

        ebm_pie_fft_stage0_q15(out_cplx, n >> 3);
        ebm_pie_fft_stage1_q15(out_cplx, n >> 3, g_ebm_tw_stage1);
        for (u32 half = 4u; half < n; half <<= 1) {
            ebm_pie_fft_stage_ge4_q15(out_cplx, n, half, &g_ebm_tw_1024[2u * (half - 4u)]);
        }
        return 1;
    }
#endif
    return ebm_fft_q15_scalar(in_real, out_cplx, n, apply_hann);
}

static u32 isqrt32(u32 n)
{
    u32 x = n;
    u32 r = 0u;
    u32 b = 1u << 30;
    while (b > x) b >>= 2;
    while (b != 0u) {
        if (x >= r + b) {
            x -= r + b;
            r = (r >> 1) + b;
        } else {
            r >>= 1;
        }
        b >>= 2;
    }
    return r;
}

void ebm_fft_mag_q15(const i16 *cplx, u16 *mag_out, u32 n_half)
{
    if (!cplx || !mag_out) return;
    for (u32 i = 0u; i < n_half; ++i) {
        i32 re = (i32)cplx[2u * i + 0u];
        i32 im = (i32)cplx[2u * i + 1u];
        u32 sq = (u32)(re * re) + (u32)(im * im);
        u32 m = isqrt32(sq);
        mag_out[i] = (m > 65535u) ? (u16)65535u : (u16)m;
    }
}

u32 ebm_fft_peak_bin(const u16 *mag, u32 start_bin, u32 end_bin, u16 *out_peak)
{
    u32 best_idx = start_bin;
    u16 best_val = 0u;
    if (mag && start_bin < end_bin) {
        best_val = mag[start_bin];
        for (u32 i = start_bin + 1u; i < end_bin; ++i) {
            if (mag[i] > best_val) {
                best_val = mag[i];
                best_idx = i;
            }
        }
    }
    if (out_peak) *out_peak = best_val;
    return best_idx;
}

/* Extract exact Q15 cos(2*pi*idx/1024) or sin(2*pi*idx/1024) from g_ebm_tw_1024's half=512 slice.
 * Slice offset = 2 * (512 - 4) = 1016; entry k in [0..511] stores {cos(pi*k/512), -sin(pi*k/512)}. */
static i32 table_trig_1024(u32 idx, int is_cos)
{
    ebm_fft_ensure_tables();
    const i16 *tw512 = &g_ebm_tw_1024[1016u];
    u32 p = idx & 1023u;
    if (p < 512u) {
        return is_cos ? (i32)tw512[2u * p + 0u] : -(i32)tw512[2u * p + 1u];
    } else {
        u32 q = p - 512u;
        return is_cos ? -(i32)tw512[2u * q + 0u] : (i32)tw512[2u * q + 1u];
    }
}

int ebm_fft_synth_tone_q15(i16 *out_real, u32 n, u32 bin, i32 amp, int is_cos, int accumulate)
{
    if (!out_real || (n != 256u && n != 1024u)) return 0;
    u32 scale = (n == 256u) ? 4u : 1u;
    for (u32 i = 0u; i < n; ++i) {
        u32 idx = (bin * i * scale) & 1023u;
        i32 tr = table_trig_1024(idx, is_cos);
        i32 val = asr15(amp * tr);
        if (accumulate) val += (i32)out_real[i];
        out_real[i] = sat16(val);
    }
    return 1;
}

u32 ebm_fft_max_abs_diff(const i16 *a, const i16 *b, u32 count)
{
    u32 mx = 0u;
    if (!a || !b) return 0xffffffffu;
    for (u32 i = 0u; i < count; ++i) {
        i32 d = (i32)a[i] - (i32)b[i];
        if (d < 0) d = -d;
        if ((u32)d > mx) mx = (u32)d;
    }
    return mx;
}
