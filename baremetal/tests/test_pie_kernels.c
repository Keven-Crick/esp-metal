/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host -O2 and ASan/UBSan test suite for the four DSP kernels (dot, FIR, cmag2, window).
 * Covers edge lengths, NULL guards, rail-to-rail [-32768, +32767] extremes, 40-bit/32-bit
 * overflow & saturation boundaries, half-LSB rounding, in-place execution, and bit-exact
 * independent mathematical oracle verification (including software simulation of the exact
 * PIE 128-bit SIMD bias/XOR, ACCX chunking and eight-results-at-once FIR algorithms). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pie_kernels.h"

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static u32 g_rng = 0x12345678u;

static u32 next_u32(void)
{
    u32 x = g_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rng = x;
    return x;
}

static i16 next_i16(void)
{
    return (i16)(u16)(next_u32() & 0xffffu);
}

/* Exact bit-level model of PIE cmag2 bias-and-XOR algorithm (verifies the mathematical
 * identity used in pie_kernels_s3.S across every corner and random input). */
static u32 model_pie_cmag2_one(i16 re, i16 im)
{
    u32 r2 = (u32)((i32)re * (i32)re);
    u32 q2 = (u32)((i32)im * (i32)im);
    u16 r_lo = (u16)(r2 & 0xffffu);
    u16 q_lo = (u16)(q2 & 0xffffu);
    i16 r_hi = (i16)((i32)(u16)(r2 >> 16) - 0x4000);
    i16 q_hi = (i16)((i32)(u16)(q2 >> 16) - 0x4000);
    i32 r_biased = (i32)(((u32)(u16)r_hi << 16) | (u32)r_lo);
    i32 q_biased = (i32)(((u32)(u16)q_hi << 16) | (u32)q_lo);
    /* EE.VADDS.S32: saturated signed 32-bit add (must never saturate here) */
    i64 s64 = (i64)r_biased + (i64)q_biased;
    if (s64 > 2147483647LL) s64 = 2147483647LL;
    if (s64 < -2147483648LL) s64 = -2147483648LL;
    return (u32)(i32)s64 ^ 0x80000000u;
}

/* Exact bit-level model of PIE window saturation (EE.VMUL.S16 SAR=15 + VCMP(-32768) + XOR). */
static i16 model_pie_window_one(i16 a, i16 w)
{
    i32 p = (i32)a * (i32)w;
    i32 s = (p >= 0) ? (i32)((u32)p >> 15) : (i32)(~((~(u32)p) >> 15));
    i16 low16 = (i16)(u16)(u32)s;
    u16 mask = (low16 == (i16)-32768) ? 0xffffu : 0x0000u;
    return (i16)((u16)low16 ^ mask);
}

/* Exact bit-level model of 40-bit ACCX chunking every 496 samples. */
static i64 model_pie_dot_chunked(const i16 *a, const i16 *b, u32 n)
{
    const i64 accx_min = -((i64)1 << 39);
    const i64 accx_max = ((i64)1 << 39) - 1;
    i64 total = 0;
    u32 i = 0u;
    while (i + 8u <= n) {
        u32 chunk_vecs = (n - i) >> 3;
        if (chunk_vecs > 62u) chunk_vecs = 62u;
        i64 accx = 0;
        for (u32 v = 0u; v < chunk_vecs; ++v) {
            i64 s8 = 0;
            for (u32 j = 0u; j < 8u; ++j) {
                s8 += (i64)((i32)a[i + j] * (i32)b[i + j]);
            }
            accx += s8;
            if (accx > accx_max) accx = accx_max;
            if (accx < accx_min) accx = accx_min;
            i += 8u;
        }
        /* Hardware RUR.ACCX_0 / RUR.ACCX_1 (zero-ext 8-bit) + SEXT 7 */
        u32 lo = (u32)(u64)accx;
        u32 hi8 = (u32)(((u64)accx >> 32) & 0xffu);
        i32 hi = (i32)(i8)(u8)hi8;
        i64 chunk_val = (i64)(((u64)(u32)hi << 32) | (u64)lo);
        total += chunk_val;
    }
    for (; i < n; ++i) {
        total += (i64)((i32)a[i] * (i32)b[i]);
    }
    return total;
}

static int test_dot(void)
{
    i16 a[1040], b[1040];
    memset(a, 0, sizeof(a));
    memset(b, 0, sizeof(b));

    /* NULL and zero guards */
    CHECK(ebm_c99_dot_i16(NULL, b, 16u) == 0);
    CHECK(ebm_c99_dot_i16(a, NULL, 16u) == 0);
    CHECK(ebm_c99_dot_i16(a, b, 0u) == 0);
    CHECK(ebm_pie_dot_i16(NULL, b, 16u) == 0);
    CHECK(ebm_pie_dot_i16(a, b, 0u) == 0);

    /* Adversarial positive rail (-32768 * -32768) across > 512 samples (exceeds 40-bit ACCX) */
    for (u32 i = 0u; i < 1040u; ++i) { a[i] = -32768; b[i] = -32768; }
    static const u32 lens[] = { 0u, 1u, 2u, 7u, 8u, 9u, 15u, 16u, 17u, 24u, 31u, 32u,
                                495u, 496u, 497u, 511u, 512u, 513u, 992u, 1024u, 1039u };
    for (u32 k = 0u; k < sizeof(lens) / sizeof(lens[0]); ++k) {
        u32 n = lens[k];
        i64 expect = (i64)n * ((i64)1 << 30);
        CHECK(ebm_c99_dot_i16(a, b, n) == expect);
        CHECK(ebm_pie_dot_i16(a, b, n) == expect);
        CHECK(model_pie_dot_chunked(a, b, n) == expect);
    }

    /* Adversarial negative rail (-32768 * +32767) across > 512 samples */
    for (u32 i = 0u; i < 1040u; ++i) { a[i] = -32768; b[i] = 32767; }
    for (u32 k = 0u; k < sizeof(lens) / sizeof(lens[0]); ++k) {
        u32 n = lens[k];
        i64 expect = (i64)n * (i64)-32768 * (i64)32767;
        CHECK(ebm_c99_dot_i16(a, b, n) == expect);
        CHECK(ebm_pie_dot_i16(a, b, n) == expect);
        CHECK(model_pie_dot_chunked(a, b, n) == expect);
    }

    /* Alternating signs canceling around zero */
    for (u32 i = 0u; i < 1040u; ++i) {
        a[i] = (i & 1u) ? (i16)32767 : (i16)-32768;
        b[i] = (i & 1u) ? (i16)32767 : (i16)32767;
    }
    CHECK(ebm_c99_dot_i16(a, b, 1024u) == (i64)512 * (i64)-32767);
    CHECK(model_pie_dot_chunked(a, b, 1024u) == ebm_c99_dot_i16(a, b, 1024u));

    /* Randomized mixed values */
    g_rng = 0xfeedfaceu;
    for (u32 i = 0u; i < 1040u; ++i) { a[i] = next_i16(); b[i] = next_i16(); }
    for (u32 k = 0u; k < sizeof(lens) / sizeof(lens[0]); ++k) {
        u32 n = lens[k];
        i64 c99 = ebm_c99_dot_i16(a, b, n);
        CHECK(ebm_pie_dot_i16(a, b, n) == c99);
        CHECK(model_pie_dot_chunked(a, b, n) == c99);
    }
    return 0;
}

/* ebm_pie_fir_run() in plain C: the same table, the same passes, the same 40-bit sums. x and y begin at halfword `lane` and `y_lane` of a 16-byte word.
 * It also checks what the assembly cannot: each word of x that is loaded holds a sample, and no window lies outside of the table. */
static int model_fir(const i16 *x, u32 lane, const i16 *h, i16 *y, u32 y_lane, u32 n_out, u32 n_taps)
{
    const u32 windows = EBM_PIE_FIR_TABLE(n_taps) / 16u - 3u, n_in = n_out + n_taps - 1u;
    static i16 w[504u + 23u][8];
    CHECK(windows <= sizeof w / sizeof *w);
    memset(w, 0, sizeof w);
    for (u32 t = 0u; t < n_taps + 7u; ++t) for (u32 j = 0u; j < 8u; ++j) if (t >= j && t - j < n_taps) w[7u + t][j] = h[t - j];
    for (u32 done = 0u; done < n_out;) {
        u32 results = 8u - (y_lane + done) % 8u; /* up to the next 16 bytes of y */
        if (results > n_out - done) results = n_out - done;
        const u32 before = (lane + done) % 8u, vectors = (before + n_taps + results + 6u) / 8u;
        i64 sum[8];
        for (u32 j = 0u; j < 8u; ++j) sum[j] = 16384;
        for (u32 v = 0u; v < vectors; ++v) {
            const i32 at = (i32)(8u * v + done) - (i32)before; /* the first sample in this word */
            CHECK(at + 7 >= 0 && at < (i32)n_in);
            for (u32 k = 0u; k < 8u; ++k) {
                const i32 m = at + (i32)k, sample = m >= 0 && m < (i32)n_in ? x[m] : 0x7777; /* somebody else's bytes */
                const u32 t = 7u - before + 8u * v + k;
                CHECK(t + 2u < windows); /* two are loaded ahead */
                for (u32 j = 0u; j < 8u; ++j) {
                    sum[j] += (i64)(sample * w[t][j]);
                    if (j < results) CHECK(sum[j] < 549755813888LL && sum[j] >= -549755813888LL);
                }
            }
        }
        for (u32 j = 0u; j < results; ++j) {
            i64 v = sum[j] >= 0 ? sum[j] / 32768 : -((-sum[j] + 32767) / 32768);
            y[done + j] = (i16)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
        }
        done += results;
    }
    return 0;
}

static int test_fir_table(void)
{
    static i16 x[8u + 64u + 504u], h[504], want[64], got[64];
    static u32 table[EBM_PIE_FIR_TABLE(504u) / 4u + 1u] __attribute__((aligned(16)));
    g_rng = 0x0badcafeu;
    for (u32 round = 0u; round < 3u; ++round) {
        for (u32 i = 0u; i < sizeof x / 2u; ++i) x[i] = round ? (i16)(round == 1u || (i & 1u) ? -32768 : 32767) : next_i16();
        for (u32 i = 0u; i < 504u; ++i) h[i] = round ? (i16)-32768 : next_i16();
        for (u32 t = 1u; t <= 504u; ++t) for (u32 k = 0u; k < 4u; ++k) {
            const u32 r = next_u32(), n = 1u + (r & 63u);
            ebm_c99_fir_q15(x, h, want, n, t);
            CHECK(model_fir(x, (r >> 6) & 7u, h, got, (r >> 9) & 7u, n, t) == 0);
            CHECK(memcmp(want, got, n * sizeof *got) == 0);
            CHECK(ebm_pie_fir_prepare(table, h, t) == 1);
            memset(got, 0x55, sizeof got);
            ebm_pie_fir_run(table, x, got, n / 2u);
            ebm_pie_fir_run(table, x + n / 2u, got + n / 2u, n - n / 2u);
            CHECK(memcmp(want, got, n * sizeof *got) == 0);
        }
    }
    /* what makes no sense changes nothing */
    memset(table, 0, sizeof table);
    got[0] = 77;
    CHECK(ebm_pie_fir_prepare(NULL, h, 8u) == 0 && ebm_pie_fir_prepare(table, NULL, 8u) == 0 && ebm_pie_fir_prepare(table, h, 0u) == 0 && ebm_pie_fir_prepare(table, h, 505u) == 0 && ebm_pie_fir_prepare(table + 1, h, 8u) == 0);
    ebm_pie_fir_run(NULL, x, got, 8u);
    ebm_pie_fir_run(table, x, got, 8u); /* nobody has prepared it */
    CHECK(got[0] == 77 && table[0] == 0u);
    return 0;
}

static int test_fir(void)
{
    i16 x[700], h[600], y_c99[128], y_pie[128];
    memset(x, 0, sizeof(x));
    memset(h, 0, sizeof(h));

    /* NULL and zero guards */
    ebm_c99_fir_q15(NULL, h, y_c99, 8u, 8u);
    ebm_c99_fir_q15(x, NULL, y_c99, 8u, 8u);
    ebm_c99_fir_q15(x, h, NULL, 8u, 8u);
    ebm_c99_fir_q15(x, h, y_c99, 0u, 8u);
    ebm_pie_fir_q15(NULL, h, y_pie, 8u, 8u);

    /* n_taps == 0 fills zeros */
    memset(y_c99, 0x55, sizeof(y_c99));
    memset(y_pie, 0x55, sizeof(y_pie));
    ebm_c99_fir_q15(x, h, y_c99, 13u, 0u);
    ebm_pie_fir_q15(x, h, y_pie, 13u, 0u);
    for (u32 i = 0u; i < 13u; ++i) {
        CHECK(y_c99[i] == 0 && y_pie[i] == 0);
    }

    /* Exact +0.5 LSB rounding boundary checks (1 tap):
     *   +16383 -> (16383 + 16384) >> 15 = 0
     *   +16384 -> (16384 + 16384) >> 15 = 1
     *   -16384 -> (-16384 + 16384) >> 15 = 0
     *   -16385 -> (-16385 + 16384) >> 15 = -1 */
    i16 rx[4] = { 16383, 16384, -16384, -16385 };
    i16 rh[1] = { 1 };
    ebm_c99_fir_q15(rx, rh, y_c99, 4u, 1u);
    ebm_pie_fir_q15(rx, rh, y_pie, 4u, 1u);
    CHECK(y_c99[0] == 0 && y_c99[1] == 1 && y_c99[2] == 0 && y_c99[3] == -1);
    CHECK(memcmp(y_c99, y_pie, 4u * sizeof(i16)) == 0);

    /* Impulse response recovery for a symmetric 31-tap FIR */
    memset(x, 0, sizeof(x));
    for (u32 k = 0u; k < 31u; ++k) {
        u32 d = (k < 15u) ? k : (30u - k);
        h[k] = (i16)((d + 1u) * 200u);
    }
    x[30] = 32767;
    ebm_c99_fir_q15(x, h, y_c99, 31u, 31u);
    ebm_pie_fir_q15(x, h, y_pie, 31u, 31u);
    CHECK(memcmp(y_c99, y_pie, 31u * sizeof(i16)) == 0);
    for (u32 i = 0u; i < 31u; ++i) {
        /* Because h is symmetric and x[30]=32767, y[i] = round(32767 * h[30 - i] / 32768) == h[i] */
        i32 expect = ((i32)32767 * (i32)h[30u - i] + 16384) >> 15;
        CHECK(y_c99[i] == (i16)expect);
        CHECK(y_c99[i] == y_c99[30u - i]);
    }

    /* Positive & negative rail saturation including n_taps > 504 (520 taps!) */
    for (u32 i = 0u; i < 700u; ++i) x[i] = -32768;
    for (u32 i = 0u; i < 600u; ++i) h[i] = -32768;
    ebm_c99_fir_q15(x, h, y_c99, 17u, 520u);
    ebm_pie_fir_q15(x, h, y_pie, 17u, 520u);
    for (u32 i = 0u; i < 17u; ++i) {
        CHECK(y_c99[i] == 32767 && y_pie[i] == 32767);
    }
    for (u32 i = 0u; i < 600u; ++i) h[i] = 32767;
    ebm_c99_fir_q15(x, h, y_c99, 17u, 520u);
    ebm_pie_fir_q15(x, h, y_pie, 17u, 520u);
    for (u32 i = 0u; i < 17u; ++i) {
        CHECK(y_c99[i] == -32768 && y_pie[i] == -32768);
    }

    /* Exact cancellation across 520 taps (tests >40-bit intermediate dynamic range!) */
    for (u32 i = 0u; i < 600u; ++i) h[i] = (i < 260u) ? (i16)-32768 : (i16)32767;
    ebm_c99_fir_q15(x, h, y_c99, 8u, 520u);
    /* 260 * (-32768*-32768) + 260 * (-32768*32767) = 260 * 32768 -> (260*32768 + 16384)>>15 = 260 */
    for (u32 i = 0u; i < 8u; ++i) CHECK(y_c99[i] == 260);

    /* Randomized sweep over all alignment/tail edge sizes + in-place y == x */
    g_rng = 0xabcdef01u;
    for (u32 i = 0u; i < 300u; ++i) x[i] = next_i16();
    for (u32 i = 0u; i < 80u; ++i) h[i] = (i16)(next_i16() / 16);
    static const u32 tap_sizes[] = { 1u, 2u, 7u, 8u, 9u, 15u, 16u, 31u, 32u, 47u, 48u, 63u, 64u, 73u };
    for (u32 t = 0u; t < sizeof(tap_sizes) / sizeof(tap_sizes[0]); ++t) {
        u32 nt = tap_sizes[t];
        ebm_c99_fir_q15(x, h, y_c99, 33u, nt);
        ebm_pie_fir_q15(x, h, y_pie, 33u, nt);
        CHECK(memcmp(y_c99, y_pie, 33u * sizeof(i16)) == 0);
    }

    /* In-place y == x */
    i16 x_copy[300];
    memcpy(x_copy, x, sizeof(x_copy));
    ebm_c99_fir_q15(x, h, y_c99, 64u, 31u);
    ebm_pie_fir_q15(x_copy, h, x_copy, 64u, 31u);
    CHECK(memcmp(y_c99, x_copy, 64u * sizeof(i16)) == 0);
    return 0;
}

static int test_cmag2(void)
{
    i16 iq[200];
    u32 m_c99[100], m_pie[100];
    memset(iq, 0, sizeof(iq));

    /* NULL and zero guards */
    ebm_c99_cmag2_i16(NULL, m_c99, 8u);
    ebm_c99_cmag2_i16(iq, NULL, 8u);
    ebm_c99_cmag2_i16(iq, m_c99, 0u);
    ebm_pie_cmag2_i16(NULL, m_pie, 8u);

    /* Exhaustive corner pairs including (-32768, -32768) -> 0x80000000u */
    static const i16 corners[] = { -32768, -32767, -16384, -256, -1, 0, 1, 256, 16384, 32766, 32767 };
    const u32 nc = (u32)(sizeof(corners) / sizeof(corners[0]));
    for (u32 a = 0u; a < nc; ++a) {
        for (u32 b = 0u; b < nc; ++b) {
            i16 pair[2] = { corners[a], corners[b] };
            u32 out_c = 0u, out_p = 0u;
            ebm_c99_cmag2_i16(pair, &out_c, 1u);
            ebm_pie_cmag2_i16(pair, &out_p, 1u);
            u64 exact = (u64)((i64)corners[a] * (i64)corners[a] + (i64)corners[b] * (i64)corners[b]);
            CHECK(out_c == (u32)exact);
            CHECK(out_p == (u32)exact);
            CHECK(model_pie_cmag2_one(corners[a], corners[b]) == (u32)exact);
        }
    }
    /* Explicit check on maximum possible u32 output 2^31 */
    CHECK(model_pie_cmag2_one(-32768, -32768) == 0x80000000u);
    CHECK(model_pie_cmag2_one(-32768,  32767) == 0x7fff0001u);
    CHECK(model_pie_cmag2_one( 32767,  32767) == 0x7ffe0002u);

    /* Random sweep across edge sizes */
    g_rng = 0x55aa33ccu;
    for (u32 i = 0u; i < 200u; ++i) iq[i] = next_i16();
    static const u32 lens[] = { 0u, 1u, 2u, 3u, 4u, 7u, 8u, 9u, 15u, 16u, 17u, 64u, 99u };
    for (u32 k = 0u; k < sizeof(lens) / sizeof(lens[0]); ++k) {
        u32 np = lens[k];
        ebm_c99_cmag2_i16(iq, m_c99, np);
        ebm_pie_cmag2_i16(iq, m_pie, np);
        for (u32 i = 0u; i < np; ++i) {
            CHECK(m_c99[i] == m_pie[i]);
            CHECK(m_c99[i] == model_pie_cmag2_one(iq[2u * i], iq[2u * i + 1u]));
        }
    }
    return 0;
}

static int test_window(void)
{
    i16 in[200], win[200], o_c99[200], o_pie[200];
    memset(in, 0, sizeof(in));
    memset(win, 0, sizeof(win));

    /* NULL and zero guards */
    ebm_c99_window_q15(NULL, win, o_c99, 8u);
    ebm_c99_window_q15(in, NULL, o_c99, 8u);
    ebm_c99_window_q15(in, win, NULL, 8u);
    ebm_c99_window_q15(in, win, o_c99, 0u);
    ebm_pie_window_q15(NULL, win, o_pie, 8u);

    /* Corner pairs including (-32768, -32768) -> +32767 saturation */
    static const i16 corners[] = { -32768, -32767, -16384, -1, 0, 1, 16384, 32766, 32767 };
    const u32 nc = (u32)(sizeof(corners) / sizeof(corners[0]));
    for (u32 a = 0u; a < nc; ++a) {
        for (u32 b = 0u; b < nc; ++b) {
            i16 va = corners[a], vw = corners[b], oc = 0, op = 0;
            ebm_c99_window_q15(&va, &vw, &oc, 1u);
            ebm_pie_window_q15(&va, &vw, &op, 1u);
            i32 prod = (i32)va * (i32)vw;
            i32 shifted = (prod >= 0) ? (prod >> 15) : -(((-prod) + 32767) >> 15);
            i16 expect = (shifted > 32767) ? (i16)32767 : ((shifted < -32768) ? (i16)-32768 : (i16)shifted);
            CHECK(oc == expect);
            CHECK(op == expect);
            CHECK(model_pie_window_one(va, vw) == expect);
        }
    }
    CHECK(model_pie_window_one(-32768, -32768) ==  32767);
    CHECK(model_pie_window_one(-32768, -32767) ==  32767);
    CHECK(model_pie_window_one(-32768,  32767) == -32767);
    CHECK(model_pie_window_one( 32767,  32767) ==  32766);

    /* Random sweep across edge sizes + in-place out == in */
    g_rng = 0xcafebabeu;
    for (u32 i = 0u; i < 200u; ++i) { in[i] = next_i16(); win[i] = next_i16(); }
    static const u32 lens[] = { 0u, 1u, 2u, 7u, 8u, 9u, 15u, 16u, 17u, 23u, 24u, 25u, 32u, 33u, 199u };
    for (u32 k = 0u; k < sizeof(lens) / sizeof(lens[0]); ++k) {
        u32 n = lens[k];
        ebm_c99_window_q15(in, win, o_c99, n);
        ebm_pie_window_q15(in, win, o_pie, n);
        for (u32 i = 0u; i < n; ++i) {
            CHECK(o_c99[i] == o_pie[i]);
            CHECK(o_c99[i] == model_pie_window_one(in[i], win[i]));
        }
    }

    /* In-place out == in */
    memcpy(o_pie, in, sizeof(in));
    ebm_c99_window_q15(in, win, o_c99, 137u);
    ebm_pie_window_q15(o_pie, win, o_pie, 137u);
    CHECK(memcmp(o_c99, o_pie, 137u * sizeof(i16)) == 0);
    return 0;
}

int main(void)
{
    ebm_pie_dsp_enable();
    if (test_dot() != 0) return 1;
    if (test_fir() != 0) return 1;
    if (test_fir_table() != 0) return 1;
    if (test_cmag2() != 0) return 1;
    if (test_window() != 0) return 1;
    printf("HOST_PIE_KERNELS_TESTS_OK\n");
    return 0;
}
