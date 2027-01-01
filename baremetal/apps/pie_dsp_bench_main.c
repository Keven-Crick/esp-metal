/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3 Zero-SDK Xtensa PIE 128-Bit SIMD DSP Kernels A/B Silicon Benchmark App:
 *   1. ebm_pie_dot_i16    vs ebm_c99_dot_i16    (exact i64 inner product, ACCX chunked)
 *   2. ebm_pie_fir_q15    vs ebm_c99_fir_q15    (Q15 FIR filter, 8 results at once, QACC + rounding + sat16)
 *   3. ebm_pie_cmag2_i16  vs ebm_c99_cmag2_i16  (exact u32 I^2 + Q^2 for FFT bins)
 *   4. ebm_pie_window_q15 vs ebm_c99_window_q15 (Q15 Hann/window multiply-shift + sat16)
 *
 * Verifies 0-LSB bit-equality across mixed waveforms, rail-to-rail [-32768, +32767]
 * extremes, odd/edge lengths, unaligned fallbacks, in-place execution, and fail-closed
 * 1-bit mismatch negative controls, then measures matched CCOUNT cycles/sample & speedup. */
#include "ebm.h"
#include "ebm_types.h"
#include "pie_kernels.h"
#include "ebm_telemetry.h"

#define ALIGN16 __attribute__((aligned(16)))

#define DOT_N        1024u
#define DOT_REPS       64u
#define FIR_NOUT      256u
#define FIR_NTAPS      64u
#define FIR_REPS       16u
#define CMAG_PAIRS    512u
#define CMAG_REPS      64u
#define WIN_N        1024u
#define WIN_REPS       64u

static i16 g_a[DOT_N] ALIGN16;
static i16 g_b[DOT_N] ALIGN16;

static i16 g_fir_x[FIR_NOUT + FIR_NTAPS + 32u] ALIGN16;
static i16 g_fir_h[FIR_NTAPS] ALIGN16;
static i16 g_fir_y_c99[FIR_NOUT] ALIGN16;
static i16 g_fir_y_pie[FIR_NOUT] ALIGN16;

#define CASE_TAPS 504u
#define CASE_OUT   64u
static i16 g_case_x[8u + CASE_OUT + CASE_TAPS + 8u] ALIGN16;
static i16 g_case_h[8u + CASE_TAPS] ALIGN16;
static i16 g_case_y[8u + CASE_OUT + CASE_TAPS + 16u] ALIGN16;
static i16 g_case_want[CASE_OUT] ALIGN16, g_case_other[CASE_OUT + 8u] ALIGN16;
static u32 g_fir_table[(EBM_PIE_FIR_TABLE(CASE_TAPS) + 64u) / 4u] ALIGN16;

static i16 g_iq[CMAG_PAIRS * 2u] ALIGN16;
static u32 g_mag2_c99[CMAG_PAIRS] ALIGN16;
static u32 g_mag2_pie[CMAG_PAIRS] ALIGN16;

static i16 g_win_in[WIN_N] ALIGN16;
static i16 g_win_coef[WIN_N] ALIGN16;
static i16 g_win_c99[WIN_N] ALIGN16;
static i16 g_win_pie[WIN_N] ALIGN16;

static u32 g_rng = 0x9e3779b9u;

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

static u32 crc_bytes(const u8 *p, u32 n)
{
    return ~ebm_crc32c_update(0xffffffffu, p, n);
}

/* Overflow-safe fixed-point (num * 1000) / den without 64-bit libgcc division. */
static u32 ratio_x1000(u32 num, u32 den)
{
    if (den == 0u) return 0u;
    if (num <= 4000000u) return (num * 1000u) / den;
    u32 q = num / den;
    u32 r = num % den;
    return q * 1000u + (r * 1000u) / den;
}

static void print_fixed3(u32 val_x1000)
{
    u32 ip = val_x1000 / 1000u;
    u32 fp = val_x1000 % 1000u;
    number(ip);
    put('.');
    put((u8)('0' + (fp / 100u) % 10u));
    put((u8)('0' + (fp / 10u) % 10u));
    put((u8)('0' + fp % 10u));
}

static void log_bench_summary(const char *name, const char *unit,
                              u32 c99_cyc, u32 pie_cyc, u32 total_units)
{
    u32 c99_cp1000 = ratio_x1000(c99_cyc, total_units);
    u32 pie_cp1000 = ratio_x1000(pie_cyc, total_units);
    u32 sp_x1000   = ratio_x1000(c99_cyc, pie_cyc);

    text("BENCH ");
    text(name);
    text(": c99=");
    number(c99_cyc);
    text(" cyc (");
    print_fixed3(c99_cp1000);
    text(" cyc/");
    text(unit);
    text(") pie=");
    number(pie_cyc);
    text(" cyc (");
    print_fixed3(pie_cp1000);
    text(" cyc/");
    text(unit);
    text(") speedup=");
    print_fixed3(sp_x1000);
    text("x");
    newline();
}

static u32 diff_i16(const i16 *a, const i16 *b, u32 n)
{
    u32 mism = 0u;
    for (u32 i = 0u; i < n; ++i) {
        if (a[i] != b[i]) mism++;
    }
    return mism;
}

static u32 diff_u32(const u32 *a, const u32 *b, u32 n)
{
    u32 mism = 0u;
    for (u32 i = 0u; i < n; ++i) {
        if (a[i] != b[i]) mism++;
    }
    return mism;
}

/* Deterministic symmetric Q15 Hann-like raised-parabola window in [0, 32767]. */
static void build_hann_q15(i16 *win, u32 n)
{
    u32 half = n >> 1;
    for (u32 i = 0u; i < n; ++i) {
        u32 d = (i < half) ? i : (n - 1u - i);
        /* Smooth symmetric C^1 raised-cubic window: 3t^2 - 2t^3 in [0, 32767]. */
        u32 t = (d * 1024u) / half; /* 0..1024 */
        u32 t2 = (t * t) >> 10;     /* 0..1024 */
        u32 s = (3u * t2) - ((2u * t2 * t) >> 10);
        u32 v = (s * 32767u) >> 10;
        if (v > 32767u) v = 32767u;
        win[i] = (i16)v;
    }
}

/* Deterministic symmetric linear-phase Q15 lowpass FIR taps (sum ~ 32767). */
static void build_sym_fir_q15(i16 *h, u32 n_taps)
{
    u32 half = n_taps >> 1;
    i32 sum = 0;
    for (u32 k = 0u; k < n_taps; ++k) {
        u32 d = (k < half) ? k : (n_taps - 1u - k);
        /* Symmetric triangular-Hann lobe; outer taps negative to test signed MACs. */
        i32 val = (i32)((d + 1u) * 48u) - 240;
        h[k] = (i16)val;
        sum += val;
    }
    /* Normalize gain gently so typical inputs exercise full Q15 range without constant clip. */
    if (sum > 0) {
        for (u32 k = 0u; k < n_taps; ++k) {
            h[k] = (i16)(((i32)h[k] * 28000) / sum);
        }
    }
}

/* Each case runs both ways to call the filter. The results have to be those of the plain version, and nothing around them
 * may change. A table has already filtered another block, with x and y shifted against each other in another way: no call
 * may leave anything behind in it. */
#define GUARD ((i16)0x5a5a)
static u32 g_fir_cases, g_fir_wrong;

static u32 fir_differs(u32 n_out, u32 n_taps, u32 ax, u32 ah, u32 ay, int in_place, int with_table)
{
    const u32 n_in = n_out + n_taps - 1u, kept = in_place ? n_in : n_out;
    const i16 *x = g_case_x + ax, *h = g_case_h + ah;
    i16 *y = g_case_y + ay;
    u32 bad = 0u;
    for (u32 i = 0u; i < sizeof g_case_y / 2u; ++i) g_case_y[i] = GUARD;
    if (in_place) for (u32 i = 0u; i < n_in; ++i) y[i] = x[i];
    if (with_table) {
        u32 *end = g_fir_table + EBM_PIE_FIR_TABLE(n_taps) / 4u;
        for (u32 i = 0u; i < 16u; ++i) end[i] = 0x5a5a5a5au;
        bad += ebm_pie_fir_prepare(g_fir_table, h, n_taps) != 1;
        ebm_pie_fir_run(g_fir_table, x, g_case_other + ((ay + 3u) & 7u), n_out);
        ebm_pie_fir_run(g_fir_table, in_place ? y : x, y, n_out);
        for (u32 i = 0u; i < 16u; ++i) bad += end[i] != 0x5a5a5a5au;
    } else {
        ebm_pie_fir_q15(in_place ? y : x, h, y, n_out, n_taps);
    }
    bad += diff_i16(y, g_case_want, n_out);
    for (u32 i = n_out; i < kept; ++i) bad += y[i] != x[i];
    for (u32 i = 0u; i < ay; ++i) bad += g_case_y[i] != GUARD;
    for (u32 i = ay + kept; i < sizeof g_case_y / 2u; ++i) bad += g_case_y[i] != GUARD;
    return bad;
}

static void fir_case(u32 n_out, u32 n_taps, u32 ax, u32 ah, u32 ay, int in_place)
{
    ebm_c99_fir_q15(g_case_x + ax, g_case_h + ah, g_case_want, n_out, n_taps);
    ++g_fir_cases;
    g_fir_wrong += fir_differs(n_out, n_taps, ax, ah, ay, in_place, 0) || fir_differs(n_out, n_taps, ax, ah, ay, in_place, 1);
}

static void fir_sweep(void)
{
    static const i16 most[] = { -32768, 32767, 0 }; /* 0: both by turns */
    for (u32 i = 0u; i < sizeof g_case_x / 2u; ++i) g_case_x[i] = next_i16();
    for (u32 i = 0u; i < sizeof g_case_h / 2u; ++i) g_case_h[i] = next_i16();
    /* every number of taps */
    for (u32 t = 1u; t <= CASE_TAPS; ++t) {
        const u32 r = next_u32();
        fir_case(1u + (r & 63u), t, (r >> 6) & 7u, (r >> 9) & 7u, (r >> 12) & 7u, (int)(r >> 15 & 1u));
    }
    /* every alignment of x and y, with 1 to 24 results */
    for (u32 a = 0u; a < 64u; ++a) for (u32 n = 1u; n <= 24u; ++n) {
        const u32 r = next_u32();
        fir_case(n, 1u + (r & 31u), a & 7u, (r >> 5) & 7u, a >> 3, (int)(r >> 8 & 1u));
    }
    /* the largest sums there are */
    for (u32 c = 0u; c < 9u; ++c) {
        for (u32 i = 0u; i < sizeof g_case_x / 2u; ++i) g_case_x[i] = most[c % 3u] ? most[c % 3u] : i & 1u ? 32767 : -32768;
        for (u32 i = 0u; i < sizeof g_case_h / 2u; ++i) g_case_h[i] = most[c / 3u] ? most[c / 3u] : i & 1u ? 32767 : -32768;
        fir_case(CASE_OUT, CASE_TAPS, c & 7u, 0u, 0u, 0);
    }
}

/* How long one result takes with other numbers of taps, in blocks of 256: in plain C, with ebm_pie_fir_q15(), and with a
 * table that is made only once. The buffers are those of the window test, which comes later. */
static void fir_lengths(void)
{
    static const u16 taps[] = { 8u, 16u, 32u, 64u, 65u, 128u, 256u, 504u };
    for (u32 i = 0u; i < WIN_N; ++i) g_win_in[i] = next_i16();
    for (u32 i = 0u; i < sizeof taps / sizeof *taps; ++i) {
        const u32 n = taps[i];
        u32 took[3];
        ebm_pie_fir_prepare(g_fir_table, g_case_h, n);
        for (u32 way = 0u; way < 3u; ++way) {
            const u32 t = cycles();
            if (way == 0u) ebm_c99_fir_q15(g_win_in, g_case_h, g_win_c99, FIR_NOUT, n);
            else if (way == 1u) ebm_pie_fir_q15(g_win_in, g_case_h, g_win_pie, FIR_NOUT, n);
            else ebm_pie_fir_run(g_fir_table, g_win_in, g_win_pie, FIR_NOUT);
            took[way] = cycles() - t;
            if (way) g_fir_wrong += diff_i16(g_win_c99, g_win_pie, FIR_NOUT) != 0u;
        }
        text("FIR ");
        number(n);
        text(" taps, cycles per sample: c99=");
        print_fixed3(ratio_x1000(took[0], FIR_NOUT));
        text(" fir_q15=");
        print_fixed3(ratio_x1000(took[1], FIR_NOUT));
        text(" fir_run=");
        print_fixed3(ratio_x1000(took[2], FIR_NOUT));
        newline();
    }
}

int main(void)
{
    delay_us(30000u);
    send_log();
    line("tsens_start", temperature());
    ebm_emit_who1(HF ? "ebm-s3-pie-dsp-bench-flash" : "ebm-s3-pie-dsp-bench-ram", 8388608u, 0);

    ebm_pie_dsp_enable();

    /* ==================== 1. DOT PRODUCT (ebm_pie_dot_i16) ==================== */
    g_rng = 0x13572468u;
    for (u32 i = 0u; i < DOT_N; ++i) {
        g_a[i] = next_i16();
        g_b[i] = next_i16();
    }
    i64 dot_c99 = ebm_c99_dot_i16(g_a, g_b, DOT_N);
    i64 dot_pie = ebm_pie_dot_i16(g_a, g_b, DOT_N);
    int dot_eq_main = (dot_c99 == dot_pie) ? 1 : 0;

    /* 1-bit fail-closed negative control on input a[513] */
    g_a[513] = (i16)(g_a[513] ^ 1);
    i64 dot_neg = ebm_pie_dot_i16(g_a, g_b, DOT_N);
    int dot_neg_caught = (dot_neg != dot_c99) ? 1 : 0;
    g_a[513] = (i16)(g_a[513] ^ 1);

    /* Edge sizes & unaligned fallback */
    static const u32 dot_lens[] = { 0u, 1u, 7u, 8u, 9u, 15u, 16u, 17u, 31u, 496u, 497u, 511u, 512u, 513u };
    int dot_edges_ok = 1;
    for (u32 idx = 0u; idx < sizeof(dot_lens) / sizeof(dot_lens[0]); ++idx) {
        u32 n = dot_lens[idx];
        if (ebm_c99_dot_i16(g_a, g_b, n) != ebm_pie_dot_i16(g_a, g_b, n)) dot_edges_ok = 0;
    }
    if (ebm_c99_dot_i16(g_a + 1, g_b + 1, 137u) != ebm_pie_dot_i16(g_a + 1, g_b + 1, 137u)) {
        dot_edges_ok = 0;
    }

    /* Adversarial rail-to-rail (-32768 * -32768) across 1024 samples -> 2^40 (exceeds 40-bit ACCX!) */
    for (u32 i = 0u; i < DOT_N; ++i) { g_a[i] = (i16)-32768; g_b[i] = (i16)-32768; }
    i64 dot_pos_rail_c99 = ebm_c99_dot_i16(g_a, g_b, DOT_N);
    i64 dot_pos_rail_pie = ebm_pie_dot_i16(g_a, g_b, DOT_N);
    /* Adversarial negative rail (-32768 * +32767) across 1024 samples -> negative 41-bit sum */
    for (u32 i = 0u; i < DOT_N; ++i) { g_a[i] = (i16)-32768; g_b[i] = (i16)32767; }
    i64 dot_neg_rail_c99 = ebm_c99_dot_i16(g_a, g_b, DOT_N);
    i64 dot_neg_rail_pie = ebm_pie_dot_i16(g_a, g_b, DOT_N);
    int dot_rails_ok = (dot_pos_rail_c99 == dot_pos_rail_pie &&
                        dot_pos_rail_pie == ((i64)1 << 40) &&
                        dot_neg_rail_c99 == dot_neg_rail_pie &&
                        dot_neg_rail_pie == ((i64)-32768 * (i64)32767 * (i64)DOT_N)) ? 1 : 0;

    /* Restore mixed data and run matched CCOUNT benchmark */
    g_rng = 0x13572468u;
    for (u32 i = 0u; i < DOT_N; ++i) { g_a[i] = next_i16(); g_b[i] = next_i16(); }
    volatile i64 dot_sink = 0;
    u32 t0 = cycles();
    for (u32 r = 0u; r < DOT_REPS; ++r) {
        dot_sink = ebm_c99_dot_i16(g_a, g_b, DOT_N);
        ebm_compiler_barrier();
    }
    u32 dot_c99_cyc = cycles() - t0;

    t0 = cycles();
    for (u32 r = 0u; r < DOT_REPS; ++r) {
        dot_sink = ebm_pie_dot_i16(g_a, g_b, DOT_N);
        ebm_compiler_barrier();
    }
    u32 dot_pie_cyc = cycles() - t0;
    (void)dot_sink;

    int dot_ok = (dot_eq_main && dot_neg_caught && dot_edges_ok && dot_rails_ok) ? 1 : 0;
    line("dot_ok",          (u32)dot_ok);
    line("dot_eq_main",     (u32)dot_eq_main);
    line("dot_neg_caught",  (u32)dot_neg_caught);
    line("dot_edges_ok",    (u32)dot_edges_ok);
    line("dot_rails_ok",    (u32)dot_rails_ok);
    line("dot_val_lo",      (u32)(u64)dot_pie);
    line("dot_val_hi",      (u32)((u64)dot_pie >> 32));
    line("dot_c99_cyc",     dot_c99_cyc);
    line("dot_pie_cyc",     dot_pie_cyc);
    line("dot_sp_x1000",    ratio_x1000(dot_c99_cyc, dot_pie_cyc));
    log_bench_summary("dot_i16", "sample", dot_c99_cyc, dot_pie_cyc, DOT_N * DOT_REPS);

    /* ==================== 2. Q15 FIR FILTER (ebm_pie_fir_q15) ==================== */
    g_rng = 0x2468ace1u;
    for (u32 i = 0u; i < FIR_NOUT + FIR_NTAPS + 16u; ++i) g_fir_x[i] = next_i16();
    build_sym_fir_q15(g_fir_h, FIR_NTAPS);

    ebm_c99_fir_q15(g_fir_x, g_fir_h, g_fir_y_c99, FIR_NOUT, FIR_NTAPS);
    ebm_pie_fir_q15(g_fir_x, g_fir_h, g_fir_y_pie, FIR_NOUT, FIR_NTAPS);
    u32 fir_mism = diff_i16(g_fir_y_c99, g_fir_y_pie, FIR_NOUT);
    u32 fir_c99_crc = crc_bytes((const u8 *)g_fir_y_c99, FIR_NOUT * 2u);
    u32 fir_pie_crc = crc_bytes((const u8 *)g_fir_y_pie, FIR_NOUT * 2u);

    /* 1-bit fail-closed negative control */
    g_fir_y_pie[127] = (i16)(g_fir_y_pie[127] ^ 1);
    int fir_neg_caught = (diff_i16(g_fir_y_c99, g_fir_y_pie, FIR_NOUT) == 1u &&
                          crc_bytes((const u8 *)g_fir_y_pie, FIR_NOUT * 2u) != fir_c99_crc) ? 1 : 0;
    g_fir_y_pie[127] = (i16)(g_fir_y_pie[127] ^ 1);

    fir_sweep();
    fir_lengths();
    int fir_edges_ok = g_fir_cases == 504u + 1536u + 9u && g_fir_wrong == 0u;

    /* Matched CCOUNT benchmark (256 outputs x 64 taps x 16 reps = 262,144 taps) */
    t0 = cycles();
    for (u32 r = 0u; r < FIR_REPS; ++r) {
        ebm_c99_fir_q15(g_fir_x, g_fir_h, g_fir_y_c99, FIR_NOUT, FIR_NTAPS);
        ebm_compiler_barrier();
    }
    u32 fir_c99_cyc = cycles() - t0;

    t0 = cycles();
    for (u32 r = 0u; r < FIR_REPS; ++r) {
        ebm_pie_fir_q15(g_fir_x, g_fir_h, g_fir_y_pie, FIR_NOUT, FIR_NTAPS);
        ebm_compiler_barrier();
    }
    u32 fir_pie_cyc = cycles() - t0;

    /* the same with a table that is made only once */
    ebm_pie_fir_prepare(g_fir_table, g_fir_h, FIR_NTAPS);
    t0 = cycles();
    for (u32 r = 0u; r < FIR_REPS; ++r) {
        ebm_pie_fir_run(g_fir_table, g_fir_x, g_fir_y_pie, FIR_NOUT);
        ebm_compiler_barrier();
    }
    u32 fir_run_cyc = cycles() - t0;

    int fir_ok = (fir_mism == 0u && fir_c99_crc == fir_pie_crc &&
                  fir_neg_caught && fir_edges_ok && diff_i16(g_fir_y_c99, g_fir_y_pie, FIR_NOUT) == 0u) ? 1 : 0;
    line("fir_ok",          (u32)fir_ok);
    line("fir_mism",        fir_mism);
    line("fir_c99_crc",     fir_c99_crc);
    line("fir_pie_crc",     fir_pie_crc);
    line("fir_neg_caught",  (u32)fir_neg_caught);
    line("fir_edges_ok",    (u32)fir_edges_ok);
    line("fir_cases",       g_fir_cases);
    line("fir_wrong",       g_fir_wrong);
    line("fir_c99_cyc",     fir_c99_cyc);
    line("fir_pie_cyc",     fir_pie_cyc);
    line("fir_run_cyc",     fir_run_cyc);
    line("fir_sp_x1000",    ratio_x1000(fir_c99_cyc, fir_pie_cyc));
    log_bench_summary("fir_q15", "tap", fir_c99_cyc, fir_pie_cyc, FIR_NOUT * FIR_NTAPS * FIR_REPS);
    log_bench_summary("fir_run", "tap", fir_c99_cyc, fir_run_cyc, FIR_NOUT * FIR_NTAPS * FIR_REPS);

    /* ==================== 3. COMPLEX MAG^2 (ebm_pie_cmag2_i16) ==================== */
    g_rng = 0x31415926u;
    for (u32 i = 0u; i < CMAG_PAIRS * 2u; ++i) g_iq[i] = next_i16();
    /* Inject exact rail-to-rail boundary pairs inside vector & tail regions */
    g_iq[0]  = -32768; g_iq[1]  = -32768; /* -> 0x80000000u */
    g_iq[2]  = -32768; g_iq[3]  =  32767; /* -> 0x7FFF0001u */
    g_iq[4]  =  32767; g_iq[5]  =  32767; /* -> 0x7FFE0002u */
    g_iq[6]  =      0; g_iq[7]  =      0; /* -> 0x00000000u */
    g_iq[8]  =      1; g_iq[9]  =      0; /* -> 0x00000001u */
    g_iq[10] =      0; g_iq[11] =     -1; /* -> 0x00000001u */
    g_iq[12] = -32768; g_iq[13] =      0; /* -> 0x40000000u */
    g_iq[14] =      0; g_iq[15] = -32768; /* -> 0x40000000u */

    ebm_c99_cmag2_i16(g_iq, g_mag2_c99, CMAG_PAIRS);
    ebm_pie_cmag2_i16(g_iq, g_mag2_pie, CMAG_PAIRS);
    u32 cmag_mism = diff_u32(g_mag2_c99, g_mag2_pie, CMAG_PAIRS);
    u32 cmag_c99_crc = crc_bytes((const u8 *)g_mag2_c99, CMAG_PAIRS * 4u);
    u32 cmag_pie_crc = crc_bytes((const u8 *)g_mag2_pie, CMAG_PAIRS * 4u);
    int cmag_rails_ok = (g_mag2_pie[0] == 0x80000000u &&
                         g_mag2_pie[1] == 0x7fff0001u &&
                         g_mag2_pie[2] == 0x7ffe0002u &&
                         g_mag2_pie[3] == 0x00000000u &&
                         g_mag2_pie[6] == 0x40000000u) ? 1 : 0;

    /* 1-bit fail-closed negative control */
    g_mag2_pie[255] ^= 1u;
    int cmag_neg_caught = (diff_u32(g_mag2_c99, g_mag2_pie, CMAG_PAIRS) == 1u &&
                           crc_bytes((const u8 *)g_mag2_pie, CMAG_PAIRS * 4u) != cmag_c99_crc) ? 1 : 0;
    g_mag2_pie[255] ^= 1u;

    /* Edge sizes & unaligned fallback */
    static const u32 cmag_lens[] = { 0u, 1u, 3u, 7u, 8u, 9u, 15u, 16u, 17u };
    int cmag_edges_ok = 1;
    for (u32 idx = 0u; idx < sizeof(cmag_lens) / sizeof(cmag_lens[0]); ++idx) {
        u32 np = cmag_lens[idx];
        ebm_c99_cmag2_i16(g_iq, g_mag2_c99, np);
        ebm_pie_cmag2_i16(g_iq, g_mag2_pie, np);
        if (diff_u32(g_mag2_c99, g_mag2_pie, np) != 0u) cmag_edges_ok = 0;
    }
    ebm_c99_cmag2_i16(g_iq + 2, g_mag2_c99 + 1, 19u);
    ebm_pie_cmag2_i16(g_iq + 2, g_mag2_pie + 1, 19u);
    if (diff_u32(g_mag2_c99 + 1, g_mag2_pie + 1, 19u) != 0u) cmag_edges_ok = 0;

    /* Matched CCOUNT benchmark (512 pairs x 64 reps = 32,768 complex bins) */
    t0 = cycles();
    for (u32 r = 0u; r < CMAG_REPS; ++r) {
        ebm_c99_cmag2_i16(g_iq, g_mag2_c99, CMAG_PAIRS);
        ebm_compiler_barrier();
    }
    u32 cmag_c99_cyc = cycles() - t0;

    t0 = cycles();
    for (u32 r = 0u; r < CMAG_REPS; ++r) {
        ebm_pie_cmag2_i16(g_iq, g_mag2_pie, CMAG_PAIRS);
        ebm_compiler_barrier();
    }
    u32 cmag_pie_cyc = cycles() - t0;

    int cmag_ok = (cmag_mism == 0u && cmag_c99_crc == cmag_pie_crc &&
                   cmag_rails_ok && cmag_neg_caught && cmag_edges_ok) ? 1 : 0;
    line("cmag_ok",         (u32)cmag_ok);
    line("cmag_mism",       cmag_mism);
    line("cmag_c99_crc",    cmag_c99_crc);
    line("cmag_pie_crc",    cmag_pie_crc);
    line("cmag_neg_caught", (u32)cmag_neg_caught);
    line("cmag_edges_ok",   (u32)cmag_edges_ok);
    line("cmag_rails_ok",   (u32)cmag_rails_ok);
    line("cmag_c99_cyc",    cmag_c99_cyc);
    line("cmag_pie_cyc",    cmag_pie_cyc);
    line("cmag_sp_x1000",   ratio_x1000(cmag_c99_cyc, cmag_pie_cyc));
    log_bench_summary("cmag2_i16", "bin", cmag_c99_cyc, cmag_pie_cyc, CMAG_PAIRS * CMAG_REPS);

    /* ==================== 4. Q15 WINDOW (ebm_pie_window_q15) ==================== */
    g_rng = 0x27182818u;
    for (u32 i = 0u; i < WIN_N; ++i) g_win_in[i] = next_i16();
    build_hann_q15(g_win_coef, WIN_N);

    /* Out-of-place check */
    ebm_c99_window_q15(g_win_in, g_win_coef, g_win_c99, WIN_N);
    ebm_pie_window_q15(g_win_in, g_win_coef, g_win_pie, WIN_N);
    u32 win_mism = diff_i16(g_win_c99, g_win_pie, WIN_N);
    u32 win_c99_crc = crc_bytes((const u8 *)g_win_c99, WIN_N * 2u);
    u32 win_pie_crc = crc_bytes((const u8 *)g_win_pie, WIN_N * 2u);

    /* In-place out == in check */
    for (u32 i = 0u; i < WIN_N; ++i) g_win_pie[i] = g_win_in[i];
    ebm_pie_window_q15(g_win_pie, g_win_coef, g_win_pie, WIN_N);
    int win_inplace_ok = (diff_i16(g_win_c99, g_win_pie, WIN_N) == 0u) ? 1 : 0;

    /* 1-bit fail-closed negative control */
    g_win_pie[511] = (i16)(g_win_pie[511] ^ 1);
    int win_neg_caught = (diff_i16(g_win_c99, g_win_pie, WIN_N) == 1u &&
                          crc_bytes((const u8 *)g_win_pie, WIN_N * 2u) != win_c99_crc) ? 1 : 0;
    g_win_pie[511] = (i16)(g_win_pie[511] ^ 1);

    /* Adversarial (-32768, -32768) -> +32767 Q15 saturation + edge lengths */
    static i16 win_rail_a[32] ALIGN16;
    static i16 win_rail_w[32] ALIGN16;
    for (u32 i = 0u; i < 32u; ++i) {
        win_rail_a[i] = (i & 1u) ? (i16)32767 : (i16)-32768;
        win_rail_w[i] = (i & 2u) ? (i16)32767 : (i16)-32768;
    }
    ebm_c99_window_q15(win_rail_a, win_rail_w, g_win_c99, 32u);
    ebm_pie_window_q15(win_rail_a, win_rail_w, g_win_pie, 32u);
    int win_rails_ok = (diff_i16(g_win_c99, g_win_pie, 32u) == 0u &&
                        g_win_pie[0] == 32767 && g_win_pie[1] == -32767 &&
                        g_win_pie[2] == -32767 && g_win_pie[3] == 32766) ? 1 : 0;

    static const u32 win_lens[] = { 0u, 1u, 7u, 8u, 9u, 15u, 16u, 17u, 24u, 25u, 32u, 33u };
    int win_edges_ok = 1;
    for (u32 idx = 0u; idx < sizeof(win_lens) / sizeof(win_lens[0]); ++idx) {
        u32 n = win_lens[idx];
        ebm_c99_window_q15(g_win_in, g_win_coef, g_win_c99, n);
        ebm_pie_window_q15(g_win_in, g_win_coef, g_win_pie, n);
        if (diff_i16(g_win_c99, g_win_pie, n) != 0u) win_edges_ok = 0;
    }
    ebm_c99_window_q15(g_win_in + 1, g_win_coef + 1, g_win_c99 + 1, 29u);
    ebm_pie_window_q15(g_win_in + 1, g_win_coef + 1, g_win_pie + 1, 29u);
    if (diff_i16(g_win_c99 + 1, g_win_pie + 1, 29u) != 0u) win_edges_ok = 0;

    /* Matched CCOUNT benchmark (1024 samples x 64 reps = 65,536 samples) */
    t0 = cycles();
    for (u32 r = 0u; r < WIN_REPS; ++r) {
        ebm_c99_window_q15(g_win_in, g_win_coef, g_win_c99, WIN_N);
        ebm_compiler_barrier();
    }
    u32 win_c99_cyc = cycles() - t0;

    t0 = cycles();
    for (u32 r = 0u; r < WIN_REPS; ++r) {
        ebm_pie_window_q15(g_win_in, g_win_coef, g_win_pie, WIN_N);
        ebm_compiler_barrier();
    }
    u32 win_pie_cyc = cycles() - t0;

    int win_ok = (win_mism == 0u && win_c99_crc == win_pie_crc &&
                  win_inplace_ok && win_neg_caught && win_rails_ok && win_edges_ok) ? 1 : 0;
    line("win_ok",          (u32)win_ok);
    line("win_mism",        win_mism);
    line("win_c99_crc",     win_c99_crc);
    line("win_pie_crc",     win_pie_crc);
    line("win_inplace_ok",  (u32)win_inplace_ok);
    line("win_neg_caught",  (u32)win_neg_caught);
    line("win_edges_ok",    (u32)win_edges_ok);
    line("win_rails_ok",    (u32)win_rails_ok);
    line("win_c99_cyc",     win_c99_cyc);
    line("win_pie_cyc",     win_pie_cyc);
    line("win_sp_x1000",    ratio_x1000(win_c99_cyc, win_pie_cyc));
    log_bench_summary("window_q15", "sample", win_c99_cyc, win_pie_cyc, WIN_N * WIN_REPS);

    int all_ok = (dot_ok && fir_ok && cmag_ok && win_ok) ? 1 : 0;
    line("pie_dsp_all_ok",  (u32)all_ok);
    line("DONE",            temperature());
    flush();
    return 0;
}
