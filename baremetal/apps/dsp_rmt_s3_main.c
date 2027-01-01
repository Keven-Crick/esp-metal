/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3 Zero-SDK App:
 *   1A. Q15 Radix-2 DIT FFT (N=256 & N=1024) PIE 128-bit SIMD vs Scalar C99 A/B benchmark
 *       + single/dual tone + zero/DC + 1-LSB fail-closed mismatch negative controls.
 *   1B. OS-Free Dual-Core Live Hardware Spectrum Pipeline:
 *       CPU0 APB_SARADC + GDMA (50 kS/s) -> Lock-Free SPSC -> CPU1 PIE FFT (STEP_WAVE vs QUIET).
 *   2A. Hardware RMT TX->RX Internal GPIO-Matrix Loopback (NEC IR @ 1 MHz, WS2812B @ 40/10 MHz, muted).
 *   2B. Hardware MCPWM0 Servo (50 Hz 1000/1500/2000 us) + 20 kHz Complementary H-Bridge (RED/FED=1 us)
 *       -> Dual-Channel Hardware Capture (CAP0/CAP1) + muted negative control. */
#include "ebm.h"
#include "ebm_types.h"
#include "ebm_fft.h"
#include "sar_adc_dma.h"
#include "rmt_hw.h"
#include "mcpwm_hw.h"
#include "ebm_telemetry.h"

#define ALIGN16 __attribute__((aligned(16)))

static i16 g_in_x[1024] ALIGN16;
static i16 g_sc_out[2048] ALIGN16;
static i16 g_pie_out[2048] ALIGN16;
static u16 g_mag_tmp[512] ALIGN16;

/* Preserved buffers for EBM1 CRC-32C binary telemetry export */
static i16 g_ebm_s1_256[512] ALIGN16;
static i16 g_ebm_d2_256[512] ALIGN16;
static i16 g_ebm_s1_1024[2048] ALIGN16;
static u16 g_spec256_step[128] ALIGN16;
static u16 g_spec256_quiet[128] ALIGN16;
static u16 g_spec1024_step[512] ALIGN16;
static u16 g_spec1024_quiet[512] ALIGN16;

static u32 crc_i16(const i16 *p, u32 count)
{
    return ~ebm_crc32c_update(0xffffffffu, (const u8 *)p, count * 2u);
}

static u32 max_abs_i16(const i16 *p, u32 count)
{
    u32 mx = 0u;
    for (u32 i = 0u; i < count; ++i) {
        i32 v = (i32)p[i];
        if (v < 0) v = -v;
        if ((u32)v > mx) mx = (u32)v;
    }
    return mx;
}

static void log_packed(const char *pfx, const char *keys_nul, const u32 *vals, u32 n)
{
    const char *p = keys_nul;
    for (u32 i = 0u; i < n; ++i) {
        text(pfx);
        field(p, vals[i]);
        newline();
        while (*p++) {}
    }
}

static void log_spec(const char *pfx, const ebm_dual_spec_res_t *r)
{
    static const char ks[] =
        "_ok=\0_valid=\0_badch=\0_baddesc=\0_ovrrun=\0_frames=\0_overlap=\0"
        "_acq_cyc=\0_c1_cyc=\0_adc_min=\0_adc_max=\0_pk_bin=\0_pk_mag=\0"
        "_h3_mag=\0_h5_mag=\0_h7_mag=\0";
    u32 vs[16] = {
        (u32)r->ok, r->valid_samples, r->bad_ch_tags, r->bad_descs, r->spsc_overruns,
        r->cpu1_frames_done, r->cpu1_frames_overlapped, r->acq_cyc, r->cpu1_fft_cyc_mean,
        r->adc_min, r->adc_max, r->peak_bin, r->peak_mag, r->harm3_mag, r->harm5_mag,
        r->harm7_mag
    };
    log_packed(pfx, ks, vs, 16u);
}

static void log_servo(const char *pfx, const ebm_mcpwm_cap_stats_t *s)
{
    static const char ks[] =
        "_n=\0_hi_min=\0_hi_max=\0_hi_mean=\0_pr_min=\0_pr_max=\0_pr_mean=\0";
    u32 vs[7] = {
        s->n_cycles, s->high_min_ticks, s->high_max_ticks, s->high_mean_ticks,
        s->per_min_ticks, s->per_max_ticks, s->per_mean_ticks
    };
    log_packed(pfx, ks, vs, 7u);
}

int main(void)
{
    send_log();
    u32 ts = temperature();
    line("tsens", ts);
    ebm_emit_who1(HF ? "ebm-s3-dsp-rmt-flash" : "ebm-s3-dsp-rmt-ram", 8388608u, 0);

    int irq_ok = irq_test();
    int mc_ok  = multicore_test();
    line("irq_ok", (u32)irq_ok);
    line("mc_ok",  (u32)mc_ok);
    line("adc_start", adc_start_value());

    /* ==================== BREAKTHROUGH 1A: PIE SIMD Q15 FFT ==================== */
    ebm_fft_pie_enable();

    /* --- N = 256 Single Tone (bin 19, A=28000, Hann) --- */
    (void)ebm_fft_synth_tone_q15(g_in_x, 256u, 19u, 28000, 0, 0);
    (void)ebm_fft_q15_scalar(g_in_x, g_sc_out, 256u, 1);
    (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 256u, 1);
    u32 f256_s1_diff = ebm_fft_max_abs_diff(g_sc_out, g_pie_out, 512u);
    u32 f256_s1_sc_crc = crc_i16(g_sc_out, 512u);
    u32 f256_s1_pie_crc = crc_i16(g_pie_out, 512u);
    ebm_fft_mag_q15(g_pie_out, g_mag_tmp, 128u);
    u16 f256_s1_pkm = 0u;
    u32 f256_s1_pkb = ebm_fft_peak_bin(g_mag_tmp, 1u, 128u, &f256_s1_pkm);
    for (u32 i = 0u; i < 512u; ++i) g_ebm_s1_256[i] = g_pie_out[i];

    /* Fail-closed 1-LSB mismatch negative control on PIE output */
    g_pie_out[38] = (i16)(g_pie_out[38] ^ 1);
    u32 f256_neg_diff = ebm_fft_max_abs_diff(g_sc_out, g_pie_out, 512u);
    u32 f256_neg_crc  = crc_i16(g_pie_out, 512u);
    u32 f256_neg_caught = (f256_neg_diff == 1u && f256_neg_crc != f256_s1_sc_crc) ? 1u : 0u;
    g_pie_out[38] = (i16)(g_pie_out[38] ^ 1);

    /* Matched timing benchmark for N=256 (REPS=16) */
    u32 t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        (void)ebm_fft_q15_scalar(g_in_x, g_sc_out, 256u, 1);
        ebm_compiler_barrier();
    }
    u32 f256_sc_cyc = cycles() - t0;

    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 256u, 1);
        ebm_compiler_barrier();
    }
    u32 f256_pie_cyc = cycles() - t0;

    /* --- N = 256 Dual Tone (bin 19 A=14000 sin + bin 63 A=12000 cos, Hann) --- */
    (void)ebm_fft_synth_tone_q15(g_in_x, 256u, 19u, 14000, 0, 0);
    (void)ebm_fft_synth_tone_q15(g_in_x, 256u, 63u, 12000, 1, 1);
    (void)ebm_fft_q15_scalar(g_in_x, g_sc_out, 256u, 1);
    (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 256u, 1);
    u32 f256_d2_diff = ebm_fft_max_abs_diff(g_sc_out, g_pie_out, 512u);
    u32 f256_d2_sc_crc = crc_i16(g_sc_out, 512u);
    u32 f256_d2_pie_crc = crc_i16(g_pie_out, 512u);
    for (u32 i = 0u; i < 512u; ++i) g_ebm_d2_256[i] = g_pie_out[i];

    /* --- N = 256 Zero & DC Negative Controls --- */
    for (u32 i = 0u; i < 256u; ++i) g_in_x[i] = 0;
    (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 256u, 1);
    u32 f256_zero_max = max_abs_i16(g_pie_out, 512u);

    for (u32 i = 0u; i < 256u; ++i) g_in_x[i] = 16384;
    (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 256u, 0);
    u32 f256_dc0 = (u32)(i32)g_pie_out[0];
    u32 f256_dc_non0 = max_abs_i16(g_pie_out + 2u, 510u);

    /* --- N = 1024 Single Tone (bin 77, A=28000, Hann) --- */
    (void)ebm_fft_synth_tone_q15(g_in_x, 1024u, 77u, 28000, 0, 0);
    (void)ebm_fft_q15_scalar(g_in_x, g_sc_out, 1024u, 1);
    (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 1024u, 1);
    u32 f1024_s1_diff = ebm_fft_max_abs_diff(g_sc_out, g_pie_out, 2048u);
    u32 f1024_s1_sc_crc = crc_i16(g_sc_out, 2048u);
    u32 f1024_s1_pie_crc = crc_i16(g_pie_out, 2048u);
    ebm_fft_mag_q15(g_pie_out, g_mag_tmp, 512u);
    u16 f1024_s1_pkm = 0u;
    u32 f1024_s1_pkb = ebm_fft_peak_bin(g_mag_tmp, 1u, 512u, &f1024_s1_pkm);
    for (u32 i = 0u; i < 2048u; ++i) g_ebm_s1_1024[i] = g_pie_out[i];

    /* Matched timing benchmark for N=1024 (REPS=8) */
    t0 = cycles();
    for (u32 r = 0u; r < 8u; ++r) {
        (void)ebm_fft_q15_scalar(g_in_x, g_sc_out, 1024u, 1);
        ebm_compiler_barrier();
    }
    u32 f1024_sc_cyc = cycles() - t0;

    t0 = cycles();
    for (u32 r = 0u; r < 8u; ++r) {
        (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 1024u, 1);
        ebm_compiler_barrier();
    }
    u32 f1024_pie_cyc = cycles() - t0;

    /* --- N = 1024 Dual Tone (bin 77 A=14000 sin + bin 251 A=12000 cos, Hann) --- */
    (void)ebm_fft_synth_tone_q15(g_in_x, 1024u, 77u, 14000, 0, 0);
    (void)ebm_fft_synth_tone_q15(g_in_x, 1024u, 251u, 12000, 1, 1);
    (void)ebm_fft_q15_scalar(g_in_x, g_sc_out, 1024u, 1);
    (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 1024u, 1);
    u32 f1024_d2_diff = ebm_fft_max_abs_diff(g_sc_out, g_pie_out, 2048u);
    u32 f1024_d2_sc_crc = crc_i16(g_sc_out, 2048u);
    u32 f1024_d2_pie_crc = crc_i16(g_pie_out, 2048u);

    /* --- N = 1024 Zero & DC Negative Controls --- */
    for (u32 i = 0u; i < 1024u; ++i) g_in_x[i] = 0;
    (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 1024u, 1);
    u32 f1024_zero_max = max_abs_i16(g_pie_out, 2048u);

    for (u32 i = 0u; i < 1024u; ++i) g_in_x[i] = 16384;
    (void)ebm_fft_q15_pie(g_in_x, g_pie_out, 1024u, 0);
    u32 f1024_dc0 = (u32)(i32)g_pie_out[0];
    u32 f1024_dc_non0 = max_abs_i16(g_pie_out + 2u, 2046u);

    int fft_all_ok = (f256_s1_diff == 0u && f256_d2_diff == 0u && f256_s1_pkb == 19u &&
                      f256_zero_max == 0u && f256_dc_non0 == 0u && f256_neg_caught == 1u &&
                      f1024_s1_diff == 0u && f1024_d2_diff == 0u && f1024_s1_pkb == 77u &&
                      f1024_zero_max == 0u && f1024_dc_non0 == 0u) ? 1 : 0;

    static const char fft_ks[] =
        "fft_all_ok=\0f256_s1_diff=\0f256_s1_sc_crc=\0f256_s1_pie_crc=\0"
        "f256_s1_pkb=\0f256_s1_pkm=\0f256_neg_caught=\0f256_neg_crc=\0"
        "f256_sc_cyc16=\0f256_pie_cyc16=\0f256_d2_diff=\0f256_d2_sc_crc=\0"
        "f256_d2_pie_crc=\0f256_zero_max=\0f256_dc0=\0f256_dc_non0=\0"
        "f1024_s1_diff=\0f1024_s1_sc_crc=\0f1024_s1_pie_crc=\0f1024_s1_pkb=\0"
        "f1024_s1_pkm=\0f1024_sc_cyc8=\0f1024_pie_cyc8=\0f1024_d2_diff=\0"
        "f1024_d2_sc_crc=\0f1024_d2_pie_crc=\0f1024_zero_max=\0f1024_dc0=\0"
        "f1024_dc_non0=\0";
    u32 fft_vs[29] = {
        (u32)fft_all_ok, f256_s1_diff, f256_s1_sc_crc, f256_s1_pie_crc,
        f256_s1_pkb, f256_s1_pkm, f256_neg_caught, f256_neg_crc,
        f256_sc_cyc, f256_pie_cyc, f256_d2_diff, f256_d2_sc_crc,
        f256_d2_pie_crc, f256_zero_max, f256_dc0, f256_dc_non0,
        f1024_s1_diff, f1024_s1_sc_crc, f1024_s1_pie_crc, f1024_s1_pkb,
        f1024_s1_pkm, f1024_sc_cyc, f1024_pie_cyc, f1024_d2_diff,
        f1024_d2_sc_crc, f1024_d2_pie_crc, f1024_zero_max, f1024_dc0,
        f1024_dc_non0
    };
    log_packed("", fft_ks, fft_vs, 29u);

    /* ==================== BREAKTHROUGH 1B: DUAL-CORE ADC->FFT PIPELINE ==================== */
    int c1_up = ebm_dual_spec_start_cpu1();
    line("dual_cpu1_up", (u32)c1_up);
    ebm_dual_spec_res_t r_s256, r_q256, r_s1024, r_q1024;
    int ok_s256 = 0, ok_q256 = 0, ok_s1024 = 0, ok_q1024 = 0;
    if (c1_up) {
        ok_s256  = ebm_dual_spec_capture(256u,  320u, g_spec256_step,   &r_s256);
        ok_q256  = ebm_dual_spec_capture(256u,    0u, g_spec256_quiet,  &r_q256);
        ok_s1024 = ebm_dual_spec_capture(1024u, 320u, g_spec1024_step,  &r_s1024);
        ok_q1024 = ebm_dual_spec_capture(1024u,   0u, g_spec1024_quiet, &r_q1024);
        ebm_dual_spec_stop_cpu1();
    }
    log_spec("sp256_step",  &r_s256);
    log_spec("sp256_quiet", &r_q256);
    log_spec("sp1024_step", &r_s1024);
    log_spec("sp1024_quiet",&r_q1024);
    int dual_all_ok = (c1_up && ok_s256 && ok_q256 && ok_s1024 && ok_q1024 &&
                       r_s256.peak_bin == 8u && r_s1024.peak_bin == 32u &&
                       r_s256.peak_mag > r_q256.peak_mag * 10u &&
                       r_s1024.peak_mag > r_q1024.peak_mag * 10u) ? 1 : 0;
    line("dual_all_ok", (u32)dual_all_ok);

    /* ==================== BREAKTHROUGH 2A: HARDWARE RMT LOOPBACK (GPIO2) ==================== */
    u32 tx_syms[48], rx_syms[48];
    u32 rx_cnt = 0u, int_raw = 0u;

    /* 1. NEC 32-bit IR @ 1 MHz (div=80, 1 us tick) */
    u32 n_nec = ebm_rmt_nec_encode(0x00ff12edu, tx_syms, 48u);
    u32 nec_int = 0u;
    int rmt_nec_xf = ebm_rmt_loopback_xfer(2u, 80u, 12000u, tx_syms, n_nec,
                                           rx_syms, 48u, &rx_cnt, &nec_int, 0, 0u);
    ebm_nec_result_t nec;
    nec.payload = 0u; nec.rx_syms = rx_cnt; nec.lead_h = 0u; nec.lead_l = 0u;
    nec.mark_min = 0u; nec.mark_max = 0u; nec.b0_l_min = 0u; nec.b0_l_max = 0u;
    nec.b1_l_min = 0u; nec.b1_l_max = 0u; nec.checksum_ok = 0;
    int rmt_nec_dec = rmt_nec_xf ? ebm_rmt_nec_decode(rx_syms, rx_cnt, &nec) : 0;
    int rmt_nec_ok = (rmt_nec_xf && rmt_nec_dec && nec.payload == 0x00ff12edu) ? 1 : 0;

    /* 2. WS2812B 24-bit RGB (0xA55A3C) @ 40 MHz (div=2, 25 ns tick) */
    u32 n_ws40 = ebm_rmt_ws2812_encode(0xa55a3cu, 16u, 34u, 32u, 18u, tx_syms, 48u);
    u32 ws40_int = 0u;
    int rmt_ws40_xf = ebm_rmt_loopback_xfer(2u, 2u, 2000u, tx_syms, n_ws40,
                                            rx_syms, 48u, &rx_cnt, &ws40_int, 0, 0u);
    ebm_ws2812_result_t ws40;
    ws40.rgb24 = 0u; ws40.rx_syms = rx_cnt;
    ws40.t0h_min = ws40.t0h_max = ws40.t0l_min = ws40.t0l_max = 0u;
    ws40.t1h_min = ws40.t1h_max = ws40.t1l_min = ws40.t1l_max = 0u;
    int rmt_ws40_dec = rmt_ws40_xf ? ebm_rmt_ws2812_decode(rx_syms, rx_cnt, 24u, &ws40) : 0;
    int rmt_ws40_ok = (rmt_ws40_xf && rmt_ws40_dec && ws40.rgb24 == 0xa55a3cu) ? 1 : 0;

    /* 3. WS2812B 24-bit RGB (0xA55A3C) @ 10 MHz (div=8, 100 ns tick) */
    u32 n_ws10 = ebm_rmt_ws2812_encode(0xa55a3cu, 4u, 8u, 8u, 4u, tx_syms, 48u);
    int rmt_ws10_xf = ebm_rmt_loopback_xfer(2u, 8u, 500u, tx_syms, n_ws10,
                                            rx_syms, 48u, &rx_cnt, &int_raw, 0, 0u);
    ebm_ws2812_result_t ws10;
    ws10.rgb24 = 0u; ws10.rx_syms = rx_cnt;
    ws10.t0h_min = ws10.t0h_max = ws10.t0l_min = ws10.t0l_max = 0u;
    ws10.t1h_min = ws10.t1h_max = ws10.t1l_min = ws10.t1l_max = 0u;
    int rmt_ws10_dec = rmt_ws10_xf ? ebm_rmt_ws2812_decode(rx_syms, rx_cnt, 6u, &ws10) : 0;
    int rmt_ws10_ok = (rmt_ws10_xf && rmt_ws10_dec && ws10.rgb24 == 0xa55a3cu) ? 1 : 0;

    /* 4. Fail-closed muted RMT controls (1 MHz & 40 MHz, 20 ms observation each -> 0 RX symbols) */
    u32 mute1_cnt = 99u, mute1_int = 0u;
    int rmt_mute1_ok = ebm_rmt_loopback_xfer(2u, 80u, 12000u, NULL, 0u,
                                             NULL, 0u, &mute1_cnt, &mute1_int, 1, 20000u);
    u32 mute40_cnt = 99u, mute40_int = 0u;
    int rmt_mute40_ok = ebm_rmt_loopback_xfer(2u, 2u, 2000u, NULL, 0u,
                                              NULL, 0u, &mute40_cnt, &mute40_int, 1, 20000u);
    int rmt_all_ok = (rmt_nec_ok && rmt_ws40_ok && rmt_ws10_ok &&
                      rmt_mute1_ok && rmt_mute40_ok) ? 1 : 0;
    static const char rmt_ks[] =
        "rmt_nec_ok=\0rmt_nec_payload=\0rmt_nec_syms=\0rmt_nec_int=\0"
        "rmt_nec_lead_h=\0rmt_nec_lead_l=\0rmt_nec_mark_min=\0rmt_nec_mark_max=\0"
        "rmt_nec_b0_min=\0rmt_nec_b0_max=\0rmt_nec_b1_min=\0rmt_nec_b1_max=\0"
        "rmt_ws40_ok=\0rmt_ws40_rgb=\0rmt_ws40_syms=\0rmt_ws40_int=\0"
        "rmt_ws40_t0h_min=\0rmt_ws40_t0h_max=\0rmt_ws40_t0l_min=\0rmt_ws40_t0l_max=\0"
        "rmt_ws40_t1h_min=\0rmt_ws40_t1h_max=\0rmt_ws40_t1l_min=\0rmt_ws40_t1l_max=\0"
        "rmt_ws10_ok=\0rmt_ws10_rgb=\0rmt_ws10_syms=\0rmt_ws10_t0h_min=\0"
        "rmt_ws10_t0h_max=\0rmt_ws10_t1h_min=\0rmt_ws10_t1h_max=\0"
        "rmt_mute1_ok=\0rmt_mute1_syms=\0rmt_mute40_ok=\0rmt_mute40_syms=\0rmt_all_ok=\0";
    u32 rmt_vs[36] = {
        (u32)rmt_nec_ok, nec.payload, nec.rx_syms, nec_int,
        nec.lead_h, nec.lead_l, nec.mark_min, nec.mark_max,
        nec.b0_l_min, nec.b0_l_max, nec.b1_l_min, nec.b1_l_max,
        (u32)rmt_ws40_ok, ws40.rgb24, ws40.rx_syms, ws40_int,
        ws40.t0h_min, ws40.t0h_max, ws40.t0l_min, ws40.t0l_max,
        ws40.t1h_min, ws40.t1h_max, ws40.t1l_min, ws40.t1l_max,
        (u32)rmt_ws10_ok, ws10.rgb24, ws10.rx_syms, ws10.t0h_min,
        ws10.t0h_max, ws10.t1h_min, ws10.t1h_max,
        (u32)rmt_mute1_ok, mute1_cnt, (u32)rmt_mute40_ok, mute40_cnt, (u32)rmt_all_ok
    };
    log_packed("", rmt_ks, rmt_vs, 36u);

    /* ==================== BREAKTHROUGH 2B: HARDWARE MCPWM0 + CAPTURE (GPIO3/4) ==================== */
    ebm_mcpwm_suite_t mp;
    int mp_ok = ebm_mcpwm_run_suite(3u, 4u, &mp);
    line("mp_all_ok",     (u32)mp_ok);
    line("mp_cap_hz",     mp.cap_clk_hz);
    line("mp_cal_ticks",  mp.cap_cal_ticks);
    line("mp_cal_cyc",    mp.cap_cal_cpu_cyc);
    log_servo("mp_s1000", &mp.servo_1000);
    log_servo("mp_s1500", &mp.servo_1500);
    log_servo("mp_s2000", &mp.servo_2000);
    static const char hb_ks[] =
        "mp_hb_n=\0mp_hb_pr_min=\0mp_hb_pr_max=\0mp_hb_pr_mean=\0"
        "mp_hb_ahi_min=\0mp_hb_ahi_max=\0mp_hb_ahi_mean=\0"
        "mp_hb_bhi_min=\0mp_hb_bhi_max=\0mp_hb_bhi_mean=\0"
        "mp_hb_red_min=\0mp_hb_red_max=\0mp_hb_red_mean=\0"
        "mp_hb_fed_min=\0mp_hb_fed_max=\0mp_hb_fed_mean=\0"
        "mp_hb_ovl_err=\0mp_mute_c0=\0mp_mute_c1=\0";
    u32 hb_vs[19] = {
        mp.hbridge_20k.n_cycles, mp.hbridge_20k.per_min_ticks, mp.hbridge_20k.per_max_ticks,
        mp.hbridge_20k.per_mean_ticks, mp.hbridge_20k.a_hi_min_ticks, mp.hbridge_20k.a_hi_max_ticks,
        mp.hbridge_20k.a_hi_mean_ticks, mp.hbridge_20k.b_hi_min_ticks, mp.hbridge_20k.b_hi_max_ticks,
        mp.hbridge_20k.b_hi_mean_ticks, mp.hbridge_20k.red_min_ticks, mp.hbridge_20k.red_max_ticks,
        mp.hbridge_20k.red_mean_ticks, mp.hbridge_20k.fed_min_ticks, mp.hbridge_20k.fed_max_ticks,
        mp.hbridge_20k.fed_mean_ticks, mp.hbridge_20k.overlap_errors, mp.muted_cap0_edges,
        mp.muted_cap1_edges
    };
    log_packed("", hb_ks, hb_vs, 19u);

    int all_ok = (irq_ok && mc_ok && fft_all_ok && dual_all_ok && rmt_all_ok && mp_ok) ? 1 : 0;
    line("dsp_rmt_all_ok", (u32)all_ok);

    /* ==================== EBM1 v1 CRC-32C BINARY TELEMETRY STREAM ==================== */
    /* 10 frames (4352 i16 components):
     *   0: N=256 single-tone PIE complex (512 i16)
     *   1: N=256 dual-tone PIE complex   (512 i16)
     * 2..5: N=1024 single-tone PIE complex (4 x 512 = 2048 i16)
     *   6: Live CPU1 SPEC256_STEP mag    (128 i16)
     *   7: Live CPU1 SPEC256_QUIET mag   (128 i16)
     *   8: Live CPU1 SPEC1024_STEP mag   (512 i16)
     *   9: Live CPU1 SPEC1024_QUIET mag  (512 i16) */
    line("EBM1_BEGIN", 4352u);
    ebm_stream_out_t stream;
    ebm_stream_init(&stream, ebm_serial_sink, NULL);
    (void)ebm_stream_emit_i16(&stream, g_ebm_s1_256, 512u);
    (void)ebm_stream_emit_i16(&stream, g_ebm_d2_256, 512u);
    (void)ebm_stream_emit_i16(&stream, g_ebm_s1_1024 +    0u, 512u);
    (void)ebm_stream_emit_i16(&stream, g_ebm_s1_1024 +  512u, 512u);
    (void)ebm_stream_emit_i16(&stream, g_ebm_s1_1024 + 1024u, 512u);
    (void)ebm_stream_emit_i16(&stream, g_ebm_s1_1024 + 1536u, 512u);
    (void)ebm_stream_emit_i16(&stream, (const i16 *)g_spec256_step,   128u);
    (void)ebm_stream_emit_i16(&stream, (const i16 *)g_spec256_quiet,  128u);
    (void)ebm_stream_emit_i16(&stream, (const i16 *)g_spec1024_step,  512u);
    (void)ebm_stream_emit_i16(&stream, (const i16 *)g_spec1024_quiet, 512u);
    (void)ebm_stream_close(&stream, all_ok);
    newline();
    flush();

    line("DONE", temperature());
    return 0;
}
