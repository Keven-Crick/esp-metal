/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-C3 Zero-SDK App:
 *   1. Cross-ISA portable C99 scalar Q15 FFT (N=256) bit-exactness verification (matches S3 PIE!).
 *   2. Hardware RMT TX->RX Internal GPIO-Matrix Loopback on GPIO5 (0 external wires):
 *      NEC 32-bit IR @ 1 MHz (0x00FF12ED), WS2812B 24-bit RGB @ 40 MHz & 10 MHz (0xA55A3C),
 *      plus fail-closed muted controls (0 RX symbols). */
#include "ebm.h"
#include "ebm_types.h"
#include "ebm_fft.h"
#include "rmt_hw.h"
#include "ebm_telemetry.h"

#define ALIGN16 __attribute__((aligned(16)))

static i16 g_in_x[256] ALIGN16;
static i16 g_fft_s1[512] ALIGN16;
static i16 g_fft_d2[512] ALIGN16;
static i16 g_fft_tmp[512] ALIGN16;
static u16 g_mag_tmp[128] ALIGN16;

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

int main(void)
{
    send_log();
    u32 ts = temperature();
    line("tsens", ts);
    ebm_emit_who1(HF ? "ebm-c3-rmt-flash" : "ebm-c3-rmt-ram", 0u, 0);

    int irq_ok = irq_test();
    line("irq_ok", (u32)irq_ok);

    /* ==================== 1. CROSS-ISA PORTABLE SCALAR Q15 FFT (N=256) ==================== */
    (void)ebm_fft_synth_tone_q15(g_in_x, 256u, 19u, 28000, 0, 0);
    u32 t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        (void)ebm_fft_q15_scalar(g_in_x, g_fft_s1, 256u, 1);
        ebm_compiler_barrier();
    }
    u32 f256_sc_cyc = cycles() - t0;
    u32 f256_s1_crc = crc_i16(g_fft_s1, 512u);
    ebm_fft_mag_q15(g_fft_s1, g_mag_tmp, 128u);
    u16 f256_s1_pkm = 0u;
    u32 f256_s1_pkb = ebm_fft_peak_bin(g_mag_tmp, 1u, 128u, &f256_s1_pkm);

    (void)ebm_fft_synth_tone_q15(g_in_x, 256u, 19u, 14000, 0, 0);
    (void)ebm_fft_synth_tone_q15(g_in_x, 256u, 63u, 12000, 1, 1);
    (void)ebm_fft_q15_scalar(g_in_x, g_fft_d2, 256u, 1);
    u32 f256_d2_crc = crc_i16(g_fft_d2, 512u);

    for (u32 i = 0u; i < 256u; ++i) g_in_x[i] = 0;
    (void)ebm_fft_q15_scalar(g_in_x, g_fft_tmp, 256u, 1);
    u32 f256_zero_max = max_abs_i16(g_fft_tmp, 512u);

    for (u32 i = 0u; i < 256u; ++i) g_in_x[i] = 16384;
    (void)ebm_fft_q15_scalar(g_in_x, g_fft_tmp, 256u, 0);
    u32 f256_dc0 = (u32)(i32)g_fft_tmp[0];
    u32 f256_dc_non0 = max_abs_i16(g_fft_tmp + 2u, 510u);

    int fft_ok = (f256_s1_pkb == 19u && f256_zero_max == 0u && f256_dc_non0 == 0u) ? 1 : 0;
    line("fft_all_ok",     (u32)fft_ok);
    line("f256_sc_cyc16",  f256_sc_cyc);
    line("f256_s1_sc_crc", f256_s1_crc);
    line("f256_s1_pkb",    f256_s1_pkb);
    line("f256_s1_pkm",    f256_s1_pkm);
    line("f256_d2_sc_crc", f256_d2_crc);
    line("f256_zero_max",  f256_zero_max);
    line("f256_dc0",       f256_dc0);
    line("f256_dc_non0",   f256_dc_non0);

    /* ==================== 2. HARDWARE RMT TX->RX LOOPBACK ON GPIO5 ==================== */
    u32 tx_syms[48], rx_syms[48];
    u32 rx_cnt = 0u, int_raw = 0u;

    /* 1. NEC 32-bit IR @ 1 MHz (div=80, 1 us tick) */
    u32 n_nec = ebm_rmt_nec_encode(0x00ff12edu, tx_syms, 48u);
    int rmt_nec_xf = ebm_rmt_loopback_xfer(5u, 80u, 12000u, tx_syms, n_nec,
                                           rx_syms, 48u, &rx_cnt, &int_raw, 0, 0u);
    ebm_nec_result_t nec;
    int rmt_nec_dec = rmt_nec_xf ? ebm_rmt_nec_decode(rx_syms, rx_cnt, &nec) : 0;
    int rmt_nec_ok = (rmt_nec_xf && rmt_nec_dec && nec.payload == 0x00ff12edu) ? 1 : 0;
    line("rmt_nec_ok",       (u32)rmt_nec_ok);
    line("rmt_nec_payload",  nec.payload);
    line("rmt_nec_syms",     rx_cnt);
    line("rmt_nec_int",      int_raw);
    line("rmt_nec_lead_h",   nec.lead_h);
    line("rmt_nec_lead_l",   nec.lead_l);
    line("rmt_nec_mark_min", nec.mark_min);
    line("rmt_nec_mark_max", nec.mark_max);
    line("rmt_nec_b0_min",   nec.b0_l_min);
    line("rmt_nec_b0_max",   nec.b0_l_max);
    line("rmt_nec_b1_min",   nec.b1_l_min);
    line("rmt_nec_b1_max",   nec.b1_l_max);

    /* 2. WS2812B 24-bit RGB (0xA55A3C) @ 40 MHz (div=2, 25 ns tick) */
    u32 n_ws40 = ebm_rmt_ws2812_encode(0xa55a3cu, 16u, 34u, 32u, 18u, tx_syms, 48u);
    int rmt_ws40_xf = ebm_rmt_loopback_xfer(5u, 2u, 2000u, tx_syms, n_ws40,
                                            rx_syms, 48u, &rx_cnt, &int_raw, 0, 0u);
    ebm_ws2812_result_t ws40;
    int rmt_ws40_dec = rmt_ws40_xf ? ebm_rmt_ws2812_decode(rx_syms, rx_cnt, 24u, &ws40) : 0;
    int rmt_ws40_ok = (rmt_ws40_xf && rmt_ws40_dec && ws40.rgb24 == 0xa55a3cu) ? 1 : 0;
    line("rmt_ws40_ok",      (u32)rmt_ws40_ok);
    line("rmt_ws40_rgb",     ws40.rgb24);
    line("rmt_ws40_syms",    rx_cnt);
    line("rmt_ws40_int",     int_raw);
    line("rmt_ws40_t0h_min", ws40.t0h_min);
    line("rmt_ws40_t0h_max", ws40.t0h_max);
    line("rmt_ws40_t0l_min", ws40.t0l_min);
    line("rmt_ws40_t0l_max", ws40.t0l_max);
    line("rmt_ws40_t1h_min", ws40.t1h_min);
    line("rmt_ws40_t1h_max", ws40.t1h_max);
    line("rmt_ws40_t1l_min", ws40.t1l_min);
    line("rmt_ws40_t1l_max", ws40.t1l_max);

    /* 3. WS2812B 24-bit RGB (0xA55A3C) @ 10 MHz (div=8, 100 ns tick) */
    u32 n_ws10 = ebm_rmt_ws2812_encode(0xa55a3cu, 4u, 8u, 8u, 4u, tx_syms, 48u);
    int rmt_ws10_xf = ebm_rmt_loopback_xfer(5u, 8u, 500u, tx_syms, n_ws10,
                                            rx_syms, 48u, &rx_cnt, &int_raw, 0, 0u);
    ebm_ws2812_result_t ws10;
    int rmt_ws10_dec = rmt_ws10_xf ? ebm_rmt_ws2812_decode(rx_syms, rx_cnt, 6u, &ws10) : 0;
    int rmt_ws10_ok = (rmt_ws10_xf && rmt_ws10_dec && ws10.rgb24 == 0xa55a3cu) ? 1 : 0;
    line("rmt_ws10_ok",      (u32)rmt_ws10_ok);
    line("rmt_ws10_rgb",     ws10.rgb24);
    line("rmt_ws10_syms",    rx_cnt);
    line("rmt_ws10_t0h_min", ws10.t0h_min);
    line("rmt_ws10_t0h_max", ws10.t0h_max);
    line("rmt_ws10_t1h_min", ws10.t1h_min);
    line("rmt_ws10_t1h_max", ws10.t1h_max);

    /* 4. Fail-closed muted RMT controls (1 MHz & 40 MHz, 20 ms each -> 0 RX symbols) */
    u32 mute1_cnt = 99u, mute1_int = 0u;
    int rmt_mute1_ok = ebm_rmt_loopback_xfer(5u, 80u, 12000u, NULL, 0u,
                                             NULL, 0u, &mute1_cnt, &mute1_int, 1, 20000u);
    u32 mute40_cnt = 99u, mute40_int = 0u;
    int rmt_mute40_ok = ebm_rmt_loopback_xfer(5u, 2u, 2000u, NULL, 0u,
                                              NULL, 0u, &mute40_cnt, &mute40_int, 1, 20000u);
    line("rmt_mute1_ok",    (u32)rmt_mute1_ok);
    line("rmt_mute1_syms",  mute1_cnt);
    line("rmt_mute40_ok",   (u32)rmt_mute40_ok);
    line("rmt_mute40_syms", mute40_cnt);

    int rmt_all_ok = (rmt_nec_ok && rmt_ws40_ok && rmt_ws10_ok &&
                      rmt_mute1_ok && rmt_mute40_ok) ? 1 : 0;
    line("rmt_all_ok", (u32)rmt_all_ok);

    int all_ok = (irq_ok && fft_ok && rmt_all_ok) ? 1 : 0;
    line("dsp_rmt_all_ok", (u32)all_ok);

    /* Emit EBM1 v1 CRC-32C stream: N=256 single-tone & dual-tone complex frames (bit-identical to S3!) */
    line("EBM1_BEGIN", 1024u);
    ebm_stream_out_t stream;
    ebm_stream_init(&stream, ebm_serial_sink, NULL);
    (void)ebm_stream_emit_i16(&stream, g_fft_s1, 512u);
    (void)ebm_stream_emit_i16(&stream, g_fft_d2, 512u);
    (void)ebm_stream_close(&stream, all_ok);
    newline();
    flush();

    line("DONE", temperature());
    return 0;
}
