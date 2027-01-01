/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host unit & ASan+UBSan test suite for DSP FFT, RMT codecs, and MCPWM analyzer. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ebm_fft.h"
#include "rmt_hw.h"
#include "mcpwm_hw.h"
#include "ebm_spsc.h"
#include "ebm_telemetry.h"

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static int test_fft_host(void)
{
    i16 x[1024], sc[2048], pie[2048];
    u16 mag[512];

    /* N=256 single tone */
    CHECK(ebm_fft_synth_tone_q15(x, 256u, 19u, 28000, 0, 0));
    CHECK(ebm_fft_q15_scalar(x, sc, 256u, 1));
    CHECK(ebm_fft_q15_pie(x, pie, 256u, 1));
    CHECK(ebm_fft_max_abs_diff(sc, pie, 512u) == 0u);
    ebm_fft_mag_q15(sc, mag, 128u);
    u16 pkm = 0u;
    CHECK(ebm_fft_peak_bin(mag, 1u, 128u, &pkm) == 19u);
    CHECK(pkm >= 6900u && pkm <= 7100u);

    /* N=256 dual tone */
    CHECK(ebm_fft_synth_tone_q15(x, 256u, 19u, 14000, 0, 0));
    CHECK(ebm_fft_synth_tone_q15(x, 256u, 63u, 12000, 1, 1));
    CHECK(ebm_fft_q15_scalar(x, sc, 256u, 1));
    ebm_fft_mag_q15(sc, mag, 128u);
    CHECK(mag[19] >= 3400u && mag[63] >= 2900u);

    /* N=256 zero & DC negative controls */
    memset(x, 0, sizeof x);
    CHECK(ebm_fft_q15_scalar(x, sc, 256u, 1));
    for (u32 i = 0u; i < 512u; ++i) CHECK(sc[i] == 0);
    for (u32 i = 0u; i < 256u; ++i) x[i] = 16384;
    CHECK(ebm_fft_q15_scalar(x, sc, 256u, 0));
    CHECK(sc[0] == 16383 && sc[1] == 0);
    for (u32 i = 2u; i < 512u; ++i) CHECK(sc[i] == 0);

    /* N=1024 single tone + zero + DC */
    CHECK(ebm_fft_synth_tone_q15(x, 1024u, 77u, 28000, 0, 0));
    CHECK(ebm_fft_q15_scalar(x, sc, 1024u, 1));
    ebm_fft_mag_q15(sc, mag, 512u);
    CHECK(ebm_fft_peak_bin(mag, 1u, 512u, &pkm) == 77u);
    CHECK(pkm >= 6900u && pkm <= 7100u);

    memset(x, 0, sizeof x);
    CHECK(ebm_fft_q15_scalar(x, sc, 1024u, 1));
    for (u32 i = 0u; i < 2048u; ++i) CHECK(sc[i] == 0);
    for (u32 i = 0u; i < 1024u; ++i) x[i] = 16384;
    CHECK(ebm_fft_q15_scalar(x, sc, 1024u, 0));
    CHECK(sc[0] == 16383 && sc[1] == 0);
    for (u32 i = 2u; i < 2048u; ++i) CHECK(sc[i] == 0);

    /* Invalid size rejected fail-closed */
    CHECK(!ebm_fft_q15_scalar(x, sc, 512u, 1));
    return 0;
}

static int test_rmt_codecs(void)
{
    u32 syms[48], rx[48];
    u32 n_rx = 0u, iraw = 0u;

    /* NEC 0x00FF12ED round-trip */
    u32 n = ebm_rmt_nec_encode(0x00ff12edu, syms, 48u);
    CHECK(n == 34u);
    CHECK(ebm_rmt_loopback_xfer(2u, 80u, 12000u, syms, n, rx, 48u, &n_rx, &iraw, 0, 0u));
    ebm_nec_result_t nec;
    CHECK(ebm_rmt_nec_decode(rx, n_rx, &nec));
    CHECK(nec.payload == 0x00ff12edu && nec.checksum_ok == 1);

    /* Corrupt checksum rejected fail-closed */
    u32 bad_n = ebm_rmt_nec_encode(0x00ff12ecu, syms, 48u);
    CHECK(bad_n == 34u);
    CHECK(!ebm_rmt_nec_decode(syms, bad_n, &nec));

    /* WS2812B 0xA55A3C @ 40 MHz round-trip (simulate idle-terminated last bit dur1=0) */
    n = ebm_rmt_ws2812_encode(0xa55a3cu, 16u, 34u, 32u, 18u, syms, 48u);
    CHECK(n == 24u);
    syms[23] = ebm_rmt_sym(ebm_rmt_dur0(syms[23]), 1u, 0u, 0u);
    ebm_ws2812_result_t ws;
    CHECK(ebm_rmt_ws2812_decode(syms, n, 24u, &ws));
    CHECK(ws.rgb24 == 0xa55a3cu);
    CHECK(ws.t0h_min == 16u && ws.t0h_max == 16u && ws.t1h_min == 32u && ws.t1h_max == 32u);

    /* Muted control returns 0 symbols */
    CHECK(ebm_rmt_loopback_xfer(2u, 80u, 12000u, NULL, 0u, NULL, 0u, &n_rx, &iraw, 1, 1000u));
    CHECK(n_rx == 0u);
    return 0;
}

static int test_mcpwm_analyzer(void)
{
    /* Synthetic 20 kHz H-bridge capture @ 80 MHz (period=4000 ticks, RED=80, A_hi=1920, FED=80, B_hi=1920) */
    ebm_cap_ev_t evs[80];
    u32 t = 1000u;
    for (u32 c = 0u; c < 20u; ++c) {
        evs[4u * c + 0u].ts = t; evs[4u * c + 0u].ch = 1u; evs[4u * c + 0u].edge = 1u; t += 80u;
        evs[4u * c + 1u].ts = t; evs[4u * c + 1u].ch = 0u; evs[4u * c + 1u].edge = 0u; t += 1920u;
        evs[4u * c + 2u].ts = t; evs[4u * c + 2u].ch = 0u; evs[4u * c + 2u].edge = 1u; t += 80u;
        evs[4u * c + 3u].ts = t; evs[4u * c + 3u].ch = 1u; evs[4u * c + 3u].edge = 0u; t += 1920u;
    }
    ebm_mcpwm_hbridge_stats_t st;
    CHECK(ebm_mcpwm_analyze_hbridge_log(evs, 80u, &st));
    CHECK(st.n_cycles == 19u && st.overlap_errors == 0u);
    CHECK(st.per_mean_ticks == 4000u && st.red_mean_ticks == 80u && st.fed_mean_ticks == 80u);
    CHECK(st.a_hi_mean_ticks == 1920u && st.b_hi_mean_ticks == 1920u);

    /* Inject shoot-through overlap (OUT0A rises BEFORE OUT0B falls) -> MUST fail closed! */
    ebm_cap_ev_t bad = evs[4];
    evs[4] = evs[5];
    evs[5] = bad;
    CHECK(!ebm_mcpwm_analyze_hbridge_log(evs, 80u, &st));
    CHECK(st.overlap_errors > 0u);
    return 0;
}

int main(void)
{
    if (test_fft_host() != 0) return 1;
    if (test_rmt_codecs() != 0) return 1;
    if (test_mcpwm_analyzer() != 0) return 1;
    printf("HOST_DSP_RMT_TESTS_OK\n");
    return 0;
}
