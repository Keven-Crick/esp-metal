/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Accelerator suite: lossless codec, dual-core IPC, PCNT and RSA on ESP32-S3, ESP32-C3 and classic ESP32 LX6.
 *   Pillar 1 (S3, C3, LX6): True Xtensa PIE 128-bit SIMD Lossless Sample Codec on S3
 *     (ee.vld.128.ip / ee.src.q / ee.vzip.16 / ee.vsubs.s32, 0 wrap at [-32768,+32767])
 *     + portable zero-heap C99 on C3/LX6, 4 streams (live SAR ADC, smooth I/Q, step,
 *     adversarial rails) + naive-16-bit-wrap negative control + live EBM1 raw vs
 *     compressed wire round-trip.
 *   Pillar 2 (S3, LX6): Real Hardware SMP Cross-Core FROM_CPU_INTR Level-1 ASM ISRs
 *     (1,000 ping-pongs min/med/p95/max + masked negative control), Xtensa S32C1I
 *     hardware atomic CAS stress (200,000 exact + non-atomic race negative control),
 *     and 1-core vs 2-core parallel compute speedup.
 *   Pillar 3 (S3, LX6): Zero-SDK Hardware PCNT Unit 0 4x Quadrature (+400/0/-400/0),
 *     THRES0=+100 hardware Level-1 ASM ISR, and 3-way hardware glitch filter proof.
 *   Pillar 4 (S3, C3, LX6): Zero-SDK Hardware RSA / MPI Bignum Accelerator
 *     (RSA-512, RSA-1024, RSA-2048, RSA-2048 e=65537) vs CIOS C99 software Montgomery
 *     + 1-bit M/Y negative controls + full Z bit-exact EBM1 proof export. */
#include "ebm.h"
#include "ebm_types.h"
#include "ebm_codec.h"
#include "codec_pie_s3.h"
#include "ebm_telemetry.h"
#include "rsa_mpi_hw.h"
#if defined(S3) || defined(LX6)
#include "smp_ipc.h"
#include "pcnt_hw.h"
#endif

#define ALIGN16       __attribute__((aligned(16)))
#define STREAM_N      512u
#define ENC_CAP       2048u

static i16 g_streams[4][STREAM_N] ALIGN16;
static u32 g_u_sc[STREAM_N] ALIGN16;
static u32 g_u_pie[STREAM_N] ALIGN16;
static u8  g_enc_sc[ENC_CAP] ALIGN16;
static u8  g_enc_pie[4][ENC_CAP] ALIGN16;
static u32 g_enc_len[4];
static i16 g_dec_tmp[STREAM_N] ALIGN16;
static ebm_rsa_suite_t g_rsa;

#if defined(S3)
typedef struct {
    volatile u32 status;
    u32 buffer;
    u32 next;
} adc_dma_desc_t;
static u32 g_adc_dma_words[512u + 256u] ALIGN16;
static adc_dma_desc_t g_adc_descs[3] ALIGN16;
#endif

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

static u32 crc_bytes(const u8 *p, u32 n)
{
    return ~ebm_crc32c_update(0xffffffffu, p, n);
}

/* ==================== Live Hardware SAR ADC Capture (S3, C3, LX6) ==================== */

static int capture_live_adc_512(i16 *out, u32 *out_min, u32 *out_max, u32 *out_bad)
{
    u32 mn = 4096u, mx = 0u, bad = 0u;
#if defined(S3)
    /* ESP32-S3 APB_SARADC (0x60040000) + GDMA (0x6003F000) @ 50 kS/s on ADC1_CH0 (GPIO1).
     * Modulate solely via weak internal RTC_IO pull-down -> pull-up mid-capture (zero drive). */
    u32 sv_pad1 = EBM_REG(0x60009008u);
    u32 sv_rtc1 = EBM_REG(0x60008488u);

    EBM_REG(0x600c0018u) |= EBM_BIT(28);
    EBM_REG(0x600c001cu) |= EBM_BIT(6);
    EBM_REG(0x600c0020u) |= EBM_BIT(28); EBM_REG(0x600c0020u) &= ~EBM_BIT(28);
    EBM_REG(0x600c0024u) |= EBM_BIT(6);  EBM_REG(0x600c0024u) &= ~EBM_BIT(6);
    EBM_REG(0x6003f3c8u) |= EBM_BIT(4);

    EBM_REG(0x60008034u) |= EBM_BIT(22);
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x60008904u) |= EBM_BIT(30);
    EBM_REG(0x6000883cu) = (EBM_REG(0x6000883cu) & ~(3u << 29)) | (3u << 29);
    EBM_REG(0x60008810u) |= EBM_BIT(31);
    EBM_REG(0x6000880cu) |= EBM_BIT(31) | EBM_BIT(18);

    EBM_REG(0x60040004u) &= ~EBM_BIT(24);
    EBM_REG(0x6004006cu) &= ~EBM_BIT(31);
    EBM_REG(0x60040070u) = (2u << 21) | EBM_BIT(20) | (1u << 8) | 15u;
    EBM_REG(0x6004000cu) = (100u << 16) | (8u << 8) | 5u;

    EBM_REG(0x60004028u) = EBM_BIT(1);
    EBM_REG(0x60009008u) = EBM_BIT(12);
    EBM_REG(0x60008488u) = EBM_BIT(19) | EBM_BIT(28); /* weak pull-down */
    ebm_memw();
    delay_us(1500u);

    for (u32 i = 0u; i < 768u; ++i) g_adc_dma_words[i] = 0xdeadbeefu;
    for (u32 i = 0u; i < 3u; ++i) {
        g_adc_descs[i].buffer = (u32)(uptr)&g_adc_dma_words[i * 256u];
        g_adc_descs[i].next   = (i == 2u) ? 0u : (u32)(uptr)&g_adc_descs[i + 1u];
        g_adc_descs[i].status = EBM_BIT(31) | 1024u;
    }
    EBM_REG(0x6003f000u) = 13u; EBM_REG(0x6003f000u) = 12u;
    EBM_REG(0x6003f004u) = EBM_BIT(12);
    EBM_REG(0x6003f048u) = 8u;
    EBM_REG(0x6003f014u) = 0x1fffu;

    EBM_REG(0x60040000u) = (1u << 30) | (3u << 27) | (1u << 7) | EBM_BIT(6);
    EBM_REG(0x60040018u) = (3u << 18);
    EBM_REG(0x60040000u) |= EBM_BIT(23); EBM_REG(0x60040000u) &= ~EBM_BIT(23);
    EBM_REG(0x60040004u) = (50u << 12) | EBM_BIT(11);
    EBM_REG(0x6004006cu) = EBM_BIT(30) | 256u;
    EBM_REG(0x6004006cu) = 256u;
    ebm_memw();

    EBM_REG(0x6003f020u) = ((u32)(uptr)g_adc_descs & 0xfffffu) | EBM_BIT(22);
    EBM_REG(0x6004006cu) = EBM_BIT(31) | 256u;
    u32 t0 = cycles();
    EBM_REG(0x60040004u) |= EBM_BIT(24);

    u32 done = 0u;
    u32 limit = 200000u * (u32)CPU_MHZ;
    while (done < 2u && (u32)(cycles() - t0) < limit) {
        if (!(g_adc_descs[done].status & EBM_BIT(31))) {
            done++;
            if (done == 1u) {
                EBM_REG(0x60008488u) = EBM_BIT(19) | EBM_BIT(27); /* weak pull-up for 2nd half */
                ebm_memw();
            }
        }
    }

    EBM_REG(0x60040004u) &= ~EBM_BIT(24);
    delay_us(30u);
    EBM_REG(0x6004006cu) &= ~EBM_BIT(31);
    EBM_REG(0x6004006cu) |= EBM_BIT(30);
    delay_us(10u);
    EBM_REG(0x6004006cu) &= ~EBM_BIT(30);
    EBM_REG(0x6003f020u) |= EBM_BIT(21);
    EBM_REG(0x60040000u) &= ~(3u << 27);
    EBM_REG(0x6000883cu) &= ~(3u << 29);
    EBM_REG(0x60008488u) = sv_rtc1;
    EBM_REG(0x60009008u) = sv_pad1;
    ebm_memw();

    for (u32 i = 0u; i < STREAM_N; ++i) {
        u32 w = g_adc_dma_words[i];
        u32 val = w & 0xfffu;
        u32 rch = (w >> 13) & 0xfu;
        u32 unit = (w >> 17) & 1u;
        if (w == 0xdeadbeefu || unit != 0u || rch != 0u) bad++;
        if (val < mn) mn = val;
        if (val > mx) mx = val;
        out[i] = (i16)val;
    }
    int ok = (done == 2u && bad == 0u && mx > mn + 1000u) ? 1 : 0;
#elif defined(C3)
    /* ESP32-C3 APB_SARADC (0x60040000) on ADC1_CH0 (GPIO0) with weak IO_MUX pull-down -> pull-up. */
    u32 ch = 0u;
    u32 sv_pad  = EBM_REG(0x60009004u + 4u * ch);
    u32 sv_sens = EBM_REG(0x6000811cu);
    u32 sv_ctrl = EBM_REG(0x60040000u);

    EBM_REG(0x60004028u) = EBM_BIT(ch);
    EBM_REG(0x60009004u + 4u * ch) = EBM_BIT(12) | EBM_BIT(7); /* weak pull-down */
    EBM_REG(0x600c0010u) |= EBM_BIT(28);
    EBM_REG(0x600c0018u) &= ~EBM_BIT(28);
    EBM_REG(0x60008034u) |= EBM_BIT(22);
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x6000811cu) = (sv_sens & ~(3u << 30)) | (3u << 30);
    EBM_REG(0x60040054u) = (2u << 21) | EBM_BIT(20) | 15u;
    EBM_REG(0x60040000u) = (sv_ctrl & ~(3u << 27)) | (3u << 27) | EBM_BIT(6);
    EBM_REG(0x6004000cu) = (100u << 16) | (8u << 8) | 5u;
    ebm_memw();
    delay_us(1500u);

    for (u32 i = 0u; i < STREAM_N; ++i) {
        if (i == STREAM_N / 2u) {
            EBM_REG(0x60009004u + 4u * ch) = EBM_BIT(12) | EBM_BIT(8); /* weak pull-up */
            ebm_memw();
        }
        EBM_REG(0x6004004cu) = EBM_BIT(31);
        u32 cfg = EBM_BIT(31) | ((ch & 0xfu) << 25) | (3u << 23);
        EBM_REG(0x60040020u) = cfg;
        ebm_memw();
        EBM_REG(0x60040020u) = cfg | EBM_BIT(29);
        u32 t0 = cycles();
        while (!(EBM_REG(0x60040044u) & EBM_BIT(31))) {
            if ((u32)(cycles() - t0) >= 2000u * (u32)CPU_MHZ) { bad++; break; }
        }
        u32 val = EBM_REG(0x6004002cu) & 0xfffu;
        EBM_REG(0x60040020u) = cfg;
        EBM_REG(0x6004004cu) = EBM_BIT(31);
        if (val < mn) mn = val;
        if (val > mx) mx = val;
        out[i] = (i16)val;
        delay_us(20u);
    }

    EBM_REG(0x60040000u) = sv_ctrl;
    EBM_REG(0x6000811cu) = sv_sens;
    EBM_REG(0x60009004u + 4u * ch) = sv_pad;
    ebm_memw();
    int ok = (bad == 0u && mx > mn + 1000u) ? 1 : 0;
#else /* LX6 */
    /* Classic ESP32 SAR ADC1_CH5 (GPIO33 / X32N) with weak RTC_IO pull-down -> pull-up step. */
    u32 ch = 5u;
    u32 sv_read  = EBM_REG(0x3ff48800u);
    u32 sv_wait1 = EBM_REG(0x3ff48808u);
    u32 sv_wait2 = EBM_REG(0x3ff4880cu);
    u32 sv_mctrl = EBM_REG(0x3ff48810u);
    u32 sv_force = EBM_REG(0x3ff4882cu);
    u32 sv_att   = EBM_REG(0x3ff48834u);
    u32 sv_tc1   = EBM_REG(0x3ff48858u);
    u32 sv_hall  = EBM_REG(0x3ff48478u);
    u32 sv_xtal  = EBM_REG(0x3ff4848cu);

    EBM_REG(0x3ff48858u) = sv_tc1 | EBM_BIT(27) | EBM_BIT(26);
    EBM_REG(0x3ff48478u) = sv_hall & ~EBM_BIT(31);
    /* X32N (GPIO33): MUX_SEL=BIT(18), weak pull-down RDE=BIT(28) */
    EBM_REG(0x3ff4848cu) = (sv_xtal & ~(EBM_BIT(19) | EBM_BIT(11) | EBM_BIT(27))) | EBM_BIT(18) | EBM_BIT(28);
    EBM_REG(0x3ff48808u) = (1u << 16) | 1u;
    EBM_REG(0x3ff48810u) = sv_mctrl & ~0x0fffu;
    EBM_REG(0x3ff4880cu) = (sv_wait2 & ~((3u << 18) | (3u << 16) | 0xffffu)) | (3u << 18) | (2u << 16) | 1u;
    EBM_REG(0x3ff4882cu) = (sv_force & ~3u) | EBM_BIT(10) | 3u;
    EBM_REG(0x3ff48800u) = (sv_read & ~(EBM_BIT(27) | (3u << 16) | 0xffu)) | EBM_BIT(28) | EBM_BIT(18) | (3u << 16) | 2u;
    EBM_REG(0x3ff48834u) = (sv_att & ~(3u << (2u * ch))) | (3u << (2u * ch));
    ebm_memw();
    delay_us(1500u);

    u32 base = EBM_BIT(31) | ((1u << ch) << 19) | EBM_BIT(18);
    for (u32 i = 0u; i < STREAM_N; ++i) {
        if (i == STREAM_N / 2u) {
            /* Switch to weak pull-up RUE=BIT(27) */
            EBM_REG(0x3ff4848cu) = (sv_xtal & ~(EBM_BIT(19) | EBM_BIT(11) | EBM_BIT(28))) | EBM_BIT(18) | EBM_BIT(27);
            ebm_memw();
        }
        EBM_REG(0x3ff48854u) = base;
        ebm_memw();
        EBM_REG(0x3ff48854u) = base | EBM_BIT(17);
        u32 t0 = cycles();
        while (!(EBM_REG(0x3ff48854u) & EBM_BIT(16))) {
            if ((u32)(cycles() - t0) >= 2000u * (u32)CPU_MHZ) { bad++; break; }
        }
        u32 val = EBM_REG(0x3ff48854u) & 0xfffu;
        if (val < mn) mn = val;
        if (val > mx) mx = val;
        out[i] = (i16)val;
        delay_us(20u);
    }

    EBM_REG(0x3ff48834u) = sv_att;
    EBM_REG(0x3ff48800u) = sv_read;
    EBM_REG(0x3ff4882cu) = sv_force;
    EBM_REG(0x3ff4880cu) = sv_wait2;
    EBM_REG(0x3ff48810u) = sv_mctrl;
    EBM_REG(0x3ff48808u) = sv_wait1;
    EBM_REG(0x3ff4848cu) = sv_xtal;
    EBM_REG(0x3ff48478u) = sv_hall;
    EBM_REG(0x3ff48858u) = sv_tc1;
    ebm_memw();
    int ok = (bad == 0u && mx > mn + 1000u) ? 1 : 0;
#endif
    *out_min = mn;
    *out_max = mx;
    *out_bad = bad;
    return ok;
}

static i16 wave32(u32 a)
{
    static const i16 t[9] = { 0, 25, 49, 71, 90, 106, 117, 125, 127 };
    u32 i = a & 15u;
    i16 v = t[i > 8u ? (16u - i) : i];
    return (a & 16u) ? (i16)(-v) : v;
}

static void log_rsa_case(const char *pfx, const ebm_rsa_case_res_t *r)
{
    static const char ks[] =
        "_ok=\0_match=\0_sw_crc=\0_hw_crc=\0_z0=\0_zhi=\0_r2_cyc=\0_sw_cyc=\0_hw_cyc=\0_hwtot_cyc=\0";
    u32 vs[10] = {
        (u32)r->kat_ok, (u32)r->sw_match_hw, r->sw_crc, r->hw_crc,
        r->z_word0, r->z_word_hi, r->r2_cyc, r->sw_cyc, r->hw_core_cyc, r->hw_total_cyc
    };
    log_packed(pfx, ks, vs, 10u);
}

int main(void)
{
    /* Allow host esptool --no-stub load-ram SLIP reader to complete MEM_END reply
     * cleanly before draining saved boot() diagnostics over USB-Serial/JTAG or UART0. */
    delay_us(30000u);
    send_log();
    u32 ts_start = temperature();
    line("tsens_start", ts_start);

#if defined(S3)
    ebm_emit_who1(HF ? "ebm-s3-accel-flash" : "ebm-s3-accel-ram", 8388608u, 0);
#elif defined(C3)
    ebm_emit_who1(HF ? "ebm-c3-accel-flash" : "ebm-c3-accel-ram", 0u, 0);
#else
    ebm_emit_who1(HF ? "ebm-esp32-accel-flash" : "ebm-esp32-accel-ram", 0u, 0);
#endif

    int irq_ok = irq_test();
    line("irq_ok", (u32)irq_ok);
#if defined(S3) || defined(LX6)
    int mc_ok = multicore_test();
    line("mc_ok", (u32)mc_ok);
#else
    int mc_ok = 1;
#endif

    /* ==================== PILLAR 1: TRUE PIE 128-BIT LOSSLESS CODEC ==================== */
    ebm_codec_pie_enable();

    /* Stream 0: Live hardware SAR ADC capture (lanes=1) */
#if !defined(LX6)
    line("adc_start", adc_start_value());
#endif
    u32 adc_min = 0u, adc_max = 0u, adc_bad = 0u;
    int adc_ok = capture_live_adc_512(g_streams[0], &adc_min, &adc_max, &adc_bad);
    line("p1_adc_ok",  (u32)adc_ok);
    line("p1_adc_min", adc_min);
    line("p1_adc_max", adc_max);
    line("p1_adc_bad", adc_bad);

    /* Stream 1: Smooth 2-lane RF I/Q sine/cosine (lanes=2) */
    for (u32 i = 0u; i < STREAM_N; i += 2u) {
        u32 t = i >> 1;
        g_streams[1][i]      = (i16)(120 * (i32)wave32(t));
        g_streams[1][i + 1u] = (i16)(120 * (i32)wave32(t + 8u));
    }
    /* Stream 2: Step/square logic waveform (lanes=1) */
    for (u32 i = 0u; i < STREAM_N; ++i) {
        g_streams[2][i] = ((i >> 5) & 1u) ? (i16)12000 : (i16)(-12000);
    }
    /* Stream 3: Adversarial rail-to-rail [-32768, +32767] alternating extremes (lanes=1) */
    for (u32 i = 0u; i < STREAM_N; ++i) {
        g_streams[3][i] = (i & 1u) ? (i16)32767 : (i16)(-32768);
    }

    static const u32 k_lanes[4] = { 1u, 2u, 1u, 1u };
    static const char *k_pfx[4] = { "p1_s0", "p1_s1", "p1_s2", "p1_s3" };
    int p1_streams_ok = 1;
    u32 total_raw_payload = 0u;
    u32 total_cmp_payload = 0u;

    for (u32 s = 0u; s < 4u; ++s) {
        u32 lanes = k_lanes[s];
        ebm_delta_zigzag_scalar(g_streams[s], 0u, STREAM_N, lanes, g_u_sc);
        ebm_delta_zigzag_pie(g_streams[s], 0u, STREAM_N, lanes, g_u_pie);
        u32 dz_mism = 0u;
        for (u32 i = 0u; i < STREAM_N; ++i) {
            if (g_u_sc[i] != g_u_pie[i]) dz_mism++;
        }

        u8 ov_sc = 1u, ov_pie = 1u;
        u32 len_sc  = (u32)ebm_encode(EBM_DELTA_RICE, lanes, g_streams[s], STREAM_N, g_enc_sc, ENC_CAP, &ov_sc);
        u32 len_pie = (u32)ebm_encode_pie(EBM_DELTA_RICE, lanes, g_streams[s], STREAM_N, g_enc_pie[s], ENC_CAP, &ov_pie);
        g_enc_len[s] = len_pie;

        u32 enc_mism = (len_sc == len_pie) ? 0u : 1u;
        if (enc_mism == 0u) {
            for (u32 i = 0u; i < len_pie; ++i) {
                if (g_enc_sc[i] != g_enc_pie[s][i]) enc_mism++;
            }
        }

        u32 dec_n = (u32)ebm_decode(EBM_DELTA_RICE, lanes, g_enc_pie[s], len_pie, g_dec_tmp, STREAM_N, STREAM_N);
        u32 dec_mism = (dec_n == STREAM_N) ? 0u : STREAM_N;
        if (dec_n == STREAM_N) {
            for (u32 i = 0u; i < STREAM_N; ++i) {
                if (g_dec_tmp[i] != g_streams[s][i]) dec_mism++;
            }
        }

        int sok = (dz_mism == 0u && len_pie > 0u && ov_sc == 0u && ov_pie == 0u &&
                   enc_mism == 0u && dec_mism == 0u) ? 1 : 0;
        if (!sok) p1_streams_ok = 0;
        total_raw_payload += STREAM_N * 2u;
        total_cmp_payload += len_pie;

        static const char sks[] = "_ok=\0_dz_mism=\0_enc_len=\0_enc_mism=\0_dec_mism=\0_raw_crc=\0_enc_crc=\0";
        u32 svs[7] = {
            (u32)sok, dz_mism, len_pie, enc_mism, dec_mism,
            crc_bytes((const u8 *)g_streams[s], STREAM_N * 2u),
            crc_bytes(g_enc_pie[s], len_pie)
        };
        log_packed(k_pfx[s], sks, svs, 7u);
    }

    /* Fail-closed naive-16-bit-wrap negative control on Stream 3 (rail-to-rail extremes) */
    ebm_delta_zigzag_scalar(g_streams[3], 0u, STREAM_N, 1u, g_u_sc);
    ebm_delta_zigzag_naive16_wrap(g_streams[3], 0u, STREAM_N, 1u, g_u_pie);
    u32 neg_dz_mism = 0u;
    for (u32 i = 0u; i < STREAM_N; ++i) {
        if (g_u_sc[i] != g_u_pie[i]) neg_dz_mism++;
    }
    u32 neg_enc_len = (u32)ebm_rice(g_streams[3], STREAM_N, 1u, g_enc_sc, ENC_CAP,
                                    ebm_delta_zigzag_naive16_wrap);
    u32 neg_dec_n = (u32)ebm_decode(EBM_DELTA_RICE, 1u, g_enc_sc, neg_enc_len,
                                    g_dec_tmp, STREAM_N, STREAM_N);
    u32 neg_dec_mism = 0u;
    if (neg_dec_n == STREAM_N) {
        for (u32 i = 0u; i < STREAM_N; ++i) {
            if (g_dec_tmp[i] != g_streams[3][i]) neg_dec_mism++;
        }
    } else {
        neg_dec_mism = STREAM_N; /* Rejected fail-closed by decoder range check */
    }
    int p1_neg_wrap_caught = (neg_dz_mism == 511u && (neg_dec_n == 0u || neg_dec_mism > 0u)) ? 1 : 0;
    line("p1_neg_dz_mism",  neg_dz_mism);
    line("p1_neg_dec_n",    neg_dec_n);
    line("p1_neg_dec_mism", neg_dec_mism);
    line("p1_neg_caught",   (u32)p1_neg_wrap_caught);

    /* Matched Scalar C vs PIE 128-Bit SIMD timing benchmarks */
    /* A) Delta+Zigzag kernel only: 64 reps x 512 samples = 32,768 samples (65,536 bytes) */
    u32 t0 = cycles();
    for (u32 r = 0u; r < 64u; ++r) {
        ebm_delta_zigzag_scalar(g_streams[1], 0u, STREAM_N, 2u, g_u_sc);
        ebm_compiler_barrier();
    }
    u32 dz_sc_cyc64 = cycles() - t0;

    t0 = cycles();
    for (u32 r = 0u; r < 64u; ++r) {
        ebm_delta_zigzag_pie(g_streams[1], 0u, STREAM_N, 2u, g_u_pie);
        ebm_compiler_barrier();
    }
    u32 dz_pie_cyc64 = cycles() - t0;

    /* B) Full end-to-end Delta-Rice encode across all 4 streams: 16 reps x 2,048 = 32,768 samples */
    u8 ov_tmp = 0u;
    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        for (u32 s = 0u; s < 4u; ++s) {
            (void)ebm_encode(EBM_DELTA_RICE, k_lanes[s], g_streams[s], STREAM_N, g_enc_sc, ENC_CAP, &ov_tmp);
            ebm_compiler_barrier();
        }
    }
    u32 enc_sc_cyc16 = cycles() - t0;

    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        for (u32 s = 0u; s < 4u; ++s) {
            (void)ebm_encode_pie(EBM_DELTA_RICE, k_lanes[s], g_streams[s], STREAM_N, g_enc_sc, ENC_CAP, &ov_tmp);
            ebm_compiler_barrier();
        }
    }
    u32 enc_pie_cyc16 = cycles() - t0;

    int p1_ok = (adc_ok && p1_streams_ok && p1_neg_wrap_caught) ? 1 : 0;
    line("p1_dz_sc_cyc64",   dz_sc_cyc64);
    line("p1_dz_pie_cyc64",  dz_pie_cyc64);
    line("p1_enc_sc_cyc16",  enc_sc_cyc16);
    line("p1_enc_pie_cyc16", enc_pie_cyc16);
    line("p1_raw_bytes",     total_raw_payload);
    line("p1_cmp_bytes",     total_cmp_payload);
    line("p1_all_ok",        (u32)p1_ok);

    /* ==================== PILLAR 2 & 3 (DUAL-CORE S3 & LX6 ONLY) ==================== */
#if defined(S3) || defined(LX6)
    ebm_smp_suite_t smp;
    int p2_ok = ebm_smp_run_suite(&smp);
    static const char p2_ks[] =
        "p2_ok=\0p2_masked_ok=\0p2_masked_spur=\0p2_pings=\0p2_pro_irqs=\0p2_app_irqs=\0"
        "p2_timeouts=\0p2_rtt_min=\0p2_rtt_med=\0p2_rtt_p95=\0p2_rtt_max=\0"
        "p2_cas_sum=\0p2_cas_ret0=\0p2_cas_ret1=\0p2_cas_cyc=\0"
        "p2_race_sum=\0p2_race_lost=\0p2_race_cyc=\0"
        "p2_par_1c_cyc=\0p2_par_2c_cyc=\0p2_par_1c_dig=\0p2_par_2c_dig=\0p2_par_sp_x1000=\0";
    u32 p2_vs[23] = {
        (u32)p2_ok, (u32)smp.masked_neg_ok, smp.masked_spurious, smp.ping_count,
        smp.pro_irq_count, smp.app_irq_count, smp.ping_timeouts,
        smp.rtt_min_cyc, smp.rtt_med_cyc, smp.rtt_p95_cyc, smp.rtt_max_cyc,
        smp.atomic_sum, smp.atomic_retries_c0, smp.atomic_retries_c1, smp.atomic_cyc,
        smp.race_sum, smp.race_lost, smp.race_cyc,
        smp.par_1c_cyc, smp.par_2c_cyc, smp.par_1c_digest, smp.par_2c_digest, smp.par_speedup_x1000
    };
    log_packed("", p2_ks, p2_vs, 23u);

    line("tsens_mid", temperature());

    ebm_pcnt_suite_t pcnt;
#if defined(S3)
    const u32 pcnt_pin_a = 2u, pcnt_pin_b = 4u;
#else
    const u32 pcnt_pin_a = 18u, pcnt_pin_b = 19u;
#endif
    int p3_ok = ebm_pcnt_run_suite(pcnt_pin_a, pcnt_pin_b, &pcnt);
    static const char p3_ks[] =
        "p3_ok=\0p3_quad_ok=\0p3_q_fwd=\0p3_q_zero=\0p3_q_neg=\0p3_q_back=\0"
        "p3_thres_ok=\0p3_t_neg=\0p3_t_fires=\0p3_t_snap=\0p3_t_stat=\0p3_t_final=\0"
        "p3_glitch_ok=\0p3_g_thres=\0p3_g_filt=\0p3_g_unfilt=\0p3_g_valid=\0";
    u32 p3_vs[17] = {
        (u32)p3_ok, (u32)pcnt.quad_ok, (u32)pcnt.quad_fwd_cnt, (u32)pcnt.quad_rev_zero_cnt,
        (u32)pcnt.quad_rev_neg_cnt, (u32)pcnt.quad_flip_back_cnt,
        (u32)pcnt.thres_ok, pcnt.thres_neg_fires, pcnt.thres_irq_fires,
        (u32)pcnt.thres_irq_cnt_snap, pcnt.thres_irq_status_lat, (u32)pcnt.thres_final_cnt,
        (u32)pcnt.glitch_ok, pcnt.filter_thres_apb, (u32)pcnt.glitch_filtered_cnt,
        (u32)pcnt.glitch_unfiltered_cnt, (u32)pcnt.valid_filtered_cnt
    };
    log_packed("", p3_ks, p3_vs, 17u);
#else
    int p2_ok = 1;
    int p3_ok = 1;
    line("tsens_mid", temperature());
#endif

    /* ==================== PILLAR 4: HARDWARE RSA / MPI ACCELERATOR ==================== */
    int p4_ok = ebm_rsa_run_suite(&g_rsa);
    line("p4_ok", (u32)p4_ok);
    log_rsa_case("p4_r512",   &g_rsa.r512);
    log_rsa_case("p4_r1024",  &g_rsa.r1024);
    log_rsa_case("p4_r2048",  &g_rsa.r2048);
    log_rsa_case("p4_re65",   &g_rsa.r2048_e65537);
    line("p4_neg_m_ok",  (u32)g_rsa.neg_m_caught);
    line("p4_neg_m_crc", g_rsa.neg_m_crc);
    line("p4_neg_y_ok",  (u32)g_rsa.neg_y_caught);
    line("p4_neg_y_crc", g_rsa.neg_y_crc);

    int all_ok = (irq_ok && mc_ok && p1_ok && p2_ok && p3_ok && p4_ok) ? 1 : 0;
    line("accel_all_ok", (u32)all_ok);

    /* ==================== LIVE EBM1 STREAM 1: RAW (4 x 512 i16 = 4,096 B payload) ==================== */
    line("EBM1_RAW_BEGIN", 4u * STREAM_N);
    flush();
    u32 wt0 = cycles();
    u32 wire_raw_cyc = 0u;
    {
        ebm_stream_out_t st_raw;
        ebm_stream_init(&st_raw, ebm_serial_sink, NULL);
        for (u32 s = 0u; s < 4u; ++s) {
            u8 fl = (k_lanes[s] == 2u) ? 4u : 0u;
            (void)ebm_stream_emit_encoded(&st_raw, EBM_RAW, fl, STREAM_N,
                                          (const u8 *)g_streams[s], STREAM_N * 2u);
        }
        flush();
        wire_raw_cyc = cycles() - wt0;
        (void)ebm_stream_close(&st_raw, all_ok);
        flush();
    }
    newline();
    line("p1_wire_raw_cyc", wire_raw_cyc);

    /* ==================== LIVE EBM1 STREAM 2: COMPRESSED (4 streams) + RSA PROOF FRAME ==================== */
    /* Pack all 4 hardware RSA Z outputs (16+32+64+64 = 176 u32 = 704 B = 352 i16) into a static buffer. */
    static u32 g_rsa_proof[176];
    u32 off = 0u;
    for (u32 i = 0u; i < 16u; ++i) g_rsa_proof[off++] = g_rsa.z512[i];
    for (u32 i = 0u; i < 32u; ++i) g_rsa_proof[off++] = g_rsa.z1024[i];
    for (u32 i = 0u; i < 64u; ++i) g_rsa_proof[off++] = g_rsa.z2048[i];
    for (u32 i = 0u; i < 64u; ++i) g_rsa_proof[off++] = g_rsa.z2048_e65537[i];

    line("EBM1_CMP_BEGIN", 4u * STREAM_N + 352u);
    flush();
    wt0 = cycles();
    ebm_stream_out_t st_cmp;
    ebm_stream_init(&st_cmp, ebm_serial_sink, NULL);
    for (u32 s = 0u; s < 4u; ++s) {
        u8 fl = (k_lanes[s] == 2u) ? 4u : 0u;
        (void)ebm_stream_emit_encoded(&st_cmp, EBM_DELTA_RICE, fl, STREAM_N,
                                      g_enc_pie[s], g_enc_len[s]);
    }
    flush();
    u32 wire_cmp_cyc = cycles() - wt0;
    /* Append frame 4: raw hardware RSA Z proof (352 i16 = 704 bytes) + CLOSE. */
    (void)ebm_stream_emit_encoded(&st_cmp, EBM_RAW, 0u, 352u, (const u8 *)g_rsa_proof, 704u);
    (void)ebm_stream_close(&st_cmp, all_ok);
    flush();
    newline();
    line("p1_wire_cmp_cyc", wire_cmp_cyc);

    u32 ts_end = temperature();
    line("tsens_end", ts_end);
    line("DONE", ts_end);
    return 0;
}
