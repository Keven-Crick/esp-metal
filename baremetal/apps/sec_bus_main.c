/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Peripheral & Security Pillars App (ESP32-S3 & ESP32-C3):
 *   Pillar 1: Hardware AES-256 (ECB KAT + 64 KiB CTR SW vs HW + negatives),
 *             Hardware SHA-256 (FIPS-180-4 KATs + 1M 'a' + 64 KiB PRBS SW vs HW + negative),
 *             Hardware TRNG (4,096 32-bit words = 16 KiB streamed over EBM1, 0 RF TX).
 *   Pillar 2: Hardware TWAI (CAN 2.0B, 0x6002B000) Self-Test + Self-Reception @ 500 kbps & 1 Mbps
 *             (11-bit Std 0x321, 29-bit Ext 0x18DAF110, fail-closed hardware acceptance filter).
 *   Pillar 3: Full-Duplex GPSPI2+GDMA Loopback @ 10/20/40 MHz (64 KiB in 4 KiB chunks + disconnected neg)
 *             & UART1 Full-Duplex Hardware FIFO Loopback @ 115.2k/921.6k/2M baud (4 KiB + disconnected neg).
 *   Pillar 4: RTC_FAST_MEM Warm-Reset Persistence (boot_seq 1->2 across SW_PROCPU_RST on Mode A)
 *             & 100 ms + 20 ms TG0/T0 IRQ Wake from waiti 0 (S3) / wfi (C3) keeping USB 303a:1001 alive. */
#include "ebm.h"
#include "ebm_types.h"
#include "crypto_hw.h"
#include "twai_hw.h"
#include "spi_uart_loop.h"
#include "rtc_persist.h"
#include "ebm_telemetry.h"

#define ALIGN16 __attribute__((aligned(16)))

static u8  g_buf_a[4096] ALIGN16;
static u8  g_buf_b[4096] ALIGN16;
static u32 g_rng_words[4096] ALIGN16;
static u8  g_proof_128[128] ALIGN16;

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

static void log_twai_rate(const char *pfx, const ebm_twai_rate_res_t *r)
{
    static const char ks[] =
        "_ok=\0_std_ok=\0_std_id=\0_std_dlc=\0_std_w0=\0_std_w1=\0"
        "_ext_ok=\0_ext_id=\0_ext_dlc=\0_ext_w0=\0_ext_w1=\0"
        "_txerr=\0_rxerr=\0_frej_ok=\0_frej_cnt=\0_fpass_ok=\0_fpass_id=\0";
    u32 vs[17] = {
        (u32)r->all_ok, (u32)r->std_ok, r->std_rx_id, r->std_rx_dlc, r->std_rx_w0, r->std_rx_w1,
        (u32)r->ext_ok, r->ext_rx_id, r->ext_rx_dlc, r->ext_rx_w0, r->ext_rx_w1,
        r->tx_err_cnt, r->rx_err_cnt, (u32)r->filt_rej_ok, r->filt_rej_cnt,
        (u32)r->filt_pass_ok, r->filt_pass_id
    };
    log_packed(pfx, ks, vs, 17u);
}

static void log_spi_rate(const char *pfx, const ebm_spi_loop_res_t *r)
{
    static const char ks[] =
        "_ok=\0_hz=\0_dinm=\0_dinn=\0_bytes=\0_txcrc=\0_rxcrc=\0"
        "_mism=\0_baddesc=\0_cyc=\0_tx0=\0_rx0=\0";
    u32 vs[12] = {
        (u32)r->ok, r->actual_hz, r->din1_mode, r->din1_num, r->total_bytes,
        r->tx_crc, r->rx_crc, r->mism_bytes, r->bad_descs, r->xfer_cyc,
        r->first_tx_w, r->first_rx_w
    };
    log_packed(pfx, ks, vs, 12u);
}

static void log_uart_rate(const char *pfx, const ebm_uart_loop_res_t *r)
{
    static const char ks[] =
        "_ok=\0_baud=\0_divi=\0_divf=\0_rx=\0_txcrc=\0_rxcrc=\0_mism=\0_err=\0_cyc=\0";
    u32 vs[10] = {
        (u32)r->ok, r->baud, r->div_int, r->div_frag, r->rx_bytes,
        r->tx_crc, r->rx_crc, r->mism_bytes, r->err_flags, r->xfer_cyc
    };
    log_packed(pfx, ks, vs, 10u);
}

int main(void)
{
    send_log();

    /* Mode A (flash) Phase-1 -> Phase-2 warm CPU reset (keeps USB 303a:1001 alive!) */
    ebm_rtc_maybe_warm_reset_phase1();

    u32 ts0 = temperature();
    line("tsens", ts0);

#if defined(S3)
    ebm_emit_who1(HF ? "ebm-s3-sec-bus-flash" : "ebm-s3-sec-bus-ram", 8388608u, 0);
    const u32 pin_loop = 2u;
    const u32 pin_sck  = 3u;
    const u32 pin_cs   = 4u;
#else /* C3 */
    ebm_emit_who1(HF ? "ebm-c3-sec-bus-flash" : "ebm-c3-sec-bus-ram", 0u, 0);
    const u32 pin_loop = 5u;
    const u32 pin_sck  = 4u;
    const u32 pin_cs   = 6u;
#endif

    int irq_ok = irq_test();
    line("irq_ok", (u32)irq_ok);

    /* ==================== PILLAR 1: CRYPTO & TRNG ==================== */
    ebm_crypto_suite_t cr;
    int cr_ok = ebm_crypto_run_suite(g_buf_a, g_buf_b, g_rng_words, &cr);
    static const char cr_ks[] =
        "cr_all_ok=\0aes_kat_enc=\0aes_kat_dec=\0aes_neg_ct=\0aes_neg_key=\0"
        "aes_sw_cyc=\0aes_hw_cyc=\0aes_pt_crc=\0aes_sw_crc=\0aes_hw_crc=\0"
        "aes_dec_crc=\0aes_ctr_mism=\0aes_dec_mism=\0"
        "sha_kat_empty=\0sha_kat_abc=\0sha_kat_2blk=\0sha_kat_1ma=\0sha_neg=\0"
        "sha_sw_cyc=\0sha_hw_cyc=\0sha_64k_ok=\0"
        "rng_ok=\0rng_words=\0rng_popcnt=\0rng_zeros=\0rng_ones=\0rng_maxrun=\0"
        "rng_crc=\0rng_cyc=\0";
    u32 cr_vs[29] = {
        (u32)cr_ok, (u32)cr.aes_kat_enc_ok, (u32)cr.aes_kat_dec_ok,
        (u32)cr.aes_neg_ct_caught, (u32)cr.aes_neg_key_caught,
        cr.aes_sw_cyc, cr.aes_hw_cyc, cr.aes_pt_crc, cr.aes_sw_ct_crc, cr.aes_hw_ct_crc,
        cr.aes_dec_crc, cr.aes_ctr_mism, cr.aes_dec_mism,
        (u32)cr.sha_kat_empty_ok, (u32)cr.sha_kat_abc_ok, (u32)cr.sha_kat_2blk_ok,
        (u32)cr.sha_kat_1m_a_ok, (u32)cr.sha_neg_caught,
        cr.sha_sw_cyc, cr.sha_hw_cyc, (u32)cr.sha_64k_match,
        (u32)cr.rng.ok, cr.rng.words, cr.rng.popcnt_bits, cr.rng.zero_words,
        cr.rng.all1_words, cr.rng.max_eq_word_run, cr.rng.crc32c, cr.rng.sample_cyc
    };
    log_packed("", cr_ks, cr_vs, 29u);

    /* Check thermal interlock between pillars */
    line("tsens_mid", temperature());

    /* ==================== PILLAR 2: TWAI (CAN 2.0B) ==================== */
    ebm_twai_suite_t tw;
    int tw_ok = ebm_twai_run_suite(pin_loop, &tw);
    line("tw_all_ok", (u32)tw_ok);
    log_twai_rate("tw500", &tw.r500k);
    log_twai_rate("tw1m",  &tw.r1m);

    /* ==================== PILLAR 3: GPSPI2+GDMA & UART1 LOOPBACK ==================== */
    ebm_spi_loop_suite_t sp;
    int sp_ok = ebm_spi_loop_run_suite(pin_sck, pin_cs, pin_loop, g_buf_a, g_buf_b, &sp);
    line("spi_all_ok", (u32)sp_ok);
    log_spi_rate("spi10", &sp.r10m);
    log_spi_rate("spi20", &sp.r20m);
    log_spi_rate("spi40", &sp.r40m);
    line("spi_neg_ok",   (u32)sp.neg_caught);
    line("spi_neg_mism", sp.neg_mism);
    line("spi_neg_rxcrc", sp.neg_rx_crc);
    line("spi_neg_txcrc", sp.neg_tx_crc);
    line("spi_neg_rx0",  sp.neg_first_rx_w);

    ebm_uart_loop_suite_t ua;
    int ua_ok = ebm_uart_loop_run_suite(pin_loop, g_buf_a, g_buf_b, &ua);
    line("uart_all_ok", (u32)ua_ok);
    log_uart_rate("u115k", &ua.b115k);
    log_uart_rate("u921k", &ua.b921k);
    log_uart_rate("u2m",   &ua.b2m);
    line("uart_neg_ok", (u32)ua.neg_caught);
    line("uart_neg_rx", ua.neg_rx_bytes);

    /* ==================== PILLAR 4: RTC_FAST_MEM & WAITI/WFI WAKE ==================== */
    ebm_rtc_suite_t rt;
    int rt_ok = ebm_rtc_run_suite(&rt);
    static const char rt_ks[] =
        "rtc_all_ok=\0rtc_addr=\0rtc_reason=\0rtc_warm=\0rtc_prev_ok=\0"
        "rtc_prev_seq=\0rtc_boot_seq=\0rtc_prior_rsn=\0rtc_crc_ok=\0rtc_neg_crc=\0"
        "wake100_ok=\0wake100_st=\0wake100_cyc=\0wake100_irq=\0"
        "wake20_ok=\0wake20_st=\0wake20_irq=\0usb_sof_cyc=\0";
    u32 rt_vs[18] = {
        (u32)rt_ok, rt.rtc_mem_addr, rt.reset_reason, (u32)rt.warm_reset_boot,
        (u32)rt.prev_valid, rt.prev_boot_seq, rt.boot_seq, rt.prior_reset_reason,
        (u32)rt.crc_ok, (u32)rt.neg_crc_caught,
        (u32)rt.wake100_ok, rt.wake100_st_ticks, rt.wake100_cpu_cyc, rt.wake100_irqs,
        (u32)rt.wake20_ok, rt.wake20_st_ticks, rt.wake20_irqs, rt.usb_sof_cyc
    };
    log_packed("", rt_ks, rt_vs, 18u);

    int all_ok = (irq_ok && cr_ok && tw_ok && sp_ok && ua_ok && rt_ok) ? 1 : 0;
    line("sec_bus_all_ok", (u32)all_ok);

    /* Pack 128-byte crypto proof frame:
     *   [0..15]  AES-256-ECB KAT ciphertext
     *   [16..31] AES-256-ECB KAT decrypted plaintext
     *   [32..63] SHA-256("abc") digest
     *   [64..95] SHA-256(64 KiB PRBS) digest
     *   [96..127] SHA-256(1,000,000 x 'a') digest */
    for (u32 i = 0u; i < 16u; ++i) g_proof_128[0u  + i] = cr.aes_kat_ct[i];
    for (u32 i = 0u; i < 16u; ++i) g_proof_128[16u + i] = cr.aes_kat_pt_dec[i];
    for (u32 i = 0u; i < 32u; ++i) g_proof_128[32u + i] = cr.sha_abc_dig[i];
    for (u32 i = 0u; i < 32u; ++i) g_proof_128[64u + i] = cr.sha_64k_dig[i];
    for (u32 i = 0u; i < 32u; ++i) g_proof_128[96u + i] = cr.sha_1m_a_dig[i];

    /* ==================== EBM1 v1 CRC-32C BINARY TELEMETRY STREAM ==================== */
    /* 17 frames (8,256 i16 = 16,512 bytes):
     *   Frames 0..15: 16 x 512 i16 = 16,384 raw hardware TRNG bytes (4,096 words)
     *   Frame 16:     64 i16 = 128 bytes of hardware AES/SHA KAT & 64 KiB/1M digests */
    line("EBM1_BEGIN", 8256u);
    ebm_stream_out_t stream;
    ebm_stream_init(&stream, ebm_serial_sink, NULL);
    const i16 *rng_i16 = (const i16 *)g_rng_words;
    for (u32 f = 0u; f < 16u; ++f) {
        (void)ebm_stream_emit_i16(&stream, rng_i16 + f * 512u, 512u);
    }
    (void)ebm_stream_emit_i16(&stream, (const i16 *)g_proof_128, 64u);
    (void)ebm_stream_close(&stream, all_ok);
    newline();
    flush();

    line("DONE", temperature());
    return 0;
}
