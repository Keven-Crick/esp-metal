/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host unit & ASan+UBSan verification suite for drivers:
 *   crypto_hw (AES-256 ECB/CTR + SHA-256 KATs/1M-'a'/64K + negatives),
 *   twai_hw (CAN 2.0B STD/EXT frame codecs & single acceptance filter),
 *   spi_uart_loop (SPI clock + GDMA TX/RX descriptor builders + UART baud divider),
 *   rtc_persist (CRC-32C persistent record seal/verify + 1-bit corruption rejection). */
#include <stdio.h>
#include <string.h>
#include "crypto_hw.h"
#include "twai_hw.h"
#include "spi_uart_loop.h"
#include "rtc_persist.h"
#include "ebm_telemetry.h"

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

static int test_crypto_host(void)
{
    static u8 buf_a[4096], buf_b[4096];
    static u32 rng_w[4096];
    ebm_crypto_suite_t cr;
    CHECK(ebm_crypto_run_suite(buf_a, buf_b, rng_w, &cr) == 1);
    CHECK(cr.aes_kat_enc_ok == 1 && cr.aes_kat_dec_ok == 1);
    CHECK(cr.aes_neg_ct_caught == 1 && cr.aes_neg_key_caught == 1);
    CHECK(cr.aes_ctr_mism == 0u && cr.aes_dec_mism == 0u);
    CHECK(cr.aes_sw_ct_crc == cr.aes_hw_ct_crc && cr.aes_dec_crc == cr.aes_pt_crc);
    CHECK(cr.sha_kat_empty_ok == 1 && cr.sha_kat_abc_ok == 1 &&
          cr.sha_kat_2blk_ok == 1 && cr.sha_kat_1m_a_ok == 1);
    CHECK(cr.sha_neg_caught == 1 && cr.sha_64k_match == 1);
    CHECK(cr.rng.ok == 1 && cr.rng.words == 4096u);
    printf("CRYPTO_HOST_PASS aes_ct_crc=0x%08x\n", cr.aes_hw_ct_crc);
    return 0;
}

static int test_twai_host(void)
{
    u8 buf[13];
    ebm_twai_frame_t tx_std = {
        0x321u, 8u, 0u, 0u, { 0x11u,0x22u,0x33u,0x44u,0x55u,0x66u,0x77u,0x88u }
    };
    ebm_twai_frame_t rx;
    ebm_twai_format_buf(&tx_std, buf);
    ebm_twai_parse_buf(buf, &rx);
    CHECK(rx.is_ext == 0u && rx.is_rtr == 0u && rx.id == 0x321u && rx.dlc == 8u);
    CHECK(memcmp(rx.data, tx_std.data, 8u) == 0);

    ebm_twai_frame_t tx_ext = {
        0x18daf110u, 8u, 1u, 0u, { 0xdeu,0xadu,0xbeu,0xefu,0xcau,0xfeu,0xbau,0xbeu }
    };
    ebm_twai_format_buf(&tx_ext, buf);
    ebm_twai_parse_buf(buf, &rx);
    CHECK(rx.is_ext == 1u && rx.is_rtr == 0u && rx.id == 0x18daf110u && rx.dlc == 8u);
    CHECK(memcmp(rx.data, tx_ext.data, 8u) == 0);

    /* Acceptance filter strict 0x321 vs 0x322 reject */
    static const u8 acr_321[4] = { 0x64u, 0x20u, 0x00u, 0x00u };
    static const u8 amr_321[4] = { 0x00u, 0x0fu, 0xffu, 0xffu };
    CHECK(ebm_twai_single_filter_match_std(0x321u, 0u, acr_321, amr_321) == 1);
    CHECK(ebm_twai_single_filter_match_std(0x322u, 0u, acr_321, amr_321) == 0);
    CHECK(ebm_twai_single_filter_match_std(0x321u, 1u, acr_321, amr_321) == 0);
    printf("TWAI_HOST_PASS\n");
    return 0;
}

static int test_spi_uart_host(void)
{
    u32 actual = 0u;
    (void)ebm_loop_spi_clk_reg(80000000u, 10000000u, &actual);
    CHECK(actual == 10000000u);
    (void)ebm_loop_spi_clk_reg(80000000u, 20000000u, &actual);
    CHECK(actual == 20000000u);
    (void)ebm_loop_spi_clk_reg(80000000u, 40000000u, &actual);
    CHECK(actual == 40000000u);

    ebm_loop_gdma_desc_t d[4];
    CHECK(ebm_loop_build_tx_descs(d, 4u, 0x3fca1000u, 0x3fca2000u, 4096u) == 2u);
    CHECK((d[0].ctrl & EBM_BIT(30)) == 0u && (d[1].ctrl & EBM_BIT(30)) != 0u);
    CHECK(d[0].next == 0x3fca100cu && d[1].next == 0u);

    CHECK(ebm_loop_build_rx_descs(d, 4u, 0x3fca1000u, 0x3fca3000u, 4096u) == 2u);
    CHECK(d[0].ctrl == (EBM_BIT(31) | 2048u) && d[1].ctrl == (EBM_BIT(31) | 2048u));
    CHECK(d[0].next == 0x3fca100cu && d[1].next == 0u);
    CHECK(ebm_loop_build_rx_descs(d, 1u, 0x3fca1000u, 0x3fca3000u, 4096u) == 0u);

    u32 di = 0u, df = 0u;
    ebm_loop_uart_baud_div(80000000u, 115200u, &di, &df);
    CHECK(di == 694u && df == 7u);
    ebm_loop_uart_baud_div(80000000u, 921600u, &di, &df);
    CHECK(di == 86u && df == 13u);
    ebm_loop_uart_baud_div(80000000u, 2000000u, &di, &df);
    CHECK(di == 40u && df == 0u);
    printf("SPI_UART_HOST_PASS\n");
    return 0;
}

static int test_rtc_persist_host(void)
{
    ebm_rtc_persist_t rec = {
        EBM_RTC_PERSIST_MAGIC, 1u, 0x15u, EBM_RTC_PERSIST_SEED, EBM_RTC_ARM_SENTINEL, 0u
    };
    ebm_rtc_persist_seal(&rec);
    CHECK(ebm_rtc_persist_verify(&rec) == 1);

    /* Genuine 1-bit flip fail-closed negative controls */
    rec.boot_seq ^= 1u;
    CHECK(ebm_rtc_persist_verify(&rec) == 0);
    rec.boot_seq ^= 1u;
    rec.crc32c ^= 0x80000000u;
    CHECK(ebm_rtc_persist_verify(&rec) == 0);
    printf("RTC_PERSIST_HOST_PASS\n");
    return 0;
}

int main(void)
{
    if (test_crypto_host() != 0) return 1;
    if (test_twai_host() != 0) return 1;
    if (test_spi_uart_host() != 0) return 1;
    if (test_rtc_persist_host() != 0) return 1;
    printf("HOST_SEC_BUS_TESTS_OK\n");
    return 0;
}
