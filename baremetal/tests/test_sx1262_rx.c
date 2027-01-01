/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host C99 + ASan/UBSan suite for the SX1262 receive-only driver and the S3R2 quad PSRAM driver:
 *   - Static + runtime SX1262 RX-only opcode & register write allowlist (0 TX leaks)
 *   - Pure-integer SX1262 PLL SetRfFrequency math (0.5 LSB exact across 100..1150 MHz)
 *   - CalibrateImage band table & 1020 MHz saturation
 *   - ESP32-S3R2 2 MiB Quad PSRAM JEDEC ID decoder
 *   - Full mock SX1262 silicon replay (identity, TX refusal, PLL cliff, LoRa RX packet) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sx1262_rx.h"
#include "quad_psram.h"

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        return 1; \
    } \
} while (0)

typedef struct {
    u32 xfers;
    u32 cur_freq_reg;
    u16 dev_err;
    u16 irq_flags;
    u8  rx_gain;
    u8  sync[2];
    u8  mode;
    u8  ver[16];
    u8  pkt[8];
    u32 poll_cnt;
} mock_sx_t;

static int mock_xfer(void *ctx, const u8 *tx, u8 *rx, u32 len)
{
    mock_sx_t *m = (mock_sx_t *)ctx;
    m->xfers++;
    if (rx) memset(rx, 0, len);
    u8 op = tx[0];
    /* Assert mock NEVER receives any forbidden TX opcode */
    if (EBM_SX1262_OP_IS_FORBIDDEN_TX(op)) {
        fprintf(stderr, "CRITICAL: forbidden TX opcode 0x%02x leaked to SPI!\n", op);
        abort();
    }
    switch (op) {
    case EBM_SX1262_OP_GET_STATUS:
        if (rx && len >= 2u) rx[1] = (u8)((m->mode << 4) | 0x02u);
        break;
    case EBM_SX1262_OP_READ_REG: {
        u16 addr = (u16)(((u32)tx[1] << 8) | (u32)tx[2]);
        for (u32 i = 0u; i + 4u < len; ++i) {
            u16 a = (u16)(addr + i);
            u8 v = 0u;
            if (a == 0x0740u) v = m->sync[0];
            else if (a == 0x0741u) v = m->sync[1];
            else if (a == 0x08ACu) v = m->rx_gain;
            else if (a >= 0x0320u && a < 0x0330u) v = m->ver[a - 0x0320u];
            if (rx) rx[4u + i] = v;
        }
        break;
    }
    case EBM_SX1262_OP_WRITE_REG: {
        u16 addr = (u16)(((u32)tx[1] << 8) | (u32)tx[2]);
        for (u32 i = 0u; i + 3u < len; ++i) {
            u16 a = (u16)(addr + i);
            if (a == 0x08ACu) m->rx_gain = tx[3u + i];
            else if (a == 0x0740u) m->sync[0] = tx[3u + i];
            else if (a == 0x0741u) m->sync[1] = tx[3u + i];
        }
        break;
    }
    case EBM_SX1262_OP_GET_DEV_ERR:
        if (rx && len >= 4u) {
            rx[2] = (u8)(m->dev_err >> 8);
            rx[3] = (u8)(m->dev_err & 0xffu);
        }
        break;
    case EBM_SX1262_OP_CLEAR_DEV_ERR:
        m->dev_err = 0u;
        break;
    case EBM_SX1262_OP_SET_STANDBY:
        m->mode = tx[1] ? 3u : 2u;
        break;
    case EBM_SX1262_OP_SET_RF_FREQ:
        m->cur_freq_reg = ((u32)tx[1] << 24) | ((u32)tx[2] << 16) | ((u32)tx[3] << 8) | (u32)tx[4];
        break;
    case EBM_SX1262_OP_CALIBRATE_IMAGE:
        if (tx[1] < 0x24u || tx[2] > 0xF5u) m->dev_err |= EBM_SX1262_ERR_IMG_CALIB;
        break;
    case EBM_SX1262_OP_SET_RX: {
        /* Simulate physical PLL lock cliffs below 130 MHz and above 1060 MHz */
        u64 hz = ((u64)m->cur_freq_reg * 32000000ULL) >> 25;
        if (hz < 130000000ULL || hz > 1060000000ULL) {
            m->dev_err |= EBM_SX1262_ERR_PLL_LOCK;
            m->mode = 2u;
        } else {
            m->mode = 5u;
        }
        break;
    }
    case EBM_SX1262_OP_GET_RSSI_INST:
        if (rx && len >= 3u) rx[2] = (m->mode == 5u) ? 210u : 240u;
        break;
    case EBM_SX1262_OP_GET_IRQ:
        m->poll_cnt++;
        if (rx && len >= 4u) {
            u16 f = (m->poll_cnt == 2u) ? m->irq_flags : 0u;
            rx[2] = (u8)(f >> 8);
            rx[3] = (u8)(f & 0xffu);
        }
        break;
    case EBM_SX1262_OP_GET_RX_BUF_STATUS:
        if (rx && len >= 4u) { rx[2] = 4u; rx[3] = 0u; }
        break;
    case EBM_SX1262_OP_READ_BUF:
        if (rx && len >= 7u) memcpy(rx + 3u, m->pkt, 4u);
        break;
    case EBM_SX1262_OP_GET_PKT_STATUS:
        if (rx && len >= 5u) { rx[2] = 180u; rx[3] = (u8)24; rx[4] = 184u; }
        break;
    case EBM_SX1262_OP_GET_STATS:
        if (rx && len >= 8u) { rx[2] = 0u; rx[3] = 1u; }
        break;
    default:
        break;
    }
    return EBM_SX1262_OK;
}

int main(void)
{
    /* 1. Exhaustive 256-opcode allowlist & forbidden-TX verification */
    u32 allowed_cnt = 0u;
    for (u32 op = 0u; op < 256u; ++op) {
        int ok = ebm_sx1262_opcode_allowed((u8)op);
        if (ok) allowed_cnt++;
        if (op == 0x83u || op == 0xD1u || op == 0xD2u ||
            op == 0x95u || op == 0x8Eu || op == 0x0Eu || op == 0x93u) {
            CHECK(ok == 0);
        }
    }
    CHECK(allowed_cnt == 29u);

    /* 2. Register-write allowlist verification */
    CHECK(ebm_sx1262_reg_write_allowed(0x08ACu, 1u) == 1);
    CHECK(ebm_sx1262_reg_write_allowed(0x0740u, 2u) == 1);
    CHECK(ebm_sx1262_reg_write_allowed(0x06C0u, 8u) == 1);
    CHECK(ebm_sx1262_reg_write_allowed(0x0889u, 1u) == 0); /* TxModulation */
    CHECK(ebm_sx1262_reg_write_allowed(0x08E7u, 1u) == 0); /* OCP */
    CHECK(ebm_sx1262_reg_write_allowed(0x08D8u, 1u) == 0); /* TxClamp */
    CHECK(ebm_sx1262_reg_write_allowed(0x0740u, 3u) == 0); /* spillover */

    /* 3. Pure-32-bit PLL frequency register exactness across 100..1150 MHz */
    static const u32 freqs[] = {
        100000000u, 137500000u, 145800000u, 150000000u, 403000000u,
        433920000u, 868100000u, 906875000u, 915000000u, 960000000u,
        1030000000u, 1090000000u, 1150000000u
    };
    for (u32 i = 0u; i < sizeof(freqs) / sizeof(freqs[0]); ++i) {
        u32 got = ebm_sx1262_freq_to_reg(freqs[i]);
        u32 ref = (u32)((((u64)freqs[i] << 25) + 16000000ULL) / 32000000ULL);
        CHECK(got == ref);
    }

    /* 4. Image calibration bands */
    u8 f1 = 0u, f2 = 0u;
    ebm_sx1262_img_cal_band(433u, &f1, &f2); CHECK(f1 == 0x6Bu && f2 == 0x6Fu);
    ebm_sx1262_img_cal_band(868u, &f1, &f2); CHECK(f1 == 0xD7u && f2 == 0xDBu);
    ebm_sx1262_img_cal_band(915u, &f1, &f2); CHECK(f1 == 0xE1u && f2 == 0xE9u);
    ebm_sx1262_img_cal_band(1090u, &f1, &f2); CHECK(f1 == 0xFDu && f2 == 0xFFu);
    ebm_sx1262_img_cal_band(145u, &f1, &f2);  CHECK((f1 & 1u) == 1u && (f2 & 1u) == 1u);

    /* 5. ESP32-S3R2 2 MiB Quad PSRAM JEDEC ID decoder */
    CHECK(ebm_quad_psram_decode_size(0x00015d0du) == 2u * 1024u * 1024u);
    CHECK(ebm_quad_psram_decode_size(0x00215d0du) == 4u * 1024u * 1024u);
    CHECK(ebm_quad_psram_decode_size(0x00415d0du) == 8u * 1024u * 1024u);
    CHECK(ebm_quad_psram_decode_size(0x0001000du) == 0u); /* bad KGD */
    CHECK(ebm_quad_psram_decode_size(0x00015dffu) == 0u); /* bad MFID */

    /* 6. Full mock SX1262 RX-only driver & negative control replay */
    mock_sx_t mock;
    memset(&mock, 0, sizeof(mock));
    mock.mode = 2u;
    mock.rx_gain = 0x94u;
    mock.sync[0] = 0x14u;
    mock.sync[1] = 0x24u;
    mock.dev_err = EBM_SX1262_ERR_XOSC_START;
    memcpy(mock.ver, "SX1261 V2C 2D02", 16u);
    mock.irq_flags = EBM_SX1262_IRQ_PREAMBLE | EBM_SX1262_IRQ_HEADER_VALID | EBM_SX1262_IRQ_RX_DONE;
    mock.pkt[0] = 0xCAu; mock.pkt[1] = 0xFEu; mock.pkt[2] = 0x16u; mock.pkt[3] = 0xB0u;

    ebm_sx1262_pins_t pins;
    ebm_sx1262_default_heltec_v43_pins(&pins);
    CHECK(pins.nss == 8u && pins.sck == 9u && pins.mosi == 10u && pins.miso == 11u);
    CHECK(pins.rst == 12u && pins.busy == 13u && pins.dio1 == 14u);
    CHECK(pins.vfem_ctrl == 7u && pins.fem_csd == 2u && pins.fem_ctx == 5u && pins.fem_v42_cps == 46u);

    ebm_sx1262_t sx;
    memset(&sx, 0, sizeof(sx));
    sx.mock_xfer = mock_xfer;
    sx.mock_ctx = &mock;
    CHECK(ebm_sx1262_init_bus(&sx, &pins, 8000000u) == EBM_SX1262_OK);
    CHECK(sx.spi_actual_hz == 8000000u);

    u8 sw[2] = {0u, 0u}, ver[16];
    CHECK(ebm_sx1262_read_reg(&sx, 0x0740u, sw, 2u) == EBM_SX1262_OK);
    CHECK(sw[0] == 0x14u && sw[1] == 0x24u);
    CHECK(ebm_sx1262_read_reg(&sx, 0x0320u, ver, 16u) == EBM_SX1262_OK);
    CHECK(memcmp(ver, "SX1261 V2C 2D02", 16u) == 0);

    /* Attempt every forbidden TX opcode + forbidden TX register write -> MUST refuse! */
    u32 x0 = mock.xfers;
    static const u8 bad[6] = { 0x83u, 0xD1u, 0xD2u, 0x95u, 0x8Eu, 0x0Eu };
    for (u32 i = 0u; i < 6u; ++i) {
        u8 buf[4] = { bad[i], 0u, 0u, 0u };
        CHECK(ebm_sx1262_xfer(&sx, buf, NULL, 4u) == EBM_SX1262_ERR_TX_FORBIDDEN);
    }
    u8 val = 0x01u;
    CHECK(ebm_sx1262_write_reg(&sx, 0x0889u, &val, 1u) == EBM_SX1262_ERR_TX_FORBIDDEN);
    CHECK(mock.xfers == x0);
    CHECK(sx.tx_blocked_count == 7u);
    CHECK(sx.tx_touched == 0u);

    CHECK(ebm_sx1262_configure_tcxo_rx(&sx, 0x02u, 320u) == EBM_SX1262_OK);
    CHECK(mock.rx_gain == 0x96u && mock.dev_err == 0u);

    ebm_sx1262_freq_pt_t p_ok, p_lo, p_hi;
    CHECK(ebm_sx1262_probe_freq(&sx, 915000u, 1, 4u, 600u, &p_ok) == EBM_SX1262_OK);
    CHECK(p_ok.rx_err == 0u && ((p_ok.status >> 4) & 7u) == 5u && p_ok.rssi_avg_raw == 210u);
    CHECK(ebm_sx1262_probe_freq(&sx, 120000u, 1, 3u, 600u, &p_lo) == EBM_SX1262_OK);
    CHECK((p_lo.rx_err & EBM_SX1262_ERR_PLL_LOCK) != 0u);
    CHECK(ebm_sx1262_probe_freq(&sx, 1090000u, 1, 3u, 600u, &p_hi) == EBM_SX1262_OK);
    CHECK((p_hi.rx_err & EBM_SX1262_ERR_PLL_LOCK) != 0u);

    ebm_sx1262_lora_mon_t lm;
    u8 pkt[8] = {0};
    CHECK(ebm_sx1262_lora_monitor(&sx, 915000u, 7u, 0x04u, 0x1424u, 10u, &lm, pkt, sizeof(pkt)) == EBM_SX1262_OK);
    CHECK(lm.preambles == 1u && lm.rx_done == 1u && lm.last_pkt_len == 4u && pkt[0] == 0xCAu && pkt[3] == 0xB0u);
    CHECK(sx.tx_touched == 0u);

    printf("test_sx1262_rx: ALL PASS (xfers=%u blocked=%u)\n", sx.spi_xfers, sx.tx_blocked_count);
    return 0;
}
