/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK (< 8 KB) bare-metal SPI+DMA SX1262 STRICTLY RECEIVE-ONLY driver
 * for Heltec WiFi LoRa 32 V4.3 (HTIT-WB32LAF: ESP32-S3R2 + SX1262 + KCT8103L 28 dBm FEM).
 *
 * HARD ZERO-TX SAFETY INVARIANT:
 *   - Every RF TX opcode (SetTx 0x83, SetTxContinuousWave 0xD1, SetTxInfinitePreamble 0xD2,
 *     SetPaConfig 0x95, SetTxParams 0x8E, WriteBuffer 0x0E) is statically banned at compile
 *     time AND refused at runtime by a strict allowlist at the single SPI DMA gate.
 *   - WriteRegister (0x0D) is additionally gated to an RX-safe register allowlist
 *     (0x08AC RX Gain, 0x0740..0x0741 LoRa Sync Word, 0x06C0..0x06C7 FSK Sync Word).
 *   - FEM TX/PA control pins (V4.3 KCT8103L PA_CTX=GPIO5 and V4.2 GC1109 PA_CPS=GPIO46)
 *     are permanently held LOW (0); no code path in this driver ever drives them HIGH.
 *   - See ../../DISCLAIMER.md for local spectrum law. */
#ifndef EBM_SX1262_RX_H
#define EBM_SX1262_RX_H

#include "ebm_types.h"

/* Official Heltec WiFi LoRa 32 V4.3 (HTIT-WB32LAF_V4.3.pdf) pin map */
#define EBM_HELTEC_V43_LORA_NSS    8u
#define EBM_HELTEC_V43_LORA_SCK    9u
#define EBM_HELTEC_V43_LORA_MOSI   10u
#define EBM_HELTEC_V43_LORA_MISO   11u
#define EBM_HELTEC_V43_LORA_RST    12u
#define EBM_HELTEC_V43_LORA_BUSY   13u
#define EBM_HELTEC_V43_LORA_DIO1   14u
#define EBM_HELTEC_V43_VFEM_CTRL   7u   /* U3 TLV75733PDBVR EN (HIGH = Vfem 3.3V ON) */
#define EBM_HELTEC_V43_PA_CSD      2u   /* U8 KCT8103L pin 4 CSD (HIGH = on, 10K pull-up to Vfem) */
#define EBM_HELTEC_V43_PA_CTX      5u   /* U8 KCT8103L pin 6 CTX (0 = RX LNA; NEVER drive HIGH!) */
#define EBM_HELTEC_V42_PA_CPS      46u  /* V4.2 GC1109 PA_TX_EN (held LOW permanently on V4.2/V4.3) */
#define EBM_HELTEC_V43_VEXT_CTRL   36u  /* Active LOW via Q2 AO3401A -> U2 EN */

/* SX1262 RX-only allowlisted opcodes (Semtech DS.SX1261-2.W.APP Rev 1.2) */
#define EBM_SX1262_OP_RESET_STATS         0x00u
#define EBM_SX1262_OP_CLEAR_IRQ           0x02u
#define EBM_SX1262_OP_CLEAR_DEV_ERR       0x07u
#define EBM_SX1262_OP_SET_DIO_IRQ         0x08u
#define EBM_SX1262_OP_WRITE_REG           0x0Du
#define EBM_SX1262_OP_GET_STATS           0x10u
#define EBM_SX1262_OP_GET_PKT_TYPE        0x11u
#define EBM_SX1262_OP_GET_IRQ             0x12u
#define EBM_SX1262_OP_GET_RX_BUF_STATUS   0x13u
#define EBM_SX1262_OP_GET_PKT_STATUS      0x14u
#define EBM_SX1262_OP_GET_RSSI_INST       0x15u
#define EBM_SX1262_OP_GET_DEV_ERR         0x17u
#define EBM_SX1262_OP_READ_REG            0x1Du
#define EBM_SX1262_OP_READ_BUF            0x1Eu
#define EBM_SX1262_OP_SET_STANDBY         0x80u
#define EBM_SX1262_OP_SET_RX              0x82u
#define EBM_SX1262_OP_SET_RF_FREQ         0x86u
#define EBM_SX1262_OP_CALIBRATE           0x89u
#define EBM_SX1262_OP_SET_PKT_TYPE        0x8Au
#define EBM_SX1262_OP_SET_MOD_PARAMS      0x8Bu
#define EBM_SX1262_OP_SET_PKT_PARAMS      0x8Cu
#define EBM_SX1262_OP_SET_BUF_BASE        0x8Fu
#define EBM_SX1262_OP_SET_REGULATOR       0x96u
#define EBM_SX1262_OP_SET_DIO3_TCXO       0x97u
#define EBM_SX1262_OP_CALIBRATE_IMAGE     0x98u
#define EBM_SX1262_OP_SET_DIO2_RF_SW      0x9Du
#define EBM_SX1262_OP_SET_LORA_SYMB_TO    0xA0u
#define EBM_SX1262_OP_GET_STATUS          0xC0u
#define EBM_SX1262_OP_SET_FS              0xC1u

/* Explicitly forbidden TX opcodes (named ONLY for compile-time & runtime refusal tests) */
#define EBM_SX1262_FORBIDDEN_WRITE_BUF    0x0Eu
#define EBM_SX1262_FORBIDDEN_SET_TX       0x83u
#define EBM_SX1262_FORBIDDEN_SET_TX_PARAM 0x8Eu
#define EBM_SX1262_FORBIDDEN_SET_PA_CFG   0x95u
#define EBM_SX1262_FORBIDDEN_SET_TX_CW    0xD1u
#define EBM_SX1262_FORBIDDEN_SET_TX_PRE   0xD2u

/* SX1262 key register addresses */
#define EBM_SX1262_REG_VERSION_STR        0x0320u /* 16-byte ASCII mask ROM version string */
#define EBM_SX1262_REG_LORA_SYNC_MSB      0x0740u /* Default 0x14 (private 0x1424) */
#define EBM_SX1262_REG_LORA_SYNC_LSB      0x0741u /* Default 0x24 */
#define EBM_SX1262_REG_RNG_0              0x0819u /* 4-byte HW random in RX mode */
#define EBM_SX1262_REG_RX_GAIN            0x08ACu /* 0x94 power-saving, 0x96 RX boosted */
#define EBM_SX1262_REG_FORBIDDEN_TX_MOD   0x0889u /* TX modulation reg (refused on write!) */

/* Device error bits (GetDeviceErrors 0x17) */
#define EBM_SX1262_ERR_RC64K_CALIB        (1u << 0)
#define EBM_SX1262_ERR_RC13M_CALIB        (1u << 1)
#define EBM_SX1262_ERR_PLL_CALIB          (1u << 2)
#define EBM_SX1262_ERR_ADC_CALIB          (1u << 3)
#define EBM_SX1262_ERR_IMG_CALIB          (1u << 4)
#define EBM_SX1262_ERR_XOSC_START         (1u << 5)
#define EBM_SX1262_ERR_PLL_LOCK           (1u << 6)
#define EBM_SX1262_ERR_PA_RAMP            (1u << 8)

/* IRQ status bits (GetIrqStatus 0x12) */
#define EBM_SX1262_IRQ_RX_DONE            (1u << 1)
#define EBM_SX1262_IRQ_PREAMBLE           (1u << 2)
#define EBM_SX1262_IRQ_SYNC_VALID         (1u << 3)
#define EBM_SX1262_IRQ_HEADER_VALID       (1u << 4)
#define EBM_SX1262_IRQ_HEADER_ERR         (1u << 5)
#define EBM_SX1262_IRQ_CRC_ERR            (1u << 6)
#define EBM_SX1262_IRQ_TIMEOUT            (1u << 9)

/* Driver return codes */
#define EBM_SX1262_OK                     0
#define EBM_SX1262_ERR_ARG               -1
#define EBM_SX1262_ERR_BUSY_TO           -2
#define EBM_SX1262_ERR_DMA_TO            -3
#define EBM_SX1262_ERR_TX_FORBIDDEN     -99

#define EBM_SX1262_MAX_XFER             272u
#define EBM_SX1262_XTAL_HZ              32000000u

/* Compile-time pure allowlist predicate */
#define EBM_SX1262_OP_IS_FORBIDDEN_TX(op) ( \
    (op) == EBM_SX1262_FORBIDDEN_SET_TX || \
    (op) == EBM_SX1262_FORBIDDEN_SET_TX_CW || \
    (op) == EBM_SX1262_FORBIDDEN_SET_TX_PRE || \
    (op) == EBM_SX1262_FORBIDDEN_SET_PA_CFG || \
    (op) == EBM_SX1262_FORBIDDEN_SET_TX_PARAM || \
    (op) == EBM_SX1262_FORBIDDEN_WRITE_BUF)

#define EBM_SX1262_OP_IS_ALLOWED(op) ( \
    !EBM_SX1262_OP_IS_FORBIDDEN_TX(op) && ( \
    (op) == 0x00u || (op) == 0x02u || (op) == 0x07u || (op) == 0x08u || \
    (op) == 0x0Du || (op) == 0x10u || (op) == 0x11u || (op) == 0x12u || \
    (op) == 0x13u || (op) == 0x14u || (op) == 0x15u || (op) == 0x17u || \
    (op) == 0x1Du || (op) == 0x1Eu || (op) == 0x80u || (op) == 0x82u || \
    (op) == 0x86u || (op) == 0x89u || (op) == 0x8Au || (op) == 0x8Bu || \
    (op) == 0x8Cu || (op) == 0x8Fu || (op) == 0x96u || (op) == 0x97u || \
    (op) == 0x98u || (op) == 0x9Du || (op) == 0xA0u || (op) == 0xC0u || \
    (op) == 0xC1u))

/* Static compile-time guarantees (verified on both Xtensa cross-build and host gcc) */
_Static_assert(!EBM_SX1262_OP_IS_ALLOWED(EBM_SX1262_FORBIDDEN_SET_TX),       "SetTx forbidden");
_Static_assert(!EBM_SX1262_OP_IS_ALLOWED(EBM_SX1262_FORBIDDEN_SET_TX_CW),    "SetTxCW forbidden");
_Static_assert(!EBM_SX1262_OP_IS_ALLOWED(EBM_SX1262_FORBIDDEN_SET_TX_PRE),   "SetTxPreamble forbidden");
_Static_assert(!EBM_SX1262_OP_IS_ALLOWED(EBM_SX1262_FORBIDDEN_SET_PA_CFG),   "SetPaConfig forbidden");
_Static_assert(!EBM_SX1262_OP_IS_ALLOWED(EBM_SX1262_FORBIDDEN_SET_TX_PARAM), "SetTxParams forbidden");
_Static_assert(!EBM_SX1262_OP_IS_ALLOWED(EBM_SX1262_FORBIDDEN_WRITE_BUF),    "WriteBuffer forbidden");
_Static_assert(EBM_SX1262_OP_IS_ALLOWED(EBM_SX1262_OP_SET_RX),               "SetRx allowed");
_Static_assert(EBM_SX1262_OP_IS_ALLOWED(EBM_SX1262_OP_SET_RF_FREQ),          "SetRfFrequency allowed");
_Static_assert(EBM_SX1262_OP_IS_ALLOWED(EBM_SX1262_OP_GET_STATUS),           "GetStatus allowed");

typedef struct {
    u8 nss, sck, mosi, miso, rst, busy, dio1;
    u8 vfem_ctrl, fem_csd, fem_ctx, fem_v42_cps, vext_ctrl;
} ebm_sx1262_pins_t;

typedef int (*ebm_sx1262_mock_xfer_fn)(void *ctx, const u8 *tx, u8 *rx, u32 len);

typedef struct {
    ebm_sx1262_pins_t pins;
    u32 spi_actual_hz;
    u32 spi_xfers;
    u32 dma_bytes;
    u32 tx_blocked_count;
    u32 tx_touched;       /* Hard invariant: ALWAYS 0 */
    u8  fem_csd_vfem0;    /* Probed GPIO2 input with VFEM=0 */
    u8  fem_csd_vfem1;    /* Probed GPIO2 input with VFEM=1 (1 => V4.3 KCT8103L pull-up!) */
    u8  fem_is_v43;       /* 1 if KCT8103L pull-up detected */
    u8  fem_lna_active;   /* Current RX LNA state (1=RX-LNA, 0=Shutdown) */
#if defined(EBM_HOST)
    ebm_sx1262_mock_xfer_fn mock_xfer;
    void *mock_ctx;
#endif
} ebm_sx1262_t;

typedef struct {
    u32 freq_khz;
    u16 img_err;
    u16 rx_err;
    u8  status;
    u8  rssi_min_raw;     /* Smallest raw code = strongest signal (-raw/2 dBm) */
    u8  rssi_max_raw;     /* Largest raw code = weakest signal (-raw/2 dBm) */
    u8  rssi_avg_raw;     /* Rounded mean raw code (-raw/2 dBm) */
} ebm_sx1262_freq_pt_t;

typedef struct {
    u8  sf;
    u8  bw_code;
    u8  rx_gain;
    u8  dio1_seen;
    u32 freq_khz;
    u32 dwell_ms;
    u32 preambles;
    u32 headers;
    u32 rx_done;
    u32 crc_err;
    u32 header_err;
    u8  rssi_min_raw;
    u8  rssi_avg_raw;
    u8  rssi_max_raw;
    u8  last_pkt_len;
    u8  last_pkt_rssi_raw;
    i8  last_pkt_snr_q2;
    u16 stat_rx_ok;
    u16 stat_crc_err;
    u16 stat_hdr_err;
} ebm_sx1262_lora_mon_t;

/* Pure-C99 host-testable helpers */
int ebm_sx1262_opcode_allowed(u8 opcode);
int ebm_sx1262_reg_write_allowed(u16 addr, u32 len);
u32 ebm_sx1262_freq_to_reg(u32 freq_hz);
void ebm_sx1262_img_cal_band(u32 freq_mhz, u8 *f1, u8 *f2);
u32 ebm_sx1262_spi_clk_reg(u32 apb_hz, u32 target_hz, u32 *actual_hz);
void ebm_sx1262_default_heltec_v43_pins(ebm_sx1262_pins_t *pins);

/* Core single-gate RX-only SPI+DMA command dispatch (refuses all TX opcodes/regs) */
int ebm_sx1262_xfer(ebm_sx1262_t *dev, const u8 *tx, u8 *rx, u32 len);

/* Hardware initialization, FEM RX-only control, and silicon identity */
int ebm_sx1262_init_bus(ebm_sx1262_t *dev, const ebm_sx1262_pins_t *pins, u32 spi_hz);
void ebm_sx1262_set_fem_rx(ebm_sx1262_t *dev, int lna_on);
int ebm_sx1262_hw_reset(ebm_sx1262_t *dev);
int ebm_sx1262_get_status(ebm_sx1262_t *dev, u8 *status);
int ebm_sx1262_read_reg(ebm_sx1262_t *dev, u16 addr, u8 *buf, u32 len);
int ebm_sx1262_write_reg(ebm_sx1262_t *dev, u16 addr, const u8 *buf, u32 len);
int ebm_sx1262_get_dev_errors(ebm_sx1262_t *dev, u16 *errs);
int ebm_sx1262_clear_dev_errors(ebm_sx1262_t *dev);
int ebm_sx1262_set_standby(ebm_sx1262_t *dev, u8 xosc);
int ebm_sx1262_configure_tcxo_rx(ebm_sx1262_t *dev, u8 tcxo_v_code, u32 tcxo_ticks);
int ebm_sx1262_calibrate_image(ebm_sx1262_t *dev, u8 f1, u8 f2);
int ebm_sx1262_set_rf_freq(ebm_sx1262_t *dev, u32 freq_hz);
int ebm_sx1262_set_rx(ebm_sx1262_t *dev, u32 timeout_24);
int ebm_sx1262_get_rssi_inst(ebm_sx1262_t *dev, u8 *rssi_raw);
int ebm_sx1262_set_gfsk_rx(ebm_sx1262_t *dev, u8 rx_bw_code);
int ebm_sx1262_set_lora_rx(ebm_sx1262_t *dev, u8 sf, u8 bw_code, u8 cr_code, u16 sync_word);
int ebm_sx1262_probe_freq(ebm_sx1262_t *dev, u32 freq_khz, int do_imgcal, u32 n_rssi,
                          u32 settle_us, ebm_sx1262_freq_pt_t *out);
int ebm_sx1262_lora_monitor(ebm_sx1262_t *dev, u32 freq_khz, u8 sf, u8 bw_code,
                            u16 sync_word, u32 dwell_ms, ebm_sx1262_lora_mon_t *out,
                            u8 *pkt_buf, u32 pkt_cap);

#endif
