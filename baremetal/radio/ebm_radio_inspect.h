/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* STRICTLY RX-ONLY / PASSIVE HARDWARE INSPECTION PRIMITIVES.
 * ZERO RF TX register writes, ZERO PA enables, ZERO closed-PHY blobs.
 * Read ../../DISCLAIMER.md before connecting any antenna or RF frontend:
 * a register setting is not permission to go on air; obey local radio law. */
#ifndef EBM_RADIO_INSPECT_H
#define EBM_RADIO_INSPECT_H

#include "ebm_types.h"

#define EBM_RX_ONLY_MAGIC 0x52584f4eu /* "RXON" - passive RX-only contract guard */

typedef enum {
    EBM_RX_KIND_NONE        = 0,
    EBM_RX_KIND_SAR_SCALAR  = 1, /* 12-bit scalar SAR ADC samples (NEVER label as radio I/Q) */
    EBM_RX_KIND_BASEBAND_IQ = 2  /* External/board-supplied baseband I/Q stream only */
} ebm_rx_sample_kind_t;

typedef enum {
    EBM_RX_FLAG_RX_ONLY     = 1u << 0, /* Mandatory guard bit; must be set */
    EBM_RX_FLAG_EBM1_FRAMED = 1u << 1, /* Payload exported via EBM1 v1 CRC-32C frames */
    EBM_RX_FLAG_CLOSED_PHY  = 1u << 2  /* Must remain 0 in zero-SDK bare-metal images */
} ebm_rx_flags_t;

/* TRM clock and oscillator ratio snapshot (passive read-only + TIMG0_RTCCALICFG). */
typedef struct {
    u32 sysclk_reg;       /* Read-only SYSTEM_SYSCLK_CONF / RTC_CNTL_CLK_CONF */
    u32 cpu_per_reg;      /* Read-only SYSTEM_CPU_PER_CONF / DPORT_CPU_PER_CONF */
    u32 rtc_clk_reg;      /* Read-only RTC_CNTL_CLK_CONF */
    u32 cali_slow_val;    /* TIMG0_RTCCALICFG1 value for RTC_SLOW_CLK (sel=0) */
    u32 cali_fast_val;    /* TIMG0_RTCCALICFG1 value for CLK_8M/RC_FAST (sel=1) */
    u32 cali_cycles;      /* Number of RTC cycles integrated */
    u32 xtal_hz_nominal;  /* Nominal XTAL frequency (40000000 Hz) */
    u32 est_slow_hz;      /* Pure-integer estimated RTC_SLOW frequency in Hz */
    u32 est_fast_hz;      /* Pure-integer estimated RC_FAST frequency in Hz */
    u32 tsens_raw;        /* Verified raw die temperature code (not degrees C) */
    u8 slow_valid;
    u8 fast_valid;
    u8 tx_touched;        /* Always 0 (passive inspection invariant) */
    u8 pad;
} ebm_clk_inspect_t;

/* SAR ADC1 thermal noise-floor statistics (fixed-point Q8, zero float, zero libgcc). */
typedef struct {
    u16 min_code;
    u16 max_code;
    u32 mean_q8;          /* Mean raw code * 256 */
    u32 var_q8;           /* Sample variance (LSB^2 * 256) */
    u32 count;            /* Power-of-two sample count */
    u8 channel;
    u8 valid;
    u16 pad;
} ebm_sar_stats_t;

/* Space Observatory RX-only capture-ring descriptor contract.
 * Documents the boundary between zero-SDK hardware inspection
 * and closed-PHY RF baseband capture (no PHY blob linked, zero TX registers). */
typedef struct {
    u32 magic;            /* Must equal EBM_RX_ONLY_MAGIC */
    u32 flags;            /* Must include EBM_RX_FLAG_RX_ONLY, must NOT set CLOSED_PHY */
    u32 sample_kind;      /* ebm_rx_sample_kind_t (SAR_SCALAR != BASEBAND_IQ) */
    u32 ring_bus_addr;    /* 16-byte aligned DMA ring buffer base */
    u32 block_bytes;      /* Bytes per DMA block (multiple of 4, <= 4092) */
    u32 block_count;      /* Power-of-two ring slots (>= 2) */
    u32 sample_rate_hz;   /* Declared nominal sample rate */
    u32 cali_slow_val;    /* TIMG0 calibration count for RTC_SLOW_CLK, 0 if not measured */
    u32 tsens_raw;        /* Companion thermal interlock code */
    u32 tx_reg_count;     /* Must equal 0 */
} ebm_rx_ring_desc_t;

/* Host-verifiable clock calibration frequency estimator (zero 64-bit divide). */
u32 ebm_clk_est_hz(u32 xtal_hz, u32 cali_cycles, u32 cali_val);

/* Host-verifiable fixed-point SAR ADC thermal noise-floor statistics (power-of-2 count). */
int ebm_sar_compute_stats(const u16 *samples, u32 count, u8 channel, ebm_sar_stats_t *out);

/* Host-verifiable Space Observatory RX-only capture-ring contract validator.
 * Rejects any non-RX flag, closed-PHY claim, TX register touch, bad alignment, or kind mismatch. */
int ebm_rx_ring_validate(const ebm_rx_ring_desc_t *desc);

/* Populate a SAR_SCALAR inspection descriptor from live clock/TSENS measurements. */
int ebm_rx_ring_init_sar_desc(ebm_rx_ring_desc_t *desc, u32 ring_addr,
                              u32 block_bytes, u32 block_count, u32 sample_rate_hz,
                              const ebm_clk_inspect_t *clk);

/* Execute passive TRM clock ratio + TSENS inspection on S3, C3, or LX6 (0 TX regs touched). */
int ebm_radio_inspect_clocks(ebm_clk_inspect_t *out, u32 cali_cycles);

/* Sample SAR ADC1 thermal noise floor on S3, C3, or LX6 (bounded timeout, fail-closed). The weak pull-down is on, so an open pin
 * reads close to 0. On LX6, channels 4 and 5 also have the pull-up on and read about 1,700. */
int ebm_radio_sar_noise_floor(u32 adc1_channel, u32 count_pow2, u16 *scratch, ebm_sar_stats_t *out);

#endif
