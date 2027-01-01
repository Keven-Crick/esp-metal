/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level GPSPI2 + GDMA TX display bus driver for ESP32-S3 and ESP32-C3. */
#ifndef EBM_SPI_DISPLAY_H
#define EBM_SPI_DISPLAY_H

#include "ebm_types.h"

#define EBM_SPI_DESC_MAX_BYTES 4092u /* GDMA descriptor max aligned chunk */

typedef enum {
    EBM_DISP_BUS_SPI1 = 0, /* 1-wire SPI with external DC pin (ST7789, ILI9341) */
    EBM_DISP_BUS_QSPI = 1  /* 4-wire QSPI with 0x02/0x32 framing (CO5300, ST77922) */
} ebm_disp_bus_t;

typedef struct {
    ebm_disp_bus_t bus;
    u32 pin_cs;
    u32 pin_sck;
    u32 pin_d0;   /* MOSI in 1-wire mode, IO0 in QSPI */
    u32 pin_d1;   /* IO1 in QSPI (unused in 1-wire) */
    u32 pin_d2;   /* IO2 in QSPI (unused in 1-wire) */
    u32 pin_d3;   /* IO3 in QSPI (unused in 1-wire) */
    i32 pin_dc;   /* >=0 for 1-wire SPI, -1 for QSPI */
    i32 pin_rst;  /* >=0 if directly wired to GPIO, -1 if external/expander */
    u32 clock_hz; /* target SPI clock in Hz (e.g., 20000000, 40000000, 80000000) */
} ebm_spi_disp_cfg_t;

/* Hardware GDMA TX descriptor (3 x 32-bit words, 4-byte aligned in internal SRAM). */
typedef struct {
    volatile u32 ctrl;
    u32 buf;
    u32 next;
} ebm_gdma_tx_desc_t;

/* Host-verifiable SPI_CLOCK_REG divider calculation for 80 MHz PLL_CLK_80M source. */
u32 ebm_spi_clock_reg_calc(u32 src_hz, u32 target_hz, u32 *actual_hz);

/* Host-verifiable QSPI 24-bit command address word for GP-SPI2 SPI_ADDR_REG (TRM Table 30.5-10):
 * With WR_BIT_ORDER=0 (MSB-first) and ADDR_BITLEN=23 (24-bit), bits [31:8] are transmitted,
 * so wire sequence [0x00, cmd, 0x00] maps to ((u32)cmd << 16). */
static inline u32 ebm_qspi_cmd_addr(u8 cmd)
{
    return ((u32)cmd << 16) & 0x00ff0000u;
}

/* Host-verifiable GDMA TX descriptor chain builder (splits into <=4092-byte chunks).
 * Returns descriptor count (>0) on success, 0 on overflow/invalid input. */
u32 ebm_spi_build_tx_descs(ebm_gdma_tx_desc_t *descs, u32 max_descs,
                           u32 desc_bus_base, u32 data_bus_addr, u32 byte_len);

/* Initialize GPSPI2 + GDMA TX channel 0 on ESP32-S3 or ESP32-C3. Returns 1 on success. */
int ebm_spi_disp_init(const ebm_spi_disp_cfg_t *cfg);

/* Dynamically reconfigure GPSPI2 clock divider (using 80 MHz PLL_CLK_80M source). */
int ebm_spi_disp_set_clock(u32 target_hz, u32 *actual_hz);

/* Send 1-wire SPI command (DC=0) and optional parameter bytes (DC=1). */
int ebm_spi_disp_cmd1(const ebm_spi_disp_cfg_t *cfg, u8 cmd, const u8 *params, u32 len);

/* Send QSPI 0x02 command + 24-bit (cmd << 8) address + optional 1-wire parameter bytes. */
int ebm_spi_disp_cmd_qspi(const ebm_spi_disp_cfg_t *cfg, u8 cmd, const u8 *params, u32 len);

/* Non-blocking start / fail-closed wait for GPSPI2 + GDMA TX transfer. */
int ebm_spi_disp_start_dma(const ebm_spi_disp_cfg_t *cfg, const u8 *bytes, u32 byte_len,
                           u8 qspi_ramwr_cmd, ebm_gdma_tx_desc_t *descs, u32 max_descs);
int ebm_spi_disp_wait_dma(void);

/* Synchronous wrapper: start_dma + wait_dma. */
int ebm_spi_disp_push_dma(const ebm_spi_disp_cfg_t *cfg, const u8 *bytes, u32 byte_len,
                          u8 qspi_ramwr_cmd, ebm_gdma_tx_desc_t *descs, u32 max_descs);

/* Readback diagnostics for GDMA TX channel 0 and GPSPI2 clock config. */
u32 ebm_spi_disp_last_dma_raw(void);
u32 ebm_spi_disp_dma_errors(void);
u32 ebm_spi_disp_clk_gate_reg(void);
u32 ebm_spi_disp_clock_reg(void);

#endif
