/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level full-duplex GPSPI2+GDMA (10/20/40 MHz) and UART1 (115.2k/921.6k/2M baud)
 * internal GPIO-matrix loopback drivers for ESP32-S3 and ESP32-C3 (0 external wires). */
#ifndef EBM_SPI_UART_LOOP_H
#define EBM_SPI_UART_LOOP_H

#include "ebm_types.h"

typedef struct {
    u32 ctrl;
    u32 buf;
    u32 next;
} ebm_loop_gdma_desc_t;

typedef struct {
    u32 target_hz;
    u32 actual_hz;
    u32 din1_mode;
    u32 din1_num;
    u32 total_bytes;
    u32 tx_crc;
    u32 rx_crc;
    u32 mism_bytes;
    u32 bad_descs;
    u32 xfer_cyc;
    u32 first_tx_w;
    u32 first_rx_w;
    int ok;
} ebm_spi_loop_res_t;

typedef struct {
    ebm_spi_loop_res_t r10m;
    ebm_spi_loop_res_t r20m;
    ebm_spi_loop_res_t r40m;
    int neg_caught;
    u32 neg_mism;
    u32 neg_rx_crc;
    u32 neg_tx_crc;
    u32 neg_first_rx_w;
    int all_ok;
} ebm_spi_loop_suite_t;

typedef struct {
    u32 baud;
    u32 div_int;
    u32 div_frag;
    u32 total_bytes;
    u32 rx_bytes;
    u32 tx_crc;
    u32 rx_crc;
    u32 mism_bytes;
    u32 err_flags;
    u32 xfer_cyc;
    int ok;
} ebm_uart_loop_res_t;

typedef struct {
    ebm_uart_loop_res_t b115k;
    ebm_uart_loop_res_t b921k;
    ebm_uart_loop_res_t b2m;
    int neg_caught;
    u32 neg_rx_bytes;
    int all_ok;
} ebm_uart_loop_suite_t;

/* Pure C99 helper math (host-testable under ASan+UBSan) */
u32  ebm_loop_spi_clk_reg(u32 apb_hz, u32 target_hz, u32 *actual_hz);
void ebm_loop_uart_baud_div(u32 sclk_hz, u32 baud, u32 *div_int, u32 *div_frag);
u32  ebm_loop_build_rx_descs(ebm_loop_gdma_desc_t *descs, u32 max_descs,
                             u32 desc_bus_base, u32 data_bus_addr, u32 byte_len);
u32  ebm_loop_build_tx_descs(ebm_loop_gdma_desc_t *descs, u32 max_descs,
                             u32 desc_bus_base, u32 data_bus_addr, u32 byte_len);

/* Run GPSPI2+GDMA full-duplex 64 KiB (16 x 4 KiB) loopback @ 10/20/40 MHz + disconnected control */
int ebm_spi_loop_run_suite(u32 pin_sck, u32 pin_cs, u32 pin_loop,
                           u8 *tx_4k, u8 *rx_4k, ebm_spi_loop_suite_t *res);

/* Run UART1 full-duplex 4 KiB FIFO loopback @ 115200/921600/2000000 baud + disconnected control */
int ebm_uart_loop_run_suite(u32 pin_loop, u8 *tx_4k, u8 *rx_4k, ebm_uart_loop_suite_t *res);

#endif
