/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Panel profiles and QSPI/SPI framing helpers for CO5300, ST77922, ST7789, and ILI9341. */
#ifndef EBM_QSPI_DISPLAY_H
#define EBM_QSPI_DISPLAY_H

#include "spi_display.h"

typedef enum {
    EBM_PANEL_CO5300_AMOLED18 = 0, /* Waveshare ESP32-S3-Touch-AMOLED-1.8 (368x448 QSPI, col_off=16) */
    EBM_PANEL_ST77922_ES3C35P = 1, /* Hosyond ES3C35P (320x480 QSPI) */
    EBM_PANEL_ST7789_SPI      = 2, /* Generic 1-wire SPI ST7789 (240x320) */
    EBM_PANEL_ILI9341_SPI     = 3  /* Generic 1-wire SPI ILI9341 (240x320) */
} ebm_panel_kind_t;

typedef struct {
    ebm_panel_kind_t kind;
    ebm_spi_disp_cfg_t spi;
    u16 width;
    u16 height;
    u16 col_offset;
    u16 row_offset;
} ebm_panel_t;

/* Populate verified pinout/geometry presets. */
void ebm_panel_preset_amoled18(ebm_panel_t *p);
void ebm_panel_preset_es3c35p(ebm_panel_t *p);
void ebm_panel_preset_st7789(ebm_panel_t *p, u32 cs, u32 sck, u32 mosi, i32 dc, i32 rst);
void ebm_panel_preset_ili9341(ebm_panel_t *p, u32 cs, u32 sck, u32 mosi, i32 dc, i32 rst);

/* Host-verifiable MIPI DCS CASET/RASET 4-byte coordinate encoder with panel offsets. */
void ebm_panel_encode_window(const ebm_panel_t *p, u16 x0, u16 y0, u16 x1, u16 y1,
                             u8 caset[4], u8 raset[4]);

/* Initialize bus and send the MIPI DCS panel startup sequence. */
int ebm_panel_init(const ebm_panel_t *p);

/* All of it for version 2 of the Waveshare ESP32-S3-Touch-AMOLED-1.8, with a CO5300 and a CST820: fill in p, switch the display on
 * through the I/O chip on the board's I2C bus (SDA GPIO15, SCL GPIO14) and start it. Returns 0 and leaves the pins of the display alone
 * on any other board, also on version 1: that has an SH8601, which nobody has tried here. */
int ebm_panel_start_amoled18(ebm_panel_t *p);

/* Set active rectangular window and stream RGB565 bytes via GPSPI2 + GDMA. */
int ebm_panel_push_window_dma(const ebm_panel_t *p, u16 x0, u16 y0, u16 w, u16 h,
                              const u16 *rgb565_be, ebm_gdma_tx_desc_t *descs, u32 max_descs);

/* The same without waiting for the end, so that the CPU can draw the next part into another buffer meanwhile. Call
 * ebm_spi_disp_wait_dma() before you touch these pixels or descs again or send anything else. */
int ebm_panel_start_window_dma(const ebm_panel_t *p, u16 x0, u16 y0, u16 w, u16 h,
                               const u16 *rgb565_be, ebm_gdma_tx_desc_t *descs, u32 max_descs);

/* Adjust CO5300 panel brightness (MIPI DCS 0x51). */
int ebm_panel_set_brightness(const ebm_panel_t *p, u8 level);

#endif
