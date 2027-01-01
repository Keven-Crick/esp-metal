/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* QSPI/SPI display presets and MIPI DCS command sequences (CO5300, ST77922, ST7789, ILI9341). */
#include "qspi_display.h"
#include "i2c_devices.h"

void ebm_panel_preset_amoled18(ebm_panel_t *p)
{
    if (!p) return;
    /* Waveshare ESP32-S3-Touch-AMOLED-1.8 verified pinout (CO5300 368x448, col_offset=16). */
    p->kind = EBM_PANEL_CO5300_AMOLED18;
    p->spi.bus = EBM_DISP_BUS_QSPI;
    p->spi.pin_cs = 12u;
    p->spi.pin_sck = 11u;
    p->spi.pin_d0 = 4u;
    p->spi.pin_d1 = 5u;
    p->spi.pin_d2 = 6u;
    p->spi.pin_d3 = 7u;
    p->spi.pin_dc = -1;
    p->spi.pin_rst = -1; /* Reset driven via TCA9554 I2C expander at 0x20 */
    p->spi.clock_hz = 40000000u;
    p->width = 368u;
    p->height = 448u;
    p->col_offset = 16u;
    p->row_offset = 0u;
}

void ebm_panel_preset_es3c35p(ebm_panel_t *p)
{
    if (!p) return;
    /* Hosyond ES3C35P verified pinout (ST77922 320x480 QSPI). */
    p->kind = EBM_PANEL_ST77922_ES3C35P;
    p->spi.bus = EBM_DISP_BUS_QSPI;
    p->spi.pin_cs = 10u;
    p->spi.pin_sck = 12u;
    p->spi.pin_d0 = 11u;
    p->spi.pin_d1 = 13u;
    p->spi.pin_d2 = 14u;
    p->spi.pin_d3 = 9u;
    p->spi.pin_dc = -1;
    p->spi.pin_rst = -1;
    p->spi.clock_hz = 20000000u;
    p->width = 320u;
    p->height = 480u;
    p->col_offset = 0u;
    p->row_offset = 0u;
}

void ebm_panel_preset_st7789(ebm_panel_t *p, u32 cs, u32 sck, u32 mosi, i32 dc, i32 rst)
{
    if (!p) return;
    p->kind = EBM_PANEL_ST7789_SPI;
    p->spi.bus = EBM_DISP_BUS_SPI1;
    p->spi.pin_cs = cs;
    p->spi.pin_sck = sck;
    p->spi.pin_d0 = mosi;
    p->spi.pin_d1 = 0u;
    p->spi.pin_d2 = 0u;
    p->spi.pin_d3 = 0u;
    p->spi.pin_dc = dc;
    p->spi.pin_rst = rst;
    p->spi.clock_hz = 20000000u;
    p->width = 240u;
    p->height = 320u;
    p->col_offset = 0u;
    p->row_offset = 0u;
}

void ebm_panel_preset_ili9341(ebm_panel_t *p, u32 cs, u32 sck, u32 mosi, i32 dc, i32 rst)
{
    if (!p) return;
    p->kind = EBM_PANEL_ILI9341_SPI;
    p->spi.bus = EBM_DISP_BUS_SPI1;
    p->spi.pin_cs = cs;
    p->spi.pin_sck = sck;
    p->spi.pin_d0 = mosi;
    p->spi.pin_d1 = 0u;
    p->spi.pin_d2 = 0u;
    p->spi.pin_d3 = 0u;
    p->spi.pin_dc = dc;
    p->spi.pin_rst = rst;
    p->spi.clock_hz = 20000000u;
    p->width = 240u;
    p->height = 320u;
    p->col_offset = 0u;
    p->row_offset = 0u;
}

void ebm_panel_encode_window(const ebm_panel_t *p, u16 x0, u16 y0, u16 x1, u16 y1,
                             u8 caset[4], u8 raset[4])
{
    u16 cx0 = (u16)(x0 + (p ? p->col_offset : 0u));
    u16 cx1 = (u16)(x1 + (p ? p->col_offset : 0u));
    u16 ry0 = (u16)(y0 + (p ? p->row_offset : 0u));
    u16 ry1 = (u16)(y1 + (p ? p->row_offset : 0u));
    caset[0] = (u8)(cx0 >> 8);
    caset[1] = (u8)(cx0 & 0xffu);
    caset[2] = (u8)(cx1 >> 8);
    caset[3] = (u8)(cx1 & 0xffu);
    raset[0] = (u8)(ry0 >> 8);
    raset[1] = (u8)(ry0 & 0xffu);
    raset[2] = (u8)(ry1 >> 8);
    raset[3] = (u8)(ry1 & 0xffu);
}

#if !defined(EBM_HOST)
static int panel_cmd(const ebm_panel_t *p, u8 cmd, const u8 *args, u32 len)
{
    if (p->spi.bus == EBM_DISP_BUS_QSPI) {
        return ebm_spi_disp_cmd_qspi(&p->spi, cmd, args, len);
    }
    return ebm_spi_disp_cmd1(&p->spi, cmd, args, len);
}

int ebm_panel_init(const ebm_panel_t *p)
{
    if (!p) return 0;
    if (!ebm_spi_disp_init(&p->spi)) return 0;

    if (p->kind == EBM_PANEL_CO5300_AMOLED18) {
        /* Standard MIPI DCS bring-up for CO5300 QSPI AMOLED (16-bit RGB565). */
        static const u8 p_fe[1] = { 0x00u };
        static const u8 p_c4[1] = { 0x80u }; /* Enable QSPI mode */
        static const u8 p_3a[1] = { 0x55u }; /* 16-bit RGB565 */
        static const u8 p_35[1] = { 0x00u }; /* TE line on */
        static const u8 p_53[1] = { 0x20u }; /* Brightness control on */
        static const u8 p_51[1] = { 0xdcu }; /* Initial brightness 220/255 */
        static const u8 p_63[1] = { 0xffu }; /* HBM brightness */
        if (!panel_cmd(p, 0x11u, NULL, 0u)) return 0; /* SLPOUT */
        delay_us(120000);
        if (!panel_cmd(p, 0xfeu, p_fe, 1u)) return 0;
        if (!panel_cmd(p, 0xc4u, p_c4, 1u)) return 0;
        if (!panel_cmd(p, 0x3au, p_3a, 1u)) return 0;
        if (!panel_cmd(p, 0x35u, p_35, 1u)) return 0;
        if (!panel_cmd(p, 0x53u, p_53, 1u)) return 0;
        if (!panel_cmd(p, 0x51u, p_51, 1u)) return 0;
        if (!panel_cmd(p, 0x63u, p_63, 1u)) return 0;
        if (!panel_cmd(p, 0x29u, NULL, 0u)) return 0; /* DISPON */
        delay_us(20000);
        return 1;
    }

    /* Generic MIPI DCS sequence for ST77922 / ST7789 / ILI9341 (RGB565). */
    static const u8 p_3a[1] = { 0x55u };
    static const u8 p_36[1] = { 0x00u };
    if (!panel_cmd(p, 0x01u, NULL, 0u)) return 0; /* SWRESET */
    delay_us(120000);
    if (!panel_cmd(p, 0x11u, NULL, 0u)) return 0; /* SLPOUT */
    delay_us(120000);
    if (!panel_cmd(p, 0x3au, p_3a, 1u)) return 0; /* COLMOD RGB565 */
    if (!panel_cmd(p, 0x36u, p_36, 1u)) return 0; /* MADCTL */
    if (p->kind == EBM_PANEL_ST7789_SPI) {
        if (!panel_cmd(p, 0x21u, NULL, 0u)) return 0; /* INVON */
    }
    if (!panel_cmd(p, 0x29u, NULL, 0u)) return 0; /* DISPON */
    delay_us(20000);
    return 1;
}

int ebm_panel_push_window_dma(const ebm_panel_t *p, u16 x0, u16 y0, u16 w, u16 h,
                              const u16 *rgb565_be, ebm_gdma_tx_desc_t *descs, u32 max_descs)
{
    if (!p || !rgb565_be || w == 0u || h == 0u) return 0;
    u8 caset[4], raset[4];
    ebm_panel_encode_window(p, x0, y0, (u16)(x0 + w - 1u), (u16)(y0 + h - 1u), caset, raset);
    if (!panel_cmd(p, 0x2au, caset, 4u)) return 0;
    if (!panel_cmd(p, 0x2bu, raset, 4u)) return 0;
    if (p->spi.bus == EBM_DISP_BUS_SPI1) {
        if (!panel_cmd(p, 0x2cu, NULL, 0u)) return 0; /* RAMWR */
    }
    return ebm_spi_disp_push_dma(&p->spi, (const u8 *)rgb565_be,
                                 (u32)w * (u32)h * 2u, 0x2cu, descs, max_descs);
}

/* Calls no static function: one more caller changes how GCC compiles the others here, and with them the hash of
 * every verified image that links this file. */
int ebm_panel_start_window_dma(const ebm_panel_t *p, u16 x0, u16 y0, u16 w, u16 h,
                               const u16 *rgb565_be, ebm_gdma_tx_desc_t *descs, u32 max_descs)
{
    if (!p || !rgb565_be || w == 0u || h == 0u) return 0;
    const ebm_spi_disp_cfg_t *bus = &p->spi;
    u8 caset[4], raset[4];
    ebm_panel_encode_window(p, x0, y0, (u16)(x0 + w - 1u), (u16)(y0 + h - 1u), caset, raset);
    if (bus->bus == EBM_DISP_BUS_QSPI) {
        if (!ebm_spi_disp_cmd_qspi(bus, 0x2au, caset, 4u) || !ebm_spi_disp_cmd_qspi(bus, 0x2bu, raset, 4u)) return 0;
    } else {
        if (!ebm_spi_disp_cmd1(bus, 0x2au, caset, 4u) || !ebm_spi_disp_cmd1(bus, 0x2bu, raset, 4u) ||
            !ebm_spi_disp_cmd1(bus, 0x2cu, NULL, 0u)) return 0; /* RAMWR */
    }
    return ebm_spi_disp_start_dma(bus, (const u8 *)rgb565_be, (u32)w * (u32)h * 2u, 0x2cu, descs, max_descs);
}

int ebm_panel_set_brightness(const ebm_panel_t *p, u8 level)
{
    if (!p) return 0;
    return panel_cmd(p, 0x51u, &level, 1u);
}
#else
int ebm_panel_init(const ebm_panel_t *p) { (void)p; return 0; }
int ebm_panel_push_window_dma(const ebm_panel_t *p, u16 x0, u16 y0, u16 w, u16 h,
                              const u16 *rgb565_be, ebm_gdma_tx_desc_t *descs, u32 max_descs)
{ (void)p; (void)x0; (void)y0; (void)w; (void)h; (void)rgb565_be; (void)descs; (void)max_descs; return 0; }
int ebm_panel_start_window_dma(const ebm_panel_t *p, u16 x0, u16 y0, u16 w, u16 h,
                               const u16 *rgb565_be, ebm_gdma_tx_desc_t *descs, u32 max_descs)
{ (void)p; (void)x0; (void)y0; (void)w; (void)h; (void)rgb565_be; (void)descs; (void)max_descs; return 0; }
int ebm_panel_set_brightness(const ebm_panel_t *p, u8 level) { (void)p; (void)level; return 0; }
#endif

int ebm_panel_start_amoled18(ebm_panel_t *p)
{
    if (!p) return 0;
    ebm_panel_preset_amoled18(p);
    return ebm_i2c_init(15u, 14u, 400000u) == EBM_I2C_OK && ebm_tca9554_amoled18_reset() == EBM_I2C_OK &&
           ebm_i2c_probe(EBM_I2C_ADDR_FT3168) != EBM_I2C_OK && /* only version 1 has this touch chip */
           ebm_panel_init(p);
}
