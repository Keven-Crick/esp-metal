/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Bare-metal RGB565 graphics engine: portable C99 scalar core + ESP32-S3 PIE 128-bit SIMD. */
#ifndef EBM_GFX_H
#define EBM_GFX_H

#include "ebm_types.h"

/* RGB565 pixel framebuffer (full frame or scanline/tile strip). */
typedef struct {
    u16 *pixels;
    i32 width;
    i32 height;
    i32 stride;   /* row stride in pixels (>= width) */
    i32 origin_x; /* virtual world/screen X offset for strip rendering */
    i32 origin_y; /* virtual world/screen Y offset for strip rendering */
} ebm_fb_t;

/* Double-buffered horizontal strip manager (internal SRAM without PSRAM, or full PSRAM frame). */
typedef struct {
    u16 *buf[2];
    i32 full_w;
    i32 full_h;
    i32 strip_h;
    i32 cur_y;
    u32 active_idx;
} ebm_strip_t;

static inline u16 ebm_rgb565(u8 r, u8 g, u8 b)
{
    return (u16)((((u32)r & 0xf8u) << 8) | (((u32)g & 0xfcu) << 3) | ((u32)b >> 3));
}

static inline u16 ebm_rgb565_bswap(u16 c)
{
    return (u16)((c >> 8) | (c << 8));
}

/* Bit-exact 50/50 RGB565 average without channel carry bleed:
 * ((a & 0xF7DE) >> 1) + ((b & 0xF7DE) >> 1) + (a & b & 0x0821). */
static inline u16 ebm_gfx_blend50_pixel(u16 a, u16 b)
{
    return (u16)(((a & 0xf7deu) >> 1) + ((b & 0xf7deu) >> 1) + (a & b & 0x0821u));
}

/* Exact algebraic model of the ESP32-S3 PIE 128-bit blend50 sequence
 * (arithmetic 32-bit >>1, &0x7BEF, signed saturating -0x4000, +, +, ^0x8000). */
static inline u16 ebm_gfx_blend50_pie_model_pixel(u16 a, u16 b)
{
    u32 x = ((u32)a >> 1) & 0x7befu;
    u32 y = ((u32)b >> 1) & 0x7befu;
    u32 c = (u32)(a & b & 0x0821u);
    i32 sx = (i32)x - 0x4000;
    i32 sy = (i32)y - 0x4000;
    i32 sum = sx + sy;
    if (sum < -32768) sum = -32768;
    if (sum > 32767) sum = 32767;
    sum += (i32)c;
    if (sum < -32768) sum = -32768;
    if (sum > 32767) sum = 32767;
    return (u16)(((u16)(i16)sum) ^ 0x8000u);
}

/* Enable ESP32-S3 PIE coprocessor (CPENABLE |= 9). No-op on non-S3 targets. */
void ebm_gfx_pie_enable(void);

/* Initialize framebuffer descriptor. Returns 1 on valid geometry, 0 otherwise. */
int ebm_fb_init(ebm_fb_t *fb, u16 *pixels, i32 w, i32 h, i32 stride);

/* Double-buffered strip helpers. */
int ebm_strip_init(ebm_strip_t *st, u16 *buf0, u16 *buf1, i32 full_w, i32 full_h, i32 strip_h);
void ebm_strip_reset(ebm_strip_t *st);
int ebm_strip_next(ebm_strip_t *st, ebm_fb_t *out_fb, u32 *out_buf_idx);

/* Dispatched RGB565 primitives (use S3 PIE 128-bit SIMD on aligned 8-pixel spans). */
void ebm_gfx_fill_rect(ebm_fb_t *fb, i32 x, i32 y, i32 w, i32 h, u16 color);
void ebm_gfx_blit_opaque(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src, i32 sw, i32 sh, i32 src_stride);
void ebm_gfx_blit_colorkey(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src, i32 sw, i32 sh, i32 src_stride, u16 key);
void ebm_gfx_blend50(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src, i32 sw, i32 sh, i32 src_stride);

/* Forced scalar C99 primitives (for matched PIE-vs-scalar timing and bit-exact checks). */
void ebm_gfx_fill_rect_scalar(ebm_fb_t *fb, i32 x, i32 y, i32 w, i32 h, u16 color);
void ebm_gfx_blit_opaque_scalar(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src, i32 sw, i32 sh, i32 src_stride);
void ebm_gfx_blit_colorkey_scalar(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src, i32 sw, i32 sh, i32 src_stride, u16 key);
void ebm_gfx_blend50_scalar(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src, i32 sw, i32 sh, i32 src_stride);

/* Tilemap and 8x8 bitmap font renderers. */
void ebm_gfx_draw_tilemap(ebm_fb_t *fb, const u8 *map, i32 map_w, i32 map_h,
                          const u16 *tileset, u32 tile_count, i32 tile_w, i32 tile_h,
                          i32 cam_x, i32 cam_y);
void ebm_gfx_draw_tilemap_scalar(ebm_fb_t *fb, const u8 *map, i32 map_w, i32 map_h,
                                 const u16 *tileset, u32 tile_count, i32 tile_w, i32 tile_h,
                                 i32 cam_x, i32 cam_y);
void ebm_gfx_draw_char(ebm_fb_t *fb, i32 x, i32 y, char ch, u16 fg, u16 bg, int transparent_bg);
void ebm_gfx_draw_text(ebm_fb_t *fb, i32 x, i32 y, const char *str, u16 fg, u16 bg, int transparent_bg);

/* One line of text, or a number, with each dot of the font scale x scale pixels large. On a small display with 300 pixels per inch,
 * 8x8 is too small to read. The number returns the x behind its last digit. */
void ebm_gfx_draw_text_scaled(ebm_fb_t *fb, i32 x, i32 y, const char *str, i32 scale, u16 fg);
i32 ebm_gfx_draw_number(ebm_fb_t *fb, i32 x, i32 y, u32 value, i32 scale, u16 fg);

/* Byte-swap RGB565 span in place for big-endian SPI/QSPI panels. */
void ebm_gfx_bswap_span_scalar(u16 *pixels, u32 count);
void ebm_gfx_bswap_span(u16 *pixels, u32 count);

/* Compact 8x8 ASCII 0x20..0x7E glyph table (95 * 8 bytes = 760 bytes). */
extern const u8 ebm_font8x8[95][8];

#if defined(S3) && !defined(EBM_HOST)
void ebm_pie_fill_span(u16 *dst, u32 n8, const u16 *color_ptr);
void ebm_pie_blit_opaque_span(u16 *dst, const u16 *src, u32 n8);
void ebm_pie_blit_colorkey_span(u16 *dst, const u16 *src, u32 n8, const u16 *key_ptr);
void ebm_pie_bswap16_span(u16 *buf, u32 n16);
void ebm_pie_blend50_span(u16 *dst, const u16 *src, u32 n8, const u16 *consts4);
#endif

#endif
