/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Portable C99 RGB565 rasterizer with clipping, tilemaps, font rendering, and S3 PIE dispatch. */
#include "ebm_gfx.h"

void ebm_gfx_pie_enable(void)
{
#if defined(S3) && !defined(EBM_HOST)
    u32 cp = 0u;
    __asm__ volatile ("rsr.cpenable %0" : "=a"(cp));
    __asm__ volatile ("wsr.cpenable %0; rsync" :: "a"(cp | 9u) : "memory");
#endif
}

int ebm_fb_init(ebm_fb_t *fb, u16 *pixels, i32 w, i32 h, i32 stride)
{
    if (!fb || !pixels || w <= 0 || h <= 0 || stride < w) return 0;
    fb->pixels = pixels;
    fb->width = w;
    fb->height = h;
    fb->stride = stride;
    fb->origin_x = 0;
    fb->origin_y = 0;
    return 1;
}

int ebm_strip_init(ebm_strip_t *st, u16 *buf0, u16 *buf1, i32 full_w, i32 full_h, i32 strip_h)
{
    if (!st || !buf0 || !buf1 || full_w <= 0 || full_h <= 0 || strip_h <= 0) return 0;
    st->buf[0] = buf0;
    st->buf[1] = buf1;
    st->full_w = full_w;
    st->full_h = full_h;
    st->strip_h = strip_h;
    st->cur_y = 0;
    st->active_idx = 0u;
    return 1;
}

void ebm_strip_reset(ebm_strip_t *st)
{
    if (!st) return;
    st->cur_y = 0;
    st->active_idx = 0u;
}

int ebm_strip_next(ebm_strip_t *st, ebm_fb_t *out_fb, u32 *out_buf_idx)
{
    if (!st || !out_fb || st->cur_y >= st->full_h) return 0;
    i32 rem = st->full_h - st->cur_y;
    i32 h = (rem < st->strip_h) ? rem : st->strip_h;
    u32 idx = st->active_idx & 1u;
    out_fb->pixels = st->buf[idx];
    out_fb->width = st->full_w;
    out_fb->height = h;
    out_fb->stride = st->full_w;
    out_fb->origin_x = 0;
    out_fb->origin_y = st->cur_y;
    if (out_buf_idx) *out_buf_idx = idx;
    st->cur_y += h;
    st->active_idx = idx ^ 1u;
    return 1;
}

/* Clip rectangle (x, y, w, h) in virtual coordinates against fb.
 * Outputs local fb coords (lx, ly), clipped size (cw, ch), and source skip (sx0, sy0). */
static int clip_rect(const ebm_fb_t *fb, i32 x, i32 y, i32 w, i32 h,
                     i32 *lx, i32 *ly, i32 *cw, i32 *ch, i32 *sx0, i32 *sy0)
{
    if (!fb || !fb->pixels || fb->width <= 0 || fb->height <= 0 || w <= 0 || h <= 0) return 0;
    i32 rx = x - fb->origin_x;
    i32 ry = y - fb->origin_y;
    i32 skip_x = 0;
    i32 skip_y = 0;

    if (rx < 0) {
        if (-rx >= w) return 0;
        skip_x = -rx;
        w -= skip_x;
        rx = 0;
    }
    if (ry < 0) {
        if (-ry >= h) return 0;
        skip_y = -ry;
        h -= skip_y;
        ry = 0;
    }
    if (rx >= fb->width || ry >= fb->height) return 0;
    if (w > fb->width - rx) w = fb->width - rx;
    if (h > fb->height - ry) h = fb->height - ry;
    if (w <= 0 || h <= 0) return 0;

    *lx = rx;
    *ly = ry;
    *cw = w;
    *ch = h;
    *sx0 = skip_x;
    *sy0 = skip_y;
    return 1;
}

void ebm_gfx_fill_rect_scalar(ebm_fb_t *fb, i32 x, i32 y, i32 w, i32 h, u16 color)
{
    i32 lx, ly, cw, ch, sx0, sy0;
    if (!clip_rect(fb, x, y, w, h, &lx, &ly, &cw, &ch, &sx0, &sy0)) return;
    for (i32 row = 0; row < ch; ++row) {
        u16 *dst = fb->pixels + (ly + row) * fb->stride + lx;
        for (i32 col = 0; col < cw; ++col) {
            dst[col] = color;
        }
    }
}

void ebm_gfx_fill_rect(ebm_fb_t *fb, i32 x, i32 y, i32 w, i32 h, u16 color)
{
#if defined(S3) && !defined(EBM_HOST)
    i32 lx, ly, cw, ch, sx0, sy0;
    if (!clip_rect(fb, x, y, w, h, &lx, &ly, &cw, &ch, &sx0, &sy0)) return;
    u16 c_local = color;
    for (i32 row = 0; row < ch; ++row) {
        u16 *dst = fb->pixels + (ly + row) * fb->stride + lx;
        u32 rem = (u32)cw;
        while (rem > 0u && (((uptr)dst & 15u) != 0u)) {
            *dst++ = c_local;
            rem--;
        }
        u32 n8 = rem >> 3;
        if (n8 > 0u) {
            ebm_pie_fill_span(dst, n8, &c_local);
            dst += n8 << 3;
            rem &= 7u;
        }
        while (rem > 0u) {
            *dst++ = c_local;
            rem--;
        }
    }
#else
    ebm_gfx_fill_rect_scalar(fb, x, y, w, h, color);
#endif
}

void ebm_gfx_blit_opaque_scalar(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src,
                                i32 sw, i32 sh, i32 src_stride)
{
    i32 lx, ly, cw, ch, sx0, sy0;
    if (!src || src_stride < sw) return;
    if (!clip_rect(fb, dx, dy, sw, sh, &lx, &ly, &cw, &ch, &sx0, &sy0)) return;
    for (i32 row = 0; row < ch; ++row) {
        u16 *dst = fb->pixels + (ly + row) * fb->stride + lx;
        const u16 *srow = src + (sy0 + row) * src_stride + sx0;
        for (i32 col = 0; col < cw; ++col) {
            dst[col] = srow[col];
        }
    }
}

void ebm_gfx_blit_opaque(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src,
                         i32 sw, i32 sh, i32 src_stride)
{
#if defined(S3) && !defined(EBM_HOST)
    i32 lx, ly, cw, ch, sx0, sy0;
    if (!src || src_stride < sw) return;
    if (!clip_rect(fb, dx, dy, sw, sh, &lx, &ly, &cw, &ch, &sx0, &sy0)) return;
    for (i32 row = 0; row < ch; ++row) {
        u16 *dst = fb->pixels + (ly + row) * fb->stride + lx;
        const u16 *srow = src + (sy0 + row) * src_stride + sx0;
        u32 rem = (u32)cw;
        if ((((uptr)dst & 15u) == ((uptr)srow & 15u)) && rem >= 8u) {
            while (rem > 0u && (((uptr)dst & 15u) != 0u)) {
                *dst++ = *srow++;
                rem--;
            }
            u32 n8 = rem >> 3;
            if (n8 > 0u) {
                ebm_pie_blit_opaque_span(dst, srow, n8);
                dst += n8 << 3;
                srow += n8 << 3;
                rem &= 7u;
            }
        }
        if (rem >= 2u && ((((uptr)dst | (uptr)srow) & 3u) == 0u)) {
            u32 *d32 = (u32 *)dst;
            const u32 *s32 = (const u32 *)srow;
            u32 n2 = rem >> 1;
            for (u32 k = 0u; k < n2; ++k) d32[k] = s32[k];
            dst += n2 << 1;
            srow += n2 << 1;
            rem &= 1u;
        }
        while (rem > 0u) {
            *dst++ = *srow++;
            rem--;
        }
    }
#else
    ebm_gfx_blit_opaque_scalar(fb, dx, dy, src, sw, sh, src_stride);
#endif
}

void ebm_gfx_blit_colorkey_scalar(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src,
                                  i32 sw, i32 sh, i32 src_stride, u16 key)
{
    i32 lx, ly, cw, ch, sx0, sy0;
    if (!src || src_stride < sw) return;
    if (!clip_rect(fb, dx, dy, sw, sh, &lx, &ly, &cw, &ch, &sx0, &sy0)) return;
    for (i32 row = 0; row < ch; ++row) {
        u16 *dst = fb->pixels + (ly + row) * fb->stride + lx;
        const u16 *srow = src + (sy0 + row) * src_stride + sx0;
        for (i32 col = 0; col < cw; ++col) {
            u16 px = srow[col];
            if (px != key) dst[col] = px;
        }
    }
}

void ebm_gfx_blit_colorkey(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src,
                           i32 sw, i32 sh, i32 src_stride, u16 key)
{
#if defined(S3) && !defined(EBM_HOST)
    i32 lx, ly, cw, ch, sx0, sy0;
    if (!src || src_stride < sw) return;
    if (!clip_rect(fb, dx, dy, sw, sh, &lx, &ly, &cw, &ch, &sx0, &sy0)) return;
    u16 k_local = key;
    for (i32 row = 0; row < ch; ++row) {
        u16 *dst = fb->pixels + (ly + row) * fb->stride + lx;
        const u16 *srow = src + (sy0 + row) * src_stride + sx0;
        u32 rem = (u32)cw;
        if ((((uptr)dst & 15u) == ((uptr)srow & 15u)) && rem >= 8u) {
            while (rem > 0u && (((uptr)dst & 15u) != 0u)) {
                u16 px = *srow++;
                if (px != k_local) *dst = px;
                dst++;
                rem--;
            }
            u32 n8 = rem >> 3;
            if (n8 > 0u) {
                ebm_pie_blit_colorkey_span(dst, srow, n8, &k_local);
                dst += n8 << 3;
                srow += n8 << 3;
                rem &= 7u;
            }
        }
        while (rem > 0u) {
            u16 px = *srow++;
            if (px != k_local) *dst = px;
            dst++;
            rem--;
        }
    }
#else
    ebm_gfx_blit_colorkey_scalar(fb, dx, dy, src, sw, sh, src_stride, key);
#endif
}

void ebm_gfx_blend50_scalar(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src,
                            i32 sw, i32 sh, i32 src_stride)
{
    i32 lx, ly, cw, ch, sx0, sy0;
    if (!src || src_stride < sw) return;
    if (!clip_rect(fb, dx, dy, sw, sh, &lx, &ly, &cw, &ch, &sx0, &sy0)) return;
    for (i32 row = 0; row < ch; ++row) {
        u16 *dst = fb->pixels + (ly + row) * fb->stride + lx;
        const u16 *srow = src + (sy0 + row) * src_stride + sx0;
        for (i32 col = 0; col < cw; ++col) {
            dst[col] = ebm_gfx_blend50_pixel(dst[col], srow[col]);
        }
    }
}

void ebm_gfx_blend50(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src,
                     i32 sw, i32 sh, i32 src_stride)
{
#if defined(S3) && !defined(EBM_HOST)
    static const u16 blend_consts[4] = { 0x7befu, 0x0821u, 0x4000u, 0x8000u };
    i32 lx, ly, cw, ch, sx0, sy0;
    if (!src || src_stride < sw) return;
    if (!clip_rect(fb, dx, dy, sw, sh, &lx, &ly, &cw, &ch, &sx0, &sy0)) return;
    for (i32 row = 0; row < ch; ++row) {
        u16 *dst = fb->pixels + (ly + row) * fb->stride + lx;
        const u16 *srow = src + (sy0 + row) * src_stride + sx0;
        u32 rem = (u32)cw;
        if ((((uptr)dst & 15u) == ((uptr)srow & 15u)) && rem >= 8u) {
            while (rem > 0u && (((uptr)dst & 15u) != 0u)) {
                *dst = ebm_gfx_blend50_pixel(*dst, *srow);
                dst++;
                srow++;
                rem--;
            }
            u32 n8 = rem >> 3;
            if (n8 > 0u) {
                ebm_pie_blend50_span(dst, srow, n8, blend_consts);
                dst += n8 << 3;
                srow += n8 << 3;
                rem &= 7u;
            }
        }
        while (rem > 0u) {
            *dst = ebm_gfx_blend50_pixel(*dst, *srow);
            dst++;
            srow++;
            rem--;
        }
    }
#else
    ebm_gfx_blend50_scalar(fb, dx, dy, src, sw, sh, src_stride);
#endif
}

static void draw_tilemap_impl(ebm_fb_t *fb, const u8 *map, i32 map_w, i32 map_h,
                              const u16 *tileset, u32 tile_count, i32 tile_w, i32 tile_h,
                              i32 cam_x, i32 cam_y, int force_scalar)
{
    if (!fb || !fb->pixels || !map || !tileset || map_w <= 0 || map_h <= 0 ||
        tile_w <= 0 || tile_h <= 0 || tile_count == 0u) {
        return;
    }
    i32 view_x0 = fb->origin_x + cam_x;
    i32 view_y0 = fb->origin_y + cam_y;
    i32 view_x1 = view_x0 + fb->width;
    i32 view_y1 = view_y0 + fb->height;

    i32 tx0 = (view_x0 >= 0) ? (view_x0 / tile_w) : ((view_x0 - tile_w + 1) / tile_w);
    i32 ty0 = (view_y0 >= 0) ? (view_y0 / tile_h) : ((view_y0 - tile_h + 1) / tile_h);
    i32 tx1 = (view_x1 + tile_w - 1) / tile_w;
    i32 ty1 = (view_y1 + tile_h - 1) / tile_h;

    if (tx0 < 0) tx0 = 0;
    if (ty0 < 0) ty0 = 0;
    if (tx1 > map_w) tx1 = map_w;
    if (ty1 > map_h) ty1 = map_h;

    u32 tile_pixels = (u32)tile_w * (u32)tile_h;
    for (i32 ty = ty0; ty < ty1; ++ty) {
        for (i32 tx = tx0; tx < tx1; ++tx) {
            u8 tid = map[ty * map_w + tx];
            if ((u32)tid >= tile_count) continue;
            const u16 *tile = tileset + (u32)tid * tile_pixels;
            if (force_scalar) {
                ebm_gfx_blit_opaque_scalar(fb, tx * tile_w - cam_x, ty * tile_h - cam_y,
                                           tile, tile_w, tile_h, tile_w);
            } else {
                ebm_gfx_blit_opaque(fb, tx * tile_w - cam_x, ty * tile_h - cam_y,
                                    tile, tile_w, tile_h, tile_w);
            }
        }
    }
}

void ebm_gfx_draw_tilemap(ebm_fb_t *fb, const u8 *map, i32 map_w, i32 map_h,
                          const u16 *tileset, u32 tile_count, i32 tile_w, i32 tile_h,
                          i32 cam_x, i32 cam_y)
{
    draw_tilemap_impl(fb, map, map_w, map_h, tileset, tile_count, tile_w, tile_h, cam_x, cam_y, 0);
}

void ebm_gfx_draw_tilemap_scalar(ebm_fb_t *fb, const u8 *map, i32 map_w, i32 map_h,
                                 const u16 *tileset, u32 tile_count, i32 tile_w, i32 tile_h,
                                 i32 cam_x, i32 cam_y)
{
    draw_tilemap_impl(fb, map, map_w, map_h, tileset, tile_count, tile_w, tile_h, cam_x, cam_y, 1);
}

void ebm_gfx_draw_char(ebm_fb_t *fb, i32 x, i32 y, char ch, u16 fg, u16 bg, int transparent_bg)
{
    if (!fb || !fb->pixels) return;
    u32 code = (u32)(u8)ch;
    if (code < 0x20u || code > 0x7eu) code = (u32)'?';
    const u8 *glyph = ebm_font8x8[code - 0x20u];

    i32 lx, ly, cw, ch_clip, sx0, sy0;
    if (!clip_rect(fb, x, y, 8, 8, &lx, &ly, &cw, &ch_clip, &sx0, &sy0)) return;

    for (i32 row = 0; row < ch_clip; ++row) {
        u8 bits = glyph[sy0 + row];
        u16 *dst = fb->pixels + (ly + row) * fb->stride + lx;
        for (i32 col = 0; col < cw; ++col) {
            u8 bit = (u8)((bits >> (7 - (sx0 + col))) & 1u);
            if (bit) {
                dst[col] = fg;
            } else if (!transparent_bg) {
                dst[col] = bg;
            }
        }
    }
}

void ebm_gfx_draw_text(ebm_fb_t *fb, i32 x, i32 y, const char *str, u16 fg, u16 bg, int transparent_bg)
{
    if (!fb || !str) return;
    i32 cx = x;
    i32 cy = y;
    while (*str) {
        char c = *str++;
        if (c == '\n') {
            cx = x;
            cy += 8;
            continue;
        }
        ebm_gfx_draw_char(fb, cx, cy, c, fg, bg, transparent_bg);
        cx += 8;
    }
}

void ebm_gfx_draw_text_scaled(ebm_fb_t *fb, i32 x, i32 y, const char *str, i32 scale, u16 fg)
{
    if (!fb || !str || y >= fb->origin_y + fb->height || y + 8 * scale <= fb->origin_y) return;
    for (; *str; ++str, x += 8 * scale) {
        u32 code = (u32)(u8)*str - 0x20u;
        const u8 *glyph = ebm_font8x8[code < 95u ? code : (u32)('?' - 0x20)];
        for (i32 i = 0; i < 64; ++i) {
            if ((glyph[i >> 3] << (i & 7)) & 0x80) {
                ebm_gfx_fill_rect(fb, x + (i & 7) * scale, y + (i >> 3) * scale, scale, scale, fg);
            }
        }
    }
}

i32 ebm_gfx_draw_number(ebm_fb_t *fb, i32 x, i32 y, u32 value, i32 scale, u16 fg)
{
    char text[11];
    char *first = text + 10;
    *first = '\0';
    do {
        *--first = (char)('0' + value % 10u);
        value /= 10u;
    } while (value != 0u);
    ebm_gfx_draw_text_scaled(fb, x, y, first, scale, fg);
    return x + (i32)(text + 10 - first) * 8 * scale;
}

void ebm_gfx_bswap_span_scalar(u16 *pixels, u32 count)
{
    if (!pixels) return;
    for (u32 i = 0u; i < count; ++i) {
        u16 v = pixels[i];
        pixels[i] = (u16)((v >> 8) | (v << 8));
    }
}

void ebm_gfx_bswap_span(u16 *pixels, u32 count)
{
#if defined(S3) && !defined(EBM_HOST)
    if (!pixels || count == 0u) return;
    u16 *p = pixels;
    u32 rem = count;
    while (rem > 0u && (((uptr)p & 15u) != 0u)) {
        u16 v = *p;
        *p++ = (u16)((v >> 8) | (v << 8));
        rem--;
    }
    u32 n16 = rem >> 4;
    if (n16 > 0u) {
        ebm_pie_bswap16_span(p, n16);
        p += n16 << 4;
        rem &= 15u;
    }
    while (rem > 0u) {
        u16 v = *p;
        *p++ = (u16)((v >> 8) | (v << 8));
        rem--;
    }
#else
    ebm_gfx_bswap_span_scalar(pixels, count);
#endif
}
