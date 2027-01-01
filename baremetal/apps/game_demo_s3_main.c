/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Waveshare ESP32-S3-Touch-AMOLED-1.8 Real-Silicon Verification & QSPI Throughput Suite:
 *   1. Live I2C0 (SDA=15, SCL=14, 400 kHz) scan + hardware slave register reads
 *      (TCA9554 0x20, CST820 0x15 / FT3168 0x38, ES8311 0x18, AXP2101 0x34,
 *       PCF85063 0x51, QMI8658 0x6B) + absent 0x55 clean NACK negative control.
 *   2. In-memory Xtensa PIE 128-bit SIMD vs scalar C99 RGB565 SRAM benchmark
 *      (fill, blit_opaque, blit_colorkey, blend50, bswap16) + 1-LSB negative control
 *      + pure in-SRAM full 368x448 game-scene render timing.
 *   3. Physical 4-wire QSPI GPSPI2+GDMA sweep across 20 MHz, 40 MHz, and 80 MHz
 *      (80 MHz PLL_CLK_80M via SPI_MST_CLK_SEL=BIT(2)):
 *        (a) Single-core sequential 368x448 full-frame PIE render + QSPI DMA,
 *        (b) Dual-core overlapped ping-pong (CPU1 PIE render + SPSC audio concurrently
 *            with CPU0 GPSPI2+GDMA QSPI streaming, bit-exact frame-0 CRC parity proof),
 *        (c) Dirty-rect physical QSPI throughput (64x64 and 128x128 windows).
 *   4. Canonical WHO1 + EBM1 v1 CRC-32C telemetry stream + clean DONE exit.
 * Zero SDK, zero FreeRTOS, zero libgcc, zero ROM API calls. */
#include "ebm.h"
#include "ebm_types.h"
#include "ebm_spsc.h"
#include "cpu1_rt.h"
#include "gpio_hal.h"
#include "ebm_gfx.h"
#include "qspi_display.h"
#include "i2c_master.h"
#include "i2c_devices.h"
#include "ebm_audio.h"
#include "ebm_telemetry.h"

#define SCREEN_W      368u
#define SCREEN_H      448u
#define STRIP_H       32u
#define STRIP_COUNT   (SCREEN_H / STRIP_H)
#define STRIP_PIXELS  (SCREEN_W * STRIP_H)
#define NUM_SPRITES   8u
#define SPRITE_SZ     24
#define TILE_SZ       16
#define MAP_W         24
#define MAP_H         29
#define AUDIO_RING_SZ 512u
#define SWEEP_FRAMES  8u

/* 16-byte aligned double-buffered strip SRAM for PIE SIMD + GDMA QSPI TX.
 * Contiguous 2 * 23,552 = 47,104 B also hosts 128x128x2 = 32,768 B dirty-rect buffer when CPU1 is idle. */
static u16 g_strip_buf[2][STRIP_PIXELS] __attribute__((aligned(16)));
static ebm_gdma_tx_desc_t g_spi_descs[16] __attribute__((aligned(4)));

/* Static procedural tilemap, sprites, and HUD overlay assets. */
static u16 g_tileset[4u * TILE_SZ * TILE_SZ] __attribute__((aligned(16)));
static u8  g_tilemap[MAP_W * MAP_H];
static u16 g_sprite_img[2][SPRITE_SZ * SPRITE_SZ] __attribute__((aligned(16)));
static u16 g_hud_bar[SCREEN_W * 16u] __attribute__((aligned(16)));

/* Lock-free audio ring filled by CPU1 and drained by CPU0 during dual-core overlapped sweep. */
static i16 g_audio_storage[AUDIO_RING_SZ];
static ebm_spsc_i16_t g_audio_ring;

/* Recorded EBM1 telemetry blocks (9 frames x 8 i16 = 72 samples). */
static i16 g_telem[8][8];

typedef struct {
    i32 x[NUM_SPRITES];
    i32 y[NUM_SPRITES];
    u8  kind[NUM_SPRITES];
    i32 cam_x;
    i32 cam_y;
    u32 frame_idx;
} game_world_t;

/* Dual-core ping-pong synchronization (single writer per state transition). */
static volatile u32 g_slot_state[2]; /* 0 = FREE (CPU1 renders), 1 = READY (CPU0 DMAs) */
static volatile u32 g_ovl_total_frames;
static volatile u32 g_ovl_c1_sum_us;
static volatile u32 g_ovl_c1_done;

__attribute__((noinline, optimize("Os")))
static void line_p(const char *pfx, const char *key, u32 val)
{
    text(pfx);
    line(key, val);
}

__attribute__((noinline, optimize("Os")))
static void fmt_u32_dec(char *dst, u32 val)
{
    char tmp[12];
    u32 n = 0u;
    do {
        tmp[n++] = (char)('0' + (val % 10u));
        val /= 10u;
    } while (val > 0u);
    for (u32 i = 0u; i < n; ++i) dst[i] = tmp[n - 1u - i];
    dst[n] = '\0';
}

__attribute__((noinline, optimize("Os")))
static void init_assets(void)
{
    for (u32 t = 0u; t < 4u; ++t) {
        u16 *dst = &g_tileset[t * TILE_SZ * TILE_SZ];
        for (i32 y = 0; y < TILE_SZ; ++y) {
            for (i32 x = 0; x < TILE_SZ; ++x) {
                u16 c = ebm_rgb565(10u, 14u, 28u);
                if (x == 0 || y == 0) {
                    c = ebm_rgb565(22u, 36u, 64u);
                } else if (t == 1u && ((x ^ y) & 7) == 0) {
                    c = ebm_rgb565(32u, 58u, 96u);
                } else if (t == 2u && x == 8 && y == 8) {
                    c = ebm_rgb565(180u, 210u, 255u);
                } else if (t == 3u && (x + y) == 15) {
                    c = ebm_rgb565(24u, 80u, 72u);
                }
                dst[y * TILE_SZ + x] = c;
            }
        }
    }

    for (i32 y = 0; y < MAP_H; ++y) {
        for (i32 x = 0; x < MAP_W; ++x) {
            g_tilemap[y * MAP_W + x] = (u8)(((x * 3 + y * 5) ^ (x >> 1)) & 3);
        }
    }

    const u16 key = 0xf81fu;
    for (u32 k = 0u; k < 2u; ++k) {
        for (i32 y = 0; y < SPRITE_SZ; ++y) {
            for (i32 x = 0; x < SPRITE_SZ; ++x) {
                i32 dx = x - 12;
                i32 dy = y - 12;
                i32 d2 = dx * dx + dy * dy;
                u16 px = key;
                if (d2 <= 100) {
                    if (k == 0u) {
                        px = (d2 <= 36) ? ebm_rgb565(255u, 230u, 96u) : ebm_rgb565(240u, 96u, 32u);
                    } else {
                        px = (d2 <= 36) ? ebm_rgb565(180u, 255u, 240u) : ebm_rgb565(32u, 176u, 240u);
                    }
                }
                g_sprite_img[k][y * SPRITE_SZ + x] = px;
            }
        }
    }

    u16 hud_bg = ebm_rgb565(12u, 48u, 72u);
    for (u32 i = 0u; i < SCREEN_W * 16u; ++i) {
        g_hud_bar[i] = hud_bg;
    }
}

/* Deterministic frame state shared identically by single-core sequential & dual-core overlapped paths. */
__attribute__((optimize("Os")))
static void compute_world(game_world_t *w, u32 f)
{
    for (u32 i = 0u; i < NUM_SPRITES; ++i) {
        i32 px = 24 + (i32)(i * 38u) + (i32)(f * ((i & 1u) ? 4u : 2u));
        i32 py = 48 + (i32)(i * 44u) + (i32)(f * ((i & 2u) ? 2u : 4u));
        i32 max_x = (i32)SCREEN_W - SPRITE_SZ - 8;
        i32 max_y = (i32)SCREEN_H - SPRITE_SZ - 32;
        w->x[i] = 4 + (px % max_x);
        w->y[i] = 24 + (py % max_y);
        w->kind[i] = (u8)((i + (f >> 2)) & 1u);
    }
    w->cam_x = (i32)((f * 2u) & 15u); /* even column scroll matching CO5300 2x2 grid */
    w->cam_y = (i32)((f * 2u) & 15u);
    w->frame_idx = f;
}

/* Hot-path full -O2 strip renderer (tilemap + 8 colorkey sprites + blend50 HUD + text + PIE bswap16). */
__attribute__((noinline))
static void render_strip(ebm_fb_t *fb, const game_world_t *w)
{
    ebm_gfx_draw_tilemap(fb, g_tilemap, MAP_W, MAP_H, g_tileset, 4u,
                         TILE_SZ, TILE_SZ, w->cam_x, w->cam_y);
    for (u32 i = 0u; i < NUM_SPRITES; ++i) {
        ebm_gfx_blit_colorkey(fb, w->x[i], w->y[i], g_sprite_img[w->kind[i]],
                              SPRITE_SZ, SPRITE_SZ, SPRITE_SZ, 0xf81fu);
    }
    if (fb->origin_y == 0) {
        char hud[24];
        hud[0] = 'F'; hud[1] = ':';
        fmt_u32_dec(hud + 2, w->frame_idx);
        ebm_gfx_blend50(fb, 0, 0, g_hud_bar, (i32)SCREEN_W, 16, (i32)SCREEN_W);
        ebm_gfx_draw_text(fb, 8, 4, "OPEN SILICON S3 PIE",
                          ebm_rgb565(255u, 255u, 255u), 0u, 1);
        ebm_gfx_draw_text(fb, 200, 4, hud,
                          ebm_rgb565(128u, 255u, 160u), 0u, 1);
    }
    ebm_gfx_bswap_span(fb->pixels, (u32)(fb->width * fb->height));
}

/* CPU1 persistent PIE strip renderer + lock-free SPSC audio producer for dual-core ping-pong overlap. */
__attribute__((optimize("Os")))
static void cpu1_ovl_worker(void)
{
    /* Enable Xtensa PIE 128-bit SIMD coprocessor on CPU1 (CPENABLE is per-core!). */
    ebm_gfx_pie_enable();

    ebm_synth_t synth;
    ebm_synth_init(&synth, 16000u);
    ebm_synth_demo_step(&synth);
    i16 pcm_chunk[64];

    u32 total = g_ovl_total_frames;
    u32 sum_us = 0u;
    game_world_t w;

    for (u32 f = 0u; f < total; ++f) {
        compute_world(&w, f);
        if (ebm_spsc_i16_free(&g_audio_ring) >= 64u) {
            ebm_synth_render_i16(&synth, pcm_chunk, 64u);
            (void)ebm_spsc_i16_push_many(&g_audio_ring, pcm_chunk, 64u);
            if ((f & 3u) == 3u) ebm_synth_demo_step(&synth);
        }

        u32 ft0 = cycles();
        for (u32 s = 0u; s < STRIP_COUNT; ++s) {
            u32 slot = s & 1u;
            while (g_slot_state[slot] != 0u) {}
            ebm_memw();

            ebm_fb_t fb;
            ebm_fb_init(&fb, g_strip_buf[slot], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W);
            fb.origin_y = (i32)(s * STRIP_H);
            render_strip(&fb, &w);

            ebm_memw();
            g_slot_state[slot] = 1u;
            ebm_memw();
        }
        if (f >= 1u) {
            sum_us += (u32)(cycles() - ft0) / (u32)CPU_MHZ;
        }
    }

    g_ovl_c1_sum_us = sum_us;
    ebm_memw();
    g_ovl_c1_done = 1u;
    ebm_memw();
}

__attribute__((noinline, optimize("Os")))
static u32 strip0_crc(void)
{
    return ~ebm_crc32c_update(0xffffffffu, (const u8 *)g_strip_buf[0], STRIP_PIXELS * 2u);
}

__attribute__((noinline, optimize("Os")))
static int tca_read3(u32 *out_packed)
{
    u8 r0 = 0u, r1 = 0u, r3 = 0u;
    int ok = (ebm_tca9554_read_reg(EBM_I2C_ADDR_TCA9554, 0x00u, &r0) == EBM_I2C_OK &&
              ebm_tca9554_read_reg(EBM_I2C_ADDR_TCA9554, 0x01u, &r1) == EBM_I2C_OK &&
              ebm_tca9554_read_reg(EBM_I2C_ADDR_TCA9554, 0x03u, &r3) == EBM_I2C_OK);
    *out_packed = ((u32)r3 << 16) | ((u32)r1 << 8) | (u32)r0;
    return ok;
}

__attribute__((noinline, optimize("Os")))
static u32 run_one_gfx_op(u32 op, int use_pie, ebm_fb_t *fb0)
{
    if (op == 2u) ebm_gfx_fill_rect(fb0, 0, 0, (i32)SCREEN_W, (i32)STRIP_H, 0x2468u);
    else if (op == 3u) ebm_gfx_fill_rect(fb0, 0, 0, (i32)SCREEN_W, (i32)STRIP_H, 0x1234u);
    else if (op == 4u) {
        for (u32 i = 0u; i < STRIP_PIXELS; ++i) g_strip_buf[0][i] = g_strip_buf[1][i];
    }
    u32 t0 = cycles();
    for (u32 r = 0u; r < 8u; ++r) {
        if (op == 0u) {
            if (use_pie) ebm_gfx_fill_rect(fb0, 0, 0, (i32)SCREEN_W, (i32)STRIP_H, 0x1234u);
            else         ebm_gfx_fill_rect_scalar(fb0, 0, 0, (i32)SCREEN_W, (i32)STRIP_H, 0x1234u);
        } else if (op == 1u) {
            if (use_pie) ebm_gfx_blit_opaque(fb0, 0, 0, g_strip_buf[1], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W);
            else         ebm_gfx_blit_opaque_scalar(fb0, 0, 0, g_strip_buf[1], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W);
        } else if (op == 2u) {
            if (use_pie) ebm_gfx_blit_colorkey(fb0, 0, 0, g_strip_buf[1], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W, 0xf81fu);
            else         ebm_gfx_blit_colorkey_scalar(fb0, 0, 0, g_strip_buf[1], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W, 0xf81fu);
        } else if (op == 3u) {
            if (use_pie) ebm_gfx_blend50(fb0, 0, 0, g_strip_buf[1], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W);
            else         ebm_gfx_blend50_scalar(fb0, 0, 0, g_strip_buf[1], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W);
        } else {
            if (use_pie) ebm_gfx_bswap_span(g_strip_buf[0], STRIP_PIXELS);
            else         ebm_gfx_bswap_span_scalar(g_strip_buf[0], STRIP_PIXELS);
        }
        ebm_compiler_barrier();
    }
    u32 dt = cycles() - t0;
    if (op == 4u) {
        if (use_pie) ebm_gfx_bswap_span(g_strip_buf[0], STRIP_PIXELS);
        else         ebm_gfx_bswap_span_scalar(g_strip_buf[0], STRIP_PIXELS);
    }
    return dt;
}

__attribute__((noinline, optimize("Os")))
static void run_pie_sram_bench(u32 *out_all_exact, u32 *out_neg_caught,
                               u32 *out_b50_x100, u32 *out_scene_us)
{
    static const char *const k_sc[5]  = { "sc_fill_cyc", "sc_blit_cyc", "sc_ck_cyc", "sc_b50_cyc", "sc_bsw_cyc" };
    static const char *const k_pie[5] = { "pie_fill_cyc", "pie_blit_cyc", "pie_ck_cyc", "pie_b50_cyc", "pie_bsw_cyc" };
    ebm_fb_t fb0;
    ebm_fb_init(&fb0, g_strip_buf[0], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W);
    for (u32 i = 0u; i < STRIP_PIXELS; ++i) {
        u16 v = (u16)((i * 2654435761u) >> 16);
        g_strip_buf[1][i] = ((i % 7u) == 0u) ? 0xf81fu : v;
    }

    line("sram_px", STRIP_PIXELS * 8u);
    u32 all_ok = 1u, neg_ok = 0u, sc_b50 = 0u, pie_b50 = 0u;
    for (u32 op = 0u; op < 5u; ++op) {
        u32 sc_c = run_one_gfx_op(op, 0, &fb0);
        u32 c_sc = strip0_crc();
        u32 pi_c = run_one_gfx_op(op, 1, &fb0);
        u32 c_pi = strip0_crc();
        if (c_sc != c_pi) all_ok = 0u;
        line(k_sc[op], sc_c);
        line(k_pie[op], pi_c);
        if (op == 3u) {
            sc_b50 = sc_c;
            pie_b50 = pi_c;
            g_strip_buf[0][STRIP_PIXELS / 2u] ^= 1u;
            u32 nc = strip0_crc();
            g_strip_buf[0][STRIP_PIXELS / 2u] ^= 1u;
            neg_ok = (nc != c_pi) ? 1u : 0u;
        }
    }

    /* Pure in-SRAM full 368x448 game-scene render (8 frames mean, zero QSPI DMA). */
    u32 sum_scene_us = 0u;
    game_world_t w;
    for (u32 f = 1u; f <= SWEEP_FRAMES; ++f) {
        compute_world(&w, f);
        u32 ft0 = cycles();
        for (u32 s = 0u; s < STRIP_COUNT; ++s) {
            ebm_fb_t fb;
            ebm_fb_init(&fb, g_strip_buf[s & 1u], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W);
            fb.origin_y = (i32)(s * STRIP_H);
            render_strip(&fb, &w);
        }
        sum_scene_us += (u32)(cycles() - ft0) / (u32)CPU_MHZ;
    }
    u32 mean_scene_us = sum_scene_us / SWEEP_FRAMES;
    line("pie_all_exact", all_ok);
    line("pie_neg_caught", neg_ok);
    line("sram_scene_us", mean_scene_us);

    *out_all_exact = all_ok;
    *out_neg_caught = neg_ok;
    *out_b50_x100 = (pie_b50 > 0u) ? ((sc_b50 * 100u) / pie_b50) : 0u;
    *out_scene_us = mean_scene_us;
}

__attribute__((noinline, optimize("Os")))
static int log_i2c_regs(u8 addr, u8 r0, u8 r1, u8 r2, u32 n,
                        const char *k_ok, const char *k_val)
{
    if (ebm_i2c_probe(addr) != EBM_I2C_OK) {
        line(k_ok, 0u);
        return 0;
    }
    u8 v0 = 0u, v1 = 0u, v2 = 0u;
    int ok = (ebm_i2c_read_reg8(addr, r0, &v0) == EBM_I2C_OK);
    if (n >= 2u) ok = ok && (ebm_i2c_read_reg8(addr, r1, &v1) == EBM_I2C_OK);
    if (n >= 3u) ok = ok && (ebm_i2c_read_reg8(addr, r2, &v2) == EBM_I2C_OK);
    line(k_ok, (u32)ok);
    u32 packed = (u32)v0;
    if (n >= 2u) packed |= ((u32)v1 << 8);
    if (n >= 3u) packed |= ((u32)v2 << 16);
    line(k_val, packed);
    return ok;
}

__attribute__((noinline, optimize("Os")))
static void bench_dirty_rect(const ebm_panel_t *panel, const char *pfx,
                             const char *tag, u16 dim, u32 reps,
                             u32 *out_dma_us10, u32 *out_tot_us10, u32 *out_err)
{
    /* Use contiguous &g_strip_buf[0][0] (47,104 B >= 128*128*2 = 32,768 B); CPU1 is stopped. */
    u16 *buf = &g_strip_buf[0][0];
    ebm_fb_t fb;
    ebm_fb_init(&fb, buf, (i32)dim, (i32)dim, (i32)dim);

    u32 sum_dma_cyc = 0u;
    u32 sum_tot_cyc = 0u;
    u32 errs = 0u;

    for (u32 r = 0u; r < reps; ++r) {
        u32 t0 = cycles();
        ebm_gfx_fill_rect(&fb, 0, 0, (i32)dim, (i32)dim, (u16)(0x1234u + r));
        ebm_gfx_blit_colorkey(&fb, 8, 8, g_sprite_img[r & 1u], SPRITE_SZ, SPRITE_SZ, SPRITE_SZ, 0xf81fu);
        ebm_gfx_bswap_span(buf, (u32)dim * (u32)dim);
        u32 td0 = cycles();
        int dok = ebm_panel_push_window_dma(panel, 16u, 16u, dim, dim, buf, g_spi_descs, 16u);
        u32 t1 = cycles();
        if (!dok) errs++;
        sum_dma_cyc += (u32)(t1 - td0);
        sum_tot_cyc += (u32)(t1 - t0);
    }

    /* us_x10 = (sum_cyc * 10) / (reps * CPU_MHZ) */
    u32 denom = reps * (u32)CPU_MHZ;
    u32 dma_us10 = (sum_dma_cyc / (denom / 10u));
    u32 tot_us10 = (sum_tot_cyc / (denom / 10u));
    u32 fps = (tot_us10 > 0u) ? (10000000u / tot_us10) : 0u;

    text(pfx); text(tag); line("_dma_us10", dma_us10);
    text(pfx); text(tag); line("_tot_us10", tot_us10);
    text(pfx); text(tag); line("_fps", fps);
    text(pfx); text(tag); line("_err", errs);

    *out_dma_us10 = dma_us10;
    *out_tot_us10 = tot_us10;
    *out_err = errs;
}

__attribute__((optimize("Os")))
int main(void)
{
    send_log();
    u32 ts = temperature();
    line("tsens_start", ts);
    ebm_emit_who1(HF ? "ebm-gfx-amoled18-flash" : "ebm-gfx-amoled18-ram", 8388608u, 0);

    ebm_gfx_pie_enable();
    init_assets();
    ebm_spsc_i16_init(&g_audio_ring, g_audio_storage, AUDIO_RING_SZ);

    /* 1. Waveshare AMOLED 1.8 I2C0: SDA=15, SCL=14, 400 kHz. */
    line("i2c_rec_ok", (u32)ebm_i2c_bus_recover(15u, 14u));
    line("i2c_init", (ebm_i2c_init(15u, 14u, 400000u) == EBM_I2C_OK) ? 1u : 0u);

    u32 tca_pre_regs = 0u, tca_post_regs = 0u;
    int tca_pre_ok = tca_read3(&tca_pre_regs);
    ebm_i2c_err_t tca_ok = ebm_tca9554_amoled18_reset();
    int tca_post_ok = tca_read3(&tca_post_regs);
    line("tca9554_pre_ok", (u32)tca_pre_ok);
    line("tca9554_pre_regs", tca_pre_regs);
    line("tca9554_rst", (tca_ok == EBM_I2C_OK) ? 1u : 0u);
    line("tca9554_post_ok", (u32)tca_post_ok);
    line("tca9554_post_regs", tca_post_regs);

    u32 i2c_map[4]; i2c_map[0] = 0u; i2c_map[1] = 0u; i2c_map[2] = 0u; i2c_map[3] = 0u;
    u32 i2c_cnt = 0u, i2c_nack_cnt = 0u, i2c_to_cnt = 0u;
    for (u8 a = 0x08u; a <= 0x77u; ++a) {
        ebm_i2c_err_t e = ebm_i2c_probe(a);
        if (e == EBM_I2C_OK) {
            i2c_map[a >> 5] |= EBM_BIT(a & 31u);
            i2c_cnt++;
            line("i2c_addr", (u32)a);
        } else if (e == EBM_I2C_ERR_NACK) {
            i2c_nack_cnt++;
        } else {
            i2c_to_cnt++;
        }
    }
    line("i2c_found", i2c_cnt);
    line("i2c_nack_cnt", i2c_nack_cnt);
    line("i2c_to_cnt", i2c_to_cnt);
    static const char *const km[4] = { "i2c_map0", "i2c_map1", "i2c_map2", "i2c_map3" };
    for (u32 i = 0u; i < 4u; ++i) line(km[i], i2c_map[i]);

    u8 touch_addr = 0u;
    if (log_i2c_regs(EBM_I2C_ADDR_FT3168, 0xa3u, 0xa6u, 0xa8u, 3u, "ft3168_ok", "ft3168_ids")) {
        touch_addr = EBM_I2C_ADDR_FT3168;
    } else if (log_i2c_regs(EBM_I2C_ADDR_CST816, 0xa7u, 0xa8u, 0xa9u, 3u, "cst820_ok", "cst820_ids")) {
        touch_addr = EBM_I2C_ADDR_CST816;
    }
    line("touch_addr", (u32)touch_addr);
    (void)log_i2c_regs(EBM_I2C_ADDR_ES8311,   0xffu, 0xfeu, 0xfdu, 3u, "es8311_ok",   "es8311_ids");
    (void)log_i2c_regs(EBM_I2C_ADDR_AXP2101,  0x03u, 0x00u, 0x00u, 1u, "axp2101_ok",  "axp2101_id");
    (void)log_i2c_regs(EBM_I2C_ADDR_PCF85063, 0x04u, 0x00u, 0x00u, 2u, "pcf85063_ok", "pcf85063_regs");
    (void)log_i2c_regs(EBM_I2C_ADDR_QMI8658,  0x00u, 0x01u, 0x00u, 2u, "qmi8658_ok",  "qmi8658_ids");

    /* Fail-closed absent address 0x55 clean NACK negative control + post-NACK bus health check. */
    u8 dummy55 = 0xa5u;
    ebm_i2c_err_t neg55_probe = ebm_i2c_probe(0x55u);
    ebm_i2c_err_t neg55_rd    = ebm_i2c_read_reg8(0x55u, 0x00u, &dummy55);
    ebm_i2c_err_t post_tca    = ebm_i2c_probe(EBM_I2C_ADDR_TCA9554);
    u32 neg55_ok = (neg55_probe == EBM_I2C_ERR_NACK &&
                    neg55_rd    == EBM_I2C_ERR_NACK &&
                    dummy55     == 0xa5u &&
                    post_tca    == EBM_I2C_OK) ? 1u : 0u;
    line("i2c_neg55_probe", (u32)(0 - (i32)neg55_probe));
    line("i2c_neg55_rd",    (u32)(0 - (i32)neg55_rd));
    line("i2c_post_neg_tca", (post_tca == EBM_I2C_OK) ? 1u : 0u);
    line("i2c_neg55_pass", neg55_ok);

    /* Live touch read verification. */
    u32 touch_reads_ok = 0u;
    if (touch_addr != 0u) {
        ebm_touch_pt_t pt;
        for (u32 i = 0u; i < 4u; ++i) {
            if (ebm_touch_read(touch_addr, SCREEN_W, SCREEN_H, &pt) == EBM_I2C_OK) touch_reads_ok++;
        }
    }
    line("touch_reads_ok", touch_reads_ok);

    /* 2. Initialize CO5300 368x448 QSPI panel via GPSPI2 + GDMA (80 MHz PLL source). */
    ebm_panel_t panel;
    ebm_panel_preset_amoled18(&panel);
    int panel_ok = ebm_panel_init(&panel);
    line("panel_init", (u32)panel_ok);
    line("spi_clk_gate", ebm_spi_disp_clk_gate_reg());

    /* 3. In-memory PIE 128-bit SIMD vs Scalar SRAM benchmark (all 5 kernels + full scene). */
    u32 pie_all_exact = 0u, pie_neg_caught = 0u, b50_x100 = 0u, sram_scene_us = 0u;
    run_pie_sram_bench(&pie_all_exact, &pie_neg_caught, &b50_x100, &sram_scene_us);

    /* 4. Physical QSPI clock sweep: 20 MHz, 40 MHz, and 80 MHz. */
    static const u32 clk_hz[3] = { 20000000u, 40000000u, 80000000u };
    static const char *const clk_pfx[3] = { "q20_", "q40_", "q80_" };
    u32 total_audio_drained = 0u;

    for (u32 ci = 0u; ci < 3u; ++ci) {
        u32 act_hz = 0u;
        (void)ebm_spi_disp_set_clock(clk_hz[ci], &act_hz);
        const char *pfx = clk_pfx[ci];
        line_p(pfx, "clk_hz", act_hz);
        line_p(pfx, "clk_reg", ebm_spi_disp_clock_reg());

        /* (a) Single-core sequential 368x448 (frame 0 CRC warmup + 8 timed frames = 126 strips). */
        u32 seq_ok = 0u, seq_err = 0u;
        u32 sum_ren_us = 0u, sum_dma_us = 0u, sum_tot_us = 0u;
        u32 seq_crc = 0u;
        game_world_t w;

        for (u32 f = 0u; f <= SWEEP_FRAMES; ++f) {
            compute_world(&w, f);
            u32 ft0 = cycles();
            u32 rcyc = 0u, dcyc = 0u;
            u32 cacc = 0xffffffffu;
            for (u32 s = 0u; s < STRIP_COUNT; ++s) {
                u32 slot = s & 1u;
                ebm_fb_t fb;
                ebm_fb_init(&fb, g_strip_buf[slot], (i32)SCREEN_W, (i32)STRIP_H, (i32)SCREEN_W);
                fb.origin_y = (i32)(s * STRIP_H);

                u32 rt0 = cycles();
                render_strip(&fb, &w);
                rcyc += (u32)(cycles() - rt0);

                if (f == 0u) {
                    cacc = ebm_crc32c_update(cacc, (const u8 *)g_strip_buf[slot], STRIP_PIXELS * 2u);
                }

                u32 dt0 = cycles();
                int dok = ebm_panel_push_window_dma(&panel, 0u, (u16)(s * STRIP_H),
                                                    (u16)SCREEN_W, (u16)STRIP_H,
                                                    g_strip_buf[slot], g_spi_descs, 16u);
                dcyc += (u32)(cycles() - dt0);
                if (dok) seq_ok++;
                else     seq_err++;
            }
            u32 tcyc = cycles() - ft0;
            if (f == 0u) {
                seq_crc = ~cacc;
            } else {
                sum_ren_us += rcyc / (u32)CPU_MHZ;
                sum_dma_us += dcyc / (u32)CPU_MHZ;
                sum_tot_us += tcyc / (u32)CPU_MHZ;
            }
        }
        u32 seq_ren_us = sum_ren_us / SWEEP_FRAMES;
        u32 seq_dma_us = sum_dma_us / SWEEP_FRAMES;
        u32 seq_tot_us = sum_tot_us / SWEEP_FRAMES;
        u32 seq_fps100 = (seq_tot_us > 0u) ? (100000000u / seq_tot_us) : 0u;
        static const char *const k_seq[7] = { "seq_ren_us","seq_dma_us","seq_tot_us","seq_fps100","seq_ok","seq_err","seq_crc" };
        u32 v_seq[7]; v_seq[0]=seq_ren_us; v_seq[1]=seq_dma_us; v_seq[2]=seq_tot_us; v_seq[3]=seq_fps100; v_seq[4]=seq_ok; v_seq[5]=seq_err; v_seq[6]=seq_crc;
        for (u32 k = 0u; k < 7u; ++k) line_p(pfx, k_seq[k], v_seq[k]);

        /* (b) Dual-core overlapped ping-pong: CPU1 PIE render + SPSC audio || CPU0 QSPI GDMA. */
        g_slot_state[0] = 0u;
        g_slot_state[1] = 0u;
        g_ovl_total_frames = SWEEP_FRAMES + 1u;
        g_ovl_c1_sum_us = 0u;
        g_ovl_c1_done = 0u;
        ebm_memw();

        int c1_ok = ebm_cpu1_start(cpu1_ovl_worker);
        u32 ovl_ok = 0u, ovl_err = 0u;
        u32 ovl_sum_us = 0u, ovl_wait_us = 0u, ovl_crc = 0u;

        if (c1_ok) {
            for (u32 f = 0u; f <= SWEEP_FRAMES; ++f) {
                u32 ft0 = cycles();
                u32 wcyc = 0u;
                u32 cacc = 0xffffffffu;
                for (u32 s = 0u; s < STRIP_COUNT; ++s) {
                    u32 slot = s & 1u;
                    u32 wt0 = cycles();
                    while (g_slot_state[slot] == 0u) {}
                    wcyc += (u32)(cycles() - wt0);
                    ebm_memw();

                    if (f == 0u) {
                        cacc = ebm_crc32c_update(cacc, (const u8 *)g_strip_buf[slot], STRIP_PIXELS * 2u);
                    }

                    int dok = ebm_panel_push_window_dma(&panel, 0u, (u16)(s * STRIP_H),
                                                        (u16)SCREEN_W, (u16)STRIP_H,
                                                        g_strip_buf[slot], g_spi_descs, 16u);
                    if (dok) ovl_ok++;
                    else     ovl_err++;

                    ebm_memw();
                    g_slot_state[slot] = 0u;
                    ebm_memw();
                }
                u32 tcyc = cycles() - ft0;
                /* Drain lock-free audio ring produced by CPU1 between frames. */
                i16 tmp = 0;
                for (u32 a = 0u; a < 64u; ++a) {
                    if (ebm_spsc_i16_pop(&g_audio_ring, &tmp)) total_audio_drained++;
                }
                if (f == 0u) {
                    ovl_crc = ~cacc;
                } else {
                    ovl_sum_us  += tcyc / (u32)CPU_MHZ;
                    ovl_wait_us += wcyc / (u32)CPU_MHZ;
                }
            }
            while (!g_ovl_c1_done) {}
            ebm_cpu1_stop();
        }

        u32 ovl_tot_us = ovl_sum_us / SWEEP_FRAMES;
        u32 ovl_c1_us  = g_ovl_c1_sum_us / SWEEP_FRAMES;
        u32 ovl_wt_us  = ovl_wait_us / SWEEP_FRAMES;
        u32 ovl_fps100 = (ovl_tot_us > 0u) ? (100000000u / ovl_tot_us) : 0u;
        u32 crc_match  = (c1_ok && ovl_err == 0u && ovl_crc == seq_crc) ? 1u : 0u;

        static const char *const k_ovl[10] = { "c1_ok","ovl_tot_us","ovl_c1_us","ovl_wait_us","ovl_fps100","ovl_ok","ovl_err","ovl_crc","crc_match","dma_raw" };
        u32 v_ovl[10]; v_ovl[0]=(u32)c1_ok; v_ovl[1]=ovl_tot_us; v_ovl[2]=ovl_c1_us; v_ovl[3]=ovl_wt_us; v_ovl[4]=ovl_fps100;
        v_ovl[5]=ovl_ok; v_ovl[6]=ovl_err; v_ovl[7]=ovl_crc; v_ovl[8]=crc_match; v_ovl[9]=ebm_spi_disp_last_dma_raw();
        for (u32 k = 0u; k < 10u; ++k) line_p(pfx, k_ovl[k], v_ovl[k]);

        /* (c) Dirty-rect physical QSPI throughput: 64x64 (8 KiB) and 128x128 (32 KiB). */
        u32 d64_dma = 0u, d64_tot = 0u, d64_err = 0u;
        u32 d128_dma = 0u, d128_tot = 0u, d128_err = 0u;
        bench_dirty_rect(&panel, pfx, "dr64",  64u,  64u, &d64_dma,  &d64_tot,  &d64_err);
        bench_dirty_rect(&panel, pfx, "dr128", 128u, 32u, &d128_dma, &d128_tot, &d128_err);

        /* Record into EBM1 telemetry (2 frames per clock: full-frame + dirty-rect, 0 clamping). */
        u32 ti = ci * 2u;
        g_telem[ti][0] = (i16)(clk_hz[ci] / 1000000u);
        g_telem[ti][1] = (i16)(seq_ren_us);
        g_telem[ti][2] = (i16)(seq_dma_us / 10u);
        g_telem[ti][3] = (i16)(seq_tot_us / 10u);
        g_telem[ti][4] = (i16)(seq_fps100);
        g_telem[ti][5] = (i16)(ovl_tot_us / 10u);
        g_telem[ti][6] = (i16)(ovl_fps100);
        g_telem[ti][7] = (i16)(crc_match);

        g_telem[ti + 1u][0] = (i16)(clk_hz[ci] / 1000000u);
        g_telem[ti + 1u][1] = (i16)(ovl_c1_us);
        g_telem[ti + 1u][2] = (i16)(ovl_wt_us);
        g_telem[ti + 1u][3] = (i16)(d64_dma > 32767u ? 32767u : d64_dma);
        g_telem[ti + 1u][4] = (i16)(d64_tot > 32767u ? 32767u : d64_tot);
        g_telem[ti + 1u][5] = (i16)(d128_dma / 10u);
        g_telem[ti + 1u][6] = (i16)(d128_tot / 10u);
        g_telem[ti + 1u][7] = (i16)(seq_err + ovl_err + d64_err + d128_err);
    }

    /* Restore panel QSPI clock to nominal 40 MHz and put CO5300 to sleep (thermal hygiene). */
    (void)ebm_spi_disp_set_clock(40000000u, NULL);
    u8 z0 = 0u; (void)ebm_spi_disp_cmd_qspi(&panel.spi, 0x51u, &z0, 1u);
    (void)ebm_spi_disp_cmd_qspi(&panel.spi, 0x28u, NULL, 0u); /* DISPOFF */
    (void)ebm_spi_disp_cmd_qspi(&panel.spi, 0x10u, NULL, 0u); /* SLPIN */

    u32 ts_end = temperature();
    line("gdma_err_cnt", ebm_spi_disp_dma_errors());
    line("audio_produced", g_audio_ring.produced);
    line("audio_drained", total_audio_drained);
    line("audio_underruns", g_audio_ring.underruns);
    line("audio_overruns", g_audio_ring.overruns);
    line("tsens_end", ts_end);

    /* Pack SRAM PIE + I2C + thermal summary into EBM1 frames 6..8. */
    g_telem[6][0] = (i16)pie_all_exact;
    g_telem[6][1] = (i16)pie_neg_caught;
    g_telem[6][2] = (i16)b50_x100;
    g_telem[6][3] = (i16)sram_scene_us;
    g_telem[6][4] = (i16)i2c_cnt;
    g_telem[6][5] = (i16)i2c_nack_cnt;
    g_telem[6][6] = (i16)neg55_ok;
    g_telem[6][7] = (i16)touch_addr;

    g_telem[7][0] = (i16)g_audio_ring.produced;
    g_telem[7][1] = (i16)total_audio_drained;
    g_telem[7][2] = (i16)g_audio_ring.underruns;
    g_telem[7][3] = (i16)g_audio_ring.overruns;
    g_telem[7][4] = (i16)ebm_spi_disp_dma_errors();
    g_telem[7][5] = (i16)ts;
    g_telem[7][6] = (i16)ts_end;
    g_telem[7][7] = (i16)panel_ok;

    /* 5. Emit canonical EBM1 v1 CRC-32C telemetry stream (8 frames x 8 i16 = 64 samples) + CLOSE. */
    line("EBM1_BEGIN", 8u * 8u);
    ebm_stream_out_t stream;
    ebm_stream_init(&stream, ebm_serial_sink, NULL);
    for (u32 f = 0u; f < 8u; ++f) {
        (void)ebm_stream_emit_i16(&stream, g_telem[f], 8u);
    }
    (void)ebm_stream_close(&stream, 1);
    flush();

    line("DONE", ts_end);
    return 0;
}
