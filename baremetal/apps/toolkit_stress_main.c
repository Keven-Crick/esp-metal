/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Unified Zero-SDK Silicon Stress App (ESP32-S3 & ESP32-C3, TARGET=ram and TARGET=flash):
 *   - ESP32-S3 Phase 1: 8 MiB OPI PSRAM @ 80 MHz DDR full-frame double-buffered RGB565 PIE SIMD
 *     vs Scalar engine benchmark at BOTH 320x480 (307,200 B/fb) and 368x448 (329,728 B/fb) with
 *     pixel-exact CRC-32C + 1-pixel fail-closed negative control, followed by live dual-core
 *     concurrent execution (CPU0 PSRAM double-buffered PIE render + CPU1 fixed-timestep physics
 *     + 4-voice fixed-point audio synth + I2S0/GDMA CH1 EOF), and mandatory MR8[2:0]=5 handoff.
 *   - ESP32-S3 & ESP32-C3 Phase 2: Simultaneous 3-channel GDMA + multi-peripheral stress in ONE
 *     integrated window (GPSPI2+GDMA CH0 40 MHz full-duplex + I2S0+GDMA CH1 16 kHz audio +
 *     APB_SARADC+GDMA CH2 50 kS/s step-wave + TG0/T0 1 kHz IRQ + HW AES-256 + HW SHA-256 +
 *     TWAI 1 Mbps self-test/filter + RMT 40 MHz WS2812B + S3 MCPWM0 50 Hz CAP0 / C3 UART1 2 Mbps
 *     + C3 I2C0 112-address open-bus scan), zero DMA collisions, exact CRCs + EBM1 proof stream. */
#include "ebm.h"
#include "ebm_types.h"
#include "gpio_hal.h"
#include "ebm_telemetry.h"
#include "spi_display.h"
#include "ebm_audio.h"
#include "crypto_hw.h"
#include "twai_hw.h"
#include "spi_uart_loop.h"
#include "rmt_hw.h"
#if defined(S3)
#include "opi_psram.h"
#include "cpu1_rt.h"
#include "ebm_gfx.h"
#else
#include "i2c_master.h"
#endif

#define ALIGN16 __attribute__((aligned(16)))

/* Shared GDMA / Peripheral Register Definitions (S3 & C3) */
#define GDMA(off) EBM_REG(0x6003f000u + (off))
#define SPI2(off) EBM_REG(0x60024000u + (off))
#define ADC(off)  EBM_REG(0x60040000u + (off))
#define RTC_R(x)  EBM_REG(0x60008000u + (x))
#define ANA_R(x)  EBM_REG(0x6000e000u + (x))
#define TWAI(off) EBM_REG(0x6002b000u + (off))

#if defined(S3)
#define SYS_CLK0      0x600c0018u
#define SYS_CLK1      0x600c001cu
#define SYS_RST0      0x600c0020u
#define SYS_RST1      0x600c0024u
#define GDMA_MISC_OFF 0x3c8u
#define GDMA_CLK_BIT  EBM_BIT(4)
/* CH0: GPSPI2 TX+RX (peri=0) */
#define CH0_IN_C0     0x000u
#define CH0_IN_C1     0x004u
#define CH0_IN_RAW    0x008u
#define CH0_IN_CLR    0x014u
#define CH0_IN_LNK    0x020u
#define CH0_IN_PER    0x048u
#define CH0_OUT_C0    0x060u
#define CH0_OUT_C1    0x064u
#define CH0_OUT_RAW   0x068u
#define CH0_OUT_CLR   0x074u
#define CH0_OUT_LNK   0x080u
#define CH0_OUT_PER   0x0a8u
#define CH0_IN_EOF    EBM_BIT(1)
#define CH0_OUT_EOF   EBM_BIT(3)
/* CH1: I2S0 TX (peri=3) */
#define CH1_OUT_RAW   0x128u
#define CH1_OUT_EOF   EBM_BIT(3)
#define CH1_OUT_ERR   EBM_BIT(2)
/* CH2: APB_SARADC RX (peri=8) */
#define CH2_IN_C0     0x180u
#define CH2_IN_C1     0x184u
#define CH2_IN_RAW    0x188u
#define CH2_IN_CLR    0x194u
#define CH2_IN_LNK    0x1a0u
#define CH2_IN_PER    0x1c8u
#define CH2_ERR_MSK   0x3dcu
#define ADC_DMA_CONF  ADC(0x6cu)
#define ADC_CLKM_CONF ADC(0x70u)
#define ADC_CH_ID     0u
#define ADC_CH_MSK    0xfu
#define ADC_UNIT_SH   17u
#define SIG_FCLK      101u
#define SIG_FQ        102u
#define SIG_FD        103u
#define SIG_FCS0      110u
#define SIG_TWAI      116u
#else /* C3 */
#define SYS_CLK0      0x600c0010u
#define SYS_CLK1      0x600c0014u
#define SYS_RST0      0x600c0018u
#define SYS_RST1      0x600c001cu
#define GDMA_MISC_OFF 0x044u
#define GDMA_CLK_BIT  EBM_BIT(3)
/* CH0: GPSPI2 TX+RX (peri=0) */
#define CH0_IN_C0     0x070u
#define CH0_IN_C1     0x074u
#define CH0_IN_RAW    0x000u
#define CH0_IN_CLR    0x00cu
#define CH0_IN_LNK    0x080u
#define CH0_IN_PER    0x0a0u
#define CH0_OUT_C0    0x0d0u
#define CH0_OUT_C1    0x0d4u
#define CH0_OUT_RAW   0x000u
#define CH0_OUT_CLR   0x00cu
#define CH0_OUT_LNK   0x0e0u
#define CH0_OUT_PER   0x100u
#define CH0_IN_EOF    EBM_BIT(1)
#define CH0_OUT_EOF   EBM_BIT(8)
/* CH1: I2S0 TX (peri=3) */
#define CH1_OUT_RAW   0x010u
#define CH1_OUT_EOF   EBM_BIT(8)
#define CH1_OUT_ERR   EBM_BIT(6)
/* CH2: APB_SARADC RX (peri=8) */
#define CH2_IN_C0     0x1f0u
#define CH2_IN_C1     0x1f4u
#define CH2_IN_RAW    0x020u
#define CH2_IN_CLR    0x02cu
#define CH2_IN_LNK    0x200u
#define CH2_IN_PER    0x220u
#define CH2_ERR_MSK   0x6a4u
#define ADC_DMA_CONF  ADC(0x50u)
#define ADC_CLKM_CONF ADC(0x54u)
#define ADC_CH_ID     4u
#define ADC_CH_MSK    0x7u
#define ADC_UNIT_SH   16u
#define SIG_FCLK      63u
#define SIG_FQ        64u
#define SIG_FD        65u
#define SIG_TWAI      74u
#define UART1(off)    EBM_REG(0x60010000u + (off))
#define SIG_U1TX      9u
#define SIG_U1RX      9u
#endif

#define ADC_EOF_SAMPS 256u
#define ADC_N_DESCS   16u
#define ADC_SPARE     2u
#define ADC_TOTAL     (ADC_N_DESCS * ADC_EOF_SAMPS) /* 4096 samples = ~81.92 ms @ 50 kS/s */

/* Shared SRAM buffers (sized cleanly for both S3 128K and C3 64K DRAM). */
static i16 g_pcm[512] ALIGN16;
static i16 g_i2s_buf[2][256] ALIGN16; /* 2 x 128 stereo frames = 512 B each */
static ebm_gdma_tx_desc_t g_i2s_desc[2] ALIGN16;

static u8 g_spi_tx[2048] ALIGN16;
static u8 g_spi_rx[2048] ALIGN16;
static ebm_loop_gdma_desc_t g_spi_txd[2] ALIGN16;
static ebm_loop_gdma_desc_t g_spi_rxd[2] ALIGN16;

static u32 g_adc_words[(ADC_N_DESCS + ADC_SPARE) * ADC_EOF_SAMPS] ALIGN16;
static ebm_loop_gdma_desc_t g_adc_desc[ADC_N_DESCS + ADC_SPARE] ALIGN16;
static i16 g_adc_ebm[1024] ALIGN16;

static u8 g_cr_a[4096] ALIGN16;
static u8 g_cr_b[1024] ALIGN16;
static u8 g_cr_c[1024] ALIGN16;
static u8 g_proof_128[128] ALIGN16;

#if defined(C3)
static u8 g_u1_tx[1024] ALIGN16;
static u8 g_u1_rx[1024] ALIGN16;
#endif

static void log_packed(const char *pfx, const char *keys_nul, const u32 *vals, u32 n)
{
    const char *p = keys_nul;
    for (u32 i = 0u; i < n; ++i) {
        text(pfx);
        field(p, vals[i]);
        newline();
        while (*p++) {}
    }
}

static inline u32 crc32c_buf(const void *buf, u32 len)
{
    return ~ebm_crc32c_update(0xffffffffu, (const u8 *)buf, len);
}

static int eq_bytes(const u8 *a, const u8 *b, u32 n)
{
    u32 d = 0u;
    for (u32 i = 0u; i < n; ++i) d |= (u32)(a[i] ^ b[i]);
    return d == 0u;
}

static void put_le32_u8(u8 *dst, u32 v)
{
    dst[0] = (u8)(v & 0xffu);
    dst[1] = (u8)((v >> 8) & 0xffu);
    dst[2] = (u8)((v >> 16) & 0xffu);
    dst[3] = (u8)((v >> 24) & 0xffu);
}

/* ==================== ESP32-S3 PHASE 1: OPI PSRAM FULL-FRAME PIE ENGINE ==================== */
#if defined(S3)

#define FB320_W     320
#define FB320_H     480
#define FB320_PX    (FB320_W * FB320_H) /* 153,600 px = 307,200 B */
#define FB320_BYTES (FB320_PX * 2u)

#define FB368_W     368
#define FB368_H     448
#define FB368_PX    (FB368_W * FB368_H) /* 164,864 px = 329,728 B */
#define FB368_BYTES (FB368_PX * 2u)

/* Non-overlapping 64 KiB-aligned double buffers inside 8 MiB OPI PSRAM (0x3C800000..0x3CFFFFFF). */
#define PSRAM_FB320_0  (EBM_OPI_BASE + 0x000000u)
#define PSRAM_FB320_1  (EBM_OPI_BASE + 0x050000u)
#define PSRAM_FB368_0  (EBM_OPI_BASE + 0x0a0000u)
#define PSRAM_FB368_1  (EBM_OPI_BASE + 0x100000u)
#define PSRAM_FB320_SC (EBM_OPI_BASE + 0x160000u)
#define PSRAM_FB368_SC (EBM_OPI_BASE + 0x1b0000u)

#define N_SPRITES   12u
#define SPR_SIZE    32
#define COLORKEY    0xf81fu

typedef struct {
    i16 x, y;
    i8  vx, vy;
} stress_spr_t;

static u16 g_tiles[4 * 16 * 16] ALIGN16;
static u8  g_map[24 * 32] ALIGN16;
static u16 g_spr_img[SPR_SIZE * SPR_SIZE] ALIGN16;
static u16 g_hud_strip[FB368_W * 16] ALIGN16;
static u16 g_comp_strip[FB368_W * 16] ALIGN16;

/* Dual-core live physics + audio state (100% internal SRAM: CPU1 never touches DCache/PSRAM). */
static volatile stress_spr_t g_c1_spr[2][N_SPRITES];
static volatile u32 g_c1_active_slot;
static volatile u32 g_c1_ready;
static volatile u32 g_c1_stop;
static volatile u32 g_c1_done;
static volatile u32 g_c1_phys_ticks;
static volatile u32 g_c1_i2s_eofs;
static volatile u32 g_c1_i2s_errs;
static volatile u32 g_c1_audio_crc;

static void init_scene_assets(void)
{
    u32 x = 0x2468ace1u;
    for (u32 t = 0u; t < 4u; ++t) {
        u16 base = (t == 0u) ? 0x0843u : (t == 1u) ? 0x10a5u : (t == 2u) ? 0x1927u : 0x2189u;
        for (u32 r = 0u; r < 16u; ++r) {
            for (u32 c = 0u; c < 16u; ++c) {
                u16 px = (r == 0u || c == 0u) ? (u16)(base + 0x0841u) : base;
                if (((r ^ c) & 3u) == 0u) px ^= 0x0421u;
                g_tiles[t * 256u + r * 16u + c] = px;
            }
        }
    }
    for (u32 i = 0u; i < 24u * 32u; ++i) {
        g_map[i] = (u8)((i + (i >> 5)) & 3u);
    }
    for (u32 r = 0u; r < SPR_SIZE; ++r) {
        for (u32 c = 0u; c < SPR_SIZE; ++c) {
            i32 dx = (i32)c - 15;
            i32 dy = (i32)r - 15;
            if (dx * dx + dy * dy > 196) {
                g_spr_img[r * SPR_SIZE + c] = COLORKEY;
            } else {
                x ^= x << 13; x ^= x >> 17; x ^= x << 5;
                u16 px = (u16)((x & 0xffffu) | 0x0420u);
                if (px == COLORKEY) px = 0xf81eu;
                g_spr_img[r * SPR_SIZE + c] = px;
            }
        }
    }
    for (u32 r = 0u; r < 16u; ++r) {
        for (u32 c = 0u; c < FB368_W; ++c) {
            g_hud_strip[r * FB368_W + c] = ebm_rgb565((u8)(24u + (r << 2)),
                                                      (u8)(48u + ((c >> 2) & 0x3fu)),
                                                      160u);
        }
    }
}

static void init_sprites(stress_spr_t *s, i32 w, i32 h)
{
    for (u32 i = 0u; i < N_SPRITES; ++i) {
        /* 8 sprites aligned to 8-px PIE spans, 4 sprites at sub-8-px offsets to test both paths. */
        i32 bx = (i32)(((i * 24u) % (u32)(w - SPR_SIZE - 8)) & ~7u);
        if (i >= 8u) bx += (i32)((i & 3u) + 1u);
        s[i].x  = (i16)bx;
        s[i].y  = (i16)(56u + ((i * 29u) % (u32)(h - 96)));
        s[i].vx = (i < 8u) ? ((i & 1u) ? 8 : -8) : ((i & 1u) ? 3 : -3);
        s[i].vy = (i & 2u) ? 4 : -4;
    }
}

static void step_sprites(stress_spr_t *s, i32 w, i32 h)
{
    for (u32 i = 0u; i < N_SPRITES; ++i) {
        i32 nx = (i32)s[i].x + (i32)s[i].vx;
        i32 ny = (i32)s[i].y + (i32)s[i].vy;
        if (nx < 0) { nx = 0; s[i].vx = (i8)(-s[i].vx); }
        if (nx > w - SPR_SIZE) { nx = w - SPR_SIZE; s[i].vx = (i8)(-s[i].vx); }
        if (ny < 48) { ny = 48; s[i].vy = (i8)(-s[i].vy); }
        if (ny > h - SPR_SIZE) { ny = h - SPR_SIZE; s[i].vy = (i8)(-s[i].vy); }
        s[i].x = (i16)nx;
        s[i].y = (i16)ny;
    }
}

static void render_scene(ebm_fb_t *fb, i32 full_w, i32 full_h,
                         u32 frame_idx, const stress_spr_t *sp, int use_pie)
{
    i32 cam_x = (i32)((frame_idx * 8u) & 63u);
    i32 cam_y = (i32)((frame_idx * 4u) & 63u);
    if (use_pie) {
        ebm_gfx_fill_rect(fb, 0, 0, full_w, full_h, 0x0842u);
        ebm_gfx_draw_tilemap(fb, g_map, 24, 32, g_tiles, 4u, 16, 16, cam_x, cam_y);
        for (u32 i = 0u; i < N_SPRITES; ++i) {
            ebm_gfx_blit_colorkey(fb, sp[i].x, sp[i].y, g_spr_img, SPR_SIZE, SPR_SIZE, SPR_SIZE, COLORKEY);
        }
        for (i32 hy = 0; hy < 48; hy += 16) {
            ebm_gfx_blend50(fb, 0, hy, g_hud_strip, full_w, 16, FB368_W);
        }
    } else {
        ebm_gfx_fill_rect_scalar(fb, 0, 0, full_w, full_h, 0x0842u);
        ebm_gfx_draw_tilemap_scalar(fb, g_map, 24, 32, g_tiles, 4u, 16, 16, cam_x, cam_y);
        for (u32 i = 0u; i < N_SPRITES; ++i) {
            ebm_gfx_blit_colorkey_scalar(fb, sp[i].x, sp[i].y, g_spr_img, SPR_SIZE, SPR_SIZE, SPR_SIZE, COLORKEY);
        }
        for (i32 hy = 0; hy < 48; hy += 16) {
            ebm_gfx_blend50_scalar(fb, 0, hy, g_hud_strip, full_w, 16, FB368_W);
        }
    }
    ebm_gfx_draw_text(fb, 16, 16, "S3 OPI PSRAM PIE", 0xffffu, 0x0000u, 1);
}

/* Cache-aware strip compositor: renders all 4 layers into zero-wait internal SRAM (16 rows = 11.5 KiB)
 * then writes the final composited strip ONCE sequentially into the full OPI PSRAM framebuffer! */
static void render_scene_strip_to_psram(u16 *psram_fb, i32 full_w, i32 full_h,
                                        u32 frame_idx, const stress_spr_t *sp, int use_pie)
{
    ebm_fb_t dst_fb;
    ebm_fb_init(&dst_fb, psram_fb, full_w, full_h, full_w);
    for (i32 sy = 0; sy < full_h; sy += 16) {
        i32 sh = (full_h - sy < 16) ? (full_h - sy) : 16;
        ebm_fb_t sfb;
        ebm_fb_init(&sfb, g_comp_strip, full_w, sh, full_w);
        sfb.origin_y = sy;
        render_scene(&sfb, full_w, full_h, frame_idx, sp, use_pie);
        if (use_pie) {
            ebm_gfx_blit_opaque(&dst_fb, 0, sy, g_comp_strip, full_w, sh, full_w);
        } else {
            ebm_gfx_blit_opaque_scalar(&dst_fb, 0, sy, g_comp_strip, full_w, sh, full_w);
        }
    }
}

typedef struct {
    u32 sc_rcyc4;
    u32 sc_wbcyc4;
    u32 pie_rcyc4;
    u32 pie_wbcyc4;
    u32 st_sc_rcyc4;
    u32 st_sc_wbcyc4;
    u32 st_pie_rcyc4;
    u32 st_pie_wbcyc4;
    u32 sc_crc;
    u32 pie_crc;
    u32 st_pie_crc;
    u32 mism;
    u32 st_mism;
    u32 neg_mism;
    u32 neg_crc;
    int ok;
} psram_bench_res_t;

static int run_psram_res_bench(i32 w, i32 h, u32 fb0_addr, u32 fb1_addr, u32 sc_ref_addr,
                               psram_bench_res_t *out)
{
    u32 nbytes = (u32)w * (u32)h * 2u;
    u32 npx = (u32)w * (u32)h;
    u16 *fb1 = (u16 *)(uptr)fb1_addr;
    u16 *sc_ref = (u16 *)(uptr)sc_ref_addr;
    stress_spr_t sp[N_SPRITES];

    /* 1. Direct-to-PSRAM Matched Scalar pass (4 double-buffered frames) */
    init_sprites(sp, w, h);
    (void)ebm_opi_dcache_sync(fb0_addr, nbytes, EBM_DCACHE_INVALIDATE);
    (void)ebm_opi_dcache_sync(fb1_addr, nbytes, EBM_DCACHE_INVALIDATE);
    (void)ebm_opi_dcache_sync(sc_ref_addr, nbytes, EBM_DCACHE_INVALIDATE);
    u32 sc_rcyc = 0u, sc_wbcyc = 0u;
    for (u32 f = 0u; f < 4u; ++f) {
        step_sprites(sp, w, h);
        u32 addr = (f == 3u) ? sc_ref_addr : ((f & 1u) ? fb1_addr : fb0_addr);
        ebm_fb_t fb;
        ebm_fb_init(&fb, (u16 *)(uptr)addr, w, h, w);
        u32 t0 = cycles();
        render_scene(&fb, w, h, f, sp, 0);
        sc_rcyc += (cycles() - t0);
        u32 tw = cycles();
        (void)ebm_opi_dcache_sync(addr, nbytes, EBM_DCACHE_WRITEBACK);
        sc_wbcyc += (cycles() - tw);
    }
    (void)ebm_opi_dcache_sync(sc_ref_addr, nbytes, EBM_DCACHE_INVALIDATE);
    u32 sc_crc = crc32c_buf(sc_ref, nbytes);

    /* 2. Direct-to-PSRAM Matched PIE pass (4 double-buffered frames) */
    init_sprites(sp, w, h);
    (void)ebm_opi_dcache_sync(fb0_addr, nbytes, EBM_DCACHE_INVALIDATE);
    (void)ebm_opi_dcache_sync(fb1_addr, nbytes, EBM_DCACHE_INVALIDATE);
    u32 pie_rcyc = 0u, pie_wbcyc = 0u;
    for (u32 f = 0u; f < 4u; ++f) {
        step_sprites(sp, w, h);
        u32 addr = (f & 1u) ? fb1_addr : fb0_addr;
        ebm_fb_t fb;
        ebm_fb_init(&fb, (u16 *)(uptr)addr, w, h, w);
        u32 t0 = cycles();
        render_scene(&fb, w, h, f, sp, 1);
        pie_rcyc += (cycles() - t0);
        u32 tw = cycles();
        (void)ebm_opi_dcache_sync(addr, nbytes, EBM_DCACHE_WRITEBACK);
        pie_wbcyc += (cycles() - tw);
    }
    (void)ebm_opi_dcache_sync(fb1_addr, nbytes, EBM_DCACHE_INVALIDATE);
    (void)ebm_opi_dcache_sync(sc_ref_addr, nbytes, EBM_DCACHE_INVALIDATE);
    u32 pie_crc = crc32c_buf(fb1, nbytes);
    u32 mism = 0u;
    for (u32 i = 0u; i < npx; ++i) {
        if (fb1[i] != sc_ref[i]) mism++;
    }

    /* 3. Cache-Aware 16-Row SRAM Strip -> Full-Frame OPI PSRAM Double-Buffer (Scalar vs PIE) */
    init_sprites(sp, w, h);
    (void)ebm_opi_dcache_sync(fb0_addr, nbytes, EBM_DCACHE_INVALIDATE);
    (void)ebm_opi_dcache_sync(fb1_addr, nbytes, EBM_DCACHE_INVALIDATE);
    u32 st_sc_rcyc = 0u, st_sc_wbcyc = 0u;
    for (u32 f = 0u; f < 4u; ++f) {
        step_sprites(sp, w, h);
        u32 addr = (f & 1u) ? fb1_addr : fb0_addr;
        u32 t0 = cycles();
        render_scene_strip_to_psram((u16 *)(uptr)addr, w, h, f, sp, 0);
        st_sc_rcyc += (cycles() - t0);
        u32 tw = cycles();
        (void)ebm_opi_dcache_sync(addr, nbytes, EBM_DCACHE_WRITEBACK);
        st_sc_wbcyc += (cycles() - tw);
    }

    init_sprites(sp, w, h);
    (void)ebm_opi_dcache_sync(fb0_addr, nbytes, EBM_DCACHE_INVALIDATE);
    (void)ebm_opi_dcache_sync(fb1_addr, nbytes, EBM_DCACHE_INVALIDATE);
    u32 st_pie_rcyc = 0u, st_pie_wbcyc = 0u;
    for (u32 f = 0u; f < 4u; ++f) {
        step_sprites(sp, w, h);
        u32 addr = (f & 1u) ? fb1_addr : fb0_addr;
        u32 t0 = cycles();
        render_scene_strip_to_psram((u16 *)(uptr)addr, w, h, f, sp, 1);
        st_pie_rcyc += (cycles() - t0);
        u32 tw = cycles();
        (void)ebm_opi_dcache_sync(addr, nbytes, EBM_DCACHE_WRITEBACK);
        st_pie_wbcyc += (cycles() - tw);
    }
    (void)ebm_opi_dcache_sync(fb1_addr, nbytes, EBM_DCACHE_INVALIDATE);
    (void)ebm_opi_dcache_sync(sc_ref_addr, nbytes, EBM_DCACHE_INVALIDATE);
    u32 st_pie_crc = crc32c_buf(fb1, nbytes);
    u32 st_mism = 0u;
    for (u32 i = 0u; i < npx; ++i) {
        if (fb1[i] != sc_ref[i]) st_mism++;
    }

    /* 4. Fail-closed 1-pixel mismatch negative control in physical OPI PSRAM! */
    fb1[npx >> 1] ^= 1u;
    (void)ebm_opi_dcache_sync(fb1_addr, nbytes, EBM_DCACHE_WRITEBACK);
    (void)ebm_opi_dcache_sync(fb1_addr, nbytes, EBM_DCACHE_INVALIDATE);
    u32 neg_crc = crc32c_buf(fb1, nbytes);
    u32 neg_mism = 0u;
    for (u32 i = 0u; i < npx; ++i) {
        if (fb1[i] != sc_ref[i]) neg_mism++;
    }
    fb1[npx >> 1] ^= 1u;
    (void)ebm_opi_dcache_sync(fb1_addr, nbytes, EBM_DCACHE_WRITEBACK);

    out->sc_rcyc4      = sc_rcyc;
    out->sc_wbcyc4     = sc_wbcyc;
    out->pie_rcyc4     = pie_rcyc;
    out->pie_wbcyc4    = pie_wbcyc;
    out->st_sc_rcyc4   = st_sc_rcyc;
    out->st_sc_wbcyc4  = st_sc_wbcyc;
    out->st_pie_rcyc4  = st_pie_rcyc;
    out->st_pie_wbcyc4 = st_pie_wbcyc;
    out->sc_crc        = sc_crc;
    out->pie_crc       = pie_crc;
    out->st_pie_crc    = st_pie_crc;
    out->mism          = mism;
    out->st_mism       = st_mism;
    out->neg_mism      = neg_mism;
    out->neg_crc       = neg_crc;
    out->ok = (mism == 0u && pie_crc == sc_crc &&
               st_mism == 0u && st_pie_crc == sc_crc &&
               neg_mism == 1u && neg_crc != sc_crc) ? 1 : 0;
    return out->ok;
}

static void copy_spr_to_vol(volatile stress_spr_t *dst, const stress_spr_t *src, u32 n)
{
    for (u32 i = 0u; i < n; ++i) {
        dst[i].x = src[i].x; dst[i].y = src[i].y;
        dst[i].vx = src[i].vx; dst[i].vy = src[i].vy;
    }
}

static void copy_spr_from_vol(stress_spr_t *dst, const volatile stress_spr_t *src, u32 n)
{
    for (u32 i = 0u; i < n; ++i) {
        dst[i].x = src[i].x; dst[i].y = src[i].y;
        dst[i].vx = src[i].vx; dst[i].vy = src[i].vy;
    }
}

static void cpu1_game_worker(void)
{
    /* Strictly internal SRAM + I2S0 + GDMA CH1: zero DCache/PSRAM touches! */
    stress_spr_t loc[N_SPRITES];
    init_sprites(loc, FB368_W, FB368_H);
    copy_spr_to_vol(g_c1_spr[0], loc, N_SPRITES);
    copy_spr_to_vol(g_c1_spr[1], loc, N_SPRITES);
    ebm_synth_t syn;
    ebm_synth_init(&syn, 16000u);
    ebm_synth_demo_step(&syn);

    u32 cur_slot = 0u;
    u32 buf_idx = 0u;
    u32 acrc = 0xffffffffu;
    u32 phys = 0u, eofs = 0u, errs = 0u;

    g_c1_active_slot = 0u;
    g_c1_ready = 1u;
    ebm_memw();

    while (!g_c1_stop) {
        /* 1. Fixed-timestep physics tick + double-buffered snapshot publication */
        step_sprites(loc, FB368_W, FB368_H);
        u32 next_slot = cur_slot ^ 1u;
        copy_spr_to_vol(g_c1_spr[next_slot], loc, N_SPRITES);
        ebm_memw();
        g_c1_active_slot = next_slot;
        cur_slot = next_slot;
        phys++;
        g_c1_phys_ticks = phys;

        /* 2. Render 128 mono synth samples -> stereo SRAM ping-pong buffer + I2S0+GDMA CH1 EOF */
        i16 mono[128];
        ebm_synth_render_i16(&syn, mono, 128u);
        acrc = ebm_crc32c_update(acrc, (const u8 *)mono, sizeof mono);
        i16 *st = g_i2s_buf[buf_idx];
        for (u32 i = 0u; i < 128u; ++i) {
            st[2u * i + 0u] = mono[i];
            st[2u * i + 1u] = mono[i];
        }
        buf_idx ^= 1u;

        u32 dma_raw = 0u;
        if (ebm_i2s_tx_submit_dma(st, 512u, g_i2s_desc, 2u, 0) &&
            ebm_i2s_tx_wait_eof(30000u, &dma_raw)) {
            eofs++;
        } else {
            errs++;
        }
        g_c1_i2s_eofs = eofs;
        g_c1_i2s_errs = errs;
        g_c1_audio_crc = ~acrc;
        ebm_memw();
    }
    g_c1_done = 1u;
    ebm_memw();
}

__attribute__((noinline))
static int run_s3_psram_phase(u32 *out_p320_crc, u32 *out_p368_crc)
{
    u32 init_mr4589 = 0u;
    int map_ok = ebm_opi_map_80mhz(&init_mr4589);
    line("opi_init_mr4589", init_mr4589);
    line("opi_map_ok", (u32)map_ok);
    if (!map_ok) {
        (void)ebm_opi_safe_handoff(NULL, NULL);
        return 0;
    }

    ebm_gfx_pie_enable();
    init_scene_assets();

    /* Phase 1A: Matched full-frame PSRAM PIE vs Scalar @ 320x480 and 368x448 */
    psram_bench_res_t r320, r368;
    int ok320 = run_psram_res_bench(FB320_W, FB320_H, PSRAM_FB320_0, PSRAM_FB320_1, PSRAM_FB320_SC, &r320);
    int ok368 = run_psram_res_bench(FB368_W, FB368_H, PSRAM_FB368_0, PSRAM_FB368_1, PSRAM_FB368_SC, &r368);
    if (out_p320_crc) *out_p320_crc = r320.pie_crc;
    if (out_p368_crc) *out_p368_crc = r368.pie_crc;

    static const char pk[] =
        "_ok=\0_sc_rcyc4=\0_sc_wbcyc4=\0_pie_rcyc4=\0_pie_wbcyc4=\0"
        "_st_sc_rcyc4=\0_st_sc_wbcyc4=\0_st_pie_rcyc4=\0_st_pie_wbcyc4=\0"
        "_sc_crc=\0_pie_crc=\0_st_pie_crc=\0_mism=\0_st_mism=\0_neg_mism=\0_neg_crc=\0";
    u32 v320[16] = {
        (u32)r320.ok, r320.sc_rcyc4, r320.sc_wbcyc4, r320.pie_rcyc4, r320.pie_wbcyc4,
        r320.st_sc_rcyc4, r320.st_sc_wbcyc4, r320.st_pie_rcyc4, r320.st_pie_wbcyc4,
        r320.sc_crc, r320.pie_crc, r320.st_pie_crc, r320.mism, r320.st_mism, r320.neg_mism, r320.neg_crc
    };
    u32 v368[16] = {
        (u32)r368.ok, r368.sc_rcyc4, r368.sc_wbcyc4, r368.pie_rcyc4, r368.pie_wbcyc4,
        r368.st_sc_rcyc4, r368.st_sc_wbcyc4, r368.st_pie_rcyc4, r368.st_pie_wbcyc4,
        r368.sc_crc, r368.pie_crc, r368.st_pie_crc, r368.mism, r368.st_mism, r368.neg_mism, r368.neg_crc
    };
    log_packed("p320", pk, v320, 16u);
    log_packed("p368", pk, v368, 16u);

    /* Phase 1B: Live Dual-Core Concurrent PSRAM Double-Buffered Engine
     * CPU0 renders 16x 320x480 + 16x 368x448 double-buffered PIE frames into PSRAM + writeback
     * while CPU1 concurrently runs sprite physics + 4-voice synth + I2S0+GDMA CH1 EOF! */
    u32 sv_p6 = EBM_REG(ebm_iomux_reg_addr(6u));
    u32 sv_p7 = EBM_REG(ebm_iomux_reg_addr(7u));
    u32 sv_p17 = EBM_REG(ebm_iomux_reg_addr(17u));
    ebm_i2s_cfg_t icfg;
    icfg.sample_rate_hz = 16000u;
    icfg.pin_bck = 6u; icfg.pin_ws = 7u; icfg.pin_dout = 17u; icfg.pin_mclk = -1;
    int i2s_ok = ebm_i2s_tx_init(&icfg);

    g_c1_ready = 0u; g_c1_stop = 0u; g_c1_done = 0u;
    g_c1_phys_ticks = 0u; g_c1_i2s_eofs = 0u; g_c1_i2s_errs = 0u; g_c1_audio_crc = 0u;
    ebm_memw();
    int c1_up = i2s_ok ? ebm_cpu1_start(cpu1_game_worker) : 0;
    u32 tw0 = cycles();
    while (c1_up && !g_c1_ready && (u32)(cycles() - tw0) < 100000u * (u32)CPU_MHZ) {}

    u32 dc_t0 = cycles();
    u32 dc_frames = 0u;
    if (c1_up && g_c1_ready) {
        stress_spr_t snap[N_SPRITES];
        for (u32 f = 0u; f < 16u; ++f) {
            u32 sl = g_c1_active_slot & 1u;
            copy_spr_from_vol(snap, g_c1_spr[sl], N_SPRITES);
            u32 addr = (f & 1u) ? PSRAM_FB320_1 : PSRAM_FB320_0;
            render_scene_strip_to_psram((u16 *)(uptr)addr, FB320_W, FB320_H, f, snap, 1);
            (void)ebm_opi_dcache_sync(addr, FB320_BYTES, EBM_DCACHE_WRITEBACK);
            dc_frames++;
        }
        for (u32 f = 0u; f < 16u; ++f) {
            u32 sl = g_c1_active_slot & 1u;
            copy_spr_from_vol(snap, g_c1_spr[sl], N_SPRITES);
            u32 addr = (f & 1u) ? PSRAM_FB368_1 : PSRAM_FB368_0;
            render_scene_strip_to_psram((u16 *)(uptr)addr, FB368_W, FB368_H, f + 16u, snap, 1);
            (void)ebm_opi_dcache_sync(addr, FB368_BYTES, EBM_DCACHE_WRITEBACK);
            dc_frames++;
        }
    }
    u32 dc_cyc = cycles() - dc_t0;
    u32 overlap_phys = g_c1_phys_ticks;
    u32 overlap_eofs = g_c1_i2s_eofs;

    /* Clean CPU1 stop + I2S0 pad restore */
    g_c1_stop = 1u;
    ebm_memw();
    tw0 = cycles();
    while (c1_up && !g_c1_done && (u32)(cycles() - tw0) < 100000u * (u32)CPU_MHZ) {}
    if (c1_up) ebm_cpu1_stop();
    ebm_i2s_tx_stop();
    ebm_gpio_out_enable(6u, 0);  EBM_REG(ebm_iomux_reg_addr(6u))  = sv_p6;
    ebm_gpio_out_enable(7u, 0);  EBM_REG(ebm_iomux_reg_addr(7u))  = sv_p7;
    ebm_gpio_out_enable(17u, 0); EBM_REG(ebm_iomux_reg_addr(17u)) = sv_p17;

    /* Re-verify final dual-core PSRAM framebuffer survives DCache invalidate + physical readback */
    (void)ebm_opi_dcache_sync(PSRAM_FB368_1, FB368_BYTES, EBM_DCACHE_INVALIDATE);
    u32 dc_fb_crc1 = crc32c_buf((const void *)(uptr)PSRAM_FB368_1, FB368_BYTES);
    (void)ebm_opi_dcache_sync(PSRAM_FB368_1, FB368_BYTES, EBM_DCACHE_INVALIDATE);
    u32 dc_fb_crc2 = crc32c_buf((const void *)(uptr)PSRAM_FB368_1, FB368_BYTES);

    int dc_ok = (c1_up && g_c1_done && dc_frames == 32u && overlap_phys >= 8u &&
                 overlap_eofs >= 8u && g_c1_i2s_errs == 0u &&
                 dc_fb_crc1 != 0u && dc_fb_crc1 == dc_fb_crc2) ? 1 : 0;

    static const char dck[] =
        "dc_ok=\0dc_frames=\0dc_cyc=\0dc_phys=\0dc_i2s_eof=\0dc_i2s_err=\0"
        "dc_audio_crc=\0dc_fb_crc=\0";
    u32 dcv[8] = {
        (u32)dc_ok, dc_frames, dc_cyc, overlap_phys, overlap_eofs,
        g_c1_i2s_errs, g_c1_audio_crc, dc_fb_crc1
    };
    log_packed("", dck, dcv, 8u);

    /* Mandatory APS6408L MR8[2:0]=5 (32B hybrid burst) safe handoff BEFORE Phase 2! */
    u32 final_0123 = 0u, final_4589 = 0u;
    int ho_ok = ebm_opi_safe_handoff(&final_0123, &final_4589);
    int mr8_ok = ((final_4589 & 0x00070000u) == 0x00050000u) ? 1 : 0;
    int phase1_ok = (ok320 && ok368 && dc_ok && ho_ok && mr8_ok) ? 1 : 0;
    line("psram_phase_ok", (u32)phase1_ok);
    return phase1_ok;
}
#endif /* S3 */

/* ==================== PHASE 2: CONCURRENT 3-DMA + MULTI-PERIPHERAL STRESS ==================== */

static void stress_adc_set_pull(int up)
{
#if defined(S3)
    /* GPIO1 = ADC1_CH0 (analog RTC_IO weak pull-up BIT(27) vs pull-down BIT(28)) */
    EBM_REG(0x60008488u) = EBM_BIT(19) | (up ? EBM_BIT(27) : EBM_BIT(28));
#else
    /* GPIO4 = ADC1_CH4 (IO_MUX FUN_PU BIT(8) vs FUN_PD BIT(7), IE=0) */
    EBM_REG(0x60009004u + 4u * 4u) = EBM_BIT(12) | (up ? EBM_BIT(8) : EBM_BIT(7));
#endif
}

static void spi2_ch0_arm_async(u32 len)
{
    (void)ebm_loop_build_tx_descs(g_spi_txd, 2u, (u32)(uptr)g_spi_txd, (u32)(uptr)g_spi_tx, len);
    (void)ebm_loop_build_rx_descs(g_spi_rxd, 2u, (u32)(uptr)g_spi_rxd, (u32)(uptr)g_spi_rx, len);
    for (u32 i = 0u; i < len; ++i) g_spi_rx[i] = 0xa5u;
    ebm_memw();

    /* Per-channel CH0 reset ONLY (never global GDMA reset!) */
    GDMA(CH0_IN_LNK)  = EBM_BIT(21);
    GDMA(CH0_OUT_LNK) = EBM_BIT(20);
    GDMA(CH0_IN_C0)   = EBM_BIT(0);
    ebm_memw();
    GDMA(CH0_IN_C0)   = EBM_BIT(3) | EBM_BIT(2);
    GDMA(CH0_IN_C1)   = 0u;
    GDMA(CH0_IN_PER)  = 0u; /* SPI2 */
    GDMA(CH0_IN_CLR)  = 0xffffffffu;

    SPI2(0x30u) = EBM_BIT(29);
    ebm_memw();
    SPI2(0x30u) = EBM_BIT(27);
    SPI2(0x38u) = 0xffffffffu;
    ebm_memw();
    GDMA(CH0_IN_LNK) = (((u32)(uptr)g_spi_rxd) & 0xfffffu) | EBM_BIT(22);
    ebm_memw();

    GDMA(CH0_OUT_C0)  = EBM_BIT(0);
    ebm_memw();
    GDMA(CH0_OUT_C0)  = EBM_BIT(5) | EBM_BIT(4) | EBM_BIT(3);
    GDMA(CH0_OUT_C1)  = 0u;
    GDMA(CH0_OUT_PER) = 0u; /* SPI2 */
    GDMA(CH0_OUT_CLR) = 0xffffffffu;

    SPI2(0x30u) = EBM_BIT(31) | EBM_BIT(30) | EBM_BIT(27);
    ebm_memw();
    SPI2(0x30u) = EBM_BIT(28) | EBM_BIT(27);
    SPI2(0x38u) = 0xffffffffu;
    ebm_memw();
    GDMA(CH0_OUT_LNK) = (((u32)(uptr)g_spi_txd) & 0xfffffu) | EBM_BIT(21);
    ebm_memw();

    SPI2(0x10u) = EBM_BIT(28) | EBM_BIT(27) | EBM_BIT(0);
    SPI2(0x1cu) = (len * 8u) - 1u;
    SPI2(0x00u) = EBM_BIT(23);
    u32 t0 = cycles();
    while ((SPI2(0x00u) & EBM_BIT(23)) && (u32)(cycles() - t0) < 1000u * (u32)CPU_MHZ) {}
    SPI2(0x00u) = EBM_BIT(24); /* SPI_USR: non-blocking async start! */
}

static int twai_1m_selftest_step(u32 pin, u32 *out_err_cnt)
{
    u32 pa = ebm_iomux_reg_addr(pin);
    u32 sv_p = EBM_REG(pa);
    u32 sv_o = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin);
    u32 sv_i = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * SIG_TWAI);

    ebm_gpio_pad_cfg(pin, 1, 1, 2u);
    ebm_gpio_set_open_drain(pin, 0);
    ebm_gpio_route_out(pin, SIG_TWAI, 1);
    ebm_gpio_out_enable(pin, 1);
    ebm_gpio_route_in(SIG_TWAI, pin);

    EBM_REG(SYS_CLK0) |= EBM_BIT(19);
    EBM_REG(SYS_RST0) |= EBM_BIT(19);
    ebm_memw();
    EBM_REG(SYS_RST0) &= ~EBM_BIT(19);
    ebm_memw();

    int ok = 1;
    /* Pass 1: open filter (Std 0x321 + Ext 0x18DAF110); Pass 2: strict 0x321 filter (reject 0x322, pass 0x321) */
    for (u32 pass = 0u; pass < 2u; ++pass) {
        static const u8 acr_o[4] = {0u, 0u, 0u, 0u}, amr_o[4] = {0xffu, 0xffu, 0xffu, 0xffu};
        static const u8 acr_f[4] = {0x64u, 0x20u, 0u, 0u}, amr_f[4] = {0u, 0x0fu, 0xffu, 0xffu};
        const u8 *acr = pass ? acr_f : acr_o;
        const u8 *amr = pass ? amr_f : amr_o;
        TWAI(0x00u) = EBM_BIT(0) | EBM_BIT(3);
        TWAI(0x7cu) = EBM_BIT(8);
        TWAI(0x10u) = 0u;
        (void)TWAI(0x0cu);
        TWAI(0x18u) = (2u << 14) | 1u; /* 1 Mbps @ 80 MHz APB */
        TWAI(0x1cu) = (3u << 4) | 14u;
        TWAI(0x34u) = 96u; TWAI(0x38u) = 0u; TWAI(0x3cu) = 0u;
        for (u32 i = 0u; i < 4u; ++i) { TWAI(0x40u + 4u * i) = acr[i]; TWAI(0x50u + 4u * i) = amr[i]; }
        TWAI(0x00u) = EBM_BIT(2) | EBM_BIT(3); /* STM | AFM */
        ebm_memw();
        delay_us(120u);

        static const ebm_twai_frame_t frames[4] = {
            { 0x321u,      8u, 0u, 0u, { 0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88 } },
            { 0x18daf110u, 8u, 1u, 0u, { 0xde,0xad,0xbe,0xef,0xca,0xfe,0xba,0xbe } },
            { 0x322u,      8u, 0u, 0u, { 0xaa,0x55,0xaa,0x55,0x12,0x34,0x56,0x78 } },
            { 0x321u,      8u, 0u, 0u, { 0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88 } }
        };
        for (u32 k = 0u; k < 2u; ++k) {
            const ebm_twai_frame_t *f = &frames[pass * 2u + k];
            int expect_rx = !(pass == 1u && k == 0u);
            u8 tb[13], rb[13];
            ebm_twai_format_buf(f, tb);
            u32 t0 = cycles();
            while (!(TWAI(0x08u) & EBM_BIT(2)) && (u32)(cycles() - t0) < 10000u * (u32)CPU_MHZ) {}
            for (u32 i = 0u; i < 13u; ++i) TWAI(0x40u + 4u * i) = tb[i];
            ebm_memw();
            TWAI(0x04u) = EBM_BIT(4); /* SRR */
            t0 = cycles();
            while (((TWAI(0x08u) & 0x0cu) != 0x0cu) && (u32)(cycles() - t0) < 20000u * (u32)CPU_MHZ) {}
            delay_us(150u);
            u32 cnt = TWAI(0x74u) & 0x7fu;
            if (!expect_rx) {
                if (cnt != 0u) ok = 0;
            } else {
                if (cnt == 0u) { ok = 0; }
                else {
                    for (u32 i = 0u; i < 13u; ++i) rb[i] = (u8)(TWAI(0x40u + 4u * i) & 0xffu);
                    TWAI(0x04u) = EBM_BIT(2); /* RRB */
                    ebm_twai_frame_t rx;
                    ebm_twai_parse_buf(rb, &rx);
                    if (rx.id != f->id || rx.is_ext != f->is_ext || rx.dlc != 8u ||
                        !eq_bytes(rx.data, f->data, 8u)) ok = 0;
                }
            }
        }
        u32 ec = (TWAI(0x38u) & 0xffu) | ((TWAI(0x3cu) & 0xffu) << 8);
        if (out_err_cnt) *out_err_cnt |= ec;
        if (ec != 0u) ok = 0;
    }

    TWAI(0x00u) = EBM_BIT(0);
    ebm_gpio_out_enable(pin, 0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin) = sv_o;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * SIG_TWAI) = sv_i;
    EBM_REG(pa) = sv_p;
    ebm_memw();
    return ok;
}

__attribute__((noinline))
static int run_concurrent_stress_phase(u32 *out_spi_crc, u32 *out_uart_crc,
                                       u8 out_aes_ct[16], u8 out_sha_abc[32], u8 out_sha_4k[32])
{
    /* Pre-render deterministic 4-voice audio PCM for I2S0+GDMA CH1 (synth_crc = 0xc20dc191) */
    ebm_synth_t syn;
    ebm_synth_init(&syn, 16000u);
    ebm_synth_demo_step(&syn);
    ebm_synth_render_i16(&syn, g_pcm, 512u);
    u32 synth_crc = crc32c_buf(g_pcm, sizeof g_pcm);
    for (u32 i = 0u; i < 128u; ++i) {
        g_i2s_buf[0][2u * i + 0u] = g_pcm[i];
        g_i2s_buf[0][2u * i + 1u] = g_pcm[i];
    }

    /* Pin map (ZERO pin overlap across ALL simultaneous peripherals!) */
#if defined(S3)
    const u32 pin_i2s_bck = 6u,  pin_i2s_ws = 7u,   pin_i2s_do = 17u;
    const u32 pin_spi_sck = 18u, pin_spi_cs = 38u,  pin_spi_lp = 39u;
    const u32 pin_twai    = 5u,  pin_rmt    = 2u,   pin_mp_a   = 3u;
#else
    const u32 pin_i2s_bck = 0u,  pin_i2s_ws = 1u,   pin_i2s_do = 2u;
    const u32 pin_spi_sck = 10u, pin_spi_lp = 3u;
    const u32 pin_twai    = 5u,  pin_rmt    = 6u,   pin_u1_lp  = 7u;
#endif

    /* Save all GPIO pads & matrix entries cleanly */
    u32 sv_ib = EBM_REG(ebm_iomux_reg_addr(pin_i2s_bck));
    u32 sv_iw = EBM_REG(ebm_iomux_reg_addr(pin_i2s_ws));
    u32 sv_id = EBM_REG(ebm_iomux_reg_addr(pin_i2s_do));
    u32 sv_ss = EBM_REG(ebm_iomux_reg_addr(pin_spi_sck));
    u32 sv_sl = EBM_REG(ebm_iomux_reg_addr(pin_spi_lp));
    u32 sv_so_sck = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_spi_sck);
    u32 sv_so_lp  = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_spi_lp);
    u32 sv_si_q   = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF  + 4u * SIG_FQ);
#if defined(S3)
    u32 sv_sc     = EBM_REG(ebm_iomux_reg_addr(pin_spi_cs));
    u32 sv_so_cs  = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_spi_cs);
    u32 sv_adc_p  = EBM_REG(ebm_iomux_reg_addr(1u));
    u32 sv_adc_r  = EBM_REG(0x60008488u);
    u32 sv_mp_p   = EBM_REG(ebm_iomux_reg_addr(pin_mp_a));
    u32 sv_mp_o   = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_mp_a);
    u32 sv_mp_i   = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF  + 4u * 166u);
#else
    u32 sv_adc_p  = EBM_REG(ebm_iomux_reg_addr(4u));
    u32 sv_p6     = EBM_REG(ebm_iomux_reg_addr(6u));
    u32 sv_p7     = EBM_REG(ebm_iomux_reg_addr(7u));
    u32 sv_o6     = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * 6u);
    u32 sv_o7     = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * 7u);
    u32 sv_i_u1   = EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF  + 4u * SIG_U1RX);
#endif

    /* 1. I2S0 on GDMA CH1 (peri=3); every channel below resets only itself */
    ebm_i2s_cfg_t icfg;
    icfg.sample_rate_hz = 16000u;
    icfg.pin_bck = pin_i2s_bck; icfg.pin_ws = pin_i2s_ws; icfg.pin_dout = pin_i2s_do; icfg.pin_mclk = -1;
    int i2s_init_ok = ebm_i2s_tx_init(&icfg);

    /* 2. Configure GPSPI2 (40 MHz PLL_CLK_80M, full-duplex loopback on CH0 peri=0; NO global GDMA reset!) */
    EBM_REG(SYS_CLK0) |= EBM_BIT(6) | EBM_BIT(22);
    EBM_REG(SYS_RST0) |= EBM_BIT(6) | EBM_BIT(22);
    ebm_memw();
    EBM_REG(SYS_RST0) &= ~(EBM_BIT(6) | EBM_BIT(22));
    ebm_memw();
    GDMA(GDMA_MISC_OFF) |= GDMA_CLK_BIT;
    u32 spi_actual_hz = 0u;
    SPI2(0xe8u) = EBM_BIT(2) | EBM_BIT(1) | EBM_BIT(0); /* PLL_CLK_80M = 80 MHz */
    SPI2(0x0cu) = ebm_loop_spi_clk_reg(80000000u, 40000000u, &spi_actual_hz);
    SPI2(0x08u) = 0x003c0000u;
    SPI2(0x10u) = EBM_BIT(28) | EBM_BIT(27) | EBM_BIT(0);
    SPI2(0x14u) = 0u; SPI2(0x18u) = 0u; SPI2(0x20u) = 0x3eu;
    SPI2(0x24u) = 0u; SPI2(0x28u) = 0u; SPI2(0x2cu) = 0u;
    SPI2(0x38u) = 0xffffffffu;

    ebm_gpio_pad_cfg(pin_spi_sck, 0, 0, 3u);
    ebm_gpio_route_out(pin_spi_sck, SIG_FCLK, 1);
    ebm_gpio_out_enable(pin_spi_sck, 1);
#if defined(S3)
    ebm_gpio_pad_cfg(pin_spi_cs, 0, 1, 3u);
    ebm_gpio_route_out(pin_spi_cs, SIG_FCS0, 1);
    ebm_gpio_out_enable(pin_spi_cs, 1);
#endif
    ebm_gpio_pad_cfg(pin_spi_lp, 1, 0, 3u);
    ebm_gpio_set_open_drain(pin_spi_lp, 0);
    ebm_gpio_route_out(pin_spi_lp, SIG_FD, 1);
    ebm_gpio_out_enable(pin_spi_lp, 1);
    ebm_gpio_route_in(SIG_FQ, pin_spi_lp);

    /* 3. Power on APB_SARADC + arm GDMA CH2 RX (peri=8, 50 kS/s; NO global GDMA reset!) */
    EBM_REG(SYS_CLK0) |= EBM_BIT(28);
#if defined(S3)
    EBM_REG(SYS_RST0) |= EBM_BIT(28);
    ebm_memw();
    EBM_REG(SYS_RST0) &= ~EBM_BIT(28);
    RTC_R(0x34u)  |= EBM_BIT(22);
    ANA_R(0x44u)  &= ~EBM_BIT(18);
    ANA_R(0x48u)  |= EBM_BIT(16);
    EBM_REG(0x60008904u) |= EBM_BIT(30);
    EBM_REG(0x6000883cu) = (EBM_REG(0x6000883cu) & ~(3u << 29)) | (3u << 29);
    EBM_REG(0x60008810u) |= EBM_BIT(31);
    EBM_REG(0x6000880cu) |= EBM_BIT(31) | EBM_BIT(18);
    ebm_gpio_out_enable(1u, 0);
    EBM_REG(ebm_iomux_reg_addr(1u)) = EBM_BIT(12);
#else
    RTC_R(0x34u)  |= EBM_BIT(22);
    ANA_R(0x44u)  &= ~EBM_BIT(18);
    ANA_R(0x48u)  |= EBM_BIT(16);
    RTC_R(0x11cu) = (RTC_R(0x11cu) & ~(3u << 30)) | (3u << 30);
    ebm_gpio_out_enable(4u, 0);
#endif
    stress_adc_set_pull(0);
    ADC(0x04u) &= ~EBM_BIT(24);
    ADC_DMA_CONF &= ~EBM_BIT(31);
    ADC_CLKM_CONF = (2u << 21) | EBM_BIT(20) | (1u << 8) | 15u; /* 80M / 16 = 5 MHz */
    ADC(0x0cu) = (100u << 16) | (8u << 8) | 5u;
    ebm_memw();
    delay_us(1500u);

    u32 adc_chunk_b = ADC_EOF_SAMPS * 4u;
    for (u32 i = 0u; i < (ADC_N_DESCS + ADC_SPARE) * ADC_EOF_SAMPS; ++i) g_adc_words[i] = 0xdeadbeefu;
    for (u32 i = 0u; i < ADC_N_DESCS + ADC_SPARE; ++i) {
        g_adc_desc[i].buf  = (u32)(uptr)&g_adc_words[i * ADC_EOF_SAMPS];
        g_adc_desc[i].next = (i + 1u == ADC_N_DESCS + ADC_SPARE) ? 0u : (u32)(uptr)&g_adc_desc[i + 1u];
        g_adc_desc[i].ctrl = EBM_BIT(31) | adc_chunk_b;
    }
    ebm_memw();

    GDMA(CH2_IN_C0)  = 13u; GDMA(CH2_IN_C0) = 12u;
    GDMA(CH2_IN_C1)  = EBM_BIT(12);
    GDMA(CH2_IN_PER) = 8u; /* APB_SARADC */
    GDMA(CH2_IN_CLR) = 0xffffffffu;

    u32 patt = ((ADC_CH_ID & ADC_CH_MSK) << 2) | 3u;
    ADC(0x00u) = (1u << 30) | (3u << 27) | (1u << 7) | EBM_BIT(6);
    ADC(0x18u) = patt << 18;
    ADC(0x00u) |= EBM_BIT(23); ADC(0x00u) &= ~EBM_BIT(23);
#if defined(S3)
    ADC(0x04u) = (50u << 12) | EBM_BIT(11); /* 50 kS/s */
#else
    ADC(0x04u) = (50u << 12);
#endif
    ADC_DMA_CONF = EBM_BIT(30) | ADC_EOF_SAMPS;
    ADC_DMA_CONF = ADC_EOF_SAMPS;

    /* 4. Enable HW AES-256 & SHA-256 clocks (NEVER reset GDMA!) */
    ebm_aes_hw_enable();
    ebm_sha_hw_enable();

#if defined(S3)
    /* 5a. S3: Start MCPWM0 50 Hz servo (1500 us pulse, 20 ms period) -> CAP0 on GPIO3 BEFORE loop! */
    EBM_REG(SYS_CLK0) |= EBM_BIT(17);
    EBM_REG(SYS_RST0) |= EBM_BIT(17);
    ebm_memw();
    EBM_REG(SYS_RST0) &= ~EBM_BIT(17);
    ebm_memw();
    ebm_gpio_pad_cfg(pin_mp_a, 1, 0, 2u);
    ebm_gpio_set_open_drain(pin_mp_a, 0);
    ebm_gpio_route_out(pin_mp_a, 160u, 1); /* PWM0_OUT0A */
    ebm_gpio_out_enable(pin_mp_a, 1);
    ebm_gpio_route_in(166u, pin_mp_a);     /* PWM0_CAP0_IN */
    EBM_REG(0x6001e0e8u) = EBM_BIT(0);     /* CAP_TIMER_CFG */
    EBM_REG(0x6001e000u) = 159u;           /* 160 MHz / 160 = 1 MHz */
    EBM_REG(0x6001e004u) = (20000u - 1u) << 8;
    EBM_REG(0x6001e038u) = 0u;
    EBM_REG(0x6001e03cu) = 0u;
    EBM_REG(0x6001e048u) = 0u;
    EBM_REG(0x6001e04cu) = 0u;
    EBM_REG(0x6001e050u) = (2u << 0) | (1u << 4);
    EBM_REG(0x6001e058u) = EBM_BIT(15) | EBM_BIT(16);
    EBM_REG(0x6001e040u) = 1500u;          /* 1500 us servo pulse */
    EBM_REG(0x6001e10cu) = EBM_BIT(0) | EBM_BIT(2);
    EBM_REG(0x6001e008u) = (1u << 3) | 2u; /* free run */
    EBM_REG(0x6001e0f0u) = EBM_BIT(0) | (3u << 1); /* CAP0 both edges */
    EBM_REG(0x6001e11cu) = EBM_BIT(27);
    ebm_memw();
#endif

    /* ==================== LAUNCH ALL 3 GDMA CHANNELS + TG0/T0 IRQ SIMULTANEOUSLY ==================== */
    u32 spi_prbs = 0x51a04000u;
    spi_prbs = ebm_crypto_fill_prbs(g_spi_tx, 2048u, spi_prbs);
    spi2_ch0_arm_async(2048u);

    int i2s_armed = i2s_init_ok ? ebm_i2s_tx_submit_dma(g_i2s_buf[0], 512u, g_i2s_desc, 2u, 0) : 0;

    GDMA(CH2_IN_LNK) = ((u32)(uptr)g_adc_desc & 0xfffffu) | EBM_BIT(22);
    ADC_DMA_CONF = EBM_BIT(31) | ADC_EOF_SAMPS;
    ebm_memw();

    irq_start(1000u); /* 1 kHz hardware TG0/T0 IRQ active throughout entire 3-DMA window! */
    u32 t_start = cycles();
    ADC(0x04u) |= EBM_BIT(24); /* Start APB_SARADC CH2 continuous 50 kS/s DMA! */

    /* Unified non-blocking stress loop counters */
    u32 adc_done = 0u, adc_flags = 0u;
    int adc_pull = 0;
    u32 i2s_eofs = 0u, i2s_errs = 0u;
    u32 spi_chunks = 0u, spi_mism = 0u, spi_bdesc = 0u;
    u32 spi_tx_crc = 0xffffffffu, spi_rx_crc = 0xffffffffu;
    u32 simul_3dma = 0u;

    /* Interleaved non-DMA peripheral state machine */
    u32 stage = 0u;
    int aes_ok = 0, sha_ok = 0, twai_ok = 0, rmt_ok = 0;
    u32 aes_ct_crc = 0u, twai_errs = 0u, rmt_rgb = 0u, rmt_t0h = 0u, rmt_t1h = 0u;
#if defined(S3)
    int mp_hp = 0, mp_hn = 0;
    u32 mp_tp = 0u, mp_tn = 0u, mp_cyc = 0u;
    u32 mp_hi_min = 0xffffffffu, mp_hi_max = 0u, mp_pr_min = 0xffffffffu, mp_pr_max = 0u;
#else
    int u1_active = 0, u1_done = 0, u1_ok = 0;
    u32 u1_tx_i = 0u, u1_rx_i = 0u, u1_errs = 0u, u1_tx_crc = 0u, u1_rx_crc = 0u;
    int i2c_active = 0, i2c_rec = 0, i2c_done = 0;
    u8  i2c_addr = 0x08u;
    u32 i2c_found = 0u, i2c_nack = 0u, i2c_to = 0u;
#endif

    u32 to_cyc = 350000u * (u32)CPU_MHZ; /* 350 ms hard ceiling (expected ~82 ms) */

    while (adc_done < ADC_N_DESCS) {
        if ((u32)(cycles() - t_start) >= to_cyc) break;

        /* Prove genuine hardware 3-DMA + IRQ simultaneity */
        u32 ch0_busy = (SPI2(0x00u) & EBM_BIT(24)) ? 1u : 0u;
        u32 ch1_raw  = GDMA(CH1_OUT_RAW);
        u32 ch1_busy = (i2s_armed && !(ch1_raw & CH1_OUT_EOF)) ? 1u : 0u;
        if (ch0_busy && ch1_busy && adc_done < ADC_N_DESCS && irq_count() > 0u) {
            simul_3dma++;
        }

        /* Service GDMA CH2 (APB_SARADC) */
        adc_flags |= GDMA(CH2_IN_RAW);
        if (adc_flags & CH2_ERR_MSK) break;
        if (!(g_adc_desc[adc_done].ctrl & EBM_BIT(31))) {
            adc_done++;
            if ((adc_done & 1u) == 0u && adc_done < ADC_N_DESCS) {
                adc_pull ^= 1;
                stress_adc_set_pull(adc_pull);
            }
        }

        /* Service GDMA CH1 (I2S0 16 kHz audio) */
        if (i2s_armed) {
            if (ch1_raw & CH1_OUT_ERR) {
                i2s_errs++;
                i2s_armed = 0;
            } else if (ch1_raw & CH1_OUT_EOF) {
                i2s_eofs++;
                i2s_armed = ebm_i2s_tx_submit_dma(g_i2s_buf[0], 512u, g_i2s_desc, 2u, 0);
            }
        }

        /* Service GDMA CH0 (GPSPI2 40 MHz full-duplex loopback) */
        if (!(SPI2(0x00u) & EBM_BIT(24)) &&
            (GDMA(CH0_IN_RAW) & CH0_IN_EOF) &&
            (GDMA(CH0_OUT_RAW) & CH0_OUT_EOF)) {
            ebm_memw();
            u32 st = g_spi_rxd[0].ctrl;
            if ((st & EBM_BIT(31)) || (((st >> 12) & 0xfffu) != 2048u)) spi_bdesc++;
            for (u32 i = 0u; i < 2048u; ++i) {
                if (g_spi_tx[i] != g_spi_rx[i]) spi_mism++;
            }
            spi_tx_crc = ebm_crc32c_update(spi_tx_crc, g_spi_tx, 2048u);
            spi_rx_crc = ebm_crc32c_update(spi_rx_crc, g_spi_rx, 2048u);
            spi_chunks++;
            spi_prbs = ebm_crypto_fill_prbs(g_spi_tx, 2048u, spi_prbs);
            spi2_ch0_arm_async(2048u);
        }

#if defined(S3)
        /* Poll MCPWM0 CAP0 hardware capture continuously during the 3-DMA window */
        if (EBM_REG(0x6001e114u) & EBM_BIT(27)) {
            u32 val  = EBM_REG(0x6001e0fcu);
            u32 edge = EBM_REG(0x6001e108u) & 1u;
            EBM_REG(0x6001e11cu) = EBM_BIT(27);
            if (edge == 0u) {
                if (mp_hp && mp_hn) {
                    u32 hi = mp_tn - mp_tp;
                    u32 pr = val - mp_tp;
                    if (hi < mp_hi_min) mp_hi_min = hi;
                    if (hi > mp_hi_max) mp_hi_max = hi;
                    if (pr < mp_pr_min) mp_pr_min = pr;
                    if (pr > mp_pr_max) mp_pr_max = pr;
                    mp_cyc++;
                }
                mp_tp = val; mp_hp = 1; mp_hn = 0;
            } else if (mp_hp && !mp_hn) {
                mp_tn = val; mp_hn = 1;
            }
        }
#else
        /* Service non-blocking UART1 2 Mbps FIFO loopback on C3 */
        if (u1_active) {
            u32 ust = UART1(0x1cu);
            u32 rxc = ust & 0x3ffu;
            u32 txc = (ust >> 16) & 0x3ffu;
            while (rxc > 0u && u1_rx_i < 1024u) {
                g_u1_rx[u1_rx_i++] = (u8)(UART1(0x00u) & 0xffu);
                rxc--;
            }
            while (u1_tx_i < 1024u && txc < 96u) {
                UART1(0x00u) = (u32)g_u1_tx[u1_tx_i++];
                txc++;
            }
            u1_errs |= UART1(0x04u) & (EBM_BIT(2) | EBM_BIT(3) | EBM_BIT(4));
            if (u1_rx_i >= 1024u) {
                u1_tx_crc = crc32c_buf(g_u1_tx, 1024u);
                u1_rx_crc = crc32c_buf(g_u1_rx, 1024u);
                u1_ok = (u1_errs == 0u && u1_tx_crc == u1_rx_crc && eq_bytes(g_u1_tx, g_u1_rx, 1024u)) ? 1 : 0;
                u1_active = 0;
                u1_done = 1;
                ebm_gpio_out_enable(pin_u1_lp, 0);
                EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_u1_lp) = sv_o7;
                EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * SIG_U1RX) = sv_i_u1;
                EBM_REG(ebm_iomux_reg_addr(pin_u1_lp)) = sv_p7;
            }
        }
#endif

        /* Interleaved concurrent hardware peripheral stages (executed while all 3 DMAs + IRQ are live!) */
        if (stage == 0u) {
            /* Stage 0: HW AES-256 NIST FIPS-197 Appendix C.3 ECB KAT + 1 KiB CTR encrypt/decrypt */
            u8 key[32];
            for (u32 i = 0u; i < 32u; ++i) key[i] = (u8)i;
            static const u8 pt[16] = {
                0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xaa,0xbb,0xcc,0xdd,0xee,0xff
            };
            static const u8 exp_ct[16] = {
                0x8e,0xa2,0xb7,0xca,0x51,0x67,0x45,0xbf,0xea,0xfc,0x49,0x90,0x4b,0x49,0x60,0x89
            };
            u8 dec[16];
            int k1 = ebm_aes256_hw_ecb(key, pt, out_aes_ct, 1) && eq_bytes(out_aes_ct, exp_ct, 16u);
            int k2 = ebm_aes256_hw_ecb(key, out_aes_ct, dec, 0) && eq_bytes(dec, pt, 16u);
            (void)ebm_crypto_fill_prbs(g_cr_a, 1024u, 0x12a0ae52u);
            u8 iv1[16], iv2[16];
            for (u32 i = 0u; i < 16u; ++i) { iv1[i] = (u8)(0xa0u + i); iv2[i] = iv1[i]; }
            int c1 = ebm_aes256_hw_ctr_blocks(key, iv1, g_cr_a, g_cr_b, 64u);
            int c2 = ebm_aes256_hw_ctr_blocks(key, iv2, g_cr_b, g_cr_c, 64u);
            aes_ct_crc = crc32c_buf(g_cr_b, 1024u);
            aes_ok = (k1 && k2 && c1 && c2 && eq_bytes(g_cr_a, g_cr_c, 1024u)) ? 1 : 0;
            stage = 1u;
        } else if (stage == 1u) {
            /* Stage 1: HW SHA-256 NIST FIPS-180-4 "abc" KAT + 4 KiB PRBS digest */
            static const u8 abc[3] = { 'a', 'b', 'c' };
            static const u8 exp_abc[32] = {
                0xba,0x78,0x16,0xbf,0x8f,0x01,0xcf,0xea,0x41,0x41,0x40,0xde,0x5d,0xae,0x22,0x23,
                0xb0,0x03,0x61,0xa3,0x96,0x17,0x7a,0x9c,0xb4,0x10,0xff,0x61,0xf2,0x00,0x15,0xad
            };
            int s1 = ebm_sha256_hw_oneshot(abc, 3u, out_sha_abc) && eq_bytes(out_sha_abc, exp_abc, 32u);
            /* 4 KiB PRBS via HW SHA-256 (seed 0x12a054a2, verified offline by Python hashlib.sha256) */
            u8 tmp_4k_ok = (u8)ebm_sha256_hw_prbs(0x12a054a2u, 4096u, g_cr_a, out_sha_4k);
            sha_ok = (s1 && tmp_4k_ok) ? 1 : 0;
            stage = 2u;
        } else if (stage == 2u) {
            /* Stage 2: HW TWAI 1 Mbps self-test + filter negative control on GPIO5 */
            twai_ok = twai_1m_selftest_step(pin_twai, &twai_errs);
            stage = 3u;
        } else if (stage == 3u) {
            /* Stage 3: HW RMT 40 MHz WS2812B (0xA55A3C) loopback */
            u32 tx_s[32], rx_s[32];
            u32 n_tx = ebm_rmt_ws2812_encode(0xa55a3cu, 16u, 34u, 32u, 18u, tx_s, 32u);
            u32 rx_n = 0u, iraw = 0u;
            int xf = ebm_rmt_loopback_xfer(pin_rmt, 2u, 2000u, tx_s, n_tx, rx_s, 32u, &rx_n, &iraw, 0, 0u);
            ebm_ws2812_result_t ws;
            ws.rgb24 = 0u; ws.t0h_min = 0u; ws.t1h_min = 0u;
            int dc = xf ? ebm_rmt_ws2812_decode(rx_s, rx_n, 24u, &ws) : 0;
            rmt_rgb = ws.rgb24;
            rmt_t0h = ws.t0h_min;
            rmt_t1h = ws.t1h_min;
            rmt_ok = (xf && dc && ws.rgb24 == 0xa55a3cu &&
                      ws.t0h_min == 16u && ws.t0h_max == 16u &&
                      ws.t1h_min == 32u && ws.t1h_max == 32u) ? 1 : 0;
            stage = 4u;
        }
#if defined(C3)
        else if (stage == 4u) {
            /* Stage 4 (C3): Launch non-blocking UART1 2 Mbps FIFO loopback (1,024 B PRBS on GPIO7) */
            EBM_REG(SYS_CLK0) |= EBM_BIT(5) | EBM_BIT(24);
            EBM_REG(SYS_RST0) |= EBM_BIT(5);
            ebm_memw();
            EBM_REG(SYS_RST0) &= ~EBM_BIT(5);
            ebm_memw();
            UART1(0x78u) = EBM_BIT(25) | EBM_BIT(24) | EBM_BIT(22) | (1u << 20);
            u32 di = 0u, df = 0u;
            ebm_loop_uart_baud_div(80000000u, 2000000u, &di, &df);
            UART1(0x14u) = (df << 20) | (di & 0xfffu);
            u32 c0 = EBM_BIT(28) | (1u << 4) | (3u << 2);
            UART1(0x20u) = c0 | EBM_BIT(18) | EBM_BIT(17);
            ebm_memw();
            UART1(0x20u) = c0;
            UART1(0x24u) = 0u;
            UART1(0x10u) = 0xffffffffu;
            UART1(0x80u) |= EBM_BIT(31);
            while (UART1(0x80u) & EBM_BIT(31)) {}
            ebm_gpio_pad_cfg(pin_u1_lp, 1, 1, 2u);
            ebm_gpio_set_open_drain(pin_u1_lp, 0);
            ebm_gpio_route_out(pin_u1_lp, SIG_U1TX, 1);
            ebm_gpio_out_enable(pin_u1_lp, 1);
            ebm_gpio_route_in(SIG_U1RX, pin_u1_lp);
            delay_us(100u);
            UART1(0x10u) = 0xffffffffu;
            (void)ebm_crypto_fill_prbs(g_u1_tx, 1024u, 0x12a0ba0du);
            u1_active = 1;
            stage = 5u;
        } else if (stage == 5u && u1_done) {
            /* Stage 5 (C3): Init I2C0 @ 400 kHz on GPIO6/7 after RMT/UART1 finished & scan 0x08..0x77 */
            i2c_rec = ebm_i2c_bus_recover(6u, 7u);
            if (ebm_i2c_init(6u, 7u, 400000u) == EBM_I2C_OK) {
                i2c_active = 1;
                i2c_addr = 0x08u;
            }
            stage = 6u;
        } else if (stage == 6u && i2c_active) {
            for (u32 step = 0u; step < 2u && i2c_active; ++step) {
                ebm_i2c_err_t e = ebm_i2c_probe(i2c_addr);
                if (e == EBM_I2C_OK) i2c_found++;
                else if (e == EBM_I2C_ERR_NACK) i2c_nack++;
                else if (e == EBM_I2C_ERR_TIMEOUT) i2c_to++;
                if (i2c_addr == 0x77u) {
                    i2c_active = 0;
                    i2c_done = 1;
                    ebm_gpio_out_enable(6u, 0); EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * 6u) = sv_o6;
                    ebm_gpio_out_enable(7u, 0); EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * 7u) = sv_o7;
                    EBM_REG(ebm_iomux_reg_addr(6u)) = sv_p6;
                    EBM_REG(ebm_iomux_reg_addr(7u)) = sv_p7;
                    stage = 7u;
                } else {
                    i2c_addr++;
                }
            }
        }
#endif
    }
    u32 elapsed_cyc = cycles() - t_start;
    u32 irq_ticks = irq_count();
    irq_stop();

    /* Cleanly drain final in-flight GPSPI2 chunk so CH0 stops cleanly */
    u32 drain0 = cycles();
    while ((SPI2(0x00u) & EBM_BIT(24)) && (u32)(cycles() - drain0) < 5000u * (u32)CPU_MHZ) {}
    if ((GDMA(CH0_IN_RAW) & CH0_IN_EOF) && (GDMA(CH0_OUT_RAW) & CH0_OUT_EOF)) {
        ebm_memw();
        for (u32 i = 0u; i < 2048u; ++i) {
            if (g_spi_tx[i] != g_spi_rx[i]) spi_mism++;
        }
        spi_tx_crc = ebm_crc32c_update(spi_tx_crc, g_spi_tx, 2048u);
        spi_rx_crc = ebm_crc32c_update(spi_rx_crc, g_spi_rx, 2048u);
        spi_chunks++;
    }

    /* Stop all DMA engines & peripherals cleanly */
    ADC(0x04u) &= ~EBM_BIT(24);
    delay_us(30u);
    ADC_DMA_CONF &= ~EBM_BIT(31);
    ADC_DMA_CONF |= EBM_BIT(30);
    delay_us(10u);
    ADC_DMA_CONF &= ~EBM_BIT(30);
    GDMA(CH2_IN_LNK) |= EBM_BIT(21);
    ADC(0x00u) &= ~(3u << 27);
#if defined(S3)
    EBM_REG(0x6000883cu) &= ~(3u << 29);
    EBM_REG(0x6001e0f0u) = 0u;
    EBM_REG(0x6001e008u) = 0u;
    EBM_REG(0x6001e0e8u) = 0u;
#else
    RTC_R(0x11cu) &= ~(3u << 30);
#endif
    ebm_i2s_tx_stop();
    ebm_aes_hw_disable();
    ebm_sha_hw_disable();

    /* Restore ALL GPIO pads & routing registers cleanly */
    ebm_gpio_out_enable(pin_i2s_bck, 0); EBM_REG(ebm_iomux_reg_addr(pin_i2s_bck)) = sv_ib;
    ebm_gpio_out_enable(pin_i2s_ws,  0); EBM_REG(ebm_iomux_reg_addr(pin_i2s_ws))  = sv_iw;
    ebm_gpio_out_enable(pin_i2s_do,  0); EBM_REG(ebm_iomux_reg_addr(pin_i2s_do))  = sv_id;
    ebm_gpio_out_enable(pin_spi_sck, 0);
    ebm_gpio_out_enable(pin_spi_lp,  0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_spi_sck) = sv_so_sck;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_spi_lp)  = sv_so_lp;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF  + 4u * SIG_FQ)      = sv_si_q;
    EBM_REG(ebm_iomux_reg_addr(pin_spi_sck)) = sv_ss;
    EBM_REG(ebm_iomux_reg_addr(pin_spi_lp))  = sv_sl;
#if defined(S3)
    ebm_gpio_out_enable(pin_spi_cs, 0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_spi_cs) = sv_so_cs;
    EBM_REG(ebm_iomux_reg_addr(pin_spi_cs)) = sv_sc;
    EBM_REG(0x60008488u) = sv_adc_r;
    EBM_REG(ebm_iomux_reg_addr(1u)) = sv_adc_p;
    ebm_gpio_out_enable(pin_mp_a, 0);
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * pin_mp_a) = sv_mp_o;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * 166u) = sv_mp_i;
    EBM_REG(ebm_iomux_reg_addr(pin_mp_a)) = sv_mp_p;
#else
    EBM_REG(ebm_iomux_reg_addr(4u)) = sv_adc_p;
    ebm_gpio_out_enable(6u, 0); EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * 6u) = sv_o6;
    ebm_gpio_out_enable(7u, 0); EBM_REG(EBM_GPIO_BASE + EBM_GPIO_OUT_OFF + 4u * 7u) = sv_o7;
    EBM_REG(EBM_GPIO_BASE + EBM_GPIO_IN_OFF + 4u * SIG_U1RX) = sv_i_u1;
    EBM_REG(ebm_iomux_reg_addr(6u)) = sv_p6;
    EBM_REG(ebm_iomux_reg_addr(7u)) = sv_p7;
#endif
    ebm_memw();

    /* Audit APB_SARADC CH2 descriptors & 4,096 samples */
    u32 adc_bdesc = 0u, adc_valid = 0u, adc_badch = 0u;
    u32 adc_min = 4096u, adc_max = 0u, adc_sum = 0u, adc_zc = 0u;
    for (u32 i = 0u; i < ADC_N_DESCS; ++i) {
        if ((g_adc_desc[i].ctrl & 0xd0ffffffu) != (EBM_BIT(30) | (adc_chunk_b << 12) | adc_chunk_b)) {
            adc_bdesc++;
        }
    }
    for (u32 i = 0u; i < ADC_TOTAL; ++i) {
        u32 w = g_adc_words[i];
        u32 v = w & 0xfffu;
        u32 rch = (w >> 13) & ADC_CH_MSK;
        u32 unit = (w >> ADC_UNIT_SH) & 1u;
        if (w == 0xdeadbeefu || unit != 0u || rch != ADC_CH_ID) adc_badch++;
        else adc_valid++;
        if (v < adc_min) adc_min = v;
        if (v > adc_max) adc_max = v;
        adc_sum += v;
        if (i < 1024u) g_adc_ebm[i] = (i16)v;
    }
    u32 adc_mean = adc_sum / ADC_TOTAL;
    for (u32 i = 1u; i < ADC_TOTAL; ++i) {
        u32 prev = g_adc_words[i - 1u] & 0xfffu;
        u32 cur  = g_adc_words[i] & 0xfffu;
        if ((prev <= adc_mean && cur > adc_mean) || (prev > adc_mean && cur <= adc_mean)) adc_zc++;
    }

    spi_tx_crc = ~spi_tx_crc;
    spi_rx_crc = ~spi_rx_crc;
    if (out_spi_crc) *out_spi_crc = spi_rx_crc;
#if defined(C3)
    if (out_uart_crc) *out_uart_crc = u1_rx_crc;
#else
    if (out_uart_crc) *out_uart_crc = 0u;
#endif

    int spi_ok = (spi_chunks >= 16u && spi_mism == 0u && spi_bdesc == 0u &&
                  spi_tx_crc == spi_rx_crc && spi_actual_hz == 40000000u) ? 1 : 0;
    int i2s_ok = (i2s_eofs >= 8u && i2s_errs == 0u && synth_crc == 0xc20dc191u) ? 1 : 0;
    int adc_ok = (adc_done == ADC_N_DESCS && adc_bdesc == 0u && adc_badch == 0u &&
                  adc_valid == ADC_TOTAL && (adc_max > adc_min + 1500u) && adc_zc >= 6u) ? 1 : 0;
    int irq_run_ok = (irq_ticks >= 70u && irq_ticks <= 95u) ? 1 : 0;
#if defined(S3)
    int extra_ok = (mp_cyc >= 2u &&
                    mp_hi_min >= 119920u && mp_hi_max <= 120080u &&
                    mp_pr_min >= 1599200u && mp_pr_max <= 1600800u) ? 1 : 0;
#else
    int i2c_ok = (i2c_rec == 1 && i2c_done == 1 && i2c_found == 0u && i2c_nack == 112u && i2c_to == 0u) ? 1 : 0;
    int extra_ok = (u1_done && u1_ok && i2c_ok) ? 1 : 0;
#endif

    int phase2_ok = (simul_3dma > 0u && spi_ok && i2s_ok && adc_ok && irq_run_ok &&
                     aes_ok && sha_ok && twai_ok && rmt_ok && extra_ok) ? 1 : 0;

    static const char s2k[] =
        "s2_ok=\0s2_cyc=\0s2_simul3=\0s2_irq_ticks=\0"
        "s2_spi_ok=\0s2_spi_hz=\0s2_spi_chunks=\0s2_spi_mism=\0s2_spi_bdesc=\0s2_spi_crc=\0"
        "s2_i2s_ok=\0s2_i2s_eofs=\0s2_i2s_errs=\0s2_synth_crc=\0"
        "s2_adc_ok=\0s2_adc_valid=\0s2_adc_badch=\0s2_adc_bdesc=\0s2_adc_min=\0s2_adc_max=\0s2_adc_zc=\0"
        "s2_aes_ok=\0s2_aes_crc=\0s2_sha_ok=\0s2_twai_ok=\0s2_twai_err=\0"
        "s2_rmt_ok=\0s2_rmt_rgb=\0s2_rmt_t0h=\0s2_rmt_t1h=\0";
    u32 s2v[30] = {
        (u32)phase2_ok, elapsed_cyc, simul_3dma, irq_ticks,
        (u32)spi_ok, spi_actual_hz, spi_chunks, spi_mism, spi_bdesc, spi_rx_crc,
        (u32)i2s_ok, i2s_eofs, i2s_errs, synth_crc,
        (u32)adc_ok, adc_valid, adc_badch, adc_bdesc, adc_min, adc_max, adc_zc,
        (u32)aes_ok, aes_ct_crc, (u32)sha_ok, (u32)twai_ok, twai_errs,
        (u32)rmt_ok, rmt_rgb, rmt_t0h, rmt_t1h
    };
    log_packed("", s2k, s2v, 30u);

#if defined(S3)
    static const char mpk[] = "s2_mp_ok=\0s2_mp_cyc=\0s2_mp_himin=\0s2_mp_himax=\0s2_mp_prmin=\0s2_mp_prmax=\0";
    u32 mpv[6] = { (u32)extra_ok, mp_cyc, mp_hi_min, mp_hi_max, mp_pr_min, mp_pr_max };
    log_packed("", mpk, mpv, 6u);
#else
    static const char c3k[] =
        "s2_u1_ok=\0s2_u1_rx=\0s2_u1_err=\0s2_u1_crc=\0"
        "s2_i2c_ok=\0s2_i2c_rec=\0s2_i2c_found=\0s2_i2c_nack=\0s2_i2c_to=\0";
    u32 c3v[9] = {
        (u32)u1_ok, u1_rx_i, u1_errs, u1_rx_crc,
        (u32)i2c_ok, (u32)i2c_rec, i2c_found, i2c_nack, i2c_to
    };
    log_packed("", c3k, c3v, 9u);
#endif
    return phase2_ok;
}

int main(void)
{
    send_log();
    line("tsens", temperature());
#if defined(S3)
    ebm_emit_who1(HF ? "ebm-s3-toolkit-stress-flash" : "ebm-s3-toolkit-stress-ram", 8388608u, 0);
#else
    ebm_emit_who1(HF ? "ebm-c3-toolkit-stress-flash" : "ebm-c3-toolkit-stress-ram", 0u, 0);
#endif

    line("adc_start", adc_start_value());
    int irq_ok = irq_test();
    line("irq_ok", (u32)irq_ok);
    int all_ok = irq_ok;

    u32 p320_crc = 0u, p368_crc = 0u, spi_crc = 0u, uart_crc = 0u;
#if defined(S3)
    int mc_ok = multicore_test();
    line("mc_ok", (u32)mc_ok);
    all_ok &= mc_ok;
    if (mc_ok) {
        all_ok &= run_s3_psram_phase(&p320_crc, &p368_crc);
    }
    line("tsens_mid", temperature());
#endif

    u8 aes_ct[16], sha_abc[32], sha_4k[32];
    for (u32 i = 0u; i < 16u; ++i) aes_ct[i] = 0u;
    for (u32 i = 0u; i < 32u; ++i) { sha_abc[i] = 0u; sha_4k[i] = 0u; }

    all_ok &= run_concurrent_stress_phase(&spi_crc, &uart_crc, aes_ct, sha_abc, sha_4k);
    line("stress_all_ok", (u32)all_ok);

    /* Pack 128-byte proof frame for independent host verification:
     *   [0..15]   AES-256-ECB NIST FIPS-197 Appendix C.3 ciphertext
     *   [16..47]  SHA-256("abc") NIST FIPS-180-4 digest
     *   [48..79]  SHA-256(4 KiB PRBS seed 0x12a054a2) digest
     *   [80..83]  GPSPI2 40 MHz full-duplex CRC-32C
     *   [84..87]  S3 320x480 PSRAM PIE CRC-32C (or 0 on C3)
     *   [88..91]  S3 368x448 PSRAM PIE CRC-32C (or 0 on C3)
     *   [92..95]  C3 UART1 2 Mbps CRC-32C (or 0 on S3) */
    for (u32 i = 0u; i < 128u; ++i) g_proof_128[i] = 0u;
    for (u32 i = 0u; i < 16u; ++i) g_proof_128[0u  + i] = aes_ct[i];
    for (u32 i = 0u; i < 32u; ++i) g_proof_128[16u + i] = sha_abc[i];
    for (u32 i = 0u; i < 32u; ++i) g_proof_128[48u + i] = sha_4k[i];
    put_le32_u8(g_proof_128 + 80u, spi_crc);
    put_le32_u8(g_proof_128 + 84u, p320_crc);
    put_le32_u8(g_proof_128 + 88u, p368_crc);
    put_le32_u8(g_proof_128 + 92u, uart_crc);

    /* EBM1 v1 CRC-32C binary telemetry stream (4 frames, 1600 i16 components):
     *   Frame 0:    512 i16 deterministic 4-voice synth PCM
     *   Frames 1-2: 1024 i16 live APB_SARADC CH2 step-wave samples
     *   Frame 3:    64 i16 (128 B) cryptographic & multi-DMA proof block */
    line("EBM1_BEGIN", 1600u);
    ebm_stream_out_t stream;
    ebm_stream_init(&stream, ebm_serial_sink, NULL);
    (void)ebm_stream_emit_i16(&stream, g_pcm, 512u);
    (void)ebm_stream_emit_i16(&stream, g_adc_ebm, 512u);
    (void)ebm_stream_emit_i16(&stream, g_adc_ebm + 512u, 512u);
    (void)ebm_stream_emit_i16(&stream, (const i16 *)g_proof_128, 64u);
    (void)ebm_stream_close(&stream, all_ok);
    newline();
    flush();

    line("DONE", temperature());
    return 0;
}
