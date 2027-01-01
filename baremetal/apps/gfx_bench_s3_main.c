/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Headless ESP32-S3 Zero-SDK Benchmark App: runnable on stock S3 with 0 accessories.
 * Verifies PIE 128-bit SIMD vs Scalar C99 RGB565 ops (with fail-closed 1-pixel mismatch control),
 * 4-voice fixed-point audio synth + SDM + I2S0/GDMA TX, I2C0 bus recovery/scan/fail-closed NACK,
 * passive radio clock/TSENS/SAR noise-floor inspection, and EBM1 telemetry. */
#include "ebm.h"
#include "ebm_types.h"
#include "ebm_gfx.h"
#include "gpio_hal.h"
#include "i2c_master.h"
#include "i2c_devices.h"
#include "ebm_audio.h"
#include "ebm_radio_inspect.h"
#include "ebm_telemetry.h"

#define BENCH_W      160
#define BENCH_H      120
#define BENCH_PIXELS (BENCH_W * BENCH_H)
#define ALIGN16      __attribute__((aligned(16)))

static u16 g_dst[BENCH_PIXELS] ALIGN16;
static u16 g_src[BENCH_PIXELS] ALIGN16;
static u16 g_tiles[4 * 16 * 16] ALIGN16;
static u8  g_map[10 * 8];
static i16 g_pcm[512] ALIGN16;
static i16 g_i2s_stereo[256] ALIGN16; /* 128 stereo frames = 512 bytes */
static ebm_gdma_tx_desc_t g_i2s_desc[2] ALIGN16;
static u16 g_sar_buf[64];

static void seed_buffers(void)
{
    u32 x = 0x13579bdfu;
    for (u32 i = 0u; i < BENCH_PIXELS; ++i) {
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        g_src[i] = ((i & 7u) == 0u) ? 0xf81fu : (u16)(x & 0xffffu);
        g_dst[i] = (u16)((x >> 16) & 0xffffu);
    }
    for (u32 i = 0u; i < 4u * 16u * 16u; ++i) {
        g_tiles[i] = (u16)((i * 37u) ^ 0x5aa5u);
    }
    for (u32 i = 0u; i < 80u; ++i) {
        g_map[i] = (u8)(i & 3u);
    }
}

static u32 buf_crc(const u16 *p, u32 pixels)
{
    return ~ebm_crc32c_update(0xffffffffu, (const u8 *)p, pixels * 2u);
}

static u32 isqrt32(u32 n)
{
    u32 x = n;
    u32 r = 0u;
    u32 b = 1u << 30;
    while (b > x) b >>= 2;
    while (b != 0u) {
        if (x >= r + b) {
            x -= r + b;
            r = (r >> 1) + b;
        } else {
            r >>= 1;
        }
        b >>= 2;
    }
    return r;
}

static void pcm_stats_512(const i16 *pcm, i32 *out_min, i32 *out_max, u32 *out_rms)
{
    i32 mn = 32767, mx = -32768;
    u64 sum_sq = 0u;
    for (u32 i = 0u; i < 512u; ++i) {
        i32 s = (i32)pcm[i];
        if (s < mn) mn = s;
        if (s > mx) mx = s;
        sum_sq += (u64)((i64)s * (i64)s);
    }
    *out_min = mn;
    *out_max = mx;
    *out_rms = isqrt32((u32)(sum_sq >> 9));
}

int main(void)
{
    send_log();
    u32 ts = temperature();
    line("tsens", ts);
    ebm_emit_who1(HF ? "ebm-gfx-bench-flash" : "ebm-gfx-bench-ram", 8388608u, 1);

    line("irq_ok", (u32)irq_test());
    line("mc_ok", (u32)multicore_test());

    ebm_gfx_pie_enable();
    ebm_fb_t fb;
    ebm_fb_init(&fb, g_dst, BENCH_W, BENCH_H, BENCH_W);

    /* 1. Fill Rect: Scalar vs PIE (16x 160x120 = 307,200 pixels) */
    seed_buffers();
    u32 t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        ebm_gfx_fill_rect_scalar(&fb, 0, 0, BENCH_W, BENCH_H, 0x3b7eu);
        ebm_compiler_barrier();
    }
    u32 sc_fill = cycles() - t0;
    u32 crc_sc_fill = buf_crc(g_dst, BENCH_PIXELS);

    seed_buffers();
    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        ebm_gfx_fill_rect(&fb, 0, 0, BENCH_W, BENCH_H, 0x3b7eu);
        ebm_compiler_barrier();
    }
    u32 pie_fill = cycles() - t0;
    u32 crc_pie_fill = buf_crc(g_dst, BENCH_PIXELS);

    /* 2. Opaque Blit: Scalar vs PIE */
    seed_buffers();
    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        ebm_gfx_blit_opaque_scalar(&fb, 0, 0, g_src, BENCH_W, BENCH_H, BENCH_W);
        ebm_compiler_barrier();
    }
    u32 sc_blit = cycles() - t0;
    u32 crc_sc_blit = buf_crc(g_dst, BENCH_PIXELS);

    seed_buffers();
    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        ebm_gfx_blit_opaque(&fb, 0, 0, g_src, BENCH_W, BENCH_H, BENCH_W);
        ebm_compiler_barrier();
    }
    u32 pie_blit = cycles() - t0;
    u32 crc_pie_blit = buf_crc(g_dst, BENCH_PIXELS);

    /* 3. Colorkey Blit: Scalar vs PIE */
    seed_buffers();
    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        ebm_gfx_blit_colorkey_scalar(&fb, 0, 0, g_src, BENCH_W, BENCH_H, BENCH_W, 0xf81fu);
        ebm_compiler_barrier();
    }
    u32 sc_ck = cycles() - t0;
    u32 crc_sc_ck = buf_crc(g_dst, BENCH_PIXELS);

    seed_buffers();
    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        ebm_gfx_blit_colorkey(&fb, 0, 0, g_src, BENCH_W, BENCH_H, BENCH_W, 0xf81fu);
        ebm_compiler_barrier();
    }
    u32 pie_ck = cycles() - t0;
    u32 crc_pie_ck = buf_crc(g_dst, BENCH_PIXELS);

    /* 4. Blend50: Scalar vs PIE */
    seed_buffers();
    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        ebm_gfx_blend50_scalar(&fb, 0, 0, g_src, BENCH_W, BENCH_H, BENCH_W);
        ebm_compiler_barrier();
    }
    u32 sc_b50 = cycles() - t0;
    u32 crc_sc_b50 = buf_crc(g_dst, BENCH_PIXELS);

    seed_buffers();
    t0 = cycles();
    for (u32 r = 0u; r < 16u; ++r) {
        ebm_gfx_blend50(&fb, 0, 0, g_src, BENCH_W, BENCH_H, BENCH_W);
        ebm_compiler_barrier();
    }
    u32 pie_b50 = cycles() - t0;
    u32 crc_pie_b50 = buf_crc(g_dst, BENCH_PIXELS);

    /* Fail-closed 1-pixel mismatch negative control on real silicon: flip 1 LSB in g_dst. */
    g_dst[BENCH_PIXELS / 2u] ^= 1u;
    u32 crc_neg = buf_crc(g_dst, BENCH_PIXELS);
    u32 gfx_neg_caught = (crc_neg != crc_sc_b50) ? 1u : 0u;
    g_dst[BENCH_PIXELS / 2u] ^= 1u;

    u32 exact_ok = (crc_sc_fill == crc_pie_fill) && (crc_sc_blit == crc_pie_blit) &&
                   (crc_sc_ck == crc_pie_ck) && (crc_sc_b50 == crc_pie_b50) && gfx_neg_caught;

    /* Render tilemap + 8x8 text frame CRC. */
    ebm_gfx_draw_tilemap(&fb, g_map, 10, 8, g_tiles, 4u, 16, 16, 0, 0);
    ebm_gfx_draw_text(&fb, 8, 8, "S3 PIE BENCH", 0xffffu, 0x0000u, 0);
    u32 frame_crc = buf_crc(g_dst, BENCH_PIXELS);

    line("gfx_exact_all", exact_ok);
    line("gfx_neg_caught", gfx_neg_caught);
    line("crc_sc_fill", crc_sc_fill); line("crc_pie_fill", crc_pie_fill);
    line("crc_sc_blit", crc_sc_blit); line("crc_pie_blit", crc_pie_blit);
    line("crc_sc_ck",   crc_sc_ck);   line("crc_pie_ck",   crc_pie_ck);
    line("crc_sc_b50",  crc_sc_b50);  line("crc_pie_b50",  crc_pie_b50);
    line("crc_neg_b50", crc_neg);
    line("fill_sc", sc_fill);   line("fill_pie", pie_fill);
    line("blit_sc", sc_blit);   line("blit_pie", pie_blit);
    line("ck_sc",   sc_ck);     line("ck_pie",   pie_ck);
    line("b50_sc",  sc_b50);    line("b50_pie",  pie_b50);
    line("frame_crc", frame_crc);

    /* 5. Fixed-point 4-voice audio synth + 1-pin SDM (GPIO2) + I2S0/GDMA CH1 TX (GPIO3/4/7). */
    ebm_synth_t synth;
    ebm_synth_init(&synth, 16000u);
    ebm_synth_demo_step(&synth);
    t0 = cycles();
    ebm_synth_render_i16(&synth, g_pcm, 512u);
    u32 synth_cyc = cycles() - t0;
    u32 synth_crc = ~ebm_crc32c_update(0xffffffffu, (const u8 *)g_pcm, 512u * 2u);
    i32 pcm_min = 0, pcm_max = 0;
    u32 pcm_rms = 0u;
    pcm_stats_512(g_pcm, &pcm_min, &pcm_max, &pcm_rms);
    line("synth_cyc", synth_cyc);
    line("synth_crc", synth_crc);
    line("synth_min", (u32)pcm_min);
    line("synth_max", (u32)pcm_max);
    line("synth_rms", pcm_rms);

    u32 sv_sdm_pad = EBM_REG(ebm_iomux_reg_addr(2u));
    int sdm_ok = ebm_sdm_init(2u, 0u, 4u);
    line("sdm_init", (u32)sdm_ok);
    if (sdm_ok) {
        u32 next_s = cycles();
        const u32 step_cyc = 62u * (u32)CPU_MHZ;
        for (u32 i = 0u; i < 64u; ++i) {
            ebm_sdm_write_i8(0u, ebm_audio_i16_to_sdm_i8(g_pcm[i]));
            next_s += step_cyc;
            while ((i32)(cycles() - next_s) < 0) {}
        }
        ebm_sdm_stop(0u);
        ebm_gpio_out_enable(2u, 0);
        EBM_REG(ebm_iomux_reg_addr(2u)) = sv_sdm_pad;
    }

    for (u32 i = 0u; i < 128u; ++i) {
        g_i2s_stereo[2u * i + 0u] = g_pcm[i];
        g_i2s_stereo[2u * i + 1u] = g_pcm[i];
    }
    u32 sv_bck = EBM_REG(ebm_iomux_reg_addr(3u));
    u32 sv_ws  = EBM_REG(ebm_iomux_reg_addr(4u));
    u32 sv_do  = EBM_REG(ebm_iomux_reg_addr(7u));
    ebm_i2s_cfg_t icfg;
    icfg.sample_rate_hz = 16000u;
    icfg.pin_bck = 3u;
    icfg.pin_ws = 4u;
    icfg.pin_dout = 7u;
    icfg.pin_mclk = -1;
    int i2s_ok = ebm_i2s_tx_init(&icfg);
    int i2s_sub = i2s_ok ? ebm_i2s_tx_submit_dma(g_i2s_stereo, sizeof g_i2s_stereo, g_i2s_desc, 2u, 0) : 0;
    u32 i2s_t0 = cycles();
    u32 i2s_dma_raw = 0u;
    int i2s_eof = i2s_sub ? ebm_i2s_tx_wait_eof(50000u, &i2s_dma_raw) : 0;
    u32 i2s_cyc = cycles() - i2s_t0;
    ebm_i2s_tx_stop();
    ebm_gpio_out_enable(3u, 0); EBM_REG(ebm_iomux_reg_addr(3u)) = sv_bck;
    ebm_gpio_out_enable(4u, 0); EBM_REG(ebm_iomux_reg_addr(4u)) = sv_ws;
    ebm_gpio_out_enable(7u, 0); EBM_REG(ebm_iomux_reg_addr(7u)) = sv_do;
    line("i2s_init", (u32)i2s_ok);
    line("i2s_eof_ok", (u32)i2s_eof);
    line("i2s_dma_raw", i2s_dma_raw);
    line("i2s_cyc", i2s_cyc);

    /* 6. I2C0 bus recovery + fail-closed scan + inventory on unpopulated bus (SDA=5, SCL=6). */
    u32 sv_sda = EBM_REG(ebm_iomux_reg_addr(5u));
    u32 sv_scl = EBM_REG(ebm_iomux_reg_addr(6u));
    int i2c_rec = ebm_i2c_bus_recover(5u, 6u);
    line("i2c_rec_ok", (u32)i2c_rec);
    u32 i2c_found = 0u, i2c_nack = 0u, i2c_to = 0u;
    u32 i2c_wr_err = 0u;
    ebm_i2c_inventory_t inv;
    inv.has_tca9554 = 0u; inv.has_ft3168 = 0u; inv.has_cst816 = 0u; inv.has_ssd1306 = 0u;
    inv.has_bme280 = 0u; inv.has_ina219 = 0u; inv.has_mpu6050 = 0u;
    inv.bme280_id = 0u; inv.mpu6050_whoami = 0u; inv.ina219_bus_mv = 0u;
    if (ebm_i2c_init(5u, 6u, 100000u) == EBM_I2C_OK) {
        for (u8 a = 0x08u; a <= 0x77u; ++a) {
            ebm_i2c_err_t e = ebm_i2c_probe(a);
            if (e == EBM_I2C_OK) i2c_found++;
            else if (e == EBM_I2C_ERR_NACK) i2c_nack++;
            else if (e == EBM_I2C_ERR_TIMEOUT) i2c_to++;
        }
        ebm_i2c_probe_inventory(&inv);
        u8 reg = 0x75u, who = 0u;
        ebm_i2c_err_t we = ebm_i2c_write_read(0x68u, &reg, 1u, &who, 1u);
        i2c_wr_err = (we < 0) ? (u32)(-we) : 0u;
    }
    ebm_gpio_out_enable(5u, 0); EBM_REG(ebm_iomux_reg_addr(5u)) = sv_sda;
    ebm_gpio_out_enable(6u, 0); EBM_REG(ebm_iomux_reg_addr(6u)) = sv_scl;
    line("i2c_found", i2c_found);
    line("i2c_nack_cnt", i2c_nack);
    line("i2c_to_cnt", i2c_to);
    line("i2c_wr_err", i2c_wr_err);
    line("i2c_ssd1306", inv.has_ssd1306);
    line("i2c_bme280", inv.has_bme280);
    line("i2c_ina219", inv.has_ina219);
    line("i2c_mpu6050", inv.has_mpu6050);

    /* 7. Passive radio clock & analog inspection (ZERO TX registers). */
    ebm_clk_inspect_t clk;
    int clk_ok = ebm_radio_inspect_clocks(&clk, 64u);
    ebm_sar_stats_t sar;
    int sar_ok = ebm_radio_sar_noise_floor(0u, 64u, g_sar_buf, &sar);
    ebm_rx_ring_desc_t rx_desc;
    int rx_valid = ebm_rx_ring_init_sar_desc(&rx_desc, (u32)(uptr)g_dst, 2048u, 4u, 20000u, &clk);
    line("clk_ok", (u32)clk_ok);
    line("clk_slow_raw", clk.cali_slow_val);
    line("clk_fast_raw", clk.cali_fast_val);
    line("rtc_slow_hz", clk.est_slow_hz);
    line("rc_fast_div_hz", clk.est_fast_hz);
    line("sar_ok", (u32)sar_ok);
    line("sar_min", sar.min_code);
    line("sar_max", sar.max_code);
    line("sar_mean_q8", sar.mean_q8);
    line("sar_var_q8", sar.var_q8);
    line("rx_ring_valid", (u32)rx_valid);
    line("tx_touched", clk.tx_touched);

    /* 8. Emit EBM1 v1 CRC-32C audio+telemetry stream + CLOSE record. */
    line("EBM1_BEGIN", 512u);
    ebm_stream_out_t stream;
    ebm_stream_init(&stream, ebm_serial_sink, NULL);
    (void)ebm_stream_emit_i16(&stream, g_pcm, 512u);
    (void)ebm_stream_close(&stream, (int)exact_ok);
    newline();
    flush();

    line("DONE", temperature());
    return 0;
}
