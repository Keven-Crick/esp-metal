/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-C3 (RISC-V RV32IMC) Bare-Metal Audio SDM + I2S0/GDMA + I2C0 + Passive Radio Inspection App.
 * Exercises 1-pin Sigma-Delta audio (GPIO3), I2S0+GDMA CH1 TX (GPIO0/1/2), I2C0 bus-recovery/scan/NACK
 * (SDA=6, SCL=7), passive TIMG0 clock calibration + TSENS + SAR ADC1 CH4 noise floor, portable RGB565
 * scalar engine, and EBM1 v1 CRC-32C telemetry framing. Zero SDK, zero libgcc, zero RF TX. */
#include "ebm.h"
#include "ebm_types.h"
#include "ebm_gfx.h"
#include "gpio_hal.h"
#include "i2c_master.h"
#include "i2c_devices.h"
#include "ebm_audio.h"
#include "ebm_radio_inspect.h"
#include "ebm_telemetry.h"

#define FB_W 64
#define FB_H 48
#define ALIGN16 __attribute__((aligned(16)))

static u16 g_fb_pix[FB_W * FB_H] ALIGN16;
static i16 g_pcm[512] ALIGN16;
static i16 g_i2s_stereo[256] ALIGN16;
static ebm_gdma_tx_desc_t g_i2s_desc[2] ALIGN16;
static u16 g_sar_buf[64];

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
    ebm_emit_who1(HF ? "ebm-audio-i2c-flash" : "ebm-audio-i2c-ram", 0u, 1);

    line("irq_ok", (u32)irq_test());

    /* 1. Portable C99 scalar RGB565 smoke frame on RISC-V RV32IMC. */
    ebm_fb_t fb;
    ebm_fb_init(&fb, g_fb_pix, FB_W, FB_H, FB_W);
    ebm_gfx_fill_rect(&fb, 0, 0, FB_W, FB_H, ebm_rgb565(8u, 16u, 32u));
    ebm_gfx_fill_rect(&fb, 4, 4, 56, 40, ebm_rgb565(24u, 96u, 128u));
    ebm_gfx_draw_text(&fb, 8, 16, "C3 OK", 0xffffu, 0u, 1);
    u32 gfx_crc = ~ebm_crc32c_update(0xffffffffu, (const u8 *)g_fb_pix, sizeof g_fb_pix);
    line("c3_gfx_crc", gfx_crc);

    /* 2. 4-voice fixed-point chiptune synth + 1-pin SDM (GPIO3) + I2S0/GDMA CH1 (GPIO0/1/2). */
    ebm_synth_t synth;
    ebm_synth_init(&synth, 16000u);
    ebm_synth_demo_step(&synth);
    u32 t0 = cycles();
    ebm_synth_render_i16(&synth, g_pcm, 512u);
    u32 synth_cyc = cycles() - t0;
    u32 synth_crc = ~ebm_crc32c_update(0xffffffffu, (const u8 *)g_pcm, sizeof g_pcm);
    i32 pcm_min = 0, pcm_max = 0;
    u32 pcm_rms = 0u;
    pcm_stats_512(g_pcm, &pcm_min, &pcm_max, &pcm_rms);
    line("synth_cyc", synth_cyc);
    line("synth_crc", synth_crc);
    line("synth_min", (u32)pcm_min);
    line("synth_max", (u32)pcm_max);
    line("synth_rms", pcm_rms);

    u32 sv_sdm_pad = EBM_REG(ebm_iomux_reg_addr(3u));
    int sdm_ok = ebm_sdm_init(3u, 0u, 4u);
    line("sdm_init", (u32)sdm_ok);
    if (sdm_ok) {
        u32 next_sample = cycles();
        const u32 sample_cyc = 62u * (u32)CPU_MHZ;
        for (u32 i = 0u; i < 512u; ++i) {
            ebm_sdm_write_i8(0u, ebm_audio_i16_to_sdm_i8(g_pcm[i]));
            next_sample += sample_cyc;
            while ((i32)(cycles() - next_sample) < 0) {}
        }
        ebm_sdm_stop(0u);
        ebm_gpio_out_enable(3u, 0);
        EBM_REG(ebm_iomux_reg_addr(3u)) = sv_sdm_pad;
    }

    for (u32 i = 0u; i < 128u; ++i) {
        g_i2s_stereo[2u * i + 0u] = g_pcm[i];
        g_i2s_stereo[2u * i + 1u] = g_pcm[i];
    }
    u32 sv_bck = EBM_REG(ebm_iomux_reg_addr(0u));
    u32 sv_ws  = EBM_REG(ebm_iomux_reg_addr(1u));
    u32 sv_do  = EBM_REG(ebm_iomux_reg_addr(2u));
    ebm_i2s_cfg_t icfg;
    icfg.sample_rate_hz = 16000u;
    icfg.pin_bck = 0u;
    icfg.pin_ws = 1u;
    icfg.pin_dout = 2u;
    icfg.pin_mclk = -1;
    int i2s_ok = ebm_i2s_tx_init(&icfg);
    int i2s_sub = i2s_ok ? ebm_i2s_tx_submit_dma(g_i2s_stereo, sizeof g_i2s_stereo, g_i2s_desc, 2u, 0) : 0;
    u32 i2s_t0 = cycles();
    u32 i2s_dma_raw = 0u;
    int i2s_eof = i2s_sub ? ebm_i2s_tx_wait_eof(50000u, &i2s_dma_raw) : 0;
    u32 i2s_cyc = cycles() - i2s_t0;
    ebm_i2s_tx_stop();
    ebm_gpio_out_enable(0u, 0); EBM_REG(ebm_iomux_reg_addr(0u)) = sv_bck;
    ebm_gpio_out_enable(1u, 0); EBM_REG(ebm_iomux_reg_addr(1u)) = sv_ws;
    ebm_gpio_out_enable(2u, 0); EBM_REG(ebm_iomux_reg_addr(2u)) = sv_do;
    line("i2s_init", (u32)i2s_ok);
    line("i2s_eof_ok", (u32)i2s_eof);
    line("i2s_dma_raw", i2s_dma_raw);
    line("i2s_cyc", i2s_cyc);

    /* 3. I2C0 master recovery + scan + fail-closed NACK inventory (SDA=GPIO6, SCL=GPIO7). */
    u32 sv_sda = EBM_REG(ebm_iomux_reg_addr(6u));
    u32 sv_scl = EBM_REG(ebm_iomux_reg_addr(7u));
    int i2c_rec = ebm_i2c_bus_recover(6u, 7u);
    line("i2c_rec_ok", (u32)i2c_rec);
    u32 i2c_found = 0u, i2c_nack = 0u, i2c_to = 0u;
    u32 i2c_wr_err = 0u;
    ebm_i2c_inventory_t inv;
    inv.has_tca9554 = 0u; inv.has_ft3168 = 0u; inv.has_cst816 = 0u; inv.has_ssd1306 = 0u;
    inv.has_bme280 = 0u; inv.has_ina219 = 0u; inv.has_mpu6050 = 0u;
    inv.bme280_id = 0u; inv.mpu6050_whoami = 0u; inv.ina219_bus_mv = 0u;
    if (ebm_i2c_init(6u, 7u, 100000u) == EBM_I2C_OK) {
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
    ebm_gpio_out_enable(6u, 0); EBM_REG(ebm_iomux_reg_addr(6u)) = sv_sda;
    ebm_gpio_out_enable(7u, 0); EBM_REG(ebm_iomux_reg_addr(7u)) = sv_scl;
    line("i2c_found", i2c_found);
    line("i2c_nack_cnt", i2c_nack);
    line("i2c_to_cnt", i2c_to);
    line("i2c_wr_err", i2c_wr_err);
    line("i2c_ssd1306", inv.has_ssd1306);
    line("i2c_bme280", inv.has_bme280);
    line("i2c_ina219", inv.has_ina219);
    line("i2c_mpu6050", inv.has_mpu6050);

    /* 4. Passive radio clock ratio, TSENS, SAR ADC1 CH4 (GPIO4) noise floor, RX-only ring contract. */
    ebm_clk_inspect_t clk;
    int clk_ok = ebm_radio_inspect_clocks(&clk, 64u);
    ebm_sar_stats_t sar;
    int sar_ok = ebm_radio_sar_noise_floor(4u, 64u, g_sar_buf, &sar);
    ebm_rx_ring_desc_t rx_desc;
    int rx_valid = ebm_rx_ring_init_sar_desc(&rx_desc, (u32)(uptr)g_fb_pix, 1024u, 4u, 20000u, &clk);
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

    /* 5. Emit EBM1 v1 CRC-32C audio+telemetry stream + CLOSE record. */
    line("EBM1_BEGIN", 512u);
    ebm_stream_out_t stream;
    ebm_stream_init(&stream, ebm_serial_sink, NULL);
    (void)ebm_stream_emit_i16(&stream, g_pcm, 512u);
    (void)ebm_stream_close(&stream, 1);
    newline();
    flush();

    line("DONE", temperature());
    return 0;
}
