/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Classic ESP32 (LX6) Dual-Core 8-bit DAC Audio + TG0/T0 Level-2 ASM ISR + I2C0 + Passive Radio App:
 *   - Window A (16 kHz, 250 ms): CPU1 synthesizes deterministic 4-voice chiptune -> lock-free SPSC
 *     -> CPU0 TG0/T0 level-2 ASM ISR -> RTC_IO_PAD_DAC1 (GPIO25) with live 512-byte hardware readback
 *     verified bit-for-bit against independently computed synth DAC-u8 CRC-32C + CCOUNT firing rate.
 *   - Window B (8 kHz, 125 ms): Dual-core 8 kHz ISR firing-rate & zero-underrun verification.
 *   - Window C (16 kHz, 64 ms, fail-closed negative control): Muted synth (master_gain=0) ->
 *     every hardware readback byte from RTC_IO_PAD_DAC1[26:19] strictly equals midpoint 0x80.
 *   - Clean fail-closed I2C0 open-bus scan (SDA=21, SCL=22, 100 kHz), passive clock/SAR inspection,
 *     canonical WHO1, and EBM1 v1 CRC-32C stream. Zero SDK, zero FreeRTOS, zero libgcc. */
#include "ebm.h"
#include "ebm_types.h"
#include "ebm_spsc.h"
#include "cpu1_rt.h"
#include "i2c_master.h"
#include "i2c_devices.h"
#include "ebm_audio.h"
#include "ebm_radio_inspect.h"
#include "ebm_telemetry.h"

#define DAC_RING_CAP 512u
#define TRACE_CAP    512u

static u8  g_dac_storage[DAC_RING_CAP];
static ebm_spsc_u8_t g_dac_ring;
static u8  g_dac_trace[TRACE_CAP];
static u8  g_expected_u8[TRACE_CAP];
static i16 g_export_pcm[256] __attribute__((aligned(16)));
static u16 g_sar_buf[64];

static volatile u32 g_synth_stop;
static volatile u32 g_synth_produced;
static volatile u32 g_synth_sr;
static volatile u32 g_synth_muted;

static void cpu1_dac_producer(void)
{
    ebm_synth_t synth;
    ebm_synth_init(&synth, g_synth_sr);
    ebm_synth_demo_step(&synth);
    if (g_synth_muted) {
        synth.master_gain = 0u;
    }
    i16 block[32];
    u32 step_cnt = 0u;

    while (!g_synth_stop) {
        if (ebm_spsc_u8_free(&g_dac_ring) >= 32u) {
            ebm_synth_render_i16(&synth, block, 32u);
            for (u32 i = 0u; i < 32u; ++i) {
                (void)ebm_spsc_u8_push(&g_dac_ring, ebm_audio_i16_to_dac_u8(block[i]));
            }
            g_synth_produced += 32u;
            step_cnt++;
            if ((step_cnt & 63u) == 0u) {
                ebm_synth_demo_step(&synth);
            }
        }
    }
}

/* Compute (samples * CPU_MHZ * 10,000,000) / ccount_delta via pure 64->32 binary division (zero libgcc). */
static u32 calc_hz_x10(u32 samples, u32 ccount_delta)
{
    if (samples == 0u || ccount_delta == 0u) return 0u;
    u64 num = (u64)samples * (u64)((u32)CPU_MHZ * 10000000u);
    u32 hi = (u32)(num >> 32);
    u32 lo = (u32)num;
    u64 rem = 0u;
    u32 q = 0u;
    for (u32 i = 0u; i < 64u; ++i) {
        u32 top = (hi >> 31) & 1u;
        hi = (hi << 1) | (lo >> 31);
        lo <<= 1;
        rem = (rem << 1) | (u64)top;
        if (i >= 32u) q <<= 1;
        if (rem >= (u64)ccount_delta) {
            rem -= (u64)ccount_delta;
            if (i >= 32u) q |= 1u;
            else return 0xffffffffu;
        }
    }
    return q;
}

static int run_dac_window(u32 sr_hz, u32 muted, u32 dur_us, u32 arm_trace,
                          u32 *out_samples, u32 *out_underruns, u32 *out_prod,
                          u32 *out_ccount, u32 *out_hz_x10)
{
    ebm_spsc_u8_init(&g_dac_ring, g_dac_storage, DAC_RING_CAP);
    g_synth_stop = 0u;
    g_synth_produced = 0u;
    g_synth_sr = sr_hz;
    g_synth_muted = muted;
    ebm_memw();

    if (arm_trace) {
        for (u32 i = 0u; i < TRACE_CAP; ++i) g_dac_trace[i] = 0u;
        ebm_dac_lx6_trace_arm(g_dac_trace, TRACE_CAP);
    } else {
        ebm_dac_lx6_trace_arm(NULL, 0u);
    }

    if (!ebm_cpu1_start(cpu1_dac_producer)) {
        return 0;
    }
    /* Wait until CPU1 pre-fills the lock-free SPSC ring before arming TG0/T0 ISR. */
    delay_us(3000);

    u32 t0 = cycles();
    int isr_ok = ebm_dac_lx6_irq_start(sr_hz, &g_dac_ring);
    if (!isr_ok) {
        g_synth_stop = 1u;
        ebm_memw();
        delay_us(500);
        ebm_cpu1_stop();
        return 0;
    }
    delay_us(dur_us);
    ebm_dac_lx6_irq_stop();
    u32 dt = cycles() - t0;

    g_synth_stop = 1u;
    ebm_memw();
    delay_us(1000);
    ebm_cpu1_stop();

    u32 samples = ebm_dac_lx6_isr_samples();
    u32 underruns = ebm_dac_lx6_isr_underruns();
    if (out_samples)   *out_samples   = samples;
    if (out_underruns) *out_underruns = underruns;
    if (out_prod)      *out_prod      = g_synth_produced;
    if (out_ccount)    *out_ccount    = dt;
    if (out_hz_x10)    *out_hz_x10    = calc_hz_x10(samples, dt);
    return 1;
}

__attribute__((optimize("Os")))
int main(void)
{
    send_log();
    u32 ts = temperature();
    line("tsens_start", ts);
    ebm_emit_who1(HF ? "ebm-dac-audio-flash" : "ebm-dac-audio-ram", 0u, 1);

    line("irq_ok", (u32)irq_test());
    line("mc_ok", (u32)multicore_test());

    /* 1. Classic ESP32 I2C0 fail-closed open-bus scan on SDA=GPIO21, SCL=GPIO22 (100 kHz). */
    int i2c_rec = ebm_i2c_bus_recover(21u, 22u);
    line("i2c_rec_ok", (u32)i2c_rec);
    u32 i2c_found = 0u, i2c_nack_cnt = 0u, i2c_to_cnt = 0u;
    ebm_i2c_err_t i2c_ok = ebm_i2c_init(21u, 22u, 100000u);
    line("i2c_init", (i2c_ok == EBM_I2C_OK) ? 1u : 0u);
    if (i2c_ok == EBM_I2C_OK) {
        for (u8 a = 0x08u; a <= 0x77u; ++a) {
            ebm_i2c_err_t e = ebm_i2c_probe(a);
            if (e == EBM_I2C_OK) i2c_found++;
            else if (e == EBM_I2C_ERR_NACK) i2c_nack_cnt++;
            else i2c_to_cnt++;
        }
        u8 who = 0u;
        ebm_i2c_err_t wr_err = ebm_mpu6050_read_whoami(EBM_I2C_ADDR_MPU6050, &who);
        ebm_i2c_inventory_t inv;
        ebm_i2c_probe_inventory(&inv);
        line("i2c_wr_err", (u32)(0 - (i32)wr_err));
        line("i2c_ssd1306", inv.has_ssd1306);
        line("i2c_bme280", inv.has_bme280);
        line("i2c_ina219", inv.has_ina219);
        line("i2c_mpu6050", inv.has_mpu6050);
    }
    line("i2c_found", i2c_found);
    line("i2c_nack_cnt", i2c_nack_cnt);
    line("i2c_to_cnt", i2c_to_cnt);

    /* 2. Passive clock ratio, TSENS, SAR ADC1 noise floor, RX-only ring contract (0 TX regs). */
    ebm_clk_inspect_t clk;
    int clk_ok = ebm_radio_inspect_clocks(&clk, 64u);
    ebm_sar_stats_t sar;
    int sar_ok = ebm_radio_sar_noise_floor(5u, 64u, g_sar_buf, &sar);
    ebm_rx_ring_desc_t rx_desc;
    int rx_valid = ebm_rx_ring_init_sar_desc(&rx_desc, (u32)(uptr)g_export_pcm, 512u, 4u, 20000u, &clk);
    line("clk_ok", (u32)clk_ok);
    line("rtc_slow_hz", clk.est_slow_hz);
    line("rc_fast_hz", clk.est_fast_hz);
    line("sar_ok", (u32)sar_ok);
    line("sar_min", sar.min_code);
    line("sar_max", sar.max_code);
    line("sar_mean_q8", sar.mean_q8);
    line("sar_var_q8", sar.var_q8);
    line("rx_ring_valid", (u32)rx_valid);
    line("tx_touched", clk.tx_touched);

    /* 3. Render deterministic 512-sample 16 kHz synth reference (first 256 exported to EBM1). */
    ebm_synth_t ref;
    ebm_synth_init(&ref, 16000u);
    ebm_synth_demo_step(&ref);
    i16 ref_blk[32];
    for (u32 off = 0u; off < TRACE_CAP; off += 32u) {
        ebm_synth_render_i16(&ref, ref_blk, 32u);
        for (u32 j = 0u; j < 32u; ++j) {
            if (off + j < 256u) g_export_pcm[off + j] = ref_blk[j];
            g_expected_u8[off + j] = ebm_audio_i16_to_dac_u8(ref_blk[j]);
        }
    }
    u32 snap_crc = ~ebm_crc32c_update(0xffffffffu, (const u8 *)g_export_pcm, sizeof g_export_pcm);
    u32 exp_dac_crc = ~ebm_crc32c_update(0xffffffffu, g_expected_u8, TRACE_CAP);
    line("synth_crc", snap_crc);
    line("dac16_exp_crc", exp_dac_crc);

    /* 4. Initialize DAC1 (GPIO25) + execute Windows A (16 kHz), B (8 kHz), and C (muted neg ctrl). */
    int dac_ok = ebm_dac_lx6_init(1u);
    line("dac_init", (u32)dac_ok);

    /* Window A: 16 kHz live playback (250 ms = ~4,000 ISR firings) with 512-byte DAC1 readback trace. */
    u32 a_samp = 0u, a_und = 0u, a_prod = 0u, a_cyc = 0u, a_hz10 = 0u;
    int a_ok = run_dac_window(16000u, 0u, 250000u, 1u, &a_samp, &a_und, &a_prod, &a_cyc, &a_hz10);
    u32 a_tlen = ebm_dac_lx6_trace_len();
    u32 a_rb_crc = ~ebm_crc32c_update(0xffffffffu, g_dac_trace, TRACE_CAP);
    u32 a_min = 255u, a_max = 0u, a_mism = 0u;
    for (u32 i = 0u; i < TRACE_CAP; ++i) {
        u32 v = g_dac_trace[i];
        if (v < a_min) a_min = v;
        if (v > a_max) a_max = v;
        if (g_dac_trace[i] != g_expected_u8[i]) a_mism++;
    }
    u32 a_crc_match = (a_ok && a_tlen == TRACE_CAP && a_mism == 0u && a_rb_crc == exp_dac_crc) ? 1u : 0u;
    line("dac16_ok", (u32)a_ok);
    line("dac16_samples", a_samp);
    line("dac16_underruns", a_und);
    line("dac16_cpu1_prod", a_prod);
    line("dac16_ccount", a_cyc);
    line("dac16_hz_x10", a_hz10);
    line("dac16_trace_len", a_tlen);
    line("dac16_rb_crc", a_rb_crc);
    line("dac16_rb_mism", a_mism);
    line("dac16_rb_min", a_min);
    line("dac16_rb_max", a_max);
    line("dac16_crc_match", a_crc_match);

    /* Window B: 8 kHz live rate verification (125 ms = ~1,000 ISR firings, 0 underruns). */
    u32 b_samp = 0u, b_und = 0u, b_prod = 0u, b_cyc = 0u, b_hz10 = 0u;
    int b_ok = run_dac_window(8000u, 0u, 125000u, 0u, &b_samp, &b_und, &b_prod, &b_cyc, &b_hz10);
    line("dac8_ok", (u32)b_ok);
    line("dac8_samples", b_samp);
    line("dac8_underruns", b_und);
    line("dac8_cpu1_prod", b_prod);
    line("dac8_ccount", b_cyc);
    line("dac8_hz_x10", b_hz10);

    /* Window C: Fail-closed muted-synth negative control (16 kHz, 64 ms -> flat midpoint 0x80). */
    u32 c_samp = 0u, c_und = 0u, c_prod = 0u, c_cyc = 0u, c_hz10 = 0u;
    int c_ok = run_dac_window(16000u, 1u, 64000u, 1u, &c_samp, &c_und, &c_prod, &c_cyc, &c_hz10);
    u32 c_tlen = ebm_dac_lx6_trace_len();
    u32 c_rb_crc = ~ebm_crc32c_update(0xffffffffu, g_dac_trace, TRACE_CAP);
    u32 c_min = 255u, c_max = 0u, c_non_mid = 0u;
    for (u32 i = 0u; i < TRACE_CAP; ++i) {
        u32 v = g_dac_trace[i];
        if (v < c_min) c_min = v;
        if (v > c_max) c_max = v;
        if (v != 0x80u) c_non_mid++;
    }
    u32 mute_pass = (c_ok && c_und == 0u && c_tlen == TRACE_CAP &&
                     c_min == 0x80u && c_max == 0x80u && c_non_mid == 0u &&
                     c_rb_crc != a_rb_crc) ? 1u : 0u;
    line("mute_ok", (u32)c_ok);
    line("mute_samples", c_samp);
    line("mute_underruns", c_und);
    line("mute_trace_len", c_tlen);
    line("mute_rb_min", c_min);
    line("mute_rb_max", c_max);
    line("mute_non_mid", c_non_mid);
    line("mute_rb_crc", c_rb_crc);
    line("mute_neg_pass", mute_pass);

    /* Park DAC1 cleanly at mid-scale 0x80. */
    ebm_dac_lx6_write(0u, 0x80u);

    /* 5. Emit EBM1 v1 CRC-32C audio+telemetry stream + CLOSE record over UART0. */
    line("EBM1_BEGIN", 256u);
    ebm_stream_out_t stream;
    ebm_stream_init(&stream, ebm_serial_sink, NULL);
    (void)ebm_stream_emit_i16(&stream, g_export_pcm, 256u);
    (void)ebm_stream_close(&stream, 1);
    flush();

    u32 ts_end = temperature();
    line("tsens_end", ts_end);
    line("DONE", ts_end);
    return 0;
}
