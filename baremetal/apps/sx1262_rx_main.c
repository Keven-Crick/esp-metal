/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Receive-only SX1262 suite for the Heltec WiFi LoRa 32 V4.3 (HTIT-WB32LAF without display:
 * ESP32-S3R2 + SX1262 + KCT8103L FEM).
 *
 * HARD ZERO-TX INVARIANT:
 *   - Zero SX1262 TX opcodes (compile-time & runtime allowlist refusal verified live)
 *   - FEM TX/PA pins (V4.3 KCT8103L PA_CTX=GPIO5, V4.2 GC1109 PA_CPS=GPIO46) held LOW (0)
 *   - Zero Wi-Fi/BLE TX, zero closed-PHY blobs, zero ROM calls, zero libgcc. */
#include "ebm.h"
#include "ebm_types.h"
#include "gpio_hal.h"
#include "sx1262_rx.h"
#include "quad_psram.h"
#include "ebm_radio_inspect.h"
#include "ebm_telemetry.h"

#define MAX_SWEEP_RECS 520u

static i16 g_ebm_recs[MAX_SWEEP_RECS * 4u];
static u16 g_sar_scratch[128];
static u8  g_lora_pkt[64];

static void pack_rec(u32 idx, const ebm_sx1262_freq_pt_t *pt)
{
    u32 k = idx * 4u;
    g_ebm_recs[k + 0u] = (i16)(pt->freq_khz / 100u); /* 0.1 MHz units */
    g_ebm_recs[k + 1u] = (i16)pt->rx_err;
    g_ebm_recs[k + 2u] = (i16)(((u16)(pt->img_err & 0xffu) << 8) | (u16)pt->status);
    g_ebm_recs[k + 3u] = (i16)(((u16)pt->rssi_min_raw << 8) | (u16)pt->rssi_avg_raw);
}

static void emit_ebm1_recs(const char *tag, u32 n_recs, int ok_flag)
{
    u32 total_i16 = n_recs * 4u;
    line(tag, total_i16);
    ebm_stream_out_t st;
    ebm_stream_init(&st, ebm_serial_sink, NULL);
    u32 off = 0u;
    while (off < total_i16) {
        u32 chunk = total_i16 - off;
        if (chunk > 512u) chunk = 512u;
        (void)ebm_stream_emit_i16(&st, g_ebm_recs + off, chunk);
        off += chunk;
    }
    (void)ebm_stream_close(&st, ok_flag);
    newline();
    flush();
}

static u32 pack_be32(const u8 *b)
{
    return ((u32)b[0] << 24) | ((u32)b[1] << 16) | ((u32)b[2] << 8) | (u32)b[3];
}

typedef struct {
    u32 n_bins;
    u32 lock_ok;
    u32 pll_errs;
    u32 rssi_min_raw;
    u32 rssi_max_raw;
    u32 rssi_sum_raw;
    u32 peak_freq_khz;
} win_stat_t;

static int run_window(ebm_sx1262_t *dev, u32 start_khz, u32 step_khz, u32 n_bins,
                      u8 rx_bw_code, u32 *rec_idx, win_stat_t *st)
{
    st->n_bins = n_bins;
    st->lock_ok = 0u;
    st->pll_errs = 0u;
    st->rssi_min_raw = 0xffu;
    st->rssi_max_raw = 0u;
    st->rssi_sum_raw = 0u;
    st->peak_freq_khz = start_khz;

    if (ebm_sx1262_set_gfsk_rx(dev, rx_bw_code) != EBM_SX1262_OK) return 0;
    u8 gain = 0x96u;
    if (ebm_sx1262_write_reg(dev, EBM_SX1262_REG_RX_GAIN, &gain, 1u) != EBM_SX1262_OK) return 0;

    u8 f1 = 0u, f2 = 0u;
    u32 mid_mhz = (start_khz + (step_khz * (n_bins / 2u))) / 1000u;
    ebm_sx1262_img_cal_band(mid_mhz, &f1, &f2);
    (void)ebm_sx1262_clear_dev_errors(dev);
    if (ebm_sx1262_calibrate_image(dev, f1, f2) != EBM_SX1262_OK) return 0;

    for (u32 i = 0u; i < n_bins; ++i) {
        u32 f_khz = start_khz + i * step_khz;
        ebm_sx1262_freq_pt_t pt;
        if (ebm_sx1262_probe_freq(dev, f_khz, 0, 4u, 600u, &pt) != EBM_SX1262_OK) return 0;
        if (*rec_idx < MAX_SWEEP_RECS) pack_rec((*rec_idx)++, &pt);
        if (pt.rx_err & EBM_SX1262_ERR_PLL_LOCK) st->pll_errs++;
        else if (((pt.status >> 4) & 7u) == 5u) st->lock_ok++;
        if (pt.rssi_min_raw < st->rssi_min_raw) {
            st->rssi_min_raw = pt.rssi_min_raw;
            st->peak_freq_khz = f_khz;
        }
        if (pt.rssi_max_raw > st->rssi_max_raw) st->rssi_max_raw = pt.rssi_max_raw;
        st->rssi_sum_raw += (u32)pt.rssi_avg_raw;
    }
    return 1;
}

static void log_win(const char *pfx, const win_stat_t *st)
{
    u32 avg_raw = st->n_bins ? ((st->rssi_sum_raw + (st->n_bins >> 1)) / st->n_bins) : 0xffu;
    text(pfx); field("_bins=", st->n_bins); newline();
    text(pfx); field("_lock=", st->lock_ok); newline();
    text(pfx); field("_pllerr=", st->pll_errs); newline();
    text(pfx); field("_min_raw=", st->rssi_min_raw); newline();
    text(pfx); field("_avg_raw=", avg_raw); newline();
    text(pfx); field("_max_raw=", st->rssi_max_raw); newline();
    text(pfx); field("_peak_khz=", st->peak_freq_khz); newline();
}

int main(void)
{
    /* Wait 50 ms so the USB-Serial/JTAG host reader settles after MEM_END (RAM) or a hard reset over RTS (flash). */
    delay_us(50000u);
    send_log();
    u32 ts0 = temperature();
    line("tsens", ts0);

    ebm_emit_who1(HF ? "ebm-s3-sx1262-rx-flash" : "ebm-s3-sx1262-rx-ram", 2097152u, 1);

    int irq_ok = irq_test();
    line("irq_ok", (u32)irq_ok);

    /* ==================== SECTION 1: 2 MiB QUAD PSRAM (ESP32-S3R2 CS1) ==================== */
    ebm_quad_psram_res_t qp;
    int qp_ok = ebm_quad_psram_test(&qp);
    line("qp_ok", (u32)qp_ok);
    line("qp_id0", qp.id_word0);
    line("qp_id1", qp.id_word1);
    line("qp_bytes", qp.detected_bytes);
    line("qp_spi1_ok", (u32)qp.spi1_probe_ok);
    line("qp_spi1_val", qp.spi1_probe_val);
    line("qp_map_ok", (u32)qp.map_ok);
    line("qp_bad", qp.bad_words);
    line("qp_crc32c", qp.prbs_crc32c);
    line("qp_wcyc", qp.write_cyc);
    line("qp_rcyc", qp.read_cyc);
    line("qp_neg_ok", (u32)qp.neg_mut_caught);
    line("qp_handoff_ok", (u32)qp.handoff_ok);
    line("qp_fail", (u32)qp.fail_stage);

    /* ==================== SECTION 2: PASSIVE CLOCK, NOISE AND DMA DESCRIPTOR CHECK ==================== */
    ebm_clk_inspect_t clk;
    int clk_ok = ebm_radio_inspect_clocks(&clk, 64u);
    ebm_sar_stats_t sar;
    int sar_ok = ebm_radio_sar_noise_floor(3u, 128u, g_sar_scratch, &sar);
    ebm_rx_ring_desc_t rdesc;
    int rdesc_ok = ebm_rx_ring_init_sar_desc(&rdesc, (u32)(uptr)g_sar_scratch & ~15u,
                                             256u, 4u, 100000u, &clk);
    line("rad_clk_ok", (u32)clk_ok);
    line("rad_slow_hz", clk.est_slow_hz);
    line("rad_fast_hz", clk.est_fast_hz);
    line("rad_sar_ok", (u32)sar_ok);
    line("rad_sar_min", (u32)sar.min_code);
    line("rad_sar_max", (u32)sar.max_code);
    line("rad_sar_mean_q8", sar.mean_q8);
    line("rad_sar_var_q8", sar.var_q8);
    line("rad_rdesc_ok", (u32)rdesc_ok);
    line("rad_tx_touched", (u32)clk.tx_touched);

    /* ==================== SECTION 3: HELTEC V4.3 FEM & SX1262 SILICON ID ==================== */
    ebm_sx1262_pins_t pins;
    ebm_sx1262_default_heltec_v43_pins(&pins);
    ebm_sx1262_t sx;
    int bus_ok = (ebm_sx1262_init_bus(&sx, &pins, 8000000u) == EBM_SX1262_OK) ? 1 : 0;
    int rst_ok = bus_ok && (ebm_sx1262_hw_reset(&sx) == EBM_SX1262_OK);

    line("sx_bus_ok", (u32)bus_ok);
    line("sx_spi_hz", sx.spi_actual_hz);
    line("sx_rst_ok", (u32)rst_ok);
    line("fem_csd_vfem0", (u32)sx.fem_csd_vfem0);
    line("fem_csd_vfem1", (u32)sx.fem_csd_vfem1);
    line("fem_is_v43", (u32)sx.fem_is_v43);
    line("fem_ctx_lvl", (u32)ebm_gpio_read(pins.fem_ctx));
    line("fem_v42_cps_lvl", (u32)ebm_gpio_read(pins.fem_v42_cps));

    u8 st_init = 0u, gain_def = 0u;
    u8 sw_buf[2] = {0u, 0u};
    u8 ver_buf[16];
    for (u32 i = 0u; i < 16u; ++i) ver_buf[i] = 0u;
    u16 err_init = 0xffffu;

    int ro_ok = rst_ok;
    ro_ok = ro_ok && (ebm_sx1262_get_status(&sx, &st_init) == EBM_SX1262_OK);
    ro_ok = ro_ok && (ebm_sx1262_read_reg(&sx, EBM_SX1262_REG_LORA_SYNC_MSB, sw_buf, 2u) == EBM_SX1262_OK);
    ro_ok = ro_ok && (ebm_sx1262_read_reg(&sx, EBM_SX1262_REG_VERSION_STR, ver_buf, 16u) == EBM_SX1262_OK);
    ro_ok = ro_ok && (ebm_sx1262_read_reg(&sx, EBM_SX1262_REG_RX_GAIN, &gain_def, 1u) == EBM_SX1262_OK);
    ro_ok = ro_ok && (ebm_sx1262_get_dev_errors(&sx, &err_init) == EBM_SX1262_OK);

    u32 sync_def = ((u32)sw_buf[0] << 8) | (u32)sw_buf[1];
    line("sx_ro_ok", (u32)ro_ok);
    line("sx_st_init", (u32)st_init);
    line("sx_sync_def", sync_def);
    line("sx_gain_def", (u32)gain_def);
    line("sx_err_init", (u32)err_init);
    line("sx_ver_w0", pack_be32(ver_buf + 0u));
    line("sx_ver_w1", pack_be32(ver_buf + 4u));
    line("sx_ver_w2", pack_be32(ver_buf + 8u));
    line("sx_ver_w3", pack_be32(ver_buf + 12u));

    /* Live fail-closed TX-opcode & TX-register rejection negative controls */
    u32 xfers_before_neg = sx.spi_xfers;
    static const u8 forb_ops[6] = {
        EBM_SX1262_FORBIDDEN_SET_TX, EBM_SX1262_FORBIDDEN_SET_TX_CW,
        EBM_SX1262_FORBIDDEN_SET_TX_PRE, EBM_SX1262_FORBIDDEN_SET_PA_CFG,
        EBM_SX1262_FORBIDDEN_SET_TX_PARAM, EBM_SX1262_FORBIDDEN_WRITE_BUF
    };
    u32 neg_refused = 0u;
    for (u32 i = 0u; i < 6u; ++i) {
        u8 cmd[5] = { forb_ops[i], 0u, 0u, 0u, 0u };
        if (ebm_sx1262_xfer(&sx, cmd, NULL, 4u) == EBM_SX1262_ERR_TX_FORBIDDEN) neg_refused++;
    }
    u8 txmod_dummy = 0x01u;
    int reg_neg_refused = (ebm_sx1262_write_reg(&sx, EBM_SX1262_REG_FORBIDDEN_TX_MOD,
                                                &txmod_dummy, 1u) == EBM_SX1262_ERR_TX_FORBIDDEN) ? 1 : 0;
    int tx_neg_ok = (neg_refused == 6u && reg_neg_refused == 1 &&
                     sx.spi_xfers == xfers_before_neg &&
                     sx.tx_blocked_count == 7u && sx.tx_touched == 0u &&
                     ebm_gpio_read(pins.fem_ctx) == 0 &&
                     ebm_gpio_read(pins.fem_v42_cps) == 0) ? 1 : 0;
    line("sx_tx_neg_ok", (u32)tx_neg_ok);
    line("sx_tx_blocked", sx.tx_blocked_count);

    int tcxo_ok = ro_ok && (ebm_sx1262_configure_tcxo_rx(&sx, 0x02u, 320u) == EBM_SX1262_OK);
    u16 err_post = 0xffffu;
    u8 gain_post = 0u, st_post = 0u;
    if (tcxo_ok) {
        tcxo_ok = (ebm_sx1262_get_dev_errors(&sx, &err_post) == EBM_SX1262_OK) &&
                  (ebm_sx1262_read_reg(&sx, EBM_SX1262_REG_RX_GAIN, &gain_post, 1u) == EBM_SX1262_OK) &&
                  (ebm_sx1262_get_status(&sx, &st_post) == EBM_SX1262_OK);
    }
    line("sx_tcxo_ok", (u32)(tcxo_ok && err_post == 0u && gain_post == 0x96u));
    line("sx_err_post", (u32)err_post);
    line("sx_gain_post", (u32)gain_post);
    line("sx_st_post", (u32)st_post);

    u8 rng_b[4] = {0u, 0u, 0u, 0u};
    int rng_ok = 0;
    if (tcxo_ok) {
        ebm_sx1262_freq_pt_t p915;
        if (ebm_sx1262_set_gfsk_rx(&sx, 0x09u) == EBM_SX1262_OK &&
            ebm_sx1262_probe_freq(&sx, 915000u, 1, 4u, 700u, &p915) == EBM_SX1262_OK &&
            ebm_sx1262_read_reg(&sx, EBM_SX1262_REG_RNG_0, rng_b, 4u) == EBM_SX1262_OK) {
            rng_ok = 1;
            line("sx_915_status", (u32)p915.status);
            line("sx_915_err", (u32)p915.rx_err);
            line("sx_915_rssi_raw", (u32)p915.rssi_avg_raw);
        }
    }
    line("sx_rng_ok", (u32)rng_ok);
    line("sx_rng_word", pack_be32(rng_b));
    line("tsens_mid1", temperature());

    /* ==================== SECTION 4: BEYOND-SPEC CONTINUOUS PLL & CLIFF SWEEP ==================== */
    /* 100% RX-only GFSK (467 kHz BW, RX boosted gain, FEM RX-LNA ON):
     *   [0..30]    34.0..40.0 MHz @ 0.2 MHz (31 pts, no imgcal -> exact lower PLL_LOCK_ERR cliff)
     *   [31..84]   50..150 MHz @ 2 MHz + {137, 145, 149} MHz (54 pts, odd-aligned imgcal)
     *   [85..164]  160..950 MHz @ 10 MHz (80 pts, full datasheet band, odd-aligned/ISM imgcal)
     *   [165..259] 960..1430 MHz @ 5 MHz (95 pts, above-spec UHF/L-band incl. 1030/1090 MHz)
     *   [260..300] 1440.0..1448.0 MHz @ 0.2 MHz (41 pts, no imgcal -> exact upper PLL_LOCK_ERR cliff) */
    u32 pll_n = 0u;
    u32 lo_unlock_khz = 0u, lo_lock_khz = 0u;
    u32 hi_lock_khz = 0u, hi_unlock_khz = 0u;
    u32 inband_lock = 0u, inband_err = 0u;
    int pll_sweep_ok = tcxo_ok && (ebm_sx1262_set_gfsk_rx(&sx, 0x09u) == EBM_SX1262_OK);
    u8 g96 = 0x96u;
    pll_sweep_ok = pll_sweep_ok && (ebm_sx1262_write_reg(&sx, EBM_SX1262_REG_RX_GAIN, &g96, 1u) == EBM_SX1262_OK);

    /* 4a. Exact lower PLL_LOCK_ERR cliff: 34.0..40.0 MHz @ 0.2 MHz (31 pts) */
    for (u32 fk = 34000u; pll_sweep_ok && fk <= 40000u; fk += 200u) {
        ebm_sx1262_freq_pt_t pt;
        if (ebm_sx1262_probe_freq(&sx, fk, 0, 3u, 700u, &pt) != EBM_SX1262_OK) { pll_sweep_ok = 0; break; }
        pack_rec(pll_n++, &pt);
        int locked = !(pt.rx_err & EBM_SX1262_ERR_PLL_LOCK) && (((pt.status >> 4) & 7u) == 5u);
        if (!locked) lo_unlock_khz = fk;
        else if (lo_lock_khz == 0u) lo_lock_khz = fk;
    }

    /* 4b. Below-spec VHF sweep: 50..150 MHz @ 2 MHz + {137, 145, 149} MHz (54 pts) */
    static const u32 vhf_extra[3] = { 137u, 145u, 149u };
    for (u32 mhz = 50u; pll_sweep_ok && mhz <= 150u; mhz += 2u) {
        ebm_sx1262_freq_pt_t pt;
        if (ebm_sx1262_probe_freq(&sx, mhz * 1000u, 1, 3u, 650u, &pt) != EBM_SX1262_OK) { pll_sweep_ok = 0; break; }
        pack_rec(pll_n++, &pt);
        if (mhz == 150u) {
            line("pll_150_err", pt.rx_err);
            line("pll_150_img", pt.img_err);
            line("pll_150_rssi", pt.rssi_avg_raw);
        }
    }
    for (u32 i = 0u; pll_sweep_ok && i < 3u; ++i) {
        u32 mhz = vhf_extra[i];
        ebm_sx1262_freq_pt_t pt;
        if (ebm_sx1262_probe_freq(&sx, mhz * 1000u, 1, 3u, 650u, &pt) != EBM_SX1262_OK) { pll_sweep_ok = 0; break; }
        pack_rec(pll_n++, &pt);
        text("pll_"); number(mhz); field("_err=", pt.rx_err); newline();
        text("pll_"); number(mhz); field("_img=", pt.img_err); newline();
        text("pll_"); number(mhz); field("_rssi=", pt.rssi_avg_raw); newline();
    }

    /* 4c. Full datasheet in-band survey: 160..950 MHz @ 10 MHz (80 pts) */
    for (u32 mhz = 160u; pll_sweep_ok && mhz <= 950u; mhz += 10u) {
        ebm_sx1262_freq_pt_t pt;
        if (ebm_sx1262_probe_freq(&sx, mhz * 1000u, 1, 3u, 600u, &pt) != EBM_SX1262_OK) { pll_sweep_ok = 0; break; }
        pack_rec(pll_n++, &pt);
        if (!(pt.rx_err & EBM_SX1262_ERR_PLL_LOCK) && (((pt.status >> 4) & 7u) == 5u)) inband_lock++;
        else inband_err++;
    }

    /* 4d. Above-spec UHF/L-band sweep: 960..1430 MHz @ 5 MHz (95 pts) */
    for (u32 mhz = 960u; pll_sweep_ok && mhz <= 1430u; mhz += 5u) {
        ebm_sx1262_freq_pt_t pt;
        int do_ic = (mhz <= 1020u) ? 1 : 0;
        if (ebm_sx1262_probe_freq(&sx, mhz * 1000u, do_ic, 3u, 650u, &pt) != EBM_SX1262_OK) { pll_sweep_ok = 0; break; }
        pack_rec(pll_n++, &pt);
        if (mhz == 960u || mhz == 1030u || mhz == 1090u || mhz == 1280u || mhz == 1430u) {
            text("pll_"); number(mhz); field("_err=", pt.rx_err); newline();
            text("pll_"); number(mhz); field("_rssi=", pt.rssi_avg_raw); newline();
        }
    }

    /* 4e. Exact upper PLL_LOCK_ERR cliff: 1440.0..1448.0 MHz @ 0.2 MHz (41 pts) */
    for (u32 fk = 1440000u; pll_sweep_ok && fk <= 1448000u; fk += 200u) {
        ebm_sx1262_freq_pt_t pt;
        if (ebm_sx1262_probe_freq(&sx, fk, 0, 3u, 700u, &pt) != EBM_SX1262_OK) { pll_sweep_ok = 0; break; }
        pack_rec(pll_n++, &pt);
        int locked = !(pt.rx_err & EBM_SX1262_ERR_PLL_LOCK) && (((pt.status >> 4) & 7u) == 5u);
        if (locked) hi_lock_khz = fk;
        else if (hi_unlock_khz == 0u) hi_unlock_khz = fk;
    }

    /* Relock VCO off the 1448 MHz rail before running the CalibrateImage parity control. */
    if (pll_sweep_ok) {
        ebm_sx1262_freq_pt_t relock;
        (void)ebm_sx1262_probe_freq(&sx, 150000u, 0, 1u, 600u, &relock);
    }

    /* 4f. CalibrateImage low-band even-vs-odd parity control (f1=32..43, f2=f1+2) */
    u32 ic_even_err = 0u, ic_odd_ok = 0u;
    for (u32 f1 = 32u; pll_sweep_ok && f1 <= 43u; ++f1) {
        u16 err = 0u;
        (void)ebm_sx1262_set_standby(&sx, 0u);
        (void)ebm_sx1262_clear_dev_errors(&sx);
        (void)ebm_sx1262_calibrate_image(&sx, (u8)f1, (u8)(f1 + 2u));
        (void)ebm_sx1262_get_dev_errors(&sx, &err);
        if (f1 & 1u) { if (err == 0u) ic_odd_ok++; }
        else         { if (err & EBM_SX1262_ERR_IMG_CALIB) ic_even_err++; }
    }

    line("pll_sweep_ok", (u32)pll_sweep_ok);
    line("pll_pts", pll_n);
    line("pll_lo_max_unlock_khz", lo_unlock_khz);
    line("pll_lo_min_lock_khz", lo_lock_khz);
    line("pll_inband_lock", inband_lock);
    line("pll_inband_err", inband_err);
    line("pll_hi_max_lock_khz", hi_lock_khz);
    line("pll_hi_min_unlock_khz", hi_unlock_khz);
    line("ic_even_err_cnt", ic_even_err);
    line("ic_odd_ok_cnt", ic_odd_ok);

    /* Export all 301 PLL sweep records via EBM1 v1 CRC-32C */
    emit_ebm1_recs("EBM1_PLL_BEGIN", pll_n, pll_sweep_ok);

    /* 4g. Narrowband (19.5 kHz DSB BW, FEM OFF) crystal-harmonic LO-tracking proof!
     * Proves the physical LO actually tunes to 96, 128, 480, 960, 1080, 1120, 1200, 1280 MHz
     * by detecting on-board 32 MHz TCXO & 40 MHz ESP32-S3 XTAL harmonics (zero external antenna!). */
    ebm_sx1262_set_fem_rx(&sx, 0);
    int lo_track_ok = pll_sweep_ok && (ebm_sx1262_set_gfsk_rx(&sx, 0x1Du /* 19.5 kHz */) == EBM_SX1262_OK);
    lo_track_ok = lo_track_ok && (ebm_sx1262_write_reg(&sx, EBM_SX1262_REG_RX_GAIN, &g96, 1u) == EBM_SX1262_OK);
    static const u32 lo_centers[8] = {
        96000u, 128000u, 480000u, 960000u, 1080000u, 1120000u, 1200000u, 1280000u
    };
    u32 lo_hits = 0u;
    for (u32 i = 0u; lo_track_ok && i < 8u; ++i) {
        u32 c = lo_centers[i];
        u32 best_fk = c, best_r = 255u, bg_sum = 0u, bg_cnt = 0u;
        for (int dk = -80; dk <= 80; dk += 10) {
            u32 fk = (u32)((int)c + dk);
            ebm_sx1262_freq_pt_t pt;
            if (ebm_sx1262_probe_freq(&sx, fk, 0, 3u, 900u, &pt) != EBM_SX1262_OK) { lo_track_ok = 0; break; }
            if (pt.rssi_avg_raw < best_r) { best_r = pt.rssi_avg_raw; best_fk = fk; }
            if (dk <= -50 || dk >= 50) { bg_sum += pt.rssi_avg_raw; bg_cnt++; }
        }
        u32 bg_avg = bg_cnt ? ((bg_sum + (bg_cnt >> 1)) / bg_cnt) : 255u;
        u32 delta = (bg_avg > best_r) ? (bg_avg - best_r) : 0u;
        if (delta >= 6u) lo_hits++; /* >= +3.0 dB sharp crystal harmonic peak */
        text("lo_h"); number(i); field("_pk_khz=", best_fk); newline();
        text("lo_h"); number(i); field("_pk_raw=", best_r); newline();
        text("lo_h"); number(i); field("_bg_raw=", bg_avg); newline();
        text("lo_h"); number(i); field("_dhdb=", delta); newline();
    }
    line("lo_track_ok", (u32)lo_track_ok);
    line("lo_track_hits", lo_hits);
    line("tsens_mid2", temperature());

    /* ==================== SECTION 5: LIVE WINDOW FSK SPECTRUM SWEEPS ==================== */
    /* Antenna attached: 915 MHz coil (out-of-band mismatch loss at 400/433 MHz honestly disclosed). */
    u32 win_n = 0u;
    win_stat_t w400, w433, w863_on, w863_off, w902;
    int win_ok = lo_track_ok;

    ebm_sx1262_set_fem_rx(&sx, 1); /* KCT8103L RX-LNA ON */
    if (win_ok) win_ok = run_window(&sx, 400000u, 100u, 61u,  0x0Bu /* 117.3 kHz */, &win_n, &w400);
    if (win_ok) win_ok = run_window(&sx, 433000u, 100u, 51u,  0x0Bu /* 117.3 kHz */, &win_n, &w433);
    if (win_ok) win_ok = run_window(&sx, 863000u, 500u, 131u, 0x09u /* 467 kHz */,   &win_n, &w863_on);

    /* Matched control: 863..928 MHz with FEM SHUTDOWN (VFEM=0, CSD=0, CTX=0) */
    ebm_sx1262_set_fem_rx(&sx, 0);
    if (win_ok) win_ok = run_window(&sx, 863000u, 500u, 131u, 0x09u /* 467 kHz */,   &win_n, &w863_off);

    /* Back to RX-LNA ON for 902..928 MHz fine US ISM zoom */
    ebm_sx1262_set_fem_rx(&sx, 1);
    if (win_ok) win_ok = run_window(&sx, 902000u, 200u, 131u, 0x0Au /* 234.3 kHz */, &win_n, &w902);

    line("win_sweep_ok", (u32)win_ok);
    line("win_pts", win_n);
    if (win_ok) {
        log_win("w400", &w400);
        log_win("w433", &w433);
        log_win("w863on", &w863_on);
        log_win("w863off", &w863_off);
        log_win("w902", &w902);
    }

    emit_ebm1_recs("EBM1_WIN_BEGIN", win_n, win_ok);

    /* ==================== SECTION 6: LORA RX PREAMBLE/PACKET MONITOR (SF7..SF12) ==================== */
    int lora_ok = win_ok;
    static const u32 mon_freq[7] = { 915000u, 915000u, 915000u, 915000u, 915000u, 915000u, 906875u };
    static const u8  mon_sf[7]   = { 7u, 8u, 9u, 10u, 11u, 12u, 11u };
    static const u8  mon_bw[7]   = { 0x04u, 0x04u, 0x04u, 0x04u, 0x04u, 0x04u, 0x05u };
    static const u16 mon_sw[7]   = { 0x1424u, 0x1424u, 0x1424u, 0x1424u, 0x1424u, 0x1424u, 0x2B24u };

    u32 lora_tot_pre = 0u, lora_tot_pkt = 0u;
    for (u32 m = 0u; lora_ok && m < 7u; ++m) {
        ebm_sx1262_lora_mon_t lm;
        if (ebm_sx1262_lora_monitor(&sx, mon_freq[m], mon_sf[m], mon_bw[m],
                                    mon_sw[m], 350u, &lm, g_lora_pkt, sizeof(g_lora_pkt)) != EBM_SX1262_OK) {
            lora_ok = 0; break;
        }
        lora_tot_pre += lm.preambles;
        lora_tot_pkt += lm.rx_done;
        text("lora_m"); number(m); field("_sf=", lm.sf); newline();
        text("lora_m"); number(m); field("_fk=", lm.freq_khz); newline();
        text("lora_m"); number(m); field("_pre=", lm.preambles); newline();
        text("lora_m"); number(m); field("_hdr=", lm.headers); newline();
        text("lora_m"); number(m); field("_pkt=", lm.rx_done); newline();
        text("lora_m"); number(m); field("_crc=", lm.crc_err); newline();
        text("lora_m"); number(m); field("_rssi=", ((u32)lm.rssi_min_raw << 16) |
                                                   ((u32)lm.rssi_avg_raw << 8) |
                                                   (u32)lm.rssi_max_raw); newline();
        if (lm.rx_done > 0u) {
            text("lora_m"); number(m); field("_plen=", lm.last_pkt_len); newline();
            text("lora_m"); number(m); field("_prssi=", lm.last_pkt_rssi_raw); newline();
            text("lora_m"); number(m); field("_psnr=", (u32)(u8)lm.last_pkt_snr_q2); newline();
        }
    }
    line("lora_mon_ok", (u32)lora_ok);
    line("lora_tot_pre", lora_tot_pre);
    line("lora_tot_pkt", lora_tot_pkt);

    /* Clean shutdown: STDBY_RC + FEM OFF (VFEM=0, CSD=0, CTX=0, CPS=0) */
    (void)ebm_sx1262_set_standby(&sx, 0u);
    ebm_sx1262_set_fem_rx(&sx, 0);

    line("sx_spi_xfers", sx.spi_xfers);
    line("sx_dma_bytes", sx.dma_bytes);
    line("sx_tx_touched", sx.tx_touched);
    line("fem_ctx_end", (u32)ebm_gpio_read(pins.fem_ctx));
    line("fem_v42_cps_end", (u32)ebm_gpio_read(pins.fem_v42_cps));

    int all_ok = (irq_ok && qp_ok && clk_ok && sar_ok && rdesc_ok &&
                  ro_ok && sync_def == 0x1424u && tx_neg_ok &&
                  tcxo_ok && err_post == 0u && gain_post == 0x96u &&
                  pll_sweep_ok && inband_lock == 80u &&
                  lo_unlock_khz > 0u && hi_unlock_khz > 0u &&
                  lo_track_ok && lo_hits >= 5u &&
                  win_ok && lora_ok && sx.tx_touched == 0u &&
                  ebm_gpio_read(pins.fem_ctx) == 0 &&
                  ebm_gpio_read(pins.fem_v42_cps) == 0) ? 1 : 0;
    line("sx1262_all_ok", (u32)all_ok);
    line("DONE", temperature());
    return 0;
}
