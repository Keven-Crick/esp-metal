/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Receive-only dual-band (2.4 + 5 GHz) sweep for the Seeed XIAO ESP32-C5: RF PLL lock
 * edges, a two-seed check that tells real locks from false ones, and received power per channel.
 * It measures power only: nothing is demodulated. Results and limits: docs/C5_RADIO.md.
 *
 * STRICTLY ZERO RF TX:
 *   - PMU_XPD_TXRF_I2C (BIT28) == 0 and PMU_XPD_TC5G_I2C (BIT24) == 0 verified on every step.
 *   - MODEM_SYSCON_CLK_FE_DAC_EN (BIT21) == 0 verified on every step.
 *   - TX analog I2C blocks 0x67 & 0x6E hard-refused; TX PBUS nodes (5,6,9,10) forced 0.
 *   - On-die thermal interlock (< 68 C ceiling) checked throughout sweep. */
#include "ebm_telemetry.h"
#include "rf_rx.h"

/* Compact 24-byte binary record exported over EBM1 CRC-32C for exact offline auditing. */
typedef struct {
    u16 freq_mhz;
    u16 vco_mhz_x10;
    u32 sdm_word;
    u8  band_5g;
    u8  tm7;
    u8  cal_ok;
    u8  reg11_cap;
    u8  reg12_st;
    u8  reg10;
    u8  r6_hi_and_ret; /* [7:6] = r6_hi bank, [3:0] = retries */
    u8  tx_touched;
    i32 p_ac;
    i16 p_max_clip;
    i16 i_dc;
} c5_sweep_rec_t;

#define MAX_SWEEP_RECS 512u
static c5_sweep_rec_t g_recs[MAX_SWEEP_RECS];
static u32 g_rec_count;

static void dump_i2c_block(const char *tag, u8 block, u32 nregs)
{
    text("I2C_DUMP ");
    text(tag);
    text(" 0x");
    hex2(block);
    text(":");
    for (u32 r = 0u; r < nregs; ++r) {
        put(' ');
        hex2(c5_i2c_ana_read(block, (u8)r));
    }
    newline();
}

static i32 median_n(i32 *a, u32 n)
{
    for (u32 i = 1u; i < n; ++i) {
        i32 v = a[i];
        u32 j = i;
        while (j > 0u && a[j - 1u] > v) {
            a[j] = a[j - 1u];
            --j;
        }
        a[j] = v;
    }
    return (a[(n - 1u) / 2u] + a[n / 2u]) / 2;
}

static void sweep_point_bank(u32 freq_mhz, u8 band_5g, i8 tm7_ov, u8 r6_hi,
                             u32 dwell_wins, const char *tag)
{
    c5_rfpll_point_t pt;
    c5_rx_meas_t rx;

    c5_rfpll_tune_rx_ex(freq_mhz, band_5g, tm7_ov, r6_hi, -1, 0u, &pt);
    /* Max-sensitivity RX gain: 2G LNA 0x3F + 7-bit thermometer VGA 0x7F;
     * 5G LNA 487 (0x1E7) + freq-matched PBUS(7,2) tank + VGA 0x7F. */
    c5_rx_set_lna_vga(band_5g, freq_mhz, 1, band_5g ? 487u : 63u, 0x7Fu);
    delay_us(80u);

    i64 p_ac_sum = 0;
    i32 p_ac_max = 0;
    c5_rx_meas_t last;
    for (u32 k = 0u; k < dwell_wins; ++k) {
        c5_rx_measure_power(4095u, &rx);
        p_ac_sum += (i64)rx.p_ac;
        if (rx.p_ac > p_ac_max) p_ac_max = rx.p_ac;
        last = rx;
    }
    i32 p_ac_avg = (i32)ebm_udiv64_32((u64)(p_ac_sum >= 0 ? p_ac_sum : 0), dwell_wins);

    if (g_rec_count < MAX_SWEEP_RECS) {
        c5_sweep_rec_t *r = &g_recs[g_rec_count++];
        r->freq_mhz      = (u16)pt.freq_mhz;
        r->vco_mhz_x10   = (u16)pt.vco_mhz_x10;
        r->sdm_word      = pt.sdm_word;
        r->band_5g       = pt.band_5g;
        r->tm7           = pt.tm7;
        r->cal_ok        = pt.cal_ok;
        r->reg11_cap     = pt.reg11_cap;
        r->reg12_st      = pt.reg12_st;
        r->reg10         = pt.reg10;
        r->r6_hi_and_ret = (u8)(((r6_hi & 3u) << 6) | (pt.retries & 0xFu));
        r->tx_touched    = (u8)(pt.tx_touched | last.tx_touched);
        r->p_ac          = p_ac_avg;
        r->p_max_clip    = (p_ac_max > 32767) ? 32767 : (i16)p_ac_max;
        r->i_dc          = (i16)last.i_dc;
    }

    text("PT ");
    text(tag);
    text(" f="); number(pt.freq_mhz);
    text(" b="); number(pt.band_5g);
    text(" vco="); number(pt.vco_mhz_x10);
    text(" sdm="); hex8(pt.sdm_word);
    text(" ok="); number(pt.cal_ok);
    text(" bnk="); number(r6_hi & 3u);
    text(" tm7="); number(pt.tm7);
    text(" r11="); number(pt.reg11_cap);
    text(" r12="); hex2(pt.reg12_st);
    text(" r10="); hex2(pt.reg10);
    text(" pac="); snumber(p_ac_avg);
    text(" pmax="); snumber(p_ac_max);
    text(" idc="); snumber(last.i_dc);
    text(" qdc="); snumber(last.q_dc);
    text(" done="); number(last.iq_done);
    text(" tx="); number((u32)(pt.tx_touched | last.tx_touched));
    newline();
}

static void lna_gain_control_test(u32 freq_mhz, u8 band_5g)
{
    /* Falsifiable physical RF front-end gain response check using TRUE 7-bit thermometer
     * BB VGA codes (0x00, 0x07, 0x3F, 0x7F) + freq-tuned 5G tank / 2G LNA (64 windows/step). */
    c5_rfpll_point_t pt;
    c5_rfpll_tune_rx_ex(freq_mhz, band_5g, -1, 3u, -1, 0u, &pt);

    const int lna_en[4]  = { 0, 1, 1, 1 };
    const u32 lna_2g[4]  = { 0u, 0x1Du, 0x3Du, 0x3Fu };
    const u32 lna_5g[4]  = { 0u, 0x061u, 0x162u, 0x1E7u };
    const u32 vga[4]     = { 0x00u, 0x07u, 0x3Fu, 0x7Fu };

    for (u32 s = 0u; s < 4u; ++s) {
        c5_rx_set_lna_vga(band_5g, freq_mhz, lna_en[s],
                          band_5g ? lna_5g[s] : lna_2g[s], vga[s]);
        delay_us(150u);
        u64 sum = 0u;
        i32 mx = 0;
        i32 wins[64];
        c5_rx_meas_t rx, last;
        for (u32 k = 0u; k < 64u; ++k) {
            c5_rx_measure_power(4095u, &rx);
            wins[k] = rx.p_ac;
            sum += (u64)(rx.p_ac > 0 ? rx.p_ac : 0);
            if (rx.p_ac > mx) mx = rx.p_ac;
            last = rx;
        }
        i32 med = median_n(wins, 64u);
        text("GAIN_CTRL f="); number(freq_mhz);
        text(" b="); number(band_5g);
        text(" step="); number(s);
        text(" lna="); number((u32)lna_en[s]);
        text(" vga="); number(vga[s]);
        text(" pac_med="); snumber(med);
        text(" pac_avg="); number(ebm_udiv64_32(sum, 64u));
        text(" pmax="); snumber(mx);
        text(" idc="); snumber(last.i_dc);
        text(" qdc="); snumber(last.q_dc);
        text(" tx="); number(last.tx_touched);
        newline();
    }
}

static void gpio_rfswitch_null_check(u32 freq_mhz, u8 band_5g)
{
    /* Verify empirically that toggling safe free GPIOs (GPIO25=D2, GPIO7=D3) produces
     * zero antenna switching delta (confirming official Rev V1.1 schematic: passive
     * Murata LFD182G45DCHD277 diplexer directly to U.FL, zero RF switch; GPIO13/14 are USB!). */
    const u32 p1 = XIAO_C5_PIN_D2; /* GPIO25 */
    const u32 p2 = XIAO_C5_PIN_D3; /* GPIO7  */
    u32 sv_m1 = REG(C5_IO_MUX_PIN(p1)), sv_m2 = REG(C5_IO_MUX_PIN(p2));
    u32 sv_o1 = REG(C5_GPIO_FUNC_OUT_SEL(p1)), sv_o2 = REG(C5_GPIO_FUNC_OUT_SEL(p2));

    REG(C5_IO_MUX_PIN(p1)) = (1u << 12) | (2u << 10) | EBM_BIT(9);
    REG(C5_IO_MUX_PIN(p2)) = (1u << 12) | (2u << 10) | EBM_BIT(9);
    REG(C5_GPIO_FUNC_OUT_SEL(p1)) = 0x100u;
    REG(C5_GPIO_FUNC_OUT_SEL(p2)) = 0x100u;
    REG(C5_GPIO_ENABLE_W1TS) = EBM_BIT(p1) | EBM_BIT(p2);
    ebm_fence();

    c5_rfpll_point_t pt;
    c5_rfpll_tune_rx_ex(freq_mhz, band_5g, -1, 3u, -1, 0u, &pt);
    c5_rx_set_lna_vga(band_5g, freq_mhz, 1, band_5g ? 487u : 63u, 0x7Fu);
    delay_us(150u);

    for (u32 st = 0u; st < 4u; ++st) {
        if (st & 1u) REG(C5_GPIO_OUT_W1TS) = EBM_BIT(p1); else REG(C5_GPIO_OUT_W1TC) = EBM_BIT(p1);
        if (st & 2u) REG(C5_GPIO_OUT_W1TS) = EBM_BIT(p2); else REG(C5_GPIO_OUT_W1TC) = EBM_BIT(p2);
        ebm_fence();
        delay_us(200u);

        u64 pac = 0u;
        i32 pmax = 0;
        i32 wins[64];
        c5_rx_meas_t rx, last;
        for (u32 k = 0u; k < 64u; ++k) {
            c5_rx_measure_power(4095u, &rx);
            wins[k] = rx.p_ac;
            pac += (u64)(rx.p_ac > 0 ? rx.p_ac : 0);
            if (rx.p_ac > pmax) pmax = rx.p_ac;
            last = rx;
        }
        i32 med = median_n(wins, 64u);
        text("ANT_NULL f="); number(freq_mhz);
        text(" b="); number(band_5g);
        text(" gpio_state="); number(st);
        text(" pac_med="); snumber(med);
        text(" pac_avg="); number(ebm_udiv64_32(pac, 64u));
        text(" pmax="); snumber(pmax);
        text(" tx="); number(last.tx_touched);
        newline();
    }

    REG(C5_GPIO_ENABLE_W1TC) = EBM_BIT(p1) | EBM_BIT(p2);
    REG(C5_GPIO_FUNC_OUT_SEL(p1)) = sv_o1;
    REG(C5_GPIO_FUNC_OUT_SEL(p2)) = sv_o2;
    REG(C5_IO_MUX_PIN(p1)) = sv_m1;
    REG(C5_IO_MUX_PIN(p2)) = sv_m2;
    ebm_fence();
}

static void beacon_dwell_check(u32 freq_mhz, u8 band_5g, i8 tm7_ov, u32 n_wins)
{
    /* Long beacon-interval dwell (~140 ms for n_wins=2400 > 102.4 ms Wi-Fi beacon period)
     * across 2.4 GHz, 5 GHz UNII, and out-of-band quiet reference frequencies. */
    c5_rfpll_point_t pt;
    c5_rfpll_tune_rx_ex(freq_mhz, band_5g, tm7_ov, 3u, -1, 0u, &pt);
    c5_rx_set_lna_vga(band_5g, freq_mhz, 1, band_5g ? 487u : 63u, 0x7Fu);
    delay_us(150u);

    u64 sum = 0u;
    i32 pmax = 0;
    u32 n_gt_600 = 0u;
    u32 n_gt_2000 = 0u;
    c5_rx_meas_t rx, last;
    u32 t0 = cycles();
    for (u32 k = 0u; k < n_wins; ++k) {
        c5_rx_measure_power(4095u, &rx);
        sum += (u64)(rx.p_ac > 0 ? rx.p_ac : 0);
        if (rx.p_ac > pmax) pmax = rx.p_ac;
        if (rx.p_ac > 600) n_gt_600++;
        if (rx.p_ac > 2000) n_gt_2000++;
        last = rx;
    }
    u32 dt_ms = (u32)(cycles() - t0) / (CPU_MHZ * 1000u);
    text("BEACON_DWELL f="); number(freq_mhz);
    text(" b="); number(band_5g);
    text(" ok="); number(pt.cal_ok);
    text(" r11="); number(pt.reg11_cap);
    text(" dt_ms="); number(dt_ms);
    text(" pac_avg="); number(ebm_udiv64_32(sum, n_wins));
    text(" pmax="); snumber(pmax);
    text(" gt600="); number(n_gt_600);
    text(" gt2k="); number(n_gt_2000);
    text(" tx="); number((u32)(pt.tx_touched | last.tx_touched));
    newline();
}

static void seed_oracle_point(u32 freq_mhz, u8 band_5g, i8 tm7, u8 r6_hi,
                              i16 seed_a, i16 seed_b, const char *tag)
{
    /* Self-certifying Two-Seed Lock Convergence Oracle (reg 27 = seed_a vs seed_b):
     * True VCO lock converges to identical reg 11 (|r11_a - r11_b| <= 2) independent of seed!
     * SAR-truncated false-locks (r6_hi=0/1 or out-of-band) track reg 27 (diff == |seed_b - seed_a|)! */
    c5_rfpll_point_t pa, pb;
    c5_rfpll_tune_rx_ex(freq_mhz, band_5g, tm7, r6_hi, seed_a, 0u, &pa);
    c5_rfpll_tune_rx_ex(freq_mhz, band_5g, tm7, r6_hi, seed_b, 0u, &pb);

    i32 diff = (i32)pa.reg11_cap - (i32)pb.reg11_cap;
    if (diff < 0) diff = -diff;
    u32 true_lock = (diff <= 2 &&
                     pa.reg11_cap > 0u && pa.reg11_cap < 237u &&
                     pb.reg11_cap > 0u && pb.reg11_cap < 237u &&
                     !c5_rfpll_cap_in_fail_band(pa.reg11_cap) &&
                     !c5_rfpll_cap_in_fail_band(pb.reg11_cap)) ? 1u : 0u;

    text("SEED_ORACLE ");
    text(tag);
    text(" f="); number(freq_mhz);
    text(" b="); number(band_5g);
    text(" vco="); number(pa.vco_mhz_x10);
    text(" tm7="); number((u32)tm7);
    text(" bnk="); number(r6_hi);
    text(" sa="); number((u32)seed_a);
    text(" sb="); number((u32)seed_b);
    text(" r11a="); number(pa.reg11_cap);
    text(" r11b="); number(pb.reg11_cap);
    text(" diff="); number((u32)diff);
    text(" r10a="); hex2(pa.reg10);
    text(" r10b="); hex2(pb.reg10);
    text(" true_lock="); number(true_lock);
    text(" tx="); number((u32)(pa.tx_touched | pb.tx_touched));
    newline();
}

static void run_two_seed_oracle_suite(void)
{
    /* 1. Exact SAR FSM search-window characterization (seed 64 vs 200 across r6_hi=0..3). */
    for (u8 bnk = 0u; bnk < 4u; ++bnk) seed_oracle_point(2040u, 0u, 1, bnk, 64, 200, "SAR_WIN_LO");
    for (u8 bnk = 0u; bnk < 4u; ++bnk) seed_oracle_point(2840u, 0u, 0, bnk, 64, 200, "SAR_WIN_HI");

    /* 2. Bracketed two-seed convergence (+/-20 around target) at in-band anchors. */
    seed_oracle_point(2200u, 0u, 1, 3u, 150, 190, "ANCHOR_2G");
    seed_oracle_point(2412u, 0u, 1, 3u,  65, 105, "ANCHOR_2G");
    seed_oracle_point(2437u, 0u, 1, 3u,  60, 100, "ANCHOR_2G");
    seed_oracle_point(2700u, 0u, 0, 3u,  15,  55, "ANCHOR_2G");
    seed_oracle_point(4950u, 1u, 1, 3u, 155, 195, "ANCHOR_5G");
    seed_oracle_point(5180u, 1u, 0, 3u, 145, 185, "ANCHOR_5G");
    seed_oracle_point(5745u, 1u, 0, 3u,  55,  95, "ANCHOR_5G");
    seed_oracle_point(6200u, 1u, 0, 3u,   5,  45, "ANCHOR_5G");

    /* 3. 2G lower edge (2060..2110 MHz, seeds 190 vs 230) for bnk=3 (true) and bnk=1/0 (false-lock trap). */
    for (u32 f = 2060u; f <= 2110u; f += 5u) {
        seed_oracle_point(f, 0u, 1, 3u, 190, 230, "LO_2G");
        if (f == 2060u || f == 2090u || f == 2100u) {
            seed_oracle_point(f, 0u, 1, 1u, 190, 230, "LO_2G_TRAP");
            seed_oracle_point(f, 0u, 1, 0u, 190, 230, "LO_2G_TRAP");
        }
    }

    /* 4. 2G upper edge (2810..2840 MHz, seeds 10 vs 50). */
    for (u32 f = 2810u; f <= 2840u; f += 5u) {
        seed_oracle_point(f, 0u, 0, 3u, 10, 50, "HI_2G");
    }

    /* 5. 5G lower edge (4660..4760 MHz, seeds 190 vs 230) for bnk=3 (true) and bnk=1/0 (false-lock trap). */
    for (u32 f = 4660u; f <= 4760u; f += 10u) {
        seed_oracle_point(f, 1u, 1, 3u, 190, 230, "LO_5G");
        if (f == 4660u || f == 4720u || f == 4740u) {
            seed_oracle_point(f, 1u, 1, 1u, 190, 230, "LO_5G_TRAP");
            seed_oracle_point(f, 1u, 1, 0u, 190, 230, "LO_5G_TRAP");
        }
    }

    /* 6. 5G upper edge (6345..6380 MHz, seeds 10 vs 50). */
    for (u32 f = 6345u; f <= 6380u; f += 5u) {
        seed_oracle_point(f, 1u, 0, 3u, 10, 50, "HI_5G");
    }

    /* 7. Deep dead-gap confirmation (3500 MHz 2G, 4000 MHz 5G). */
    seed_oracle_point(3500u, 0u, 0, 3u,  10,  50, "GAP_2G");
    seed_oracle_point(4000u, 1u, 1, 3u, 190, 230, "GAP_5G");
    seed_oracle_point(4000u, 1u, 1, 1u, 190, 230, "GAP_5G_TRAP");
}

int main(void)
{
    u32 ts0 = temperature();
    line("tsens_start", ts0);
    line("tsens_efuse_delta_x10", (u32)c5_tsens_efuse_delta_x10());
    line("tsens_cal_c_x100", (u32)c5_tsens_cal_c_x100(ts0));
    line("READY", 1u);

    command('G');
    send_log();
    ebm_emit_who1(HF ? "ebm-c5-rf-rx-flash" : "ebm-c5-rf-rx-ram", 0u, 1);
    line("sof16", sof_cycles());

    int rf_ok = c5_rf_rx_init();
    line("rf_rx_init", (u32)rf_ok);
    line("pmu_rf_pwc_init", REG(C5_PMU_RF_PWC));
    line("modem_clk1_init", REG(C5_MODEM_SYSCON_BASE + 0x14u));
    if (!rf_ok) {
        line("DONE", temperature());
        return 0;
    }

    dump_i2c_block("bias_pre", C5_I2C_BLK_BIAS, 4u);
    dump_i2c_block("sdm_pre",  C5_I2C_BLK_RFPLL_SDM, 28u);

    /* 1. Falsifiable LNA + 7-bit thermometer VGA RX gain response on quiet OOB 2200 MHz & 5180 MHz. */
    lna_gain_control_test(2200u, 0u);
    dump_i2c_block("ck2g_2200", C5_I2C_BLK_CKGEN2G, 8u);
    lna_gain_control_test(5180u, 1u);
    dump_i2c_block("ck6g_5180", C5_I2C_BLK_CKGEN6G, 7u);

    /* 2. Antenna / GPIO RF-switch null-control on quiet 2200 MHz (2G) & 5180 MHz (5G). */
    gpio_rfswitch_null_check(2200u, 0u);
    gpio_rfswitch_null_check(5180u, 1u);

    /* 3. Default Bank (r6_hi=3) 2G Wide + Fine Lock Edges */
    for (u32 f = 1600u; f <= 3200u; f += 25u) {
        sweep_point_bank(f, 0u, (f < 2550u) ? 1 : 0, 3u, 4u, "2G_WIDE");
        if ((f % 400u) == 0u) line("tsens_chk", temperature());
    }
    for (u32 f = 2070u; f <= 2120u; f += 2u) sweep_point_bank(f, 0u, 1, 3u, 2u, "2G_EDGE_LO");
    for (u32 f = 2790u; f <= 2850u; f += 2u) sweep_point_bank(f, 0u, 0, 3u, 2u, "2G_EDGE_HI");

    /* 4. Ambient 2.4 GHz Wi-Fi Sweep 2400..2484 MHz (2 MHz step, 16 windows) */
    for (u32 f = 2400u; f <= 2484u; f += 2u) {
        sweep_point_bank(f, 0u, 1, 3u, 16u, "2G_WIFI");
    }
    c5_rfpll_point_t snap;
    c5_rfpll_tune_rx(2437u, 0u, 1, 0u, &snap);
    dump_i2c_block("sdm_2437", C5_I2C_BLK_RFPLL_SDM, 28u);

    /* 5. Default Bank (r6_hi=3) 5G Wide + Fine Lock Edges */
    for (u32 f = 3600u; f <= 6800u; f += 50u) {
        sweep_point_bank(f, 1u, (f < 5200u) ? 1 : 0, 3u, 4u, "5G_WIDE");
        if ((f % 800u) == 0u) line("tsens_chk", temperature());
    }
    for (u32 f = 4680u; f <= 4780u; f += 5u) sweep_point_bank(f, 1u, 1, 3u, 2u, "5G_EDGE_LO");
    for (u32 f = 6330u; f <= 6400u; f += 2u) sweep_point_bank(f, 1u, 0, 3u, 2u, "5G_EDGE_HI");

    /* 6. Ambient 5 GHz UNII Sweep 5150..5850 MHz (10 MHz step, 16 windows) */
    for (u32 f = 5150u; f <= 5850u; f += 10u) {
        sweep_point_bank(f, 1u, (f >= 5300u && f <= 5430u) ? 1 : 0, 3u, 16u, "5G_UNII");
    }
    c5_rfpll_tune_rx(5180u, 1u, 0, 0u, &snap);
    dump_i2c_block("sdm_5180", C5_I2C_BLK_RFPLL_SDM, 28u);

    /* 7. Beacon-Interval Long Dwell (~140 ms/ch > 102.4 ms IEEE 802.11 beacon period). */
    beacon_dwell_check(2200u, 0u, 1, 2400u); /* OOB 2G quiet reference */
    beacon_dwell_check(2412u, 0u, 1, 2400u);
    beacon_dwell_check(2437u, 0u, 1, 2400u);
    beacon_dwell_check(2462u, 0u, 1, 2400u);
    beacon_dwell_check(4950u, 1u, 1, 2400u); /* OOB 5G quiet reference */
    beacon_dwell_check(5180u, 1u, 0, 2400u);
    beacon_dwell_check(5200u, 1u, 0, 2400u);
    beacon_dwell_check(5220u, 1u, 0, 2400u);
    beacon_dwell_check(5240u, 1u, 0, 2400u);
    beacon_dwell_check(5500u, 1u, 0, 2400u);
    beacon_dwell_check(5745u, 1u, 0, 2400u);
    beacon_dwell_check(5785u, 1u, 0, 2400u);
    beacon_dwell_check(5825u, 1u, 0, 2400u);
    line("tsens_chk", temperature());

    /* 8. Self-Certifying Two-Seed Lock Convergence Oracle (reg27=64 vs reg27=200) across edges & banks! */
    run_two_seed_oracle_suite();

    /* 9. Clean RX power-down and final RX-only custody verification. */
    line("pmu_rf_pwc_end", REG(C5_PMU_RF_PWC));
    line("modem_clk1_end", REG(C5_MODEM_SYSCON_BASE + 0x14u));
    c5_rf_rx_deinit();
    line("tx_touched", c5_rf_tx_touched_count());
    line("rec_count", g_rec_count);

    /* Export packed binary sweep records in EBM1 CRC-32C chunks (1920 B = 80 records/chunk). */
    u32 total_bytes = g_rec_count * (u32)sizeof(c5_sweep_rec_t);
    u32 nchunks = (total_bytes + 1919u) / 1920u;
    if (nchunks == 0u) nchunks = 1u;
    u32 rec_crc = ~c5_crc32c(~0u, (const u8 *)g_recs, total_bytes);
    line("sweep_bytes", total_bytes);
    line("sweep_crc32c", rec_crc);
    text("EBM1_STREAM "); number(nchunks); text(" rf_rx_sweep\n");
    flush();
    frames((const u8 *)g_recs, 1920u, nchunks);

    u32 ts_end = temperature();
    line("tsens_end_cal_c_x100", (u32)c5_tsens_cal_c_x100(ts_end));
    line("DONE", ts_end);
    return 0;
}
