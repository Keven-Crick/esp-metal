/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. ESP32-C5 core bring-up on the Seeed XIAO ESP32-C5, TARGET=ram or TARGET=flash.
 * Verifies: 48->240 MHz PLL + USB SOF mcycle, WDT disarm, WHO1, EBM1 CRC-32C framing,
 * TIMG0 RTC cali, on-die TSENS (<68 C interlock), GPIO, I2C0 scan, SAR ADC1 + BAT probe,
 * Quad PSRAM probe, and Flash XIP (when TARGET=flash). No radio code. */
#include "ebm_c5.h"
#include "ebm_telemetry.h"

static u16 g_sar_buf[128];
static u8  g_ebm_payload[2048];

int main(void)
{
    u32 ts0 = temperature();
    line("tsens_start", ts0);
    line("tsens_efuse_delta_x10", (u32)c5_tsens_efuse_delta_x10());
    line("tsens_cal_c_x100", (u32)c5_tsens_cal_c_x100(ts0));
    line("READY", 1u);

    command('G');
    send_log();
    ebm_emit_who1(HF ? "ebm-c5-bringup-flash" : "ebm-c5-bringup-ram", 8388608u, 0);

    /* 1. Verify 240 MHz CPU PLL via mcycle over 16 USB SOF frames (expected ~3,840,000 cycles). */
    u32 sof16 = sof_cycles();
    line("sof16", sof16);
    u32 est_cpu_khz = (sof16 > 0u) ? (sof16 / 16u) : 0u;
    line("cpu_est_khz", est_cpu_khz);

    /* 2. TIMG0 RTC calibration against 48 MHz XTAL (clk_sel=3: RC_SLOW ~150 kHz). */
    u32 cali_slow = c5_timg0_cali(3u, 64u);
    line("cali_slow_64", cali_slow);
    u32 est_slow_hz = cali_slow ? ebm_udiv64_32((u64)XTAL_MHZ * 1000000ULL * 64ULL, cali_slow) : 0u;
    line("est_slow_hz", est_slow_hz);
    line("tsens_dac", (u32)(c5_ana_read(C5_ANA_SAR, 6u) & 0x0Fu));

    /* 3. Safe GPIO test (GPIO25 D2 + GPIO27 USER_LED; USB & MSPI untouched). */
    u32 gpio_ok = c5_gpio_test();
    line("gpio_ok", gpio_ok);

    /* 4. I2C0 bus scan on XIAO D4/SDA=GPIO23, D5/SCL=GPIO24. */
    u32 i2c_idle = 0u, i2c_nfound = 0u;
    u8  i2c_addrs[16];
    u32 i2c_res = c5_i2c0_scan(&i2c_idle, i2c_addrs, &i2c_nfound);
    line("i2c0_idle", i2c_idle);
    line("i2c0_scan", i2c_res);
    line("i2c0_found", i2c_nfound);
    for (u32 i = 0u; i < i2c_nfound && i < 16u; ++i) {
        line("i2c0_addr", (u32)i2c_addrs[i]);
    }

    /* 5. SAR ADC1 live noise floor (CH0 / GPIO1 / D0) + XIAO BAT divider (CH5 / GPIO6 + GPIO26). */
    c5_sar_stats_t st;
    int sar_ok = c5_sar_adc1_noise(0u, 128u, g_sar_buf, &st);
    line("adc_start", c5_adc_start_value());
    line("adc_start_set", (c5_ana_read(C5_ANA_SAR, 1u) & 15u) << 8 | c5_ana_read(C5_ANA_SAR, 0u)); /* what the ADC has */
    line("sar_ok", (u32)sar_ok);
    if (sar_ok) {
        line("sar_min", st.min_code);
        line("sar_max", st.max_code);
        line("sar_mean_q8", st.mean_q8);
        line("sar_var_q8", st.var_q8);
    }
    u32 bat_off = 0u, bat_on = 0u;
    c5_xiao_bat_probe(&bat_off, &bat_on);
    line("bat_raw_off", bat_off);
    line("bat_raw_on", bat_on);

    /* 6. Quad PSRAM probe on SPIMEM1 CS1 (GPIO15). */
    c5_psram_info_t ps;
    c5_psram_probe(&ps);
    line("psram_det", ps.detected);
    line("psram_id24", ps.id24);
    line("psram_eid_lo", ps.eid_lo);
    line("psram_eid_hi", ps.eid_hi);
    line("psram_bytes", ps.size_bytes);
    line("psram_rw_ok", ps.rw_ok);
    line("psram_words", ps.words_checked);

    /* 7. Bit 28 is the transmitter and stays 0. */
    line("pmu_rf_pwc", REG(C5_PMU_RF_PWC));

    /* 8. Stream 2048-byte EBM1 CRC-32C framed payload (live SAR ADC samples + deterministic header). */
    for (u32 i = 0u; i < sizeof(g_ebm_payload); ++i) {
        if (i < 256u) {
            u16 s = g_sar_buf[i >> 1];
            g_ebm_payload[i] = (i & 1u) ? (u8)(s >> 8) : (u8)(s & 0xFFu);
        } else {
            g_ebm_payload[i] = (u8)(i ^ (i >> 4));
        }
    }
    u32 pay_crc = ~c5_crc32c(~0u, g_ebm_payload, sizeof(g_ebm_payload));
    line("payload_crc32c", pay_crc);
    text("EBM1_STREAM 1 bringup\n");
    flush();
    frames(g_ebm_payload, sizeof(g_ebm_payload), 1u);

    u32 ts_end = temperature();
    line("tsens_end_c_x100", (u32)c5_tsens_cal_c_x100(ts_end));
    line("DONE", ts_end);
    return 0;
}
