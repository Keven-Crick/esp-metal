/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Checks of c5/rf_math.c: tuning words, lock, power without its constant part, harmonics, and what may never be written. */
#include "rf_rx.h"
#include <stdio.h>
#include <stdlib.h>

static void need(int ok, const char *what)
{
    if (!ok) { printf("FAILED: %s\n", what); exit(1); }
}

int main(void)
{
    /* ESP32-C5 48 MHz XTAL dual-band RFPLL SDM formulas:
     *    2400 MHz (2G, f_VCO = 3*2400 = 7200 MHz, N = 150.0 => 150<<18 - 0x01000000 = 0x01580000)
     *    5400 MHz (5G, f_VCO = 4/3*5400 = 7200 MHz, N = 150.0 => 0x01580000)
     *    5850 MHz (5G, f_VCO = 4/3*5850 = 7800 MHz, N = 162.5 => 162.5*2^18 - 2^24 = 0x018A0000) */
    need(c5_rfpll_calc_sdm(2400u, 0, 48u, 0u) == 0x01580000u, "sdm 2400 MHz 2G exact");
    need(c5_rfpll_calc_sdm(5400u, 0, 48u, 1u) == 0x01580000u, "sdm 5400 MHz 5G exact");
    need(c5_rfpll_calc_sdm(5850u, 0, 48u, 1u) == 0x018A0000u, "sdm 5850 MHz 5G exact");
    need(c5_rfpll_calc_sdm(2484u, 0, 48u, 0u) == 0x016D0000u, "sdm 2484 MHz 2G exact");
    need(c5_rfpll_calc_vco_mhz_x10(2400u, 0u) == 72000u, "vco 2400 -> 7200.0 MHz");
    need(c5_rfpll_calc_vco_mhz_x10(5400u, 1u) == 72000u, "vco 5400 -> 7200.0 MHz");
    need(c5_rfpll_calc_vco_mhz_x10(5850u, 1u) == 78000u, "vco 5850 -> 7800.0 MHz");

    /* VCO cap fail-band detector (125..130 inclusive) + lock predicate */
    need(!c5_rfpll_cap_in_fail_band(124u), "cap 124 ok");
    for (u8 c = 125u; c <= 130u; ++c) need(c5_rfpll_cap_in_fail_band(c), "cap 125..130 fail band");
    need(!c5_rfpll_cap_in_fail_band(131u), "cap 131 ok");
    need(!c5_rfpll_is_locked(0x00u, 0u), "lock rejects railed reg11=0 (2750 MHz tm7=1)");
    need(!c5_rfpll_is_locked(0x00u, 128u), "lock rejects fail band 125..130");
    need(!c5_rfpll_is_locked(0x00u, 237u), "lock rejects railed reg11=237");
    need(!c5_rfpll_is_locked(0x40u, 80u), "lock rejects reg10=0x40");
    need(c5_rfpll_is_locked(0x00u, 20u), "lock accepts valid reg11=20 (2750 MHz tm7=0)");
    need(c5_rfpll_is_locked(0x00u, 160u), "lock accepts valid reg11=160 (2300 MHz)");

    /* Exact general-N DC-offset-subtracted RX power (Q4) vs N=4096 fine_power() */
    {
        /* Reproduce 4950 MHz large DC offset case: I_dc = 170.9375, Q_dc = -168.875, true AC = 26.0 */
        u32 N = 4096u;
        i32 si = (i32)(170LL * 64LL * N + 60LL * N);     /* 170.9375 * 64 * N */
        i32 sq = -(i32)(168LL * 64LL * N + 56LL * N);    /* -168.875 * 64 * N */
        /* Total mean power = 170.9375^2 + 168.875^2 + 26.0 = 29219.6289 + 28518.7656 + 26 = 57764.3945
         * p_sum = floor(57764.3945 * N / 8) = 29575370 */
        u32 ps = 29575370u;
        i32 q4 = c5_rx_calc_power_q4(si, sq, ps, N);
        /* Bit-identical to N=4096 shortcut: (p >> 5) - ((i^2 + q^2) >> 32) */
        i32 ref4096 = (i32)(ps >> 5) - (i32)(u32)(((u64)((i64)si * si) + (u64)((i64)sq * sq)) >> 32);
        need(q4 == ref4096, "calc_power_q4 exact match at N=4096");
        need(q4 >= 400 && q4 <= 432, "calc_power_q4 removes ~600-unit DC truncation bias (~26*16=416)");

        /* General non-power-of-2 N=1000 with pure DC (zero AC power) */
        u32 N2 = 1000u;
        i32 si2 = (i32)(100u * 64u * N2);
        i32 sq2 = -(i32)(50u * 64u * N2);
        u32 ps2 = ((100u * 100u + 50u * 50u) * N2) / 8u; /* exact 12500 * 1000 / 8 */
        need(c5_rx_calc_power_q4(si2, sq2, ps2, N2) == 0, "pure DC at N=1000 gives 0 AC");

        /* Small N=64 with known AC power = 100.0 (Q4 = 1600) on top of DC=(50, -50) */
        u32 N3 = 64u;
        i32 si3 = (i32)(50u * 64u * N3);
        i32 sq3 = -(i32)(50u * 64u * N3);
        u32 ps3 = ((50u * 50u + 50u * 50u + 100u) * N3) / 8u;
        need(c5_rx_calc_power_q4(si3, sq3, ps3, N3) == 1600, "small N=64 exact AC power Q4=1600");

        /* The mean from sums only: that window alone, then together with one that has the same DC and no AC power */
        u64 dc2 = ((u64)((i64)si3 * si3) + (u64)((i64)sq3 * sq3)) >> 8;
        u32 ps4 = ((50u * 50u + 50u * 50u) * N3) / 8u;
        need(c5_rx_mean_power_q4(ps3, dc2, 6u, 1u) == 1600u, "mean of one window is that window");
        need(c5_rx_mean_power_q4((u64)ps3 + ps4, 2u * dc2, 6u, 2u) == 800u, "mean of 100.0 and 0.0 is 50.0");
        need(c5_rx_mean_power_q4(ps3, dc2, 6u, 0u) == 0u, "mean n=0 safe");
        need(c5_rx_mean_power_q4(ps3, dc2, 32u, 1u) == 0u, "mean m>15 no shift UB");

        /* Negative control: N=0 and INT32_MIN no UB */
        need(c5_rx_calc_power_q4(si, sq, ps, 0u) == 0, "N=0 safe");
        need(c5_rx_calc_power_q4((i32)0x80000000u, (i32)0x80000000u, 0u, 4096u) == 0, "INT32_MIN no UB");
    }

    /* Rational harmonic LO planner for ESP32-C5 VCO (6288..8488 MHz) */
    {
        c5_harmonic_plan_t hp;
        /* 433.92 MHz via 1/5 of 2G LO => LO = 2169.600 MHz => VCO = 6508.8 MHz (in span!) */
        need(c5_rfpll_plan_harmonic_khz(433920u, 1u, 5u, 0u, &hp) == 1, "433.92 MHz 1/5 2G in VCO span");
        need(hp.lo_mhz == 2170u && hp.lo_off_khz == -400, "433.92*5 = 2169.6 MHz split");
        need(hp.vco_mhz_x10 == 65088u, "433.92*5 VCO = 6508.8 MHz");

        /* 915.0 MHz via 1/3 of 2G LO => LO = 2745.0 MHz => VCO = 8235.0 MHz (in span!) */
        need(c5_rfpll_plan_harmonic_khz(915000u, 1u, 3u, 0u, &hp) == 1, "915 MHz 1/3 2G in VCO span");
        need(hp.lo_mhz == 2745u && hp.lo_off_khz == 0 && hp.vco_mhz_x10 == 82350u, "915*3 = 2745 MHz");

        /* 1090.0 MHz via 1/2 of 2G LO => LO = 2180.0 MHz => VCO = 6540.0 MHz (in span!) */
        need(c5_rfpll_plan_harmonic_khz(1090000u, 1u, 2u, 0u, &hp) == 1, "1090 MHz 1/2 2G in VCO span");
        need(hp.lo_mhz == 2180u && hp.vco_mhz_x10 == 65400u, "1090*2 = 2180 MHz");

        /* 1575.42 MHz via 1/3 of 5G LO => LO = 4726.26 MHz => VCO = 6301.7 MHz (in span!) */
        need(c5_rfpll_plan_harmonic_khz(1575420u, 1u, 3u, 1u, &hp) == 1, "1575.42 MHz 1/3 5G in VCO span");
        need(hp.lo_mhz == 4726u && hp.lo_off_khz == 260, "1575.42*3 = 4726.26 MHz");

        /* Negative control: 3500 MHz fundamental 2G => VCO = 10500 MHz (OUT of VCO span!) */
        need(c5_rfpll_plan_harmonic_khz(3500000u, 1u, 1u, 0u, &hp) == 0, "3500 MHz 1/1 2G out of VCO span");
        /* Negative control: 100 MHz via 1/6 2G => LO = 600 MHz => VCO = 1800 MHz (OUT of VCO span!) */
        need(c5_rfpll_plan_harmonic_khz(100000u, 1u, 6u, 0u, &hp) == 0, "100 MHz 1/6 2G out of VCO span");
    }

    /* Hard RX-only safety guards (negative controls MUST fail closed!) */
    need(!c5_i2c_block_is_rx_safe(C5_I2C_BLK_TXRF_FORBIDDEN), "block 0x67 TXRF refused");
    need(!c5_i2c_block_is_rx_safe(C5_I2C_BLK_TXTOP_FORBIDDEN), "block 0x6E TXTOP refused");
    need(!c5_i2c_block_is_rx_safe(0x00u), "unknown block 0x00 refused");
    need(c5_i2c_block_is_rx_safe(C5_I2C_BLK_RFPLL_SDM), "block 0x63 RFPLL allowed");
    need(c5_i2c_block_is_rx_safe(C5_I2C_BLK_CKGEN2G), "block 0x68 CKGEN2G allowed");
    need(c5_i2c_block_is_rx_safe(C5_I2C_BLK_CKGEN6G), "block 0x65 CKGEN6G allowed");
    need(c5_i2c_block_is_rx_safe(C5_I2C_BLK_BIAS), "block 0x6A BIAS allowed");
    need(c5_i2c_block_is_rx_safe(C5_I2C_BLK_BBTOP), "block 0x6B BBTOP allowed");
    need(!c5_pmu_rf_pwc_is_rx_safe(C5_PMU_XPD_TXRF_I2C_FORBIDDEN), "PMU TXRF bit refused");
    need(!c5_pmu_rf_pwc_is_rx_safe(C5_PMU_XPD_TC5G_I2C), "PMU TC5G bit refused");
    need(c5_pmu_rf_pwc_is_rx_safe(0xEE800000u), "PMU RX-only mask allowed");

    puts("c5_radio: ALL CHECKS PASSED");
    return 0;
}
