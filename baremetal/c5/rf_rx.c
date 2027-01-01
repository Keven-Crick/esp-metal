/* SPDX-License-Identifier: Apache-2.0 */
/* SPDX-FileCopyrightText: 2015-2026 Espressif Systems (Shanghai) CO LTD */
/* SPDX-FileCopyrightText: 2026 Keven Crick */
/* Receive-only dual-band RF PLL and baseband power driver for ESP32-C5.
 * The register sequence was worked out from Espressif's public headers and by analysing its library
 * libphy.a (components/esp_phy/lib/esp32c5 of ESP-IDF v5.5.6), which Espressif offers under Apache-2.0
 * in object form. The library itself is not linked and not needed. What came from where: docs/C5_RADIO.md.
 *
 * HARD RX-ONLY SAFETY INVARIANTS:
 *   - PMU_XPD_TXRF_I2C (BIT28 of 0x600B0158) is NEVER set (always masked to 0).
 *   - MODEM_SYSCON_CLK_FE_DAC_EN (BIT21 of 0x600A9C14) is NEVER set (always 0).
 *   - Internal analog I2C TX blocks 0x67 (i2c_txrf) and 0x6E (i2c_txtop) are HARD-BLOCKED.
 *   - PBUS TX nodes (5, 6, 9, 10) are explicitly forced to 0 (OFF). */
#include "rf_rx.h"

static u32 g_tx_touched;
static u32 g_saved_pmu_pwc;
static u32 g_rf_initialized;

u32 c5_rf_tx_touched_count(void) { return g_tx_touched; }
void c5_rf_tx_touched(void) { ++g_tx_touched; }

int c5_rx_tx_is_clean(void)
{
    if ((c5_tx_power() & C5_TX_POWER) || (c5_tx_clock() & C5_TX_CLOCK)) c5_rf_tx_touched();
    return g_tx_touched == 0u;
}

/* Verified ESP32-C5 I2C_ANA_MST read-mask and host-ID lookup for blocks 97..111 (0x61..0x6F). */
static u32 i2c_ana_read_mask(u8 block)
{
    static const u16 raw_tbl[15] = {
        0x0040u, /* 97  (0x61) i2c_ulp */
        0x0000u, /* 98  (0x62) */
        0x0004u, /* 99  (0x63) i2c_sdm / RFPLL */
        0x0000u, /* 100 (0x64) */
        0x0400u, /* 101 (0x65) i2c_ckgen6g */
        0x0020u, /* 102 (0x66) i2c_bbpll */
        0x0001u, /* 103 (0x67) i2c_txrf [FORBIDDEN] */
        0x0008u, /* 104 (0x68) i2c_ckgen (2G) */
        0x0080u, /* 105 (0x69) i2c_perif (SAR/TSENS) */
        0x0010u, /* 106 (0x6A) i2c_bias */
        0x0002u, /* 107 (0x6B) i2c_bbtop */
        0x0800u, /* 108 (0x6C) */
        0x0100u, /* 109 (0x6D) */
        0x0200u, /* 110 (0x6E) i2c_txtop [FORBIDDEN] */
        0x1000u  /* 111 (0x6F) */
    };
    if (block < 97u || block > 111u) return 0u;
    return ((u32)raw_tbl[block - 97u]) << 2;
}

static u32 i2c_ana_host_id(u8 block)
{
    /* Configure host0/host1 routing map in I2C_ANA_MST + 0x20 (bits [16:4] = 0x19C1). */
    u32 r20 = REG(C5_I2C_ANA_MST_BASE + 0x20u);
    REG(C5_I2C_ANA_MST_BASE + 0x20u) = (r20 & 0xFFFE000Fu) | 0x00019C10u;
    ebm_fence();

    if (block >= 99u && block <= 110u) {
        return (0x9ADu >> (block - 99u)) & 1u;
    }
    return 0u;
}

u8 c5_i2c_ana_read(u8 block, u8 reg)
{
    /* Reading any block is passive, but keep host_id + read_mask exact. */
    u32 host = i2c_ana_host_id(block);
    u32 mask = i2c_ana_read_mask(block);
    u32 ctrl_addr = C5_I2C_ANA_MST_BASE + 4u * host;

    REG(C5_I2C_ANA_MST_BASE + 0x1Cu) = ~mask;
    ebm_fence();

    u32 t0 = cycles();
    while (REG(ctrl_addr) & EBM_BIT(25)) {
        if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 2000u) return 0xFFu;
    }
    REG(ctrl_addr) = EBM_BIT(26) | ((u32)reg << 8) | (u32)block;
    ebm_fence();

    t0 = cycles();
    while (REG(ctrl_addr) & EBM_BIT(25)) {
        if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 2000u) return 0xFFu;
    }
    return (u8)((REG(ctrl_addr) >> 16) & 0xFFu);
}

int c5_i2c_ana_write(u8 block, u8 reg, u8 val)
{
    /* HARD FAIL-CLOSED GUARD: refuse any TX analog block write! */
    if (!c5_i2c_block_is_rx_safe(block)) {
        g_tx_touched++;
        return 0;
    }
    u32 host = i2c_ana_host_id(block);
    u32 ctrl_addr = C5_I2C_ANA_MST_BASE + 4u * host;

    u32 t0 = cycles();
    while (REG(ctrl_addr) & EBM_BIT(25)) {
        if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 2000u) return 0;
    }
    REG(ctrl_addr) = EBM_BIT(26) | EBM_BIT(24) | ((u32)val << 16) | ((u32)reg << 8) | (u32)block;
    ebm_fence();

    t0 = cycles();
    while (REG(ctrl_addr) & EBM_BIT(25)) {
        if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 2000u) return 0;
    }
    return 1;
}

int c5_i2c_ana_write_mask(u8 block, u8 reg, u8 msb, u8 lsb, u8 val)
{
    if (!c5_i2c_block_is_rx_safe(block) || msb > 7u || lsb > msb) {
        if (!c5_i2c_block_is_rx_safe(block)) g_tx_touched++;
        return 0;
    }
    u8 cur = c5_i2c_ana_read(block, reg);
    u32 m = ((1u << (msb - lsb + 1u)) - 1u) << lsb;
    u8 nv = (u8)((cur & ~m) | (((u32)val << lsb) & m));
    return c5_i2c_ana_write(block, reg, nv);
}

/* ---- PBUS Helper (Strictly RX-Only; TX PBUS nodes always forced to 0) ---- */
static void pbus_force_mode(int enable)
{
    if (enable) {
        REG(C5_MODEM_FE_BASE + 0x88Cu) &= ~EBM_BIT(26);
        REG(C5_MODEM_FE_BASE + 0x884u) |= 1u;
    } else {
        REG(C5_MODEM_FE_BASE + 0x884u) &= ~1u;
        REG(C5_MODEM_FE_BASE + 0x88Cu) |= EBM_BIT(26);
    }
    ebm_fence();
}

static void pbus_write(u32 bus, u32 en_sel, u32 val)
{
    /* Guard: TX PBUS nodes (5, 6, 9, 10) may ONLY ever be written with 0 (OFF)! */
    if ((bus == 5u || bus == 6u || bus == 9u || bus == 10u) && val != 0u) {
        g_tx_touched++;
        return;
    }
    u32 r = REG(C5_MODEM_FE_BASE + 0x884u) & 0xFFFE0001u;
    u32 w = (((en_sel & 3u) << 15) | ((val & 0x1FFu) << 6) | ((bus & 0xFu) << 2)) & 0x0001FFFCu;
    REG(C5_MODEM_FE_BASE + 0x884u) = r | w | 2u;
    ebm_fence();

    u32 t0 = cycles();
    while ((i32)REG(C5_MODEM_FE_BASE + 0x890u) < 0) {
        if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 1000u) break;
    }
    REG(C5_MODEM_FE_BASE + 0x884u) &= ~2u;
    ebm_fence();
}

static void fe_rx_adc_pulse(int on)
{
    u32 r = REG(C5_MODEM_FE_BASE + 0x890u) & ~0x300u;
    if (on) {
        REG(C5_MODEM_FE_BASE + 0x890u) = r | 0x200u;
        ebm_fence(); delay_us(2u);
        REG(C5_MODEM_FE_BASE + 0x890u) = r | 0x300u;
        ebm_fence(); delay_us(2u);
        REG(C5_MODEM_FE_BASE + 0x890u) = r;
    } else {
        REG(C5_MODEM_FE_BASE + 0x890u) = r | 0x200u;
    }
    ebm_fence();
}

static u32 c5_5g_freq_to_idx(u32 freq_mhz)
{
    if (freq_mhz <= 5240u) return 0u;
    if (freq_mhz <= 5320u) return 1u;
    if (freq_mhz <= 5560u) return 2u;
    if (freq_mhz <= 5640u) return 3u;
    if (freq_mhz <= 5755u) return 4u;
    if (freq_mhz <= 5835u) return 5u;
    return 6u;
}

static u32 c5_5g_rx_pbus_freq(u32 freq_mhz)
{
    /* Matches ESP32-C5 5G LNA/mixer resonant tank PBUS(7,2) lookup table. */
    static const u8 hi[7] = { 7u, 7u, 6u, 6u, 5u, 4u, 4u };
    static const u8 lo[7] = { 3u, 2u, 2u, 1u, 1u, 0u, 0u };
    u32 idx = c5_5g_freq_to_idx(freq_mhz);
    return ((u32)hi[idx] << 5) | (u32)lo[idx] | 8u;
}

static void pbus_rx_path_enable(u8 band_5g, u32 rx_gain_code)
{
    /* Force ALL TX paths OFF (0) unconditionally! */
    pbus_force_mode(1);
    pbus_write(5u,  1u, 0u);
    pbus_write(6u,  1u, 0u);
    pbus_write(9u,  1u, 0u);
    pbus_write(9u,  2u, 0u);
    pbus_write(10u, 1u, 0u);
    pbus_write(10u, 2u, 0u);

    if (band_5g) {
        /* 5 GHz RX path on, 2.4 GHz RX path off. */
        pbus_write(4u,  1u, 0u);
        pbus_write(4u,  2u, 0u);
        pbus_write(14u, 1u, 2u);
        pbus_write(7u,  1u, 127u);
        pbus_write(7u,  2u, c5_5g_rx_pbus_freq(5180u));
        pbus_write(8u,  1u, 487u);
        pbus_write(8u,  2u, 276u);
    } else {
        /* 2.4 GHz RX path on, 5 GHz RX path off. */
        pbus_write(7u,  1u, 8u);
        pbus_write(7u,  2u, 0u);
        pbus_write(8u,  1u, 0u);
        pbus_write(8u,  2u, 0u);
        pbus_write(4u,  1u, 0x7Fu);
        pbus_write(4u,  2u, 63u);
    }
    /* Baseband RX gain stage (PBUS 0 & 1; PBUS(0,2) is 7-bit thermometer code) + mid-scale I/Q DCO. */
    pbus_write(0u, 1u, 240u);
    pbus_write(0u, 2u, rx_gain_code & 0x7Fu);
    pbus_write(1u, 1u, 0u);
    pbus_write(1u, 2u, 208u);
    pbus_write(2u, 1u, 256u);
    pbus_write(3u, 1u, 256u);
    pbus_write(2u, 2u, 256u);
    pbus_write(3u, 2u, 256u);
}

/* Clocks of the modem and of the internal analog bus. boot() has switched the bus on already. This also opens the front end. */
void c5_modem_icg_enable(void)
{
    /* Power BBPLL & divider outputs BEFORE selecting 160 MHz for I2C_ANA_MST! */
    REG(C5_PMU_IMM_HP_CK_PWR) = EBM_BIT(28) | EBM_BIT(29) | EBM_BIT(30) | EBM_BIT(25);
    ebm_fence();
    delay_us(50u);
    REG(C5_PCR_PLL_DIV_CLK_EN) |= 0x1FFu;
    ebm_fence();

    /* Enable Modem APB & Modem clocks in PCR. */
    REG(C5_PCR_MODEM_CONF) = (REG(C5_PCR_MODEM_CONF) | EBM_BIT(0) | EBM_BIT(2)) & ~EBM_BIT(1);
    ebm_fence();

    /* Configure PMU active modem ICG code = 2 (active) and ungate MODEM_APB, I2C_MST, LP_APB, FE, WIFI. */
    REG(C5_PMU_HP_ACT_ICG_MODEM) = (REG(C5_PMU_HP_ACT_ICG_MODEM) & ~(3u << 30)) | (2u << 30);
    REG(C5_MODEM_SYSCON_BASE + 0x0Cu) |= (0xFu << 28) | (0xFu << 24) | (0xFu << 20) | (0xFu << 12);
    REG(C5_MODEM_LPCON_BASE + 0x20u)  |= (0xFu << 28) | (0xFu << 24);
    REG(C5_PMU_IMM_MODEM_ICG) = EBM_BIT(31);
    REG(C5_PMU_IMM_SLP_SYSCLK) = EBM_BIT(28);
    ebm_fence();

    /* Enable analog I2C master clock (MODEM_LPCON_CLK_CONF BIT2 + force-on BIT2). */
    REG(C5_MODEM_LPCON_BASE + 0x18u) |= EBM_BIT(2);
    REG(C5_MODEM_LPCON_BASE + 0x1Cu) |= EBM_BIT(2);
    REG(C5_MODEM_SYSCON_BASE + 0x04u) |= EBM_BIT(12); /* clk_i2c_mst_sel_160m */
    ebm_fence();

    /* Initialize I2C_ANA_MST dividers cleanly for reliable SAR/BBPLL/RFPLL access. */
    u32 a0 = REG(C5_I2C_ANA_MST_BASE + 0x18u);
    REG(C5_I2C_ANA_MST_BASE + 0x18u) = (a0 & ~0x600u) | 0x440u;
    for (u32 off = 0x24u; off <= 0x2Cu; off += 4u) {
        REG(C5_I2C_ANA_MST_BASE + off) = (REG(C5_I2C_ANA_MST_BASE + off) & ~0x7FFu) | 1u;
    }
    ebm_fence();
}

int c5_rf_rx_init(void)
{
    c5_modem_icg_enable();

    /* Save PMU_RF_PWC for clean restore on deinit. */
    g_saved_pmu_pwc = REG(C5_PMU_RF_PWC);

    /* Power ONLY RX / PLL / CKGEN / CKGEN5G / RX5G / PERIF I2C domains.
     * EXPLICITLY CLEAR PMU_XPD_TXRF_I2C (BIT28) = 0 and PMU_XPD_TC5G_I2C (BIT24) = 0! */
    u32 rx_pwc = (g_saved_pmu_pwc & ~(C5_PMU_XPD_TXRF_I2C_FORBIDDEN | C5_PMU_XPD_TC5G_I2C)) |
                 C5_PMU_XPD_PLL_I2C |
                 C5_PMU_XPD_CKGEN_I2C |
                 C5_PMU_XPD_RFRX_PBUS |
                 C5_PMU_XPD_PERIF_I2C |
                 C5_PMU_PERIF_I2C_RSTB |
                 C5_PMU_XPD_RX5G_I2C |
                 C5_PMU_XPD_CKGEN5G;
    if (!c5_pmu_rf_pwc_is_rx_safe(rx_pwc)) {
        g_tx_touched++;
        return 0;
    }
    REG(C5_PMU_RF_PWC) = rx_pwc;
    REG(C5_PMU_BASE + 0xCCu) |= EBM_BIT(28); /* PMU_IMM_HP_CK_POWER BB/I2C enable */
    ebm_fence();
    delay_us(100u);

    /* Reset and enable MODEM_SYSCON RX clocks: WIFIBB + WIFI_APB + FE + FE_ADC ONLY.
     * EXPLICITLY KEEP CLK_FE_DAC_EN (BIT21) == 0 (NO TX DAC CLOCK!). */
    REG(C5_MODEM_SYSCON_BASE + 0x08u) |= EBM_BIT(4) | EBM_BIT(3) | EBM_BIT(2) | EBM_BIT(0);
    REG(C5_MODEM_SYSCON_BASE + 0x10u) = EBM_BIT(14) | EBM_BIT(12) | EBM_BIT(8);
    ebm_fence();
    delay_us(5u);
    REG(C5_MODEM_SYSCON_BASE + 0x10u) = 0u;
    ebm_fence();
    u32 clk1 = (REG(C5_MODEM_SYSCON_BASE + 0x14u) & ~C5_MODEM_CLK_FE_DAC_FORBIDDEN) |
               C5_MODEM_CLK_FE_ADC_EN |
               EBM_BIT(15) | EBM_BIT(14) | EBM_BIT(13) | EBM_BIT(12) | EBM_BIT(11) |
               EBM_BIT(10) | 0x1FFu;
    REG(C5_MODEM_SYSCON_BASE + 0x14u) = clk1;
    ebm_fence();

    /* Configure I2C_ANA_MST clock dividers & analog conf0. */
    u32 a0 = REG(C5_I2C_ANA_MST_BASE + 0x18u);
    REG(C5_I2C_ANA_MST_BASE + 0x18u) = (a0 & ~0x600u) | 0x440u;
    for (u32 off = 0x24u; off <= 0x2Cu; off += 4u) {
        REG(C5_I2C_ANA_MST_BASE + off) = (REG(C5_I2C_ANA_MST_BASE + off) & ~0x7FFu) | 1u;
    }
    ebm_fence();

    /* Enable FE & BB RX digital clocks + enable Wi-Fi BB in MODEM_SYSCON_WIFI_BB_CFG (0x600A9C18). */
    REG(C5_MODEM_SYSCON_BASE + 0x18u) |= EBM_BIT(28) | EBM_BIT(1);
    REG(C5_MODEM_FE_BASE + 0x400u) = 487u;
    REG(C5_MODEM_FE_BASE + 0x800u) |= 7u; /* FE RX clocks + phy_init_clk_set BIT2 */
    REG(C5_MODEM_BB_BASE + 0xC80u) = 0xFFFFFFFFu;
    ebm_fence();

    /* Enable BBPLL RX ADC clock divider (I2C_BBPLL 0x66 reg 4: RSTB_DIV_ADC=BIT0, DIV_ADC=BIT2). */
    c5_i2c_ana_write_mask(C5_I2C_BLK_BBPLL, 4u, 0u, 0u, 1u);
    c5_i2c_ana_write_mask(C5_I2C_BLK_BBPLL, 4u, 2u, 2u, 1u);
    REG(C5_MODEM_FE_BASE + 0x448u) &= ~3u;
    ebm_fence();

    /* Analog bias, XTAL, BBTOP RX filter/ADC, and RFPLL SDM baseline init (STRICTLY ZERO TX BLOCKS!). */
    c5_i2c_ana_write_mask(C5_I2C_BLK_ULP, 8u, 4u, 4u, 0u);
    c5_i2c_ana_write_mask(C5_I2C_BLK_ULP, 7u, 5u, 5u, 1u);
    c5_i2c_ana_write(C5_I2C_BLK_ULP, 8u, 34u);

    c5_i2c_ana_write(C5_I2C_BLK_BIAS, 0u, 0xFFu);
    c5_i2c_ana_write(C5_I2C_BLK_BIAS, 1u, 0x7Fu);
    c5_i2c_ana_write(C5_I2C_BLK_BIAS, 3u, 0x00u);
    c5_i2c_ana_write_mask(C5_I2C_BLK_BIAS, 0u, 7u, 4u, 9u);

    /* BBTOP RX baseband analog settings (block 0x6B: RX filter & ADC bias). */
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 2u,  0x72u);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 3u,  0xAAu);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 4u,  0xACu);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 5u,  0x33u);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 6u,  0x30u);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 7u,  0xFFu);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 8u,  0xFDu);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 9u,  0x00u);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 10u, 0x08u);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 12u, 0x55u);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 13u, 0x57u);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 14u, 0x55u);
    c5_i2c_ana_write(C5_I2C_BLK_BBTOP, 15u, 0x81u);

    /* RFPLL SDM/VCO analog init (block 0x63: proper VCO cal FSM & charge-pump bias). */
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 0u,  0xDBu);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 1u,  0xABu);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 6u,  0xE0u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 7u,  0x00u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 8u,  0x61u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 14u, 0x00u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 15u, 0x3Fu);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 17u, 0x0Cu);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 18u, 0x00u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 19u, 0x90u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 20u, 0x0Au);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 21u, 0x98u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 24u, 0xDDu);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 25u, 0x48u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 26u, 0x11u);

    /* FE & BB RX register init (keep TX force off, enable RX AGC & BB IQ datapath). */
    REG(C5_MODEM_FE_BASE + 0x894u) |= EBM_BIT(22);
    REG(C5_MODEM_FE_BASE + 0x444u) &= ~EBM_BIT(8);
    REG(C5_MODEM_FE_BASE + 0x408u) = (REG(C5_MODEM_FE_BASE + 0x408u) & 0x00FFFFFFu) | 0xB4000000u;
    REG(C5_MODEM_FE_BASE + 0x40Cu) |= 4u;
    REG(C5_MODEM_FE_BASE + 0x438u) |= 0xE0000000u;
    REG(C5_MODEM_FE_BASE + 0xC0Cu) |= 0x6000u;
    REG(C5_MODEM_FE_BASE + 0x43Cu) &= 0xFFFF0000u;
    REG(C5_MODEM_FE_BASE + 0xC20u) = (REG(C5_MODEM_FE_BASE + 0xC20u) & ~0xFFu) | 87u;
    REG(C5_MODEM_FE_BASE + 0x870u) = (REG(C5_MODEM_FE_BASE + 0x870u) & 0xFFFF00FFu) | 0x00009600u;

    /* BB & AGC RX init (0x600A7000 block) + hardware noise-floor auto tracker. */
    REG(C5_MODEM_BB_BASE + 0x848u) = 0x170433AFu;
    REG(C5_MODEM_BB_BASE + 0x400u) |= 0x6000u;
    REG(C5_MODEM_BB_BASE + 0x808u) = (REG(C5_MODEM_BB_BASE + 0x808u) & 0xFFFFC07Fu) | 0x3000u;
    REG(C5_MODEM_BB_BASE + 0x02Cu) = (REG(C5_MODEM_BB_BASE + 0x02Cu) & 0x00FFFFFFu) | 0x32000000u;
    REG(C5_MODEM_BB_BASE + 0x02Cu) |= EBM_BIT(23);
    REG(C5_MODEM_BB_BASE + 0x02Cu) &= ~EBM_BIT(23);
    REG(C5_MODEM_BB_BASE + 0x030u) &= ~EBM_BIT(29); /* enable AGC */
    REG(C5_MODEM_BB_BASE + 0x018u) |= EBM_BIT(23) | EBM_BIT(28); /* auto noise floor */
    REG(C5_MODEM_BB_BASE + 0xC44u) |= 1u;
    REG(C5_MODEM_BB_BASE + 0xC50u) |= 1u;
    ebm_fence();

    /* Force-enable RX ADC clock (phy_set_rxclk_en(1): BIT15|BIT14 of 0x600A0890), ZERO TX clock! */
    REG(C5_MODEM_FE_BASE + 0x890u) = (REG(C5_MODEM_FE_BASE + 0x890u) & ~0xC000u) | 0xC000u;
    ebm_fence();

    fe_rx_adc_pulse(1);
    pbus_rx_path_enable(0u, 32u);

    /* Confirm hard RX-only postcondition. */
    if (!c5_rx_tx_is_clean()) return 0;
    g_rf_initialized = 1u;
    return 1;
}

void c5_rf_rx_deinit(void)
{
    if (!g_rf_initialized) return;
    /* Power down PBUS RX & TX paths cleanly, turn off FE RX ADC, restore PMU_RF_PWC (TX=0). */
    pbus_force_mode(1);
    pbus_write(0u, 1u, 0u);
    pbus_write(4u, 1u, 0u);
    pbus_write(5u, 1u, 0u);
    pbus_write(6u, 1u, 0u);
    pbus_write(7u, 1u, 0u);
    pbus_write(8u, 1u, 0u);
    pbus_write(9u, 1u, 0u);
    pbus_write(10u, 1u, 0u);
    pbus_force_mode(0);
    REG(C5_MODEM_FE_BASE + 0x890u) &= ~0xC000u;
    fe_rx_adc_pulse(0);
    REG(C5_PMU_RF_PWC) = g_saved_pmu_pwc & ~C5_TX_POWER;
    REG(C5_MODEM_SYSCON_BASE + 0x14u) &= ~C5_TX_CLOCK;
    ebm_fence();
    g_rf_initialized = 0u;
}

static u8 rfpll_vco_seed_guess(u32 freq_mhz, u8 band_5g)
{
    /* Coarse VCO cap seed matching ESP32-C5 VCO slope (~1 step / 9-12 MHz VCO). */
    i32 code;
    if (!band_5g) {
        code = 127 - ((i32)freq_mhz - 2400) / 3;
    } else if (freq_mhz <= 5499u) {
        code = 170 - ((i32)freq_mhz - 5180) / 12;
    } else {
        code = 110 - ((i32)freq_mhz - 5500) / 12;
    }
    if (code < 0) code = 0;
    if (code > 255) code = 255;
    return (u8)code;
}

static void rfpll_restart_cal(void)
{
    c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 0u, 0u, 0u, 0u);
    delay_us(2u);
    c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 0u, 0u, 0u, 1u);
}

static void rfpll_band_regs(u8 band_5g)
{
    /* Digital FE/BB band selection + IQ swap polarity (strictly RX path). */
    if (band_5g) {
        REG(C5_MODEM_FE_BASE + 0xC08u) &= ~EBM_BIT(25);
        REG(C5_MODEM_FE_BASE + 0x434u) &= ~(EBM_BIT(22) | EBM_BIT(23));
        REG(C5_MODEM_FE_BASE + 0x888u) |= EBM_BIT(29);
        REG(C5_MODEM_BB_BASE + 0x848u) = 0x180433AFu;
    } else {
        REG(C5_MODEM_FE_BASE + 0xC08u) |= EBM_BIT(25) | EBM_BIT(26);
        REG(C5_MODEM_FE_BASE + 0x434u) |= EBM_BIT(22) | EBM_BIT(23);
        REG(C5_MODEM_FE_BASE + 0x888u) &= ~EBM_BIT(29);
        REG(C5_MODEM_BB_BASE + 0x848u) = 0x170433AFu;
    }
    ebm_fence();
}

int c5_rx_set_gain(u8 band_5g, u32 gain_code)
{
    pbus_rx_path_enable(band_5g, gain_code);
    /* Also force AGC digital gain index (0x600A702C: bit23=force_en, bits[31:24]=gain). */
    u32 r = REG(C5_MODEM_BB_BASE + 0x02Cu);
    r = (r & 0x007FFFFFu) | EBM_BIT(23) | ((gain_code & 0x7Fu) << 24);
    REG(C5_MODEM_BB_BASE + 0x02Cu) = r;
    ebm_fence();
    return 1;
}

int c5_rx_set_lna_vga(u8 band_5g, u32 freq_mhz, int lna_on, u32 lna_mix, u32 vga_therm)
{
    /* Explicit LNA + mixer + BB thermometer VGA gain control (strictly RX-only; TX PBUS forced 0).
     * vga_therm: 7-bit thermometer code (0x00, 0x01, 0x03, 0x07, 0x0F, 0x1F, 0x3F, 0x7F). */
    pbus_force_mode(1);
    pbus_write(5u,  1u, 0u);
    pbus_write(6u,  1u, 0u);
    pbus_write(9u,  1u, 0u);
    pbus_write(9u,  2u, 0u);
    pbus_write(10u, 1u, 0u);
    pbus_write(10u, 2u, 0u);

    if (band_5g) {
        pbus_write(4u,  1u, 0u);
        pbus_write(4u,  2u, 0u);
        pbus_write(14u, 1u, lna_on ? 2u : 0u);
        pbus_write(7u,  1u, lna_on ? 127u : 0u);
        pbus_write(7u,  2u, lna_on ? c5_5g_rx_pbus_freq(freq_mhz) : 0u);
        pbus_write(8u,  1u, lna_on ? (lna_mix & 0x1FFu) : 0u);
        pbus_write(8u,  2u, lna_on ? 276u : 0u);
    } else {
        pbus_write(7u,  1u, 8u);
        pbus_write(7u,  2u, 0u);
        pbus_write(8u,  1u, 0u);
        pbus_write(8u,  2u, 0u);
        pbus_write(4u,  1u, lna_on ? (0x40u | (lna_mix & 0x3Fu)) : 0u);
        pbus_write(4u,  2u, lna_on ? 63u : 0u);
    }
    pbus_write(0u, 1u, 240u);
    pbus_write(0u, 2u, vga_therm & 0x7Fu);
    pbus_write(1u, 1u, 0u);
    pbus_write(1u, 2u, 208u | (lna_on ? 7u : 0u));
    pbus_write(2u, 1u, 256u);
    pbus_write(3u, 1u, 256u);
    pbus_write(2u, 2u, 256u);
    pbus_write(3u, 2u, 256u);
    ebm_fence();
    return 1;
}

int c5_rfpll_tune_rx_khz(u32 freq_mhz, i32 offset_khz, u8 band_5g, i8 tm7_override,
                         u8 r6_hi, i16 seed_override, u32 sdm_override, c5_rfpll_point_t *out)
{
    if (!out) return 0;
    u32 sdm = (sdm_override != 0u) ? sdm_override
                                   : c5_rfpll_calc_sdm(freq_mhz, offset_khz, XTAL_MHZ, band_5g);
    out->freq_mhz    = freq_mhz;
    out->sdm_word    = sdm;
    out->vco_mhz_x10 = c5_rfpll_calc_vco_mhz_x10(freq_mhz, band_5g);
    out->band_5g     = band_5g ? 1u : 0u;
    out->tx_touched  = (u8)(g_tx_touched ? 1u : 0u);

    /* TXRF (BIT28) and TC5G (BIT24) have to be 0. If one of them is not, count that before clearing it, or nobody would ever know. */
    (void)c5_rx_tx_is_clean();
    REG(C5_PMU_RF_PWC) &= ~C5_TX_POWER;
    ebm_fence();

    rfpll_band_regs(out->band_5g);

    /* 1. Write 32-bit SDM word to I2C_RFPLL (block 0x63) regs 2..5, framing reg 0 bit 3: 0 -> 1. */
    c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 0u, 3u, 3u, 0u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 2u, (u8)((sdm >> 24) & 0xFFu));
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 3u, (u8)((sdm >> 16) & 0xFFu));
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 4u, (u8)((sdm >> 8) & 0xFFu));
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 5u, (u8)(sdm & 0xFFu));
    c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 0u, 3u, 3u, 1u);

    /* 2. Set reg 6[7:6] VCO bank/bias, bias mode (block 0x6A reg 0[7:4]: 9=2G, 12=5G),
     *    dcap_degen (reg 21[4:0]), xtal spur code (reg 7), VCO seed (reg 27), reg 23[7:4]=15. */
    c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 6u, 7u, 6u, r6_hi & 3u);
    u8 dcap = out->band_5g ? 16u : ((freq_mhz <= 2439u) ? 30u : 16u);
    c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 21u, 4u, 0u, dcap);
    c5_i2c_ana_write_mask(C5_I2C_BLK_BIAS, 0u, 7u, 4u, out->band_5g ? 12u : 9u);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 7u, (!out->band_5g && freq_mhz == 2402u && offset_khz == 0) ? 128u : 0u);
    u8 seed = (seed_override >= 0) ? (u8)(seed_override & 0xFF)
                                   : rfpll_vco_seed_guess(freq_mhz, out->band_5g);
    c5_i2c_ana_write(C5_I2C_BLK_RFPLL_SDM, 27u, seed);
    c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 23u, 7u, 4u, 15u);

    /* 3. Enable band-specific SDM path in reg 19 (bit0=2G, bit1=5G). That also switches the clock block of the band on, with its registers as after power-up. */
    c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 19u, 1u, 1u, 0u);
    c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 19u, 0u, 0u, 0u);
    delay_us(5u);
    if (out->band_5g) {
        static const u8 ck5_tbl[7] = { 16u, 14u, 8u, 6u, 4u, 2u, 0u };
        c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 19u, 1u, 1u, 1u);
        /* 5G CKGEN (block 0x65) exact band tuning matching phy_ckgen_5g_cal. */
        c5_i2c_ana_write(C5_I2C_BLK_CKGEN6G, 2u, ck5_tbl[c5_5g_freq_to_idx(freq_mhz)]);
        c5_i2c_ana_write(C5_I2C_BLK_CKGEN6G, 1u, 8u);
        c5_i2c_ana_write(C5_I2C_BLK_CKGEN6G, 4u, 13u);
    } else {
        c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 19u, 0u, 0u, 1u);
    }
    delay_us(20u);

    /* 4. Run VCO capacitor calibration with tm7 selection.
     *    When tm7_override < 0, retry up to 10x flipping tm7 whenever c5_rfpll_is_locked() is false
     *    (covers 125..130 fail band, railed reg11 == 0 at 2750 MHz, reg11 >= 237, and reg10 == 0x40). */
    u8 tm7;
    if (tm7_override >= 0) {
        tm7 = (u8)(tm7_override & 1);
    } else if (!out->band_5g) {
        tm7 = (freq_mhz < 2550u) ? 1u : 0u;
    } else {
        tm7 = (freq_mhz < 5200u || (freq_mhz >= 5300u && freq_mhz <= 5430u)) ? 1u : 0u;
    }

    u8 reg10 = 0x40u;
    u8 reg11 = 128u;
    u8 tries = 0u;
    u8 max_tries = (tm7_override >= 0) ? 2u : 10u;
    for (tries = 0u; tries < max_tries; ++tries) {
        c5_i2c_ana_write_mask(C5_I2C_BLK_RFPLL_SDM, 15u, 7u, 7u, tm7);
        rfpll_restart_cal();
        delay_us(200u);
        reg10 = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, 10u);
        reg11 = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, 11u);
        if (c5_rfpll_is_locked(reg10, reg11)) break;
        if (tm7_override < 0) tm7 ^= 1u;
    }

    /* 5. Reset the clock block for 2.4 GHz (0x68). When it leaves reset, it adjusts itself to the PLL and then keeps that, so it has to be now. Before the
     *    calibration the PLL is still at the last frequency, and then reception depended on what that was. */
    if (!out->band_5g) {
        c5_i2c_ana_write_mask(C5_I2C_BLK_CKGEN2G, 6u, 6u, 6u, 0u);
        c5_i2c_ana_write_mask(C5_I2C_BLK_CKGEN2G, 0u, 5u, 5u, 0u);
        c5_i2c_ana_write_mask(C5_I2C_BLK_CKGEN2G, 0u, 5u, 5u, 1u);
        c5_i2c_ana_write_mask(C5_I2C_BLK_CKGEN2G, 7u, 3u, 2u, 2u);
        c5_i2c_ana_write_mask(C5_I2C_BLK_CKGEN2G, 0u, 6u, 6u, 1u);
        c5_i2c_ana_write_mask(C5_I2C_BLK_CKGEN2G, 0u, 6u, 6u, 0u);
    }
    delay_us(250u); /* Allow PLL loop, clock block & RX front-end to settle. */

    /* Read complete RFPLL diagnostic status registers. */
    out->tm7       = tm7;
    out->retries   = tries;
    out->reg10     = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, 10u);
    out->reg11_cap = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, 11u);
    out->reg12_st  = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, 12u);
    out->reg13     = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, 13u);
    out->reg14     = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, 14u);
    out->bias0     = c5_i2c_ana_read(C5_I2C_BLK_BIAS, 0u);
    out->sdm19     = c5_i2c_ana_read(C5_I2C_BLK_RFPLL_SDM, 19u);

    out->cal_ok = (u8)c5_rfpll_is_locked(out->reg10, out->reg11_cap);

    /* Update RX PBUS path for selected band and verify zero TX. */
    pbus_rx_path_enable(out->band_5g, 0x3Fu);
    delay_us(50u);
    (void)c5_rx_tx_is_clean();
    out->tx_touched = (u8)(g_tx_touched ? 1u : 0u);
    return (int)out->cal_ok;
}

int c5_rfpll_tune_rx_ex(u32 freq_mhz, u8 band_5g, i8 tm7_override, u8 r6_hi,
                        i16 seed_override, u32 sdm_override, c5_rfpll_point_t *out)
{
    return c5_rfpll_tune_rx_khz(freq_mhz, 0, band_5g, tm7_override, r6_hi,
                                seed_override, sdm_override, out);
}

int c5_rfpll_tune_rx(u32 freq_mhz, u8 band_5g, i8 tm7_override, u32 sdm_override,
                     c5_rfpll_point_t *out)
{
    return c5_rfpll_tune_rx_khz(freq_mhz, 0, band_5g, tm7_override, 3u, -1, sdm_override, out);
}

void c5_rx_iq_start(u32 n_samples, int fast_rearm)
{
    if (n_samples > 0x7FFFu) n_samples = 0x7FFFu; /* 15 bits: up to 32,768 values, 98,304 cycles. Measured on the chip */
    const u32 fe = C5_MODEM_FE_BASE;

    /* Disable IQ estimator cleanly before starting a fresh window. */
    REG(fe + 0x450u) &= ~2u;
    ebm_fence();
    if (!fast_rearm) delay_us(2u);
    REG(fe + 0x450u) &= ~1u;
    ebm_fence();

    /* Configure hardware RX IQ accumulator (0x600A044C, 0x600A0450). */
    REG(fe + 0x44Cu) = (REG(fe + 0x44Cu) & 0xF3FFFFFFu) | 0x04000000u;
    u32 r50 = (REG(fe + 0x450u) & 0xFFE7FFFFu) | 0x00100000u;
    r50 = (r50 & 0xFFFE0003u) | ((n_samples << 2) & 0x0001FFFCu);
    REG(fe + 0x450u) = r50 | 1u;
    ebm_fence();
    REG(fe + 0x450u) &= ~2u;
    ebm_fence();
    if (!fast_rearm) delay_us(2u);
    REG(fe + 0x450u) |= 2u; /* START hardware IQ integration */
    ebm_fence();
}

/* For loops that take one window right after the other. All settings stay in the registers, so the next window only needs the start
 * bit off and on again: two writes instead of six reads and six writes. Do not use c5_rx_iq_start() in between. */
void c5_rx_iq_prepare(u32 n_samples, u32 words[2])
{
    c5_rx_iq_start(n_samples, 1);
    delay_us(n_samples / 80u + 20u); /* until this first window has ended */
    u32 r = REG(C5_MODEM_FE_BASE + 0x450u) | 1u;
    words[0] = r & ~2u;
    words[1] = r | 2u;
}

int c5_rx_iq_done(void)
{
    return (REG(C5_MODEM_FE_BASE + 0x47Cu) & EBM_BIT(16)) != 0u;
}

void c5_rx_iq_read_stop(int fast_rearm, i32 *out_sum_i, i32 *out_sum_q, u32 *out_p_sum)
{
    const u32 fe = C5_MODEM_FE_BASE;
    /* Sums MUST be read before stopping the estimator, which clears them. */
    i32 si = (i32)REG(fe + 0x464u);
    i32 sq = (i32)REG(fe + 0x468u);
    u32 ps = REG(fe + 0x46Cu);

    REG(fe + 0x450u) &= ~2u;
    ebm_fence();
    if (!fast_rearm) delay_us(1u);
    REG(fe + 0x450u) &= ~1u;
    ebm_fence();

    if (out_sum_i) *out_sum_i = si;
    if (out_sum_q) *out_sum_q = sq;
    if (out_p_sum) *out_p_sum = ps;
}

int c5_rx_iq_window(u32 n_samples, int fast_rearm, i32 *out_sum_i, i32 *out_sum_q,
                    u32 *out_p_sum, u32 *out_int_cyc)
{
    if (n_samples > 0x1FFFu) n_samples = 0x1FFFu;
    c5_rx_iq_start(n_samples, fast_rearm);
    u32 t0 = cycles();
    u8 done = 0u;
    u32 dt = 0u;
    while ((dt = (u32)(cycles() - t0)) < (u32)CPU_MHZ * 5000u) {
        if (c5_rx_iq_done()) {
            done = 1u;
            break;
        }
    }
    c5_rx_iq_read_stop(fast_rearm, out_sum_i, out_sum_q, out_p_sum);
    if (out_int_cyc) *out_int_cyc = dt;
    return c5_rx_tx_is_clean() ? (int)done : 0;
}

int c5_rx_measure_power(u32 n_samples, c5_rx_meas_t *out)
{
    if (!out) return 0;
    if (n_samples > 0x1FFFu) n_samples = 4095u;

    i32 sum_i = 0, sum_q = 0;
    u32 p_sum = 0u;
    int done = c5_rx_iq_window(n_samples, 0, &sum_i, &sum_q, &p_sum, 0);

    /* Read hardware noise floor register (0x600A708C, signed 12-bit in 0.25 dBm units). */
    u32 nf_raw = REG(C5_MODEM_BB_BASE + 0x08Cu) & 0x0FFFu;
    i32 nf_q2 = (nf_raw & 0x800u) ? ((i32)nf_raw - 4096) : (i32)nf_raw;

    u32 denom = n_samples + 1u;
    i32 i_dc = sum_i / (i32)(64u * denom);
    i32 q_dc = sum_q / (i32)(64u * denom);
    i32 p_ac_q4 = c5_rx_calc_power_q4(sum_i, sum_q, p_sum, denom);
    i32 p_ac = (p_ac_q4 + 8) >> 4;

    u32 pwc = REG(C5_PMU_RF_PWC);
    (void)c5_rx_tx_is_clean();

    out->i_dc       = i_dc;
    out->q_dc       = q_dc;
    out->sum_i      = sum_i;
    out->sum_q      = sum_q;
    out->p_raw      = p_sum;
    out->p_ac       = p_ac;
    out->p_ac_q4    = p_ac_q4;
    out->hw_nf_q2   = nf_q2;
    out->samples    = denom;
    out->pmu_rf_pwc = pwc;
    out->iq_done    = (u8)(done ? 1u : 0u);
    out->tx_touched = (u8)(g_tx_touched ? 1u : 0u);
    out->pad        = 0u;
    return done;
}

/* ---- Constant part of I and Q ----
 * It is far larger than the noise, up to 170 steps of the converter. With gapless looks every cycle of jitter turns it into noise, and with one bit
 * per sample nothing else would be left. The receive path has a DAC to cancel it in each of two stages: nodes 2 and 3 of the PBUS, for I and Q. */
static u32 g_offset[2][2]; /* [stage][node]. 256 is the middle */

static void offset_write(u32 stage, u32 node, i32 value)
{
    g_offset[stage][node] = value < 0 ? 0u : value > 511 ? 511u : (u32)value;
    pbus_write(node + 2u, stage + 1u, g_offset[stage][node]);
}

/* The mean of I and Q over 16 long windows, 1.8 ms, in 1/256 of a step. */
static void offset_mean(i32 mean[2])
{
    u32 words[2];
    i32 i = 0, q = 0;
    c5_rx_iq_prepare(8191u, words);
    for (u32 k = 0u; k < 16u; ++k) {
        c5_rx_iq_again(words);
        delay_us(110u);
        i += (i32)REG(C5_MODEM_FE_BASE + 0x464u) >> 11; /* a sum counts in 1/64 of a step: 64 * 8192 / 256 = 2^11 */
        q += (i32)REG(C5_MODEM_FE_BASE + 0x468u) >> 11;
    }
    mean[0] = i / 16;
    mean[1] = q / 16;
}

/* num / den for |den| below 2^31 and a quotient within 32 bits */
static i32 divide(i64 num, i32 den)
{
    const u32 d = (u32)(den < 0 ? -den : den), v = ebm_udiv64_32((u64)(num < 0 ? -num : num), d);
    return ((num < 0) != (den < 0)) ? -(i32)v : (i32)v;
}

/* Bring the constant part of I and Q close to 0, and return what is left in 1/256 of a step. Call it after c5_rx_set_lna_vga(), which sets the DACs back
 * to the middle and leaves the PBUS in manual mode. measure: find out again how far a step of each DAC goes. That takes 16 ms more and is needed once for
 * each path and gain. Otherwise it starts from the codes of the last time. */
void c5_rx_null_offset(int measure, i32 left[2])
{
    static i32 step[2][2][2]; /* [stage][node][I or Q]: change of the mean for 16 steps of the DAC */
    static u32 coarse;
    if (measure) {
        i32 size[2] = { 0, 0 };
        for (u32 s = 0u; s < 2u; ++s) for (u32 n = 0u; n < 2u; ++n) offset_write(s, n, 256);
        delay_us(200u);
        offset_mean(left);
        for (u32 s = 0u; s < 2u; ++s)
            for (u32 n = 0u; n < 2u; ++n) {
                i32 x[2];
                offset_write(s, n, 272);
                delay_us(200u);
                offset_mean(x);
                offset_write(s, n, 256);
                for (u32 c = 0u; c < 2u; ++c) {
                    step[s][n][c] = x[c] - left[c];
                    size[s] += step[s][n][c] < 0 ? -step[s][n][c] : step[s][n][c];
                }
            }
        coarse = size[1] > size[0];
    } else {
        for (u32 s = 0u; s < 2u; ++s) for (u32 n = 0u; n < 2u; ++n) offset_write(s, n, (i32)g_offset[s][n]);
    }
    delay_us(200u);
    offset_mean(left);
    for (u32 round = 0u; round < 3u; ++round) { /* the stage with the larger steps first, then the other one twice */
        const u32 s = round ? 1u - coarse : coarse;
        const i32 a = step[s][0][0], b = step[s][1][0], c = step[s][0][1], d = step[s][1][1], det = a * d - b * c;
        if (!det) continue;
        offset_write(s, 0u, (i32)g_offset[s][0] - divide(16 * ((i64)d * left[0] - (i64)b * left[1]), det));
        offset_write(s, 1u, (i32)g_offset[s][1] - divide(16 * ((i64)a * left[1] - (i64)c * left[0]), det));
        delay_us(200u);
        offset_mean(left);
    }
}
