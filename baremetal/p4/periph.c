/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Register-level ESP32-P4 peripherals:
 *   - SYSTIMER (0x500E2000): 40 MHz XTAL / 2.5 = 16 MHz counter -> 1 us uptime.
 *   - Standalone LP TSENS (0x5012F000): LP_PLL-clocked with eFuse SYS_PART2_DATA3 delta_t
 *     and <65 C interlock.
 *   - Fail-closed safe-pin allowlist (GPIO0..GPIO54) & ADC1 channel-to-GPIO map (GPIO16..GPIO23).
 *
 * Register definitions and HAL step order follow Espressif ESP32-P4 TRM and public ESP-IDF
 * headers (Copyright Espressif Systems (Shanghai) CO LTD, Apache-2.0):
 *   - components/soc/esp32p4/register/hw_ver3/soc/{systimer,tsens,hp_sys_clkrst,lp_clkrst,
 *     lpperi,pmu,efuse,io_mux}_reg.h
 *   - components/soc/esp32p4/include/soc/{adc_channel,regi2c_saradc}.h
 *   - components/esp_hal_systimer/esp32p4/include/hal/systimer_ll.h
 *   - components/esp_hal_ana_conv/esp32p4/include/hal/temperature_sensor_ll.h
 *   - components/esp_hal_regi2c/esp32p4/include/hal/regi2c_ctrl_ll.h
 *   - components/efuse/esp32p4/{esp_efuse_rtc_calib.c,esp_efuse_table.csv} for the start value of the ADC */
#include "ebm_p4.h"

/* Pure 32-bit C99 TSENS scaling (DAC=15, offset=0: T(C) = 0.4386 * raw - 20.52;
 * temperature_sensor_ll.h:40-43). Returns centi-degrees C (0.01 C units); zero libgcc. */
i32 p4_tsens_raw_to_c_x100(u32 raw)
{
    i32 scaled = (i32)(raw & 0xFFu) * 4386 - 205200;
    return scaled / 100;
}

/* Fail-closed ESP32-P4 safe-pin allowlist (SOC_GPIO_PIN_COUNT = 55: GPIO0..GPIO54).
 * Protected pins (soc/io_mux_reg.h:177-186,347-397):
 *   - GPIO24, GPIO25: native USB-Serial/JTAG PHY0 (D-, D+)
 *   - GPIO26, GPIO27: USB-OTG FS PHY1 (D-, D+)
 *   - GPIO32..GPIO38: strapping pins (Diag Sel1/0, USB2JTAG sel, Boot Mode 3..0, UART0 TX/RX)
 * Note: ESP32-P4 Flash/PSRAM use dedicated MSPI pads (SOC_MSPI_HAS_INDEPENT_IOMUX = 1). */
int p4_mcp_pin_allowed(u32 pin, int want_output)
{
    (void)want_output;
    if (pin > P4_GPIO_MAX) return 0;
    if (pin >= 24u && pin <= 27u) return 0;
    if (pin >= 32u && pin <= 38u) return 0;
    return 1;
}

/* ESP32-P4 ADC1 channels CH0..CH7 map to GPIO16..GPIO23 (soc/adc_channel.h:9-31). */
int p4_mcp_adc_channel_pin(u32 ch)
{
    if (ch > 7u) return -1;
    u32 pin = 16u + ch;
    return p4_mcp_pin_allowed(pin, 0) ? (int)pin : -1;
}

#if !defined(EBM_HOST)
void p4_systimer_init(void)
{
    /* Enable SYSTIMER APB + function clock (XTAL 40 MHz / 2.5 = 16 MHz; systimer_ll.h:39-99). */
    REG(P4_HP_SOC_CLK_CTRL2)   |= P4_BIT(23);  /* REG_SYSTIMER_APB_CLK_EN */
    REG(P4_HP_RST_EN1)         &= ~P4_BIT(5);  /* REG_RST_EN_STIMER = 0 */
    REG(P4_HP_PERI_CLK_CTRL21) = (REG(P4_HP_PERI_CLK_CTRL21) & ~P4_BIT(29)) | P4_BIT(30);
    p4_fence();
    /* Enable SYSTIMER_CLK_EN (BIT31) and UNIT0_WORK_EN (BIT30); never stall UNIT0. */
    REG(P4_SYSTIMER_CONF) = (REG(P4_SYSTIMER_CONF) | P4_BIT(31) | P4_BIT(30)) &
                            ~(P4_BIT(28) | P4_BIT(27));
    p4_fence();
}

u32 p4_uptime_us(void)
{
    REG(P4_SYSTIMER_UNIT0_OP) = P4_BIT(30); /* SYSTIMER_TIMER_UNIT0_UPDATE */
    u32 t0 = cycles();
    while (!(REG(P4_SYSTIMER_UNIT0_OP) & P4_BIT(29))) {
        if ((u32)(cycles() - t0) >= (u32)CPU_MHZ * 100u) break;
    }
    u32 hi = REG(P4_SYSTIMER_UNIT0_HI) & 0xFFFFFu;
    u32 lo = REG(P4_SYSTIMER_UNIT0_LO);
    return (hi << 28) | (lo >> 4); /* 16 MHz / 16 = 1 MHz (1 us) */
}

u32 p4_tsens_read_raw(void)
{
    /* Enable LP_PLL (sole TSENS clock source on P4; temperature_sensor_ll.h:107, clk_tree_ll.h:136). */
    REG(P4_PMU_HP_SLP_LP_CK_PWR) |= P4_BIT(27); /* PMU_HP_SLEEP_XPD_LPPLL */
    REG(P4_LP_CLK_EN)            |= P4_BIT(29); /* LP_CLKRST_PLL8M_CLK_FORCE_ON */

    /* Enable PERIF I2C for SAR/TSENS without ever touching TXRF BIT28 (regi2c_ctrl_ll.h:71-80). */
    u32 pwc = REG(P4_PMU_RF_PWC) & ~P4_PMU_XPD_TXRF_I2C_FORBIDDEN;
    REG(P4_PMU_RF_PWC) = pwc & ~P4_PMU_PERIF_I2C_RSTB;
    p4_fence();
    delay_us(2u);
    REG(P4_PMU_RF_PWC) = pwc | P4_PMU_XPD_PERIF_I2C | P4_PMU_PERIF_I2C_RSTB;
    p4_fence();

    /* Enable standalone LP_TSENS bus clock and release reset (lpperi_reg.h:27,177). */
    REG(P4_LPPERI_CLK_EN)   |= P4_BIT(17);
    REG(P4_LPPERI_RESET_EN) |= P4_BIT(18);
    p4_fence();
    REG(P4_LPPERI_RESET_EN) &= ~P4_BIT(18);
    REG(P4_TSENS_BASE + 0x18u) |= P4_BIT(0); /* TSENS_CLK_CONF_REG: TSENS_CLK_EN */
    p4_fence();

    /* Select default TSENS DAC range = 15 (0xF: -10..80 C, offset = 0; regi2c_saradc.h:53-55). */
    (void)p4_i2c_ana_write_mask(P4_I2C_BLK_SAR_ADC, 6u, 3u, 0u, 15u);

    /* Power up TSENS under SW control (TSENS_CTRL_REG +0x00: BIT23 FORCE | BIT22 POWER_UP | BIT9 SAMPLE_EN). */
    REG(P4_TSENS_BASE + 0x00u) |= P4_BIT(23) | P4_BIT(22) | P4_BIT(9);
    p4_fence();
    delay_us(2000u);

    u32 t0 = cycles();
    while (!(REG(P4_TSENS_BASE + 0x00u) & P4_BIT(8))) { /* TSENS_READY */
        if ((u32)(cycles() - t0) >= (u32)CPU_MHZ * 2000u) break;
    }
    u32 raw = REG(P4_TSENS_BASE + 0x00u) & 0xFFu;
    REG(P4_TSENS_BASE + 0x00u) &= ~(P4_BIT(22) | P4_BIT(9));
    p4_fence();
    return raw;
}

/* The converter subtracts this from every reading. The factory stores the right value for each chip. This one is for ADC1 with
 * the widest input range. 0: none stored. */
u32 p4_adc_start_value(void)
{
    if (!(REG(P4_EFUSE_MAC_SYS_2) >> 8 & 31u)) return 0u; /* version of the stored values */
    return 1400u + (REG(P4_EFUSE_SYS_PART1_DATA4) >> 30 | (REG(P4_EFUSE_SYS_PART1_DATA5) & 255u) << 2);
}

i32 p4_tsens_efuse_delta_x10(void)
{
    /* EFUSE_RD_SYS_PART2_DATA3_REG (0x5012D168) [9:0] (efuse_reg.h:2089, temperature_sensor_ll.h:275). */
    u32 raw9 = REG(P4_EFUSE_SYS_PART2_DATA3) & 0x1FFu;
    i32 mag = (i32)(raw9 & 0xFFu);
    return (raw9 & 0x100u) ? -mag : mag;
}

i32 p4_tsens_cal_c_x100(u32 raw)
{
    return p4_tsens_raw_to_c_x100(raw) - p4_tsens_efuse_delta_x10() * 10;
}

u32 temperature(void)
{
    u32 raw = p4_tsens_read_raw();
    i32 t_cal = p4_tsens_cal_c_x100(raw);
    if (raw < P4_TSENS_RAW_MIN || raw > P4_TSENS_RAW_MAX || t_cal > 6500) {
        line("TEMP_STOP", raw);
        halt();
    }
    return raw;
}

int safe_temp(void)
{
    return temperature() != 0u;
}
#endif
