/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Register-level ESP32-C6 peripherals:
 *   - SYSTIMER (0x6000A000): 40 MHz XTAL / 2.5 = 16 MHz counter -> 1 us uptime.
 *   - On-die TSENS (0x6000E058..5C): XTAL-clocked with eFuse BLK2 delta_t and <65 C interlock.
 *   - Fail-closed safe-pin allowlist & ADC1 channel-to-GPIO map (GPIO0..GPIO6).
 *
 * Register definitions and HAL step order follow Espressif ESP32-C6 TRM and ESP-IDF v5.5.6
 * (Copyright Espressif Systems (Shanghai) CO LTD, Apache-2.0):
 *   - components/soc/esp32c6/register/soc/{systimer,apb_saradc,pcr,pmu,efuse}_reg.h
 *   - components/soc/esp32c6/include/soc/{adc_channel,regi2c_saradc}.h
 *   - components/hal/esp32c6/include/hal/{systimer_ll,temperature_sensor_ll,regi2c_ctrl_ll,adc_ll}.h
 *   - components/efuse/esp32c6/{esp_efuse_rtc_calib.c,esp_efuse_table.csv} for the start value of the ADC */
#include "ebm_c6.h"

/* Pure 32-bit C99 TSENS scaling (DAC=15, offset=0: T(C) = 0.4386 * raw - 20.52).
 * Returns centi-degrees C (0.01 C units); zero 64-bit division / zero libgcc. */
i32 c6_tsens_raw_to_c_x100(u32 raw)
{
    i32 scaled = (i32)(raw & 0xFFu) * 4386 - 205200;
    return scaled / 100;
}

/* Fail-closed ESP32-C6 safe-pin allowlist (SOC_GPIO_PIN_COUNT = 31: GPIO0..GPIO30).
 * Protected pins:
 *   - GPIO12, GPIO13: native USB-Serial/JTAG D- / D+
 *   - GPIO24..GPIO30: MSPI Flash (SPICS0, SPIQ, SPIWP, VDD_SPI, SPIHD, SPICLK, SPID)
 *   - GPIO4, GPIO5, GPIO8, GPIO9, GPIO15: ESP32-C6 strapping pins (MTMS/MTDI/boot/ROM log) */
int c6_mcp_pin_allowed(u32 pin, int want_output)
{
    (void)want_output;
    if (pin > C6_GPIO_MAX) return 0;
    if (pin == 12u || pin == 13u) return 0;
    if (pin >= 24u && pin <= 30u) return 0;
    if (pin == 4u || pin == 5u || pin == 8u || pin == 9u || pin == 15u) return 0;
    return 1;
}

/* ESP32-C6 ADC1 channels CH0..CH6 map 1:1 to GPIO0..GPIO6 (adc_channel.h). */
int c6_mcp_adc_channel_pin(u32 ch)
{
    if (ch > 6u) return -1;
    return c6_mcp_pin_allowed(ch, 0) ? (int)ch : -1;
}

#if !defined(EBM_HOST)
void c6_systimer_init(void)
{
    /* Enable SYSTIMER APB + function clock (XTAL 40 MHz / 2.5 = 16 MHz; systimer_ll.h:29-57). */
    REG(C6_PCR_SYSTIMER_CONF) = (REG(C6_PCR_SYSTIMER_CONF) | C6_BIT(0)) & ~C6_BIT(1);
    REG(C6_PCR_SYSTIMER_FUNC_CLK) = (REG(C6_PCR_SYSTIMER_FUNC_CLK) & ~C6_BIT(20)) | C6_BIT(22);
    c6_fence();
    /* Enable SYSTIMER_CLK_EN (BIT31) and UNIT0_WORK_EN (BIT30); never stall UNIT0. */
    REG(C6_SYSTIMER_CONF) = (REG(C6_SYSTIMER_CONF) | C6_BIT(31) | C6_BIT(30)) &
                            ~(C6_BIT(28) | C6_BIT(27));
    c6_fence();
}

u32 c6_uptime_us(void)
{
    REG(C6_SYSTIMER_UNIT0_OP) = C6_BIT(30); /* SYSTIMER_TIMER_UNIT0_UPDATE */
    u32 t0 = cycles();
    while (!(REG(C6_SYSTIMER_UNIT0_OP) & C6_BIT(29))) {
        if ((u32)(cycles() - t0) >= (u32)CPU_MHZ * 100u) break;
    }
    u32 hi = REG(C6_SYSTIMER_UNIT0_HI) & 0xFFFFFu;
    u32 lo = REG(C6_SYSTIMER_UNIT0_LO);
    return (hi << 28) | (lo >> 4); /* 16 MHz / 16 = 1 MHz (1 us) */
}

u32 c6_tsens_read_raw(void)
{
    /* Enable PERIF I2C for SAR/TSENS without ever setting TXRF BIT28 (regi2c_ctrl_ll.h:80-89). */
    u32 pwc = REG(C6_PMU_RF_PWC) & ~C6_PMU_XPD_TXRF_I2C_FORBIDDEN;
    REG(C6_PMU_RF_PWC) = pwc & ~C6_PMU_PERIF_I2C_RSTB;
    c6_fence();
    delay_us(2u);
    REG(C6_PMU_RF_PWC) = pwc | C6_PMU_XPD_PERIF_I2C | C6_PMU_PERIF_I2C_RSTB;
    c6_fence();

    /* Enable SARADC APB/func clocks and TSENS XTAL clock (pcr_reg.h:788-883,
     * temperature_sensor_ll.h:79-114: PCR_TSENS_CLK_SEL BIT20 = 1 selects XTAL). */
    REG(C6_PCR_SARADC_CONF) = (REG(C6_PCR_SARADC_CONF) | C6_BIT(0) | C6_BIT(2)) &
                              ~(C6_BIT(1) | C6_BIT(3));
    REG(C6_PCR_SARADC_CLKM_CONF) |= C6_BIT(22);
    REG(C6_PCR_TSENS_CLK_CONF) = C6_BIT(22) | C6_BIT(20) | C6_BIT(23);
    c6_fence();
    REG(C6_PCR_TSENS_CLK_CONF) = C6_BIT(22) | C6_BIT(20);
    c6_fence();

    /* Select default TSENS DAC range = 15 (0xF: -10..80 C, offset = 0; regi2c_saradc.h:77-79). */
    (void)c6_i2c_ana_write_mask(C6_I2C_BLK_SAR_ADC, 6u, 3u, 0u, 15u);

    /* Power up TSENS (APB_SARADC_APB_TSENS_CTRL_REG +0x58 BIT22; CTRL2 +0x5C BIT15). */
    REG(C6_APB_SARADC_BASE + 0x5Cu) |= C6_BIT(15);
    REG(C6_APB_SARADC_BASE + 0x58u) |= C6_BIT(22);
    c6_fence();
    delay_us(2000u);

    u32 raw = REG(C6_APB_SARADC_BASE + 0x58u) & 0xFFu;
    REG(C6_APB_SARADC_BASE + 0x58u) &= ~C6_BIT(22);
    c6_fence();
    return raw;
}

/* The converter subtracts this from every reading. The factory stores the right value for each chip. This one is for the widest
 * input range. 0: none stored. */
u32 c6_adc_start_value(void)
{
    return REG(C6_EFUSE_MAC_SPI_SYS_3) >> 27 ? 1600u + (REG(C6_EFUSE_SYS_PART1_DATA5) >> 15 & 1023u) : 0u;
}

i32 c6_tsens_efuse_delta_x10(void)
{
    /* EFUSE_RD_SYS_PART1_DATA4_REG (0x600B086C) [8:0] (temperature_sensor_ll.h:281-287). */
    u32 raw9 = REG(C6_EFUSE_SYS_PART1_DATA4) & 0x1FFu;
    i32 mag = (i32)(raw9 & 0xFFu);
    return (raw9 & 0x100u) ? -mag : mag;
}

i32 c6_tsens_cal_c_x100(u32 raw)
{
    return c6_tsens_raw_to_c_x100(raw) - c6_tsens_efuse_delta_x10() * 10;
}

u32 temperature(void)
{
    u32 raw = c6_tsens_read_raw();
    i32 t_cal = c6_tsens_cal_c_x100(raw);
    if (raw < C6_TSENS_RAW_MIN || raw > C6_TSENS_RAW_MAX || t_cal > 6500) {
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
