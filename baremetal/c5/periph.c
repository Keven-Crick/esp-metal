/* SPDX-License-Identifier: Apache-2.0 */
/* SPDX-FileCopyrightText: 2022-2026 Espressif Systems (Shanghai) CO LTD */
/* SPDX-FileCopyrightText: 2026 Keven Crick */
/* ESP32-C5 peripherals: temperature sensor with a stop at 65 degrees Celsius, GPIO check, I2C bus scan (D4/GPIO23,
 * D5/GPIO24), ADC with the XIAO's battery input, and a check of the quad PSRAM.
 *
 * Written for this project from the ESP32-C5 technical reference manual and ESP-IDF v5.5.6. Some steps follow that
 * project's C source, so this file is only under its licence. From its components folder:
 *   hal/esp32c5/include/hal/temperature_sensor_ll.h, adc_ll.h, i2c_ll.h, gpio_ll.h
 *   efuse/esp32c5/esp_efuse_rtc_calib.c, esp_efuse_table.csv        the start value of the ADC
 *   esp_psram/device/esp_psram_impl_ap_quad.c        the PSRAM's commands */
#include "ebm_c5.h"

/* ---- On-Die Temperature Sensor ---- */
u32 c5_tsens_read_raw(void)
{
    c5_ana_sensors_on();

    /* Enable SARADC APB/func clocks and TSENS XTAL clock. */
    REG(C5_PCR_SARADC_CONF) = (REG(C5_PCR_SARADC_CONF) | EBM_BIT(0) | EBM_BIT(2)) &
                              ~(EBM_BIT(1) | EBM_BIT(3));
    REG(C5_PCR_SARADC_CLKM_CONF) |= EBM_BIT(22);
    REG(C5_PCR_TSENS_CLK_CONF) = EBM_BIT(22) | EBM_BIT(20) | EBM_BIT(23); /* EN + XTAL + RST */
    ebm_fence();
    REG(C5_PCR_TSENS_CLK_CONF) = EBM_BIT(22) | EBM_BIT(20); /* release reset */
    ebm_fence();

    /* Ensure TSENS DAC range = 15 (0xF: -10..80 C, offset = 0) on I2C_SAR_ADC (0x69) reg 6 [3:0]. */
    c5_ana_write_bits(C5_ANA_SAR, 6u, 3u, 0u, 15u);

    /* Select XTAL clock in TSENS_CTRL2 (BIT15), power up TSENS (BIT22 of +0x58),
     * and wait for conversion settle. */
    REG(C5_APB_SARADC_BASE + 0x5Cu) |= EBM_BIT(15);
    REG(C5_APB_SARADC_BASE + 0x58u) |= EBM_BIT(22); /* TSENS_PU */
    ebm_fence();
    delay_us(2000u);

    u32 raw = REG(C5_APB_SARADC_BASE + 0x58u) & 0xFFu;
    REG(C5_APB_SARADC_BASE + 0x58u) &= ~EBM_BIT(22);
    ebm_fence();
    return raw;
}

i32 c5_tsens_efuse_delta_x10(void)
{
    /* EFUSE_BLK2 bit 128..136 = EFUSE_RD_SYS_PART1_DATA4_REG (0x600B486C) [8:0].
     * Bit 8 is sign (1 = negative), bits [7:0] = magnitude in 0.1 C units. */
    u32 raw9 = REG(C5_EFUSE_BASE + 0x6Cu) & 0x1FFu;
    i32 mag = (i32)(raw9 & 0xFFu);
    return (raw9 & 0x100u) ? -mag : mag;
}

i32 c5_tsens_cal_c_x100(u32 raw)
{
    /* T_cal(C) = (0.4386 * raw - 20.52) - delta_t / 10.0 */
    return c5_tsens_raw_to_c_x100(raw) - c5_tsens_efuse_delta_x10() * 10;
}

u32 temperature(void)
{
    u32 raw = c5_tsens_read_raw();
    i32 t_cal = c5_tsens_cal_c_x100(raw);
    if (raw < C5_TSENS_RAW_MIN || raw > C5_TSENS_RAW_MAX || t_cal > 6500) {
        line("TEMP_STOP", raw);
        halt();
    }
    return raw;
}

/* ---- Safe GPIO Test (USER_LED=GPIO27 active-low + D2=GPIO25 loopback readback) ---- */
/* Strictly avoids USB (GPIO13/14) and MSPI (GPIO15..22). */
u32 c5_gpio_test(void)
{
    const u32 led = XIAO_C5_PIN_USER_LED; /* GPIO27 */
    const u32 d2  = XIAO_C5_PIN_D2;       /* GPIO25 */
    u32 sv_mux_led = REG(C5_IO_MUX_PIN(led));
    u32 sv_mux_d2  = REG(C5_IO_MUX_PIN(d2));
    u32 sv_out_led = REG(C5_GPIO_FUNC_OUT_SEL(led));
    u32 sv_out_d2  = REG(C5_GPIO_FUNC_OUT_SEL(d2));

    /* Function 1 = GPIO, FUN_IE=1 (BIT9), FUN_DRV=2 (bits 11:10). */
    REG(C5_IO_MUX_PIN(led)) = (1u << 12) | (2u << 10) | EBM_BIT(9);
    REG(C5_IO_MUX_PIN(d2))  = (1u << 12) | (2u << 10) | EBM_BIT(9);
    /* Direct GPIO output select (0x100 = SIG_GPIO_OUT_IDX on ESP32-C5/C6/S3). */
    REG(C5_GPIO_FUNC_OUT_SEL(led)) = 0x100u;
    REG(C5_GPIO_FUNC_OUT_SEL(d2))  = 0x100u;
    REG(C5_GPIO_ENABLE_W1TS) = EBM_BIT(led) | EBM_BIT(d2);
    ebm_fence();

    u32 pass_bits = 0u;

    /* Test GPIO25 HIGH -> readback 1, LOW -> readback 0. */
    REG(C5_GPIO_OUT_W1TS) = EBM_BIT(d2);
    ebm_fence(); delay_us(10u);
    if (REG(C5_GPIO_IN) & EBM_BIT(d2)) pass_bits |= 1u;

    REG(C5_GPIO_OUT_W1TC) = EBM_BIT(d2);
    ebm_fence(); delay_us(10u);
    if (!(REG(C5_GPIO_IN) & EBM_BIT(d2))) pass_bits |= 2u;

    /* Test USER_LED (GPIO27): drive LOW (ON) -> read 0, drive HIGH (OFF) -> read 1. */
    REG(C5_GPIO_OUT_W1TC) = EBM_BIT(led);
    ebm_fence(); delay_us(5000u);
    if (!(REG(C5_GPIO_IN) & EBM_BIT(led))) pass_bits |= 4u;

    REG(C5_GPIO_OUT_W1TS) = EBM_BIT(led);
    ebm_fence(); delay_us(10u);
    if (REG(C5_GPIO_IN) & EBM_BIT(led)) pass_bits |= 8u;

    /* Restore to clean input state (LED off). */
    REG(C5_GPIO_ENABLE_W1TC) = EBM_BIT(led) | EBM_BIT(d2);
    REG(C5_GPIO_FUNC_OUT_SEL(led)) = sv_out_led;
    REG(C5_GPIO_FUNC_OUT_SEL(d2))  = sv_out_d2;
    REG(C5_IO_MUX_PIN(led)) = sv_mux_led;
    REG(C5_IO_MUX_PIN(d2))  = sv_mux_d2;
    ebm_fence();

    return pass_bits; /* 0x0F == all 4 checks passed */
}

/* ---- I2C0 Master Bus Scan (XIAO D4/SDA=GPIO23, D5/SCL=GPIO24) ---- */
static void i2c0_hw_init_100k(void)
{
    const u32 b = C5_I2C0_BASE;
    /* Enable I2C0 APB & SCLK (XTAL 48 MHz / 1 = 48 MHz). */
    REG(C5_PCR_I2C_CONF) = EBM_BIT(0) | EBM_BIT(1);
    ebm_fence();
    REG(C5_PCR_I2C_CONF) = EBM_BIT(0);
    REG(C5_PCR_I2C_SCLK_CONF) = EBM_BIT(22); /* EN=1, SEL=0 (XTAL 48M), DIV_NUM=0 */
    ebm_fence();

    /* Configure I2C0 100 kHz timing at 48 MHz SCLK: period = 480 ticks (low=240, high=240). */
    REG(b + 0x04u) = EBM_BIT(4) | EBM_BIT(1) | EBM_BIT(0); /* MS_MODE | SCL_FORCE_OUT | SDA_FORCE_OUT */
    REG(b + 0x00u) = 240u;          /* SCL_LOW_PERIOD */
    REG(b + 0x38u) = 240u;          /* SCL_HIGH_PERIOD */
    REG(b + 0x40u) = 120u;          /* SCL_START_HOLD */
    REG(b + 0x44u) = 120u;          /* SCL_RSTART_SETUP */
    REG(b + 0x48u) = 120u;          /* SCL_STOP_HOLD */
    REG(b + 0x4Cu) = 120u;          /* SCL_STOP_SETUP */
    REG(b + 0x30u) = 60u;           /* SDA_HOLD */
    REG(b + 0x34u) = 120u;          /* SDA_SAMPLE */
    REG(b + 0x50u) = EBM_BIT(8) | EBM_BIT(9) | (3u << 4) | 3u; /* filter */
    REG(b + 0x0Cu) = EBM_BIT(5) | 20u; /* timeout */
    REG(b + 0x18u) = EBM_BIT(12) | EBM_BIT(13); /* reset FIFOs */
    ebm_fence();
    REG(b + 0x18u) = 0u;
    REG(b + 0x04u) |= EBM_BIT(11);  /* CONF_UPGATE */
    ebm_fence();
}

static int i2c0_probe_addr(u8 addr7)
{
    const u32 b = C5_I2C0_BASE;
    REG(b + 0x18u) = EBM_BIT(12) | EBM_BIT(13);
    ebm_fence();
    REG(b + 0x18u) = 0u;
    REG(b + 0x24u) = 0xFFFFFFFFu;   /* INT_CLR */
    REG(b + 0x1Cu) = (u32)(addr7 << 1); /* TXFIFO: 7-bit addr + W(0) */
    /* COMD0: RSTART (op=6), COMD1: WRITE 1 byte ack_check_en (op=1, bit8=1, len=1), COMD2: STOP (op=2) */
    REG(b + 0x58u) = (6u << 11);
    REG(b + 0x5Cu) = (1u << 11) | EBM_BIT(8) | 1u;
    REG(b + 0x60u) = (2u << 11);
    REG(b + 0x04u) |= EBM_BIT(11);
    ebm_fence();
    REG(b + 0x04u) |= EBM_BIT(5);   /* TRANS_START */
    ebm_fence();

    u32 t0 = cycles();
    int got_nack = 0;
    while ((u32)(cycles() - t0) < (u32)CPU_MHZ * 3000u) {
        u32 raw = REG(b + 0x20u);
        if (raw & EBM_BIT(10)) got_nack = 1;
        if (raw & EBM_BIT(7)) {     /* TRANS_COMPLETE (after STOP finishes!) */
            REG(b + 0x24u) = 0xFFFFFFFFu;
            /* Ensure bus idle before returning. */
            u32 t1 = cycles();
            while ((REG(b + 0x08u) & EBM_BIT(4)) && (u32)(cycles() - t1) < (u32)CPU_MHZ * 500u) {}
            return got_nack ? 0 : 1;
        }
    }
    /* Timeout (or NACK that halted FSM without STOP): reset I2C0 FSM cleanly. */
    i2c0_hw_init_100k();
    return got_nack ? 0 : -1;
}

u32 c5_i2c0_scan(u32 *sda_scl_idle, u8 found_addrs[16], u32 *found_count)
{
    const u32 sda = XIAO_C5_PIN_D4_SDA; /* GPIO23 */
    const u32 scl = XIAO_C5_PIN_D5_SCL; /* GPIO24 */
    u32 sv_mux_sda = REG(C5_IO_MUX_PIN(sda));
    u32 sv_mux_scl = REG(C5_IO_MUX_PIN(scl));
    u32 sv_pin_sda = REG(C5_GPIO_PIN(sda));
    u32 sv_pin_scl = REG(C5_GPIO_PIN(scl));
    u32 sv_out_sda = REG(C5_GPIO_FUNC_OUT_SEL(sda));
    u32 sv_out_scl = REG(C5_GPIO_FUNC_OUT_SEL(scl));

    /* Configure GPIO23/24 as open-drain with internal pull-ups enabled. */
    REG(C5_IO_MUX_PIN(sda)) = (1u << 12) | (2u << 10) | EBM_BIT(9) | EBM_BIT(8);
    REG(C5_IO_MUX_PIN(scl)) = (1u << 12) | (2u << 10) | EBM_BIT(9) | EBM_BIT(8);
    REG(C5_GPIO_PIN(sda))   = sv_pin_sda | EBM_BIT(2); /* PAD_DRIVER=1 (open-drain) */
    REG(C5_GPIO_PIN(scl))   = sv_pin_scl | EBM_BIT(2);
    REG(C5_GPIO_OUT_W1TS)   = EBM_BIT(sda) | EBM_BIT(scl);
    REG(C5_GPIO_ENABLE_W1TS) = EBM_BIT(sda) | EBM_BIT(scl);
    ebm_fence();
    delay_us(50u);

    u32 in_idle = REG(C5_GPIO_IN);
    u32 idle_bits = ((in_idle & EBM_BIT(sda)) ? 1u : 0u) |
                    ((in_idle & EBM_BIT(scl)) ? 2u : 0u);
    if (sda_scl_idle) *sda_scl_idle = idle_bits;

    /* Route GPIO matrix: I2CEXT0_SCL=46, I2CEXT0_SDA=47; SIG_IN_SEL = BIT(8) on C5. */
    REG(C5_GPIO_FUNC_OUT_SEL(scl)) = 46u;
    REG(C5_GPIO_FUNC_OUT_SEL(sda)) = 47u;
    REG(C5_GPIO_FUNC_IN_SEL(46u))  = EBM_BIT(8) | scl;
    REG(C5_GPIO_FUNC_IN_SEL(47u))  = EBM_BIT(8) | sda;
    ebm_fence();

    i2c0_hw_init_100k();

    u32 scanned = 0u, nfound = 0u, timeouts = 0u;
    for (u8 a = 0x08u; a <= 0x77u; ++a) {
        int r = i2c0_probe_addr(a);
        scanned++;
        if (r > 0) {
            if (found_addrs && nfound < 16u) found_addrs[nfound] = a;
            nfound++;
        } else if (r < 0) {
            timeouts++;
            if (timeouts >= 4u) break;
        }
    }
    if (found_count) *found_count = nfound;

    /* Restore pins cleanly. */
    REG(C5_GPIO_ENABLE_W1TC) = EBM_BIT(sda) | EBM_BIT(scl);
    REG(C5_GPIO_FUNC_OUT_SEL(sda)) = sv_out_sda;
    REG(C5_GPIO_FUNC_OUT_SEL(scl)) = sv_out_scl;
    REG(C5_GPIO_PIN(sda)) = sv_pin_sda;
    REG(C5_GPIO_PIN(scl)) = sv_pin_scl;
    REG(C5_IO_MUX_PIN(sda)) = sv_mux_sda;
    REG(C5_IO_MUX_PIN(scl)) = sv_mux_scl;
    ebm_fence();

    return (scanned << 16) | (timeouts << 8) | (nfound & 0xFFu);
}

/* ---- APB_SARADC1 Oneshot Sampling ---- */
/* The converter subtracts this from every reading. The factory stores the right value for each chip. This one is for the widest
 * input range. 0: none stored. */
u32 c5_adc_start_value(void)
{
    const u32 version = REG(C5_EFUSE_BASE + 0x4Cu) >> 8 & 31u; /* of the stored values, 1 to 7 */
    return version - 1u < 7u ? 1600u + (REG(C5_EFUSE_BASE + 0x70u) >> 15 & 1023u) : 0u;
}

static void sar1_hw_setup(void)
{
    c5_ana_sensors_on(); /* This resets the analog part of the ADC, so the start value has to follow each time. */
    const u32 start = c5_adc_start_value();
    c5_ana_write(C5_ANA_SAR, 0u, (u8)start);
    c5_ana_write_bits(C5_ANA_SAR, 1u, 3u, 0u, start >> 8);
    c5_ana_write_bits(C5_ANA_SAR, 2u, 6u, 4u, 1u); /* its reference */

    /* Enable SARADC clocks: APB + function clock (XTAL 48 MHz / 16 = 3 MHz). */
    REG(C5_PCR_SARADC_CONF) = (REG(C5_PCR_SARADC_CONF) | EBM_BIT(0) | EBM_BIT(2)) &
                              ~(EBM_BIT(1) | EBM_BIT(3));
    REG(C5_PCR_SARADC_CLKM_CONF) = EBM_BIT(22) | (15u << 12); /* EN, SEL=0 (XTAL), DIV=16 */
    ebm_fence();

    /* Power on SAR via SW force (XPD_SAR_FORCE=3, SAR_CLK_GATED=1, SAR_CLK_DIV=2). */
    u32 ctrl = REG(C5_APB_SARADC_BASE + 0x00u);
    REG(C5_APB_SARADC_BASE + 0x00u) = (ctrl & ~((3u << 27) | (0xFFu << 7))) |
                                      (3u << 27) | (2u << 7) | EBM_BIT(6);
    /* Wait times for FSM stability. */
    REG(C5_APB_SARADC_BASE + 0x0Cu) = (100u << 16) | (8u << 8) | 5u;
    ebm_fence();
    delay_us(500u);
}

static int sar1_read_once(u32 ch, u16 *out_code)
{
    const u32 b = C5_APB_SARADC_BASE;
    REG(b + 0x4Cu) = EBM_BIT(31); /* clear APB_SARADC1_DONE_INT */
    u32 cfg = EBM_BIT(31) | ((ch & 0xFu) << 25) | (3u << 23); /* ADC1, ch, 12 dB atten */
    REG(b + 0x20u) = cfg;
    ebm_fence();
    delay_us(2u);
    REG(b + 0x20u) = cfg | EBM_BIT(29); /* ONETIME_START */
    ebm_fence();

    u32 t0 = cycles();
    while (!(REG(b + 0x44u) & EBM_BIT(31))) {
        if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 2000u) {
            REG(b + 0x20u) = cfg;
            return 0;
        }
    }
    *out_code = (u16)(REG(b + 0x2Cu) & 0x0FFFu);
    REG(b + 0x20u) = cfg;
    REG(b + 0x4Cu) = EBM_BIT(31);
    ebm_fence();
    return 1;
}

int c5_sar_adc1_noise(u32 ch, u32 count, u16 *scratch, c5_sar_stats_t *out)
{
    if (!scratch || !out || ch > 5u || count < 2u || count > 1024u) return 0;
    u32 pin = ch + 1u; /* ADC1_CH0..CH5 = GPIO1..GPIO6 */
    u32 sv_mux = REG(C5_IO_MUX_PIN(pin));
    REG(C5_GPIO_ENABLE_W1TC) = EBM_BIT(pin);
    /* Hi-Z analog input with weak pull-down on CH0..CH4 (no pull on CH5/ADC_BAT). */
    REG(C5_IO_MUX_PIN(pin)) = (1u << 12) | ((ch != 5u) ? EBM_BIT(7) : 0u);
    ebm_fence();

    sar1_hw_setup();
    u16 dummy = 0u;
    int ok = 1;
    for (u32 w = 0u; w < 4u; ++w) {
        if (!sar1_read_once(ch, &dummy)) { ok = 0; break; }
    }
    for (u32 i = 0u; ok && i < count; ++i) {
        if (!sar1_read_once(ch, &scratch[i])) { ok = 0; break; }
    }

    REG(C5_IO_MUX_PIN(pin)) = sv_mux;
    ebm_fence();
    if (!ok) return 0;
    return c5_sar_compute_stats(scratch, count, (u8)ch, out);
}

void c5_xiao_bat_probe(u32 *raw_off, u32 *raw_on)
{
    const u32 bat_pin = XIAO_C5_PIN_ADC_BAT; /* GPIO6 = ADC1_CH5 */
    const u32 crl_pin = XIAO_C5_PIN_ADC_CRL; /* GPIO26 = TPS22916 EN */
    u32 sv_mux_bat = REG(C5_IO_MUX_PIN(bat_pin));
    u32 sv_mux_crl = REG(C5_IO_MUX_PIN(crl_pin));
    u32 sv_out_crl = REG(C5_GPIO_FUNC_OUT_SEL(crl_pin));

    REG(C5_GPIO_ENABLE_W1TC) = EBM_BIT(bat_pin);
    REG(C5_IO_MUX_PIN(bat_pin)) = (1u << 12); /* Hi-Z analog, no pulls */
    REG(C5_IO_MUX_PIN(crl_pin)) = (1u << 12) | (2u << 10) | EBM_BIT(9);
    REG(C5_GPIO_FUNC_OUT_SEL(crl_pin)) = 0x100u;
    REG(C5_GPIO_ENABLE_W1TS) = EBM_BIT(crl_pin);
    ebm_fence();

    sar1_hw_setup();

    /* Measure with TPS22916 OFF (GPIO26=LOW). */
    REG(C5_GPIO_OUT_W1TC) = EBM_BIT(crl_pin);
    ebm_fence();
    delay_us(2000u);
    u32 acc0 = 0u;
    u16 s = 0u;
    for (u32 i = 0u; i < 16u; ++i) {
        sar1_read_once(5u, &s);
        acc0 += s;
    }

    /* Measure with TPS22916 ON (GPIO26=HIGH). */
    REG(C5_GPIO_OUT_W1TS) = EBM_BIT(crl_pin);
    ebm_fence();
    delay_us(2000u);
    u32 acc1 = 0u;
    for (u32 i = 0u; i < 16u; ++i) {
        sar1_read_once(5u, &s);
        acc1 += s;
    }

    /* Turn divider OFF to save power and restore pins. */
    REG(C5_GPIO_OUT_W1TC) = EBM_BIT(crl_pin);
    REG(C5_GPIO_ENABLE_W1TC) = EBM_BIT(crl_pin);
    REG(C5_GPIO_FUNC_OUT_SEL(crl_pin)) = sv_out_crl;
    REG(C5_IO_MUX_PIN(crl_pin)) = sv_mux_crl;
    REG(C5_IO_MUX_PIN(bat_pin)) = sv_mux_bat;
    ebm_fence();

    if (raw_off) *raw_off = acc0 >> 4;
    if (raw_on)  *raw_on  = acc1 >> 4;
}

/* ---- SPIMEM1 CS1 (GPIO15) Quad PSRAM Probe + Full-Span R/W Check ---- */
static int spi1_cs1_cmd(u8 cmd, u32 addr, int addr_bits, int dummy_cyc,
                        const u32 *tx_w, int tx_bits, u32 *rx_w, int rx_bits, int qpi_cmd)
{
    const u32 spi = C5_SPIMEM1_BASE;
    u32 sv_misc = REG(spi + 0x34u);
    u32 sv_ctrl = REG(spi + 0x08u);
    u32 sv_clk  = REG(spi + 0x14u);
    u32 sv_user = REG(spi + 0x18u);
    u32 sv_u1   = REG(spi + 0x1Cu);
    u32 sv_u2   = REG(spi + 0x20u);
    u32 sv_mlen = REG(spi + 0x24u);
    u32 sv_rlen = REG(spi + 0x28u);
    u32 sv_addr = REG(spi + 0x04u);
    u32 sv_w0   = REG(spi + 0x58u);
    u32 sv_w1   = REG(spi + 0x5Cu);

    /* CS1 active (BIT1=0), CS0 disabled (BIT0=1). */
    REG(spi + 0x34u) = (sv_misc & ~EBM_BIT(1)) | EBM_BIT(0);
    REG(spi + 0x08u) = EBM_BIT(21) | EBM_BIT(18) | EBM_BIT(19) |
                       (qpi_cmd ? (EBM_BIT(8) | EBM_BIT(24)) : 0u);
    REG(spi + 0x14u) = 0x00070307u; /* conservative slow clock */

    u32 u = EBM_BIT(31); /* USR_COMMAND */
    u32 u1 = 0u;
    if (addr_bits > 0) {
        u |= EBM_BIT(30);
        u1 |= ((u32)(addr_bits - 1) & 0x3Fu) << 26;
        /* On ESP32-C5 SPIMEM1, SPI_MEM_ADDR_REG holds the unshifted byte address. */
        REG(spi + 0x04u) = addr;
    }
    if (dummy_cyc > 0) {
        u |= EBM_BIT(29);
        u1 |= (u32)(dummy_cyc - 1) & 0x3Fu;
    }
    if (tx_bits > 0 && tx_w) {
        u |= EBM_BIT(27);
        REG(spi + 0x24u) = (u32)(tx_bits - 1);
        REG(spi + 0x58u) = tx_w[0];
        if (tx_bits > 32) REG(spi + 0x5Cu) = tx_w[1];
    }
    if (rx_bits > 0 && rx_w) {
        u |= EBM_BIT(28);
        REG(spi + 0x28u) = (u32)(rx_bits - 1);
        REG(spi + 0x58u) = 0u;
        REG(spi + 0x5Cu) = 0u;
    }
    REG(spi + 0x18u) = u;
    REG(spi + 0x1Cu) = u1;
    REG(spi + 0x20u) = (7u << 28) | (u32)cmd;
    ebm_fence();

    REG(spi + 0x00u) = EBM_BIT(18);
    u32 t0 = cycles();
    int ok = 1;
    while (REG(spi + 0x00u) & EBM_BIT(18)) {
        if ((u32)(cycles() - t0) > (u32)CPU_MHZ * 10000u) { ok = 0; break; }
    }
    if (ok && rx_bits > 0 && rx_w) {
        rx_w[0] = REG(spi + 0x58u);
        if (rx_bits > 32) rx_w[1] = REG(spi + 0x5Cu);
    }

    REG(spi + 0x04u) = sv_addr;
    REG(spi + 0x08u) = sv_ctrl;
    REG(spi + 0x14u) = sv_clk;
    REG(spi + 0x18u) = sv_user;
    REG(spi + 0x1Cu) = sv_u1;
    REG(spi + 0x20u) = sv_u2;
    REG(spi + 0x24u) = sv_mlen;
    REG(spi + 0x28u) = sv_rlen;
    REG(spi + 0x58u) = sv_w0;
    REG(spi + 0x5Cu) = sv_w1;
    REG(spi + 0x34u) = sv_misc;
    ebm_fence();
    return ok;
}

void c5_psram_probe(c5_psram_info_t *info)
{
    if (!info) return;
    info->id24 = 0u;
    info->eid_lo = 0u;
    info->eid_hi = 0u;
    info->size_bytes = 0u;
    info->rw_ok = 0u;
    info->words_checked = 0u;
    info->detected = 0u;

    /* Route GPIO15 to SPICS1 (MCU_SEL=0, FUN_DRV=2, FUN_IE=1, FUN_PU=1). */
    u32 sv_cs1_mux = REG(C5_IO_MUX_PIN(15u));
    REG(C5_IO_MUX_PIN(15u)) = (2u << 10) | EBM_BIT(9) | EBM_BIT(8);
    ebm_fence();
    delay_us(50u);

    /* Exit QPI (0xF5) in case PSRAM was left in QPI mode, then reset (0x66, 0x99). */
    spi1_cs1_cmd(0xF5u, 0u, 0, 0, 0, 0, 0, 0, 1);
    delay_us(20u);
    spi1_cs1_cmd(0x66u, 0u, 0, 0, 0, 0, 0, 0, 0);
    spi1_cs1_cmd(0x99u, 0u, 0, 0, 0, 0, 0, 0, 0);
    delay_us(100u);

    /* Read 64-bit ID (0x9F + 24-bit addr 0 -> 64 bits: MFID, KGD, EID[47:0]). */
    u32 rx[2] = { 0u, 0u };
    spi1_cs1_cmd(0x9Fu, 0u, 24, 0, 0, 0, rx, 64, 0);
    /* Retry once if first read is dummy (per AP Memory 16M/64M note). */
    if (((rx[0] >> 8) & 0xFFu) != 0x5Du) {
        rx[0] = 0u; rx[1] = 0u;
        spi1_cs1_cmd(0x9Fu, 0u, 24, 0, 0, 0, rx, 64, 0);
    }

    info->id24   = rx[0] & 0x00FFFFFFu;
    info->eid_lo = rx[0];
    info->eid_hi = rx[1];

    u8 kgd = (u8)((rx[0] >> 8) & 0xFFu);
    u8 eid47_40 = (u8)((rx[0] >> 16) & 0xFFu);
    if (kgd == 0x5Du) {
        info->detected = 1u;
        if (eid47_40 == 0x26u) {
            info->size_bytes = 8u * 1024u * 1024u;
        } else {
            u8 dens = (u8)((eid47_40 >> 5) & 7u);
            info->size_bytes = (dens == 0u) ? (2u * 1024u * 1024u) :
                               (dens == 1u) ? (4u * 1024u * 1024u) :
                               (dens == 2u) ? (8u * 1024u * 1024u) : 0u;
        }

        /* Write (0x02) and read back (0x03) 8 bytes at four addresses across the detected span.
         * Distinct patterns rule out aliasing. This overwrites those 32 bytes of PSRAM. */
        const u32 addrs[4] = {
            0x000000u,
            (info->size_bytes >= 2u * 1024u * 1024u) ? 0x100000u : 0x000100u,
            (info->size_bytes >= 4u * 1024u * 1024u) ? 0x3FFFE0u : 0x000200u,
            (info->size_bytes >= 8u * 1024u * 1024u) ? 0x7FFFE0u : 0x000300u
        };
        const u32 pats[4][2] = {
            { 0xA55A1234u, 0x5AA5F00Du },
            { 0xCAFEBABEu, 0xDEADBEEFu },
            { 0x31415926u, 0x27182818u },
            { 0xC5C50008u, 0x13579BDFu }
        };
        u32 ok_all = 1u;
        for (u32 i = 0u; i < 4u; ++i) {
            if (!spi1_cs1_cmd(0x02u, addrs[i], 24, 0, pats[i], 64, 0, 0, 0)) ok_all = 0u;
        }
        for (u32 i = 0u; i < 4u; ++i) {
            u32 rd[2] = { 0u, 0u };
            if (!spi1_cs1_cmd(0x03u, addrs[i], 24, 0, 0, 0, rd, 64, 0)) ok_all = 0u;
            if (rd[0] == pats[i][0]) info->words_checked++; else ok_all = 0u;
            if (rd[1] == pats[i][1]) info->words_checked++; else ok_all = 0u;
        }
        info->rw_ok = ok_all;
    }

    REG(C5_IO_MUX_PIN(15u)) = sv_cs1_mux;
    ebm_fence();
}
