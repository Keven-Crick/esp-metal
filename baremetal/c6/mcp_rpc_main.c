/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Zero-SDK interactive JSON-RPC firmware for ESP32-C6 (RV32IMAC).
 * Speaks newline-delimited JSON-RPC over native USB-Serial/JTAG (0x6000F000).
 * Reuses freestanding drivers/mcp_rpc_core.c & drivers/ebm_telemetry.c unmodified.
 * Zero SDK, zero RTOS, zero libgcc, zero ROM calls, zero Wi-Fi/BLE/802.15.4, zero RF TX.
 * Evidence status: L2 (compile, disassembly, ROM-call, and image-format verified only).
 *
 * Peripheral register/HAL sequences (LEDC Gamma RAM, I2C0, SAR ADC1+GDMA) follow Espressif
 * ESP32-C6 TRM and ESP-IDF v5.5.6 (Copyright Espressif Systems (Shanghai) CO LTD, Apache-2.0):
 *   - components/soc/esp32c6/register/soc/{ledc,i2c,apb_saradc,gdma,pcr,gpio,io_mux}_reg.h
 *   - components/soc/esp32c6/include/soc/gpio_sig_map.h
 *   - components/hal/esp32c6/include/hal/{ledc_ll,adc_ll}.h */
#include "adc_rate.h"
#include "ebm_types.h"
#include "ebm_telemetry.h"
#include "mcp_rpc_core.h"
#include "ebm_c6.h"

#define ALIGN16      __attribute__((aligned(16)))
#define LEDC_SRC_HZ  40000000u /* XTAL 40 MHz via PCR_LEDC_SCLK_CONF */

/* ==================== JSON EMIT HELPERS ==================== */
__attribute__((noinline))
static void j_str(const char *s)
{
    put('"');
    text(s);
    put('"');
}

__attribute__((noinline))
static void j_kv_str(const char *k, const char *v, int comma)
{
    if (comma) put(',');
    j_str(k); put(':'); j_str(v);
}

__attribute__((noinline))
static void j_kv_u32(const char *k, u32 v, int comma)
{
    if (comma) put(',');
    j_str(k); put(':'); number(v);
}

__attribute__((noinline))
static void j_kv_bool(const char *k, int v, int comma)
{
    if (comma) put(',');
    j_str(k); put(':'); text(v ? "true" : "false");
}

__attribute__((noinline))
static void j_begin_ok(u32 id)
{
    text("{\"id\":");
    number(id);
    text(",\"ok\":true");
}

__attribute__((noinline))
static void j_u32s(const char *keys_nul, const u32 *vals, u32 n)
{
    const char *p = keys_nul;
    for (u32 i = 0u; i < n; ++i) {
        j_kv_u32(p, vals[i], 1);
        while (*p++) {}
    }
}

__attribute__((noinline))
static void j_err(u32 id, const char *err_code, int has_pin, u32 pin)
{
    put('{');
    j_kv_u32("id", id, 0);
    j_kv_bool("ok", 0, 1);
    j_kv_str("err", err_code, 1);
    if (has_pin) j_kv_u32("pin", pin, 1);
    put('}');
    newline();
}

static void emit_who1_object(void)
{
    u32 rev = c6_chip_rev();
    text("{\"schema_version\":1,\"chip\":\"esp32c6\",\"rev\":\"");
    number((rev >> 8) & 0xFFu);
    put('.');
    number(rev & 0xFFu);
    text("\",\"flash_bytes\":");
    number(flash_bytes()); /* 0 if the flash did not say: hosts reject that */
    text(",\"psram_bytes\":0,\"capabilities\":{\"silicon_verified\":[],\"experimental\":[]},"
         "\"rx_only_bridge_compatible\":false,\"max_dma_mhz\":0,\"usb_mode\":\"Serial-JTAG\","
         "\"firmware_id\":\"ebm-mcp-rpc-");
    text(HF ? "flash" : "ram");
    text("\",\"sdk_version\":\"none\"}");
}

/* ==================== HARDWARE LEDC PWM (ESP32-C6 Gamma RAM) ====================
 * Anchors: soc/ledc_reg.h, soc/pcr_reg.h (PCR_LEDC_CONF +0x34, SCLK_CONF +0x38),
 * hal/ledc_ll.h (TIMER0_CONF shift-5 divider, Gamma RAM entry 0, CONF_REG +0x1F0). */
static int g_pwm_active_pin = -1;

static void hw_pwm_stop(int pin)
{
    REG(C6_LEDC_BASE + 0x00u) = C6_BIT(4);               /* SIG_OUT_EN=0 | PARA_UP */
    REG(C6_LEDC_BASE + 0xA0u) |= C6_BIT(26) | C6_BIT(23); /* PARA_UP | PAUSE */
    c6_fence();
    if (pin >= 0 && pin <= (int)C6_GPIO_MAX) {
        c6_gpio_out_enable((u32)pin, 0);
        c6_gpio_route_out((u32)pin, C6_GPIO_SIMPLE_OUT_SIG, 0);
    }
    g_pwm_active_pin = -1;
}

static u32 hw_pwm_start(u32 pin, const ebm_pwm_plan_t *pl)
{
    REG(C6_PCR_LEDC_CONF) = (REG(C6_PCR_LEDC_CONF) | C6_BIT(0)) & ~C6_BIT(1);
    REG(C6_PCR_LEDC_SCLK_CONF) = C6_BIT(22) | (3u << 20); /* EN | XTAL 40 MHz */
    c6_fence();

    if (g_pwm_active_pin >= 0 && g_pwm_active_pin != (int)pin) {
        hw_pwm_stop(g_pwm_active_pin);
    }

    c6_gpio_pad_cfg(pin, 1, 0, 0, 2u); /* input_en=1 for live edge readback */
    c6_gpio_set_open_drain(pin, 0);
    c6_gpio_route_out(pin, C6_GPIO_SIG_LEDC_CH0, 1);
    c6_gpio_out_enable(pin, 1);

    /* Enable LEDC register & CH0 gamma RAM clock (LEDC_CONF_REG = +0x1F0). */
    REG(C6_LEDC_BASE + 0x1F0u) = C6_BIT(31) | C6_BIT(2) | 3u;
    c6_fence();
    delay_us(5u);

    /* TIMER0_CONF (+0xA0): DUTY_RES=[4:0], CLK_DIV=[22:5], RST=BIT24, PARA_UP=BIT26. */
    u32 tbase = ((pl->div_q8 & 0x3FFFFu) << 5) | (pl->res_bits & 0x1Fu);
    REG(C6_LEDC_BASE + 0xA0u) = tbase | C6_BIT(24);
    c6_fence();
    delay_us(2u);
    REG(C6_LEDC_BASE + 0xA0u) = tbase | C6_BIT(26);
    c6_fence();
    delay_us(2u);

    /* CH0 HPOINT, DUTY, and 1-entry non-fading Gamma RAM slot 0 (ledc_ll.h:628-657). */
    REG(C6_LEDC_BASE + 0x04u) = 0u;
    REG(C6_LEDC_BASE + 0x08u) = pl->duty_counts << 4;
    REG(C6_LEDC_BASE + 0x104u) = 0u; /* GAMMA_WR_ADDR = 0 */
    c6_fence();
    delay_us(5u);
    REG(C6_LEDC_BASE + 0x100u) = (1u << 21) | (0u << 11) | (1u << 1) | 1u; /* num=1, scale=0, cyc=1, inc=1 */
    REG(C6_LEDC_BASE + 0x104u) = 0u;
    c6_fence();
    delay_us(5u);
    REG(C6_LEDC_BASE + 0x180u) = 1u;          /* GAMMA_ENTRY_NUM = 1 */
    REG(C6_LEDC_BASE + 0x0Cu)  = C6_BIT(31);  /* LEDC_DUTY_START_CH0 */
    REG(C6_LEDC_BASE + 0x00u)  = C6_BIT(4) | C6_BIT(2); /* PARA_UP | SIG_OUT_EN */
    c6_fence();
    delay_us(50u);
    g_pwm_active_pin = (int)pin;

    /* Count rising edges on the live GPIO pad over 2 ms as hardware self-check. */
    u32 edges = 0u;
    int prev = c6_gpio_read(pin);
    u32 t0 = cycles();
    u32 span = 2000u * (u32)CPU_MHZ;
    while ((u32)(cycles() - t0) < span) {
        int cur = c6_gpio_read(pin);
        if (cur && !prev) edges++;
        prev = cur;
    }
    return edges;
}

/* ==================== HARDWARE I2C0 MASTER SCAN ====================
 * Anchors: soc/i2c_reg.h (0x60004000), soc/pcr_reg.h (+0x20, +0x24), gpio_sig_map.h (45/46). */
static int c6_i2c_bus_recover(u32 sda, u32 scl)
{
    c6_gpio_pad_cfg(sda, 1, 1, 0, 2u);
    c6_gpio_pad_cfg(scl, 1, 1, 0, 2u);
    c6_gpio_set_open_drain(sda, 1);
    c6_gpio_set_open_drain(scl, 1);
    c6_gpio_write(sda, 1);
    c6_gpio_write(scl, 1);
    c6_gpio_route_out(sda, C6_GPIO_SIMPLE_OUT_SIG, 1);
    c6_gpio_route_out(scl, C6_GPIO_SIMPLE_OUT_SIG, 1);
    c6_gpio_out_enable(sda, 1);
    c6_gpio_out_enable(scl, 1);
    c6_fence();
    delay_us(10u);

    for (u32 i = 0u; i < 9u; ++i) {
        if (c6_gpio_read(sda) && c6_gpio_read(scl)) break;
        c6_gpio_write(scl, 0); delay_us(5u);
        c6_gpio_write(scl, 1); delay_us(5u);
    }
    c6_gpio_write(sda, 0); delay_us(5u);
    c6_gpio_write(scl, 1); delay_us(5u);
    c6_gpio_write(sda, 1); delay_us(10u);
    return c6_gpio_read(sda) && c6_gpio_read(scl);
}

static int c6_i2c_hw_init(u32 sda, u32 scl, u32 bus_hz)
{
    const u32 b = C6_I2C0_BASE;
    u32 half = 40000000u / (2u * bus_hz);
    if (half < 20u || half > 511u) return 0;
    u32 wh = (half >= 40u) ? 10u : 4u;

    REG(C6_PCR_I2C_CONF) = C6_BIT(0) | C6_BIT(1);
    c6_fence();
    REG(C6_PCR_I2C_CONF) = C6_BIT(0);
    REG(C6_PCR_I2C_SCLK_CONF) = C6_BIT(22); /* EN=1, SEL=0 (XTAL 40 MHz), DIV=0 */
    c6_fence();

    c6_gpio_pad_cfg(sda, 1, 1, 0, 2u);
    c6_gpio_pad_cfg(scl, 1, 1, 0, 2u);
    c6_gpio_set_open_drain(sda, 1);
    c6_gpio_set_open_drain(scl, 1);
    c6_gpio_write(sda, 1);
    c6_gpio_write(scl, 1);
    c6_gpio_out_enable(sda, 1);
    c6_gpio_out_enable(scl, 1);
    c6_gpio_route_out(scl, C6_GPIO_SIG_I2C0_SCL, 1);
    c6_gpio_route_out(sda, C6_GPIO_SIG_I2C0_SDA, 1);
    c6_gpio_route_in(C6_GPIO_SIG_I2C0_SCL, scl);
    c6_gpio_route_in(C6_GPIO_SIG_I2C0_SDA, sda);
    c6_fence();

    REG(b + 0x04u) = C6_BIT(4) | C6_BIT(1) | C6_BIT(0); /* MS_MODE | SCL/SDA_FORCE_OUT */
    REG(b + 0x54u) = C6_BIT(21);                        /* SCLK_ACTIVE */
    REG(b + 0x00u) = half;                              /* SCL_LOW_PERIOD */
    REG(b + 0x38u) = (wh << 9) | (half - wh);           /* SCL_HIGH_PERIOD */
    REG(b + 0x30u) = half / 4u;                         /* SDA_HOLD */
    REG(b + 0x34u) = half / 2u;                         /* SDA_SAMPLE */
    REG(b + 0x40u) = half / 2u;                         /* SCL_START_HOLD */
    REG(b + 0x44u) = half / 2u;                         /* SCL_RSTART_SETUP */
    REG(b + 0x48u) = half / 2u;                         /* SCL_STOP_HOLD */
    REG(b + 0x4Cu) = half / 2u;                         /* SCL_STOP_SETUP */
    REG(b + 0x50u) = C6_BIT(9) | C6_BIT(8) | (7u << 4) | 7u; /* filter */
    REG(b + 0x0Cu) = C6_BIT(5) | 16u;                   /* TIME_OUT_EN | 2^16 */
    REG(b + 0x18u) = C6_BIT(12) | C6_BIT(13);           /* reset FIFOs */
    c6_fence();
    REG(b + 0x18u) = 0u;
    REG(b + 0x24u) = 0xFFFFFFFFu;
    REG(b + 0x04u) |= C6_BIT(11);                       /* CONF_UPGATE */
    c6_fence();
    return 1;
}

/* Returns: 0=ACK, 1=NACK, 2=TIMEOUT, 3=ARB_LOST */
static int c6_i2c_probe(u32 sda, u32 scl, u32 bus_hz, u8 addr7)
{
    const u32 b = C6_I2C0_BASE;
    REG(b + 0x18u) = C6_BIT(12) | C6_BIT(13);
    c6_fence();
    REG(b + 0x18u) = 0u;
    REG(b + 0x24u) = 0xFFFFFFFFu;
    REG(b + 0x1Cu) = (u32)(addr7 << 1);
    REG(b + 0x58u) = (6u << 11);                  /* RSTART */
    REG(b + 0x5Cu) = (1u << 11) | C6_BIT(8) | 1u; /* WRITE 1B, ack_check_en */
    REG(b + 0x60u) = (2u << 11);                  /* STOP */
    REG(b + 0x04u) |= C6_BIT(11);
    c6_fence();
    REG(b + 0x04u) |= C6_BIT(5);                  /* TRANS_START */
    c6_fence();

    u32 t0 = cycles();
    u32 lim = 3000u * (u32)CPU_MHZ;
    while ((u32)(cycles() - t0) < lim) {
        u32 raw = REG(b + 0x20u);
        if (raw & C6_BIT(10)) { /* NACK */
            (void)c6_i2c_hw_init(sda, scl, bus_hz);
            return 1;
        }
        if (raw & C6_BIT(5)) { /* ARB_LOST */
            (void)c6_i2c_hw_init(sda, scl, bus_hz);
            return 3;
        }
        if (raw & (C6_BIT(8) | C6_BIT(13) | C6_BIT(14))) { /* TIME_OUT / SCL_ST_TO */
            (void)c6_i2c_hw_init(sda, scl, bus_hz);
            return 2;
        }
        if (raw & (C6_BIT(7) | C6_BIT(3))) { /* TRANS_COMPLETE / END_DETECT */
            REG(b + 0x24u) = 0xFFFFFFFFu;
            return 0;
        }
    }
    (void)c6_i2c_hw_init(sda, scl, bus_hz);
    return 2;
}

/* ==================== HARDWARE SAR ADC1 & GDMA SCOPE ====================
 * Anchors: soc/apb_saradc_reg.h (0x6000E000), soc/gdma_reg.h (0x60080000, MISC=+0x64,
 * PERI_SEL=8), hal/adc_ll.h (PCR_SARADC_CLKM_CONF 0x60096084), hal/adc_types.h (type2).
 *
 * As in ESP-IDF, the ADC gets a sixteenth of the PLL's 80 MHz, and its sample timer runs at half of that. A build without
 * the PLL (CLOCK=xtal) only has the 40 MHz crystal. */
#define ADC_CLOCK    (C6_BIT(22) | (CPU_MHZ == 40 ? 0u : 1u << 20) | (15u << 12) | (1u << 6))
#define ADC_TIMER_HZ (CPU_MHZ == 40 ? EBM_ADC_TIMER_HZ / 2u : EBM_ADC_TIMER_HZ)
#define DMA_BUFFERS  8u /* one more takes what comes after the last sample */

typedef struct {
    volatile u32 status;
    u32 buffer;
    u32 next;
} c6_dma_desc_t;

static u32           g_dma_words[EBM_SCOPE_MAX + EBM_SCOPE_MAX / DMA_BUFFERS] ALIGN16;
static c6_dma_desc_t g_dma_descs[DMA_BUFFERS + 1u] ALIGN16;
static u16           g_samples[EBM_SCOPE_MAX] ALIGN16;

static void adc_set_pull(u32 pin, u32 pull_mode)
{
    c6_gpio_out_enable(pin, 0);
    int pd = (pull_mode == 1u || pull_mode == 3u) ? 1 : 0;
    int pu = (pull_mode == 2u || pull_mode == 3u) ? 1 : 0;
    c6_gpio_pad_cfg(pin, 0, pu, pd, 0u); /* Hi-Z analog input, IE=0 */
}

static void sar_periph_power_on(void)
{
    /* Enable PERIF I2C for SAR/TSENS, never touching TXRF BIT28. */
    u32 pwc = REG(C6_PMU_RF_PWC) & ~C6_PMU_XPD_TXRF_I2C_FORBIDDEN;
    REG(C6_PMU_RF_PWC) = pwc & ~C6_PMU_PERIF_I2C_RSTB;
    c6_fence();
    delay_us(2u);
    REG(C6_PMU_RF_PWC) = pwc | C6_PMU_XPD_PERIF_I2C | C6_PMU_PERIF_I2C_RSTB;
    REG(C6_PCR_SARADC_CONF) = (REG(C6_PCR_SARADC_CONF) | C6_BIT(0) | C6_BIT(2)) &
                              ~(C6_BIT(1) | C6_BIT(3));
    c6_fence();
    /* That has also reset the analog part of the ADC, so the start value has to follow each time. */
    const u32 start = c6_adc_start_value();
    (void)c6_i2c_ana_write(C6_I2C_BLK_SAR_ADC, 0u, (u8)start);
    (void)c6_i2c_ana_write_mask(C6_I2C_BLK_SAR_ADC, 1u, 3u, 0u, (u8)(start >> 8));
    (void)c6_i2c_ana_write_mask(C6_I2C_BLK_SAR_ADC, 2u, 6u, 4u, 1u); /* its reference */
}

static int sar_read_one(u32 ch, u16 *out)
{
    const u32 b = C6_APB_SARADC_BASE;
    REG(b + 0x4Cu) = C6_BIT(31); /* APB_SARADC1_DONE_INT_CLR */
    u32 cfg = C6_BIT(31) | ((ch & 0xFu) << 25) | (3u << 23); /* ADC1, ch, 12 dB atten */
    REG(b + 0x20u) = cfg;
    c6_fence();
    REG(b + 0x20u) = cfg | C6_BIT(29); /* ONETIME_START */
    c6_fence();

    u32 t0 = cycles();
    u32 lim = 2000u * (u32)CPU_MHZ;
    while (!(REG(b + 0x44u) & C6_BIT(31))) {
        if ((u32)(cycles() - t0) >= lim) {
            REG(b + 0x20u) = cfg;
            return 0;
        }
    }
    *out = (u16)(REG(b + 0x2Cu) & 0x0FFFu);
    REG(b + 0x20u) = cfg;
    REG(b + 0x4Cu) = C6_BIT(31);
    c6_fence();
    return 1;
}

static int hw_adc_burst(u32 ch, u32 n, u32 pull_mode)
{
    const u32 b = C6_APB_SARADC_BASE;
    u32 sv_pad  = REG(C6_IO_MUX_PIN(ch));
    u32 sv_ctrl = REG(b + 0x00u);

    sar_periph_power_on();
    adc_set_pull(ch, pull_mode);
    REG(C6_PCR_SARADC_CLKM_CONF) = ADC_CLOCK;
    REG(b + 0x00u) = (sv_ctrl & ~((3u << 27) | (0xFFu << 7))) | (3u << 27) | (1u << 7) | C6_BIT(6);
    REG(b + 0x0Cu) = (100u << 16) | (8u << 8) | 5u;
    c6_fence();
    delay_us(1500u);

    int ok = 1;
    u16 dummy = 0u;
    for (u32 w = 0u; w < 2u; ++w) {
        if (!sar_read_one(ch, &dummy)) { ok = 0; break; }
    }
    for (u32 i = 0u; ok && i < n; ++i) {
        if (!sar_read_one(ch, &g_samples[i])) { ok = 0; break; }
    }

    REG(b + 0x20u) = 0u;
    REG(b + 0x00u) = sv_ctrl;
    REG(C6_IO_MUX_PIN(ch)) = sv_pad;
    c6_fence();
    return ok;
}

static int hw_scope_capture(u32 ch, u32 rate_hz, u32 n, u32 stim, u32 got[SCOPE_FIELDS])
{
    const u32 adc = C6_APB_SARADC_BASE;
    const u32 dma = C6_GDMA_BASE;
    const u32 err_mask = C6_BIT(2) | C6_BIT(3) | C6_BIT(4) | C6_BIT(5) | C6_BIT(6);

    for (u32 i = 0u; i < SCOPE_FIELDS; ++i) got[i] = 0u;

    u32 sv_pad = REG(C6_IO_MUX_PIN(ch));
    sar_periph_power_on();
    REG(C6_PCR_SARADC_CONF) |= C6_BIT(1) | C6_BIT(3); /* reset it, or it counts a conversion of the capture before */
    c6_fence();
    REG(C6_PCR_SARADC_CONF) &= ~(C6_BIT(1) | C6_BIT(3));
    REG(C6_PCR_GDMA_CONF) = C6_BIT(0) | C6_BIT(1);
    c6_fence();
    REG(C6_PCR_GDMA_CONF) = C6_BIT(0);
    REG(dma + 0x64u) |= C6_BIT(3); /* GDMA_MISC_CONF_REG: GDMA_CLK_EN */

    REG(adc + 0x20u) = 0u;          /* disable ONETIME_SAMPLE */
    REG(adc + 0x04u) &= ~C6_BIT(24); /* TIMER_EN = 0 */
    REG(adc + 0x50u) &= ~C6_BIT(31); /* APB_ADC_TRANS = 0 */
    REG(C6_PCR_SARADC_CLKM_CONF) = ADC_CLOCK;
    REG(adc + 0x0Cu) = (100u << 16) | (8u << 8) | 5u;

    adc_set_pull(ch, stim ? ebm_scope_test_pull(0u) : 0u);
    c6_fence();
    delay_us(1500u);

    const u32 n_descs = DMA_BUFFERS;
    const u32 chunk_samps = n / n_descs;
    const u32 chunk_bytes = chunk_samps * 4u;
    for (u32 i = 0u; i < (n_descs + 1u) * chunk_samps; ++i) g_dma_words[i] = 0xDEADBEEFu;
    for (u32 i = 0u; i < n_descs + 1u; ++i) {
        g_dma_descs[i].buffer = (u32)(uptr)&g_dma_words[i * chunk_samps];
        g_dma_descs[i].next   = (i == n_descs) ? 0u : (u32)(uptr)&g_dma_descs[i + 1u];
        g_dma_descs[i].status = C6_BIT(31) | chunk_bytes;
    }
    c6_fence();

    REG(dma + 0x70u) = 13u; /* IN_RST | INDSCR_BURST | IN_DATA_BURST */
    REG(dma + 0x70u) = 12u;
    REG(dma + 0x74u) = C6_BIT(12); /* IN_CHECK_OWNER */
    REG(dma + 0xA0u) = 8u;         /* SOC_GDMA_TRIG_PERIPH_ADC0 = 8 (gdma_channel.h:16) */
    REG(dma + 0x0Cu) = 0x7Fu;      /* GDMA_IN_INT_CLR_CH0 */

    u32 timer_div = ADC_TIMER_HZ / rate_hz;
    if (timer_div < EBM_ADC_MIN_TICKS) timer_div = EBM_ADC_MIN_TICKS; /* only without the PLL, where a tick takes twice as long */
    got[SCOPE_TIMER_HZ] = ADC_TIMER_HZ;
    got[SCOPE_TIMER_DIV] = timer_div;
    const u32 sample_cyc = timer_div * ((u32)CPU_MHZ * 1000000u / ADC_TIMER_HZ);
    u32 patt_entry = ((ch & 0x7u) << 2) | 3u; /* unit=0, ch[2:0], atten=3 (12 dB) */
    REG(adc + 0x00u) = (1u << 30) | (3u << 27) | (0u << 15) | (1u << 7) | C6_BIT(6);
    REG(adc + 0x18u) = patt_entry << 18;
    REG(adc + 0x00u) |= C6_BIT(23);
    REG(adc + 0x00u) &= ~C6_BIT(23);
    REG(adc + 0x04u) = (timer_div << 12);
    REG(adc + 0x50u) = C6_BIT(30) | chunk_samps;
    REG(adc + 0x50u) = chunk_samps;
    c6_fence();

    REG(dma + 0x80u) = ((u32)(uptr)g_dma_descs & 0xFFFFFu) | C6_BIT(22); /* INLINK_START */
    REG(adc + 0x50u) = C6_BIT(31) | chunk_samps;                         /* APB_ADC_TRANS */
    u32 t0 = cycles();
    REG(adc + 0x04u) |= C6_BIT(24);                                      /* TIMER_EN */

    u32 done = 0u, flags = 0u, step = 0u;
    const u32 lim = n * sample_cyc + 50000u * (u32)CPU_MHZ; /* 50 ms late at most */
    while (done < n_descs) {
        u32 t = (u32)(cycles() - t0);
        flags |= REG(dma + 0x00u);
        if ((flags & err_mask) || t > lim) break;
        if (!(g_dma_descs[done].status & C6_BIT(31))) done++;
        /* The first sample is taken half a period after the start, so this is in the middle between two samples. */
        if (stim && t >= (step + 1u) * SCOPE_TEST_STEP * sample_cyc) adc_set_pull(ch, ebm_scope_test_pull(++step));
    }
    got[SCOPE_CYC] = (u32)(cycles() - t0);
    got[SCOPE_DMA_ERR] = (flags | REG(dma + 0x00u)) & err_mask; /* also from the last buffer */

    REG(adc + 0x04u) &= ~C6_BIT(24);
    delay_us(30u);
    REG(adc + 0x50u) &= ~C6_BIT(31);
    REG(adc + 0x50u) |= C6_BIT(30);
    delay_us(10u);
    REG(adc + 0x50u) &= ~C6_BIT(30);
    REG(dma + 0x80u) |= C6_BIT(21); /* INLINK_STOP */
    REG(adc + 0x00u) &= ~(3u << 27);
    REG(C6_IO_MUX_PIN(ch)) = sv_pad;
    c6_fence();

    for (u32 i = 0u; i < n_descs; ++i) {
        if ((g_dma_descs[i].status & 0xD0FFFFFFu) !=
            (C6_BIT(30) | (chunk_bytes << 12) | chunk_bytes)) {
            got[SCOPE_BAD_DESC]++;
        }
    }
    /* ESP32-C6 adc_digi_output_data_t type2 (adc_types.h:226-243): data=[11:0], ch=[16:13]. */
    for (u32 i = 0u; i < n; ++i) {
        u32 w   = g_dma_words[i];
        u32 val = w & 0x0FFFu;
        u32 rch = (w >> 13) & 0xFu;
        if (w == 0xDEADBEEFu || rch != ch) got[SCOPE_BAD_CH]++;
        else got[SCOPE_VALID]++;
        g_samples[i] = (u16)val;
    }
    return (done == n_descs && got[SCOPE_BAD_DESC] == 0u && got[SCOPE_BAD_CH] == 0u && got[SCOPE_DMA_ERR] == 0u);
}

/* ==================== RPC DISPATCHER ==================== */
__attribute__((noinline))
static void handle_line(const char *buf, u32 len)
{
    u32 ts = temperature();

    ebm_rpc_req_t req;
    int pr = ebm_rpc_parse_line(buf, len, &req);
    u32 rid = req.has_id ? req.id : 0u;
    if (pr == -1) { j_err(rid, "bad_json", 0, 0u); return; }
    if (pr == -2) { j_err(rid, "unknown_op", 0, 0u); return; }
    if (pr == -3) { j_err(rid, "bad_range", 0, 0u); return; }

    switch (req.op) {
    case EBM_OP_PING: {
        u32 vs[3] = { (u32)CPU_MHZ, c6_uptime_us(), ts };
        j_begin_ok(rid);
        j_kv_str("chip", "esp32c6", 1);
        j_kv_str("mode", HF ? "flash" : "ram", 1);
        j_u32s("mhz\0uptime_us\0tsens_raw\0", vs, 3u);
        put('}'); newline();
        break;
    }

    case EBM_OP_WHOAMI: {
        u32 vs[2] = { ts, c6_uptime_us() };
        j_begin_ok(rid);
        text(",\"who1\":");
        emit_who1_object();
        j_u32s("tsens_raw\0uptime_us\0", vs, 2u);
        put('}'); newline();
        break;
    }

    case EBM_OP_TEMP: {
        u32 vs[3] = { ts, C6_TSENS_RAW_MIN, C6_TSENS_RAW_MAX };
        j_begin_ok(rid);
        j_u32s("tsens_raw\0safe_min\0safe_max\0", vs, 3u);
        j_kv_bool("thermal_ok", 1, 1);
        j_kv_str("unit", "raw_tsens_code", 1);
        put('}'); newline();
        break;
    }

    case EBM_OP_GPIO: {
        if (!req.has_pin || !req.has_mode) { j_err(rid, "missing_arg", 0, 0u); return; }
        int want_out = (req.mode == (u32)EBM_GPIO_MODE_OUT);
        if (!c6_mcp_pin_allowed(req.pin, want_out)) {
            j_err(rid, "protected_pin", 1, req.pin);
            return;
        }
        if (req.has_val && req.val > 1u) { j_err(rid, "bad_range", 1, req.pin); return; }
        if (g_pwm_active_pin == (int)req.pin && req.mode != (u32)EBM_GPIO_MODE_IN) {
            hw_pwm_stop(g_pwm_active_pin);
        }
        const char *mname = "in";
        if (req.mode == (u32)EBM_GPIO_MODE_OUT) {
            mname = "out";
            c6_gpio_pad_cfg(req.pin, 1, 0, 0, 2u);
            c6_gpio_set_open_drain(req.pin, 0);
            c6_gpio_write(req.pin, req.val ? 1 : 0);
            c6_gpio_route_out(req.pin, C6_GPIO_SIMPLE_OUT_SIG, 1);
            c6_gpio_out_enable(req.pin, 1);
        } else if (req.mode == (u32)EBM_GPIO_MODE_PULLUP) {
            mname = "pullup";
            c6_gpio_out_enable(req.pin, 0);
            c6_gpio_pad_cfg(req.pin, 1, 1, 0, 2u);
        } else if (req.mode == (u32)EBM_GPIO_MODE_PULLDOWN) {
            mname = "pulldown";
            c6_gpio_out_enable(req.pin, 0);
            c6_gpio_pad_cfg(req.pin, 1, 0, 1, 2u);
        } else {
            c6_gpio_out_enable(req.pin, 0);
            c6_gpio_pad_cfg(req.pin, 1, 0, 0, 2u);
        }
        c6_fence();
        delay_us(20u);
        u32 rb = (u32)c6_gpio_read(req.pin);
        put('{');
        j_kv_u32("id", rid, 0);
        j_kv_bool("ok", 1, 1);
        j_kv_u32("pin", req.pin, 1);
        j_kv_str("mode", mname, 1);
        j_kv_u32("val", req.has_val ? req.val : rb, 1);
        j_kv_u32("readback", rb, 1);
        put('}'); newline();
        break;
    }

    case EBM_OP_PWM: {
        if (!req.has_pin || !req.has_freq || !req.has_duty) { j_err(rid, "missing_arg", 0, 0u); return; }
        if (!c6_mcp_pin_allowed(req.pin, 1)) { j_err(rid, "protected_pin", 1, req.pin); return; }
        ebm_pwm_plan_t pl;
        if (!ebm_mcp_calc_pwm(LEDC_SRC_HZ, req.freq_hz, req.duty_pct, &pl)) {
            j_err(rid, "bad_range", 1, req.pin);
            return;
        }
        u32 edges = 0u;
        if (req.freq_hz == 0u) hw_pwm_stop((int)req.pin);
        else edges = hw_pwm_start(req.pin, &pl);
        u32 vs[7] = { req.pin, req.freq_hz, pl.actual_hz, req.duty_pct, pl.res_bits, pl.div_q8, edges };
        j_begin_ok(rid);
        j_u32s("pin\0freq_hz\0actual_hz\0duty_pct\0res_bits\0div_q8\0edges_2ms\0", vs, 7u);
        put('}'); newline();
        break;
    }

    case EBM_OP_ADC: {
        u32 ch = req.has_ch ? req.ch : 0u;
        u32 n  = req.has_n ? req.n : 64u;
        u32 pull = req.has_pull ? req.pull : 0u;
        int apin = c6_mcp_adc_channel_pin(ch);
        if (apin < 0) { j_err(rid, "protected_pin", 0, 0u); return; }
        if (n < 1u || n > 64u) { j_err(rid, "bad_range", 0, 0u); return; }
        if (!hw_adc_burst(ch, n, pull)) { j_err(rid, "adc_timeout", 0, 0u); return; }
        ebm_rpc_stats_t st;
        (void)ebm_mcp_compute_stats(g_samples, n, &st);
        u32 vs[7] = { ch, (u32)apin, n, st.min_v, st.max_v, st.mean_x16, st.var_x16 };
        j_begin_ok(rid);
        j_u32s("ch\0pin\0n\0min\0max\0mean_x16\0var_x16\0", vs, 7u);
        text(",\"samples\":[");
        for (u32 i = 0u; i < n; ++i) {
            if (i) put(',');
            number((u32)g_samples[i]);
        }
        text("]}"); newline();
        break;
    }

    case EBM_OP_I2C_SCAN: {
        if (!req.has_sda || !req.has_scl) { j_err(rid, "missing_arg", 0, 0u); return; }
        u32 hz = req.has_hz ? req.hz : 400000u;
        if (!c6_mcp_pin_allowed(req.sda, 1)) { j_err(rid, "protected_pin", 1, req.sda); return; }
        if (!c6_mcp_pin_allowed(req.scl, 1)) { j_err(rid, "protected_pin", 1, req.scl); return; }
        if (req.sda == req.scl || hz < 10000u || hz > 400000u) {
            j_err(rid, "bad_range", 0, 0u);
            return;
        }
        u32 sv_sda = REG(C6_IO_MUX_PIN(req.sda));
        u32 sv_scl = REG(C6_IO_MUX_PIN(req.scl));
        int rec = c6_i2c_bus_recover(req.sda, req.scl);
        int init_ok = c6_i2c_hw_init(req.sda, req.scl, hz);

        u8 found[16];
        u32 found_cnt = 0u, nack_cnt = 0u, to_cnt = 0u, arb_cnt = 0u;
        if (init_ok) {
            for (u8 a = 0x08u; a <= 0x77u; ++a) {
                int r = c6_i2c_probe(req.sda, req.scl, hz, a);
                if (r == 0) {
                    if (found_cnt < 16u) found[found_cnt] = a;
                    found_cnt++;
                } else if (r == 1) nack_cnt++;
                else if (r == 2) to_cnt++;
                else arb_cnt++;
            }
        }
        c6_gpio_out_enable(req.sda, 0);
        c6_gpio_out_enable(req.scl, 0);
        REG(C6_IO_MUX_PIN(req.sda)) = sv_sda;
        REG(C6_IO_MUX_PIN(req.scl)) = sv_scl;
        c6_fence();

        if (!init_ok) { j_err(rid, "i2c_init_fail", 0, 0u); return; }
        u32 vs[9] = { req.sda, req.scl, hz, (u32)rec, 112u, found_cnt, nack_cnt, to_cnt, arb_cnt };
        j_begin_ok(rid);
        j_u32s("sda\0scl\0hz\0recovered\0probed\0found_cnt\0nack_cnt\0timeout_cnt\0arb_cnt\0", vs, 9u);
        text(",\"found\":[");
        u32 lim = (found_cnt < 16u) ? found_cnt : 16u;
        for (u32 i = 0u; i < lim; ++i) {
            if (i) put(',');
            number((u32)found[i]);
        }
        text("]}"); newline();
        break;
    }

    case EBM_OP_SCOPE: {
        u32 ch = req.has_ch ? req.ch : 0u;
        u32 rate_hz = req.has_rate ? req.rate_hz : 50000u;
        u32 n = req.has_n ? req.n : 256u;
        u32 stim = req.has_stim ? req.stim : 0u;
        int apin = c6_mcp_adc_channel_pin(ch);
        if (apin < 0) { j_err(rid, "protected_pin", 0, 0u); return; }
        if (rate_hz < 10000u || rate_hz > EBM_ADC_MAX_HZ) { j_err(rid, "bad_range", 0, 0u); return; }
        if (n < 64u || n > EBM_SCOPE_MAX || (n & (n - 1u)) != 0u) { j_err(rid, "bad_range", 0, 0u); return; }

        u32 got[SCOPE_FIELDS];
        if (!hw_scope_capture(ch, rate_hz, n, stim, got)) {
            text("{\"id\":"); number(rid);
            text(",\"ok\":false,\"err\":\"scope_fail\",\"n\":"); number(n);
            j_u32s(ebm_scope_fields, got, SCOPE_DMA_ERR + 1u);
            put('}'); newline();
            return;
        }
        ebm_rpc_stats_t st;
        (void)ebm_mcp_compute_stats(g_samples, n, &st);

        u32 vs[10] = { ch, (u32)apin, rate_hz, n, stim ? 1u : 0u, st.min_v, st.max_v, st.mean_x16, st.var_x16, ebm_mcp_ebm1_bytes(n) };
        j_begin_ok(rid);
        j_kv_bool("dma", 1, 1);
        j_u32s(ebm_scope_fields, got, SCOPE_FIELDS);
        j_u32s("ch\0pin\0rate_hz\0n\0stim\0min\0max\0mean_x16\0var_x16\0ebm1_bytes\0", vs, 10u);
        text(",\"ebm1_b64\":\"");
        ebm_mcp_send_ebm1(g_samples, n, put);
        text("\"}"); newline();
        break;
    }

    default:
        j_err(rid, "unknown_op", 0, 0u);
        break;
    }
}

int main(void)
{
    (void)safe_temp();
    c6_wait_usb_host_attach();
    send_log();
    text("WHO1 ");
    emit_who1_object();
    newline();
    text("RPC_READY\n");
    flush();

    char rx_buf[EBM_RPC_MAX_LINE + 4u];
    u32 rx_len = 0u;
    int overflow = 0;

    for (;;) {
        u8 b = 0u;
        if (!c6_serial_getc_nb(&b)) {
            ebm_compiler_barrier();
            continue;
        }
        if (b == '\r') continue;
        if (b == '\n') {
            if (overflow) {
                j_err(0u, "line_too_long", 0, 0u);
                rx_len = 0u;
                overflow = 0;
            } else if (rx_len > 0u) {
                rx_buf[rx_len] = '\0';
                handle_line(rx_buf, rx_len);
                rx_len = 0u;
            }
            continue;
        }
        if (rx_len < EBM_RPC_MAX_LINE) rx_buf[rx_len++] = (char)b;
        else overflow = 1;
    }
    return 0;
}
