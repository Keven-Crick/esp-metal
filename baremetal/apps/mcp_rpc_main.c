/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Interactive Hardware RPC Firmware for ESP32-S3, ESP32-C3, and Classic ESP32 (LX6).
 * Speaks newline-delimited JSON-RPC over native USB Serial/JTAG (S3/C3) or UART0 (LX6).
 * Zero SDK, zero RTOS, zero libgcc, zero ROM calls, zero PSRAM, zero Wi-Fi, zero RF TX. */
#include "ebm.h"
#include "adc_rate.h"
#include "ebm_types.h"
#include "gpio_hal.h"
#include "i2c_master.h"
#include "ebm_telemetry.h"
#include "mcp_rpc_core.h"

#define ALIGN16 __attribute__((aligned(16)))

#if defined(S3)
#define THIS_CHIP_ID   EBM_CHIP_S3
#define THIS_CHIP_NAME "esp32s3"
#define THIS_CHIP_REV  "0.2"
#define THIS_USB_MODE  "Serial-JTAG"
#define USB_BASE       0x60038000u
#define LEDC_BASE      0x60019000u
#define LEDC_OUT_SIG   73u
#define LEDC_SRC_HZ    40000000u
#elif defined(C3)
#define THIS_CHIP_ID   EBM_CHIP_C3
#define THIS_CHIP_NAME "esp32c3"
#define THIS_CHIP_REV  "0.4"
#define THIS_USB_MODE  "Serial-JTAG"
#define USB_BASE       0x60043000u
#define LEDC_BASE      0x60019000u
#define LEDC_OUT_SIG   45u
#define LEDC_SRC_HZ    40000000u
#else /* LX6 */
#define THIS_CHIP_ID   EBM_CHIP_ESP32
#define THIS_CHIP_NAME "esp32"
#define THIS_CHIP_REV  "unknown"
#define THIS_USB_MODE  "UART"
#define LEDC_BASE      0x3ff59000u
#define LEDC_OUT_SIG   71u
#define LEDC_SRC_HZ    80000000u
#endif

/* ==================== UPTIME MICROSECONDS ==================== */
static void uptime_init(void)
{
#if defined(S3)
    EBM_REG(0x600c0018u) |= EBM_BIT(29);
    EBM_REG(0x600c0020u) &= ~EBM_BIT(29);
    EBM_REG(0x60023000u) = (EBM_REG(0x60023000u) | EBM_BIT(31) | EBM_BIT(30)) & ~(EBM_BIT(28) | EBM_BIT(27));
#elif defined(C3)
    EBM_REG(0x600c0010u) |= EBM_BIT(29);
    EBM_REG(0x600c0018u) &= ~EBM_BIT(29);
    EBM_REG(0x60023000u) = (EBM_REG(0x60023000u) | EBM_BIT(31) | EBM_BIT(30)) & ~(EBM_BIT(28) | EBM_BIT(27));
#else
    EBM_REG(0x3ff000c0u) |= EBM_BIT(13);
    EBM_REG(0x3ff000c4u) &= ~EBM_BIT(13);
    EBM_REG(0x3ff5f000u) = EBM_BIT(30) | ((CPU_MHZ == 40 ? 40u : 80u) << 13);
    EBM_REG(0x3ff5f018u) = 0u;
    EBM_REG(0x3ff5f01cu) = 0u;
    EBM_REG(0x3ff5f020u) = 1u;
    EBM_REG(0x3ff5f000u) |= EBM_BIT(31);
#endif
    ebm_memw();
}

static u32 uptime_us_32(void)
{
#if defined(S3) || defined(C3)
    EBM_REG(0x60023004u) = EBM_BIT(30);
    while (!(EBM_REG(0x60023004u) & EBM_BIT(29))) {}
    u32 hi = EBM_REG(0x60023040u) & 0xfffffu;
    u32 lo = EBM_REG(0x60023044u);
    return (hi << 28) | (lo >> 4); /* 16 MHz / 16 = 1 MHz */
#else
    EBM_REG(0x3ff5f00cu) = 1u;
    return EBM_REG(0x3ff5f004u);
#endif
}

/* ==================== NON-BLOCKING SERIAL RX / TX ==================== */
static int serial_getc_nb(u8 *out)
{
#if defined(USB_BASE)
    if (EBM_REG(USB_BASE + 4u) & 4u) {
        *out = (u8)EBM_REG(USB_BASE);
        return 1;
    }
    return 0;
#else
    if ((EBM_REG(0x3ff4001cu) & 0xffu) != 0u) {
        *out = (u8)(EBM_REG(0x3ff40000u) & 0xffu);
        return 1;
    }
    return 0;
#endif
}

static void wait_usb_host_attach(void)
{
#if defined(USB_BASE)
    /* Allow esptool/WebSerial close handoff to settle, then push a newline probe and wait
     * up to 2.5 s for SERIAL_IN_EMPTY_INT_RAW (bit 3) or an incoming RX byte (CONF bit 2). */
    delay_us(120000u);
    EBM_REG(USB_BASE + 0x14u) = 0xffffffffu;
    if (EBM_REG(USB_BASE + 4u) & 2u) {
        EBM_REG(USB_BASE) = (u32)'\n';
        EBM_REG(USB_BASE + 4u) = 1u;
    }
    u32 t0 = cycles();
    u32 lim = 2500000u * (u32)CPU_MHZ;
    while ((u32)(cycles() - t0) < lim) {
        if ((EBM_REG(USB_BASE + 0x08u) & EBM_BIT(3)) || (EBM_REG(USB_BASE + 4u) & 4u)) {
            break;
        }
        ebm_compiler_barrier();
    }
#endif
}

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
    text("{\"schema_version\":1,\"chip\":\"" THIS_CHIP_NAME "\",\"rev\":\"" THIS_CHIP_REV
         "\",\"flash_bytes\":");
    number(flash_bytes());
    text(",\"psram_bytes\":0,\"capabilities\":{\"silicon_verified\":[],\"experimental\":[]},"
         "\"rx_only_bridge_compatible\":false,\"max_dma_mhz\":0,\"usb_mode\":\"" THIS_USB_MODE
         "\",\"firmware_id\":\"ebm-mcp-rpc-");
    text(HF ? "flash" : "ram");
    text("\",\"sdk_version\":\"none\"}");
}

/* ==================== HARDWARE LEDC PWM ==================== */
static int g_pwm_active_pin = -1;

#if defined(LX6)
/* Classic ESP32 routes pull-up (RUE) and pull-down (RDE) for RTC GPIOs through RTC_IO,
 * not IO_MUX (ESP32 TRM Section 4.10). Clear analog MUX_SEL when using digital GPIO/LEDC. */
__attribute__((noinline))
static void lx6_rtcio_pull(u32 pin, int pu, int pd)
{
    u32 reg = 0u, rue = EBM_BIT(27), rde = EBM_BIT(28), mux = EBM_BIT(19);
    switch (pin) {
    case 4u:  reg = 0x3ff48494u; break;                    /* TOUCH_PAD0 */
    case 13u: reg = 0x3ff484a4u; break;                    /* TOUCH_PAD4 */
    case 14u: reg = 0x3ff484acu; break;                    /* TOUCH_PAD6 */
    case 25u: reg = 0x3ff48484u; mux = EBM_BIT(17); break; /* PAD_DAC1 */
    case 26u: reg = 0x3ff48488u; mux = EBM_BIT(17); break; /* PAD_DAC2 */
    case 27u: reg = 0x3ff484b0u; break;                    /* TOUCH_PAD7 */
    case 32u: reg = 0x3ff4848cu; rue = EBM_BIT(22); rde = EBM_BIT(23); mux = EBM_BIT(17); break;
    case 33u: reg = 0x3ff4848cu; mux = EBM_BIT(18); break;
    default:  return;
    }
    u32 v = EBM_REG(reg) & ~(rue | rde | mux);
    if (pu) v |= rue;
    if (pd) v |= rde;
    EBM_REG(reg) = v;
    ebm_memw();
}
#endif

static void hw_pwm_stop(int pin)
{
#if defined(LX6)
    EBM_REG(LEDC_BASE + 0x00u) = EBM_BIT(31);
    EBM_REG(LEDC_BASE + 0x140u) |= EBM_BIT(23);
    EBM_REG(LEDC_BASE + 0x00u) = 0u;
#else
    EBM_REG(LEDC_BASE + 0x00u) = EBM_BIT(4);
    EBM_REG(LEDC_BASE + 0xa0u) |= EBM_BIT(25) | EBM_BIT(22);
#endif
    if (pin >= 0 && pin <= (int)EBM_GPIO_MAX) {
        ebm_gpio_out_enable((u32)pin, 0);
        ebm_gpio_route_out((u32)pin, EBM_GPIO_SIMPLE, 0);
    }
    g_pwm_active_pin = -1;
}

static u32 hw_pwm_start(u32 pin, const ebm_pwm_plan_t *pl)
{
#if defined(S3)
    EBM_REG(0x600c0018u) |= EBM_BIT(11);
    EBM_REG(0x600c0020u) &= ~EBM_BIT(11);
#elif defined(C3)
    EBM_REG(0x600c0010u) |= EBM_BIT(11);
    EBM_REG(0x600c0018u) &= ~EBM_BIT(11);
#else
    EBM_REG(0x3ff000c0u) |= EBM_BIT(11);
    EBM_REG(0x3ff000c4u) &= ~EBM_BIT(11);
#endif
    ebm_memw();

    if (g_pwm_active_pin >= 0 && g_pwm_active_pin != (int)pin) {
        hw_pwm_stop(g_pwm_active_pin);
    }

#if defined(LX6)
    lx6_rtcio_pull(pin, 0, 0);
#endif
    ebm_gpio_pad_cfg(pin, 1, 0, 2u); /* input_en=1 for live hardware readback */
    ebm_gpio_set_open_drain(pin, 0);
    ebm_gpio_route_out(pin, LEDC_OUT_SIG, 1);
    ebm_gpio_out_enable(pin, 1);

#if defined(LX6)
    EBM_REG(LEDC_BASE + 0x00u) = EBM_BIT(31); /* LEDC_CLK_EN before writing LEDC regs */
    EBM_REG(LEDC_BASE + 0x190u) = EBM_BIT(0); /* APB 80 MHz */
    /* TICK_SEL_HSTIMER0=BIT(25) selects APB 80 MHz (0 selects 1 MHz REF_TICK). */
    u32 tcfg = EBM_BIT(25) | (pl->div_q8 << 5) | pl->res_bits;
    EBM_REG(LEDC_BASE + 0x140u) = tcfg | EBM_BIT(24);
    ebm_memw();
    delay_us(2);
    EBM_REG(LEDC_BASE + 0x140u) = tcfg;
    EBM_REG(LEDC_BASE + 0x04u) = 0u;
    EBM_REG(LEDC_BASE + 0x08u) = pl->duty_counts << 4;
    EBM_REG(LEDC_BASE + 0x0cu) = EBM_BIT(31) | EBM_BIT(30) | EBM_BIT(20) | EBM_BIT(10);
    EBM_REG(LEDC_BASE + 0x00u) = EBM_BIT(31) | EBM_BIT(2); /* LEDC_CLK_EN | SIG_OUT_EN */
#else
    EBM_REG(LEDC_BASE + 0xd0u) = EBM_BIT(31) | 3u; /* CLK_EN | XTAL 40 MHz */
    ebm_memw();
    delay_us(5);
    EBM_REG(LEDC_BASE + 0xa0u) = EBM_BIT(23) | (pl->div_q8 << 4) | pl->res_bits;
    delay_us(2);
    EBM_REG(LEDC_BASE + 0xa0u) = EBM_BIT(25) | (pl->div_q8 << 4) | pl->res_bits;
    delay_us(2);
    EBM_REG(LEDC_BASE + 0x04u) = 0u;
    EBM_REG(LEDC_BASE + 0x08u) = pl->duty_counts << 4;
    EBM_REG(LEDC_BASE + 0x0cu) = EBM_BIT(31) | EBM_BIT(30) | EBM_BIT(20) | EBM_BIT(10);
    EBM_REG(LEDC_BASE + 0x00u) = EBM_BIT(4) | EBM_BIT(2);
#endif
    ebm_memw();
    delay_us(50);
    g_pwm_active_pin = (int)pin;

    /* Count rising edges on the live GPIO pad over 2 ms as hardware self-check. */
    u32 edges = 0u;
    int prev = ebm_gpio_read(pin);
    u32 t0 = cycles();
    u32 span = 2000u * (u32)CPU_MHZ;
    while ((u32)(cycles() - t0) < span) {
        int cur = ebm_gpio_read(pin);
        if (cur && !prev) edges++;
        prev = cur;
    }
    return edges;
}

/* ==================== HARDWARE SAR ADC & DMA SCOPE ==================== */
#if defined(S3) || defined(C3)
#define DMA_BUFFERS 8u /* one more takes what comes after the last sample */
/* The ADC gets a sixteenth of the APB clock, and its sample timer runs at half of that. */
#define ADC_TIMER_HZ (CPU_MHZ == 40 ? EBM_ADC_TIMER_HZ / 2u : EBM_ADC_TIMER_HZ)
typedef struct {
    volatile u32 status;
    u32 buffer;
    u32 next;
} rpc_dma_desc_t;

static u32 g_dma_words[EBM_SCOPE_MAX + EBM_SCOPE_MAX / DMA_BUFFERS] ALIGN16;
static rpc_dma_desc_t g_dma_descs[DMA_BUFFERS + 1u] ALIGN16;
#endif
static u16 g_samples[EBM_SCOPE_MAX] ALIGN16;

#if defined(S3) || defined(C3)
__attribute__((noinline))
static void adc_set_pull(u32 ch, u32 pull_mode)
{
#if defined(S3)
    u32 pin = ch + 1u;
    EBM_REG(0x60004028u) = EBM_BIT(pin);
    EBM_REG(0x60009004u + 4u * pin) = EBM_BIT(12);
    u32 v = EBM_BIT(19); /* RTC_IO analog MUX_SEL */
    if (pull_mode == 1u) v |= EBM_BIT(28);      /* weak pull-down */
    else if (pull_mode == 2u) v |= EBM_BIT(27); /* weak pull-up */
    else if (pull_mode == 3u) v |= EBM_BIT(27) | EBM_BIT(28);
    EBM_REG(0x60008488u + 4u * ch) = v;
#elif defined(C3)
    u32 pin = ch;
    EBM_REG(0x60004028u) = EBM_BIT(pin);
    u32 v = EBM_BIT(12); /* GPIO func, IE=0 */
    if (pull_mode == 1u) v |= EBM_BIT(7);       /* FUN_PD */
    else if (pull_mode == 2u) v |= EBM_BIT(8);  /* FUN_PU */
    else if (pull_mode == 3u) v |= EBM_BIT(7) | EBM_BIT(8);
    EBM_REG(0x60009004u + 4u * pin) = v;
#endif
}
#endif

static int sar_read_one(u32 ch, u16 *out)
{
    u32 t0 = cycles();
    u32 lim = 2000u * (u32)CPU_MHZ;
#if defined(S3)
    u32 base = EBM_BIT(31) | ((1u << ch) << 19) | EBM_BIT(18);
    EBM_REG(0x6000880cu) = base;
    ebm_memw();
    EBM_REG(0x6000880cu) = base | EBM_BIT(17);
    while (!(EBM_REG(0x6000880cu) & EBM_BIT(16))) {
        if ((u32)(cycles() - t0) >= lim) return 0;
    }
    *out = (u16)(EBM_REG(0x6000880cu) & 0x0fffu);
    EBM_REG(0x6000880cu) = base;
    return 1;
#elif defined(C3)
    EBM_REG(0x6004004cu) = EBM_BIT(31);
    u32 cfg = EBM_BIT(31) | ((ch & 0xfu) << 25) | (3u << 23);
    EBM_REG(0x60040020u) = cfg;
    ebm_memw();
    EBM_REG(0x60040020u) = cfg | EBM_BIT(29);
    while (!(EBM_REG(0x60040044u) & EBM_BIT(31))) {
        if ((u32)(cycles() - t0) >= lim) return 0;
    }
    *out = (u16)(EBM_REG(0x6004002cu) & 0x0fffu);
    EBM_REG(0x60040020u) = cfg;
    EBM_REG(0x6004004cu) = EBM_BIT(31);
    return 1;
#else
    u32 base = EBM_BIT(31) | ((1u << ch) << 19) | EBM_BIT(18);
    EBM_REG(0x3ff48854u) = base;
    ebm_memw();
    EBM_REG(0x3ff48854u) = base | EBM_BIT(17);
    while (!(EBM_REG(0x3ff48854u) & EBM_BIT(16))) {
        if ((u32)(cycles() - t0) >= lim) return 0;
    }
    *out = (u16)(EBM_REG(0x3ff48854u) & 0x0fffu);
    return 1;
#endif
}

#if defined(LX6)
typedef struct {
    u32 read, wait1, wait2, mctrl, force, att, tc1, hall, spad, apad, xtal;
} lx6_sar_save_t;

__attribute__((noinline))
static void lx6_adc_set_pull(u32 ch, u32 pull_mode)
{
    if (ch == 0u) {
        EBM_REG(0x3ff4847cu) = (EBM_REG(0x3ff4847cu) & ~EBM_BIT(19)) | EBM_BIT(27);
    } else if (ch == 3u) {
        EBM_REG(0x3ff4847cu) = (EBM_REG(0x3ff4847cu) & ~EBM_BIT(4)) | EBM_BIT(24);
    } else if (ch == 4u) {
        u32 v = (EBM_REG(0x3ff4848cu) & ~(EBM_BIT(19) | EBM_BIT(5) | EBM_BIT(22) | EBM_BIT(23))) | EBM_BIT(17);
        if (pull_mode == 1u) v |= EBM_BIT(23);      /* X32P_RDE (pull-down) */
        else if (pull_mode == 2u) v |= EBM_BIT(22); /* X32P_RUE (pull-up) */
        else if (pull_mode == 3u) v |= EBM_BIT(22) | EBM_BIT(23);
        EBM_REG(0x3ff4848cu) = v;
    } else if (ch == 5u) {
        u32 v = (EBM_REG(0x3ff4848cu) & ~(EBM_BIT(19) | EBM_BIT(11) | EBM_BIT(27) | EBM_BIT(28))) | EBM_BIT(18);
        if (pull_mode == 1u) v |= EBM_BIT(28);      /* X32N_RDE (pull-down) */
        else if (pull_mode == 2u) v |= EBM_BIT(27); /* X32N_RUE (pull-up) */
        else if (pull_mode == 3u) v |= EBM_BIT(27) | EBM_BIT(28);
        EBM_REG(0x3ff4848cu) = v;
    } else if (ch == 6u) {
        EBM_REG(0x3ff48480u) = (EBM_REG(0x3ff48480u) & ~EBM_BIT(23)) | EBM_BIT(29);
    } else if (ch == 7u) {
        EBM_REG(0x3ff48480u) = (EBM_REG(0x3ff48480u) & ~EBM_BIT(18)) | EBM_BIT(28);
    }
    ebm_memw();
}

__attribute__((noinline))
static void lx6_sar_begin(u32 ch, u32 pull_mode, lx6_sar_save_t *sv)
{
    sv->read  = EBM_REG(0x3ff48800u);
    sv->wait1 = EBM_REG(0x3ff48808u);
    sv->wait2 = EBM_REG(0x3ff4880cu);
    sv->mctrl = EBM_REG(0x3ff48810u);
    sv->force = EBM_REG(0x3ff4882cu);
    sv->att   = EBM_REG(0x3ff48834u);
    sv->tc1   = EBM_REG(0x3ff48858u);
    sv->hall  = EBM_REG(0x3ff48478u);
    sv->spad  = EBM_REG(0x3ff4847cu);
    sv->apad  = EBM_REG(0x3ff48480u);
    sv->xtal  = EBM_REG(0x3ff4848cu);
    /* Disable Hall sensor & LNA amp, route RTC analog mux + pull, power up SAR1 (12-bit, 11 dB). */
    EBM_REG(0x3ff48858u) = sv->tc1 | EBM_BIT(27) | EBM_BIT(26);
    EBM_REG(0x3ff48478u) = sv->hall & ~EBM_BIT(31);
    lx6_adc_set_pull(ch, pull_mode);
    EBM_REG(0x3ff48808u) = (1u << 16) | 1u;
    EBM_REG(0x3ff48810u) = sv->mctrl & ~0x0fffu;
    EBM_REG(0x3ff4880cu) = (sv->wait2 & ~((3u << 18) | (3u << 16) | 0xffffu)) |
                           (3u << 18) | (2u << 16) | 1u;
    EBM_REG(0x3ff4882cu) = (sv->force & ~3u) | EBM_BIT(10) | 3u;
    EBM_REG(0x3ff48800u) = (sv->read & ~(EBM_BIT(27) | (3u << 16) | 0xffu)) |
                           EBM_BIT(28) | EBM_BIT(18) | (3u << 16) | 2u;
    EBM_REG(0x3ff48834u) = (sv->att & ~(3u << (2u * ch))) | (3u << (2u * ch));
    ebm_memw();
    delay_us(1500);
}

__attribute__((noinline))
static void lx6_sar_end(const lx6_sar_save_t *sv)
{
    EBM_REG(0x3ff48834u) = sv->att;
    EBM_REG(0x3ff48800u) = sv->read;
    EBM_REG(0x3ff4882cu) = sv->force;
    EBM_REG(0x3ff4880cu) = sv->wait2;
    EBM_REG(0x3ff48810u) = sv->mctrl;
    EBM_REG(0x3ff48808u) = sv->wait1;
    EBM_REG(0x3ff4848cu) = sv->xtal;
    EBM_REG(0x3ff48480u) = sv->apad;
    EBM_REG(0x3ff4847cu) = sv->spad;
    EBM_REG(0x3ff48478u) = sv->hall;
    EBM_REG(0x3ff48858u) = sv->tc1;
    ebm_memw();
}
#endif

static int hw_adc_burst(u32 ch, u32 n, u32 pull_mode)
{
#if defined(S3)
    u32 pin = ch + 1u;
    u32 sv_pad = EBM_REG(0x60009004u + 4u * pin);
    u32 sv_rtc = EBM_REG(0x60008488u + 4u * ch);
    u32 sv_pwr = EBM_REG(0x6000883cu);
    u32 sv_att = EBM_REG(0x60008814u);
    adc_set_pull(ch, pull_mode);
    EBM_REG(0x60008034u) |= EBM_BIT(22);
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x60008904u) |= EBM_BIT(30);
    EBM_REG(0x6000883cu) = (sv_pwr & ~(3u << 29)) | EBM_BIT(31) | (3u << 29);
    EBM_REG(0x60008810u) &= ~EBM_BIT(31);
    /* S3 SAR1 is non-inverted natively: clear BIT(28) (SENS_SAR1_DATA_INV=0). */
    EBM_REG(0x60008800u) = (EBM_REG(0x60008800u) & ~(EBM_BIT(28) | 0xffu)) | EBM_BIT(18) | 2u;
    EBM_REG(0x60008814u) = (sv_att & ~(3u << (2u * ch))) | (3u << (2u * ch));
    ebm_memw();
    delay_us(1500);
#elif defined(C3)
    u32 pin = ch;
    u32 sv_pad = EBM_REG(0x60009004u + 4u * pin);
    u32 sv_sens = EBM_REG(0x6000811cu);
    u32 sv_ctrl = EBM_REG(0x60040000u);
    adc_set_pull(ch, pull_mode);
    EBM_REG(0x600c0010u) |= EBM_BIT(28);
    EBM_REG(0x600c0018u) &= ~EBM_BIT(28);
    EBM_REG(0x60008034u) |= EBM_BIT(22);
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x6000811cu) = (sv_sens & ~(3u << 30)) | (3u << 30);
    EBM_REG(0x60040054u) = (2u << 21) | EBM_BIT(20) | 15u;
    EBM_REG(0x60040000u) = (sv_ctrl & ~(3u << 27)) | (3u << 27) | EBM_BIT(6);
    EBM_REG(0x6004000cu) = (100u << 16) | (8u << 8) | 5u;
    ebm_memw();
    delay_us(1500);
#else
    lx6_sar_save_t sv;
    lx6_sar_begin(ch, pull_mode, &sv);
#endif
    int ok = 1;
    u16 dummy = 0u;
    for (u32 w = 0u; w < 2u; ++w) {
        if (!sar_read_one(ch, &dummy)) { ok = 0; break; }
    }
    for (u32 i = 0u; ok && i < n; ++i) {
        if (!sar_read_one(ch, &g_samples[i])) { ok = 0; break; }
    }
#if defined(S3)
    EBM_REG(0x60008814u) = sv_att;
    EBM_REG(0x6000883cu) = sv_pwr;
    EBM_REG(0x60008488u + 4u * ch) = sv_rtc;
    EBM_REG(0x60009004u + 4u * pin) = sv_pad;
#elif defined(C3)
    EBM_REG(0x60040020u) = 0u; /* release SARADC1_ONETIME_SAMPLE so continuous DMA works */
    EBM_REG(0x60040000u) = sv_ctrl;
    EBM_REG(0x6000811cu) = sv_sens;
    EBM_REG(0x60009004u + 4u * pin) = sv_pad;
#else
    lx6_sar_end(&sv);
#endif
    ebm_memw();
    return ok;
}

static int hw_scope_capture(u32 ch, u32 rate_hz, u32 n, u32 stim, u32 got[SCOPE_FIELDS])
{
    for (u32 i = 0u; i < SCOPE_FIELDS; ++i) got[i] = 0u;

#if defined(S3) || defined(C3)
#define ADC_R(x) EBM_REG(0x60040000u + (x))
#define DMA_R(x) EBM_REG(0x6003f000u + (x))
#if defined(S3)
#define S_ADC_DMA_CONF  ADC_R(0x6cu)
#define S_ADC_CLKM_CONF ADC_R(0x70u)
#define S_DMA_CONF0     DMA_R(0x00u)
#define S_DMA_CONF1     DMA_R(0x04u)
#define S_DMA_INT_RAW   DMA_R(0x08u)
#define S_DMA_INT_CLR   DMA_R(0x14u)
#define S_DMA_LINK      DMA_R(0x20u)
#define S_DMA_PERI      DMA_R(0x48u)
#define S_DMA_MISC      DMA_R(0x3c8u)
#define S_DMA_MISC_CLK  EBM_BIT(4)
#define S_DMA_ERR_MASK  0x3dcu
#define S_CH_MASK       0xfu
#define S_UNIT_SHIFT    17u
    u32 pin = ch + 1u;
    u32 sv_pad = EBM_REG(0x60009004u + 4u * pin);
    u32 sv_rtc = EBM_REG(0x60008488u + 4u * ch);
    EBM_REG(0x600c0018u) |= EBM_BIT(28);
    EBM_REG(0x600c001cu) |= EBM_BIT(6);
    EBM_REG(0x600c0020u) |= EBM_BIT(28); EBM_REG(0x600c0020u) &= ~EBM_BIT(28);
    EBM_REG(0x600c0024u) |= EBM_BIT(6);  EBM_REG(0x600c0024u) &= ~EBM_BIT(6);
    S_DMA_MISC |= S_DMA_MISC_CLK;
    EBM_REG(0x60008034u) |= EBM_BIT(22);
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x60008904u) |= EBM_BIT(30);
    EBM_REG(0x6000883cu) = (EBM_REG(0x6000883cu) & ~(3u << 29)) | (3u << 29);
    EBM_REG(0x60008810u) |= EBM_BIT(31);
    EBM_REG(0x6000880cu) |= EBM_BIT(31) | EBM_BIT(18);
#else
#define S_ADC_DMA_CONF  ADC_R(0x50u)
#define S_ADC_CLKM_CONF ADC_R(0x54u)
#define S_DMA_CONF0     DMA_R(0x70u)
#define S_DMA_CONF1     DMA_R(0x74u)
#define S_DMA_INT_RAW   DMA_R(0x00u)
#define S_DMA_INT_CLR   DMA_R(0x0cu)
#define S_DMA_LINK      DMA_R(0x80u)
#define S_DMA_PERI      DMA_R(0xa0u)
#define S_DMA_MISC      DMA_R(0x44u)
#define S_DMA_MISC_CLK  EBM_BIT(3)
#define S_DMA_ERR_MASK  0x6a4u
#define S_CH_MASK       0x7u
#define S_UNIT_SHIFT    16u
    u32 pin = ch;
    u32 sv_pad = EBM_REG(0x60009004u + 4u * pin);
    EBM_REG(0x600c0010u) |= EBM_BIT(28);
    EBM_REG(0x600c0014u) |= EBM_BIT(6);
    EBM_REG(0x600c001cu) |= EBM_BIT(6); EBM_REG(0x600c001cu) &= ~EBM_BIT(6);
    S_DMA_MISC |= S_DMA_MISC_CLK;
    EBM_REG(0x60008034u) |= EBM_BIT(22);
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x6000811cu) = (EBM_REG(0x6000811cu) & ~(3u << 30)) | (3u << 30);
#endif
#if defined(C3)
    ADC_R(0x20u) = 0u; /* ensure ONETIME_SAMPLE mode is disabled before continuous DMA */
#endif
    ADC_R(0x04u) &= ~EBM_BIT(24);
    S_ADC_DMA_CONF &= ~EBM_BIT(31);
    S_ADC_CLKM_CONF = (2u << 21) | EBM_BIT(20) | (1u << 8) | 15u; /* see ADC_TIMER_HZ */
    ADC_R(0x0cu) = (100u << 16) | (8u << 8) | 5u;

    adc_set_pull(ch, stim ? ebm_scope_test_pull(0u) : 0u);
    ebm_memw();
    delay_us(1500);

    const u32 n_descs = DMA_BUFFERS;
    const u32 chunk_samps = n / n_descs; /* 8..512 samples per descriptor */
    const u32 chunk_bytes = chunk_samps * 4u;
    for (u32 i = 0u; i < (n_descs + 1u) * chunk_samps; ++i) g_dma_words[i] = 0xdeadbeefu;
    for (u32 i = 0u; i < n_descs + 1u; ++i) {
        g_dma_descs[i].buffer = (u32)(uptr)&g_dma_words[i * chunk_samps];
        g_dma_descs[i].next   = (i == n_descs) ? 0u : (u32)(uptr)&g_dma_descs[i + 1u];
        g_dma_descs[i].status = EBM_BIT(31) | chunk_bytes;
    }
    ebm_memw();

    S_DMA_CONF0 = 13u; S_DMA_CONF0 = 12u;
    S_DMA_CONF1 = EBM_BIT(12);
    S_DMA_PERI  = 8u;
    S_DMA_INT_CLR = 0x1fffu;

    u32 timer_div = ADC_TIMER_HZ / rate_hz;
    if (timer_div < EBM_ADC_MIN_TICKS) timer_div = EBM_ADC_MIN_TICKS; /* only without the PLL, where a tick takes twice as long */
    got[SCOPE_TIMER_HZ] = ADC_TIMER_HZ;
    got[SCOPE_TIMER_DIV] = timer_div;
    const u32 sample_cyc = timer_div * ((u32)CPU_MHZ * 1000000u / ADC_TIMER_HZ);
    u32 patt_entry = ((ch & S_CH_MASK) << 2) | 3u;
    ADC_R(0x00u) = (1u << 30) | (3u << 27) | (0u << 15) | (1u << 7) | EBM_BIT(6);
    ADC_R(0x18u) = patt_entry << 18;
    ADC_R(0x00u) |= EBM_BIT(23); ADC_R(0x00u) &= ~EBM_BIT(23);
#if defined(S3)
    ADC_R(0x04u) = (timer_div << 12) | EBM_BIT(11);
#else
    ADC_R(0x04u) = (timer_div << 12);
#endif
    S_ADC_DMA_CONF = EBM_BIT(30) | chunk_samps;
#if defined(C3)
    /* The ADC counts samples to know when a DMA buffer is full. At the highest rate it takes one more after the end of a capture,
     * and no reset clears the count. Then the first buffer of the next capture would be closed one sample too early. Only a limit
     * equal to the count clears it, so go through all of them, as ESP-IDF does on this chip. */
    for (u32 i = 0u; i <= EBM_SCOPE_MAX / DMA_BUFFERS; ++i) S_ADC_DMA_CONF = i;
#endif
    S_ADC_DMA_CONF = chunk_samps;
    ebm_memw();

    S_DMA_LINK = ((u32)(uptr)g_dma_descs & 0xfffffu) | EBM_BIT(22);
    S_ADC_DMA_CONF = EBM_BIT(31) | chunk_samps;
    u32 t0 = cycles();
    ADC_R(0x04u) |= EBM_BIT(24);

    u32 done = 0u;
    u32 flags = 0u;
    u32 step = 0u;
    const u32 lim = n * sample_cyc + 50000u * (u32)CPU_MHZ; /* 50 ms late at most */
    while (done < n_descs) {
        u32 t = cycles() - t0;
        flags |= S_DMA_INT_RAW;
        if ((flags & S_DMA_ERR_MASK) || t > lim) break;
        if (!(g_dma_descs[done].status & EBM_BIT(31))) done++;
        /* The first sample is taken half a period after the start, so this is in the middle between two samples. */
        if (stim && t >= (step + 1u) * SCOPE_TEST_STEP * sample_cyc) adc_set_pull(ch, ebm_scope_test_pull(++step));
    }
    got[SCOPE_CYC] = cycles() - t0;
    got[SCOPE_DMA_ERR] = (flags | S_DMA_INT_RAW) & S_DMA_ERR_MASK; /* also from the last buffer */

    ADC_R(0x04u) &= ~EBM_BIT(24);
    delay_us(30);
    S_ADC_DMA_CONF &= ~EBM_BIT(31);
    S_ADC_DMA_CONF |= EBM_BIT(30);
    delay_us(10);
    S_ADC_DMA_CONF &= ~EBM_BIT(30);
    S_DMA_LINK |= EBM_BIT(21);
    ADC_R(0x00u) &= ~(3u << 27);
#if defined(S3)
    EBM_REG(0x6000883cu) &= ~(3u << 29);
    EBM_REG(0x60008488u + 4u * ch) = sv_rtc;
    EBM_REG(0x60009004u + 4u * pin) = sv_pad;
#else
    EBM_REG(0x6000811cu) &= ~(3u << 30);
    EBM_REG(0x60009004u + 4u * pin) = sv_pad;
#endif
    ebm_memw();

    for (u32 i = 0u; i < n_descs; ++i) {
        if ((g_dma_descs[i].status & 0xd0ffffffu) != (EBM_BIT(30) | (chunk_bytes << 12) | chunk_bytes)) {
            got[SCOPE_BAD_DESC]++;
        }
    }
    for (u32 i = 0u; i < n; ++i) {
        u32 w = g_dma_words[i];
        u32 val = w & 0x0fffu;
        u32 rch = (w >> 13) & S_CH_MASK;
        u32 unit = (w >> S_UNIT_SHIFT) & 1u;
        if (w == 0xdeadbeefu || unit != 0u || rch != ch) got[SCOPE_BAD_CH]++;
        else got[SCOPE_VALID]++;
        g_samples[i] = (u16)val;
    }
    return (done == n_descs && got[SCOPE_BAD_DESC] == 0u && got[SCOPE_BAD_CH] == 0u && got[SCOPE_DMA_ERR] == 0u);
#else
    /* Classic ESP32 LX6: CCOUNT-paced SAR ADC1 capture (no GDMA peripheral on classic ESP32). */
    lx6_sar_save_t sv;
    lx6_sar_begin(ch, stim ? ebm_scope_test_pull(0u) : 0u, &sv);
    int ok = 1;
    u16 dummy = 0u;
    for (u32 w = 0u; w < 2u; ++w) {
        if (!sar_read_one(ch, &dummy)) { ok = 0; break; }
    }
    u32 step_cyc = ((u32)CPU_MHZ * 1000000u) / rate_hz;
    u32 t0 = cycles();
    u32 next_t = t0;
    for (u32 i = 0u; ok && i < n; ++i) {
        if (stim && i % SCOPE_TEST_STEP == 0u) lx6_adc_set_pull(ch, ebm_scope_test_pull(i / SCOPE_TEST_STEP));
        while ((i32)(cycles() - next_t) < 0) {}
        if (!sar_read_one(ch, &g_samples[i])) { ok = 0; break; }
        next_t += step_cyc;
    }
    while (ok && (i32)(cycles() - next_t) < 0) {}
    got[SCOPE_CYC] = cycles() - t0;
    lx6_sar_end(&sv);
    /* The rate as measured, because this loop falls behind if the ADC takes longer than one step. */
    got[SCOPE_TIMER_HZ] = (u32)CPU_MHZ * 1000000u;
    got[SCOPE_TIMER_DIV] = (got[SCOPE_CYC] + n / 2u) / n;
    got[SCOPE_VALID] = ok ? n : 0u;
    return ok;
#endif
}

/* ==================== RPC DISPATCHER ==================== */
__attribute__((noinline))
static void handle_line(const char *buf, u32 len)
{
    /* Thermal interlock checked before EVERY hardware command (< 68 C raw code guard). */
    u32 ts = temperature();

    ebm_rpc_req_t req;
    int pr = ebm_rpc_parse_line(buf, len, &req);
    u32 rid = req.has_id ? req.id : 0u;
    if (pr == -1) { j_err(rid, "bad_json", 0, 0u); return; }
    if (pr == -2) { j_err(rid, "unknown_op", 0, 0u); return; }
    if (pr == -3) { j_err(rid, "bad_range", 0, 0u); return; }

    switch (req.op) {
    case EBM_OP_PING: {
        u32 vs[3] = { (u32)CPU_MHZ, uptime_us_32(), ts };
        j_begin_ok(rid);
        j_kv_str("chip", THIS_CHIP_NAME, 1);
        j_kv_str("mode", HF ? "flash" : "ram", 1);
        j_u32s("mhz\0uptime_us\0tsens_raw\0", vs, 3u);
        put('}'); newline();
        break;
    }

    case EBM_OP_WHOAMI: {
        u32 vs[2] = { ts, uptime_us_32() };
        j_begin_ok(rid);
        text(",\"who1\":");
        emit_who1_object();
        j_u32s("tsens_raw\0uptime_us\0", vs, 2u);
        put('}'); newline();
        break;
    }

    case EBM_OP_TEMP: {
        u32 vs[3] = { ts, TEMP_LOW, TEMP_HIGH };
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
        if (!ebm_mcp_pin_allowed(THIS_CHIP_ID, req.pin, want_out)) {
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
#if defined(LX6)
            lx6_rtcio_pull(req.pin, 0, 0);
#endif
            ebm_gpio_simple_out(req.pin, req.val ? 1 : 0);
        } else if (req.mode == (u32)EBM_GPIO_MODE_PULLUP) {
            mname = "pullup";
            ebm_gpio_out_enable(req.pin, 0);
            ebm_gpio_pad_cfg(req.pin, 1, 1, 2u);
#if defined(LX6)
            lx6_rtcio_pull(req.pin, 1, 0);
#endif
        } else if (req.mode == (u32)EBM_GPIO_MODE_PULLDOWN) {
            mname = "pulldown";
            ebm_gpio_out_enable(req.pin, 0);
            u32 addr = ebm_iomux_reg_addr(req.pin);
            if (addr) EBM_REG(addr) = EBM_IOMUX_GPIO_FN | (2u << 10) | EBM_BIT(9) | EBM_BIT(7);
#if defined(LX6)
            lx6_rtcio_pull(req.pin, 0, 1);
#endif
        } else {
            ebm_gpio_out_enable(req.pin, 0);
            ebm_gpio_pad_cfg(req.pin, 1, 0, 2u);
#if defined(LX6)
            lx6_rtcio_pull(req.pin, 0, 0);
#endif
        }
        delay_us(20);
        u32 rb = (u32)ebm_gpio_read(req.pin);
        put('{');
        j_kv_u32("id", rid, 0);
        j_kv_bool("ok", 1, 1);
        j_kv_u32("pin", req.pin, 1);
        j_kv_str("mode", mname, 1);
        j_kv_u32("val", req.has_val ? req.val : rb, 1);
        j_kv_u32("readback", rb, 1);
        put('}');
        newline();
        break;
    }

    case EBM_OP_PWM: {
        if (!req.has_pin || !req.has_freq || !req.has_duty) { j_err(rid, "missing_arg", 0, 0u); return; }
        if (!ebm_mcp_pin_allowed(THIS_CHIP_ID, req.pin, 1)) {
            j_err(rid, "protected_pin", 1, req.pin);
            return;
        }
        ebm_pwm_plan_t pl;
        if (!ebm_mcp_calc_pwm(LEDC_SRC_HZ, req.freq_hz, req.duty_pct, &pl)) {
            j_err(rid, "bad_range", 1, req.pin);
            return;
        }
        u32 edges = 0u;
        if (req.freq_hz == 0u) {
            hw_pwm_stop((int)req.pin);
        } else {
            edges = hw_pwm_start(req.pin, &pl);
        }
        u32 vs[7] = { req.pin, req.freq_hz, pl.actual_hz, req.duty_pct, pl.res_bits, pl.div_q8, edges };
        j_begin_ok(rid);
        j_u32s("pin\0freq_hz\0actual_hz\0duty_pct\0res_bits\0div_q8\0edges_2ms\0", vs, 7u);
        put('}');
        newline();
        break;
    }

    case EBM_OP_ADC: {
        u32 ch = req.has_ch ? req.ch : 0u;
        u32 n  = req.has_n ? req.n : 64u;
        u32 pull = req.has_pull ? req.pull : 0u;
        int apin = ebm_mcp_adc_channel_pin(THIS_CHIP_ID, ch);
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
        text("]}");
        newline();
        break;
    }

    case EBM_OP_I2C_SCAN: {
        if (!req.has_sda || !req.has_scl) { j_err(rid, "missing_arg", 0, 0u); return; }
        u32 hz = req.has_hz ? req.hz : 400000u;
        if (!ebm_mcp_pin_allowed(THIS_CHIP_ID, req.sda, 1)) {
            j_err(rid, "protected_pin", 1, req.sda);
            return;
        }
        if (!ebm_mcp_pin_allowed(THIS_CHIP_ID, req.scl, 1)) {
            j_err(rid, "protected_pin", 1, req.scl);
            return;
        }
        if (req.sda == req.scl || hz < 10000u || hz > 400000u) {
            j_err(rid, "bad_range", 0, 0u);
            return;
        }
        u32 sda_addr = ebm_iomux_reg_addr(req.sda);
        u32 scl_addr = ebm_iomux_reg_addr(req.scl);
        u32 sv_sda = sda_addr ? EBM_REG(sda_addr) : 0u;
        u32 sv_scl = scl_addr ? EBM_REG(scl_addr) : 0u;

        int rec = ebm_i2c_bus_recover(req.sda, req.scl);
        ebm_i2c_err_t init_e = ebm_i2c_init(req.sda, req.scl, hz);
        u8 found[16];
        u32 found_cnt = 0u, nack_cnt = 0u, to_cnt = 0u, arb_cnt = 0u;
        if (init_e == EBM_I2C_OK) {
            for (u8 a = 0x08u; a <= 0x77u; ++a) {
                ebm_i2c_err_t e = ebm_i2c_probe(a);
                if (e == EBM_I2C_OK) {
                    if (found_cnt < 16u) found[found_cnt] = a;
                    found_cnt++;
                } else if (e == EBM_I2C_ERR_NACK) nack_cnt++;
                else if (e == EBM_I2C_ERR_TIMEOUT) to_cnt++;
                else arb_cnt++;
            }
        }
        ebm_gpio_out_enable(req.sda, 0);
        ebm_gpio_out_enable(req.scl, 0);
        if (sda_addr) EBM_REG(sda_addr) = sv_sda;
        if (scl_addr) EBM_REG(scl_addr) = sv_scl;

        if (init_e != EBM_I2C_OK) { j_err(rid, "i2c_init_fail", 0, 0u); return; }
        u32 vs[9] = { req.sda, req.scl, hz, (u32)rec, 112u, found_cnt, nack_cnt, to_cnt, arb_cnt };
        j_begin_ok(rid);
        j_u32s("sda\0scl\0hz\0recovered\0probed\0found_cnt\0nack_cnt\0timeout_cnt\0arb_cnt\0", vs, 9u);
        text(",\"found\":[");
        u32 lim = (found_cnt < 16u) ? found_cnt : 16u;
        for (u32 i = 0u; i < lim; ++i) {
            if (i) put(',');
            number((u32)found[i]);
        }
        text("]}");
        newline();
        break;
    }

    case EBM_OP_SCOPE: {
        u32 ch = req.has_ch ? req.ch : 0u;
        u32 rate_hz = req.has_rate ? req.rate_hz : 50000u;
        u32 n = req.has_n ? req.n : 256u;
        u32 stim = req.has_stim ? req.stim : 0u;
        int apin = ebm_mcp_adc_channel_pin(THIS_CHIP_ID, ch);
        if (apin < 0) { j_err(rid, "protected_pin", 0, 0u); return; }
        if (rate_hz < 10000u || rate_hz > EBM_ADC_MAX_HZ) { j_err(rid, "bad_range", 0, 0u); return; }
        if (n < 64u || n > EBM_SCOPE_MAX || (n & (n - 1u)) != 0u) { j_err(rid, "bad_range", 0, 0u); return; }

        u32 got[SCOPE_FIELDS];
        if (!hw_scope_capture(ch, rate_hz, n, stim, got)) {
            text("{\"id\":"); number(rid);
            text(",\"ok\":false,\"err\":\"scope_fail\",\"n\":"); number(n);
            j_u32s(ebm_scope_fields, got, SCOPE_DMA_ERR + 1u);
            put('}');
            newline();
            return;
        }
        ebm_rpc_stats_t st;
        (void)ebm_mcp_compute_stats(g_samples, n, &st);

        u32 vs[10] = { ch, (u32)apin, rate_hz, n, stim ? 1u : 0u, st.min_v, st.max_v, st.mean_x16, st.var_x16, ebm_mcp_ebm1_bytes(n) };
        j_begin_ok(rid);
        j_kv_bool("dma", THIS_CHIP_ID != EBM_CHIP_ESP32, 1);
        j_u32s(ebm_scope_fields, got, SCOPE_FIELDS);
        j_u32s("ch\0pin\0rate_hz\0n\0stim\0min\0max\0mean_x16\0var_x16\0ebm1_bytes\0", vs, 10u);
        text(",\"ebm1_b64\":\"");
        ebm_mcp_send_ebm1(g_samples, n, put);
        text("\"}");
        newline();
        break;
    }

    default:
        j_err(rid, "unknown_op", 0, 0u);
        break;
    }
}

int main(void)
{
    uptime_init();
    (void)safe_temp();
#ifndef LX6
    line("adc_start", adc_start_value());
#endif
    wait_usb_host_attach();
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
        if (!serial_getc_nb(&b)) {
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
        if (rx_len < EBM_RPC_MAX_LINE) {
            rx_buf[rx_len++] = (char)b;
        } else {
            overflow = 1;
        }
    }
    return 0;
}
