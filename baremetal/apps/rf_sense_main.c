/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Motion and breathing sensing without an SDK, for CHIP=esp32, c3, s3, c5 and c6, TARGET=ram or flash.
 *
 * First it checks dsp/rf_sense.c on the chip with a computed room: nothing, a breathing person, a walk, a burst, and a control
 * whose input only flips its lowest bit. It prints the last SENSE1 line of each, the cycles it took, and whether every byte is the
 * same as on a PC. That shows that the arithmetic works on this chip, not that it can sense anything. Then comes DONE.
 *
 * After that it waits. On an ESP32-S3, ESP32-C3 or classic ESP32, G starts live sensing with the ADC, and any other byte stops it.
 * web/sense.html does that and draws the result. The pin only listens, and no radio is used: connect an RF detector or the analog
 * output of a radar module. Never put more than 3.3 V on it. The LIVE line names the pin and the range that the ADC can follow. An
 * open pin picks up mains hum and shows nothing useful. */
#if defined(C6)
#include "ebm_c6.h"
#elif defined(C5)
#include "ebm_c5.h"
#else
#include "ebm.h"
#endif
#include "rf_sense.h"
#include "ebm_telemetry.h"

/* The ranges are the ones that Espressif's data sheets give for the widest setting. */
#if defined(S3)
#define USB_BASE 0x60038000u
#define LIVE_CHANNEL 0u
#define LIVE_PIN "GPIO1, 0 to 3.1 V"
#elif defined(C3)
#define USB_BASE 0x60043000u
#define LIVE_CHANNEL 3u
#define LIVE_PIN "GPIO3, 0 to 2.5 V"
#elif defined(LX6)
#define LIVE_CHANNEL 6u
#define LIVE_PIN "GPIO34, 0.15 to 2.45 V"
#endif

static rf_sense_t sensor __attribute__((aligned(16)));

/* One byte from the PC, if there is one. */
static int received(u8 *out)
{
#if defined(C6)
    return c6_serial_getc_nb(out);
#elif defined(C5)
    return try_get(out);
#elif defined(USB_BASE)
    if (!(EBM_REG(USB_BASE + 4u) & 4u)) return 0;
    *out = (u8)EBM_REG(USB_BASE);
    return 1;
#else
    if (!(EBM_REG(0x3ff4001cu) & 0xffu)) return 0;
    *out = (u8)EBM_REG(0x3ff40000u);
    return 1;
#endif
}

static void show(const char *name, u32 value)
{
    text(name);
    put('=');
    number(value);
    newline();
}

static void show_line(const char *line)
{
    text(line);
    flush();
}

static void identify(void)
{
#if defined(C6) /* drivers/ebm_telemetry.c does not know this chip */
    const u32 rev = c6_chip_rev();
    text("WHO1 {\"schema_version\":1,\"chip\":\"esp32c6\",\"rev\":\"");
    number(rev >> 8);
    put('.');
    number(rev & 255u);
    text("\",\"flash_bytes\":");
    number(flash_bytes()); /* 0 if the flash did not say: hosts reject that */
    text(",\"psram_bytes\":0,\"capabilities\":{\"silicon_verified\":[],\"experimental\":[]},\"rx_only_bridge_compatible\":false,"
         "\"max_dma_mhz\":0,\"usb_mode\":\"Serial-JTAG\",\"firmware_id\":\"");
    text(HF ? "ebm-rf-sense-flash" : "ebm-rf-sense-ram");
    text("\",\"sdk_version\":\"none\"}");
    newline();
#else
    ebm_emit_who1(HF ? "ebm-rf-sense-flash" : "ebm-rf-sense-ram", 0u, 0);
#endif
}

static int self_check(void)
{
    static const char *const scene[RF_SENSE_CHECK_SCENES] = { "scene_quiet", "scene_still", "scene_moving", "scene_impact", "scene_control" };
    rf_sense_check_t r;
    int ok = rf_sense_check(&sensor, 1u, cycles, show_line, &r);
    for (u32 i = 0u; i < RF_SENSE_CHECK_SCENES; ++i) show(scene[i], r.passed >> i & 1u);
    show("false_breaths", r.false_breaths);
    show("state_bytes", sizeof sensor);
    show("cpu_mhz", CPU_MHZ);
    show("cycles_per_frame", r.frame_cycles);   /* 64 subcarriers, on average */
    show("cycles_longest", r.report_cycles);    /* the frame that also makes a report */
#if defined(S3)
    rf_sense_check_t plain;
    (void)rf_sense_check(&sensor, 0u, cycles, 0, &plain);
    show("plain_c_cycles_per_frame", plain.frame_cycles);
    show("plain_c_cycles_longest", plain.report_cycles);
    show("plain_c_same", plain.hash == r.hash);
    ok = ok && plain.hash == r.hash;
#endif
    line("check_hash", r.hash);
    show("same_as_pc", r.hash == RF_SENSE_CHECK_HASH);
    show("sense_ok", (u32)ok);
    return ok;
}

#if defined(LIVE_PIN)
/* ADC1 for single conversions over the widest input range, with the pin as a pure input: no pulls, no driver. The sequences are
 * those of apps/mcp_rpc_main.c. */
static void adc_open(void)
{
#if defined(LX6)
    EBM_REG(0x3ff48858u) |= EBM_BIT(27) | EBM_BIT(26);
    EBM_REG(0x3ff48478u) &= ~EBM_BIT(31);
    EBM_REG(0x3ff48480u) = (EBM_REG(0x3ff48480u) & ~EBM_BIT(23)) | EBM_BIT(29);
    EBM_REG(0x3ff48808u) = (1u << 16) | 1u;
    EBM_REG(0x3ff48810u) &= ~0x0fffu;
    EBM_REG(0x3ff4880cu) = (EBM_REG(0x3ff4880cu) & ~((3u << 18) | (3u << 16) | 0xffffu)) | (3u << 18) | (2u << 16) | 1u;
    EBM_REG(0x3ff4882cu) = EBM_REG(0x3ff4882cu) | EBM_BIT(10) | 3u;
    EBM_REG(0x3ff48800u) = (EBM_REG(0x3ff48800u) & ~(EBM_BIT(27) | (3u << 16) | 0xffu)) | EBM_BIT(28) | EBM_BIT(18) | (3u << 16) | 2u;
    EBM_REG(0x3ff48834u) |= 3u << (2u * LIVE_CHANNEL);
#else
#if defined(S3)
    const u32 pin = LIVE_CHANNEL + 1u;
#else
    const u32 pin = LIVE_CHANNEL;
#endif
    EBM_REG(0x60004028u) = EBM_BIT(pin);
    EBM_REG(0x60009004u + 4u * pin) = EBM_BIT(12);
    EBM_REG(0x60008034u) |= EBM_BIT(22);
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
#if defined(S3)
    EBM_REG(0x60008488u + 4u * LIVE_CHANNEL) = EBM_BIT(19);
    EBM_REG(0x60008904u) |= EBM_BIT(30);
    EBM_REG(0x6000883cu) |= EBM_BIT(31) | (3u << 29);
    EBM_REG(0x60008810u) &= ~EBM_BIT(31);
    EBM_REG(0x60008800u) = (EBM_REG(0x60008800u) & ~(EBM_BIT(28) | 0xffu)) | EBM_BIT(18) | 2u;
    EBM_REG(0x60008814u) |= 3u << (2u * LIVE_CHANNEL);
#else
    EBM_REG(0x600c0010u) |= EBM_BIT(28);
    EBM_REG(0x600c0018u) &= ~EBM_BIT(28);
    EBM_REG(0x6000811cu) |= 3u << 30;
    EBM_REG(0x60040054u) = (2u << 21) | EBM_BIT(20) | 15u;
    EBM_REG(0x60040000u) |= (3u << 27) | EBM_BIT(6);
    EBM_REG(0x6004000cu) = (100u << 16) | (8u << 8) | 5u;
#endif
#endif
    ebm_memw();
    delay_us(1500u);
}

/* One conversion, 0 to 4095. Negative if the converter does not answer within 2 ms. */
static i32 adc_read(void)
{
    const u32 start = cycles();
#if defined(C3)
    const u32 config = EBM_BIT(31) | (LIVE_CHANNEL << 25) | (3u << 23);
    EBM_REG(0x6004004cu) = EBM_BIT(31);
    EBM_REG(0x60040020u) = config;
    ebm_memw();
    EBM_REG(0x60040020u) = config | EBM_BIT(29);
    while (!(EBM_REG(0x60040044u) & EBM_BIT(31))) if (cycles() - start > CPU_MHZ * 2000u) return -1;
    const u32 value = EBM_REG(0x6004002cu) & 0x0fffu;
    EBM_REG(0x60040020u) = config;
    EBM_REG(0x6004004cu) = EBM_BIT(31);
#else
#if defined(S3)
    volatile u32 *const reg = &EBM_REG(0x6000880cu);
#else
    volatile u32 *const reg = &EBM_REG(0x3ff48854u);
#endif
    const u32 config = EBM_BIT(31) | (1u << LIVE_CHANNEL << 19) | EBM_BIT(18);
    *reg = config;
    ebm_memw();
    *reg = config | EBM_BIT(17);
    while (!(*reg & EBM_BIT(16))) if (cycles() - start > CPU_MHZ * 2000u) return -1;
    const u32 value = *reg & 0x0fffu;
    *reg = config;
#endif
    return (i32)value;
}

static int can_send(void)
{
#if defined(USB_BASE)
    return (EBM_REG(USB_BASE + 4u) & 2u) != 0u;
#else
    return (EBM_REG(0x3ff4001cu) >> 16 & 255u) < 96u;
#endif
}

/* 1000 conversions per second, until a byte arrives. A tick is the mean of 100 of them, which also cancels hum of 50 and 60 Hz.
 * Sending never holds up the ADC: a report is skipped while the one before is still waiting for the PC. */
static void sense_live(void)
{
    static char report[RF_SENSE_LINE_MAX];
    u32 length = 0u, sent = 0u, next = 0u;
    i32 value = 0;
    u8 stop;
    (void)rf_sense_init(&sensor, RF_SENSE_SCALAR, 1u, 1000u);
    adc_open();
    text("LIVE ADC1 on " LIVE_PIN ". Any key stops");
    newline();
    next = cycles();
    while (!received(&stop)) {
        while (sent < length && can_send()) {
            put((u8)report[sent]);
            if (++sent == length) flush();
        }
        if (cycles() - next >= 0x80000000u) continue;
        next += CPU_MHZ * 1000u;
        value = adc_read();
        if (value < 0) break;
        if (rf_sense_push_scalar(&sensor, value * RF_SENSE_STEP, 0u) && sent == length) {
            length = rf_sense_line(&sensor, "adc", report);
            sent = 0u;
        }
    }
    if (sent < length) text(report + sent);
    text(value < 0 ? "STOPPED: the ADC does not answer" : "STOPPED");
    newline();
}
#else
static void sense_live(void)
{
    text("NO LIVE INPUT: this image reads the ADC only on ESP32-S3, ESP32-C3 and classic ESP32");
    newline();
}
#endif

int main(void)
{
    u8 key;
    delay_us(30000u);
    send_log();
    line("tsens_start", temperature());
    identify();
#if defined(S3) || defined(C3)
    line("adc_start", adc_start_value());
#endif
    (void)self_check();
    line("DONE", temperature());
    /* Reading goes on for ever. Unread bytes in the USB port would leave it deaf after the next reconnect. */
    for (;;) if (received(&key) && key == 'G') sense_live();
}
