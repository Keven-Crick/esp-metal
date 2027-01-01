/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Zero-SDK RX-only (tx_touched=0) hardware timing & passive arrival-clock
 * benchmark for CHIP=c3, s3, c5, and c6, TARGET=ram or flash.
 *
 * No Wi-Fi/PHY binary blobs, zero ROM calls, zero RF TX registers.
 * Measures open hardware timing domains directly:
 *   - SYSTIMER UNIT0 (52-bit, fixed 16 MHz = 62.5 ns/tick across C3/S3/C5/C6),
 *   - TIMG0 T0 (54-bit, 40 MHz = 25.0 ns/tick at min divider 2 from 80 MHz),
 *   - CPU cycle counter (160 MHz C3/C6; 240 MHz S3/C5),
 *   - USB-Serial/JTAG 1 kHz SOF frame index (measures local XTAL offset vs USB host),
 * and runs the deterministic 5-scene passive beacon/Observatory OLS self-check
 * bit-for-bit identically to the host PC suite.
 *
 * Evidence status: L2 (compile, disassembly, 0 ROM calls, 2x cmp=0, host ASan/UBSan;
 * not yet executed on physical silicon). */
#if defined(C6)
#include "ebm_c6.h"
#elif defined(C5)
#include "ebm_c5.h"
#else
#include "ebm.h"
#endif
#include "rx_timing.h"
#include "ebm_telemetry.h"

#if defined(S3)
#define USB_BASE 0x60038000u
#elif defined(C3)
#define USB_BASE 0x60043000u
#endif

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
    (void)out;
    return 0;
#endif
}

static void show_u32(const char *name, u32 value)
{
    text(name);
    put('=');
    number(value);
    newline();
}

static void show_i32(const char *name, i32 value)
{
    text(name);
    put('=');
    if (value < 0) {
        put('-');
        number((u32)(-(value + 1)) + 1u);
    } else {
        number((u32)value);
    }
    newline();
}

static void identify(void)
{
#if defined(C6)
    const u32 rev = c6_chip_rev();
    text("WHO1 {\"schema_version\":1,\"chip\":\"esp32c6\",\"rev\":\"");
    number(rev >> 8);
    put('.');
    number(rev & 255u);
    text("\",\"flash_bytes\":");
    number(flash_bytes());
    text(",\"psram_bytes\":0,\"capabilities\":{\"silicon_verified\":[],\"experimental\":[]},\"rx_only_bridge_compatible\":false,"
         "\"max_dma_mhz\":0,\"usb_mode\":\"Serial-JTAG\",\"firmware_id\":\"");
    text(HF ? "ebm-rx-timing-flash" : "ebm-rx-timing-ram");
    text("\",\"sdk_version\":\"none\"}");
    newline();
#else
    ebm_emit_who1(HF ? "ebm-rx-timing-flash" : "ebm-rx-timing-ram", 0u, 0);
#endif
}

static void run_hw_probe(void)
{
    ebm_domain_cal_t cal;
    ebm_sof_cal_t sof;
    int cal_ok = ebm_rx_timing_correlate_domains(100u, &cal);
    show_u32("domain_ok", (u32)cal_ok);
    show_u32("st_ticks_100ms", cal.st_ticks_delta);
    show_u32("tg0_ticks_100ms", cal.tg0_ticks_delta);
    show_u32("cpu_cyc_100ms", cal.cpu_cyc_delta);
    show_u32("cpu_per_st_x100", cal.cpu_per_st_x100);
    show_u32("tg0_per_st_x100", cal.tg0_per_st_x100);
    show_u32("tx_touched", (u32)cal.tx_touched);

    int sof_ok = ebm_rx_timing_measure_usb_sof(256u, &sof);
    show_u32("usb_sof_ok", (u32)sof_ok);
    show_u32("usb_sof_frames", sof.sof_frames);
    show_u32("usb_sof_st_meas", (u32)sof.st_ticks_measured);
    show_i32("usb_sof_ppm_m", sof.ppm_x1000);
    show_u32("usb_sof_min_st", sof.min_frame_st);
    show_u32("usb_sof_max_st", sof.max_frame_st);
    flush();
}

int main(void)
{
    u8 key;
    delay_us(30000u);
    send_log();
    line("tsens_start", temperature());
    identify();

    int hw_ok = ebm_rx_timing_hw_init();
    show_u32("hw_init", (u32)hw_ok);
    show_u32("cpu_mhz", (u32)CPU_MHZ);
    if (hw_ok) run_hw_probe();

    ebm_rx_timing_check_t chk;
    int chk_ok = ebm_rx_timing_self_check(&chk);
    show_u32("check_mask", chk.passed_mask);
    show_i32("scene0_ppm_m", chk.scene0_ppm_x1000);
    show_u32("scene0_tsf_mad", chk.scene0_tsf_mad_us);
    show_u32("scene0_bi_mad", chk.scene0_bi_mad_us);
    show_i32("scene1_ppm_m", chk.scene1_ppm_x1000);
    show_u32("scene2_resets", chk.scene2_resets);
    show_i32("scene3_rel_ppm_m", chk.scene3_rel_ppm_x1000);
    show_u32("scene3_resid_mad_ns", chk.scene3_resid_mad_ns);
    line("check_hash", chk.hash);
    show_u32("same_as_pc", (u32)(chk.hash == EBM_RX_TIMING_CHECK_HASH));
    show_u32("tx_touched", (u32)chk.tx_touched);
    show_u32("timing_ok", (u32)(hw_ok && chk_ok && chk.hash == EBM_RX_TIMING_CHECK_HASH));
    line("DONE", temperature());
    flush();

    for (;;) {
        if (received(&key) && key == 'G') {
            if (hw_ok) run_hw_probe();
            line("DONE", temperature());
            flush();
        }
    }
}
