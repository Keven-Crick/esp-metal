/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Unified Zero-SDK Bare-Metal Scientific Instrument Suite.
 * Zero SDK, zero RTOS, zero libgcc, zero ROM API calls; supports TARGET=ram and TARGET=flash.
 *   - ESP32-S3: WHO1 + IRQ + CPU1 + Breakthrough 1 (40 MHz Direct-EDMA + MR8=5 handoff)
 *               + Breakthrough 2 (8-ch PIE SIMD RLE Logic Analyzer)
 *               + Breakthrough 3 (PCNT + 16 MHz SYSTIMER Frequency Counter & Jitter Meter)
 *               + Breakthrough 4 (APB_SARADC + GDMA Continuous Oscilloscope)
 *   - ESP32-C3: WHO1 + IRQ + Breakthrough 3 (16 MHz SYSTIMER + LEDC Frequency/Duty/Jitter Meter)
 *               + Breakthrough 4 (APB_SARADC + GDMA Continuous Oscilloscope) */
#include "sci_common.h"

static void who(void) {
    text("WHO1 {\"schema_version\":1,\"chip\":\"esp32");
#ifdef S3
    text("s3\",\"rev\":\"0.2");
#elif defined(C3)
    text("c3\",\"rev\":\"0.4");
#else
    text("\",\"rev\":\"unknown");
#endif
    text("\",\"flash_bytes\":"); number(flash_bytes());
    text(",\"psram_bytes\":");
#ifdef S3
    number(8388608u);
#else
    number(0u);
#endif
    text(",\"capabilities\":{\"silicon_verified\":[");
#ifdef S3
    text("\"dma_loopback\"");
#endif
    text("],\"experimental\":[]},\"rx_only_bridge_compatible\":false,\"max_dma_mhz\":");
#ifdef S3
    number(40u);
#else
    number(0u);
#endif
    text(",\"usb_mode\":\"");
    text("Serial-JTAG");
    text("\",\"firmware_id\":\"ebm-sci-"); text(HF ? "flash" : "ram");
    text("\",\"sdk_version\":\"none\"}"); newline();
}

int main(void) {
    line("tsens", temperature());
    line("READY", 1);
    int iq = irq_test();
    line("irq_ok", (u32)iq);
#ifdef S3
    int mc = multicore_test();
    line("mc_ok", (u32)mc);
    if (!mc) { send_log(); halt(); }
#endif
    command('G');
    send_log();
    who();
    line("sof16", sof_cycles());
    line("adc_start", adc_start_value());

    int all_ok = iq;
#ifdef S3
    all_ok &= edma40_run(0);
    all_ok &= la_rle_run();
#endif
    all_ok &= freq_cnt_run();
    all_ok &= sar_scope_run();

    line("SCI_ALL_OK", (u32)all_ok);
    line("DONE", temperature());
    return 0;
}
