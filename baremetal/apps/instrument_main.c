/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "ebm.h"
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
    number(8388608);
#else
    number(0);
#endif
    text(",\"capabilities\":{\"silicon_verified\":[],\"experimental\":[");
#ifdef S3
    text("\"dma_loopback\"");
#endif
    text("]},\"rx_only_bridge_compatible\":false,\"max_dma_mhz\":0,\"usb_mode\":\"");
#ifdef LX6
    text("UART");
#else
    text("Serial-JTAG");
#endif
    text("\",\"firmware_id\":\"ebm-"); text(HF?"flash":"ram");
    text("\",\"sdk_version\":\"none\"}"); newline();
}
int main(void) {
    line("tsens",temperature());
#ifndef LX6
    line("READY",1);
#endif
    line("irq_ok",irq_test());
#ifndef C3
    int mc=multicore_test(); line("mc_ok",mc);
    if (!mc) { send_log(); halt(); }
#endif
    command('G');
    send_log(); who();
    line("sof16",sof_cycles());
#ifdef S3
#if HF
    int ps=psram_test(); line("ps_ok",ps);
    if (!ps) halt();
#endif
    capture();
#else
    static u8 payload[2048];
    for (u32 i=0;i<sizeof payload;i++) payload[i]=(u8)(i^(i>>4));
    line("DATA",sizeof payload);
    frames(payload,sizeof payload,1);
#endif
    line("DONE",temperature());
    return 0;
}
