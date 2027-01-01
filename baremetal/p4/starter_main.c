/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. ESP32-P4 (RV32IMAFC) zero-SDK starter firmware (TARGET=ram or TARGET=flash).
 * No host input needed: disarms watchdogs, brings up CPLL (360 MHz, or 40 MHz under CLOCK=xtal)
 * + SYSTIMER + USB-Serial/JTAG, verifies Flash XIP on flash builds, runs 1 kHz TIMG0/CLIC tick,
 * and emits periodic telemetry. */
#include "ebm_p4.h"

int main(void)
{
    line("raw", temperature());
    irq_start(1000u); /* TIMG0 T0 via INTMTX + CLIC: 1 interrupt per millisecond */
    send_log();
    u32 last = 0u;
    for (;;) {
        u32 t = irq_count();
        if ((u32)(t - last) >= 1000u) {
            last = t;
            line("temperature_raw", temperature());
            line("uptime_ms", t);
            line("uptime_us", p4_uptime_us());
            line("flash_bytes", flash_bytes());
        }
    }
}
