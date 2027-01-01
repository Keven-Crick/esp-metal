/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. ESP32-C6 (RV32IMAC) zero-SDK starter firmware (TARGET=ram or TARGET=flash).
 * No host input needed: disarms watchdogs, brings up 160 MHz PLL + SYSTIMER + USB-Serial/JTAG,
 * verifies Flash XIP on flash builds, runs 1 kHz TIMG0/PLIC tick, and emits periodic telemetry. */
#include "ebm_c6.h"

int main(void)
{
    line("raw", temperature());
    irq_start(1000u); /* TIMG0 T0 via INTMTX + PLIC_MX: 1 interrupt per millisecond */
    send_log();
    u32 last = 0u;
    for (;;) {
        u32 t = irq_count();
        if ((u32)(t - last) >= 1000u) {
            last = t;
            line("temperature_raw", temperature());
            line("uptime_ms", t);
            line("uptime_us", c6_uptime_us());
            line("flash_bytes", flash_bytes());
        }
    }
}
