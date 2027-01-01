/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Replace this file or set MAIN=main.c. No host input needed. */
#include "ebm.h"
int main(void) {
    line("raw",temperature());
#ifndef C3
    int ping=multicore_test(); line("cpu1_ping",ping);
    if (!ping) { send_log(); halt(); }
#endif
    irq_start(1000); /* TIMG0: one interrupt per millisecond */
    send_log();
    u32 last=0;
    for (;;) {
        u32 t=irq_count();
        if (t-last>=1000) {
            last=t;
            line("temperature_raw",temperature());
            line("uptime_ms",t);
            line("flash_bytes",flash_bytes());
        }
    }
}
