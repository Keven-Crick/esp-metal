/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Your program. Below it there is no SDK and no operating system, only the start-up code in baremetal/core, which calls
 * main(). What you can call is listed in ebm.h. This file is the same for all five chips. */
#include "ebm.h"

int main(void)
{
    send_log(); /* prints what the start-up code found. Nothing appears before this call */
    text("Hello! My flash has ");
    number(flash_bytes() >> 20);
    text(" MB.");
    newline();

    for (u32 n = 1;; n++) {
        delay_us(1000000);
        number(n);
        text(": the temperature sensor reads "); /* put a finger on the chip and watch */
        number(temperature());
        newline();
    }
}
