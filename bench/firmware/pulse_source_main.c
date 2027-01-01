/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. A signal with a known fault, to test an oscilloscope on another board. For the classic ESP32.
 *
 * GPIO26 goes up and down between 0 and 3.3 V: 0.5 ms high, 0.5 ms low. Every 2,000th pulse, so about every 2 seconds, stays
 * high for 1.5 ms. The clock of this board times it, and the board with the oscilloscope has a clock of its own. So if both
 * agree on the lengths, the oscilloscope's sample rate is right. */
#include "ebm.h"
#include "../../baremetal/drivers/gpio_hal.h"
#ifndef LX6
#error "for the classic ESP32: CHIP=esp32"
#endif
#define PIN   26u
#define HALF  (500u*CPU_MHZ) /* CPU cycles in 0.5 ms */
#define EVERY 2000u

int main(void) {
    send_log(); /* until this call, everything that is printed only waits in memory */
    ebm_gpio_simple_out(PIN,1); delay_us(20);
    int up=ebm_gpio_read(PIN);
    ebm_gpio_write(PIN,0); delay_us(20);
    line("pin_follows",up && !ebm_gpio_read(PIN)); /* 0: something else holds the pin */
    text("PULSES on GPIO26: 500 us high, 500 us low, every 2000th is 1500 us high\n");
    flush();
    u32 next=cycles();
    for (u32 n=1;;n++) {
        ebm_gpio_write(PIN,1);
        next+=n%EVERY ? HALF : 3u*HALF;
        while ((int)(cycles()-next)<0) {}
        ebm_gpio_write(PIN,0);
        next+=HALF;
        while ((int)(cycles()-next)<0) {}
    }
}
