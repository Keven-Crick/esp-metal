/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* PWM on a pin of your choice, for the brightness of a light, a servo, or the speed of a motor behind a driver chip. The chip makes it by
 * itself (LEDC), so your program can do something else meanwhile. ESP32-S3, ESP32-C3 and classic ESP32. Add drivers/ebm_pwm.c.
 *
 *     ebm_pwm_start(0, 4, 1000);        channel 0 on GPIO4, 1,000 Hz
 *     ebm_pwm_duty(0, 65536 / 4);       on for a quarter of the time
 *
 *     ebm_pwm_start(1, 5, 50);          a servo on GPIO5
 *     ebm_pwm_pulse(1, 1500);           pulses of 1.5 ms: the middle
 *
 * A pin gives 3.3 V and a few milliamperes. Servos, motors and strong lights need their own supply, and motors a driver chip.
 *
 * At a reset, the chip looks at some pins to decide how to start: GPIO0, 3, 45 and 46 on the S3, GPIO2, 8 and 9 on the C3, GPIO0, 2, 5, 12 and
 * 15 on the classic ESP32. Take others if what you connect could hold one of these high or low. */
#ifndef EBM_PWM_H
#define EBM_PWM_H

#include "ebm_types.h"

#if !defined(S3) && !defined(C3) && !defined(LX6)
#error "ebm_pwm.h is for CHIP=s3, c3 and esp32. On other chips, something else is at these addresses"
#endif

#if defined(C3)
#define EBM_PWM_CHANNELS 6u
#else
#define EBM_PWM_CHANNELS 8u
#endif

/* Starts a channel, 0 to EBM_PWM_CHANNELS - 1. The pin is low until you set a duty. A channel that already runs stops first, and so does one
 * that has this pin.
 * hz: 10 to 10,000,000. Returns the real frequency, rounded to 1 Hz. It is at most 0.2% off. 0 if it is impossible:
 * - The pin cannot be an output, or it belongs to the flash, to USB or to the serial port of the PC.
 * - Four other frequencies are already in use. Channels with the same frequency share one of the four timers.
 * On boards with octal PSRAM, also leave out GPIO33 to 37 of the S3, and with PSRAM GPIO16 and 17 of the classic ESP32.
 * While the channel runs, ebm_gpio_read() from gpio_hal.h shows what the pin does. */
u32 ebm_pwm_start(u32 channel, u32 pin, u32 hz);

/* 0 is always low and 65,536 always high. The change comes with the next period, without a glitch. There are 8,192 steps up to 4,882 Hz, or
 * 9,765 Hz on the classic ESP32. Each doubling of the frequency halves them: 20,000 Hz has 1,024 or 2,048.
 * On the classic ESP32, a change keeps the channel busy for up to two periods, and the next change waits for that. At 50 Hz these are 40 ms, so
 * change a servo at most 25 times per second there, or your program waits. */
void ebm_pwm_duty(u32 channel, u32 duty);

/* The same, as the length of a pulse in microseconds. At 50 Hz the steps are 2.4 us. */
void ebm_pwm_pulse(u32 channel, u32 us);

/* The pin stays low. */
void ebm_pwm_stop(u32 channel);

#endif
