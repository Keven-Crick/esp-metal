/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* SPI for a chip that you connect: a sensor, an SD card, a converter. ESP32-S3 and ESP32-C3. Add drivers/ebm_spi.c.
 *
 *     ebm_spi_init(4, 5, 6, 7, 1000000, 0);               clock, data out, data in and chip select on GPIO4 to 7, 1 MHz, mode 0
 *     const u8 ask[4] = { 0x9f };
 *     u8 answer[4];
 *     ebm_spi_xfer(ask, answer, 4);                       sends 4 bytes and receives 4 at the same time
 *
 * It takes GPSPI2, so it cannot run together with a display (spi_display.h, qspi_display.h) or sx1262_rx.h. It uses no DMA channel: your program
 * waits until all is sent. For several chips, give -1 for the chip select and switch a pin for each of them yourself. */
#ifndef EBM_SPI_H
#define EBM_SPI_H

#include "ebm_types.h"

#if !defined(S3) && !defined(C3)
#error "ebm_spi.h is for CHIP=s3 and c3. On other chips, something else is at these addresses"
#endif

/* Returns the real clock in Hz. It is the fastest one that is not above hz: 80 MHz divided by a whole number up to 1,024, so 30 MHz give 26,666,666,
 * and the slowest is 78,125. With CLOCK=xtal it is 40 MHz divided by that number. Above 40 MHz, only sending is sure to work.
 * mode: 0 to 3, as in the data sheet of your chip. It means CPOL and CPHA, as 2 * CPOL + CPHA.
 * Give -1 for a line that you do not need, but not for the clock. The chip select is low during a transfer. The data input has a weak pull-up, so
 * if nobody answers you read 0xff. With the same pin for data out and in, you receive what you send: a test without wires.
 * Returns 0 and changes nothing if that is impossible, or if a pin belongs to the flash or to USB. On boards with octal PSRAM, also leave out
 * GPIO33 to 37 of the S3. Which pins matter at a reset is in ebm_pwm.h. */
u32 ebm_spi_init(int sck_pin, int mosi_pin, int miso_pin, int cs_pin, u32 hz, u32 mode);

/* Sends and receives len bytes, the highest bit first. Any length, and the chip select stays low for all of it. Between blocks of 64 bytes the clock
 * pauses for a few microseconds. tx NULL sends 0xff. rx NULL throws away what comes in. Both can be the same buffer. Returns 1, or 0 without
 * ebm_spi_init(). */
int ebm_spi_xfer(const u8 *tx, u8 *rx, u32 len);

/* Lets go of the pins. The chip select keeps a weak pull-up. */
void ebm_spi_deinit(void);

#endif
