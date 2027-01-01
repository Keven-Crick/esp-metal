/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* A second serial port, for a GPS receiver, MIDI or another board. ESP32-S3, ESP32-C3 and classic ESP32. Add drivers/ebm_uart.c.
 *
 *     ebm_uart_init(4, 5, 9600);                          sends on GPIO4, receives on GPIO5, 9,600 baud
 *     ebm_uart_write((const u8 *)"hello\n", 6);
 *     u8 in[32];
 *     const u32 n = ebm_uart_read(in, sizeof in);         what has come in so far, or 0
 *
 * It takes UART1. The serial port of the PC is another one and goes on. 8 data bits, no parity, 1 stop bit. */
#ifndef EBM_UART_H
#define EBM_UART_H

#include "ebm_types.h"

#if !defined(S3) && !defined(C3) && !defined(LX6)
#error "ebm_uart.h is for CHIP=s3, c3 and esp32. On other chips, something else is at these addresses"
#endif

/* baud: 300 to 5,000,000, and to 2,500,000 with CLOCK=xtal. Returns the real rate, at most 0.2% off. Give -1 for a direction that you do not need.
 * The receiving pin has a weak pull-up, but on the classic ESP32 only GPIO5, 16 to 19 and 21 to 23. With the same pin for both, you receive what
 * you send: a test without wires. If the port runs already, it starts again, and bytes that were not sent or fetched yet are dropped.
 * Returns 0 and changes nothing if that is impossible, or if a pin belongs to the flash, to USB or to the serial port of the PC. GPIO34 to 39 of
 * the classic ESP32 can only receive. On boards with octal PSRAM, leave out GPIO33 to 37 of the S3, and with PSRAM GPIO16 and 17 of the classic
 * ESP32. Which pins matter at a reset is in ebm_pwm.h. */
u32 ebm_uart_init(int tx_pin, int rx_pin, u32 baud);

/* Sends len bytes, and returns len, or 0 without ebm_uart_init(). The chip keeps 120 bytes and sends them by itself. If there are more, your
 * program waits. */
u32 ebm_uart_write(const u8 *buf, u32 len);

/* Waits until the last byte has left completely. */
void ebm_uart_flush(void);

/* How many bytes have come in. The chip keeps 128, and at 115,200 baud they are there after 11 ms. If one more comes before your program fetches
 * them, all of them are lost, because the chip writes over them. If your program is not back in time, let ebm_timer_irq_start() fetch them
 * (ebm_irq.h). */
u32 ebm_uart_avail(void);

/* Takes up to max_len of them, without waiting. Returns how many. Call it either from your program or from an interrupt, not from both. */
u32 ebm_uart_read(u8 *buf, u32 max_len);

/* How often bytes were lost that way since ebm_uart_init(). It is up to date after ebm_uart_avail() or ebm_uart_read(). */
u32 ebm_uart_lost(void);

/* Lets go of the pins at once. Call ebm_uart_flush() first if something is still being sent. */
void ebm_uart_deinit(void);

#endif
