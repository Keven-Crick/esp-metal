/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Full-speed USB bulk link on the ESP32-S3 OTG controller (Synopsys DWC2). Its own DMA moves the data. Polled: no interrupts.
 * Status: on a real XIAO ESP32-S3 it sent as fast as the PC read, 1,024 KB per second, with more than 99% of the CPU time
 * left. A live source lost nothing while the PC paused for up to 200 ms: docs/USB_THROUGHPUT.md. After a hang, the
 * watchdog has reset a real chip and cleared the switch below. A hang while the port is switched over has only run with
 * the simulated chip in tests/test_dwc2_otg_s3.c.
 *
 * The chip has one USB transceiver, and ebm_otg_open takes it from USB Serial/JTAG, the port esptool uses. So the way
 * back is part of the driver:
 *   - The link lasts a limited time. When it is over, ebm_otg_poll returns 0 and nothing waits any longer.
 *   - ebm_otg_close returns the transceiver and restarts the chip in its ROM loader, where esptool finds it on the
 *     usual port. When esptool is done, or after the RESET button, the program in flash starts.
 *   - If the program hangs, the RTC watchdog resets the whole chip about 5 seconds after the time limit, including the
 *     transceiver switch, and the program in flash starts. Nothing in here postpones that watchdog.
 * Use it in RAM images only: a reset removes them.
 *
 * It implements usb_packets.h. An image that links this file instead of usb_packets.c sends its captures
 * (capture_stream.h) over this link. The time limit then takes the place of EBM_USB_PATIENCE_S.
 *
 * Data wait in a queue of 8 KiB, or in a larger one of your own. The controller fetches them from there by itself, up to
 * 126 packets of 64 bytes in one transfer, and keeps 7 of them ready. A full-speed bus carries at most 19 such packets in
 * a millisecond, so 1,216,000 bytes per second is the limit of any driver. Many PCs take fewer.
 *
 * Sources: ESP32-S3 technical reference manual v1.8 for the FIFO rules, DMA modes, transceiver switch, resets and
 * watchdog. It leaves out the DWC2 registers, so their offsets and bits come from Espressif's register headers and SVD
 * file. How endpoint 0 behaves with DMA is described in the comments of TinyUSB (MIT) and Zephyr (Apache-2.0). */
#ifndef EBM_DWC2_OTG_S3_H
#define EBM_DWC2_OTG_S3_H

#include "ebm_types.h"

/* One vendor interface: EP1 IN and EP1 OUT, bulk, 64 bytes. The serial number is the MAC address, as USB Serial/JTAG
 * writes it. 1209:0001 is the pid.codes number for private tests: get an own one before giving this to others. */
#define EBM_OTG_VID     0x1209u
#define EBM_OTG_PID     0x0001u
#define EBM_OTG_PRODUCT "ESP32-S3 OTG bulk"

/* Vendor request 1 with wValue=0 (device to host, 12 bytes) returns this. It tells a slow board from a slow host. */
typedef struct {
    u32 bytes;   /* given to the controller since ebm_otg_begin */
    u32 ms;      /* for the program to fill in */
    u32 starved; /* how many transfers came too late: the host had asked although more data was queued */
} ebm_otg_stats_t;
extern ebm_otg_stats_t ebm_otg_stats;

/* Snapshot of the controller registers: returned by vendor request 1 with wValue=1 (44 bytes) and saved right before
 * ebm_otg_close() resets the controller so a post-run RAM dump shows the final hardware state. */
typedef struct {
    u32 diepctl1;
    u32 dieptsiz1;
    u32 diepint1;
    u32 dtxfsts1;
    u32 dieptxf1;
    u32 grxfsiz;
    u32 gnptxfsiz;
    u32 gintsts;
    u32 dsts;
    u32 gahbcfg;
    u32 diepdma1;
} ebm_otg_diag_t;
extern ebm_otg_diag_t ebm_otg_diag;

/* The longest link, in seconds. A build can allow more with -DEBM_OTG_LONGEST=75u. If a program hangs, the serial port
 * is gone for that long. */
#ifndef EBM_OTG_LONGEST
#define EBM_OTG_LONGEST 60u
#endif

/* Take the transceiver and attach for 1 to EBM_OTG_LONGEST seconds. No program on the host may have the serial port open
 * by then. Returns 0 if the controller does not start. Serial/JTAG has not been touched in that case. */
int ebm_otg_open(u32 seconds);

/* Answer the host and start the next transfer. Call it in every round of your main loop. Returns 0 when it is time for
 * ebm_otg_close: the time is up, or the host vanished with data waiting. */
int ebm_otg_poll(void);

/* For how many microseconds the running transfer does not need you, or 0. After the last packet of a transfer, a host can
 * ask for the next one within 3.4 us, and stay away for up to half a millisecond if there is none. So do something else for
 * as long as this says, and then poll without a pause. A program that is late loses speed, but no data. */
u32 ebm_otg_free_us(void);

/* The first byte of the last packet from the host, once. 0 if there is none. */
u32 ebm_otg_command(void);

/* Milliseconds since ebm_otg_open. */
u32 ebm_otg_ms(void);

/* How many bytes ebm_usb_write() takes right now without waiting: 8,192 if nothing is queued. */
u32 ebm_otg_room(void);

/* Before each capture: clear the statistics and accept data. When the host resets or configures the device or clears
 * the endpoint, everything queued is dropped and sending fails until this is called again. If the last capture has been
 * sent completely, as after ebm_usb_drain(), the queue starts over at the beginning of its memory. So a source on the
 * other core has to be done with its last piece before this. */
void ebm_otg_begin(void);

/* Leave the bus, return the transceiver to Serial/JTAG and restart the chip in its ROM loader. Takes 0.1 s. */
void ebm_otg_close(void) __attribute__((noreturn));

/* ---- For a source that cannot wait ----
 *
 * A radio or an ADC goes on while the PC does something else. Let it write straight into the queue, and give the queue
 * enough memory for the longest pause: 1 KB for each millisecond at 1,000 KB per second.
 *
 *     ebm_otg_queue(memory, sizeof memory);      once, before ebm_otg_open
 *
 *     void *p = ebm_otg_claim(FRAME);            on the core of the source
 *     if (p) { fill(p); ebm_otg_commit(FRAME); }
 *     else ++dropped;                            the PC has paused for too long
 *
 * The other core calls ebm_otg_poll(). Neither waits for the other. bench/firmware/otg_stall_main.c is an example. */

/* Use this memory as the queue. It has to be internal SRAM at an address that is a multiple of 4. Its size has to be a
 * multiple of 64 and of the pieces that you claim: a piece cannot begin at the end of the memory and go on at its start.
 * So claim all of them before the first ebm_usb_write(), which can have any length. */
void ebm_otg_queue(void *memory, u32 bytes);

/* Room for the next n bytes, or NULL if there is not enough or the host has ended the capture. */
void *ebm_otg_claim(u32 n);

/* They are complete and can go. */
void ebm_otg_commit(u32 n);

#endif
