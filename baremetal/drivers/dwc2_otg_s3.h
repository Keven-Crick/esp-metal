/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Full-speed USB bulk link on the ESP32-S3 OTG controller (Synopsys DWC2). Polled: no interrupts, no DMA.
 * Status: on a real XIAO ESP32-S3, 5 of 5 captures were complete and the serial port came back each time. The way back
 * by watchdog after a hang has only run with the simulated chip in tests/test_dwc2_otg_s3.c.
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
 * The Serial/JTAG port holds one packet, so every packet can be late. Here 7 packets wait in the controller (the DWC2
 * IN TxFIFO packet counter is 3 bits) and up to 8 KiB behind them. A full-speed bus carries at most 19 bulk packets of
 * 64 bytes in a millisecond, so 1,216,000 bytes per second is the limit of any driver.
 *
 * Sources: ESP32-S3 technical reference manual v1.8 for the FIFO rules, transceiver switch, resets and watchdog. It
 * leaves out the DWC2 registers, so their offsets and bits come from Espressif's register headers and SVD file. */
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
    u32 starved; /* how often the host asked while data was queued but not in the controller yet */
} ebm_otg_stats_t;
extern ebm_otg_stats_t ebm_otg_stats;

/* Snapshot of the controller registers: returned by vendor request 1 with wValue=1 (36 bytes) and saved right before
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

/* Answer the host and keep the controller supplied. Call it at least every 0.5 ms while sending. Returns 0 when it is
 * time for ebm_otg_close: the time is up, or the host vanished with data waiting. */
int ebm_otg_poll(void);

/* The first byte of the last packet from the host, once. 0 if there is none. */
u32 ebm_otg_command(void);

/* Milliseconds since ebm_otg_open. */
u32 ebm_otg_ms(void);

/* How many bytes ebm_usb_write() takes right now without waiting: 8,192 if nothing is queued. */
u32 ebm_otg_room(void);

/* Before each capture: clear the statistics and accept data. When the host resets or configures the device or clears
 * the endpoint, everything queued is dropped and sending fails until this is called again. */
void ebm_otg_begin(void);

/* Leave the bus, return the transceiver to Serial/JTAG and restart the chip in its ROM loader. Takes 0.1 s. */
void ebm_otg_close(void) __attribute__((noreturn));

#endif
