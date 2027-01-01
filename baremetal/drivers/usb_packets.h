/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Whole packets into the ESP32-S3 USB Serial/JTAG port.
 *
 * The port holds one packet of at most 64 bytes. Once the host has taken it, the next one must be complete
 * before the host asks again. If it is not, the host may stay away for up to half a millisecond. Measured on
 * an AMD 500 series USB controller under Linux:
 *   - put() needs 21 us to load a packet and is late every time.
 *   - After a full packet the host asks again within 3.4 us, because 64 bytes do not end its transfer. Loading
 *     them takes 3.9 us, so that is late as well.
 *   - Otherwise it asks every 60 us, and after a packet of 63 bytes about 12 us of that are left. Loading the next
 *     one may take 9 us. At 10 us single packets are late, and at 12 us it is as slow as with 64 bytes. A caller
 *     that takes longer than 60 us between two writes misses a request.
 * Behind a USB hub on another PC, requests never stopped for long and the packet size made no difference. */
#ifndef EBM_USB_PACKETS_H
#define EBM_USB_PACKETS_H

#include "ebm_types.h"

#define EBM_USB_PACKET     63u
#define EBM_USB_PATIENCE_S 10u /* a busy PC can leave the port unread for several seconds */

/* Send n bytes, at least one. The last packet stays open for the next write unless end is set. Call flush()
 * before the first write if put() was used. Returns 0 if the host has not read for EBM_USB_PATIENCE_S. */
int ebm_usb_write(const u8 *p, u32 n, int end);

/* Wait until the host has taken the last packet. Returns 0 as above. */
int ebm_usb_drain(void);

#endif
