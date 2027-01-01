/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "usb_packets.h"

#if defined(EBM_HOST)
/* The test plays the port and the clock. */
void ebm_host_port(u32 offset, u32 value);
u32 ebm_host_ready(void);
u32 cycles(void);
#define PORT_WRITE(o, v) ebm_host_port(o, v)
#define PORT_READY() ebm_host_ready()
#else
#define PORT_WRITE(o, v) (EBM_REG(0x60038000u + (o)) = (v))
#define PORT_READY() (EBM_REG(0x60038004u) & 2u)
#endif

static u32 loaded; /* bytes of the open packet */

int ebm_usb_drain(void)
{
    u32 t0 = cycles();
    while (!PORT_READY()) if (cycles() - t0 > EBM_USB_PATIENCE_S * 1000000u * CPU_MHZ) return 0;
    return 1;
}

int ebm_usb_write(const u8 *p, u32 n, int end)
{
    while (n) {
        if (!loaded && !ebm_usb_drain()) return 0;
        u32 k = EBM_USB_PACKET - loaded;
        if (k > n) k = n;
        loaded += k;
        n -= k;
        for (; k; --k) PORT_WRITE(0u, *p++);
        if (loaded == EBM_USB_PACKET || (end && !n)) {
            PORT_WRITE(4u, 1u);
            loaded = 0u;
        }
    }
    return 1;
}
