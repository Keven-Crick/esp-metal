/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Native USB-Serial/JTAG (0x6000F000, GPIO12 D-, GPIO13 D+) console for ESP32-C6.
 * Preserves ROM-configured USB PHY, pull-ups, and 48 MHz clock permanently.
 * Anchor: ESP-IDF components/soc/esp32c6/register/soc/usb_serial_jtag_reg.h. */
#include "ebm_c6.h"

#define USJ_CONF REG(C6_USJ_EP1_CONF) /* bit 0: hand over, 1: room, 2: input waiting */
#define USJ_IDLE ((REG(C6_USJ_IN_EP1_ST) & 3u) == 1u) /* the USB side has nothing to send */
#define USJ_SOF  (REG(C6_USJ_FRAM_NUM) & 2047u)

static u32 used, handed_over;
static u8  logbuf[3072];
static u32 pos, saving, stopped;

void serial_init(void)
{
    /* Keep PCR_USB_DEVICE clock enabled and preserve ROM USB PHY / GPIO12-13 routing. */
    REG(C6_PCR_USB_DEVICE_CONF) = (REG(C6_PCR_USB_DEVICE_CONF) | C6_BIT(0)) & ~C6_BIT(1);
    c6_fence();
    used = 0u;
}

void save_log(void) { saving = 1u; }

void send_log(void)
{
    saving = 0u;
    for (u32 i = 0u; i < pos; ++i) put(logbuf[i]);
    pos = 0u;
    flush();
}

/* For halt(): from now on the log waits until somebody reads it. */
void last_log(void)
{
    stopped = 1u;
    send_log();
}

static void hand_over(void)
{
    USJ_CONF = 1u; /* USB_SERIAL_JTAG_WR_DONE */
    handed_over = cycles();
}

/* The PC resets the USB bus twice when a board is plugged in, for 10 to 50 ms each. On an ESP32-C5, a packet handed over
 * in that time was lost halfway: the buffer stayed full, but the USB side had nothing to send, and the PC asked in vain
 * from then on. Handing over once more brought the two back together. Normally the USB side took less than 10 us to notice.
 * The ESP32-C6 has the same status register, so it gets the same cure, but nobody has seen the fault or the cure there. */
static int room(void)
{
    if (USJ_CONF & 2u) return 1;
    if (USJ_IDLE && (u32)(cycles() - handed_over) > (u32)CPU_MHZ * 50u) hand_over();
    return 0;
}

void put(u8 b)
{
    if (saving) {
        if (pos < (u32)sizeof(logbuf)) logbuf[pos++] = b;
        return;
    }
    u32 start = cycles();
    while (!room()) {
        if (!stopped && (u32)(cycles() - start) >= (u32)CPU_MHZ * 200000u) return;
    }
    REG(C6_USJ_EP1) = b;
    if (++used == 60u) flush();
}

void flush(void)
{
    if (used) {
        hand_over();
        used = 0u;
    }
}

int c6_serial_getc_nb(u8 *out)
{
    if (USJ_CONF & 4u) { /* USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL */
        *out = (u8)REG(C6_USJ_EP1);
        return 1;
    }
    return 0;
}

void c6_wait_usb_host_attach(void)
{
    /* Allow esptool/WebSerial close handoff to settle, then probe TX and wait up to 2.5 s
     * for SERIAL_IN_EMPTY_INT_RAW (BIT3) or an incoming RX byte (EP1_CONF BIT2). */
    delay_us(120000u);
    REG(C6_USJ_INT_CLR) = 0xFFFFFFFFu;
    if (room()) {
        REG(C6_USJ_EP1) = (u32)'\n';
        hand_over();
    }
    u32 t0 = cycles();
    u32 lim = 2500000u * (u32)CPU_MHZ;
    while ((u32)(cycles() - t0) < lim) {
        if ((REG(C6_USJ_INT_RAW) & C6_BIT(3)) || (USJ_CONF & 4u)) {
            break;
        }
        __asm__ volatile("" ::: "memory");
    }
}

void command(u8 expected)
{
    u32 start = cycles();
    while (!(USJ_CONF & 4u)) {
        if ((u32)(cycles() - start) >= (u32)CPU_MHZ * 10000000u) halt();
    }
    if ((u8)REG(C6_USJ_EP1) != expected) halt();
}

u32 sof_cycles(void)
{
    u32 f = USJ_SOF;
    u32 t = cycles();
    u32 first = 0u;
    for (u32 j = 0u; j <= 16u; ++j) {
        while (USJ_SOF == f) {
            if ((u32)(cycles() - t) >= (u32)CPU_MHZ * 40000u) return 0u;
        }
        f = USJ_SOF;
        if (j == 0u) first = cycles();
    }
    return (u32)(cycles() - first);
}

void text(const char *s)
{
    while (*s) put((u8)*s++);
}

void number(u32 x)
{
    char s[12];
    int i = 0;
    do {
        s[i++] = (char)('0' + (x % 10u));
        x /= 10u;
    } while (x);
    while (i) put((u8)s[--i]);
}

void field(const char *key, u32 x)
{
    static const char hx[16] = { '0','1','2','3','4','5','6','7','8','9','a','b','c','d','e','f' };
    text(key);
    for (int i = 28; i >= 0; i -= 4) put((u8)hx[(x >> i) & 15u]);
}

void newline(void)
{
    put('\n');
    flush();
}

void line(const char *key, u32 x)
{
    text(key);
    field("=", x);
    newline();
}
