/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Native USB-Serial/JTAG (0x500D2000, PHY0 GPIO24 D-, GPIO25 D+) console for ESP32-P4.
 * Preserves ROM-configured USB PHY, pull-ups, and 48 MHz clock permanently.
 * Anchors: components/soc/esp32p4/register/hw_ver3/soc/{usb_serial_jtag,hp_sys_clkrst,lp_clkrst}_reg.h. */
#include "ebm_p4.h"

#define USJ_CONF REG(P4_USJ_EP1_CONF) /* bit 0: hand over, 1: room, 2: input waiting */
#define USJ_IDLE ((REG(P4_USJ_IN_EP1_ST) & 3u) == 1u) /* the USB side has nothing to send */
#define USJ_SOF  (REG(P4_USJ_FRAM_NUM) & 2047u)

static u32 used, handed_over;
static u8  logbuf[3072];
static u32 pos, saving, stopped;

void serial_init(void)
{
    /* Keep USB_DEVICE APB + 48 MHz FS PHY clock enabled and release reset without disturbing PHY0. */
    REG(P4_HP_SOC_CLK_CTRL2) |= P4_BIT(29); /* REG_USB_DEVICE_APB_CLK_EN */
    REG(P4_LP_USB_CLKRST0)   |= P4_BIT(5);  /* LP_CLKRST_USB_DEVICE_48M_CLK_EN */
    REG(P4_LP_USB_CLKRST1)   &= ~P4_BIT(4); /* LP_CLKRST_RST_EN_USB_DEVICE = 0 */
    p4_fence();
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

/* Same USB-bus-reset recovery cure validated on C5 and ported to C6: if the TX FIFO looks full
 * while IN_EP1_ST reports idle for >50 us after WR_DONE, re-assert WR_DONE. */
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
    REG(P4_USJ_EP1) = b;
    if (++used == 60u) flush();
}

void flush(void)
{
    if (used) {
        hand_over();
        used = 0u;
    }
}

int p4_serial_getc_nb(u8 *out)
{
    if (USJ_CONF & 4u) { /* USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL */
        *out = (u8)REG(P4_USJ_EP1);
        return 1;
    }
    return 0;
}

void p4_wait_usb_host_attach(void)
{
    /* Allow esptool/WebSerial close handoff to settle, then probe TX and wait up to 2.5 s
     * for SERIAL_IN_EMPTY_INT_RAW (BIT3) or an incoming RX byte (EP1_CONF BIT2). */
    delay_us(120000u);
    REG(P4_USJ_INT_CLR) = 0xFFFFFFFFu;
    if (room()) {
        REG(P4_USJ_EP1) = (u32)'\n';
        hand_over();
    }
    u32 t0 = cycles();
    u32 lim = 2500000u * (u32)CPU_MHZ;
    while ((u32)(cycles() - t0) < lim) {
        if ((REG(P4_USJ_INT_RAW) & P4_BIT(3)) || (USJ_CONF & 4u)) {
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
    if ((u8)REG(P4_USJ_EP1) != expected) halt();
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
