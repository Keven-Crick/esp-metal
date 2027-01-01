/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. What programs need that stream from the ESP32-C5 without a break: whole or partial USB packets, a CRC-32C from a table, and the
 * temperature as a single register read. */
#include "rf_rx.h"

#define USJ_CONF  REG(C5_USJ_EP1_CONF) /* bit 0: hand over, 1: room, 2: input waiting */
#define USJ_IDLE  ((REG(C5_USJ_IN_EP1_ST) & 3u) == 1u) /* the USB side has nothing to send */

static u32 used, handed_over;

static void hand_over(void)
{
    USJ_CONF = 1u;
    handed_over = cycles();
}

/* Hands over once more if a reset of the USB bus dropped a packet halfway, as room() in serial.c does. */
int c5_usb_can_write(void)
{
    if (USJ_CONF & 2u) return 1;
    if (USJ_IDLE && cycles() - handed_over > (u32)CPU_MHZ * 50u) hand_over();
    return 0;
}

/* Part of a packet of at most 64 bytes. Ask c5_usb_can_write() before the first part, and set end with the last one. */
void c5_usb_put_part(const u8 *data, u32 len, int end)
{
    for (u32 i = 0u; i < len; ++i) REG(C5_USJ_EP1) = data[i];
    if (end) hand_over();
}

/* Wait until the PC has taken the last packet. Returns 0 if it has not for 10 seconds. */
int c5_usb_drain(void)
{
    const u32 start = cycles();
    while (!c5_usb_can_write()) if (cycles() - start > (u32)CPU_MHZ * 10000000u) return 0;
    return 1;
}

int c5_usb_write_all(const u8 *data, u32 len, int end)
{
    if (!data) return 0;
    while (len) {
        if (!used && !c5_usb_drain()) return 0;
        u32 k = 64u - used;
        if (k > len) k = len;
        for (u32 i = 0u; i < k; ++i) REG(C5_USJ_EP1) = *data++;
        used += k;
        len -= k;
        if (used == 64u || (end && len == 0u)) {
            hand_over();
            used = 0u;
        }
    }
    return end ? c5_usb_drain() : 1;
}

u32 g_crc_tab[256];

void c5_crc32c_table_init(void)
{
    if (g_crc_tab[1]) return;
    for (u32 b = 0u; b < 256u; ++b) {
        u32 c = b;
        for (int j = 0; j < 8; ++j) {
            c = (c >> 1) ^ ((0u - (c & 1u)) & 0x82f63b78u);
        }
        g_crc_tab[b] = c;
    }
}

u32 c5_crc32c_fast(u32 c, const u8 *b, u32 n)
{
    if (!g_crc_tab[1]) c5_crc32c_table_init();
    while (n--) {
        c = g_crc_tab[(c ^ *b++) & 0xFFu] ^ (c >> 8);
    }
    return c;
}

/* While streaming, the sensor stays on after temperature(). Then a look at it is a single register read. */
void c5_tsens_power(int on)
{
    if (on) REG(C5_APB_SARADC_BASE + 0x58u) |= EBM_BIT(22);
    else    REG(C5_APB_SARADC_BASE + 0x58u) &= ~EBM_BIT(22);
    ebm_fence();
}

/* The first raw value above 65 C, or above what the sensor can read. */
u32 c5_tsens_raw_too_hot(void)
{
    u32 raw = C5_TSENS_RAW_MIN;
    while (raw <= C5_TSENS_RAW_MAX && c5_tsens_cal_c_x100(raw) <= 6500) ++raw;
    return raw;
}

void snumber(i32 x)
{
    if (x < 0) {
        put('-');
        u32 ux = (u32)(-(x + 1)) + 1u;
        number(ux);
    } else {
        number((u32)x);
    }
}

void hex2(u32 x)
{
    static const char hx[16] = { '0','1','2','3','4','5','6','7','8','9','a','b','c','d','e','f' };
    put((u8)hx[(x >> 4) & 15u]);
    put((u8)hx[x & 15u]);
}
