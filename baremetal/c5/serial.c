/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Native USB-Serial/JTAG (303a:1001, 0x6000F000) and EBM1 CRC-32C
 * framing for ESP32-C5. Preserves ROM USB PHY, pull-ups, and clocks permanently. */
#include "ebm_c5.h"

#define USJ_CONF  REG(C5_USJ_EP1_CONF) /* bit 0: hand over, 1: room, 2: input waiting */
#define USJ_IDLE  ((REG(C5_USJ_IN_EP1_ST) & 3u) == 1u) /* the USB side has nothing to send */
#define USJ_SOF   (REG(C5_USJ_FRAM_NUM) & 2047u)

static u32 used, handed_over;
static u8  logbuf[4096];
static u32 pos, saving, stopped;
static u8  packet[28 + 2048];

void serial_init(void)
{
    /* Keep ROM-configured USB-Serial/JTAG PHY (GPIO13/14) and 48 MHz clock intact. */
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
    USJ_CONF = 1u;
    handed_over = cycles();
}

/* The PC resets the USB bus twice when a board is plugged in, for 10 to 50 ms each. A packet handed over in that time
 * is lost halfway: the buffer stays full, but the USB side has nothing to send, and the PC asks in vain from then on.
 * Handing over once more brings the two back together. Normally the USB side takes less than 10 us to notice. */
static int room(void)
{
    if (USJ_CONF & 2u) return 1;
    if (USJ_IDLE && cycles() - handed_over > (u32)CPU_MHZ * 50u) hand_over();
    return 0;
}

void put(u8 b)
{
    if (saving) {
        if (pos < sizeof(logbuf)) logbuf[pos++] = b;
        return;
    }
    u32 start = cycles();
    while (!room()) {
        if (!stopped && (u32)(cycles() - start) > (u32)CPU_MHZ * 200000u) return;
    }
    REG(C5_USJ_EP1) = b;
    if (++used == 60u) flush();
}

void flush(void)
{
    if (used) {
        hand_over();
        used = 0u;
    }
}

int try_get(u8 *out)
{
    if (USJ_CONF & 4u) {
        *out = (u8)REG(C5_USJ_EP1);
        return 1;
    }
    return 0;
}

/* 'G' starts the program, with no time limit. 6 confirms a packet, within 10 s. */
void command(u8 expected)
{
    if (expected == 'G') { /* the log still waits, so say why nothing else comes */
        static const char ask[] = "Send G to start\n";
        const u32 kept = saving;
        saving = 0u;
        text(ask);
        flush();
        saving = kept;
        while (!(USJ_CONF & 4u) || (u8)REG(C5_USJ_EP1) != 'G') (void)room();
        return;
    }
    u32 start = cycles();
    while (!(USJ_CONF & 4u)) {
        if ((u32)(cycles() - start) > (u32)CPU_MHZ * 10000000u) halt();
    }
    if ((u8)REG(C5_USJ_EP1) != expected) halt();
}

u32 sof_cycles(void)
{
    u32 f = USJ_SOF;
    u32 t = cycles();
    u32 first = 0u;
    for (u32 j = 0u; j <= 16u; ++j) {
        while (USJ_SOF == f) {
            if ((u32)(cycles() - t) > (u32)CPU_MHZ * 40000u) return 0u;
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

void hex8(u32 x)
{
    static const char hx[16] = { '0','1','2','3','4','5','6','7','8','9','a','b','c','d','e','f' };
    for (int i = 28; i >= 0; i -= 4) put((u8)hx[(x >> i) & 15u]);
}

void field(const char *key, u32 x)
{
    text(key);
    hex8(x);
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

static void put_le32(u8 *p, u32 x)
{
    for (int i = 0; i < 4; ++i) {
        *p++ = (u8)x;
        x >>= 8;
    }
}

void frames(const u8 *samples, u32 chunk, u32 count)
{
    if (chunk > 2048u || (chunk & 1u)) halt();
    for (u32 seq = 0u; seq <= count; ++seq) {
        for (u32 i = 0u; i < sizeof(packet); ++i) packet[i] = 0u;
        packet[0] = 'E';
        packet[1] = 'B';
        packet[2] = 'M';
        packet[3] = '1';
        packet[4] = 1u;
        put_le32(packet + 8, seq);
        u8 *b = packet + 28;
        u32 len = chunk;
        if (seq == count) {
            packet[5] = 1u;
            len = 25u;
            put_le32(b, (chunk * count) / 2u);
            put_le32(b + 8, count);
            b[24] = 1u;
        } else {
            put_le32(packet + 16, chunk / 2u);
            for (u32 i = 0u; i < chunk; ++i) b[i] = samples[seq * chunk + i];
        }
        put_le32(packet + 20, len);
        put_le32(packet + 24, ~c5_crc32c(c5_crc32c(~0u, packet, 24u), b, len));
        for (u32 i = 0u; i < 28u + len; ++i) put(packet[i]);
        flush();
        command(6u);
    }
}
