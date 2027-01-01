/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Shared scientific instrument arena and variable-length EBM1 streamer. */
#include "sci_common.h"

union SciArena sci_arena __attribute__((aligned(16)));

static void put_le32(u8 *p, u32 x)
{
    p[0] = (u8)x;
    p[1] = (u8)(x >> 8);
    p[2] = (u8)(x >> 16);
    p[3] = (u8)(x >> 24);
}

void sci_stream_ebm1(const char *tag, const u8 *buf, u32 nbytes)
{
    static u8 pkt[28 + 2048];
    if (!nbytes || (nbytes & 1u)) halt();
    u32 nframes = (nbytes + 2047u) / 2048u;
    text("EBM1_STREAM ");
    number(nframes);
    text(" ");
    text(tag);
    newline();

    u32 total_comps = 0u;
    u32 off = 0u;
    for (u32 seq = 0u; seq <= nframes; ++seq) {
        for (u32 i = 0u; i < 28u; ++i) pkt[i] = 0u;
        pkt[0] = 'E'; pkt[1] = 'B'; pkt[2] = 'M'; pkt[3] = '1'; pkt[4] = 1u;
        put_le32(pkt + 8, seq);
        u8 *pay = pkt + 28;
        u32 len;
        if (seq == nframes) {
            pkt[5] = 1u;
            len = 25u;
            for (u32 i = 0u; i < 25u; ++i) pay[i] = 0u;
            put_le32(pay + 0, total_comps);
            put_le32(pay + 8, nframes);
            pay[24] = 1u;
        } else {
            u32 rem = nbytes - off;
            len = (rem > 2048u) ? 2048u : rem;
            put_le32(pkt + 16, len / 2u);
            for (u32 i = 0u; i < len; ++i) pay[i] = buf[off + i];
            off += len;
            total_comps += len / 2u;
        }
        put_le32(pkt + 20, len);
        put_le32(pkt + 24, ~crc(crc(~0u, pkt, 24u), pay, len));
        for (u32 i = 0u; i < 28u + len; ++i) put(pkt[i]);
        flush();
        command(6u);
    }
}
