/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "crc32c.h"

typedef u32 __attribute__((may_alias)) word;

/* What a byte contributes when 0, 1, 2 or 3 more bytes follow it in the word. */
static u32 t0[256], t1[256], t2[256], t3[256];

void ebm_crc32c_init(void)
{
    if (t0[1]) return;
    for (u32 b = 0u; b < 256u; ++b) {
        u32 c = b;
        for (u32 i = 0u; i < 8u; ++i) c = (c >> 1) ^ ((0u - (c & 1u)) & 0x82f63b78u);
        t0[b] = c;
    }
    for (u32 b = 0u; b < 256u; ++b) {
        t1[b] = t0[t0[b] & 255u] ^ (t0[b] >> 8);
        t2[b] = t0[t1[b] & 255u] ^ (t1[b] >> 8);
        t3[b] = t0[t2[b] & 255u] ^ (t2[b] >> 8);
    }
}

static u32 bytes(u32 c, const u8 *p, u32 n)
{
    for (; n; --n) c = t0[(c ^ *p++) & 255u] ^ (c >> 8);
    return c;
}

u32 ebm_crc32c(u32 c, const u8 *p, u32 n)
{
    u32 head = (0u - (uptr)p) & 3u;
    if (head > n) head = n;
    c = bytes(c, p, head);
    p += head;
    n -= head;
    for (u32 words = n >> 2; words; --words, p += 4) {
        c ^= *(const word *)p;
        c = t3[c & 255u] ^ t2[(c >> 8) & 255u] ^ t1[(c >> 16) & 255u] ^ t0[c >> 24];
    }
    return bytes(c, p, n & 3u);
}
