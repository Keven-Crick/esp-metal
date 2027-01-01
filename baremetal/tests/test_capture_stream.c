/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host checks for the capture stream: the fast encoder and CRC against the originals, and the sender against a
 * model of the USB port. With an argument, the stream is also written to that file for host/ebm_stream.py. */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "capture_stream.h"
#include "crc32c.h"
#include "ebm_telemetry.h"

static u32 seed = 1u;

static u32 rnd(void)
{
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed;
}

/* Noise, rails, silence, scaled noise, random walk, spikes, group-sized steps, 12-bit codes. */
static void fill(i16 *x, u32 n, u32 lanes)
{
    u32 kind = rnd() % 9u, shift = rnd() % 16u;
    i16 last[2] = { 0, 0 };
    for (u32 i = 0u; i < n; ++i) {
        u32 r = rnd();
        switch (kind) {
        case 0u: x[i] = (i16)r; break;
        case 1u: x[i] = (i & 1u) ? 32767 : -32768; break;
        case 2u: x[i] = 0; break;
        case 3u: x[i] = (i16)((i16)r >> shift); break;
        case 4u: x[i] = last[i % lanes] = (i16)(last[i % lanes] + (i32)(r % 7u) - 3); break;
        case 5u: x[i] = r % 50u ? 0 : (i16)(r >> 8); break;
        case 6u: x[i] = (i / 32u & 1u) ? 12000 : -12000; break;
        case 7u: x[i] = (i / 37u & 1u) ? 32767 : -32768; break;
        default: x[i] = (i16)(r & 0xfffu); break;
        }
    }
}

static void test_crc(void)
{
    u8 b[80];
    ebm_crc32c_init();
    assert(~ebm_crc32c(0xffffffffu, (const u8 *)"123456789", 9u) == 0xe3069283u);
    for (u32 i = 0u; i < sizeof b; ++i) b[i] = (u8)rnd();
    for (u32 at = 0u; at < 4u; ++at)
        for (u32 n = 0u; n <= 70u; ++n)
            assert(ebm_crc32c(n, b + at, n) == ebm_crc32c_update(n, b + at, n));
}

static void test_encoder(void)
{
    static i16 x[2048 + 8];
    static u8 want[8192], got[8192] __attribute__((aligned(4)));
    for (u32 round = 0u; round < 20000u; ++round) {
        u32 lanes = 1u + rnd() % 2u, n = (1u + rnd() % (round % 8u ? 150u : 1024u)) * lanes;
        i16 *in = x + rnd() % 9u;
        u8 clip;
        fill(in, n, lanes);
        size_t bytes = ebm_encode(EBM_DELTA_RICE, lanes, in, n, want, sizeof want, &clip);
        assert(bytes);
        memset(got, 0xa5, sizeof got);
        assert(ebm_rice_encode(lanes, in, n, got, bytes) == bytes && !memcmp(got, want, bytes));
        for (size_t i = bytes; i < sizeof got; ++i) assert(got[i] == 0xa5u);
        size_t less = rnd() % bytes; /* too small: refused, and nothing written past the end */
        memset(got, 0xa5, sizeof got);
        assert(!ebm_rice_encode(lanes, in, n, got, less));
        for (size_t i = less; i < sizeof got; ++i) assert(got[i] == 0xa5u);
    }
    assert(!ebm_rice_encode(1u, x, 0u, got, 99u) && !ebm_rice_encode(3u, x, 6u, got, 99u));
    assert(!ebm_rice_encode(2u, x, 3u, got, 99u) && !ebm_rice_encode(1u, x, 65537u, got, 99u));
    assert(!ebm_rice_encode(1u, x, 4u, got + 1, 99u));
}

/* ---- The USB port: one packet buffer that the host empties after a while ---- */
static u8 wire[1u << 20];
static u32 wire_n, open_n, now, taken_at, stop_at = 0xffffffffu;

void flush(void) {}

u32 cycles(void)
{
    return now += 200u;
}

u32 ebm_host_ready(void)
{
    return now >= taken_at;
}

void ebm_host_port(u32 offset, u32 value)
{
    assert(ebm_host_ready() && wire_n < sizeof wire);
    if (offset == 0u) {
        assert(value < 256u && ++open_n < 64u); /* a full packet would stall the host */
        wire[wire_n++] = (u8)value;
    } else {
        assert(offset == 4u && value == 1u && open_n);
        open_n = 0u;
        taken_at = wire_n < stop_at ? now + 5000u + rnd() % 20000u : 0xffffffffu;
    }
}

enum { FRAMES = 400 };
static i16 x[FRAMES][EBM_CAPTURE_MAX], y[EBM_CAPTURE_MAX];

static void test_stream(const char *path)
{
    static struct { u32 codec, lanes, n; } sent[FRAMES];
    ebm_capture_t c;
    ebm_capture_start(&c);
    for (u32 k = 0u; k < FRAMES; ++k) {
        u32 lanes = 1u + rnd() % 2u, n = lanes * (1u + rnd() % (EBM_CAPTURE_MAX / lanes)), codec = rnd() % 2u;
        if (k % 16u == 0u) n = EBM_CAPTURE_MAX;
        fill(x[k], n, lanes);
        assert(ebm_capture_send(&c, codec, lanes, x[k], n) && !open_n);
        sent[k].codec = codec;
        sent[k].lanes = lanes;
        sent[k].n = n;
    }
    assert(!ebm_capture_send(&c, 2u, 2u, x[0], 2u) && !ebm_capture_send(&c, 0u, 0u, x[0], 2u));
    assert(!ebm_capture_send(&c, 0u, 2u, x[0], 3u) && !ebm_capture_send(&c, 0u, 1u, x[0], EBM_CAPTURE_MAX + 1u));
    assert(ebm_capture_finish(&c, 1) && c.frames == FRAMES);

    const u8 *p = wire;
    for (u32 k = 0u; k < FRAMES; ++k) {
        u32 h[7];
        memcpy(h, p, sizeof h);
        assert(!memcmp(p, "EBM1\1", 5u) && p[5] == (sent[k].lanes == 2u ? 4u : 0u) && p[6] == sent[k].codec && !p[7]);
        assert(h[2] == k && !h[3] && h[4] == sent[k].n);
        assert(h[6] == ~ebm_crc32c_update(ebm_crc32c_update(0xffffffffu, p, 24u), p + 28, h[5]));
        assert(ebm_decode(sent[k].codec, sent[k].lanes, p + 28, h[5], y, EBM_CAPTURE_MAX, sent[k].n) == sent[k].n);
        assert(!memcmp(x[k], y, 2u * sent[k].n));
        p += 28u + h[5];
    }
    assert(p + 53 == wire + wire_n && p[5] == 1u && p[52] == 1u);
    if (path) {
        FILE *f = fopen(path, "wb");
        assert(f && fwrite(wire, 1u, wire_n, f) == wire_n && !fclose(f));
    }
    printf("stream: %u frames, %llu samples, %u bytes\n", c.frames, (unsigned long long)c.samples, wire_n);
}

/* A frame that never left the board shows up as a gap in the numbering and in the close record, however long the
 * capture. */
static void test_dropped(void)
{
    ebm_capture_t c;
    wire_n = 0u;
    ebm_capture_start(&c);
    c.samples = 5000000000u - 12u;
    assert(ebm_capture_send(&c, EBM_RAW, 1u, x[0], 4u));
    ++c.dropped;
    c.samples += 4u;
    assert(ebm_capture_send(&c, EBM_RAW, 1u, x[0], 4u) && !ebm_capture_finish(&c, 1));
    const u8 *close = wire + 2u * (28u + 8u);
    assert(wire[8] == 0u && wire[36 + 8] == 2u && close[8] == 3u);
    assert(close[28] == 0x00u && close[31] == 0x2au && close[32] == 1u); /* 0x12a05f200 */
    assert(close[36] == 2u && close[44] == 1u && close[52] == 0u);
}

static void test_host_gone(void)
{
    ebm_capture_t c;
    wire_n = 0u;
    stop_at = 3000u;
    ebm_capture_start(&c);
    while (ebm_capture_send(&c, EBM_RAW, 1u, x[0], EBM_CAPTURE_MAX)) assert(c.frames < 10u);
    assert(c.frames == 1u && c.failed && !ebm_capture_send(&c, EBM_RAW, 1u, x[0], 1u) && !ebm_capture_finish(&c, 1));
}

int main(int argc, char **argv)
{
    test_crc();
    test_encoder();
    test_stream(argc > 1 ? argv[1] : NULL);
    test_dropped();
    test_host_gone();
    puts("capture_stream: ALL CHECKS PASSED");
    return 0;
}
