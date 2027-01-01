/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Ordinary jobs that two cores can share, for split_bank_bench_main.c. Each works on a range of items
 * and returns a sum over them, so the sums of two halves add up to the sum of the whole.
 * tests/test_split_bank.c checks the results on a PC and pins the *_SUM values used on the board. */
#ifndef EBM_SPLIT_BANK_JOBS_H
#define EBM_SPLIT_BANK_JOBS_H

#include "ebm_types.h"

static u32 xorshift(u32 x)
{
    x ^= x << 13;
    x ^= x >> 17;
    return x ^ (x << 5);
}

/* ---- Checksum: 256 generated samples per block, delta, zigzag and CRC-32C bit by bit.
 * The same work as ebm_smp_compute_block() in drivers/smp_ipc.c. A tight loop. ---- */
#define CHECKSUM_ITEMS 256u
#define CHECKSUM_SUM   0x1384aea5u
static u32 checksum_job(u32 first, u32 last)
{
    u32 all = 0u;
    for (u32 b = first; b < last; ++b) {
        u32 x = 0x51a70001u ^ (b * 0x9e3779b9u), crc = ~0u;
        i32 before = 0;
        for (u32 i = 0u; i < 256u; ++i) {
            x = xorshift(x);
            i32 now = (i16)(u16)(x >> 16), d = now - before;
            before = now;
            crc ^= d < 0 ? (u32)(-2 * d - 1) : (u32)(2 * d);
            for (u32 k = 0u; k < 32u; ++k) crc = (crc >> 1) ^ ((0u - (crc & 1u)) & 0x82f63b78u);
        }
        all += ~crc;
    }
    return all;
}

/* ---- Hash: SHA-256 of 1 KiB records. Long loop bodies, and more values than registers. ---- */
#define HASH_ITEMS 128u
#define HASH_SUM   0x63822800u
static u32 hash_in[4][256];

static u32 ror(u32 x, u32 n) { return (x >> n) | (x << (32u - n)); }

static void sha256_block(u32 h[8], const u32 m[16])
{
    static const u32 k256[64] = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u };
    u32 w[64];
    for (u32 i = 0u; i < 16u; ++i) w[i] = __builtin_bswap32(m[i]);
    for (u32 i = 16u; i < 64u; ++i) {
        u32 p = w[i - 15u], q = w[i - 2u];
        w[i] = w[i - 16u] + w[i - 7u] + (ror(p, 7u) ^ ror(p, 18u) ^ (p >> 3))
             + (ror(q, 17u) ^ ror(q, 19u) ^ (q >> 10));
    }
    u32 a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], s = h[7];
    for (u32 i = 0u; i < 64u; ++i) {
        u32 t = s + (ror(e, 6u) ^ ror(e, 11u) ^ ror(e, 25u)) + ((e & f) ^ (~e & g)) + k256[i] + w[i];
        u32 u = (ror(a, 2u) ^ ror(a, 13u) ^ ror(a, 22u)) + ((a & b) ^ (a & c) ^ (b & c));
        s = g; g = f; f = e; e = d + t; d = c; c = b; b = a; a = t + u;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += s;
}

static u32 hash_job(u32 first, u32 last)
{
    static const u32 start[8] = { 0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                                  0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u };
    static const u32 end[16] = { 0x80u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0x00200000u };
    u32 all = 0u;
    for (u32 r = first; r < last; ++r) {
        u32 h[8];
        for (u32 i = 0u; i < 8u; ++i) h[i] = start[i];
        for (u32 b = 0u; b < 256u; b += 16u) sha256_block(h, &hash_in[r & 3u][b]);
        sha256_block(h, end); /* padding and the length, 8192 bits */
        for (u32 i = 0u; i < 8u; ++i) all += h[i];
    }
    return all;
}

/* ---- Filter: 32-tap low-pass over 16-bit samples. A tight loop with two loads per step. ---- */
#define FILTER_ITEMS 16u /* blocks of 64 samples */
#define FILTER_SUM   0x7cffafa0u
static i16 filter_in[1024u + 31u], filter_out[1024];

static u32 filter_job(u32 first, u32 last)
{
    static const i16 taps[32] = { -20, -58, -82, -51, 76, 267, 378, 216, -294, -951, -1274, -714, 993, 3557, 6159, 7799,
                                  7799, 6159, 3557, 993, -714, -1274, -951, -294, 216, 378, 267, 76, -51, -82, -58, -20 };
    u32 all = 0u;
    for (u32 pass = 0u; pass < 32u; ++pass) {
        for (u32 n = first * 64u; n < last * 64u; ++n) {
            i32 acc = 1 << 14;
            for (u32 k = 0u; k < 32u; ++k) acc += (i32)taps[k] * filter_in[n + k];
            filter_out[n] = (i16)(acc >> 15);
            all += (u32)acc;
        }
    }
    return all;
}

/* ---- Parser: lines of three decimal numbers to thousandths. Mostly short branches. ---- */
#define PARSE_ITEMS 64u
#define PARSE_SUM   0x1838ed00u
static u8 parse_in[PARSE_ITEMS][32];

static u32 parse_job(u32 first, u32 last)
{
    u32 all = 0u;
    for (u32 pass = 0u; pass < 256u; ++pass) {
        for (u32 r = first; r < last; ++r) {
            const u8 *p = parse_in[r];
            u32 value = 0u, places = 0u, negative = 0u, c;
            do {
                c = *p++;
                if (c >= '0' && c <= '9') {
                    value = value * 10u + (c - '0');
                    if (places) ++places;
                } else if (c == '.') {
                    places = 1u;
                } else if (c == '-') {
                    negative = 1u;
                } else { /* a comma or the end of the line */
                    for (places += !places; places < 4u; ++places) value *= 10u;
                    all += negative ? 0u - value : value;
                    value = places = negative = 0u;
                }
            } while (c != '\n');
        }
    }
    return all;
}

/* ---- Frame copy: 64 x 64 pixels of 16 bits, with four registers in turn as memcpy() does. Limited by
 * data RAM. copy_apart_job() is the same work with the second half in another 32 KiB block. ---- */
#define COPY_ITEMS 64u /* rows of 32 words */
#define COPY_SUM   0xedb7027du
static struct {
    u32 frame[2][COPY_ITEMS * 32u]; /* source and target: 16 KiB, always inside one block */
    u32 gap[4096];
    u32 half[2][COPY_ITEMS * 16u];  /* 32 KiB further on, so always in the next block */
} pixels __attribute__((aligned(16384)));

static u32 copy_rows(const u32 *from, u32 *to, u32 rows)
{
    u32 all = 0u;
    for (u32 i = 0u; i < rows * 32u; ++i) to[i] = 0u;
    for (u32 pass = 0u; pass < 1024u; ++pass) {
        const u32 *s = from;
        u32 *d = to;
        for (u32 n = rows * 8u; n; --n, s += 4, d += 4) {
            u32 w0 = s[0], w1 = s[1], w2 = s[2], w3 = s[3];
            d[0] = w0; d[1] = w1; d[2] = w2; d[3] = w3;
        }
        ebm_compiler_barrier(); /* every pass really copies */
    }
    for (u32 i = 0u; i < rows * 32u; ++i) all += to[i];
    return all;
}

static u32 copy_job(u32 first, u32 last)
{
    return copy_rows(pixels.frame[0] + first * 32u, pixels.frame[1] + first * 32u, last - first);
}

static u32 copy_apart_job(u32 first, u32 last)
{
    return first ? copy_rows(pixels.half[0], pixels.half[1], last - first) : copy_job(first, last);
}

/* ---- Straight-line code: 3-byte instructions one after another, no data and no short loop. Not a real
 * job: it shows the bank itself, whose 4 bytes per cycle feed two such cores only 4/3 as fast. ---- */
#define STRAIGHT_ITEMS 16384u
#define STRAIGHT_SUM   0x5622027du
static u32 straight_job(u32 first, u32 last)
{
    u32 all = 0u;
    for (u32 i = first; i < last; ++i) {
        __asm__ ("" : "+r"(i)); /* no hardware loop, whose far end would be an absolute address */
        u32 x = i + 1u;
#pragma GCC unroll 64
        for (u32 k = 0u; k < 64u; ++k) x = xorshift(x);
        all += x;
    }
    return all;
}

static u8 *put_decimal(u8 *p, u32 thousandths, u32 negative)
{
    if (negative) *p++ = '-';
    for (u32 unit = 100000u; unit; unit /= 10u) {
        *p++ = (u8)('0' + thousandths / unit % 10u);
        if (unit == 1000u) *p++ = '.';
    }
    return p;
}

static void jobs_init(void)
{
    u32 x = 0x2f6e2b1u;
    for (u32 i = 0u; i < 1024u; ++i) hash_in[i >> 8][i & 255u] = x = xorshift(x);
    for (u32 i = 0u; i < 1024u + 31u; ++i) {
        x = xorshift(x);
        filter_in[i] = (i16)((i32)(x >> 17) - 16384); /* half scale: the filter cannot overflow */
    }
    for (u32 r = 0u; r < PARSE_ITEMS; ++r) {
        u8 *p = parse_in[r];
        for (u32 n = 0u; n < 3u; ++n) {
            x = xorshift(x);
            p = put_decimal(p, (x >> 4) % 1000000u, x & 1u);
            *p++ = n < 2u ? ',' : '\n';
        }
    }
    for (u32 i = 0u; i < COPY_ITEMS * 32u; ++i) {
        pixels.frame[0][i] = x = xorshift(x);
        if (i >= COPY_ITEMS * 16u) pixels.half[0][i - COPY_ITEMS * 16u] = x;
    }
}

#endif
