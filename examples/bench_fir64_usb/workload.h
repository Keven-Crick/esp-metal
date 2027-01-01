/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* What both programs compute and how they send it. This one file is compiled into both, so the samples, the checksum and the format cost them the same. Only the
 * filter and the way to USB are their own. README.md says the same in words, and verify.py goes by those words. */
#ifndef BENCH_WORKLOAD_H
#define BENCH_WORKLOAD_H

#if defined(ESP_PLATFORM)
#include <stdint.h>
typedef uint8_t u8;
typedef int16_t i16;
typedef uint32_t u32;
typedef uint64_t u64;
#else
#include "ebm_types.h"
#endif

#define BENCH_N     1024u /* samples in a frame */
#define BENCH_PAST  64u   /* samples before the frame that the filter can need, a multiple of the restart below */
#define BENCH_MAGIC 0x34364C46u /* "FL64" */
#define BENCH_BYTES (16u + 2u * BENCH_N + 4u) /* of a frame on the wire: 2,068 */
#define BENCH_MS    60500u /* how long a stream lasts on the chip, so that the PC sees at least 60.0 s. Small letters: */
#define BENCH_SHORT 5500u
#define BENCH_ALONE 2000u /* frames for the filter without USB */

enum { BENCH_SAMPLES = 1, BENCH_REPORT = 2 };

/* A low-pass at a tenth of the sample rate. The sizes of the taps add up to less than 32,768, so no input can make a result larger than 16 bits. So it does not matter
 * that one of the two libraries limits its results and the other does not. */
static const i16 bench_taps[64] __attribute__((aligned(16))) = {
      13,    5,   -6,  -18,  -27,  -26,  -12,   15,   47,   71,   69,   31,  -37, -114, -165, -156,
     -69,   80,  242,  345,  322,  142, -165, -505, -734, -709, -329,  412, 1411, 2476, 3369, 3879,
    3879, 3369, 2476, 1411,  412, -329, -709, -734, -505, -165,  142,  322,  345,  242,   80,  -69,
    -156, -165, -114,  -37,   31,   69,   71,   47,   15,  -12,  -26,  -27,  -18,   -6,    5,   13
};

typedef struct __attribute__((aligned(16))) {
    u32 magic;
    u32 number; /* counts the frames of a stream from 0. The report has the next number */
    u32 kind;
    u32 cycle;  /* cycle counter of the CPU when the frame was begun */
    i16 data[BENCH_N];
    u32 crc;    /* of everything before it: CRC-32 as in zlib */
} bench_frame_t;

/* Input samples first .. first + n - 1, both multiples of 64: xorshift32, started again every 64 samples, and of each state the upper half. */
static inline void bench_input(i16 *x, u32 first, u32 n)
{
    for (u32 block = first / 64u; n; ++block, n -= 64u) {
        u32 s = (block + 1u) * 0x9E3779B1u;
        for (u32 k = 0u; k < 64u; ++k) {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            *x++ = (i16)(s >> 16);
        }
    }
}

/* Input for frame k, with the 64 samples before it. */
static inline void bench_input_with_past(i16 *x, u32 k)
{
    if (k) {
        bench_input(x, k * BENCH_N - BENCH_PAST, BENCH_PAST + BENCH_N);
    } else {
        for (u32 i = 0u; i < BENCH_PAST; ++i) x[i] = 0;
        bench_input(x + BENCH_PAST, 0u, BENCH_N);
    }
}

/* CRC-32 as in zlib, four bytes at a time. n is a multiple of 4. */
static u32 bench_crc_table[4][256];

static inline void bench_crc_init(void)
{
    for (u32 i = 0u; i < 256u; ++i) {
        u32 c = i;
        for (u32 k = 0u; k < 8u; ++k) c = c >> 1 ^ (0xEDB88320u & (0u - (c & 1u)));
        bench_crc_table[0][i] = c;
    }
    for (u32 i = 0u; i < 256u; ++i)
        for (u32 t = 1u; t < 4u; ++t)
            bench_crc_table[t][i] = bench_crc_table[t - 1u][i] >> 8 ^ bench_crc_table[0][bench_crc_table[t - 1u][i] & 255u];
}

static inline u32 bench_crc(u32 crc, const void *from, u32 n)
{
    typedef u32 __attribute__((may_alias)) word_t;
    const word_t *p = (const word_t *)from;
    crc = ~crc;
    for (; n; n -= 4u) {
        crc ^= *p++;
        crc = bench_crc_table[3][crc & 255u] ^ bench_crc_table[2][crc >> 8 & 255u] ^ bench_crc_table[1][crc >> 16 & 255u] ^ bench_crc_table[0][crc >> 24];
    }
    return ~crc;
}

static inline void bench_seal(bench_frame_t *f, u32 number, u32 kind, u32 cycle)
{
    f->magic = BENCH_MAGIC;
    f->number = number;
    f->kind = kind;
    f->cycle = cycle;
    f->crc = bench_crc(0u, f, BENCH_BYTES - 4u);
}

/* A report is a frame with text instead of samples: "name=value " for each number, and blanks up to the end. It begins with the name of the program, which verify.py
 * also looks for in the image. */
typedef struct { char *at, *end; } bench_text_t;

static inline void bench_add(bench_text_t *t, const char *text)
{
    while (*text && t->at < t->end) *t->at++ = *text++;
}

static inline bench_text_t bench_report(bench_frame_t *f, const char *program)
{
    bench_text_t t = { (char *)f->data, (char *)f->data + sizeof f->data };
    for (char *p = t.at; p < t.end; ++p) *p = ' ';
    bench_add(&t, program);
    return t;
}

static inline void bench_say(bench_text_t *t, const char *name, const char *text)
{
    bench_add(t, name);
    bench_add(t, "=");
    bench_add(t, text);
    bench_add(t, " ");
}

static inline void bench_tell(bench_text_t *t, const char *name, u32 value)
{
    char digits[11];
    u32 n = 10u;
    digits[10] = 0;
    do digits[--n] = (char)('0' + value % 10u); while (value /= 10u);
    bench_say(t, name, digits + n);
}

#endif
