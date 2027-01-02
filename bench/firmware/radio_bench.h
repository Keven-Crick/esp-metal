/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. What radio_bringup_main.c, radio_samples_main.c and radio_c5_main.c share: text and samples for the PC, and a watchdog. */
#ifndef RADIO_BENCH_H
#define RADIO_BENCH_H

#include "crc32c.h"
#include "radio_internal.h"

/* ---- Text: name=value, with a space in front ---- */

static inline void more(char between, i32 v) { put((u8)between); if (v < 0) put('-'); number(v < 0 ? 0u - (u32)v : (u32)v); }
static inline void say(const char *name, u32 v) { put(' '); text(name); put('='); number(v); }
static inline void say_i(const char *name, i32 v) { put(' '); text(name); more('=', v); }

/* Gives the PC time to fetch the line, in case the next step kills the connection. */
static inline void end(void) { newline(); delay_us(1000u); }

/* ---- Samples: EBM1 frames behind a line DATA that says what they are. bench/radio_samples.py takes them apart ---- */

#if defined(S3)
#define PORT    0x60038000u /* USB */
#else
#define PORT    0x6000F000u
#endif
#define PACKET  63u                /* a packet of 64 would not end the PC's transfer */
#define FRAME   (36u * PACKET)
#define PAYLOAD (FRAME - 28u)      /* 2240 */

static inline int room(void) { return (RD(PORT + 4u) & 2u) != 0u; }

static inline void packet(const u8 *p, u32 n)
{
    while (n--) WR(PORT, *p++);
    WR(PORT + 4u, 1u);
}

static inline void write_all(const u8 *p, u32 n)
{
    while (n) {
        const u32 k = n < PACKET ? n : PACKET, t = cycles();
        while (!room()) if (cycles() - t > CPU_MHZ * 5000000u) return; /* nobody reads */
        packet(p, k);
        p += k;
        n -= k;
    }
}

/* The head of a frame, in front of its bytes. As live_sdr: two times 8 bits pass for one raw value of 16. 4 bits are codec 2, and 1 bit is codec 3. */
static inline void head(u32 *h, u32 number_, u32 bits, u32 bytes)
{
    h[0] = 0x314D4245u;
    h[1] = bits == 8u ? 1u : bits == 4u ? 0x00020401u : 0x00030401u;
    h[2] = number_;
    h[3] = 0u;
    h[4] = bits == 8u ? bytes / 2u : bits == 4u ? 2u * bytes : 8u * bytes;
    h[5] = bytes;
    h[6] = ~ebm_crc32c(ebm_crc32c(0xFFFFFFFFu, (const u8 *)h, 24u), (const u8 *)(h + 7), bytes);
}

/* I of a raw sample. For Q, shift it down by 10 before. */
static inline i32 ten_bits(u32 v) { return (i32)((v & 1023u) ^ 512u) - 512; }

#if defined(S3) || defined(C6)
/* If USB fails, the PC can't reset the board any more, and the boot code has switched all watchdogs off. So this one resets the whole chip after five minutes,
 * whatever happens. Nothing feeds it. Both chips have the same registers, at different places. */
static inline void watchdog(void)
{
#if defined(S3)
    enum { AT = 0x60008098, FUSES = 0x60007034 };
#else
    enum { AT = 0x600B1C00, FUSES = 0x600B0834 };
#endif
    WR(AT + 0x18u, 0x50D83AA1u);
    WR(AT, 0u);
    WR(AT + 4u, 300u * 136000u >> (1u + (RD(FUSES) >> 16 & 3u))); /* the slow clock, about 136 kHz. An eFuse multiplies the first limit */
    WR(AT + 0x14u, 1u << 31);
    WR(AT, 1u << 31 | 4u << 28 | 7u << 16 | 7u << 13); /* on, resets everything, with the longest pulse */
    WR(AT + 0x18u, 0u);
}
#endif

#endif
