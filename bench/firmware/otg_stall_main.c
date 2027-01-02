/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* A source that cannot wait, and a PC that pauses: does anything get lost? For the ESP32-S3, over USB OTG, only from RAM.
 * bench/otg_stall_test.py loads it, makes the PC pause and checks every sample.
 *
 *   make -C baremetal CHIP=s3 APP=otg_stall TARGET=ram
 *
 * Core 1 is the source: 500,000 samples of 16 bits per second, as many bytes as a radio with 8 bits each for I and Q. Each
 * pair of samples has its own moment on the cycle counter and goes straight into the queue of the USB driver. A frame that
 * finds no room there is lost and counted, and the source goes on.
 *
 * Core 0 polls the driver. While the driver does not need it, as ebm_otg_free_us() says, it only waits and adds up that time.
 * A program would have it for something else.
 *
 * Every four bytes hold two samples. As one number, they are the running number of that pair, from 1, times 0x9e3779b1. So
 * no pair is like another, and a missing, repeated or misplaced one shows. The frames are EBM1
 * (docs/USB_THROUGHPUT.md#wire-contract). Behind the close record comes a line with everything that was counted.
 *
 * Commands, one letter in a packet of its own:
 *   L  record live: the source keeps its time
 *   F  record as fast as the PC takes it: the source waits for room
 *   S  end the recording, which also ends by itself after 65 seconds
 *   Q  give the serial port back now */
#include "capture_stream.h"
#include "cpu1_rt.h"
#include "crc32c.h"
#include "dwc2_otg_s3.h"
#include "usb_packets.h"

#define RATE      500000u
#define PAIR      (2u * (CPU_MHZ * 1000000u / RATE)) /* CPU cycles for two samples */
#define FRAME     8064u                              /* bytes: 126 packets, the longest transfer of the driver */
#define WORDS     (FRAME / 4u)
#define HEAD      7u                                 /* words in front of the samples */
#define SAMPLES   (2u * (WORDS - HEAD))
#define FRAME_US  (SAMPLES * 1000u / (RATE / 1000u))
#define QUEUE     (43u * FRAME)                      /* 346,752 bytes: 345 ms */
#define RECORD_MS 65000u
#define LINK_S    75u

/* ---- What both cores use. Only one of them writes each variable ---- */

static volatile u32 go;   /* the letter of the recording, from core 0. Core 1 clears it when it has made the last frame */
static volatile u32 stop; /* core 0: no more frames */

#define PAUSES 8u
typedef struct { u32 begin, top, high, end; } pause_t; /* numbers of frames, 8.036 ms each. high: bytes in the queue at top */
static struct {
    volatile u32 frames, dropped;
    u32 high;                  /* the most bytes that were ever in the queue */
    u32 late;                  /* the longest time, in CPU cycles, that a pair of samples came after its moment */
    u32 pauses; pause_t pause[PAUSES];
} source; /* core 1 */

/* ---- Core 1: the source ---- */

static struct { u32 *frame; u32 word, number, pair, crc; } at;

/* A pause of the PC shows in the queue: it grows beyond 4 frames. It is over for us when only the new frame and the one on its
 * way are left. */
static void look_at_queue(void)
{
    static int paused;
    const u32 level = QUEUE - ebm_otg_room();
    pause_t *p = &source.pause[source.pauses];
    if (!at.number) paused = 0;
    if (level > source.high) source.high = level;
    if (source.pauses == PAUSES) return;
    if (!paused && level > 4u * FRAME) {
        paused = 1;
        p->begin = at.number;
        p->high = 0u;
    }
    if (!paused) return;
    if (level > p->high) {
        p->high = level;
        p->top = at.number;
    }
    if (level > 2u * FRAME) return;
    p->end = at.number;
    paused = 0;
    ++source.pauses;
}

static void make_pair(void)
{
    if (at.word == HEAD && (at.frame = ebm_otg_claim(FRAME)) != NULL) {
        at.frame[0] = 0x314d4245u; /* "EBM1" */
        at.frame[1] = 1u;          /* version 1, raw samples of 16 bits */
        at.frame[2] = at.number;
        at.frame[3] = 0u;
        at.frame[4] = SAMPLES;
        at.frame[5] = 2u * SAMPLES;
        at.crc = ebm_crc32c(0xffffffffu, (const u8 *)at.frame, 24u);
    }
    at.pair += 0x9e3779b1u;
    if (at.frame) {
        at.frame[at.word] = at.pair;
        at.crc = ebm_crc32c(at.crc, (const u8 *)&at.frame[at.word], 4u);
    }
    if (++at.word < WORDS) return;
    if (at.frame) {
        at.frame[6] = ~at.crc;
        ebm_otg_commit(FRAME);
        ++source.frames;
        look_at_queue();
    } else {
        ++source.dropped;
    }
    ++at.number;
    at.word = HEAD;
}

static void core1(void)
{
    for (;;) {
        while (!go) {}
        ebm_memw();
        for (u32 due = cycles(); at.word != HEAD || !stop; due += PAIR) {
            if (go == 'L') {
                while ((i32)(cycles() - due) < 0) {}
                const u32 late = cycles() - due;
                if (late > source.late) source.late = late;
            } else if (at.word == HEAD && ebm_otg_room() < FRAME) {
                continue;
            }
            make_pair();
        }
        ebm_memw();
        go = 0u;
    }
}

/* ---- Core 0: USB ---- */

static u32 spare; /* microseconds in which a program could do something else */

static void stay_away(u32 us)
{
    delay_us(us);
    spare += us;
}

static u8 report[640];
static u32 written;

static void say(const char *s) { while (*s) report[written++] = (u8)*s++; }

static void tell(const char *name, u32 value)
{
    char digits[11];
    u32 n = 10u;
    digits[10] = 0;
    do digits[--n] = (char)('0' + value % 10u); while (value /= 10u);
    say(" ");
    say(name);
    say("=");
    say(digits + n);
}

static void record(u32 letter)
{
    static ebm_capture_t c;
    u32 given = 0u, first = 0u, since = 0u, longest = 0u, age = 0u, now = 0u;
    int link = 1;
    ebm_otg_begin();
    ebm_capture_start(&c);
    source.frames = source.dropped = source.high = source.late = source.pauses = 0u;
    at.word = HEAD;
    at.number = at.pair = 0u;
    stop = spare = 0u;
    const u32 began = ebm_otg_ms();
    ebm_memw();
    go = letter;
    while (go) {
        link &= ebm_otg_poll();
        now = ebm_otg_ms() - began;
        if (ebm_otg_command() || now >= RECORD_MS || !link) stop = 1u;
        if (ebm_otg_stats.bytes != given) { /* the PC has taken a transfer, and the next one has begun */
            if (given) {
                const u32 made = first / FRAME * FRAME_US; /* when its first sample was made */
                if (now - since > longest) longest = now - since;
                if (!source.dropped && now * 1000u > made + age) age = now * 1000u - made;
            }
            first = given;
            since = now;
            given = ebm_otg_stats.bytes;
        }
        const u32 us = ebm_otg_free_us();
        if (us || ebm_otg_room() == QUEUE) stay_away(us ? us : 20u); /* otherwise, the transfer ends in a moment */
    }

    c.samples = (u64)(source.frames + source.dropped) * SAMPLES;
    c.frames = source.frames;
    c.dropped = source.dropped;
    (void)ebm_capture_finish(&c, link);
    written = 0u;
    say("REPORT");
    tell("live", letter == 'L');
    tell("mhz", CPU_MHZ);
    tell("ms", now);
    tell("frames", source.frames);
    tell("dropped", source.dropped);
    tell("late_cycles", source.late);
    tell("queue", QUEUE);
    tell("high", source.high);
    tell("longest_transfer_ms", longest);
    tell("oldest_us", age);
    tell("late_transfers", ebm_otg_stats.starved);
    tell("spare_us", spare);
    tell("pauses", source.pauses);
    for (u32 i = 0u; i < source.pauses; ++i) {
        tell("begin", source.pause[i].begin);
        tell("top", source.pause[i].top);
        tell("level", source.pause[i].high);
        tell("end", source.pause[i].end);
    }
    say("\n");
    (void)(ebm_usb_write(report, written, 1) && ebm_usb_drain());
}

/* ---- Memory ---- */

#if defined(EBM_HOST)
static u32 queue_memory[QUEUE / 4u];
static u32 take_memory(void) { return 0u; }
#else
extern u32 _stack_top[]; /* the Makefile puts both stacks below it. Above, all SRAM is free */
#define queue_memory _stack_top

/* Returns how many words of it do not work. */
static u32 take_memory(void)
{
    u32 bad = (u32)queue_memory + QUEUE > 0x3fd00000u;
    /* The data cache can have the last 64 KiB. Nothing here uses it. */
    EBM_REG(0x600c4000u) &= ~1u;      /* EXTMEM_DCACHE_CTRL: off */
    EBM_REG(0x600c1014u) |= 3u << 2;  /* SENSITIVE_INTERNAL_SRAM_USAGE_1: both halves are for CPU and DMA */
    for (u32 flip = 0u; !bad && flip < 2u; ++flip) {
        for (u32 i = 0u; i < QUEUE / 4u; ++i) queue_memory[i] = (i * 0x9e3779b1u) ^ (0u - flip);
        ebm_memw();
        for (u32 i = 0u; i < QUEUE / 4u; ++i) bad += *(volatile u32 *)&queue_memory[i] != ((i * 0x9e3779b1u) ^ (0u - flip));
    }
    return bad;
}
#endif

int main(void)
{
    const u32 bad = take_memory();
    const int ready = !bad && ebm_cpu1_start(core1);
    ebm_otg_queue(queue_memory, QUEUE);
    delay_us(2000000u); /* esptool still has the port open when it starts this program */
    if (!ready || !ebm_otg_open(LINK_S)) {
        send_log();
        for (;;) {
            line("queue_bad", bad);
            line("otg_failed", 1u);
            delay_us(1000000u);
        }
    }
    while (ebm_otg_poll()) {
        const u32 c = ebm_otg_command();
        if (c == 'L' || c == 'F') record(c);
        else if (c == 'Q') break;
    }
    ebm_otg_close();
}
