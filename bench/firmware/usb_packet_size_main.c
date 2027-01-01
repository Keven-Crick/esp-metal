/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* How fast is the USB Serial/JTAG port with packets of 64 bytes, and how fast with 63? For the ESP32-C3, C5 and S3.
 *
 * After a G from the PC it sends the same 2,064,384 bytes three times in each of three ways, in turns:
 *   way 0: 64 bytes. The port sends a full packet by itself
 *   way 1: 63 bytes, then WR_DONE
 *   way 2: 64 bytes, then WR_DONE as well
 * A line in front of the data says what comes. The one behind it has the times in CPU cycles:
 *   all    from the first byte until the PC has taken the last packet
 *   load   from "the port is free" until the next packet is complete: sum, shortest and longest
 *   wait   from there until the port is free again: sum and longest. "late" counts those of more than 200 us
 *   looks  how often the program has asked whether the port is free
 * bench/usb_packet_size.py checks every byte and prints a table. No radio.
 *
 * Build: make -C baremetal CHIP=c5 TARGET=ram APP=bringup MAIN=../bench/firmware/usb_packet_size_main.c OUT=/tmp/usb
 * CHIP=c3 and CHIP=s3 with APP=starter. Run it with bench/run_image.py and --stream.
 *
 * If other boards share the connection, let only the ways 0 and 1 take turns, in short runs, and compare neighbours:
 * add OPT='-O2 -DBLOCKS=16u -DROUNDS=300u -DWAYS=2u' */
#if defined(C5)
#include "ebm_c5.h"
#define PORT 0x6000f000u
#elif defined(C3)
#include "ebm.h"
#define PORT 0x60043000u
#elif defined(S3)
#include "ebm.h"
#define PORT 0x60038000u
#else
#error "CHIP=c3, c5 or s3"
#endif

#define TAKEN() (REG(PORT + 4u) & 2u) /* the PC has taken the last packet */
#define BLOCK  (64u * 63u)            /* whole packets of both sizes */
#define LOOKS  100000000u             /* several seconds without the PC */
#ifndef BLOCKS
#define BLOCKS 512u                   /* in each run */
#define ROUNDS 3u
#define WAYS   3u
#endif

static u8 data[BLOCK];
static const struct { u32 size, done; } way[3] = { { 64u, 0u }, { 63u, 1u }, { 64u, 1u } };
static struct { u32 all, load, load_min, load_max, wait, wait_max, late, looks; } r;

static int send(u32 size, u32 done)
{
    u32 left = BLOCKS * (BLOCK / size), at = 0u, looks = 0u;
    r.all = r.load = r.load_max = r.wait = r.wait_max = r.late = r.looks = 0u;
    r.load_min = ~0u;
    while (!TAKEN()) if (++looks == LOOKS) return 0; /* the line in front */
    const u32 start = cycles();
    u32 before = start;
    for (;;) {
        looks = 1u;
        while (!TAKEN()) if (++looks == LOOKS) return 0;
        const u32 taken = cycles();
        if (left) {
            const u8 *p = data + at, *const end = p + size;
            do REG(PORT) = *p++; while (p != end);
            if (done) REG(PORT + 4u) = 1u;
        }
        const u32 loaded = cycles(), wait = taken - before, load = loaded - taken;
        r.wait += wait;
        r.looks += looks;
        if (wait > r.wait_max) r.wait_max = wait;
        if (wait > 200u * CPU_MHZ) ++r.late;
        if (!left) {
            r.all = taken - start;
            return 1;
        }
        r.load += load;
        if (load < r.load_min) r.load_min = load;
        if (load > r.load_max) r.load_max = load;
        before = loaded;
        --left;
        at += size;
        if (at == BLOCK) at = 0u;
    }
}

static void show(const char *name, u32 value)
{
    text(name);
    number(value);
}

int main(void)
{
    u32 x = 0x2f6e2b15u;
    int ok = 1;
    for (u32 i = 0u; i < BLOCK; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        data[i] = (u8)x;
    }
    command('G');
    send_log();
    line("tsens_start", temperature());
    show("PLAN rounds=", ROUNDS);
    show(" ways=", WAYS);
    newline();
    for (u32 round = 0u; round < ROUNDS; ++round) {
        for (u32 k = 0u; ok && k < WAYS; ++k) {
            const u32 w = (round + k) % WAYS;
            show("RUN round=", round);
            show(" way=", w);
            show(" size=", way[w].size);
            show(" done=", way[w].done);
            show(" mhz=", CPU_MHZ);
            show(" bytes=", BLOCK * BLOCKS);
            newline();
            ok = send(way[w].size, way[w].done);
            show("\nEND all=", r.all);
            show(" load=", r.load);
            show(" load_min=", r.load_min);
            show(" load_max=", r.load_max);
            show(" wait=", r.wait);
            show(" wait_max=", r.wait_max);
            show(" late=", r.late);
            show(" looks=", r.looks);
            newline();
        }
    }
    show("ok=", (u32)ok);
    newline();
    line("DONE", temperature());
    for (;;) {}
}
