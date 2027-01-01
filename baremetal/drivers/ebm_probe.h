/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* How long the parts of your program take, and numbers that you want to follow, as text on the serial port. ESP32-S3, ESP32-C3 and classic
 * ESP32. There is no file to add.
 *
 *     enum { DRAW, SEND };                your names for the slots, each from 0 to 7
 *     EBM_PROBE_INIT();                   everything starts from zero
 *     for (;;) {
 *         EBM_PROBE_BEGIN(DRAW);
 *         draw();
 *         EBM_PROBE_END(DRAW);
 *         EBM_PROBE_COUNT(0, 1);          adds to number 0
 *         EBM_PROBE_GAUGE(1, waiting);    sets number 1. Both are i32
 *         EBM_PROBE_EMIT();
 *     }
 *
 * Only a build with -DEBM_PROBE measures, for example with EXTRA_INC = -Idrivers -DEBM_PROBE. In any other build these lines are gone: no code, no
 * RAM, no time. Their arguments are then not computed either.
 *
 *     PROBE s0=120,31200,35877,31377 g0=120 g1=-5 d=3
 *
 * s is a slot: how often, then the shortest, the longest and the mean time in CPU cycles. CPU_MHZ of them are 1 us. Interrupts in between count as
 * well. A time must be shorter than 2^32 cycles, which are 17 s on the S3. g is a number. d is how many lines were dropped. What you never used is
 * left out.
 *
 * EBM_PROBE_EMIT() never waits. If the serial port is busy, or nobody reads on the PC, it drops the line, and the values come with a later one. The
 * classic ESP32 cannot see whether somebody reads, so it sends in any case. What does not fit into 59 characters comes with the next call. Leave out
 * send_log(), as can_print() in ebm.h says.
 *
 * While your program sends packets through the same port, as capture_stream.h does, go on measuring, but do not call EBM_PROBE_EMIT(). The port is
 * also free between two packets, and a line there makes the PC reject the whole recording. Call it after the last one.
 *
 * All files of your program share the slots, but each slot belongs either to your program or to one interrupt. */
#ifndef EBM_PROBE_H
#define EBM_PROBE_H

#if !defined(EBM_PROBE)
/* sizeof computes nothing. But to the compiler, a function or variable that only these lines need is then still used, so it does not complain. */
#define EBM_PROBE_INIT()             ((void)0)
#define EBM_PROBE_BEGIN(slot)        ((void)sizeof((int)(slot)))
#define EBM_PROBE_END(slot)          ((void)sizeof((int)(slot)))
#define EBM_PROBE_COUNT(slot, delta) ((void)sizeof((int)(slot) + (int)(delta)))
#define EBM_PROBE_GAUGE(slot, val)   ((void)sizeof((int)(slot) + (int)(val)))
#define EBM_PROBE_EMIT()             ((void)0)
#else
#include "ebm_types.h"

#if !defined(S3) && !defined(C3) && !defined(LX6)
#error "EBM_PROBE is for CHIP=s3, c3 and esp32. The other chips have no can_print()"
#endif

#define EBM_PROBE_INIT()             ebm_probe_init()
#define EBM_PROBE_BEGIN(slot)        ebm_probe_begin(slot)
#define EBM_PROBE_END(slot)          ebm_probe_end(slot)
#define EBM_PROBE_COUNT(slot, delta) ebm_probe_set(slot, (i32)(delta), 1)
#define EBM_PROBE_GAUGE(slot, val)   ebm_probe_set(slot, (i32)(val), 0)
#define EBM_PROBE_EMIT()             ebm_probe_emit()

#define EBM_PROBE_SLOTS 8u

/* Weak, so that all files share one. */
__attribute__((weak)) struct {
    struct { u32 begin, count, min, max, sum, sum_high; } slot[EBM_PROBE_SLOTS];
    i32 number[EBM_PROBE_SLOTS];
    u32 used;    /* a bit for each number */
    u32 dropped; /* lines */
    u32 next;    /* where the next line begins: 0 to 7 are slots, 8 to 15 numbers, 16 is dropped */
} ebm_probe;

static inline void ebm_probe_init(void)
{
    for (u32 i = 0u; i < EBM_PROBE_SLOTS; ++i) ebm_probe.slot[i].count = 0u, ebm_probe.number[i] = 0;
    ebm_probe.used = ebm_probe.dropped = ebm_probe.next = 0u;
}

static inline void ebm_probe_begin(u32 slot)
{
    if (slot < EBM_PROBE_SLOTS) ebm_probe.slot[slot].begin = cycles();
}

static inline void ebm_probe_end(u32 slot)
{
    const u32 now = cycles();
    if (slot >= EBM_PROBE_SLOTS) return;
    const u32 took = now - ebm_probe.slot[slot].begin;
    if (!ebm_probe.slot[slot].count++) {
        ebm_probe.slot[slot].min = ~0u;
        ebm_probe.slot[slot].max = ebm_probe.slot[slot].sum = ebm_probe.slot[slot].sum_high = 0u;
    }
    if (took < ebm_probe.slot[slot].min) ebm_probe.slot[slot].min = took;
    if (took > ebm_probe.slot[slot].max) ebm_probe.slot[slot].max = took;
    ebm_probe.slot[slot].sum += took;
    ebm_probe.slot[slot].sum_high += ebm_probe.slot[slot].sum < took;
}

static inline void ebm_probe_set(u32 slot, i32 value, int add)
{
    if (slot >= EBM_PROBE_SLOTS) return;
    ebm_probe.number[slot] = (i32)((add ? (u32)ebm_probe.number[slot] : 0u) + (u32)value);
    ebm_probe.used |= 1u << slot;
}

/* Divides the sum bit by bit, because GCC would call libgcc for 64 bits. */
static inline u32 ebm_probe_mean(u32 slot)
{
    u32 rest = ebm_probe.slot[slot].sum_high, mean = ebm_probe.slot[slot].sum;
    const u32 count = ebm_probe.slot[slot].count;
    for (u32 i = 0u; i < 32u; ++i) {
        const u32 over = rest >> 31;
        rest = rest << 1 | mean >> 31;
        mean <<= 1;
        if (over || rest >= count) rest -= count, mean |= 1u;
    }
    return mean;
}

static __attribute__((noinline, unused)) void ebm_probe_emit(void)
{
    u32 i = ebm_probe.next, left = 53u; /* of 59: without the first word and the end of the line */
    if (!can_print()) {
        ++ebm_probe.dropped;
        return;
    }
    for (; i <= 2u * EBM_PROBE_SLOTS; ++i) {
        const u32 k = i % EBM_PROBE_SLOTS;
        u32 v[4] = { ebm_probe.dropped, 0u, 0u, 0u }, n = 1u, minus = 0u, used = v[0];
        if (i < EBM_PROBE_SLOTS) {
            n = 4u;
            v[0] = used = ebm_probe.slot[k].count;
            v[1] = ebm_probe.slot[k].min;
            v[2] = ebm_probe.slot[k].max;
            v[3] = used ? ebm_probe_mean(k) : 0u;
        } else if (i < 2u * EBM_PROBE_SLOTS) {
            used = ebm_probe.used >> k & 1u;
            minus = ebm_probe.number[k] < 0;
            v[0] = minus ? 0u - (u32)ebm_probe.number[k] : (u32)ebm_probe.number[k];
        }
        if (!used) continue;
        u32 needs = 3u + minus; /* space, letter, digit */
        for (u32 j = 0u; j < n; ++j) {
            needs += 2u; /* = or a comma, and the first digit */
            for (u32 rest = v[j]; rest > 9u; rest /= 10u) ++needs;
        }
        if (needs > left) break;
        if (left == 53u) text("PROBE");
        left -= needs;
        put(' ');
        put("sgd"[i / EBM_PROBE_SLOTS]);
        if (i < 2u * EBM_PROBE_SLOTS) put((u8)('0' + k));
        for (u32 j = 0u; j < n; ++j) {
            put(j ? ',' : '=');
            if (minus) put('-');
            number(v[j]);
        }
    }
    ebm_probe.next = i > 2u * EBM_PROBE_SLOTS ? 0u : i;
    if (left < 53u) newline();
}
#endif

#endif
