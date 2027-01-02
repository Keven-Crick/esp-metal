/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Streams and bursts of ESP32-S3 and ESP32-C6, behind ebm_radio.h. It has no registers: the samples come from the ring in radio_capture.c.
 *
 * 16 million samples arrive each second. That leaves 10 CPU cycles for each on the ESP32-C6 and 15 on the ESP32-S3. So I and Q stay together in one word as long as
 * possible, and one addition adds both. ORDER_SPREAD makes the room for that: I in bits 9:0 and Q in bits 27:18. From there on a word is one number, I + 2^18 * Q, and
 * sums and differences of such numbers are right for both as long as neither outgrows its bits. */
#include "radio_internal.h"

#define CHUNK  1024u        /* samples that a stream takes at once, 64 us. The ring is a multiple of it */
#define PART   128u         /* and after so many of them it calls service() */
#define PIECE  192u         /* the same for a burst: a multiple of the 4, 8 or 12 samples that make one word */
#define BOTH   0x0FFC03FFu  /* I and Q in ORDER_SPREAD */
#define MIDDLE 0x08000200u  /* flips both signs. Then I and Q are 512 more than they were, and never negative */

RADIO_INLINE void serve(const ebm_radio_t *r) { if (r->service) r->service(r->context); }

/* ---- Samples from the ring ---- */

static struct {
    u64 at;                 /* the next one to take, counted as in radio_ring */
    u32 breaks, restarts;   /* of the ring, as far as they are dealt with */
    u32 together[PIECE];    /* samples from both sides of a border */
} from;

static void copy(u32 *to, u64 n, u32 count)
{
    const volatile u32 *const bank = BANK(radio_ring.bank ^ 1u);
    for (u32 k = 0u; k < count; ++k) to[k] = bank[((u32)n + k) % RADIO_RING];
}

/* The next samples in one piece. Most are in one piece already, in the bank of the CPU. EBM_RADIO_LOST: some are missing in front of that bank. */
static int take(ebm_radio_t *r, u32 count, const u32 **samples)
{
    const radio_ring_t *const g = &radio_ring;
    while (from.at + count > g->end) { /* this also passes over everything in front of a start in the future */
        const u32 rest = from.at < g->end ? (u32)(g->end - from.at) : 0u;
        copy(from.together, from.at, rest);
        const int result = radio_ring_next(r);
        if (result != EBM_RADIO_OK) return result;
        if (g->breaks != from.breaks || g->restarts != from.restarts || g->begin > from.at + rest) return EBM_RADIO_LOST;
        if (rest) {
            copy(&from.together[rest], from.at + rest, count - rest);
            *samples = from.together;
            from.at += count;
            return EBM_RADIO_OK;
        }
    }
    const u32 k = (u32)from.at % RADIO_RING;
    *samples = from.together;
    if (k + count > RADIO_RING) copy(from.together, from.at, count);
    else *samples = (const u32 *)(uptr)&BANK(g->bank ^ 1u)[k];
    __asm__ volatile("" ::: "memory"); /* the capture unit has written there, which the compiler can't know */
    from.at += count;
    return EBM_RADIO_OK;
}

static int ring_start(ebm_radio_t *r, u32 order)
{
    int result = radio_temperature(r, 1);
    if (result != EBM_RADIO_OK) return radio_dead(r, result);
    result = radio_ring_start(r, order);
    from.breaks = from.restarts = 0u;
    from.at = radio_ring.end + CHUNK; /* the first change of the bank takes effect a few samples late */
    return result;
}

/* ---- Bursts ----
 * Each of these turns PIECE samples into words. For 4 bits they keep the upper ones and cut the rest off: a value v stands for v to v + 1, in steps of 64 of the
 * converter. */

RADIO_INLINE u32 both(u32 v) { return (v & BOTH) ^ MIDDLE; }
#define ALONE static __attribute__((noinline)) /* inside a larger function, these loops would have to keep half of their constants on the stack */

ALONE void as_they_are(const u32 *x, u32 *to) { for (u32 n = 0u; n < PIECE; ++n) to[n] = x[n]; }

ALONE void all(const u32 *x, u32 *to)
{
    for (u32 n = 0u; n < PIECE; n += 4u) {
        const u32 a = x[n], b = x[n + 1u], c = x[n + 2u], d = x[n + 3u];
        *to++ = (a >> 6 & 0xFu) | (a >> 20 & 0xF0u) | (b << 2 & 0xF00u) | (b >> 12 & 0xF000u) | (c << 10 & 0xF0000u) | (c >> 4 & 0xF00000u) |
                (d << 18 & 0xF000000u) | (d << 4 & 0xF0000000u);
    }
}

static u32 before; /* what the last samples give to the next sum */

/* Weights 1, 2, 1. A sum is 2048 more than it should be and has 12 bits. */
ALONE void every_second(const u32 *x, u32 *to)
{
    u32 s = before;
    for (u32 n = 0u; n < PIECE; n += 8u) {
        u32 w = 0u;
#pragma GCC unroll 4
        for (u32 k = 0u; k < 4u; ++k) {
            const u32 a = both(x[n + 2u * k]), b = both(x[n + 2u * k + 1u]), sum = s + 2u * a + b;
            s = b;
            w |= ((sum >> 8 & 0xFu) | (sum >> 22 & 0xF0u)) << 8u * k;
        }
        *to++ = w ^ 0x88888888u;
    }
    before = s;
}

/* Weights 1, 2, 2, 2, 1. A sum is 4096 more than it should be and has 13 bits. */
ALONE void every_third(const u32 *x, u32 *to)
{
    u32 s = before;
    for (u32 n = 0u; n < PIECE; n += 12u) {
        u32 w = 0u;
#pragma GCC unroll 4
        for (u32 k = 0u; k < 4u; ++k) {
            const u32 a = both(x[n + 3u * k]), b = both(x[n + 3u * k + 1u]), c = both(x[n + 3u * k + 2u]), sum = s + 2u * (a + b) + c;
            s = b + 2u * c;
            w |= ((sum >> 9 & 0xFu) | (sum >> 23 & 0xF0u)) << 8u * k;
        }
        *to++ = w ^ 0x88888888u;
    }
    before = s;
}

enum { AS_THEY_ARE, ALL, EVERY_SECOND, EVERY_THIRD, SNAPSHOT };
static const struct { u32 rate_hz; u8 bits, how; u16 words; u32 rate; } bursts[] = { /* words: that PIECE samples make */
    { 16000000u, 4u, ALL, 48u, 0u }, { 8000000u, 4u, EVERY_SECOND, 24u, 0u }, { 5333333u, 4u, EVERY_THIRD, 16u, 0u }, { 16000000u, 10u, AS_THEY_ARE, 192u, 0u },
    { 80000000u, 10u, SNAPSHOT, 0u, RATE_80 }, { 40000000u, 10u, SNAPSHOT, 0u, RATE_40 },
#if defined(C6)
    { 26666667u, 10u, SNAPSHOT, 0u, RATE_27 },
#endif
};

static void turn_into_words(u32 how, const u32 *x, u32 *to)
{
    if (how == ALL) all(x, to);
    else if (how == EVERY_SECOND) every_second(x, to);
    else if (how == EVERY_THIRD) every_third(x, to);
    else as_they_are(x, to);
}

static struct { const ebm_radio_piece_t *piece; u32 *at; u32 room; } out; /* room: words */

static void put_words(const u32 *x, u32 count)
{
    while (count) {
        if (!out.room) { out.at = out.piece->at; out.room = out.piece->bytes / 4u; ++out.piece; continue; }
        *out.at++ = *x++;
        --out.room;
        --count;
    }
}

/* Samples in which I or Q is at an end of its range. */
static u32 ends(u32 w, u32 bits)
{
    if (bits != 4u) {
        const u32 i = (w + 512u) & 1023u, q = ((w >> 10) + 512u) & 1023u; /* the converter stops at -507 and 506 */
        return i - 7u > 1010u || q - 7u > 1010u;
    }
    const u32 v = w ^ (w >> 3 & 0x11111111u) * 7u, m = ((v & 0x77777777u) + 0x11111111u) & 0x88888888u; /* bit 3 of each value: it is -8 or 7 */
    return ((m | m >> 4) >> 3 & 0x01010101u) * 0x01010101u >> 24;
}

#define SOONEST 5000u /* ticks that it takes until samples can be kept */

int ebm_radio_burst(ebm_radio_t *r, const ebm_radio_burst_t *what, ebm_radio_block_t *info)
{
    u32 f = 0u, room = 0u, spare[PIECE];
    const u32 *x = spare;
    if (!r || r->state != RADIO_TUNED) return EBM_RADIO_BUSY;
    if (!what || !what->to) return EBM_RADIO_RANGE;
    while (f < sizeof bursts / sizeof *bursts && (bursts[f].rate_hz != what->rate_hz || bursts[f].bits != what->bits)) ++f;
    if (f == sizeof bursts / sizeof *bursts) return EBM_RADIO_RANGE;
    const u32 how = bursts[f].how, in_word = what->bits == 4u ? 4u : 1u;
    for (u32 k = 0u; k < what->pieces; ++k) {
        if (!what->to[k].at || ((u32)(uptr)what->to[k].at | what->to[k].bytes) % 4u) return EBM_RADIO_RANGE;
        room += what->to[k].bytes / 4u;
    }
    if (how == SNAPSHOT && !what->samples && room > RADIO_RING) room = RADIO_RING;
    const u32 words = what->samples ? what->samples / in_word : room;
    if (!words || what->samples % in_word || (how == SNAPSHOT && words > RADIO_RING)) return EBM_RADIO_RANGE;
    if (words > room) return EBM_RADIO_MEMORY;
    if ((how == EVERY_SECOND || how == EVERY_THIRD) && (r->if_hz > 100000 || r->if_hz < -100000)) return EBM_RADIO_RANGE; /* they keep what lies around the oscillator */
    const u64 start = what->when ? r->opened + what->when : 0u;
    if (start && start < radio_now() + SOONEST) return EBM_RADIO_RANGE;
    while (start && start > radio_now() + SOONEST) serve(r);

    int result = radio_tx_check(r);
    if (result != EBM_RADIO_OK) return result;
    u32 done = 0u, clipped = 0u;
    u64 first = 0u;
    out.piece = what->to;
    out.room = 0u;
    if (how == SNAPSHOT) {
        result = radio_temperature(r, 1);
        if (result != EBM_RADIO_OK) return radio_dead(r, result);
        while (start && start > radio_now() + 160u) {} /* the unit can be ready within 10 us, and then waits for its time */
        result = radio_snapshot(0u, words, bursts[f].rate, ORDER_PLAIN, start);
        first = radio_ring.zero;
        for (const volatile u32 *const at = BANK(0u); done < words; ++done) { const u32 v = at[done]; put_words(&v, 1u); }
    } else {
        const u32 each = bursts[f].words;
        result = ring_start(r, how == AS_THEY_ARE ? ORDER_PLAIN : ORDER_SPREAD);
        if (result != EBM_RADIO_OK) return result;
        if (start) {
            if (start < radio_ring.zero + from.at + PIECE) { radio_capture_off(); return EBM_RADIO_LOST; } /* service() has taken too long */
            from.at = start - radio_ring.zero - PIECE;
        }
        result = take(r, PIECE, &x); /* for the filters, which look back */
        if (result == EBM_RADIO_OK) turn_into_words(how, x, spare);
        first = radio_ring.zero + from.at;
        while (result == EBM_RADIO_OK && done < words) {
            result = take(r, PIECE, &x);
            if (result != EBM_RADIO_OK) break;
            const u32 wanted = words - done < each ? words - done : each;
            if (out.room >= each && wanted == each) {
                turn_into_words(how, x, out.at);
                out.at += each;
                out.room -= each;
            } else {
                turn_into_words(how, x, spare);
                put_words(spare, wanted);
            }
            done += wanted;
        }
        radio_capture_off();
    }
    if (result != EBM_RADIO_OK) return result;
    if ((result = radio_tx_check(r)) != EBM_RADIO_OK) return result;
    if (info) {
        for (u32 k = 0u, left = words; left; ++k)
            for (u32 n = 0u; left && n < what->to[k].bytes / 4u; ++n, --left) clipped += ends(((const u32 *)what->to[k].at)[n], what->bits);
        info->first = first - r->opened;
        info->lost = 0u;
        info->samples = words * in_word;
        info->rate_hz = what->rate_hz;
        info->bits = what->bits;
        info->if_hz = r->if_hz;
        info->flags = r->flags;
        info->clipped = clipped;
    }
    return EBM_RADIO_OK;
}

/* ---- Streams ----
 * The oscillator sits 4 MHz beside the signal, a quarter of the sample rate. So bringing the signal to 0 Hz only means turning each sample by a quarter more than the one
 * before, which exchanges I and Q and changes signs, but needs no multiplication. Then come filters that each keep every second sample or fewer:
 *
 *   16 to 2 MS/s      12 taps: 1 1 1 1 2 2 2 2 1 1 1 1
 *   2 to 1 MS/s       4 taps: 1 3 3 1
 *   1 MS/s to 500     7 taps: -3 0 19 32 19 0 -3 for 250 kS/s, and 15 for 500 kS/s: -3 0 6 0 -12 0 40 64 40 and so on
 *   500 to 250        19 taps, every other one 0
 *
 * All but the last handle I and Q in one word. That leaves 16 bits for each, so after the second filter a step is one step of the converter, and 2 for 500 kS/s. Noise is
 * larger than that.
 *
 * The first filter takes most of the time, and the ESP32-C6 has little. So it subtracts two samples first and takes away only once what lies between I and Q. That saves 16
 * of 93 instructions for 16 samples, but it leaves 10 bits for the difference, from -512 to 511. So everything in front of the filter together may reach 255 steps of the
 * converter, half its range. With more, a sum is wrong by 1024. loud() looks for that.
 *
 * Calculated: with 250 kS/s the middle 200 kHz are flat within 0.5 dB, and with 500 kS/s the middle 400 kHz within 1.9 dB. Signals from elsewhere that end up there are
 * at least 39 and 34 dB down. The exceptions lie 4 and 8 MHz away from the tuned frequency, with at least 31 and 26 dB. tests/test_radio_unified.c measures this. */

#define BYTES (CHUNK / 32u) /* that a chunk makes, in both formats: 32 */
typedef struct { i16 i, q; } pair_t; /* 64 times the values of the converter */

static struct {
    u32 bits, rate_hz, by, delay; /* by: 16 MS/s are 2^by times as many. delay: of all filters, in raw samples */
    u32 shift, clipped;
    i32 mirror, if_hz;            /* mirror: 0 or -1 */
    int above;                    /* the signal is at +4 MHz in the raw samples, not at -4 */
    u64 hole;                     /* raw samples missing in front of from.at that nobody was told about yet */
    i32 even, odd;                /* of the last 4 raw samples */
    i32 p, q;                     /* the last two samples at 2 MS/s */
    u32 a[13u + CHUNK / 16u];     /* at 1 MS/s: what the filters look back to, and a chunk. I + 2^16 * Q */
    u32 middle;                   /* takes away from a sum of them what the filters so far have added, in both halves */
    pair_t b[17u + CHUNK / 32u];  /* at 500 kS/s */
} s;

/* The difference of two samples, 512 more than it is, so never negative. I takes a borrow from Q along in half of all cases, which makes Q half a step less on average. */
RADIO_INLINE i32 minus(u32 a, u32 b) { return (i32)(((a - b) & BOTH) ^ MIDDLE); }

/* Does the difference of these two need more than 10 bits? With 512 more, both halves have to lie between 0 and 1023. */
RADIO_INLINE u32 loud(u32 a, u32 b) { return (both(a) - both(b) + MIDDLE) & ~BOTH; }

/* 8 raw samples to one at 2 MS/s, in words of I + 2^15 * Q.
 * The signal at +4 MHz turns by a quarter with each sample. Turned back, 4 samples add up to (x0 - x2) - j (x1 - x3). -j * (I + jQ) is Q - jI, so that exchanges the two
 * halves of a word. A half reaches 4 * 1023 at most, and the sum of two 8184, which fits the 14 bits that Q has. */
RADIO_INLINE i32 eighth(const u32 *x, i32 *even, i32 *odd, int above)
{
    const i32 a = minus(x[0], x[2]), b = minus(x[4], x[6]), c = minus(x[1], x[3]), d = minus(x[5], x[7]);
    const i32 e = *even + 2 * a + b, o = *odd + 2 * c + d, turned = (o >> 18) - (i32)((u32)o << 18);
    *even = b;
    *odd = d;
    return (above ? e + turned : e - turned) >> 3;
}

/* coarse: how many bits to drop from the values of the converter. */
RADIO_INLINE void to_1m(const ebm_radio_t *r, const u32 *x, u32 count, u32 *to, int above, u32 coarse)
{
    i32 even = s.even, odd = s.odd, p = s.p, q = s.q;
    s.clipped += (loud(x[0], x[2]) | loud(x[count - 3u], x[count - 1u])) != 0u;
    while (count) {
        const u32 part = count < PART ? count : PART, *const end = x + part;
        for (; x != end; x += 16) {
            const i32 u = eighth(x, &even, &odd, above), v = eighth(x + 8, &even, &odd, above), sum = p + 3 * (q + u) + v;
            *to++ = ((u32)(sum >> (22u + coarse)) << 16) + (u32)((i32)((u32)sum << 17) >> (21u + coarse));
            p = u;
            q = v;
        }
        count -= part;
        serve(r);
    }
    s.even = even;
    s.odd = odd;
    s.p = p;
    s.q = q;
}

/* For the signal above the oscillator and below it, and for both formats. ALONE, because otherwise one of them runs out of registers. */
ALONE void above_8(const ebm_radio_t *r, const u32 *x, u32 count, u32 *to) { to_1m(r, x, count, to, 1, 0u); }
ALONE void below_8(const ebm_radio_t *r, const u32 *x, u32 count, u32 *to) { to_1m(r, x, count, to, 0, 0u); }
ALONE void above_4(const ebm_radio_t *r, const u32 *x, u32 count, u32 *to) { to_1m(r, x, count, to, 1, 1u); }
ALONE void below_4(const ebm_radio_t *r, const u32 *x, u32 count, u32 *to) { to_1m(r, x, count, to, 0, 1u); }

/* They come out with a constant part: 512 more for each difference, and half a step less for each time that something was cut off. It ends up in I if the signal is above
 * the oscillator, and otherwise in Q. Here it is, times what the next filter adds up to, which then takes it away. tests/test_radio_unified.c measures what is left. */
#define MIDDLE_OF(i, q) ((u32)(i) + ((u32)(q) << 16))
#define MIDDLE_8_ABOVE  MIDDLE_OF(-16332, 40)
#define MIDDLE_8_BELOW  MIDDLE_OF(36, -16344)
#define MIDDLE_4_ABOVE  MIDDLE_OF(-16045, 71)
#define MIDDLE_4_BELOW  MIDDLE_OF(67, -16057)

/* The next chunk at 1 MS/s. Almost all samples are taken from where they lie. Only where the bank changes, 16 come from both sides of the border and are copied. */
static int first_filters(ebm_radio_t *r)
{
    const radio_ring_t *const g = &radio_ring;
    for (u32 n = 0u; n < CHUNK;) {
        const u32 here = from.at < g->end ? (u32)(g->end - from.at) & ~15u : 0u, count = !here ? 16u : here < CHUNK - n ? here : CHUNK - n;
        const u32 *x;
        const int result = take(r, count, &x);
        if (result != EBM_RADIO_OK) return result;
        if (s.bits == 8u) (s.above ? above_8 : below_8)(r, x, count, &s.a[5u + n / 16u]);
        else (s.above ? above_4 : below_4)(r, x, count, &s.a[13u + n / 16u]);
        n += count;
    }
    return EBM_RADIO_OK;
}

/* Left alone, the compiler makes a multiplication by a constant of shifts and sums, which takes longer on both chips. */
#define HIDE(v) __asm__("" : "+r"(v))

/* 19 taps, of which every other one is 0. h: the others, from the end to the middle. The middle one is 1024, and all together are 2070. */
RADIO_INLINE i32 last_filter(const i16 *x, const i32 *h)
{
    i32 sum = 1024 * x[18];
#pragma GCC unroll 5
    for (u32 k = 0u; k < 5u; ++k) sum += h[k] * (x[4u * k] + x[4u * (9u - k)]);
    return sum;
}

RADIO_INLINE i32 within(i32 v, i32 most)
{
    if ((u32)(v + most + 1) <= 2u * (u32)most + 1u) return v;
    ++s.clipped;
    return v < 0 ? -most - 1 : most;
}

ALONE void last_8(const ebm_radio_t *r, u8 *to)
{
    const u32 shift = s.shift, middle = s.middle;
    const i32 mirror = s.mirror;
    i32 h[5] = { 28, -49, 95, -195, 644 };
    u32 near_ = 19u, far = 3u;
#pragma GCC unroll 5
    for (u32 k = 0u; k < 5u; ++k) HIDE(h[k]);
    HIDE(near_);
    HIDE(far);
    for (u32 n = 0u; n < CHUNK / 32u; ++n) { /* at most 255 * 76 */
        const u32 *const a = &s.a[2u * n], sum = 32u * a[3] + near_ * (a[2] + a[4]) - far * (a[0] + a[6]) + middle;
        s.b[17u + n].i = (i16)sum;
        s.b[17u + n].q = (i16)(sum >> 16);
    }
    serve(r);
    for (u32 n = 0u; n < CHUNK / 32u; n += 2u) { /* a byte b stands for b - 127.5, so turning all bits round changes the sign */
        if (n == CHUNK / 64u) serve(r);
        *to++ = (u8)(within(last_filter(&s.b[n].i, h) >> shift, 127) + 128);
        *to++ = (u8)((within((last_filter(&s.b[n].q, h) + 1035) >> shift, 127) + 128) ^ mirror); /* half a step for the line with sum >> 16 */
    }
#pragma GCC unroll 17
    for (u32 n = 0u; n < 17u; ++n) s.b[n] = s.b[n + CHUNK / 32u];
#pragma GCC unroll 5
    for (u32 n = 0u; n < 5u; ++n) s.a[n] = s.a[n + CHUNK / 16u];
}

ALONE void last_4(const ebm_radio_t *r, u8 *to)
{
    const u32 shift = s.shift, middle = s.middle;
    const i32 mirror = s.mirror, half = 1 << (shift - 1u);
    u32 c0 = 3u, c1 = 6u, c2 = 12u, c3 = 40u;
    HIDE(c0);
    HIDE(c1);
    HIDE(c2);
    HIDE(c3);
    for (u32 n = 0u; n < CHUNK / 16u; n += 2u) { /* at most 128 * 186 */
        if (n == CHUNK / 32u) serve(r);
        const u32 *const a = &s.a[n], sum = 64u * a[7] + c3 * (a[6] + a[8]) - c2 * (a[4] + a[10]) + c1 * (a[2] + a[12]) - c0 * (a[0] + a[14]) + middle;
        const i32 i = (i32)(sum << 16) >> 16, q = (((i32)(sum + 0x8000u) >> 16) ^ mirror) - mirror;
        *to++ = (u8)((within((i + half) >> shift, 7) & 15) | (within((q + half) >> shift, 7) & 15) << 4);
    }
#pragma GCC unroll 13
    for (u32 n = 0u; n < 13u; ++n) s.a[n] = s.a[n + CHUNK / 16u];
}

static void last_filters(const ebm_radio_t *r, u8 *to) { if (s.bits == 8u) last_8(r, to); else last_4(r, to); }

int ebm_radio_stream_start(ebm_radio_t *r, u32 rate_hz, u32 bits)
{
    u8 spare[BYTES];
    if (!r || r->state != RADIO_TUNED) return EBM_RADIO_BUSY;
    const i32 off = r->if_hz > 0 ? r->if_hz - RADIO_IF_HZ : r->if_hz + RADIO_IF_HZ;
    if (!(rate_hz == 250000u && bits == 8u) && !(rate_hz == 500000u && bits == 4u)) return EBM_RADIO_RANGE;
    if (off > 50000 || off < -50000 || r->louder < -2 || r->louder > 6) return EBM_RADIO_RANGE;
    int result = radio_tx_check(r);
    if (result != EBM_RADIO_OK) return result;
    for (u32 n = 0u; n < sizeof s; ++n) ((u8 *)&s)[n] = 0u;
    s.bits = bits;
    s.rate_hz = rate_hz;
    s.by = bits == 8u ? 6u : 5u;
    s.delay = bits == 8u ? 290u : 98u;
    s.shift = (u32)((bits == 8u ? 17 : 8) - r->louder); /* 1 or 4 steps of the converter are 1 step of the result */
    s.above = r->if_hz > 0;
    s.middle = bits == 8u ? (s.above ? MIDDLE_8_ABOVE : MIDDLE_8_BELOW) : s.above ? MIDDLE_4_ABOVE : MIDDLE_4_BELOW;
    s.mirror = r->flags & EBM_RADIO_CONJUGATE ? -1 : 0;
    s.if_hz = s.mirror ? -off : off;
    r->service_cycles = 0u;
    result = ring_start(r, ORDER_SPREAD);
    if (result == EBM_RADIO_OK) result = first_filters(r);
    if (result == EBM_RADIO_OK) last_filters(r, spare); /* then the filters are full, because together they look back 708 samples */
    s.clipped = 0u;
    if (result == EBM_RADIO_OK) r->state = RADIO_STREAMING;
    else radio_capture_off();
    return result;
}

int ebm_radio_stream_read(ebm_radio_t *r, void *to, u32 bytes, u32 timeout_us, ebm_radio_block_t *info)
{
    const radio_ring_t *const g = &radio_ring;
    u32 done = 0u;
    if (!r || r->state != RADIO_STREAMING) return EBM_RADIO_BUSY;
    if (!to || !bytes || bytes % BYTES || bytes > 0x40000000u) return EBM_RADIO_RANGE;
    const u64 until = radio_now() + (u64)timeout_us * 16u;
    u64 first = from.at, later = 0u;
    while (done < bytes) {
        const u64 chunk = from.at;
        if (chunk + CHUNK > g->end && g->zero + g->due > until) break; /* the next samples come too late */
        const int result = first_filters(r);
        if (result == EBM_RADIO_LOST) {
            u64 next = (g->begin + CHUNK - 1u) & ~(u64)(CHUNK - 1u);
            if (next < chunk + CHUNK) next = chunk + CHUNK; /* the banks did not fit together, and nobody knows by how much */
            const u64 missing = next - chunk;
            from.at = next;
            from.breaks = g->breaks;
            from.restarts = g->restarts;
            if (done) { later = missing; break; } /* a block has no holes inside */
            s.hole += missing;
            first = next;
            continue;
        }
        if (result != EBM_RADIO_OK) return result;
        last_filters(r, (u8 *)to + done);
        done += BYTES;
        serve(r);
    }
    if (!done) return 0;
    if (info) {
        info->first = g->zero + first - s.delay - r->opened;
        info->lost = s.hole >> s.by;
        info->samples = s.bits == 8u ? done / 2u : done;
        info->rate_hz = s.rate_hz;
        info->bits = s.bits;
        info->if_hz = s.if_hz;
        info->flags = r->flags & ~(u32)EBM_RADIO_CONJUGATE;
        info->clipped = s.clipped;
    }
    s.hole = later;
    s.clipped = 0u;
    return (int)done;
}

int ebm_radio_stream_stop(ebm_radio_t *r)
{
    if (!r || r->state != RADIO_STREAMING) return EBM_RADIO_BUSY;
    radio_capture_off();
    r->state = RADIO_TUNED;
    return radio_tx_check(r);
}
