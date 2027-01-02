/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Samples of ESP32-S3 and ESP32-C6, behind ebm_radio.h.
 *
 * Both chips have a unit that copies the values of the receiver's converter into memory, one word for each. Espressif uses it for tests and does not describe it. What
 * its registers do was measured by h0m3us3r (eSpDR, 0BSD), simantic-dev (esp-open-radio, MIT) and others, and came here through a hardware specification. The code is
 * our own.
 *
 * The unit writes a ring of 16,384 words, over and over, into one of two banks of memory. While a bank belongs to the unit, the CPU can't use it. Giving the unit the
 * other bank does not stop it: it goes on there, at the same place of the ring. A few words that were already on their way still land in the old bank, so nobody knows
 * in advance where exactly it changed. So markers lie in both banks around that place. Where they end, the samples begin, and if the two banks don't fit together, that
 * counts as a break. */
#include "radio_internal.h"

#define TRIGGER   (1u << 19)
#define ON        (1u << 31)

radio_ring_t radio_ring;
#if defined(C6)
u32 radio_first_block = 2u;
#endif

#if defined(EBM_HOST)
extern u32 radio_host_stack_top;
#define STACK_TOP radio_host_stack_top
#else
extern u8 _stack_top[];
#define STACK_TOP ((u32)(uptr)_stack_top)
#endif

int radio_memory(void)
{
#if defined(C6)
    radio_first_block = STACK_TOP > 0x40820000u ? 2u : 1u;
#endif
    return STACK_TOP <= BANK_BASE(0u);
}

/* ---- Time ---- */

void radio_timer_on(void)
{
#if defined(S3)
    set_bits(0x600C0018u, 1u << 29);
    clear_bits(0x600C0020u, 1u << 29);
#else
    put_bits(0x60096054u, 3u, 1u);
    put_bits(0x60096058u, 1u << 22 | 1u << 20, 1u << 22); /* from the crystal */
#endif
    put_bits(TIMER, 1u << 31 | 1u << 30 | 1u << 28 | 1u << 27, 1u << 31 | 1u << 30);
}

/* The timer counts 16 MHz from the same crystal as everything else here. So one tick is one sample at 16 MS/s, for ever. */
u64 radio_now(void)
{
    const u32 t = cycles();
    WR(TIMER + 4u, 3u << 29); /* drop the last reading and take a new one */
    while (!(RD(TIMER + 4u) & 1u << 29) && cycles() - t < CPU_MHZ * 100u) {}
    const u32 high = RD(TIMER + 0x40u) & 0xFFFFFu;
    return (u64)high << 32 | RD(TIMER + 0x44u);
}

/* ---- Capture unit ---- */

static void give(u32 banks) { put_bits(CAPTURE_OWNER, OWNER_MASK, banks); }

void radio_capture_off(void)
{
    WR(CAPTURE, 0u);
    delay_us(2u); /* for the words on their way */
    give(0u);
}

/* A trigger starts a capture. But the ring runs from the moment the unit is on, and a trigger ends it: probably it is made for a look at what came before an event. On an
 * ESP32-S3 the ring stopped after 2 words, which is how long the trigger took to come. */
void radio_capture_on(u32 k, u32 config, u32 order, u64 when)
{
    radio_capture_off();
#if defined(C6)
    put_bits(CAPTURE_ORDER, 0xFFFFFFu, order);
    set_bits(CAPTURE_AT, 15u << 15); /* only this program triggers it */
#else
    WR(CAPTURE_ORDER, order);
#endif
    give(OWNER_BANK(k));
    WR(CAPTURE, config | CAPTURE_DONE); /* resets it */
    WR(CAPTURE, config);
    WR(CAPTURE, config | ON);
    if ((config & CAPTURE_RING) == CAPTURE_RING) return;
    if (when) {
        const u32 t = cycles();
        const u64 now = radio_now();
        while (when > now && cycles() - t < (u32)(when - now) * TICK_CYCLES) {}
    }
    WR(CAPTURE, config | ON | TRIGGER);
    WR(CAPTURE, config | ON);
    radio_ring.zero = radio_now();
}

/* The unit writes from the first word to the last. So if the last one has changed, all of them have. */
int radio_snapshot(u32 k, u32 n, u32 rate, u32 order, u64 when)
{
    volatile u32 *const at = BANK(k);
    if (!n || n > RADIO_RING) return EBM_RADIO_RANGE;
    radio_capture_off();
    at[n - 1u] = RADIO_MARKER;
    radio_capture_on(k, n | rate, order, when);
    const u32 t = cycles(), longest = n * TICK_CYCLES + 200u * CPU_MHZ;
    int done = 0;
    while (!done && cycles() - t < longest) done = (RD(CAPTURE) & CAPTURE_DONE) != 0u;
    radio_capture_off();
    return done && at[n - 1u] != RADIO_MARKER ? EBM_RADIO_OK : EBM_RADIO_NO_DATA;
}

/* ---- What is in them ---- */

static i32 tenth_bit(u32 v) { return (i32)((v & 1023u) ^ 512u) - 512; } /* 10 bits with a sign */
static u32 over(i32 v, u32 n) { return radio_div((u64)(v < 0 ? 0u - (u32)v : (u32)v) << 16, n); } /* |v| / n with 16 bits behind the point */

/* The mean of a * b without the means of both, in 1/16. */
static i32 spread(i64 sum, u32 n, i32 mean_a, i32 mean_b)
{
    const u32 all = radio_div((u64)(sum < 0 ? -sum : sum) << 8, n);
    const i64 v = (sum < 0 ? -(i64)all : (i64)all) - (((i64)mean_a * mean_b) >> 24);
    return (i32)((v + 8) >> 4);
}

void radio_level(const volatile u32 *at, u32 n, radio_level_t *out)
{
    i32 sum_i = 0, sum_q = 0, peak = 0;
    i64 ii = 0, qq = 0, iq = 0;
    out->zeros = out->markers = 0u;
    for (u32 k = 0u; k < n; ++k) {
        const u32 v = at[k];
        const i32 i = tenth_bit(v), q = tenth_bit(v >> 10);
        out->zeros += !v;
        out->markers += v == RADIO_MARKER;
        sum_i += i;
        sum_q += q;
        ii += i * i;
        qq += q * q;
        iq += i * q;
        if (i > peak) peak = i; else if (-i > peak) peak = -i;
        if (q > peak) peak = q; else if (-q > peak) peak = -q;
    }
    const i32 mean_i = sum_i < 0 ? -(i32)over(sum_i, n) : (i32)over(sum_i, n), mean_q = sum_q < 0 ? -(i32)over(sum_q, n) : (i32)over(sum_q, n);
    const i32 power_i = spread(ii, n, mean_i, mean_i), power_q = spread(qq, n, mean_q, mean_q);
    out->dc_i = (mean_i + 2048) >> 12;
    out->dc_q = (mean_q + 2048) >> 12;
    out->power_i = power_i < 0 ? 0u : (u32)power_i;
    out->power_q = power_q < 0 ? 0u : (u32)power_q;
    out->cross = spread(iq, n, mean_i, mean_q);
    out->peak = peak;
}

/* ---- The constant part ----
 * The receiver's own oscillator leaks into its first amplifier and comes out as a constant part of I and Q. It changes with gain and frequency, and can be larger than
 * the range of the converter. Four DACs take it away again, one pair (PBUS groups 2 and 3) in front of the last amplifiers and one behind them. On an ESP32-S3 at gain 66,
 * one code of the first pair moves the output by about 100 steps of the converter, and one of the second pair by 13. So the first finds the place and the second the
 * rest. At the end of its range the converter still tells which way to go, and successive approximation needs no more. */

#define LOOK 1024u /* samples for each step, 64 us */
#define SMALL 1024 /* in 1/16 of a step of the converter: so much may be left, an eighth of its range */

static int look(ebm_radio_t *r, u32 pair, i32 a, i32 b, i32 mean[2])
{
    const volatile u32 *const at = BANK(0u);
    u32 *const dc = &r->dc[2u * pair];
    i32 i = 0, q = 0;
    dc[0] = (u32)a;
    dc[1] = (u32)b;
    if (!radio_pbus(2u, 1u + pair, dc[0]) || !radio_pbus(3u, 1u + pair, dc[1])) return EBM_RADIO_BUS;
    delay_us(20u);
    const int result = radio_snapshot(0u, LOOK, RATE_16, ORDER_PLAIN, 0u);
    for (u32 k = 0u; k < LOOK; ++k) {
        const u32 v = at[k];
        i += tenth_bit(v);
        q += tenth_bit(v >> 10);
    }
    mean[0] = (i + (i32)LOOK / 32) >> 6;
    mean[1] = (q + (i32)LOOK / 32) >> 6;
    return result;
}

static i32 distance(i32 a, i32 b) { return a < b ? b - a : a - b; }
static i32 code(i32 v) { return v < 0 ? 0 : v > 511 ? 511 : v; }

/* Which DAC of a pair moves I, and which way, is measured first. Each also moves the other one's output by a few percent. So most steps come twice, to make up for what
 * the other DAC has changed since. */
static int approach(ebm_radio_t *r, u32 pair, u32 first_step)
{
    static const u8 steps[] = { 128u, 64u, 32u, 32u, 16u, 16u, 8u, 8u, 4u, 4u, 2u, 2u, 1u, 1u };
    i32 low[2], a_up[2], b_up[2], mean[2], a = 256, b = 256;
    int result = look(r, pair, 0, 0, low);
    if (result == EBM_RADIO_OK) result = look(r, pair, 511, 0, a_up);
    if (result == EBM_RADIO_OK) result = look(r, pair, 0, 511, b_up);
    const int crossed = distance(a_up[1], low[1]) + distance(b_up[0], low[0]) > distance(a_up[0], low[0]) + distance(b_up[1], low[1]); /* a moves Q */
    const int a_down = a_up[crossed] < low[crossed], b_down = b_up[!crossed] < low[!crossed];
    for (u32 k = 0u; k < sizeof steps && result == EBM_RADIO_OK; ++k) {
        if (steps[k] > first_step) continue;
        result = look(r, pair, a, b, mean);
        a = code((mean[crossed] < 0) != a_down ? a + steps[k] : a - steps[k]);
        b = code((mean[!crossed] < 0) != b_down ? b + steps[k] : b - steps[k]);
    }
    return result == EBM_RADIO_OK ? look(r, pair, a, b, r->dc_left) : result;
}

/* Did something fill the range of the converter during the last look? */
static int filled(void)
{
    const volatile u32 *const at = BANK(0u);
    u32 ends = 0u;
    for (u32 k = 0u; k < LOOK; ++k) {
        const u32 v = at[k];
        const i32 i = tenth_bit(v), q = tenth_bit(v >> 10);
        ends += i > 500 || i < -500 || q > 500 || q < -500;
    }
    return ends > LOOK / 4u;
}

/* A transmitter near by that begins to send meanwhile shifts the constant part as well. Then the search ends beside the right place, and afterwards the receiver would be
 * deaf. With an access point in the same room, 17 of 1,000 searches ended like that. So what is left has to be small, and measured while nothing filled the range. A beacon
 * lasts 2 ms and the search about 4, so one of the next tries is free of it. If none is, the last one stays, and what is left shows in the report. */
int radio_null_dc(ebm_radio_t *r)
{
    for (u32 tries = 0u; tries < 4u; ++tries) {
        r->priv[RADIO_AGAIN] += tries != 0u;
        r->dc[2] = r->dc[3] = 256u;
        if (!radio_pbus(2u, 2u, 256u) || !radio_pbus(3u, 2u, 256u)) return EBM_RADIO_BUS;
        int result = approach(r, 0u, 128u);
        if (result == EBM_RADIO_OK) result = approach(r, 1u, 16u);
        if (result != EBM_RADIO_OK) return result;
        if (distance(r->dc_left[0], 0) <= SMALL && distance(r->dc_left[1], 0) <= SMALL && !filled()) break;
    }
    return EBM_RADIO_OK;
}

/* ---- The ring ---- */

#define TURN     12288u /* samples from one change of the bank to the next. The ring holds 4096 more, so the CPU may be up to 192 us late */
#define SLOT     1024u  /* if it is, the change waits for the next multiple of this, because only there are markers */
#define SLOTS    4u
#define WINDOW   64u    /* markers in each. The change takes effect at most about 1 us after the CPU asks for it, which is 16 samples */
#define ON_TIME  12u    /* samples. If the CPU is not later than this, it is still on time */
#define LATEST   16u    /* samples that the unit takes at most to leave a bank. An ESP32-S3 took 2 to 4, and an ESP32-C6 4 to 7 */
#define NEAR     192u   /* so many samples before a change, the CPU only waits */

/* Markers in the bank of the CPU: where the unit begins when it gets this bank, and where it stops when it loses it again. */
static void mark(void)
{
    volatile u32 *const at = BANK(radio_ring.bank ^ 1u);
    for (u32 k = 0u; k < 2u * SLOTS; ++k) {
        const u32 from = ((u32)radio_ring.due + k % SLOTS * SLOT + k / SLOTS * TURN) % RADIO_RING;
#pragma GCC unroll 8
        for (u32 i = 0u; i < WINDOW; ++i) at[from + i] = RADIO_MARKER;
    }
}

/* Waits for the next change and makes it. Returns 0 if it is too late: then the unit has begun to write over its own samples. Returns -1 if the unit is not where it should
 * be by the clock: then samples are missing in this bank, or came twice.
 * join: the bank that the unit leaves has no markers, and nothing in it counts. serve: call service() meanwhile. */
static int change(ebm_radio_t *r, int join, int serve)
{
    radio_ring_t *const g = &radio_ring;
    u32 late = 0u, looks = 0u, behind; /* behind: samples that the CPU comes after the time of the change */
    for (;;) {
        const u64 now = radio_now() - g->zero;
        const u32 t = cycles();
        const i64 left = (i64)(g->due + late * SLOT - now);
        if (!join && !looks++ && left < (i64)g->spare_min) g->spare_min = left < 0 ? 0u : (u32)left;
        if (left + (i64)ON_TIME < 0) {
            if (++late == SLOTS) return 0;
            continue;
        }
        if (left > (i64)NEAR && serve && r->service) { r->service(r->context); continue; }
        if (left > 0) while (cycles() - t < (u32)left * TICK_CYCLES) {}
        behind = left < 0 ? (u32)-left : 0u;
        break;
    }
    const u32 t = cycles();
    g->bank ^= 1u;
    give(OWNER_BANK(g->bank));
    const u64 slot = g->due + late * SLOT;
    if (join) {
        g->begin = g->end = slot;
        g->expected = 0u;
    } else {
        const u32 enter = radio_first(BANK(g->bank ^ 1u), (u32)g->slot % RADIO_RING, WINDOW, 0);
        while (cycles() - t < 40u * TICK_CYCLES) {} /* until the last words have landed */
        const u32 leave = radio_first(BANK(g->bank ^ 1u), (u32)slot % RADIO_RING, WINDOW, 1);
        if (leave - 1u - behind >= LATEST) return -1;
        g->begin = g->slot + enter;
        g->end = slot + leave;
        if ((g->expected && g->begin != g->expected) || enter == WINDOW) ++g->breaks;
        if (leave < g->reach_min) g->reach_min = leave;
        if (leave > g->reach_max) g->reach_max = leave;
        g->late += late != 0u;
        ++g->turns;
        g->expected = g->end;
    }
    g->slot = slot;
    g->due += TURN;
    return 1;
}

/* The unit runs, and it does not matter what it has written so far. The samples begin with the next change. */
static void join(ebm_radio_t *r)
{
    do {
        radio_ring.due = ((radio_now() - radio_ring.zero) / SLOT + 2u) * SLOT;
        mark();
    } while (!change(r, 1, 0));
}

int radio_ring_start(ebm_radio_t *r, u32 order)
{
    radio_ring_t *const g = &radio_ring;
    g->bank = 1u;
    g->turns = g->breaks = g->late = g->restarts = g->reach_max = 0u;
    g->reach_min = g->spare_min = ~0u;
    radio_capture_on(1u, CAPTURE_RING | RATE_16, order, 0u);
    delay_us(5u);
    const u32 a = RD(CAPTURE_AT);
    delay_us(5u);
    const u32 came = (RD(CAPTURE_AT) - a) % RADIO_RING;
    if (came < 40u || came > 400u) { radio_capture_off(); return EBM_RADIO_NO_DATA; } /* 80 samples have to come in 5 us */
    const u64 now = radio_now();
    g->zero = now - RD(CAPTURE_AT) % RADIO_RING;
    join(r);
    return EBM_RADIO_OK;
}

/* The transmitter is checked with every change, each 768 us, and the temperature twice in a second. */
int radio_ring_next(ebm_radio_t *r)
{
    int result = radio_tx_check(r);
    if (result != EBM_RADIO_OK) return result;
    if (radio_ring.turns % 512u == 511u && (result = radio_temperature(r, 0)) != EBM_RADIO_OK) return radio_dead(r, result);
    mark();
    for (u32 tries = 0u; (result = change(r, 0, !tries)) <= 0; ++tries) { /* the second time without service(), because one that always takes too long would come between again */
        if (tries == 3u) { radio_capture_off(); return EBM_RADIO_NO_DATA; }
        if (result < 0) { /* from here on, the time of each sample is right again */
            const u64 now = radio_now();
            const u32 behind = (u32)(now - radio_ring.zero) - RD(CAPTURE_AT);
            radio_ring.zero += (u64)((i64)((behind + RADIO_RING / 2u) % RADIO_RING) - RADIO_RING / 2);
        }
        ++radio_ring.restarts;
        join(r);
        mark();
    }
    return EBM_RADIO_OK;
}
