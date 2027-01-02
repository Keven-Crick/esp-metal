/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. An ESP32-S3 or ESP32-C6 as baremetal/radio sees it, for tests/test_radio_unified.c on a PC.
 *
 * It knows what the driver relies on: power, the internal bus, the PBUS with its strobe, oscillator and comparator, the baseband that has to be switched on once, the
 * timer, and the capture unit with its two banks. Time passes with every access to a register. After power-up, the PBUS holds random values, the transmitter's
 * included, as on a real chip nobody knows what it holds. While a bank belongs to the capture unit, AddressSanitizer stops every access of the driver to it.
 *
 * It is not a model of the radio: whether a real one receives like this is for bench/firmware/radio_bringup_main.c to find out. */
#ifndef RADIO_SIM_H
#define RADIO_SIM_H

#include <math.h>
#include <sanitizer/asan_interface.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "radio_internal.h"

#define PI 3.14159265358979323846
#define CHECK(c) do { if (!(c)) { printf("FAILED line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

#if defined(S3)
#define S_POWER     0x60008034u
#define S_RECEIVE   (1u << 31 | 1u << 30 | 1u << 28)
#define S_TRIMS     (1u << 27)
#define S_BUS       0x6000E004u
#define S_SELECT    0x6000E044u
#define S_BASEBAND  0x6002600Cu
#define S_PBUS      0x60006104u
#define S_MODE      0x6000610Cu
#define S_SWITCH    0x60006110u
#define S_TONE_1    0x60006040u
#define S_TONE_2    0x60006044u
#define S_TEMP      0x60008850u
#define S_WINDOW    4.8 /* codes on both sides of the right one where the comparator reads 0 */
#define S_TIMER_ON  (RG(0x600C0018u) >> 29 & 1u)
#define S_USB       0x60038000u
#else
#define S_POWER     0x600B0154u
#define S_RECEIVE   (7u << 29)
#define S_TRIMS     (1u << 28)
#define S_BUS       0x600AF804u
#define S_SELECT    0x600AF81Cu
#define S_BASEBAND  0x600A981Cu
#define S_PBUS      0x600A0904u
#define S_MODE      0x600A090Cu
#define S_SWITCH    0x600A0910u
#define S_TONE_1    0x600A0420u
#define S_TONE_2    0x600A0424u
#define S_TEMP      0x6000E058u
#define S_WINDOW    2.2
#define S_TIMER_ON  (RG(0x60096054u) & 1u)
#define S_USB       0x6000F000u
#endif

static u32 sim_reg[0xD0000u / 4u];
#define RG(a) sim_reg[((a) - 0x60000000u) / 4u]
static u32 sim_bank[4][RADIO_RING] __attribute__((aligned(64)));
u32 radio_host_stack_top = 0x3FCC0000u;

enum { SAW_NOISE, SAW_NUMBERS, SAW_MIXED, SAW_TONE, SAW_SQUARE }; /* what the capture unit delivers: a receiver, the number of each sample, values that only depend on
                                                                   * that number, or a signal at sim.tone_hz, as a sine or as a square wave */

static struct {
    u64 t;                       /* CPU cycles */
    /* analog */
    u8 ana[16][64];
    u32 bus_data; u64 bus_until;
    u32 pbus[6][3]; u64 pbus_until;
    u64 powered;                 /* since when, or 0 */
    int baseband;                /* has been switched on since the last reset */
    u64 search_done, pump_done;
    /* capture */
    u32 config; int running, done; u64 start, count;
    u32 owner, next_owner; u64 change_at;
    u32 lag;                     /* samples until a new owner counts. 0: a different number each time */
    i64 skip_at; int skip;       /* at this sample, leave out one (1) or write one twice (-1) */
    u64 shift, behind;           /* behind: samples that the unit has left out, so that it is not as far as the clock says */
    int delivers;
    double tone_hz, tone_size, tone_turns; /* tone_turns: where it is at sample 0 */
    /* what this chip is like */
    double curve, temp_c, warming, line, noise, leak, wander[2]; /* warming: degrees in a second */
    u32 rc, deaf;
    double near_by; u64 near_from, near_until; /* a transmitter near by sends between these times, so loud that it also shifts the constant part */
    /* faults: a register whose bits are stuck, a bus or a PBUS that hangs, PBUS words that change by themselves */
    u32 stuck_at, stuck_mask, stuck_value, bus_hangs, pbus_hangs;
    /* what may never happen */
    u32 wrong_writes, sending, on_air;
    u64 exposed;                 /* CPU cycles with power and a condition that did not hold, also right after power-up */
    u32 seed;
    u64 usb_until;               /* the PC takes the packet in the USB port then */
} sim;

static void usb_byte(u8 b); /* the test gets what the program sends */

static u32 rnd(void) { sim.seed ^= sim.seed << 13; sim.seed ^= sim.seed >> 17; return sim.seed ^= sim.seed << 5; }

static double normal(void)
{
    static double table[8192];
    if (table[0] == 0.0)
        for (u32 k = 0u; k < 8192u; k += 2u) {
            const double size = sqrt(-2.0 * log((k + 1.0) / 8193.0)), a = 2.0 * PI * rnd() / 4294967296.0;
            table[k] = size * cos(a);
            table[k + 1u] = size * sin(a);
        }
    return table[rnd() >> 19];
}

/* ---- Oscillator ---- */

static u32 sim_word(void)
{
    const u8 *const p = sim.ana[3];
#if defined(S3)
    return (u32)p[3] << 16 | (u32)p[4] << 8 | p[5];
#else
    return (u32)p[3] << 19 | (u32)p[4] << 11 | (u32)p[5] << 3 | (p[6] & 7u);
#endif
}

static double sim_pll(void)
{
#if defined(S3)
    return 30e6 * (32.0 + sim_word() / 65536.0);
#else
    return 60e6 * (32.0 + (sim_word() + 1.0) / 524288.0); /* measured on a board */
#endif
}

static int sim_divider(void)
{
#if defined(S3)
    return sim.ana[5][0] >> 4 & 1;
#else
    return sim.ana[2][16] >> 3 & 1;
#endif
}

static double right_code(void)
{
    const double f = sim_pll() / 1e9;
#if defined(S3)
    return 5177.9 / (f * f) - 662.7 + sim.curve; /* measured on one board, from 2235 to 2775 MHz */
#else
    return 3551.0 / (f * f) - 426.0 + sim.curve;
#endif
}

static double code_error(void) { return (sim.ana[2][1] | (sim.ana[2][2] >> 4 & 1) << 8) - right_code(); }
static int sim_locked(void) { return (sim.ana[2][11] >> 6 & 1) && fabs(code_error()) < S_WINDOW + 6.0; }

/* ---- Transmitter ----
 * Which of the nine conditions does not hold? Written down here a second time, from the specification, so that a mistake in the driver shows. */
static u32 sim_sending(void)
{
    const u32 s = RG(S_SWITCH), m = RG(S_MODE);
    u32 bad = 0u;
    if ((s & 3u << 10) != 2u << 10) bad |= 1u;
    if ((s & 3u << 16) != 2u << 16) bad |= 2u;
    if (sim.pbus[4][1]) bad |= 4u;
    if (sim.pbus[5][1]) bad |= 8u;
    if (sim.pbus[1][1] != 0u && sim.pbus[1][1] != 0x189u) bad |= 16u;
    if (m & 0x14u) bad |= 32u;
    if ((RG(S_TONE_1) | RG(S_TONE_2)) & 1u << 18) bad |= 64u;
#if defined(C6)
    if ((RG(0x600A0414u) & 3u) != 3u) bad |= 64u;
    if ((RG(0x600A9810u) & 0x01010400u) != 0x01010400u) bad |= 128u;
#endif
    if (RG(S_POWER) & S_TRIMS) bad |= 256u;
    return bad;
}

/* ---- Capture unit ---- */

static u32 cycles_per_sample(void)
{
    const u32 rate = sim.config >> 15 & 3u;
#if defined(S3)
    return rate == 0u ? 3u : rate == 1u ? 6u : 15u;
#else
    return rate == 0u ? 2u : rate == 1u ? 4u : rate == 2u ? 6u : 10u;
#endif
}

static int hears(void)
{
    if (sim.deaf || (RG(S_POWER) & S_RECEIVE) != S_RECEIVE) return 0;
    if ((RG(S_SWITCH) >> 8 & 3u) != 3u || (RG(S_SWITCH) >> 14 & 3u) != 3u || sim.pbus[1][1] != 0x189u || !sim_locked()) return 0;
#if defined(S3)
    return (sim.pbus[0][1] & 0x1C0u) == 0x180u && (RG(0x6000608Cu) >> 25 & 3u) == 3u && (RG(S_SWITCH) >> 24 & 1u);
#else
    return (sim.pbus[0][1] & 0x1C0u) == 0x40u && sim.pbus[0][2] == 0xBFu && sim.pbus[4][2] == 1u && (sim.ana[2][16] & 7u) == 7u;
#endif
}

typedef struct { double re, im, turn_re, turn_im; } carrier_t;

/* The harmonics of the crystal near each product of the mixer, as carriers from sample n on. */
static u32 carriers(u64 n, double size, carrier_t *c)
{
    static const int with[8] = { 5, 1, -3, -7, 9, -11, 13, -15 }, without[4] = { 6, -2, -10, 14 };
    const double rate = CPU_MHZ * 1e6 / cycles_per_sample();
    const int on = sim_divider();
    u32 k = 0u;
    for (u32 p = 0u; p < (on ? 8u : 4u); ++p) {
        const int product = on ? with[p] : without[p];
        const double lo = sim_pll() * abs(product) / 6.0, line = 40e6 * floor(lo / 40e6 + 0.5), f = product > 0 ? lo - line : line - lo;
        const double a = size * (p ? 0.06 : 1.0) / sqrt(1.0 + pow(f / 8e6, 6.0)), turns = f / rate, at = 2.0 * PI * (fmod(turns * (double)n, 1.0) + 0.1 * product);
        if (a < size * 0.002) continue;
        c[k].re = a * cos(at);
        c[k].im = a * sin(at);
        c[k].turn_re = cos(2.0 * PI * turns);
        c[k++].turn_im = sin(2.0 * PI * turns);
    }
    return k;
}

/* The ends of the range, as measured on an ESP32-S3 */
static i32 ten(double v) { const double x = floor(v + 0.5); return (i32)(x > 506.0 ? 506.0 : x < -507.0 ? -507.0 : x); }

/* The oscillator leaks into the first amplifier, so the constant part grows with its gain and turns with the frequency. It also wanders. Steps for each code are those of
 * an ESP32-S3, and a real ESP32-C6 is like that as well. Here the DACs of the C6 are exchanged and one is upside down all the same, to see that the driver finds out. */
static void constant_part(double dc[2])
{
    const u32 c = sim.pbus[0][1] & 63u, f = sim.pbus[1][2] >> 6;
    const i32 index = radio_gain_index(c, sim.pbus[1][2]), behind = radio_gain_index(c, f << 6);
    const double leak = sim.leak * pow(10.0, (index - behind - 48) / 20.0), at = sim_pll() / 30e6;
    const double a = sim.pbus[2][1] - 256.0, b = sim.pbus[3][1] - 256.0, a2 = sim.pbus[2][2] - 256.0, b2 = sim.pbus[3][2] - 256.0;
    const double first = index - behind >= 28 ? 1.0 : 0.014, second = index - behind >= 28 ? 1.0 : 0.06;
#if defined(S3)
    dc[0] = leak * cos(at) + first * (88.0 * b + 4.0 * a) + second * (12.8 * b2 + 0.4 * a2) + sim.wander[0];
    dc[1] = leak * sin(at) + first * (139.0 * a - 3.0 * b) + second * (13.7 * a2 - 0.6 * b2) + sim.wander[1];
#else
    dc[0] = leak * cos(at) + first * (-80.0 * a + 4.0 * b) - second * 9.0 * a2 + sim.wander[0];
    dc[1] = leak * sin(at) + first * (110.0 * b + 3.0 * a) + second * 9.5 * b2 + sim.wander[1];
#endif
}

static u32 mixed(u64 n) { u32 v = (u32)n * 2654435761u; v = (v ^ v >> 15) * 0x85EBCA6Bu; return (v ^ v >> 13) & 0xFFFFFu; }

__attribute__((no_sanitize_address)) static void store(u32 bank, u32 at, u32 v) { ((volatile u32 *)sim_bank[bank])[at] = v; }

static void capture_to(u64 until)
{
    const int ring = (sim.config & (1u << 17 | RADIO_RING)) == (1u << 17 | RADIO_RING);
    const u64 limit = ring ? ~0ull : sim.config & 0x7FFFu;
    if (until > limit) until = limit;
    if (sim.count >= until) return;
    const i32 index = radio_gain_index(sim.pbus[0][1] & 63u, sim.pbus[1][2]);
    const double gain = pow(10.0, (index - 80) / 20.0) * 64.0;
    const int on = hears();
    const double noise = sqrt((on ? gain * gain * sim.noise * sim.noise : 0.0) + 9.0);
    double dc[2];
    constant_part(dc);
    const u32 order = RG(CAPTURE_ORDER);
    carrier_t c[8];
    u32 many = 0u;
    for (u64 n = sim.count; n < until; ++n) {
        if (n == sim.change_at) sim.owner = sim.next_owner;
        u32 v;
        if (sim.skip && (i64)n == sim.skip_at) { sim.shift += (u64)(i64)sim.skip; sim.skip = 0; }
        const u64 number = n + sim.shift;
        if (sim.delivers == SAW_NUMBERS) v = (u32)number & 0xFFFFFu;
        else if (sim.delivers == SAW_MIXED) v = mixed(number) | 0x42u << 20;
        else if (sim.delivers == SAW_TONE || sim.delivers == SAW_SQUARE) {
            const double turns = sim.tone_hz / 16e6, a = 2.0 * PI * (fmod(turns * (double)number, 1.0) + sim.tone_turns);
            const int loud = sim.delivers == SAW_SQUARE;
            const double x = loud ? (cos(a) < 0.0 ? -sim.tone_size : sim.tone_size - 1.0) : floor(sim.tone_size * cos(a) + rnd() / 4294967296.0);
            const double y = loud ? (sin(a) < 0.0 ? -sim.tone_size : sim.tone_size - 1.0) : floor(sim.tone_size * sin(a) + rnd() / 4294967296.0);
            v = ((u32)(i32)x & 1023u) | ((u32)(i32)y & 1023u) << 10;
        }
        else if (!sim.baseband || !sim.powered) v = 0u;
        else if (!sim.pbus[1][1]) v = ((u32)-507 & 1023u) | ((u32)-507 & 1023u) << 10;
        else {
            if (on && ((n - sim.count) & 1023u) == 0u) many = carriers(number, gain * sim.line, c);
            double x = dc[0] + noise * normal(), y = dc[1] + noise * normal();
            if (sim.near_by > 0.0 && on && sim.start + n * cycles_per_sample() - sim.near_from < sim.near_until - sim.near_from) {
                x += sim.near_by * (0.5 + normal());
                y += sim.near_by * (normal() - 0.7);
            }
            for (u32 k = 0u; k < many; ++k) {
                x += c[k].re;
                y += c[k].im;
                const double re = c[k].re * c[k].turn_re - c[k].im * c[k].turn_im;
                c[k].im = c[k].re * c[k].turn_im + c[k].im * c[k].turn_re;
                c[k].re = re;
            }
            v = ((u32)ten(x) & 1023u) | ((u32)ten(y) & 1023u) << 10 | (u32)(index & 127) << 20;
        }
        const u8 from[4] = { (u8)v, (u8)(v >> 8), (u8)(v >> 16), (u8)(v >> 24) };
        u32 word = 0u;
        for (u32 b = 0u; b < 4u; ++b) word |= (u32)from[order >> 6u * b & 3u] << 8u * b;
#if defined(S3)
        const u32 banks = sim.owner & 15u;
#else
        const u32 banks = sim.owner >> 8 & 15u;
#endif
        CHECK(banks == 1u || banks == 2u || banks == 4u || banks == 8u);
        store((u32)__builtin_ctz(banks), (u32)(n % RADIO_RING), word);
    }
    sim.count = until;
    if (until == limit) { sim.done = 1; sim.running = 0; }
}

static void guard(u32 owner)
{
#if defined(S3)
    const u32 banks = owner & 15u;
#else
    const u32 banks = owner >> 8 & 15u;
#endif
    for (u32 k = 0u; k < 4u; ++k) {
        if (banks >> k & 1u) ASAN_POISON_MEMORY_REGION(sim_bank[k], sizeof sim_bank[k]);
        else ASAN_UNPOISON_MEMORY_REGION(sim_bank[k], sizeof sim_bank[k]);
    }
}

/* ---- Time ---- */

static void pass(u64 n)
{
    sim.t += n;
    if (sim.powered && sim_sending()) sim.exposed += n;
}

/* The samples are only made when somebody looks, or changes something. */
static u64 due(void) { return (sim.t - sim.start) / cycles_per_sample() - sim.behind; }
static void sync(void) { if (sim.running) capture_to(due()); }
u32 cycles(void) { pass(3u); return (u32)sim.t; }
void delay_us(u32 us) { pass((u64)us * CPU_MHZ); }

/* ---- Analog registers ---- */

static void analog_reset(int which)
{
    static const u8 osc[17] = { 0x70u, 0x00u, 0x18u, 0x61u, 0x2Cu, 0u, 0u, 0u, 0x80u, 0xF0u, 0xA0u, 0x24u, 0u, 0u, 0u, 0x30u, 0x07u };
    static const u8 freq[7] = { 0x5Bu, 0xABu, 0x00u, 0x08u, 0xDDu, 0xDDu, 0x07u };
    if (which) {
        memset(sim.ana, 0, sizeof sim.ana);
        sim.ana[1][8] = 0x02u;
        sim.ana[6][4] = 0x63u;
        sim.ana[10][0] = sim.ana[10][1] = 0x77u;
    }
    memset(sim.ana[2], 0, 64u);
    memset(sim.ana[3], 0, 64u);
    memcpy(sim.ana[2], osc, sizeof osc);
    memcpy(sim.ana[3], freq, sizeof freq);
    memset(sim.ana[7], 0x10, 64u);
    sim.search_done = sim.pump_done = 0u;
}

static void analog_write(u32 block, u32 reg, u32 v)
{
    u8 *const p = sim.ana[block & 15u];
    const u32 old = p[reg];
    const u32 b = block & 15u;
    /* These stop the chip, its supplies or its USB, or belong to the transmitter. */
    if (b == 13u || (b == 1u && reg != 8u) || (b == 1u && !(v & 2u)) || (b == 6u && reg == 5u)) ++sim.wrong_writes;
    if (b == 11u) ++sim.wrong_writes;
    if ((b == 2u || b == 3u || b == 7u) && !sim.powered) return;
    p[reg] = (u8)v;
    if (b == 2u && reg == 0u && (v & 32u) && !(old & 32u)) sim.search_done = sim.t + 300u * CPU_MHZ;
    if (b == 2u && reg == 15u && (v & 32u) && !(old & 32u)) sim.pump_done = sim.t + 200u * CPU_MHZ;
}

static u32 analog_read(u32 block, u32 reg)
{
    const u32 b = block & 15u;
    if ((b == 2u || b == 3u || b == 7u) && !sim.powered) return 0u;
    if (b == 2u) {
        const double e = code_error(), found = right_code() - 9.0;
        const u32 chip = found < 0.0 ? 0u : found > 511.0 ? 511u : (u32)found, done = sim.search_done && sim.t > sim.search_done;
#if defined(C6)
        const int lost = sim_divider(); /* with the divider on, no code holds the lock */
#else
        const int lost = 0;
#endif
        const u32 up = lost || e < -S_WINDOW ? 1u : e > S_WINDOW ? 2u : 0u;
        if (reg == 5u) return chip & 255u;
        if (reg == 7u) return done ? 2u | (chip >> 8) << 2 : 0u;
        if (reg == 12u) return up << 2;
        if (reg == 14u) return sim.pump_done && sim.t > sim.pump_done ? 128u | 12u : 0u;
    }
#if defined(S3)
    if (b == 10u && reg == 5u) return (sim.ana[1][8] & 4u) && (sim.ana[10][4] & 9u) == 9u ? sim.rc : 0u;
#endif
    return sim.ana[b][reg];
}

static void bus(u32 v)
{
    const u32 block = v & 255u, reg = v >> 8 & 255u;
#if defined(S3)
    static const u8 select[13] = { 22u, 11u, 9u, 8u, 16u, 17u, 10u, 99u, 18u, 13u, 12u, 99u, 14u };
    const u32 off = RG(S_SELECT) >> 8 & 0x7FFFu, mine = 0x7FFFu & ~(1u << (select[block - 0x61u] - 8u));
    CHECK((v >> 24 & 1u) || (v >> 26 & 1u));
#else
    static const u8 select[13] = { 8u, 5u, 4u, 99u, 99u, 7u, 2u, 99u, 9u, 6u, 3u, 99u, 10u };
    const u32 off = RG(S_SELECT) & 0xFFFFFFu, mine = 0xFFFFFFu & ~(1u << select[block - 0x61u]);
    CHECK(RG(0x600AF01Cu) >> 2 & 1u);
#endif
    CHECK(block >= 0x61u && block <= 0x6Du && reg < 64u && off == mine && sim.t >= sim.bus_until);
    if (v >> 24 & 1u) analog_write(block, reg, v >> 16 & 255u);
    sim.bus_data = analog_read(block, reg);
    sim.bus_until = sim.t + 2u * CPU_MHZ;
}

#if defined(S3)
/* core/voltage.c: the sensors, over the other bus */
u32 analog_bus(u32 request)
{
    CHECK((request & 255u) == 0x69u);
    if (request >> 24 & 1u) sim.ana[9][request >> 8 & 63u] = (u8)(request >> 16);
    return sim.ana[9][request >> 8 & 63u];
}
#endif

static u32 raw_temperature(void)
{
    return (u32)((sim.temp_c + sim.warming * (double)(sim.t - 4294967296ull + 1000000u) / (CPU_MHZ * 1e6) + 20.52) / 0.4386 + 0.5);
}

/* ---- Registers ---- */

static int mac_page(u32 a)
{
#if defined(S3)
    return a >= 0x60033000u && a < 0x60035000u && a != CAPTURE && a != CAPTURE_ORDER;
#else
    return a >= 0x600A1000u && a < 0x600A6000u;
#endif
}

u32 radio_host_read(u32 a)
{
    CHECK(a >= 0x60000000u && a < 0x600D0000u && !(a & 3u));
    pass(8u);
    u32 v = RG(a);
    if (a == S_BUS) v = sim.bus_data << 16 | (sim.bus_hangs || sim.t < sim.bus_until ? 1u << 25 : 0u);
    if (a == S_SWITCH) v = (v & ~(1u << 31)) | (sim.pbus_hangs || sim.t < sim.pbus_until ? 1u << 31 : 0u);
#if defined(S3)
    if (a == 0x60006118u) v = sim.pbus[0][1] << 9 | sim.pbus[1][1];
    if (a == 0x6000611Cu) v = sim.pbus[1][2] << 18 | sim.pbus[2][1] << 9 | sim.pbus[2][2];
    if (a == 0x60006120u) v = sim.pbus[3][1] << 18 | sim.pbus[3][2] << 9 | sim.pbus[4][1];
    if (a == 0x60006124u) v = sim.pbus[5][1];
    if (a == S_TEMP) v = (v & ~0x1FFu) | ((v >> 22 & 3u) == 3u && (v >> 24 & 1u) ? 1u << 8 | raw_temperature() : 0u);
#else
    if (a == 0x600A0914u) v = (v & ~0x3FFFFu) | sim.pbus[1][1] << 9 | sim.pbus[1][2];
    if (a == 0x600A0918u) v = sim.pbus[2][1];
    if (a == 0x600A091Cu) v = sim.pbus[2][2] << 18 | sim.pbus[3][1] << 9 | sim.pbus[3][2];
    if (a == 0x600A0920u) v = sim.pbus[0][1] << 18 | sim.pbus[0][2] << 9 | sim.pbus[4][1];
    if (a == 0x600A0924u) v = sim.pbus[4][2] << 18 | sim.pbus[5][1] << 9 | (sim.seed & 511u);
    if (a == S_TEMP) v = (v & ~255u) | (v >> 22 & 1u ? raw_temperature() : 0u);
#endif
    if (a == CAPTURE) v = (v & ~(1u << 18)) | (sim.done || (sim.running && !(sim.config >> 17 & 1u) && due() >= (sim.config & 0x7FFFu)) ? 1u << 18 : 0u);
    if (a == CAPTURE_AT) v = (v & ~0x7FFFu) | (u32)((sim.running ? due() : sim.count) % RADIO_RING);
    if (a == TIMER + 4u) v |= 1u << 29;
    if (a == S_USB + 4u) v = sim.t >= sim.usb_until ? 2u : 0u;
    if (a == sim.stuck_at) v = (v & ~sim.stuck_mask) | sim.stuck_value;
    return v;
}

void radio_host_write(u32 a, u32 v)
{
    CHECK(a >= 0x60000000u && a < 0x600D0000u && !(a & 3u));
    pass(4u);
    sync();
    const u32 old = RG(a);
    RG(a) = v;
    if (mac_page(a)) ++sim.wrong_writes;
    if (a == S_BUS) bus(v);
    if (a == S_USB) usb_byte((u8)v);
    if (a == S_USB + 4u && (v & 1u)) sim.usb_until = sim.t + 90u * CPU_MHZ; /* 700 kB/s */
    if (a == S_PBUS && (v & 2u) && !(old & 2u)) {
        const u32 group = v >> 2 & 15u, index = v >> 15 & 3u;
        CHECK((v & 1u) && !(RG(S_MODE) >> 27 & 1u) && sim.t >= sim.pbus_until && group < 6u && index - 1u < 2u);
        if (sim.powered) sim.pbus[group][index] = v >> 6 & 511u;
        sim.pbus_until = sim.t + 60u;
    }
    if (a == S_POWER) {
        const int on = (v & S_RECEIVE) == S_RECEIVE;
        if (on && !sim.powered) {
            CHECK(!(sim_sending() & 0x63u)); /* path, clock, amplifier and tones have to be off before anything gets power */
            sim.powered = sim.t;
            analog_reset(0);
            for (u32 g = 0u; g < 6u; ++g) for (u32 i = 1u; i < 3u; ++i) sim.pbus[g][i] = rnd() & 511u;
        }
        if (!on) sim.powered = 0u;
    }
    if (a == S_BASEBAND && (v & 2u) && !(old & 2u) && (v >> 28 & 1u)) sim.baseband = 1;
#if defined(S3)
    if (a == 0x60026018u && (v & 0x2A1Fu)) sim.baseband = 0;
#else
    if (a == 0x600A9810u && (v & 1u << 8)) sim.baseband = 0;
    if (a == TIMER + 4u || a == TIMER) CHECK(S_TIMER_ON);
#endif
    if (a == TIMER + 4u && (v >> 30 & 1u)) {
        const u64 ticks = sim.t / TICK_CYCLES + 0xFFFF0000u; /* the lower half runs over after 4 ms */
        RG(TIMER + 0x40u) = (u32)(ticks >> 32);
        RG(TIMER + 0x44u) = (u32)ticks;
    }
    if (a == CAPTURE) {
        const int ring = (v & CAPTURE_RING) == CAPTURE_RING, pulled = (v & 1u << 19) && !(old & 1u << 19); /* the ring runs at once, and a trigger ends it */
        if (!(v >> 31)) { sim.running = 0; if (v & 1u << 18) sim.done = 0; }
        else if (ring && pulled) { sim.running = 0; sim.done = 1; }
        else if (ring ? !(old >> 31) : pulled) {
#if defined(C6)
            CHECK((RG(CAPTURE_AT) >> 15 & 15u) == 15u);
#endif
            sim.config = v;
            sim.running = 1;
            sim.done = 0;
            sim.start = sim.t;
            sim.count = sim.shift = 0u;
            sim.change_at = ~0ull;
            for (u32 k = 0u; k < 2u; ++k) sim.wander[k] = 15.0 * normal() * (((sim.pbus[1][2] & 63u) | 8u) == 0x3Fu);
        }
    }
    if (a == CAPTURE_OWNER) {
        guard(v);
        if (sim.running) {
            sim.next_owner = v;
            sim.change_at = sim.count + (sim.lag ? sim.lag : 2u + rnd() % 13u);
        } else sim.owner = v;
    }
    if (sim.powered && sim.t - sim.powered > 200u * CPU_MHZ && sim_sending()) {
        sim.sending |= sim_sending();
        ++sim.on_air;
    }
}

volatile u32 *radio_host_bank(u32 base)
{
#if defined(S3)
    const u32 k = (base - 0x3FCB0000u) >> 16;
    CHECK(!(base & 0xFFFFu) && k < 4u);
#else
    const u32 k = (base - 0x40800000u) >> 17;
    CHECK(!(base & 0x1FFFFu) && k < 4u);
#endif
    sync();
    return sim_bank[k];
}

/* A chip right after a reset. Whatever firmware ran before may have left the radio switched on. */
static void sim_reset(void)
{
    memset(&sim, 0, sizeof sim);
    memset(sim_reg, 0, sizeof sim_reg);
    guard(0u);
    sim.seed = 2463534242u;
    sim.t = 4294967296ull - 1000000u; /* the cycle counter starts again soon */
    sim.curve = 2.3;
    sim.temp_c = 41.0;
    sim.line = 0.25;
    sim.noise = 1.0;
    sim.leak = 290.0;
    sim.rc = 31u;
    sim.skip_at = -1;
    sim.stuck_at = 0u;
    analog_reset(1);
    RG(S_POWER) = S_RECEIVE | S_TRIMS;
    sim.powered = sim.t;
    RG(S_TONE_1) = 1u << 18;
    RG(S_MODE) = 1u << 27 | 1u << 4 | 1u << 2;
#if defined(C6)
    RG(0x600AF01Cu) = 4u;
    radio_host_stack_top = 0x40830000u;
#else
    radio_host_stack_top = 0x3FCC0000u;
#endif
}

#endif
