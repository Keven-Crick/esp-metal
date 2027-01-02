/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. radio/c5_radio_backend.c on a PC: opening and tuning, every way for the transmitter to be found on, and the streams. The simulated converter delivers a tone.
 * Its sums are calculated exactly for every moment at which the driver looks, so level, phase, time and side of each sample show whether it looked at the right ones. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "radio_internal.h"

#define PI 3.14159265358979323846
#define CHECK(c) do { if (!(c)) { printf("FAILED line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

static struct {
    u64 t, start;              /* CPU cycles, and when the hardware window began */
    int on, ready, sensor;
    double hz, size, lo, dc;   /* the tone in the values of the converter, in its steps */
    u32 power, clock, touched, temp, unlocked, mirrored;
    u32 writes, later, later_power, later_clock, later_touched, later_temp; /* later: after so many looks, something changes */
} sim;

static u32 rnd(void) { static u32 v = 77u; v ^= v << 13; v ^= v >> 17; return v ^= v << 5; }
u32 cycles(void) { sim.t += 3u; return (u32)sim.t; }
u64 radio_host_cycles(void) { sim.t += 9u; return sim.t; }
void delay_us(u32 us) { sim.t += us * 240u; }

/* A value every 3 cycles, 64 for each step, over at most 32768 values: a geometric series. */
static i32 sum(double turns)
{
    const double n = sim.on ? fmin(floor((double)(sim.t - sim.start) / 3.0), 32768.0) : 0.0, w = 2.0 * PI * sim.hz / 80e6;
    const double first = 2.0 * PI * (fmod(sim.hz / 240e6 * (double)sim.start, 1.0) + turns);
    if (fabs(w) < 1e-12) return (i32)(64.0 * n * (sim.size * cos(first) + sim.dc));
    /* sum of cos(first + w k) = sin(n w / 2) / sin(w / 2) * cos(first + w (n - 1) / 2) */
    return (i32)floor(64.0 * (sim.size * sin(n * w / 2.0) / sin(w / 2.0) * cos(first + w * (n - 1.0) / 2.0) + n * sim.dc) + 0.5);
}

u32 radio_host_read(u32 a)
{
    CHECK(a == C5_MODEM_FE_BASE + 0x464u || a == C5_MODEM_FE_BASE + 0x468u);
    const u32 v = (u32)sum(a == C5_MODEM_FE_BASE + 0x464u ? 0.0 : -0.25);
    if (sim.later && !--sim.later) { sim.power = sim.later_power; sim.clock = sim.later_clock; sim.touched = sim.later_touched; if (sim.later_temp) sim.temp = sim.later_temp; }
    sim.t += 15u;
    return v;
}

void radio_host_write(u32 a, u32 v)
{
    CHECK(a == C5_MODEM_FE_BASE + 0x450u && (v == 7u || v == 8u));
    sim.on = v == 8u;
    sim.t += 12u;
    if (sim.on) { sim.start = sim.t; ++sim.writes; }
}

int c5_rf_rx_init(void) { sim.on = 0; return sim.ready; }
void c5_rf_rx_deinit(void) { sim.lo = 0.0; }
int c5_rfpll_tune_rx_khz(u32 mhz, i32 khz, u8 high, i8 a, u8 b, i16 c, u32 word, c5_rfpll_point_t *p)
{
    CHECK(!khz && a == -1 && b == 3u && c == -1);
    memset(p, 0, sizeof *p);
    sim.lo = (word + 16777216.0) * (high ? 140625.0 / 1024.0 : 15625.0 / 256.0);
    sim.mirrored = !high;
    CHECK(fabs(sim.lo / 1e6 - mhz) < 1.0);
    p->cal_ok = !sim.unlocked;
    return p->cal_ok;
}
int c5_rx_set_lna_vga(u8 high, u32 mhz, int on, u32 mix, u32 amplifiers) { CHECK(on && mhz > 2000u && mix == (high ? 487u : 63u) && !(amplifiers & (amplifiers + 1u)) && amplifiers < 128u); return 1; }
void c5_rx_null_offset(int measure, i32 left[2]) { (void)measure; left[0] = left[1] = (i32)(256.0 * sim.dc); }
void c5_rx_iq_prepare(u32 n, u32 words[2]) { CHECK(n == 32767u); words[0] = 7u; words[1] = 8u; }
int c5_rx_tx_is_clean(void) { return !sim.touched && !(sim.power & C5_TX_POWER) && !(sim.clock & C5_TX_CLOCK); }
u32 c5_rf_tx_touched_count(void) { return sim.touched; }
void c5_rf_tx_touched(void) { ++sim.touched; }
u32 c5_tx_power(void) { sim.t += 69u; return sim.power; }
u32 c5_tx_clock(void) { sim.t += 30u; return sim.clock; }
void c5_tsens_power(int on) { sim.sensor = on; }
u32 c5_tsens_now(void) { CHECK(sim.sensor); sim.t += 30u; return sim.temp; }
u32 c5_tsens_read_raw(void) { return sim.temp; }
i32 c5_tsens_cal_c_x100(u32 raw) { return (i32)raw * 100; }

static void reset(ebm_radio_t *r)
{
    memset(&sim, 0, sizeof sim);
    memset(r, 0, sizeof *r);
    sim.t = 4294967296ull - 50000000u; /* the lower half of the counter runs over soon */
    sim.ready = 1;
    sim.temp = 40u;
}

static struct { u32 cycles, calls, slow, was_slow; } work; /* slow: after so many calls, one takes far too long */
static void serve(void *context) { (void)context; ++work.calls; sim.t += work.cycles; if (work.slow && !--work.slow) { sim.t += 700u; ++work.was_slow; } }

static void opening(void)
{
    static ebm_radio_t r;
    ebm_radio_tune_info_t at;
    ebm_radio_caps_t c;
    reset(&r);
    CHECK(ebm_radio_caps(&c) == EBM_RADIO_OK && c.rx_only == 1u && c.modes == 0u && c.tick_hz == 240000000u && c.streams == 3u && c.bands == 2u);
    CHECK(ebm_radio_tune(&r, 2437000000ull, &at) == EBM_RADIO_BUSY && ebm_radio_open(&r) == EBM_RADIO_OK && ebm_radio_open(&r) == EBM_RADIO_BUSY && ebm_radio_tx_interlock_ok(&r));
    static const u64 hz[] = { 2096000000ull, 2120000000ull, 2437000000ull, 2825999999ull, 4730000000ull, 5220000000ull, 6363999999ull };
    for (u32 k = 0u; k < sizeof hz / sizeof *hz; ++k) {
        CHECK(ebm_radio_tune(&r, hz[k], &at) == EBM_RADIO_OK && at.locked && at.rf_hz == hz[k] && fabs((double)at.lo_hz - sim.lo) <= 1.0);
        CHECK(abs(at.if_hz) < (hz[k] > 3500000000ull ? 139 : 63) && at.if_hz == (i32)((i64)hz[k] - (i64)at.lo_hz) && at.tier == (hz[k] > 3500000000ull ? 3u : 4u) && (at.flags & EBM_RADIO_TX_OFF));
    }
    static const u64 none[] = { 0u, 433000000ull, 2095999999ull, 2826000000ull, 3500000000ull, 4729999999ull, 6364000000ull, 2437000000ull + 4294967296ull, ~0ull };
    for (u32 k = 0u; k < sizeof none / sizeof *none; ++k) CHECK(ebm_radio_tune(&r, none[k], &at) == EBM_RADIO_RANGE);
    CHECK(ebm_radio_set_gain(&r, 50u) == EBM_RADIO_RANGE && ebm_radio_set_gain(&r, 20u) == EBM_RADIO_OK && ebm_radio_set_antenna(&r, 1u) == EBM_RADIO_UNSUPPORTED && ebm_radio_burst(&r, 0, 0) == EBM_RADIO_UNSUPPORTED);
    sim.unlocked = 1u;
    CHECK(ebm_radio_tune(&r, 2437000000ull, &at) == EBM_RADIO_NO_LOCK && !at.locked);
    sim.unlocked = 0u;

    /* the transmitter's power, its clock, and something that has touched it: while tuned, while open, before opening, and in the middle of a block */
    static u8 v[65536];
    for (u32 what = 0u; what < 3u; ++what)
        for (u32 when = 0u; when < 7u; ++when) {
            reset(&r);
            if (when) CHECK(ebm_radio_open(&r) == EBM_RADIO_OK);
            if (when > 1u) CHECK(ebm_radio_tune(&r, 2437000000ull, 0) == EBM_RADIO_OK);
            static const u32 rate[3] = { 250000u, 480000u, 1920000u }, bits[3] = { 8u, 4u, 1u };
            if (when > 3u) CHECK(ebm_radio_stream_start(&r, rate[when - 4u], bits[when - 4u]) == EBM_RADIO_OK);
            static const u32 power[3] = { C5_PMU_XPD_TXRF_I2C_FORBIDDEN, C5_PMU_XPD_TC5G_I2C, C5_PMU_XPD_TXRF_I2C_FORBIDDEN };
            sim.later = when > 3u ? 2000u : 0u;
            sim.later_power = what == 0u ? power[when % 3u] : 0u;
            sim.later_clock = what == 1u ? C5_TX_CLOCK : 0u;
            sim.later_touched = what == 2u;
            if (!sim.later) { sim.power = sim.later_power; sim.clock = sim.later_clock; sim.touched = sim.later_touched; }
            const u64 before = sim.t;
            const int result = !when ? ebm_radio_open(&r) : when > 3u ? ebm_radio_stream_read(&r, v, sizeof v, 0u, 0) : ebm_radio_tune(&r, 2437000000ull, 0);
            CHECK(result == EBM_RADIO_INTERLOCK && r.state == RADIO_DEAD && r.tx_failures == 1u && (r.tx_failed & 1u << what) && !ebm_radio_tx_interlock_ok(&r) && sim.lo == 0.0);
            CHECK(when <= 3u || what == 2u || sim.t - before < 240000u * 6u); /* found out within 5 ms, not at the end of the block */
            CHECK(ebm_radio_tune(&r, 2437000000ull, 0) == EBM_RADIO_BUSY && ebm_radio_close(&r) == EBM_RADIO_INTERLOCK);
        }
    reset(&r); /* too hot in the middle of a block */
    CHECK(ebm_radio_open(&r) == EBM_RADIO_OK && ebm_radio_tune(&r, 2437000000ull, 0) == EBM_RADIO_OK && ebm_radio_stream_start(&r, 250000u, 8u) == EBM_RADIO_OK);
    sim.later = 2000u;
    sim.later_temp = 65u;
    CHECK(ebm_radio_stream_read(&r, v, sizeof v, 0u, 0) == EBM_RADIO_HOT && r.state == RADIO_DEAD && ebm_radio_close(&r) == EBM_RADIO_OK);
    reset(&r);
    sim.temp = 65u;
    CHECK(ebm_radio_open(&r) == EBM_RADIO_HOT && r.state == RADIO_DEAD);
    sim.temp = 64u;
    CHECK(ebm_radio_open(&r) == EBM_RADIO_OK);
    sim.temp = 70u;
    CHECK(ebm_radio_tune(&r, 2437000000ull, 0) == EBM_RADIO_HOT && ebm_radio_close(&r) == EBM_RADIO_OK);
    sim.temp = 40u;
    sim.ready = 0;
    CHECK(ebm_radio_open(&r) == EBM_RADIO_BUS);
}

static void streams(void)
{
    static const struct { u32 rate, bits, looks; } f[3] = { { 250000u, 8u, 4u }, { 480000u, 4u, 2u }, { 1920000u, 1u, 1u } };
    static ebm_radio_t r;
    static u8 v[4096];
    ebm_radio_block_t b;
    for (u32 path = 0u; path < 2u; ++path)
        for (u32 k = 0u; k < 3u; ++k)
            for (i32 tenth = -4; tenth <= 4; tenth += 2) {
                const double offset = tenth * 0.1 * f[k].rate * 0.99 + 1777.0; /* right in the middle it would count as a constant part */
                const u32 period = 240000000u / f[k].rate / f[k].looks;
                reset(&r);
                CHECK(ebm_radio_open(&r) == EBM_RADIO_OK && ebm_radio_tune(&r, path ? 5220000000ull : 2437000000ull, 0) == EBM_RADIO_OK);
                sim.dc = 0.25;
                CHECK(ebm_radio_set_gain(&r, 49u) == EBM_RADIO_OK);
                const double raw = (path ? 5220e6 : 2437e6) + offset - sim.lo;
                sim.hz = path ? raw : -raw;
                sim.size = k == 0u ? 18.0 : k == 1u ? 10.0 : 1.5;
                CHECK(ebm_radio_stream_start(&r, f[k].rate, 7u) == EBM_RADIO_RANGE && ebm_radio_stream_start(&r, f[k].rate, f[k].bits) == EBM_RADIO_OK);
                r.service = serve;
                work.calls = 0u;
                double re = 0.0, im = 0.0, all = 0.0;
                u32 n = 0u;
                u64 next = 0u;
                u32 shorter = 0u, none = 0u;
                for (u32 turn = 0u; turn < 60u; ++turn) {
                    const u32 bytes = 32u * (1u + rnd() % 128u), slow = work.was_slow;
                    work.cycles = rnd() % r.service_cycles;
                    if (turn % 13u == 12u) work.slow = 1u + rnd() % 300u;
                    if (turn % 7u == 6u) sim.t += (u64)rnd() << turn % 5u; /* up to 286 s */
                    const int got = ebm_radio_stream_read(&r, v, bytes, 0u, &b);
                    CHECK((r.spare_cycles < -60) == (work.was_slow != slow));
                    if (!got && work.was_slow != slow) { ++none; continue; } /* too little before the look that came too late. The next call counts it */
                    CHECK(got > 0 && got <= (int)bytes && got % 32 == 0 && b.samples == (u32)got * 8u / 2u / f[k].bits && b.rate_hz == f[k].rate && b.bits == f[k].bits && abs(b.if_hz) < 140);
                    CHECK(got == (int)bytes || work.was_slow != slow);
                    CHECK(!next ? !b.lost : b.lost && b.first == next + b.lost * f[k].looks * period);
                    next = b.first + (u64)(b.samples * f[k].looks) * period;
                    shorter += got != (int)bytes;
                    for (u32 m = 0u; m < b.samples; ++m, ++n) {
                        double i, q;
                        if (k == 0u) { i = v[2u * m] - 127.5; q = v[2u * m + 1u] - 127.5; }
                        else if (k == 1u) { i = (i32)((v[m] & 15u) ^ 8u) - 8; q = (i32)((v[m] >> 4) ^ 8u) - 8; }
                        else { i = 1.0 - 2.0 * (v[m / 4u] >> 2u * (m % 4u) & 1u); q = 1.0 - 2.0 * (v[m / 4u] >> (2u * (m % 4u) + 1u) & 1u); }
                        const double when = (double)(b.first + r.opened + (u64)(m * f[k].looks) * period) / 240e6;
                        const double at = 2.0 * PI * (path ? 1.0 : -1.0) * fmod(sim.hz * when, 1.0);
                        re += i * cos(at) + q * sin(at);
                        im += q * cos(at) - i * sin(at);
                        all += i * i + q * q;
                    }
                }
                const double size = hypot(re, im) / n, phase = atan2(im, re), rest = sqrt(fmax(0.0, all / n - size * size)), loud = k == 2u ? 4.0 / PI : sim.size * period / 3.0 * 64.0 / 512.0 / (k ? 8.0 : 1.0) / (path ? 2.0 : 4.0);
                if (getenv("SHOW")) printf("path %u bits %u offset %.0f: size %.3f of %.3f, phase %.4f, rest %.3f, shorter %u, none %u, calls %u\n", path, f[k].bits, offset, size, loud, phase, rest, shorter, none, work.calls);
                CHECK(fabs(phase) < (k == 2u ? 0.06 : 0.03) && size > loud * (k == 2u ? 0.9 : 0.90) && size < loud * 1.05 && rest < (k == 2u ? 0.75 : k ? 0.45 : 0.9));
                CHECK(shorter + none == 4u && work.calls > 100u && sim.writes > 3u && ebm_radio_stream_stop(&r) == EBM_RADIO_OK);
            }
}

int main(void)
{
    opening();
    streams();
    puts("radio_c5: all checks passed");
    return 0;
}
