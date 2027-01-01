/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Host suite for dsp/rf_sense.c, built at -O2 with ASan and UBSan by make check-rf_sense.
 *
 * The signals come from floating-point models in this file, not from the integer room that the self-check uses. All of them are
 * computed. They show that the arithmetic does what it says, not how well it works in a real room.
 *
 *   host_rf_sense_asan                  run the checks
 *   host_rf_sense_asan --session room   print the recording that web/sense.html replays. noise: its control */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pie_kernels.h"

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        exit(1); \
    } \
} while (0)

/* ---------- What the vector unit of the ESP32-S3 does, bit by bit ---------- */

static unsigned long g_vectors;

static int is_aligned(const void *p) { return ((uptr)p & 15u) == 0u; }

/* EE.VMULAS.S16.ACCX: eight products per step into 40 bits that saturate. pie_kernels_s3.S empties them every 62 steps. */
static i64 model_dot(const i16 *a, const i16 *b, u32 n)
{
    const i64 most = ((i64)1 << 39) - 1;
    i64 total = 0;
    u32 i = 0u;
    CHECK(is_aligned(a) && is_aligned(b)); /* otherwise the kernel falls back to plain code */
    while (n - i >= 8u) {
        i64 accx = 0;
        for (u32 step = 0u; step < 62u && n - i >= 8u; ++step, i += 8u, ++g_vectors) {
            for (u32 lane = 0u; lane < 8u; ++lane) accx += (i64)a[i + lane] * b[i + lane];
            accx = accx > most ? most : accx < -most - 1 ? -most - 1 : accx;
        }
        total += accx;
    }
    for (; i < n; ++i) total += (i64)a[i] * b[i];
    return total;
}

/* EE.VMUL.S16 with SAR 0 and 16 gives both halves of each square. Taking 2^30 off each keeps EE.VADDS.S32 from saturating, and
 * EE.XORQ puts 2^31 back. */
static void model_cmag2(const i16 *iq, u32 *out, u32 n)
{
    CHECK(is_aligned(iq) && is_aligned(out));
    for (u32 k = 0u; k < n; ++k) {
        i32 part[2];
        for (u32 j = 0u; j < 2u; ++j) {
            const u32 square = (u32)((i32)iq[2u * k + j] * iq[2u * k + j]);
            const u16 low = (u16)square, high = (u16)((square >> 16) - 0x4000u);
            part[j] = (i32)((u32)high << 16 | low);
        }
        const i64 sum = (i64)part[0] + part[1];
        CHECK(sum >= -2147483647LL - 1 && sum <= 2147483647LL);
        out[k] = (u32)(i32)sum ^ 0x80000000u;
        g_vectors += !(k & 7u);
    }
}

#define ebm_pie_dot_i16 model_dot
#define ebm_pie_cmag2_i16 model_cmag2
#include "../dsp/rf_sense.c"

/* ---------- Signals ---------- */

static const double TURN = 6.283185307179586;
static u64 g_random;

static void reseed(u64 n) { g_random = (n + 1u) * 0x9e3779b97f4a7c15u; }
static double uniform(void)
{
    g_random ^= g_random << 13;
    g_random ^= g_random >> 7;
    g_random ^= g_random << 17;
    return ((double)(g_random >> 12) + 0.5) / 4503599627370496.0;
}
static double gauss(void) { return sqrt(-2.0 * log(uniform())) * cos(TURN * uniform()); }

/* A place: fixed paths at random, and one by way of a person. */
typedef struct {
    u32 kind, channels, rate;
    u32 dt_us;                  /* since the frame before. 0: one period */
    double bpm, depth;          /* 0: nobody breathes. The breath turns the phase of the path by this many radians */
    double walk_from, walk_to, burst; /* seconds. The rest of the time nothing moves */
    double re[64], im[64], delay, phase, limb;
} place_t;

static place_t place(u32 kind, u32 channels, u32 rate, u64 n)
{
    place_t p;
    memset(&p, 0, sizeof p);
    reseed(n);
    p.kind = kind;
    p.channels = channels;
    p.rate = rate;
    p.depth = 0.4;
    p.walk_from = p.walk_to = p.burst = 1e9;
    for (u32 path = 0u; path < 5u; ++path) {
        const double size = path ? 15.0 * uniform() : 30.0, turn = TURN * uniform(), delay = path ? 0.3 * uniform() : 0.0;
        for (u32 k = 0u; k < channels; ++k) {
            const double carrier = 64.0 * k / channels; /* spread over the whole channel */
            p.re[k] += size * cos(turn + carrier * delay);
            p.im[k] += size * sin(turn + carrier * delay);
        }
    }
    p.delay = 0.02 + 0.15 * uniform();
    p.phase = kind == RF_SENSE_SCALAR ? TURN / 4.0 : TURN * uniform();
    return p;
}

static i8 to_i8(double v) { return (i8)lround(fmax(-127.0, fmin(127.0, v))); }

/* The frame at t seconds. CSI has receiver noise of one step in I and in Q, and a gain that wanders by 5 %. The others have the
 * noise of three ADC steps. */
static int next_frame(rf_sense_t *s, place_t *p, double t, i8 *iq)
{
    const int walks = t >= p->walk_from && t < p->walk_to, bursts = t >= p->burst && t < p->burst + 0.3;
    p->phase += TURN * (walks ? 1.8 : bursts ? 9.0 : 0.0) / p->rate;
    p->limb += TURN * (walks ? 3.1 : 0.0) / p->rate;
    const double cycle = TURN * p->bpm / 60.0 * t, breath = p->bpm > 0.0 ? sin(cycle) + 0.15 * sin(2.0 * cycle + 1.0) : 0.0;
    const double phase = p->phase + p->depth * breath, size = bursts ? 2.4 : 1.0, limb = walks ? 0.6 : 0.0;
    if (p->kind == RF_SENSE_SCALAR) {
        const double v = 2048.0 + 100.0 * (size * cos(phase) + limb * cos(p->limb)) + 3.0 * gauss();
        return rf_sense_push_scalar(s, (i32)lround(v) * RF_SENSE_STEP, p->dt_us);
    }
    if (p->kind == RF_SENSE_IQ) {
        const double i = 300.0 + 100.0 * (size * cos(phase) + limb * cos(p->limb)) + 3.0 * gauss();
        const double q = -200.0 + 100.0 * (size * sin(phase) + limb * sin(p->limb)) + 3.0 * gauss();
        return rf_sense_push_iq(s, (i32)lround(i) * RF_SENSE_STEP, (i32)lround(q) * RF_SENSE_STEP, p->dt_us);
    }
    const double gain = 1.0 + 0.05 * gauss();
    for (u32 k = 0u; k < p->channels; ++k) {
        const double carrier = 64.0 * k / p->channels, a = phase + carrier * p->delay, b = p->limb + carrier * 0.1;
        iq[2u * k] = to_i8(gain * (p->re[k] + 5.0 * (size * cos(a) + limb * cos(b))) + gauss());
        iq[2u * k + 1u] = to_i8(gain * (p->im[k] + 5.0 * (size * sin(a) + limb * sin(b))) + gauss());
    }
    return rf_sense_push_csi_i8(s, iq, p->dt_us);
}

static const struct { u32 kind, channels, rate; } g_input[3] = {
    { RF_SENSE_CSI, 64u, 20u }, { RF_SENSE_IQ, 1u, 50u }, { RF_SENSE_SCALAR, 1u, 100u }
};
static rf_sense_t s;
static i8 g_iq[128];

/* ---------- Checks ---------- */

static void test_arguments(void)
{
    i16 iq16[128] = { 0 };
    CHECK(sizeof s < 4096u);
    CHECK(!rf_sense_init(NULL, RF_SENSE_CSI, 64u, 20u) && !rf_sense_init(&s, 3u, 1u, 20u));
    CHECK(!rf_sense_init(&s, RF_SENSE_CSI, 0u, 20u) && !rf_sense_init(&s, RF_SENSE_CSI, 65u, 20u));
    CHECK(!rf_sense_init(&s, RF_SENSE_SCALAR, 1u, 9u) && !rf_sense_init(&s, RF_SENSE_SCALAR, 1u, 1001u));
    CHECK(rf_sense_init(&s, RF_SENSE_SCALAR, 0u, 10u) && s.channels == 1u);
    CHECK(!rf_sense_push_iq(&s, 1, 1, 1000000u) && !rf_sense_push_csi_i8(&s, g_iq, 1000000u) && !s.ticks); /* wrong kind */
    CHECK(rf_sense_init(&s, RF_SENSE_CSI, 64u, 10u));
    CHECK(!rf_sense_push_csi_i8(&s, NULL, 0u) && !rf_sense_push_csi_i16(&s, NULL, 0u) && !s.ticks);
    for (u32 i = 0u; i < 50u; ++i) CHECK(!rf_sense_push_csi_i16(&s, iq16, 0u) && !s.ticks); /* empty frames tell nothing */
}

/* Nothing moves: no motion, no burst, and above all no breathing rate. */
static void test_noise(void)
{
    unsigned long reports = 0u;
    for (u64 seed = 0u; seed < 10u; ++seed) {
        for (u32 way = 0u; way < 9u; ++way) {
            place_t p = way < 3u ? place(g_input[way].kind, g_input[way].channels, g_input[way].rate, seed) :
                        way == 3u ? place(RF_SENSE_CSI, 1u, 20u, seed) : place(RF_SENSE_SCALAR, 1u, 20u, seed);
            double drift = 0.0, slow[3] = { 0.0, 0.0, 0.0 };
            CHECK(rf_sense_init(&s, p.kind, p.channels, p.rate));
            for (u32 f = 0u; f < 180u * p.rate; ++f) {
                int made;
                double v = 0.0;
                const double white = gauss();
                if (way < 3u) made = next_frame(&s, &p, (double)f / p.rate, g_iq);
                else if (way == 3u) { /* one subcarrier without gain changes: it has no others to compare with */
                    g_iq[0] = to_i8(40.0 + white);
                    g_iq[1] = to_i8(-25.0 + gauss());
                    made = rf_sense_push_csi_i8(&s, g_iq, 0u);
                } else {
                    if (way == 4u) v = uniform() < 0.5 ? 1.0 : 0.0;           /* only the lowest bit flips */
                    else if (way == 5u) v = 7.0;                              /* constant */
                    else if (way == 6u) v = 0.25 * f / p.rate + 0.2 * white;  /* creeps through the steps of the ADC */
                    else if (way == 7u) v = drift += white / sqrt(p.rate);    /* random walk */
                    else {                                                    /* 1/f noise (Kellet's filter) */
                        slow[0] = 0.99765 * slow[0] + white * 0.0990460;
                        slow[1] = 0.96300 * slow[1] + white * 0.2965164;
                        slow[2] = 0.57000 * slow[2] + white * 1.0526913;
                        v = 5.0 * (slow[0] + slow[1] + slow[2] + white * 0.1848);
                    }
                    made = rf_sense_push_scalar(&s, (i32)lround(1000.0 + v) * RF_SENSE_STEP, 0u);
                }
                if (!made) continue;
                ++reports;
                CHECK(!s.report.breath_valid && !s.report.breath_bpm_x10);
                CHECK(s.report.state == RF_SENSE_QUIET && !s.report.impacts);
            }
        }
    }
    printf("noise: %lu reports from 10 seeds and 9 kinds of noise, all QUIET, no breathing rate\n", reports);
}

static void test_breathing(void)
{
    static const double rates[] = { 9.0, 12.0, 15.0, 20.0, 27.0 };
    double worst = 0.0;
    unsigned long shallow = 0u, found = 0u;
    for (u32 way = 0u; way < 3u; ++way) {
        for (u32 b = 0u; b < 5u; ++b) {
            for (u64 seed = 0u; seed < 4u; ++seed) {
                place_t p = place(g_input[way].kind, g_input[way].channels, g_input[way].rate, 100u + seed);
                p.bpm = rates[b];
                if (seed & 1u) p.depth = 0.1; /* shallow: half a step of int8 CSI */
                CHECK(rf_sense_init(&s, p.kind, p.channels, p.rate));
                for (u32 f = 0u; f < 60u * p.rate; ++f) {
                    const double t = (double)f / p.rate;
                    if (!next_frame(&s, &p, t, g_iq)) continue;
                    CHECK(s.report.breath_valid == (s.report.breath_bpm_x10 != 0u));
                    if (t < 37.0) CHECK(!s.report.breath_valid);
                    if (t >= 45.0 && seed & 1u) { ++shallow; found += s.report.breath_valid; }
                    else if (t >= 45.0) CHECK(s.report.breath_valid);
                    if (!s.report.breath_valid) continue;
                    CHECK(s.report.state == RF_SENSE_PRESENT_STILL && s.report.breath_snr_db_x10 >= 120);
                    worst = fmax(worst, fabs(s.report.breath_bpm_x10 / 10.0 - p.bpm));
                }
            }
        }
    }
    CHECK(worst <= 1.0 && found * 5u >= shallow * 4u);
    printf("breathing: 9, 12, 15, 20 and 27 per minute as CSI, I/Q and scalar, worst error %.1f per minute. Deep always found, "
           "shallow in %.0f %% of the reports\n", worst, 100.0 * found / shallow);
}

static void test_motion(void)
{
    for (u32 way = 0u; way < 3u; ++way) {
        for (u64 seed = 0u; seed < 5u; ++seed) {
            place_t p = place(g_input[way].kind, g_input[way].channels, g_input[way].rate, 200u + seed);
            p.walk_from = 6.0;
            p.walk_to = 20.0;
            CHECK(rf_sense_init(&s, p.kind, p.channels, p.rate));
            for (u32 f = 0u; f < 40u * p.rate; ++f) {
                const double t = (double)f / p.rate;
                if (!next_frame(&s, &p, t, g_iq)) continue;
                CHECK(!s.report.breath_valid && !s.report.impacts); /* neither the start nor the end of a walk is a burst */
                if (t > 7.5 && t < 20.0) CHECK(s.report.state == RF_SENSE_MOVING && s.report.motion > s.report.threshold);
                if (t < 6.0 || t > 25.0) CHECK(s.report.state == RF_SENSE_QUIET);
            }
            CHECK(s.report.calm_pct > 35u && s.report.calm_pct < 60u);

            /* Started during a walk, it takes that for noise. After 15 s of calm it knows better. */
            p.walk_from = 0.0;
            CHECK(rf_sense_init(&s, p.kind, p.channels, p.rate));
            for (u32 f = 0u; f < 45u * p.rate; ++f) {
                const double t = (double)f / p.rate;
                if (f == 35u * p.rate) p.walk_to = 45.0;
                if (next_frame(&s, &p, t, g_iq) && t > 37.0) CHECK(s.report.state == RF_SENSE_MOVING);
            }
        }
    }
    printf("motion: walks are MOVING within 1.5 s and over within 5 s, without a breathing rate\n");
}

static void test_burst(void)
{
    for (u32 way = 0u; way < 3u; ++way) {
        for (u64 seed = 0u; seed < 10u; ++seed) {
            for (int walks_on = 0; walks_on < 2; ++walks_on) {
                place_t p = place(g_input[way].kind, g_input[way].channels, 50u, 300u + seed);
                u32 seen = 0u;
                p.burst = 8.0;
                if (walks_on) { p.walk_from = 8.3; p.walk_to = 99.0; } /* no calm after it, so it is motion and not a burst */
                CHECK(rf_sense_init(&s, p.kind, p.channels, p.rate));
                for (u32 f = 0u; f < 16u * p.rate; ++f) {
                    const double t = (double)f / p.rate;
                    if (!next_frame(&s, &p, t, g_iq)) continue;
                    if (s.report.state == RF_SENSE_IMPACT_SPIKE) { CHECK(t > 9.0 && t < 13.0); ++seen; }
                }
                CHECK(s.report.impacts == (walks_on ? 0u : 1u) && (seen >= 4u) == !walks_on);
            }
        }
    }
    printf("burst: IMPACT_SPIKE once, 2 s after it, and not when a walk follows\n");
}

/* The same room as int8, as int16, at 200 times the size, and with a random phase per packet. */
static void test_csi_input(void)
{
    static rf_sense_t other[3];
    static const u32 counts[] = { 64u, 52u, 30u, 9u };
    for (u32 c = 0u; c < 4u; ++c) {
        place_t p = place(RF_SENSE_CSI, counts[c], 50u, 400u + c);
        p.bpm = 15.0;
        CHECK(rf_sense_init(&s, RF_SENSE_CSI, counts[c], 50u));
        for (u32 i = 0u; i < 3u; ++i) CHECK(rf_sense_init(&other[i], RF_SENSE_CSI, counts[c], 50u));
        for (u32 f = 0u; f < 50u * 50u; ++f) {
            i16 same[128], large[128], turned[128];
            const int made = next_frame(&s, &p, f / 50.0, g_iq);
            const double angle = TURN * uniform();
            for (u32 k = 0u; k < counts[c]; ++k) {
                const double i = 200.0 * g_iq[2u * k], q = 200.0 * g_iq[2u * k + 1u];
                same[2u * k] = g_iq[2u * k];
                same[2u * k + 1u] = g_iq[2u * k + 1u];
                large[2u * k] = (i16)i;
                large[2u * k + 1u] = (i16)q;
                turned[2u * k] = (i16)lround(i * cos(angle) - q * sin(angle));
                turned[2u * k + 1u] = (i16)lround(i * sin(angle) + q * cos(angle));
            }
            CHECK(rf_sense_push_csi_i16(&other[0], same, 0u) == made && rf_sense_push_csi_i16(&other[1], large, 0u) == made);
            CHECK(rf_sense_push_csi_i16(&other[2], turned, 0u) == made);
            if (!made) continue;
            CHECK(!memcmp(&s.report, &other[0].report, sizeof s.report));
            for (u32 i = 1u; i < 3u; ++i) CHECK(s.report.state == other[i].report.state);
        }
        for (u32 i = 0u; i < 3u; ++i) CHECK(other[i].report.breath_valid && abs((int)other[i].report.breath_bpm_x10 - 150) <= 5);
    }
    printf("csi: int8 and int16 agree bit for bit. Size and packet phase change nothing. 64, 52, 30 and 9 subcarriers\n");
}

/* Wi-Fi packets do not come at a fixed rate: beacons every 102.4 ms, other packets at random. */
static void test_packets(void)
{
    place_t p = place(RF_SENSE_CSI, 52u, 20u, 500u);
    double t = 0.0, beacon = 0.0, before = 0.0;
    u32 valid = 0u;
    p.bpm = 12.0;
    CHECK(rf_sense_init(&s, RF_SENSE_CSI, 52u, 20u));
    while (t < 70.0) {
        const double other = t - log(uniform()) / 6.0; /* six per second on average */
        if (other < beacon + 0.1024) t = other;
        else t = beacon += 0.1024;
        p.dt_us = 1u + (u32)((t - before) * 1e6);
        before = t;
        (void)next_frame(&s, &p, t, g_iq);
        valid += s.report.breath_valid;
    }
    CHECK(valid && s.report.breath_valid && abs((int)s.report.breath_bpm_x10 - 120) <= 5);

    /* 3 s without a packet: the window starts over, the clock goes on. */
    const u32 t_ms = s.report.t_ms;
    for (u32 f = 0u; f < 10u; ++f) (void)rf_sense_push_csi_i8(&s, g_iq, f ? 100000u : 3000000u);
    CHECK(s.report.t_ms >= t_ms + 3400u && s.report.t_ms <= t_ms + 4400u && !s.report.breath_valid && s.report.calm_pct < 5u);

    /* The same gap while it still learns the noise. */
    for (u64 seed = 0u; seed < 10u; ++seed) {
        p = place(RF_SENSE_CSI, 52u, 20u, 510u + seed);
        CHECK(rf_sense_init(&s, RF_SENSE_CSI, 52u, 20u));
        for (u32 f = 0u; f < 60u * 20u; ++f) {
            p.dt_us = f == 5u ? 3000000u : 50000u;
            if (next_frame(&s, &p, f / 20.0, g_iq)) CHECK(s.report.state == RF_SENSE_QUIET);
        }
    }
    printf("packets: irregular arrival is fine. A gap of 3 s starts the window over, and does not cut the learning short\n");
}

/* Values at the rails, random ones, and time stamps that jump: no sanitizer complains, and every report makes sense. */
static void test_any_input(void)
{
    static const i16 rails[] = { -32768, -32767, -1, 0, 1, 32767 };
    unsigned long reports = 0u;
    reseed(700u);
    for (u32 round = 0u; round < 240u; ++round) {
        const u32 kind = round % 3u;
        const int at_rails = uniform() < 0.5, steady = uniform() < 0.5;
        CHECK(rf_sense_init(&s, kind, 1u + (u32)(64.0 * uniform()), 10u + (u32)(991.0 * uniform())));
        for (u32 f = 0u; f < 800u; ++f) {
            char line[RF_SENSE_LINE_MAX];
            i16 v[128];
            for (u32 i = 0u; i < 128u; ++i) v[i] = at_rails ? rails[(u32)(6.0 * uniform())] : (i16)floor(65536.0 * uniform() - 32768.0);
            const double jump = uniform();
            const u32 dt_us = steady ? 100000u : jump < 0.3 ? 0u : jump < 0.99 ? (u32)(300000.0 * uniform()) : 0xffffffffu;
            const int made = kind == RF_SENSE_CSI ? rf_sense_push_csi_i16(&s, v, dt_us) :
                             kind == RF_SENSE_IQ ? rf_sense_push_iq(&s, v[0] * 65536, v[1], dt_us) : rf_sense_push_scalar(&s, v[0] * 65536, dt_us);
            const rf_sense_report_t *r = &s.report;
            if (!made) continue;
            ++reports;
            CHECK(r->state <= RF_SENSE_IMPACT_SPIKE && r->calm_pct <= 100u && r->breath_snr_db_x10 >= 0 && r->breath_snr_db_x10 <= 600);
            CHECK(r->breath_valid ? r->breath_bpm_x10 >= 85u && r->breath_bpm_x10 <= 275u : !r->breath_bpm_x10 && r->state != RF_SENSE_PRESENT_STILL);
            for (u32 i = 0u; i < RF_SENSE_CELLS; ++i) CHECK(r->sub[i] < 100u && r->band[i] < 100u);
            CHECK(rf_sense_line(&s, "any", line) < RF_SENSE_LINE_MAX);
        }
    }
    CHECK(reports > 10000u);
    printf("any input: %lu reports from values at the rails, random values and jumping time stamps all make sense\n", reports);
}

static void test_envelope(void)
{
    static i16 block[2048] __attribute__((aligned(16)));
    reseed(600u);
    for (u32 n = 1u; n <= 1024u; n = n * 2u + 1u) {
        double sum = 0.0;
        for (u32 i = 0u; i < 2u * n; ++i) { block[i] = (i16)lround(600.0 * gauss()); sum += (double)block[i] * block[i]; }
        CHECK(fabs(rf_sense_envelope(block, n) - 8.0 * sqrt(sum / n)) <= 1.0);
    }
    for (u32 i = 0u; i < 2048u; ++i) block[i] = -32768;
    CHECK(fabs(rf_sense_envelope(block, 1024u) - 262144.0 * sqrt(2.0)) < 8.0); /* 16 bits are right */
    CHECK(!rf_sense_envelope(block, 0u) && !rf_sense_envelope(NULL, 1u));
    printf("envelope: right for blocks of 1 to 1023 pairs and at the rails\n");
}

/* The whole engine once with the model of the vector unit and once in plain C. */
static void test_check_and_vectors(void)
{
    rf_sense_check_t vector, plain;
    g_vectors = 0u;
    const int ok = rf_sense_check(&s, 1u, NULL, NULL, &vector);
    const unsigned long used = g_vectors;
    (void)rf_sense_check(&s, 0u, NULL, NULL, &plain);
    CHECK(used > 50000u && g_vectors == used);
    CHECK(vector.passed == 31u && !vector.false_breaths && plain.passed == 31u && plain.hash == vector.hash);
    printf("self-check: all 5 scenes, hash %08x with the vector model (%lu steps) and in plain C\n", vector.hash, used);
    CHECK(ok && "RF_SENSE_CHECK_HASH in dsp/rf_sense.h is out of date");
}

static void test_line(void)
{
    static const char start[] = "SENSE1 {\"v\":1,\"src\":\"abcdefghijklmno\",";
    char line[RF_SENSE_LINE_MAX + 1u];
    rf_sense_report_t *r = &s.report;
    CHECK(rf_sense_init(&s, RF_SENSE_CSI, 64u, 20u));
    memset(r, 0xff, sizeof *r); /* the longest numbers, except where 0 or -1 is not */
    r->state = RF_SENSE_PRESENT_STILL;
    r->level_x10 = r->breath_snr_db_x10 = -2147483647 - 1;
    for (u32 i = 0u; i < RF_SENSE_TRACE; ++i) r->trace[i] = -32768;
    memset(line, '#', sizeof line);
    const u32 length = rf_sense_line(&s, "abcdefghijklmnopqrstuvwxyz", line);
    CHECK(length == strlen(line) && length < RF_SENSE_LINE_MAX && !strncmp(line, start, sizeof start - 1u));
    CHECK(!strcmp(line + length - 3u, "]}\n") && !strcmp(rf_sense_state_name(4u), "UNKNOWN"));
    printf("line: %u bytes at most\n", length);
}

/* ---------- The recording ---------- */

static int print_session(const char *name)
{
    static const struct { u32 scene, seconds; } room[] = { { RF_SENSE_QUIET, 8u }, { RF_SENSE_MOVING, 10u },
        { RF_SENSE_PRESENT_STILL, 56u }, { RF_SENSE_IMPACT_SPIKE, 8u }, { RF_SENSE_QUIET, 10u } }, noise[] = { { RF_SENSE_QUIET, 50u } };
    const int control = !strcmp(name, "noise");
    const u32 parts = control ? 1u : 5u;
    rf_sense_room_t r;
    char line[RF_SENSE_LINE_MAX];
    if (!control && strcmp(name, "room")) return 2;
    CHECK(rf_sense_init(&s, RF_SENSE_CSI, 52u, 20u));
    rf_sense_room_init(&r, control ? 7u : 6u, 20u, 150u);
    for (u32 i = 0u; i < parts; ++i) {
        for (u32 f = 0u; f < 20u * (control ? noise[i].seconds : room[i].seconds); ++f) {
            rf_sense_room_frame(&r, control ? noise[i].scene : room[i].scene, g_iq, 52u);
            if (rf_sense_push_csi_i8(&s, g_iq, 0u)) { (void)rf_sense_line(&s, "computed", line); fputs(line, stdout); }
        }
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc == 3 && !strcmp(argv[1], "--session")) return print_session(argv[2]);
    test_arguments();
    test_noise();
    test_breathing();
    test_motion();
    test_burst();
    test_csi_input();
    test_packets();
    test_any_input();
    test_envelope();
    test_line();
    test_check_and_vectors();
    printf("rf_sense: all passed, %u bytes of state per sensor\n", (unsigned)sizeof s);
    return 0;
}
