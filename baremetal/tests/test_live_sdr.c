/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Runs apps/live_sdr_c5_main.c on a PC, with a simulated radio.
 *
 * The radio is a list of carriers with their real frequencies. The PLL is where the program's tuning word puts it, and a look at the sums returns the
 * exact integral of all carriers up to that moment, to the CPU cycle. The PC fetches a USB packet 85 us after it is complete. So the frames that come
 * out show whether tuning, filters, sides, the restarts of the hardware window and the commands are right. What it can't show is whether the chip is
 * fast enough: here only looks, waiting and USB take time.
 *
 *   test_live_sdr            run all checks
 *   test_live_sdr --board    play a board on stdin and stdout, for tests/test_sdr_bridge.py */
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "live_sdr_host.h"

#define PI 3.14159265358979323846
#define CHECK(c) do { if (!(c)) { printf("FAILED line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

u8 sim_ring[196608];
u32 g_crc_tab[256];

static struct { double hz, size; } g_air[8]; /* carriers: frequency in Hz, amplitude in steps of the converter */
static u32 g_carriers;
static double g_noise = 0.0, g_constant[2] = { 3.0, -2.0 }; /* noise per value of the converter, and what the offset DACs leave */

static struct {
    double t, begin, window, noise[2], noise_at, lo;
    double work;                  /* cycles that a program still has to spend on the last look, a guess */
    int path, lna, touched;
    double taken;                 /* when the PC has the packet */
    double until;                 /* the scene ends */
    const u8 *in; u32 in_left; double in_at;
    u8 packet[64]; u32 filled;
    u32 gain;
} g_sim;
static struct { int deaf, warm, adrift; u32 power, clock; double after; } g_fault; /* the PC does not read. Too hot. No lock. Bits of the transmitter that
                                                                         * go on this many seconds after the start */
static u8 *g_out;
static u32 g_len, g_size;
static jmp_buf g_end;
static const double g_start = 4294967296.0 - 30e6; /* the cycle counter starts again right at the beginning */
static int g_live; /* --board */
static u32 g_second; /* the bytes from here on arrive 2.8 s later */

static void emit(const u8 *p, u32 n)
{
    if (g_live) { while (n) { ssize_t k = write(1, p, n); if (k <= 0) exit(0); p += k; n -= (u32)k; } return; }
    if (g_len + n > g_size) { g_size = 2u * (g_len + n); g_out = realloc(g_out, g_size); CHECK(g_out); }
    memcpy(g_out + g_len, p, n);
    g_len += n;
}

/* Normal noise, from a table because it is needed four times per look. */
static double normal(void)
{
    static double table[4096];
    static u32 x = 1u;
    if (table[0] == 0.0)
        for (u32 k = 0u; k < 4096u; k += 2u) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            const double size = sqrt(-2.0 * log((k + 1.0) / 4097.0)), turn = 2.0 * PI * x / 4294967296.0;
            table[k] = size * cos(turn);
            table[k + 1u] = size * sin(turn);
        }
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return table[x >> 20];
}

static void spend(double cycles)
{
    g_sim.t += cycles + g_sim.work;
    g_sim.work = 0.0;
    if (!g_live && g_sim.t > g_sim.until) longjmp(g_end, 1);
}

u32 now(void) { spend(3.0); return (u32)(u64)g_sim.t; }

/* The sum over all values of the converter from begin to t, or to the end of the window, in 1/64 of a step. A path that mirrors turns every carrier the
 * other way. */
static i32 sum(u32 part)
{
    const double end = g_sim.begin + g_sim.window, a = g_sim.begin / 240e6, b = (g_sim.t < end ? g_sim.t : end) / 240e6, side = g_sim.path ? 1.0 : -1.0;
    double v = g_constant[part] * (b - a);
    for (u32 k = 0u; k < g_carriers; ++k) {
        const double f = side * (g_air[k].hz - g_sim.lo);
        if (fabs(f) > 12e6) continue; /* the filter in front of the converter */
        const double w = 2.0 * PI * f;
        v += fabs(f) < 1e-3 ? (part ? 0.0 : g_air[k].size * (b - a)) : g_air[k].size / w * (part ? cos(w * a) - cos(w * b) : sin(w * b) - sin(w * a));
    }
    if (g_noise > 0.0) {
        const double dt = (g_sim.t - g_sim.noise_at) / 3.0;
        for (u32 c = 0u; c < 2u; ++c) g_sim.noise[c] += normal() * g_noise * sqrt(dt > 0.0 ? dt : 0.0);
        g_sim.noise_at = g_sim.t;
        v += g_sim.noise[part] / 80e6;
    }
    return (i32)(i64)floor(v * 80e6 * 64.0);
}

static u32 bits(void);
/* A look takes 15 cycles for each sum. The next window starts 39 cycles after the second. */
i32 look_i(regs_t radio) { (void)radio; const i32 v = sum(0u); g_sim.t += 15.0; g_sim.work = bits() == 1u ? 20.0 : 90.0; return v; }
i32 look_q(regs_t radio) { (void)radio; const i32 v = sum(1u); g_sim.t += 15.0; g_sim.work = bits() == 1u ? 20.0 : 90.0; return v; }
void window_start(regs_t radio, u32 off, u32 on) { (void)radio; (void)off; (void)on; g_sim.begin = g_sim.noise_at = g_sim.t + 24.0; g_sim.t += 30.0; g_sim.noise[0] = g_sim.noise[1] = 0.0; }

void port_put(regs_t usb, u32 b) { (void)usb; g_sim.t += 19.0; CHECK(!g_fault.deaf && g_sim.t >= g_sim.taken); CHECK(g_sim.filled < 64u); g_sim.packet[g_sim.filled++] = (u8)b; }
void port_send(regs_t usb) { (void)usb; g_sim.t += 19.0; emit(g_sim.packet, g_sim.filled); g_sim.filled = 0u; g_sim.taken = g_sim.t + 20400.0; }

static int board_in(u8 *out)
{
    static double looked;
    static u8 kept; static int have;
    if (!have) {
        if (g_sim.t - looked < 24000.0) return 0;
        looked = g_sim.t;
        fd_set set; struct timeval zero = { 0, 0 };
        FD_ZERO(&set); FD_SET(0, &set);
        if (select(1, &set, 0, 0, &zero) <= 0) return 0;
        if (read(0, &kept, 1) != 1) exit(0);
        looked = -1e18;
        have = 1;
    }
    if (out) { *out = kept; have = 0; }
    return 1;
}
static int waiting(void) { return g_live ? board_in(0) : g_sim.in_left && g_sim.t >= g_sim.in_at; }
u32 port_state(regs_t usb) { (void)usb; g_sim.t += 20.0; return (!g_fault.deaf && g_sim.t >= g_sim.taken ? 2u : 0u) | (waiting() ? 4u : 0u); }
static int faulty(void) { return g_sim.t - g_start > g_fault.after * 240e6; }
u32 tx_power(void) { g_sim.t += 69.0; return 0xEE800000u | (faulty() ? g_fault.power : 0u); }
int try_get(u8 *out)
{
    spend(20.0);
    if (g_live) return board_in(out);
    if (!g_sim.in_left || g_sim.t < g_sim.in_at) return 0;
    *out = *g_sim.in++;
    --g_sim.in_left;
    if (g_second && !--g_second) g_sim.in_at = g_sim.t + 2.8 * 240e6;
    return 1;
}

void put(u8 b) { emit(&b, 1u); }
void text(const char *s) { emit((const u8 *)s, (u32)strlen(s)); }
void number(u32 x) { char s[12]; emit((u8 *)s, (u32)sprintf(s, "%u", x)); }
void snumber(i32 x) { char s[12]; emit((u8 *)s, (u32)sprintf(s, "%d", x)); }
void newline(void) { put('\n'); }
void line(const char *key, u32 x) { char s[80]; emit((u8 *)s, (u32)sprintf(s, "%s=%08x\n", key, x)); }
void flush(void) {}
void send_log(void) {}
void command(u8 expected) { u8 b = 0u; text("Send G to start\n"); while (!try_get(&b) || b != expected) (void)now(); }
u32 temperature(void) { return 100u; }
void delay_us(u32 us) { g_sim.t += 240.0 * us; }
void ebm_emit_who1(const char *id, u32 psram, int rx) { (void)psram; (void)rx; text("WHO1 {\"firmware_id\":\""); text(id); text("\"}\n"); }
int c5_rf_rx_init(void) { return 1; }
void c5_rf_rx_deinit(void) { g_sim.lna = 0; }
int c5_rfpll_tune_rx_khz(u32 mhz, i32 khz, u8 path, i8 tm7, u8 r6, i16 seed, u32 word, c5_rfpll_point_t *p)
{
    CHECK(khz == 0 && tm7 == -1 && r6 == 3u && seed == -1 && word != 0u);
    memset(p, 0, sizeof *p);
    g_sim.path = path;
    g_sim.lo = 48e6 * (double)((word & ~1u) + (1u << 24)) / 262144.0 * (path ? 0.75 : 1.0 / 3.0); /* the chip ignores the lowest bit */
    CHECK(fabs(g_sim.lo / 1e6 - mhz) <= 1.0);
    if (g_live) {
        g_air[2].hz = 48e6 * floor(g_sim.lo / 48e6 + 0.5);     /* the nearest harmonic of the chip's own crystal */
        g_air[3].hz = g_sim.lo + (path ? -41000.0 : 41000.0); /* and a spur, which follows the PLL */
    }
    p->cal_ok = !g_fault.adrift;
    g_sim.t += 240000.0;
    return 1;
}
int c5_rx_set_lna_vga(u8 path, u32 mhz, int lna, u32 mix, u32 vga) { (void)path; (void)mhz; (void)mix; g_sim.lna = lna; g_sim.gain = vga; return 1; }
void c5_rx_null_offset(int measure, i32 left[2]) { g_sim.t += measure ? 5e6 : 1e6; left[0] = (i32)(g_constant[0] * 256.0); left[1] = (i32)(g_constant[1] * 256.0); }
void c5_rx_iq_prepare(u32 n, u32 words[2]) { CHECK(n < 32768u); g_sim.window = 3.0 * (n + 1u); words[0] = words[1] = 0u; }
u32 c5_tx_clock(void) { g_sim.t += 17.0; return 0x1FFu | (faulty() ? g_fault.clock : 0u); }
void c5_rf_tx_touched(void) { ++g_sim.touched; }
int c5_rx_tx_is_clean(void) { if ((tx_power() & C5_TX_POWER) || (c5_tx_clock() & C5_TX_CLOCK)) c5_rf_tx_touched(); return !g_sim.touched; }
u32 c5_rf_tx_touched_count(void) { return (u32)g_sim.touched; }
void c5_tsens_power(int on) { (void)on; }
u32 c5_tsens_now(void) { return g_fault.warm ? 200u : 120u; }
u32 c5_tsens_raw_too_hot(void) { return 190u; }
i32 c5_tsens_cal_c_x100(u32 raw) { return (i32)raw * 30; }
int c5_usb_can_write(void) { return 1; }
int c5_usb_drain(void) { return 1; }
void c5_crc32c_table_init(void)
{
    for (u32 b = 0u; b < 256u; ++b) { u32 c = b; for (u32 j = 0u; j < 8u; ++j) c = (c >> 1) ^ (c & 1u ? 0x82f63b78u : 0u); g_crc_tab[b] = c; }
}

#include "../apps/live_sdr_c5_main.c"
#undef main
static u32 bits(void) { return g_mode.bits; }

/* ---- What came out ---- */

typedef struct { double (*z)[2]; u32 n, frames, first_seq, gaps; char said[4096]; } take_t;

static u32 get32(const u8 *p) { return p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24; }

/* Text and samples, in the unit of the format. Every frame has to be whole and right. */
static void parse(take_t *k)
{
    u32 at = 0u, said = 0u, expected = 0u;
    memset(k, 0, sizeof *k);
    k->z = malloc((size_t)g_len * 4u * sizeof *k->z);
    CHECK(k->z);
    while (at < g_len) {
        if (at + 28u > g_len || memcmp(g_out + at, "EBM1\1", 5u)) { if (said < sizeof k->said - 1u) k->said[said++] = (char)g_out[at]; ++at; continue; }
        const u8 *f = g_out + at, *p = f + 28;
        const u32 flags = f[5], codec = f[6], seq = get32(f + 8), n = get32(f + 16), size = get32(f + 20);
        CHECK(size == PAYLOAD && !f[7] && !get32(f + 12));
        if (at + 28u + size > g_len) break; /* the end of the scene cuts it off */
        u32 crc = 0xffffffffu;
        for (u32 b = 0u; b < 24u; ++b) crc = c5_crc32c_byte(crc, f[b]);
        for (u32 b = 0u; b < size; ++b) crc = c5_crc32c_byte(crc, p[b]);
        CHECK(~crc == get32(f + 24));
        if (!k->frames) k->first_seq = seq; else if (seq != expected) { if (seq > expected) k->gaps += seq - expected; }
        expected = seq + 1u;
        ++k->frames;
        if (codec == 0u) { CHECK(flags == 0u && n == size / 2u); for (u32 b = 0u; b < size; b += 2u) { k->z[k->n][0] = p[b] - 127.5; k->z[k->n++][1] = p[b + 1u] - 127.5; } }
        else if (codec == 2u) { CHECK(flags == 4u && n == 2u * size); for (u32 b = 0u; b < size; ++b) { k->z[k->n][0] = ((p[b] & 15) ^ 8) - 8; k->z[k->n++][1] = ((p[b] >> 4) ^ 8) - 8; } }
        else { CHECK(codec == 3u && flags == 4u && n == 8u * size); for (u32 b = 0u; b < 4u * size; ++b) { const u32 v = p[b / 4u] >> (2u * (b & 3u)); k->z[k->n][0] = v & 1u ? -1.0 : 1.0; k->z[k->n++][1] = v & 2u ? -1.0 : 1.0; } }
        at += 28u + size;
    }
}

/* The amplitude of a tone at f, over whole numbers of samples, with a window whose side lobes are 92 dB down. */
static double tone(const take_t *k, double f, double rate)
{
    double re = 0.0, im = 0.0, all = 0.0;
    for (u32 n = 0u; n < k->n; ++n) {
        const double u = 2.0 * PI * (n + 0.5) / k->n, w = 0.35875 - 0.48829 * cos(u) + 0.14128 * cos(2.0 * u) - 0.01168 * cos(3.0 * u), a = -2.0 * PI * fmod(f / rate * n, 1.0);
        re += w * (k->z[n][0] * cos(a) - k->z[n][1] * sin(a));
        im += w * (k->z[n][0] * sin(a) + k->z[n][1] * cos(a));
        all += w;
    }
    return hypot(re, im) / all;
}
static double db(double x) { return 20.0 * log10(x + 1e-12); }

/* Run the program with these commands from the PC, for this long. at: when the bytes behind the first 11 arrive. */
static take_t scene(const u8 *in, u32 n, double seconds)
{
    take_t k;
    memset(&g_want, 0, sizeof g_want);
    g_want.hz = 2437000000ull; g_want.rate = 250000u; g_want.gain = 496u;
    memset(&g_sim, 0, sizeof g_sim);
    g_sim.in = in; g_sim.in_left = n;
    g_sim.t = g_start;
    g_sim.until = g_sim.t + seconds * 240e6;
    g_len = 0u;
    if (!setjmp(g_end)) (void)live_main();
    parse(&k);
    return k;
}

static u32 cmd(u8 *p, u32 id, u32 v) { p[0] = (u8)id; p[1] = (u8)(v >> 24); p[2] = (u8)(v >> 16); p[3] = (u8)(v >> 8); p[4] = (u8)v; return 5u; }
static u32 start(u8 *p, u32 rate, u64 hz, u32 way)
{
    u32 n = 0u;
    p[n++] = 'G';
    n += cmd(p + n, 2u, rate);
    if (way) n += cmd(p + n, 65u, way);
    if (hz >> 32) n += cmd(p + n, 64u, (u32)(hz >> 32));
    return n + cmd(p + n, 1u, (u32)hz);
}
static void air(u32 n, const double (*c)[2]) { g_carriers = n; for (u32 k = 0u; k < n; ++k) { g_air[k].hz = c[k][0]; g_air[k].size = c[k][1]; } }

static void test_filtered(void)
{
    static const struct { u32 rate; u64 hz; double unit; } k_modes[] = {
        { 250000u, 2437000000ull, 80.0 * 64.0 / 512.0 / 4.0 }, { 200000u, 5220000000ull, 100.0 * 64.0 / 512.0 / 2.0 }, { 100000u, 2140000000ull, 200.0 * 64.0 / 1024.0 / 4.0 },
        { 400000u, 2612000000ull, 100.0 * 64.0 / 512.0 / 32.0 }, { 480000u, 5745000000ull, 250.0 / 3.0 * 64.0 / 512.0 / 16.0 }
    };
    for (u32 m = 0u; m < 5u; ++m) {
        const double rate = k_modes[m].rate, hz = (double)k_modes[m].hz, unit = k_modes[m].unit;
        const int small = k_modes[m].rate > 250000u;
        u8 in[32];
        const u32 n = start(in, k_modes[m].rate, k_modes[m].hz, 0u);
        double worst = 0.0;
        /* A carrier at each place in the band comes out with its size, on its side and nowhere else. The noise is about one step of the output, as in a
         * real receiver: without it, the steps would hide or distort whatever is smaller. */
        g_noise = 1.0 / unit * sqrt(80e6 / rate);
        for (i32 p = -4; p <= 4; ++p) {
            if (!p) continue;
            const double f = p * 0.1 * rate + 37.0, size = (small ? 4.0 : 80.0) / unit;
            air(1u, (const double[][2]){ { hz + f, size } });
            take_t k = scene(in, n, (small ? 60000.0 : 24000.0) / rate + 0.03);
            CHECK(k.frames > 15u && !k.gaps && strstr(k.said, "TUNED") && strstr(k.said, " tx=0\n"));
            const double shift = hz - g_sim.lo, a = db(tone(&k, f + shift, rate) / (size * unit)), image = db(tone(&k, -f - shift, rate) / (size * unit)), zero = tone(&k, 0.0, rate);
            if (fabs(a) > worst) worst = fabs(a);
            CHECK(fabs(shift) <= 138.0);
            CHECK(fabs(a) < (small ? 0.9 : 0.3));
            CHECK(image < (small ? -44.0 : -60.0)); /* the chip itself makes one of -26 dB */
            CHECK(zero < (small ? 0.15 : 0.6));
            /* The hardware window starts again every 96,000 cycles. That must not leave lines around the carrier. */
            if (!small) for (i32 s = -3; s <= 3; ++s) { const double g = f + shift + s * 240e6 / (96000.0 - fmod(96000.0, 240e6 / rate / 4.0)); if (s && fabs(g) < 0.45 * rate) CHECK(db(tone(&k, g, rate) / (size * unit)) < -52.0); }
            free(k.z);
        }
        /* What lies beside the band stays out. The restarts of the hardware window let through less than a thousandth of it, because a sample there is cut short. */
        double leak = -200.0;
        if (!small) for (u32 q = 0u; q < 6u; ++q) {
            static const double k_beside[6] = { 0.62, -0.75, 1.13, -1.6, 2.2, -3.1 }; /* times the rate */
            const double f = k_beside[q] * rate + 11.0, size = 100.0 / unit;
            air(1u, (const double[][2]){ { hz + f, size } });
            take_t k = scene(in, n, 24000.0 / rate + 0.03);
            const double shift = hz - g_sim.lo, folded = remainder(f + shift, rate), a = db(tone(&k, folded, rate) / 100.0);
            if (a > leak) leak = a;
            free(k.z);
        }
        if (!small) CHECK(leak < -60.0);
        printf("  %7.0f per second at %.0f MHz: size within %.2f dB from -0.4 to +0.4%s", rate, hz / 1e6, worst, small ? "\n" : "");
        if (!small) printf(", beside it at most %.0f dB\n", leak);
    }
    g_noise = 0.0;
}

static void test_one_bit(void)
{
    /* Two weak carriers in noise, on both paths: right side, right place, and 2 / pi of the power of a perfect receiver. */
    for (u32 path = 0u; path < 2u; ++path) {
        const u64 hz = path ? 5500000000ull : 2355000000ull;
        u8 in[32];
        const u32 n = start(in, 1920000u, hz, 0u);
        const double sigma = 6.0; /* of I and of Q, per sample of 41.7 values */
        g_noise = sigma * sqrt(41.667);
        air(2u, (const double[][2]){ { (double)hz + 310000.0, 1.2 }, { (double)hz - 470000.0, 1.2 } });
        take_t k = scene(in, n, 0.25);
        CHECK(k.frames > 40u && !k.gaps && strstr(k.said, "bits=1"));
        const double shift = (double)hz - g_sim.lo, right = sqrt(2.0 / PI) * 1.2 / sigma;
        const double a = tone(&k, 310000.0 + shift, 1.92e6) / right, b = tone(&k, -470000.0 + shift, 1.92e6) / right, image = tone(&k, -310000.0 - shift, 1.92e6) / right;
        printf("  1 bit at %u MHz: carriers at %.2f and %.2f of what theory says, image at %.2f\n", (u32)(hz / 1000000u), a, b, image);
        CHECK(a > 0.85 && a < 1.1 && b > 0.75 && b < 1.1 && image < 0.25);
        free(k.z);
    }
    g_noise = 0.0;
}

/* For 507 KB/s, each packet has to be written within 39 us, while the looks go on. */
static void test_long(void)
{
    static const u32 k_rates[3] = { 250000u, 480000u, 1920000u };
    air(0u, 0);
    for (u32 m = 0u; m < 3u; ++m) {
        u8 in[32];
        u32 n = start(in, k_rates[m], 2437000000ull, 0u);
        const u32 first = n;
        n += cmd(in + n, 4u, 496u); /* the next command ends the stream */
        g_second = first;
        take_t k = scene(in, n, 3.0);
        const char *end = strstr(k.said, "ENDED command");
        CHECK(end && strstr(end, " lost=0 ") && strstr(end, " late=0 ") && !k.gaps && k.frames > 2.0 * k_rates[m] / (PAYLOAD * 4u / g_mode.bits));
        free(k.z);
    }
    g_second = 0u;
    puts("  nothing lost in 3 s with any format");
}

static void test_commands(void)
{
    u8 in[64];
    take_t k;
    air(1u, (const double[][2]){ { 751030000.0 * 3.0, 20.0 } });
    /* Through 1/3: the PLL goes to three times the frequency. */
    k = scene(in, start(in, 250000u, 751000000ull, 1u << 8 | 3u), 0.1);
    CHECK(strstr(k.said, "TUNED rf_mhz=751.000000 way=1/3 lo_mhz=2253.0000") && strstr(k.said, " path=2g mirrored=1 "));
    CHECK(fabs(g_sim.lo - 2253e6) <= 62.0 && k.frames > 5u);
    free(k.z);
    /* The third harmonic of the PLL, which arrives mirrored: twice mirrored is straight. */
    k = scene(in, start(in, 250000u, 6489600000ull, 1u << 16 | 3u << 8 | 1u), 0.1);
    CHECK(strstr(k.said, "TUNED rf_mhz=6489.600000 way=3/1 lo_mhz=2163.") && strstr(k.said, " path=2g mirrored=0 ") && fabs(g_sim.lo - 2163.2e6) <= 62.0);
    free(k.z);
    /* Out of reach: it says so and waits. */
    k = scene(in, start(in, 250000u, 3500000000ull, 0u), 0.05);
    CHECK(strstr(k.said, "REFUSED lo_mhz=3500.0000") && !k.frames);
    free(k.z);
    k = scene(in, start(in, 1000000u, 2437000000ull, 0u), 0.05);
    CHECK(strstr(k.said, "REFUSED rate") && !k.frames);
    free(k.z);
    g_fault.adrift = 1;
    k = scene(in, start(in, 250000u, 2437000000ull, 0u), 0.05);
    CHECK(strstr(k.said, "REFUSED no lock rf_mhz=2437.000000") && !strstr(k.said, "TUNED") && !k.frames);
    free(k.z);
    g_fault.adrift = 0;
    /* A harmonic of nothing, and two that are far away: one so far that its number would start again from 0. */
    static const u32 k_ways[3] = { 1u << 8, 1u << 8 | 200u, 200u << 8 | 1u };
    for (u32 m = 0u; m < 3u; ++m) {
        k = scene(in, start(in, 250000u, 2437000000ull, k_ways[m]), 0.05);
        CHECK(strstr(k.said, m < 2u ? "REFUSED frequency" : "REFUSED lo_mhz=12.1850") && !k.frames);
        free(k.z);
    }
    /* A rate between the steps: it says what it really is. */
    k = scene(in, start(in, 230000u, 2437000000ull, 0u), 0.05);
    CHECK(strstr(k.said, " rate=229885 bits=8 "));
    free(k.z);
    /* A program that connects again, with bytes of an old command in front, and a gain. */
    in[0] = 'G'; in[1] = 4u; in[2] = 0u;
    u32 n = 1u + cmd(in + 1u, 4u, 210u);
    n += start(in + n, 250000u, 2412000000ull, 0u);
    k = scene(in, n, 0.05);
    CHECK(strstr(k.said, "TUNED rf_mhz=2412.000000") && strstr(k.said, " gain=2 ") && g_sim.gain == 3u && k.first_seq == 0u);
    free(k.z);
    /* It never transmits. If a bit of the transmitter goes on, it stops for good, within a frame if it is streaming. */
    for (u32 m = 0u; m < 9u; ++m) {
        static const u32 k_rates[3] = { 250000u, 480000u, 1920000u };
        static const u32 k_bits[3][2] = { { 1u << 28, 0u }, { 1u << 24, 0u }, { 0u, 1u << 21 } };
        g_fault.power = k_bits[m % 3u][0];
        g_fault.clock = k_bits[m % 3u][1];
        for (g_fault.after = 0.0; g_fault.after < 0.2; g_fault.after += 0.15) {
            k = scene(in, start(in, k_rates[m / 3u], 2412000000ull, 0u), 0.4);
            CHECK(strstr(k.said, "tx_touched=0000000") && !strstr(k.said, "tx_touched=00000000") && strstr(k.said, "DONE=") && !g_sim.lna);
            if (g_fault.after == 0.0) { CHECK(!k.frames && strstr(k.said, " tx=1\n")); }
            else CHECK(strstr(k.said, "ENDED TRANSMIT SETTING") && k.frames > 10u && g_sim.t - g_start < 0.15 * 240e6 + 240e6 * 0.02);
            free(k.z);
        }
    }
    memset(&g_fault, 0, sizeof g_fault);
    /* Too hot */
    g_fault.warm = 1;
    k = scene(in, start(in, 250000u, 2412000000ull, 0u), 0.5);
    CHECK(strstr(k.said, "ENDED too hot") && strstr(k.said, "DONE="));
    free(k.z);
    g_fault.warm = 0;
    /* Nobody reads: it stops after 10 s and does not hang. */
    g_fault.deaf = 1;
    k = scene(in, start(in, 25000u, 2412000000ull, 0u), 11.0);
    CHECK(!k.frames && g_run.why == NOBODY && g_run.lost > 100u);
    free(k.z);
    g_fault.deaf = 0;
}

int main(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1], "--board")) {
        /* A station in each band, the chip's own crystal, a spur and noise. As fast as the PC takes it. */
        air(4u, (const double[][2]){ { 2437020000.0, 25.0 }, { 5220030000.0, 10.0 }, { 0.0, 6.0 }, { 0.0, 2.0 } });
        g_noise = 4.0;
        g_live = 1;
        return live_main();
    }
    test_filtered();
    test_one_bit();
    test_long();
    test_commands();
    free(g_out);
    puts("live_sdr: ALL CHECKS PASSED");
    return 0;
}
