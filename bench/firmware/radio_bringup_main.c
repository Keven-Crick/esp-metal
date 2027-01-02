/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Does baremetal/radio receive on this ESP32-S3 or ESP32-C6? Receive-only, and only from RAM.
 *
 * It starts by itself, takes about half a minute and ends with DONE. No antenna is needed: the board's own 40 MHz crystal has a harmonic at every multiple of 40 MHz,
 * and these lines are the test signal. A line counts only if it is where the tuning word says, for nine PLL frequencies in a row. What comes in from outside is for
 * radio_samples_main.c.
 *
 *   PLL      capacitor codes of the oscillator in three sweeps, and what the curve and the chip's own search say. locked: in how many of them it locked,
 *            and on an ESP32-S3 still held 5 ms later
 *   GAIN     DAC codes and the level of the noise
 *   STEP     the level with the first amplifiers at their highest gain (on) and at their lowest (off). Lowest, lower quartile and highest of 20, each after a new search for
 *            the DAC codes, and of the weaker one of I and Q. If a search leaves the receiver deaf, the lowest is far down. If something near by is sending, the highest is
 *            far up. searched_again: how often the driver has had to begin a search again because of that
 *   LINE     harmonics of the crystal, for each product of the mixer. other: the same place with the divider switched over, where the line has to be gone or at least
 *            6 dB weaker. In five runs on an ESP32-S3, what was left was at least 8 dB weaker
 *   RING     10 seconds of samples without a gap. The phase of a line shows every sample that is missing. At 2240 MHz, where no Wi-Fi disturbs it
 *   ANT      ESP32-C6: the antenna socket and no antenna by turns. Only what comes in through the socket is stronger with it
 *   VERDICT  everything that was judged, in one line
 *
 * Every tuning checks the switches of the transmitter three times. If one is not off, the radio loses its power and the program ends. The same if the chip gets too hot,
 * which is checked at least twice in a second while the radio has power.
 *
 * p16 is a power in 1/16 of a squared step of the converter, and dc16 a mean in 1/16 of a step. above, level, on and off are in 1/10 dB, the last three relative to one
 * step.
 *
 * Build: make -C baremetal CHIP=s3 TARGET=ram APP=starter MAIN=../bench/firmware/radio_bringup_main.c OUT=/tmp/bringup EXTRA_INC="-Idrivers -Iradio -Idsp" \
 *          EXTRA_SRC="radio/radio_math.c radio/radio_core.c radio/radio_capture.c radio/s3_radio_backend.c"
 * For CHIP=c6: EXTRA_INC="-Ic6 -Idrivers -Iradio -Idsp -DBOOT_WATCHDOG_S=300", and radio/c6_radio_backend.c instead of the last file. */
#include "fft_tables.h"
#include "radio_bench.h"

#ifndef RING_MS
#define RING_MS 10000u
#endif
#ifndef LESS
#define LESS 1u /* divides how often LINE and ANT look, for a PC that plays the board */
#endif
#ifndef BOARD
#if defined(C6)
#define BOARD EBM_RADIO_BOARD_XIAO_C6
#else
#define BOARD EBM_RADIO_BOARD_UNKNOWN
#endif
#endif

/* In degrees. The ESP32-C6 that this was made for sits behind a sunny window and reaches 65 without doing anything. */
#ifndef HOTTEST
#if defined(C6)
#define HOTTEST 73
#else
#define HOTTEST 65
#endif
#endif

#define BINS      65u  /* of a spectrum, from -32 to 32, 977 Hz apart */
#define NEAR_ENOUGH 2  /* bins between a line and its place */
#define ABOVE     100  /* a line has to be 10 dB above its surroundings */
#define GAIN      66u
#define PAIRS     20u
#define NOISE     (PAIRS / 4u) /* of so many levels in order, this one is still only noise: what others send makes it louder and never quieter */

static ebm_radio_t r;
static i16 wave[1024 + 256]; /* a cosine, 2048 high */
static struct { u32 pll, null, step, lines, ring; } good;
static u32 hot; /* it was too hot once. Then nothing gets power any more */

static void say_mhz(const char *name, u64 hz)
{
    const u32 whole = radio_div(hz, 1000000u);
    u32 rest = (u32)(hz - (u64)whole * 1000000u);
    say(name, whole);
    put('.');
    for (u32 d = 100000u; d; d /= 10u) { put((u8)('0' + rest / d)); rest %= d; }
}

/* ---- Arithmetic ---- */

/* 100 * log10(x): 1/10 dB, if x is a power. */
static i32 db10(u64 x)
{
    i32 octave = 31;
    u32 m, part = 0u;
    if (!x) return -999;
    while (x >> 32) { x >>= 1; ++octave; }
    for (m = (u32)x; !(m >> 31); m <<= 1) --octave;
    for (u32 k = 0u; k < 8u; ++k) { /* squaring doubles the logarithm, so the next bit of it comes out in front */
        const u64 s = (u64)m * m >> 31;
        const u32 over = (u32)(s >> 32);
        part = part << 1 | over;
        m = over ? (u32)(s >> 1) : (u32)s;
    }
    return ((octave * 256 + (i32)part) * 7706 + 32768) >> 16;
}

/* Of a point, in 1/65536 of a turn. */
static i32 angle(i32 x, i32 y)
{
    static const u16 arc[14] = { 8192u, 4836u, 2555u, 1297u, 651u, 326u, 163u, 81u, 41u, 20u, 10u, 5u, 3u, 1u };
    i32 a = 0;
    if (x < 0) { x = -x; y = -y; a = 32768; }
    for (u32 k = 0u; k < 14u; ++k) {
        const i32 dx = y >> k, dy = x >> k;
        if (y > 0) { x += dx; y -= dy; a += arc[k]; } else { x -= dx; y += dy; a -= arc[k]; }
    }
    return a;
}
static i32 half_turn(i32 a) { return ((a + 32768) & 65535) - 32768; } /* the same angle, from -32768 to 32767 */

static void sort(i32 *v, u32 n)
{
    for (u32 i = 1u; i < n; ++i) {
        const i32 x = v[i];
        u32 k = i;
        for (; k && v[k - 1u] > x; --k) v[k] = v[k - 1u];
        v[k] = x;
    }
}

static void make_wave(void)
{
    for (u32 k = 0u; k <= 256u; ++k) {
        const i16 v = (i16)((g_ebm_qcos_257[k] + 8) >> 4);
        wave[k] = wave[(1024u - k) & 1023u] = v;
        wave[512u - k] = wave[512u + k] = (i16)-v;
    }
    for (u32 k = 0u; k < 256u; ++k) wave[1024u + k] = wave[k];
}


/* ---- Lines of the crystal ---- */

/* How far a harmonic of the crystal turns from one sample to the next if it comes in through this product, in 2^-32 of a turn. PLL and samples come from the same
 * crystal, so this is exact, and so is its phase after any number of samples. */
static u32 turn(i32 product, u32 word, u32 line_mhz)
{
    const u32 n = product < 0 ? 0u - (u32)product : (u32)product;
    const u32 t = radio_synth.unit_hz / 6000000u * n * ((word + radio_synth.plus) << (28u - radio_synth.bits)) - (line_mhz << 28); /* 16 MHz are a whole turn, so 32 units are nothing */
    return product < 0 ? 0u - t : t;
}

/* Adds up at most 1024 samples from number n on, each turned back by its own phase. */
static void turned_back(const volatile u32 *at, u32 n, u32 count, u32 step, i32 dc_i, i32 dc_q, i32 *re, i32 *im)
{
    i32 x = 0, y = 0;
    u32 phase = n * step;
    for (u32 k = 0u; k < count; ++k, phase += step) {
        const u32 v = at[(n + k) % RADIO_RING];
        const i32 i = ten_bits(v) - dc_i, q = ten_bits(v >> 10) - dc_q;
        const i16 *const w = &wave[phase >> 22];
        x += i * w[0] - q * w[256];
        y += q * w[0] + i * w[256];
    }
    *re = x;
    *im = y;
}

typedef struct { i32 at, above, level; } line_t; /* bins away from its place, and two levels */

/* The spectrum around a few places at once, averaged over this many captures of 1.024 ms. */
#define PLACES 2u
static int listen(const u32 *step, u32 places, u32 captures, line_t *out)
{
    static u64 power[PLACES][BINS];
    static i32 re[128], im[128], db[BINS];
    for (u32 p = 0u; p < places; ++p) for (u32 b = 0u; b < BINS; ++b) power[p][b] = 0u;
    for (u32 c = 0u; c < captures; ++c) {
        if (radio_snapshot(0u, RADIO_RING, RATE_16, ORDER_PLAIN, 0u) != EBM_RADIO_OK) return 0;
        const volatile u32 *const at = BANK(0u);
        i32 dc_i = 0, dc_q = 0;
        for (u32 n = 0u; n < RADIO_RING; ++n) { const u32 v = at[n]; dc_i += ten_bits(v); dc_q += ten_bits(v >> 10); }
        dc_i = (dc_i + 8192) >> 14;
        dc_q = (dc_q + 8192) >> 14;
        for (u32 p = 0u; p < places; ++p) {
            for (u32 m = 0u; m < 128u; ++m) {
                turned_back(at, 128u * m, 128u, step[p], dc_i, dc_q, &re[m], &im[m]);
                re[m] >>= 10;
                im[m] >>= 10;
            }
            for (u32 b = 0u; b < BINS; ++b) {
                i64 x = 0, y = 0;
                for (u32 m = 0u, a = 0u; m < 128u; ++m, a = (a + 8u * (b - 32u)) & 1023u) {
                    x += re[m] * wave[a] - im[m] * wave[a + 256u];
                    y += im[m] * wave[a] + re[m] * wave[a + 256u];
                }
                const i32 sx = (i32)(x >> 16), sy = (i32)(y >> 16);
                power[p][b] += (u64)((i64)sx * sx) + (u64)((i64)sy * sy);
            }
        }
    }
    for (u32 p = 0u; p < places; ++p) {
        u32 most = 0u;
        for (u32 b = 0u; b < BINS; ++b) { db[b] = db10(power[p][b]); if (power[p][b] > power[p][most]) most = b; }
        const i32 top = db[most];
        sort(db, BINS);
        out[p].at = (i32)most - 32;
        out[p].above = top - db[BINS / 2u];
        out[p].level = top - db10(captures) - 602; /* a line of one step gives 2^20 */
    }
    return 1;
}

static int is_line(const line_t *l) { return l->above >= ABOVE && l->at <= NEAR_ENOUGH && l->at >= -NEAR_ENOUGH; }

/* ---- Tuning by PLL frequency ---- */

static int alive(void) { return r.state != RADIO_DEAD && r.state != RADIO_CLOSED; }

static int cool(void)
{
    if (!alive()) return 0;
    if (radio_temperature(&r, 1) == EBM_RADIO_OK) return 1;
    hot = 1u;
    (void)radio_dead(&r, 0);
    return 0;
}

/* As ebm_radio_tune(), but for any product. Returns 0 if something did not work. */
static int place(u64 pll_hz, u32 divider, u32 *word)
{
    *word = radio_word(&radio_synth, pll_hz, 6, 1);
    if (!cool()) return 0;
    int ok = radio_receiver(&r, 0);
    if (radio_tx_check(&r) != EBM_RADIO_OK) return 0;
    ok = ok && radio_set_pll(&r, *word);
    if (radio_tx_check(&r) != EBM_RADIO_OK) return 0;
    ok = ok && radio_receiver(&r, 1) && radio_set_divider(divider);
    r.priv[RADIO_DIVIDER] = divider;
    r.state = RADIO_TUNED;
    delay_us(3000u);
    return radio_tx_check(&r) == EBM_RADIO_OK && ok && radio_null_dc(&r) == EBM_RADIO_OK;
}

static void transmitter(void)
{
    say("tx_checks", r.tx_checks);
    say("tx_failures", r.tx_failures);
    say("tx_failed", r.tx_failed); /* bit n - 1: condition n */
}

/* ---- Levels ---- */

static u32 level(const char *name, u32 words, u32 rate)
{
    radio_level_t l;
    const int result = radio_snapshot(0u, words, rate, ORDER_PLAIN, 0u);
    radio_level(BANK(0u), words, &l);
    if (name) {
        put(' '); text(name);
        say_i("result", result); say_i("dc16", l.dc_i); more(',', l.dc_q); say("p16", l.power_i); more(',', (i32)l.power_q); say_i("cross16", l.cross); say_i("peak", l.peak);
        if (l.zeros > words / 64u || l.markers) { say("zeros", l.zeros); say("unwritten", l.markers); }
    }
    return l.power_i + l.power_q;
}

/* The first amplifiers at the gain that is set, or at their lowest. Then only the noise of everything behind them is left. */
static void amplifiers(int on)
{
    u32 coarse, rf;
    radio_gain_words(r.gain, &coarse, &rf);
    (void)radio_pbus(1u, 2u, on ? rf : rf & ~63u);
    (void)radio_null_dc(&r);
}

/* ---- The steps ---- */

static void dac_codes(void)
{
    say("codes", r.dc[0]);
    for (u32 k = 1u; k < 4u; ++k) more(',', (i32)r.dc[k]);
}

#if defined(S3)
#define FIRST_MHZ 2215u
#define EVERY_CHIP 2240u /* further down, a chip may run out of capacitor codes. One board stops at 2203 MHz */
#define POINTS    29u
#define TOO_LOW   2100u
#define TOO_HIGH  2900u
#define HOLDS     (radio_comparator() == 0)
#else
#define FIRST_MHZ 2150u
#define EVERY_CHIP 2150u
#define POINTS    37u
#define TOO_LOW   2050u
#define TOO_HIGH  3000u
#define HOLDS     1 /* nobody has tried yet whether the comparator of this chip can be read while the receiver is on */
#endif

static void sweep(void)
{
    static struct { u16 code[3], low, high, chip, expected, locked; } p[POINTS];
    u32 locked = 0u, spread = 0u, far = 0u, time = 0u, sure = 1u;
    r.lo_offset_hz = 1;
    for (u32 pass = 0u; pass < 3u; ++pass)
        for (u32 k = 0u; k < POINTS; ++k) {
            ebm_radio_tune_info_t at;
            const u32 t = cycles();
            const int result = ebm_radio_tune(&r, (u64)(FIRST_MHZ + 20u * k) * 1000000u, &at);
            time = (cycles() - t) / CPU_MHZ;
            if (result == EBM_RADIO_HOT) hot = 1u;
            if (result != EBM_RADIO_OK && result != EBM_RADIO_NO_LOCK) { text("PLL"); say_i("result", result); transmitter(); end(); return; }
            p[k].code[pass] = (u16)at.code;
            p[k].low = (u16)at.code_low;
            p[k].high = (u16)at.code_high;
            p[k].chip = (u16)r.priv[RADIO_CODE_CHIP];
            p[k].expected = (u16)at.code_expected;
            p[k].locked = (u16)((pass ? p[k].locked : 0u) + (at.locked && HOLDS)); /* the code was chosen 5 ms ago */
        }
    r.lo_offset_hz = 0;
    for (u32 k = 0u; k < POINTS; ++k) {
        const u32 a = p[k].code[0], b = p[k].code[1], c = p[k].code[2], e = p[k].expected;
        const u32 least = a < b ? (a < c ? a : c) : b < c ? b : c, most = a > b ? (a > c ? a : c) : b > c ? b : c, off = a > e ? a - e : e - a;
        if (most - least > spread) spread = most - least;
        if (off > far) far = off;
        locked += p[k].locked == 3u;
        if (FIRST_MHZ + 20u * k >= EVERY_CHIP) sure &= p[k].locked == 3u;
        text("PLL"); say("mhz", FIRST_MHZ + 20u * k); say("code", a); more(',', (i32)b); more(',', (i32)c); say("range", p[k].low); more('-', p[k].high);
        say("chip", p[k].chip); say("curve", e); say("locked", p[k].locked);
        newline();
    }
    for (u32 k = 0u; k < 2u && alive(); ++k) { /* the oscillator can't get there, so the search has to end at one end of the bank */
        const u32 mhz = k ? TOO_HIGH : TOO_LOW;
        const int ok = radio_receiver(&r, 0) && radio_set_pll(&r, radio_word(&radio_synth, (u64)mhz * 1000000u, 6, 1));
        text("PLL out of reach"); say("mhz", mhz); say("ok", (u32)ok); say("code", r.priv[RADIO_CODE]); say("range", r.priv[RADIO_CODE_LOW]); more('-', (i32)r.priv[RADIO_CODE_HIGH]);
        say_i("comparator", radio_comparator());
        newline();
    }
    good.pll = sure;
    text("PLL all"); say("points", POINTS); say("locked_in_all_passes", locked); say("spread", spread); say("far_from_curve", far); say("tune_us", time); transmitter();
    end();
}

static void gains(void)
{
    static const u8 index[] = { 10u, 20u, 30u, 40u, 50u, 57u, 62u, 66u, 70u, 74u, 79u };
    static const u16 mhz[2] = { 2441u, 2250u };
    static i32 levels[2][PAIRS]; /* with the amplifiers off, and on */
    const i32 *const off = levels[0], *const on = levels[1];
    u32 word;
    good.step = good.null = 1u;
    for (u32 f = 0u; f < 2u; ++f) {
        if (!place((u64)mhz[f] * 1000000u, 0u, &word)) { good.step = good.null = 0u; return; }
        for (u32 k = 0u; k < sizeof index; ++k) {
            if (ebm_radio_set_gain(&r, index[k]) != EBM_RADIO_OK) { good.null = 0u; return; }
            text("GAIN"); say("mhz", mhz[f]); say("index", index[k]); dac_codes(); say_i("left16", r.dc_left[0]); more(',', r.dc_left[1]);
            (void)level("on", 8192u, RATE_16);
            newline();
            for (u32 c = 0u; c < 2u; ++c) if (index[k] <= 70u && (r.dc_left[c] > 1024 || r.dc_left[c] < -1024)) good.null = 0u; /* an eighth of the range */
        }
        if (ebm_radio_set_gain(&r, GAIN) != EBM_RADIO_OK) return;
        for (u32 k = 0u; k < 2u * PAIRS; ++k) {
            radio_level_t l;
            amplifiers((int)(k & 1u));
            (void)radio_snapshot(0u, 4096u, RATE_16, ORDER_PLAIN, 0u);
            radio_level(BANK(0u), 4096u, &l);
            levels[k & 1u][k / 2u] = db10(l.power_i < l.power_q ? l.power_i : l.power_q) - 120;
        }
        sort(levels[0], PAIRS);
        sort(levels[1], PAIRS);
        good.step &= on[NOISE] - off[NOISE] >= 60;
        good.null &= on[0] >= on[NOISE] - 60;
        text("STEP"); say("mhz", mhz[f]); say("index", GAIN); say("pairs", PAIRS);
        say_i("on", on[0]); more(',', on[NOISE]); more(',', on[PAIRS - 1u]);
        say_i("off", off[0]); more(',', off[NOISE]); more(',', off[PAIRS - 1u]);
        say("searched_again", r.priv[RADIO_AGAIN]);
        end();
    }
}

/* judged: reception through the main product, which has to work. The others only tell what the mixer does. */
static const struct { i8 product; u8 settings, captures, judged; u32 pll_khz, line_mhz; } rows[] = {
    { 6, 9u, 20u, 0u, 2437000u, 2440u }, /* in the middle of a Wi-Fi channel. An access point in the same room can cover it */
    { 6, 9u, 20u, 1u, 2237000u, 2240u },
    { 5, 9u, 20u, 1u, 2396400u, 2000u },
    { 5, 9u, 20u, 1u, 2300400u, 1920u },
    { 5, 9u, 20u, 0u, 2252400u, 1880u }, /* weak on a XIAO ESP32-S3: in the right place, but only 8 to 11 dB above its surroundings */
#if defined(S3)
    { 6, 9u, 20u, 1u, 2677000u, 2680u },
    { 1, 9u, 40u, 0u, 2418000u, 400u },
    { -2, 9u, 40u, 0u, 2391000u, 800u },
    { -3, 9u, 40u, 0u, 2394000u, 1200u },
    { -7, 9u, 40u, 0u, 2603000u, 3040u },
    { -11, 9u, 40u, 0u, 2620000u, 4800u },
    { -15, 9u, 40u, 0u, 2302800u, 5760u },
#else
    { 6, 9u, 20u, 0u, 2917000u, 2920u }, /* beyond the last capacitor code, where the lock can't be read */
    { 1, 9u, 40u, 0u, 2418000u, 400u },
    { -2, 9u, 40u, 0u, 2391000u, 800u }, /* lines at multiples of 160 MHz are the strongest. At 760, 3000, 5120 and 5200 MHz this chip showed none */
    { -3, 9u, 40u, 0u, 2394000u, 1200u },
    { -7, 9u, 40u, 0u, 2603000u, 3040u },
    { -11, 9u, 40u, 0u, 2790909u, 5120u },
    { -15, 9u, 40u, 0u, 2302800u, 5760u },
#endif
};

static void lines(void)
{
    good.lines = 1u;
    for (u32 k = 0u; k < sizeof rows / sizeof *rows && alive(); ++k) {
        const i32 n = rows[k].product;
        const u32 divider = (u32)n & 1u, settings = rows[k].settings, captures = rows[k].captures / LESS; /* odd products need the divider */
        line_t l[2], other = { 0, 0, 0 };
        u32 word, found = 0u, step[2];
        i32 least = 9999, most = -9999, mirror = -9999, off = 0, loud = 0;
        for (u32 s = 0u; s < settings; ++s) {
            if (!place((u64)(rows[k].pll_khz + 250u * s - 125u * (settings - 1u)) * 1000u, divider, &word)) { good.lines = 0u; return; }
            step[0] = turn(n, word, rows[k].line_mhz);
            step[1] = 0u - step[0];
            if (!listen(step, 2u, captures, l)) break;
            found += (u32)is_line(&l[0]);
            if (l[0].above < least) { least = l[0].above; off = l[0].at; }
            if (l[0].above > most) { most = l[0].above; loud = l[0].level; }
            if (l[1].above > mirror) mirror = l[1].above;
        }
        if (!place((u64)rows[k].pll_khz * 1000u, !divider, &word)) { good.lines = 0u; return; }
        step[0] = turn(n, word, rows[k].line_mhz);
        (void)listen(step, 1u, captures, &other);
        text("LINE"); say_i("n", n); say("line_mhz", rows[k].line_mhz); say_mhz("pll_mhz", (u64)rows[k].pll_khz * 1000u); say_mhz("lo_mhz", radio_word_hz(&radio_synth, word, n));
        say("found", found); say("of", settings); say_i("above", least); more(',', most); say_i("level", loud); say_i("weakest_at", off); say_i("mirror", mirror);
        say_i("other", other.above); more(',', other.level);
        end();
        if (rows[k].judged && (found != settings || (is_line(&other) && other.level > loud - 60))) good.lines = 0u;
    }
}

/* The CPU reads one bank while the capture unit fills the other. In each turn, 2048 samples are compared with the phase that the line must have there. Each
 * missing sample would turn it by 67 degrees, for good. */
static void ring(void)
{
    const radio_ring_t *const g = &radio_ring;
    u32 word;
    if (!place(2237000000ull, 0u, &word)) return;
    const u32 step = turn(6, word, 2240u), turns = RING_MS * 125u / 96u; /* of 768 us */
    const int result = radio_ring_start(&r, ORDER_PLAIN);
    i32 start = 0, last = 0, jump = 0, slip[2] = { 0, 0 };
    int ok = result;
    for (u32 k = 0u; k < turns && ok == EBM_RADIO_OK; ++k) {
        ok = radio_ring_next(&r);
        if (ok != EBM_RADIO_OK) break;
        i32 x[2], y[2];
        for (u32 h = 0u; h < 2u; ++h) turned_back(BANK(g->bank ^ 1u), (u32)g->begin + 16u + 1024u * h, 1024u, step, 0, 0, &x[h], &y[h]);
        const i32 a = angle((x[0] >> 7) + (x[1] >> 7), (y[0] >> 7) + (y[1] >> 7)), d = half_turn(a - last);
        if (!k) start = a;
        else if (d > jump) jump = d;
        else if (-d > jump) jump = -d;
        last = a;
        if (!k || k + 1u == turns) { /* where the unit writes, against the clock */
            const u64 now = radio_now();
            slip[k != 0u] = (i32)(((u32)(now - g->zero) - RD(CAPTURE_AT) + RADIO_RING / 2u) % RADIO_RING) - (i32)(RADIO_RING / 2u);
        }
    }
    radio_capture_off();
    if (ok == EBM_RADIO_HOT) hot = 1u;
    good.ring = ok == EBM_RADIO_OK && g->turns == turns && !g->breaks && !g->restarts;
    text("RING"); say_i("start", result); say_i("end", ok); say("ms", RING_MS); say("turns", g->turns); say("of", turns); say("breaks", g->breaks); say("late", g->late);
    say("restarts", g->restarts); say("reach", g->reach_min); more('-', (i32)g->reach_max); say("spare", g->spare_min);
    newline();
    text("RING"); say("jump_deg", (u32)jump * 45u >> 13); say_i("drift_deg", half_turn(last - start) * 45 / 8192); say_i("slip", slip[0]); more(',', slip[1]); transmitter();
    end();
}

#if defined(C6)
/* The constant part changes with the antenna, because the oscillator's own leak is reflected there. So it is taken out again each time. */
static u32 through(u32 antenna)
{
    (void)ebm_radio_set_antenna(&r, antenna);
    (void)radio_null_dc(&r);
    return level(0, 4096u, RATE_16);
}

static void antennas(void)
{
    /* Mobile networks in the US send at 729 to 768, 1930 to 1995 and 2110 to 2200 MHz, all the time. 2250 and 2600 are for comparison. */
    static const struct { u16 mhz; i8 product; } at[] = { { 739, -2 }, { 751, -2 }, { 763, -2 }, { 1937, 5 }, { 1950, 5 }, { 1963, 5 }, { 1977, 5 }, { 1990, 5 }, { 2117, 5 }, { 2132, 5 },
                                                         { 2145, 5 }, { 2160, 6 }, { 2175, 6 }, { 2190, 6 }, { 2250, 6 }, { 2437, 6 }, { 2600, 6 } };
    static i32 step[50];
    for (u32 k = 0u; k < sizeof at / sizeof *at; ++k) {
        const i32 n = at[k].product;
        const u32 size = n < 0 ? 0u - (u32)n : (u32)n, pairs = 50u / LESS;
        u32 word, more_ = 0u;
        u64 sum[2] = { 0u, 0u };
        if (!place((u64)(at[k].mhz * 6000u / size) * 1000u, size & 1u, &word)) break;
        for (u32 p = 0u; p < pairs; ++p) {
            const u32 first = p & 1u ? 1u : 2u, a = through(first), b = through(3u - first), with = first == 1u ? a : b, without = first == 1u ? b : a;
            sum[0] += with;
            sum[1] += without;
            step[p] = db10(with) - db10(without);
            more_ += with > without;
        }
        sort(step, pairs);
        text("ANT"); say("mhz", at[k].mhz); say_i("n", n); say("pairs", pairs); say("stronger_with", more_); say_i("median", step[pairs / 2u]); say_i("from", step[0]); say_i("to", step[pairs - 1u]);
        say("with_p16", radio_div(sum[0], pairs)); say("without_p16", radio_div(sum[1], pairs));
        end();
    }
    (void)ebm_radio_set_antenna(&r, 1u);
}
#endif

int main(void)
{
    ebm_radio_caps_t caps;
    watchdog();
    (void)ebm_radio_close(&r); /* whatever the board's own firmware has left switched on */
    send_log();
    make_wave();
    (void)ebm_radio_caps(&caps);
    r.board = BOARD;
    r.antenna = BOARD == EBM_RADIO_BOARD_XIAO_C6 ? 1u : 0u;
    r.temp_limit_c = HOTTEST;
    r.gain = GAIN;
    const int opened = ebm_radio_open(&r);
    const u64 t = radio_now();
    hot = opened == EBM_RADIO_HOT;
    text("RADIO_BRINGUP"); say("version", 8u); put(' '); text(caps.chip); say("cpu_mhz", CPU_MHZ); say_i("open", opened); say("rc", r.priv[RADIO_RC]); say("pump", r.priv[RADIO_PUMP]);
    say("filter", r.priv[RADIO_FILTER]); transmitter(); say_i("temp_c_x100", radio_temp_now(&r)); say("hottest", HOTTEST);
    end();

    sweep();
    gains();
    lines();
    ring();
#if defined(C6)
    antennas();
#endif

    const int off = ebm_radio_tx_interlock_ok(&r);
    text("TX"); transmitter();
    newline();
    (void)ebm_radio_close(&r);
    text("VERDICT"); say("tx_off", (u32)off); say("pll", good.pll); say("null", good.null); say("step", good.step); say("lines", good.lines); say("ring", good.ring); say("hot", hot);
    say_i("temp_c_x100", radio_temp_now(&r)); say("ms", radio_div(radio_now() - t, 16000u));
    end();
    line("DONE", r.temp_raw);
    return 0;
}
