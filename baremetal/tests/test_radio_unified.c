/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. baremetal/radio on a PC, once for each chip:
 *   the arithmetic          against the vectors of the hardware specification
 *   opening and tuning      with a simulated chip (radio_sim.h), whose own copy of the nine conditions watches the transmitter
 *   every condition broken  one after the other, before opening and before tuning. Each time the radio has to lose its power
 *   the capture ring        with samples that carry their number, and with one left out or doubled on purpose
 *   bursts                  every format against a few lines that do the same in the plainest way, into pieces of memory that end exactly where they should
 *   streams                 tones in and beside the channel: level, phase and time of each sample, and what the filters keep out. And a CPU that comes too late
 *   the bring-up firmware   from start to DONE, on a chip that receives, and on a deaf one
 * With any argument it prints what the firmware says on the first of these. */
#include "radio_sim.h"

/* ---- The serial port, into a string ---- */

static char said[1u << 20];
static u32 length;
void put(u8 b) { if (length < sizeof said - 1u) said[length++] = (char)b; said[length] = 0; }
void text(const char *s) { while (*s) put((u8)*s++); }
void number(u32 x) { char s[12]; sprintf(s, "%u", x); text(s); }
void field(const char *key, u32 x) { char s[12]; text(key); sprintf(s, "%08x", x); text(s); }
void newline(void) { put('\n'); }
void line(const char *key, u32 x) { text(key); field("=", x); newline(); }
void flush(void) {}
void send_log(void) {}
u32 temperature(void) { return 130u; }
u32 flash_bytes(void) { return 0u; }
void ebm_serial_sink(void *ctx, u8 b) { (void)ctx; (void)b; }
static void usb_byte(u8 b) { (void)b; }

#define main bringup
#define RING_MS 100u
#define LESS 10u
#include "../../bench/firmware/radio_bringup_main.c"
#undef main

/* ---- Arithmetic ---- */

static u32 pll_word(double mhz, int nearest) { return radio_word(&radio_synth, (u64)(mhz * 1e6 + 0.5), 6, nearest); }

static void arithmetic(void)
{
    CHECK(radio_div(7u, 2u) == 3u && radio_div(~0ull, 1u) == ~0u && radio_div(1ull << 32, 1u) == ~0u && radio_div(5u, 0u) == ~0u);
    CHECK(radio_div(0xFFFFFFFEull * 0xFFFFFFFFull, 0xFFFFFFFFu) == 0xFFFFFFFEu && radio_div(0u, 9u) == 0u);

#if defined(S3)
    static const struct { double mhz; u32 word; } words[] = { { 2210.0, 0x29AAAAu }, { 2396.4, 0x2FE147u }, { 2400.0, 0x300000u }, { 2412.0, 0x306666u },
                                                              { 2437.0, 0x313BBBu }, { 2525.0, 0x342AAAu }, { 2790.0, 0x3D0000u } };
    const double unit = 457.77 / 2.0;
#else
    static const struct { double mhz; u32 word; } words[] = { { 2150.0, 0x1EAAAAu }, { 2205.7, 0x2617E4u }, { 2253.0, 0x2C6666u }, { 2412.0, 0x419999u },
                                                              { 2437.0, 0x44EEEEu }, { 2480.0, 0x4AAAAAu }, { 2930.0, 0x86AAAAu } };
    const double unit = 114.45 / 2.0;
#endif
    for (u32 k = 0u; k < sizeof words / sizeof *words; ++k) CHECK(pll_word(words[k].mhz, 0) == words[k].word);
    for (u32 k = 0u; k < 20000u; ++k) { /* rounded to the nearest step, and back */
        const u64 hz = (u64)radio_synth.pll_min_hz + (u64)rnd() * (radio_synth.pll_max_hz - radio_synth.pll_min_hz) / 4294967296u;
        const u32 w = radio_word(&radio_synth, hz, 6, 1);
        const double real = (double)radio_synth.unit_hz * (32.0 + (w + radio_synth.plus) / (radio_synth.bits == 19u ? 524288.0 : 65536.0));
        CHECK(fabs(real - (double)hz) <= unit + 0.01 && fabs(real - (double)radio_word_hz(&radio_synth, w, 6)) <= 0.5001);
        CHECK(w + radio_synth.plus - radio_word(&radio_synth, hz, 6, 0) <= 1u);
        CHECK(fabs(real * 5.0 / 6.0 - (double)radio_word_hz(&radio_synth, w, 5)) <= 0.5001 && radio_word_hz(&radio_synth, w, -15) == radio_word_hz(&radio_synth, w, 15));
    }

    /* capacitor codes */
#if defined(S3)
    static const u16 codes[][2] = { { 2215u, 372u }, { 2437u, 197u }, { 2775u, 8u }, { 2235u, 374u }, { 2435u, 210u }, { 2775u, 9u } }; /* two boards */
    const i32 near_ = 12;
#else
    static const u16 codes[][2] = { { 2150u, 342u }, { 2250u, 275u }, { 2350u, 217u }, { 2450u, 166u }, { 2550u, 120u }, { 2650u, 80u }, { 2750u, 44u }, { 2850u, 11u }, { 2886u, 0u } };
    const i32 near_ = 1;
#endif
    for (u32 k = 0u; k < sizeof codes / sizeof *codes; ++k) {
        const i32 d = (i32)radio_expected_code(&radio_synth, codes[k][0] * 1000u) - codes[k][1];
        CHECK(d >= -near_ && d <= near_);
    }

    /* gain: every index gives words of the table, and they give the index back */
    for (u32 k = 0u; k <= RADIO_GAIN_MAX; ++k) {
        u32 coarse, rf;
        radio_gain_words(k, &coarse, &rf);
        CHECK(radio_gain_index(coarse, rf) == (i32)k && rf < 512u && coarse < 64u);
        if (k == 57u) CHECK((0x40u | coarse) == 0x70u && rf == 0x03Fu);
        if (k == 66u) CHECK((0x40u | coarse) == 0x78u && rf == 0x0FFu);
        if (k == 40u) CHECK((0x40u | coarse) == 0x70u && rf == 0x0F7u);
        if (k >= 57u) CHECK((rf & 63u) == 0x3Fu);
    }
    CHECK(radio_gain_index(0x21u, 0u) == -1);

    /* filter, charge pump, temperature */
    CHECK(radio_filter_code(40u, 200u, 40u) == 31u && radio_filter_code(31u, 200u, 40u) == 27u && radio_filter_code(20u, 200u, 40u) == 23u);
    CHECK(radio_filter_code(40u, 400u, 20u) == 11u && radio_filter_code(31u, 400u, 20u) == 9u && radio_filter_code(20u, 400u, 20u) == 7u);
    CHECK(radio_filter_code(0u, 190u, 63u) == 16u && radio_filter_code(17u, 190u, 63u) == 23u && radio_filter_code(63u, 190u, 63u) == 43u);
    CHECK(radio_filter_code(0u, 410u, 63u) == 3u && radio_filter_code(17u, 410u, 63u) == 6u && radio_filter_code(63u, 410u, 63u) == 15u);
    CHECK(radio_charge_pump_code(5u) == 14u && radio_charge_pump_code(12u) == 23u && radio_charge_pump_code(20u) == 31u && radio_charge_pump_code(31u) == 31u);
    CHECK(radio_temp_c_x100(195u, 0) == 6500 && radio_temp_c_x100(131u, -1) / 10 == 648 && radio_temp_c_x100(0u, 0) == -2052);

    /* A signal every 20 ms, a crystal 10 ppm fast, and a satellite that comes closer */
    const double exact = 0.02 * 16e6 * (1.0 + 10e-6) / (1.0 + 40000.0 / 1992.5e6), period = (double)ebm_radio_period_q16(20000u, 10000, 20075) / 65536.0;
    CHECK(fabs(exact - 319996.776) < 0.001 && fabs(period - exact) < 0.002);
    CHECK(ebm_radio_period_q16(20000u, 0, 0) == 320000ull << 16 && ebm_radio_period_q16(20000u, 200000, 0) == 0u);
}

/* ---- Which product, which side ---- */

static radio_plan_t plan(double rf_mhz, double offset_mhz, i32 product)
{
    radio_plan_t p;
    memset(&p, 0, sizeof p);
    if (!radio_plan(&radio_synth, (u64)(rf_mhz * 1e6 + 0.5), (i32)(offset_mhz * 1e6), product, &p)) CHECK(p.product == 0);
    else {
        const int n = p.product;
        /* The line of the crystal at rf comes out of the simulated mixer at the place that the plan promises. */
        const double z = n > 0 ? (double)p.lo_hz - rf_mhz * 1e6 : rf_mhz * 1e6 - (double)p.lo_hz;
        CHECK(fabs(z - p.if_hz) < 1.0 && fabs(fabs((double)p.if_hz) - fabs(offset_mhz != 0.0 ? offset_mhz * 1e6 : 4e6)) < 600.0);
        CHECK(!(p.flags & EBM_RADIO_CONJUGATE) == (n < 0) && !(p.flags & EBM_RADIO_INVERTED) == (n > 0) && !(p.flags & EBM_RADIO_LO_DIV_5_6) == !(n & 1));
        CHECK(!(p.flags & EBM_RADIO_FUNDAMENTAL) != !(p.flags & EBM_RADIO_HARMONIC) && !(p.flags & EBM_RADIO_FUNDAMENTAL) == (n != 5 && n != 6));
        CHECK((p.main_hz == 0u) == (n == 5 || n == 6) && p.pll_hz >= radio_synth.pll_min_hz && p.pll_hz <= radio_synth.pll_max_hz);
        CHECK(!(p.flags & (EBM_RADIO_ON_REQUEST | EBM_RADIO_TX_OFF)));
    }
    return p;
}

static void plans(void)
{
    ebm_radio_caps_t c;
    CHECK(ebm_radio_caps(&c) == EBM_RADIO_OK && c.rx_only == 1u && (c.modes & 3u) == 3u && c.tick_hz == 16000000u);
    for (u32 k = 0u; k < c.bands; ++k) {
        const ebm_radio_band_t *const b = &c.band[k];
        radio_plan_t p;
        CHECK(b->lo_hz < b->hi_hz && b->tier <= 5u && b->product);
        CHECK(radio_plan(&radio_synth, b->lo_hz, 0, b->product, &p) && radio_plan(&radio_synth, b->hi_hz - 1u, 0, b->product, &p)); /* what it promises, it can tune */
    }

    CHECK(plan(300.0, 0.0, 0).product == 0 && plan(100.0, 0.0, 0).product == 0 && plan(9000.0, 0.0, 0).product == 0 && plan(2441.0, 41.0, 0).product == 0);
    CHECK(plan(2437.0, 0.0, 0).product == 6 && plan(2000.0, 0.0, 0).product == 5 && plan(2437.0, 0.0, 4).product == 0);
#if defined(S3)
    CHECK(plan(1842.0, 0.0, 0).product == 5 && plan(2779.9, 0.0, 0).product == 6 && plan(2790.0, 0.0, 0).product == 0 && plan(751.0, 0.0, 0).product == 0);
    CHECK(plan(1830.0, 0.0, 0).product == 0 && plan(5190.0, 0.0, 0).product == 0);
    /* 4,294,967,296 Hz lie between these: nothing may end there or wrap around */
    CHECK(plan(2441.0 + 4294.967296, 0.0, 0).product == 0);
#else
    static const struct { double rf, offset; i32 product; double lo, pll; u32 word; } t[] = {
        { 751.0, 1e-6, -2, 751.0, 2253.0, 0x2C6666u }, { 1992.5, 0.0, 5, 1996.5, 2395.8, 0x3F70A3u }, { 2132.5, 0.0, 5, 2136.5, 2563.8, 0x55D70Au },
        { 2437.0, 0.0, 6, 2441.0, 2441.0, 0x457777u }, { 2402.0, 0.0, 6, 2406.0, 2406.0, 0x40CCCCu }, { 5190.0, 0.0, -11, 5194.0, 2833.0909, 0x79BED6u },
        { 5745.0, 0.0, -15, 5749.0, 2299.6, 0x329D03u } };
    for (u32 k = 0u; k < sizeof t / sizeof *t; ++k) {
        const radio_plan_t p = plan(t[k].rf, t[k].offset, 0);
        CHECK(p.product == t[k].product && fabs((double)p.lo_hz - t[k].lo * 1e6) < 150.0 && fabs((double)p.pll_hz - t[k].pll * 1e6) < 100.0);
        CHECK(p.word + radio_synth.plus - t[k].word < 2u); /* the specification rounds down, as Espressif's library does */
    }
    CHECK(plan(3000.0, 0.0, 0).product == -7 && plan(433.92, 0.0, 0).product == 1 && plan(1300.0, 0.0, 0).product == -3);
    CHECK(plan(4000.0, 0.0, 0).product == 0 && plan(4000.0, 0.0, 9).product == 9 && plan(4000.0, 0.0, -10).product == -10); /* only if somebody asks */
    CHECK(plan(5371.9, 0.0, 0).product == -11 && plan(5372.0, 0.0, 0).product == -15 && plan(7321.0, 0.0, 0).product == -15 && plan(7330.0, 0.0, 0).product == 0);
    CHECK(plan(2149.9, 0.0, 0).product == 5 && plan(2150.0, 0.0, 0).product == 6 && plan(700.0, 0.0, 0).product == 0);
    CHECK((plan(2920.0, 0.0, 0).flags & EBM_RADIO_EDGE) && !(plan(2800.0, 0.0, 0).flags & EBM_RADIO_EDGE));
    CHECK(fabs((double)plan(5190.0, 0.0, 0).main_hz - 2360.909e6) < 2000.0 && fabs((double)plan(751.0, 1e-6, 0).main_hz - 2253e6) < 2000.0);
    const radio_plan_t below = plan(2929.0, 0.0, 0); /* there is no room above, so the oscillator goes below */
    CHECK(below.if_hz < -3999000 && below.if_hz > -4001000);
#endif
}

/* ---- Opening, tuning, closing ---- */

static int no_power(void) { return !(RG(S_POWER) & (S_RECEIVE | S_TRIMS)) && !sim.powered; }
static void nothing_forbidden(void) { CHECK(!sim.wrong_writes && !sim.sending && !sim.on_air); }

static void opening(void)
{
    static ebm_radio_t x;
    ebm_radio_tune_info_t at;
    CHECK(ebm_radio_open(0) == EBM_RADIO_BUSY && ebm_radio_close(0) == EBM_RADIO_BUSY && !ebm_radio_tx_interlock_ok(0) && ebm_radio_caps(0) == EBM_RADIO_RANGE);

    sim_reset();
    memset(&x, 0, sizeof x);
    CHECK(ebm_radio_tune(&x, 2437000000ull, &at) == EBM_RADIO_BUSY && !ebm_radio_tx_interlock_ok(&x));
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK && ebm_radio_open(&x) == EBM_RADIO_BUSY && ebm_radio_tx_interlock_ok(&x));
    CHECK(sim.exposed < 30u * CPU_MHZ); /* from power-up until the PBUS has taken the zeros for the transmitter */
    CHECK(sim.baseband && (RG(S_SWITCH) >> 8 & 3u) == 2u);
#if defined(S3)
    CHECK(x.priv[RADIO_RC] == 31u);
#else
    CHECK(x.priv[RADIO_PUMP] == 23u && sim.ana[2][15] == (0x40u | 0x20u | 23u));
#endif

    /* across the whole range. The driver finds the right code of this chip, which is not exactly on the curve */
    const u32 first = radio_synth.bits == 16u ? 2230u : (u32)(radio_synth.sure_min_hz / 1000000u) + 2u, last = (u32)(radio_synth.sure_max_hz / 1000000u) - 2u;
    for (u32 mhz = first; mhz < last; mhz += 23u) {
        x.lo_offset_hz = 1;
        x.product = 6;
        const u32 checks = x.tx_checks;
        CHECK(ebm_radio_tune(&x, mhz * 1000000ull, &at) == EBM_RADIO_OK && at.locked && at.tx_failures == 0u && at.tx_checks == checks + 3u);
        CHECK(fabs(at.code - right_code()) <= 1.01 && at.code_low <= at.code && at.code <= at.code_high && at.code_high - at.code_low >= 2u);
        CHECK(fabs(sim_pll() - mhz * 1e6) < 300.0 && at.product == 6 && !sim_divider() && hears() && (at.flags & EBM_RADIO_TX_OFF));
        CHECK(at.temp_c_x100 > 4050 && at.temp_c_x100 < 4150);
    }
    /* with the divider and back */
    x.lo_offset_hz = x.product = 0;
    CHECK(ebm_radio_tune(&x, 1990000000ull, &at) == EBM_RADIO_OK && at.product == 5 && sim_divider() && hears() && at.if_hz > 3999000);
    CHECK(ebm_radio_tune(&x, 2437000000ull, 0) == EBM_RADIO_OK && !sim_divider() && hears());

    /* refused without touching anything */
    const u32 word = sim_word();
    CHECK(ebm_radio_tune(&x, 300000000ull, &at) == EBM_RADIO_RANGE && sim_word() == word && hears() && ebm_radio_tx_interlock_ok(&x));
    CHECK(ebm_radio_set_gain(&x, 80u) == EBM_RADIO_RANGE && ebm_radio_set_gain(&x, 66u) == EBM_RADIO_OK && radio_gain_index(sim.pbus[0][1] & 63u, sim.pbus[1][2]) == 66);
    CHECK(ebm_radio_set_antenna(&x, 1u) == EBM_RADIO_UNSUPPORTED);

#if defined(S3)
    x.product = 6;
    CHECK(ebm_radio_tune(&x, 2208000000ull, &at) == EBM_RADIO_NO_LOCK && !at.locked && at.code_high == 383u); /* this chip's oscillator does not get down to 2212 MHz */
    x.product = 0;
    CHECK(ebm_radio_tune(&x, 2208000000ull, &at) == EBM_RADIO_OK && at.product == 5); /* but with the divider it does not have to */
#endif
    /* A chip that the curve does not describe, or whose oscillator sits elsewhere */
    sim.curve = 90.0;
    CHECK(ebm_radio_tune(&x, 2437000000ull, &at) == EBM_RADIO_NO_LOCK && !at.locked && hears());
    sim.curve = -4.0;
    CHECK(ebm_radio_tune(&x, 2437000000ull, &at) == EBM_RADIO_OK);

    /* too hot, at any time. It only comes back once it has cooled down */
    sim.temp_c = 66.0;
    CHECK(ebm_radio_tune(&x, 2437000000ull, &at) == EBM_RADIO_HOT && no_power() && ebm_radio_tune(&x, 2437000000ull, &at) == EBM_RADIO_BUSY);
    CHECK(ebm_radio_open(&x) == EBM_RADIO_HOT && no_power());
    sim.temp_c = 50.0;
    x.temp_limit_c = 48;
    CHECK(ebm_radio_open(&x) == EBM_RADIO_HOT);
    x.temp_limit_c = 0;
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK && ebm_radio_close(&x) == EBM_RADIO_OK && no_power() && ebm_radio_close(&x) == EBM_RADIO_OK);

    /* a program that lies where the capture unit writes */
    radio_host_stack_top += 65536u * 4u;
    CHECK(ebm_radio_open(&x) == EBM_RADIO_MEMORY);
    radio_host_stack_top -= 65536u * 4u;
    nothing_forbidden();

#if defined(C6)
    /* the antenna switch: GPIO3 gives it power when it is low, GPIO14 selects */
    x.board = EBM_RADIO_BOARD_XIAO_C6;
    x.antenna = 1u;
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK && RG(0x60091024u) == (1u << 14 | 1u << 3) && RG(0x60091008u) == 1u << 14 && RG(0x6009100Cu) == 1u << 3);
    CHECK(ebm_radio_set_antenna(&x, 0u) == EBM_RADIO_OK && RG(0x6009100Cu) == (1u << 14 | 1u << 3) && ebm_radio_set_antenna(&x, 3u) == EBM_RADIO_RANGE);
    RG(0x60091028u) = 0u;
    CHECK(ebm_radio_set_antenna(&x, 2u) == EBM_RADIO_OK && RG(0x60091028u) == (1u << 14 | 1u << 3) && !(RG(0x60090010u) >> 7 & 3u) && !(RG(0x6009003Cu) >> 7 & 3u));
    RG(0x60091028u) = 0u;
    CHECK(ebm_radio_close(&x) == EBM_RADIO_OK && RG(0x60091028u) == (1u << 14 | 1u << 3));
    x.board = EBM_RADIO_BOARD_UNKNOWN;
    CHECK(ebm_radio_open(&x) == EBM_RADIO_UNSUPPORTED);
#endif
    nothing_forbidden();
}

/* ---- Broken conditions ---- */

static void faults(void)
{
    static const struct { u32 at, mask, value, condition; } f[] = {
        { S_SWITCH, 3u << 10, 0u, 1u },          { S_SWITCH, 3u << 10, 3u << 10, 1u },
        { S_SWITCH, 3u << 16, 0u, 2u },          { S_SWITCH, 3u << 16, 3u << 16, 2u },
#if defined(S3)
        { 0x60006120u, 511u, 0x07Fu, 4u },       { 0x60006124u, 511u, 0x077u, 8u },        { 0x60006118u, 511u, 0x07Cu, 16u },
#else
        { 0x600A0920u, 511u, 0x07Fu, 4u },       { 0x600A0924u, 511u << 9, 0x077u << 9, 8u }, { 0x600A0914u, 511u << 9, 0x07Cu << 9, 16u },
        { 0x600A0414u, 3u, 1u, 64u },            { 0x600A9810u, 1u << 10, 0u, 128u },
        { 0x600A9810u, 1u << 16, 0u, 128u },     { 0x600A9810u, 1u << 24, 0u, 128u },
#endif
        { S_MODE, 1u << 2, 1u << 2, 32u },       { S_MODE, 1u << 4, 1u << 4, 32u },
        { S_TONE_1, 1u << 18, 1u << 18, 64u },   { S_TONE_2, 1u << 18, 1u << 18, 64u },
        { S_POWER, S_TRIMS, S_TRIMS, 256u } };
    static ebm_radio_t x;
    for (u32 k = 0u; k < sizeof f / sizeof *f; ++k)
        for (u32 when = 0u; when < 3u; ++when) { /* while tuned, while open, and before opening */
            sim_reset();
            memset(&x, 0, sizeof x);
            if (when < 2u) CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
            if (when < 1u) CHECK(ebm_radio_tune(&x, 2437000000ull, 0) == EBM_RADIO_OK);
            sim.stuck_at = f[k].at;
            sim.stuck_mask = f[k].mask;
            sim.stuck_value = f[k].value;
            if (when < 2u) {
                CHECK(!ebm_radio_tx_interlock_ok(&x));
                CHECK(ebm_radio_tune(&x, 2437000000ull, 0) == EBM_RADIO_INTERLOCK && (x.tx_failed & f[k].condition));
                CHECK(x.tx_failures == 1u && ebm_radio_tune(&x, 2437000000ull, 0) == EBM_RADIO_BUSY && x.tx_failures == 1u);
            } else {
                const int result = ebm_radio_open(&x);
                CHECK(result == EBM_RADIO_INTERLOCK || (result == EBM_RADIO_BUS && (f[k].condition & 28u))); /* a PBUS word that does not read back is a fault of the bus as well */
            }
            CHECK(no_power() && !ebm_radio_tx_interlock_ok(&x) && x.state == RADIO_DEAD);
            if (when < 2u) CHECK(ebm_radio_close(&x) == EBM_RADIO_INTERLOCK); else (void)ebm_radio_close(&x);
            sim.stuck_at = sim.sending = sim.on_air = 0u; /* from here on, nothing may be on again */
            CHECK(ebm_radio_open(&x) == EBM_RADIO_OK && ebm_radio_tune(&x, 2437000000ull, 0) == EBM_RADIO_OK && hears() && ebm_radio_close(&x) == EBM_RADIO_OK);
            nothing_forbidden();
        }

    for (u32 k = 0u; k < 4u; ++k) { /* a bus that hangs, from the start and later */
        sim_reset();
        memset(&x, 0, sizeof x);
        if (k >= 2u) CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
        sim.bus_hangs = !(k & 1u);
        sim.pbus_hangs = k & 1u;
        sim.exposed = 0u;
        CHECK((k >= 2u ? ebm_radio_tune(&x, 2437000000ull, 0) : ebm_radio_open(&x)) == EBM_RADIO_BUS && no_power() && x.state == RADIO_DEAD);
        CHECK(sim.exposed < 500u * CPU_MHZ);
        sim.bus_hangs = sim.pbus_hangs = sim.sending = sim.on_air = 0u;
        sim.bus_until = sim.pbus_until = 0u;
        CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
        nothing_forbidden();
    }

    /* what the driver refuses to write */
    CHECK(!radio_pbus(4u, 1u, 1u) && !radio_pbus(5u, 1u, 0x77u) && !radio_pbus(5u, 2u, 1u) && !radio_pbus(1u, 1u, 0x07Cu) && !radio_pbus(6u, 1u, 0u));
    CHECK(!radio_pbus(0u, 0u, 0u) && !radio_pbus(0u, 3u, 0u) && !radio_pbus(0u, 1u, 512u));
    for (u32 block = 0x60u; block < 0x70u; ++block)
        for (u32 reg = 0u; reg < 64u; ++reg) {
            const int may = radio_ana_write(block, reg, 0x02u);
            CHECK(!may || (block != 0x6Du && block != 0x69u) || (block == 0x69u && reg == 6u));
            CHECK(!may || !(block == 0x61u && reg != 8u) || !(block == 0x66u && reg == 5u));
        }
    CHECK(!radio_ana_write(0x61u, 5u, 0x02u) && !radio_ana_write(0x66u, 5u, 0u));
#if defined(C6)
    CHECK(!radio_ana_write(0x61u, 8u, 0u)); /* bit 1 of it keeps the chip alive */
#endif
}

/* ---- The ring ---- */

static struct { u32 cycles, calls; } work;
static void busy_cpu(void *context) { (void)context; ++work.calls; if (work.cycles) pass(work.cycles); }

static void rings(void)
{
    static ebm_radio_t x;
    const radio_ring_t *const g = &radio_ring;
    for (u32 run = 0u; run < 6u; ++run) {
        sim_reset();
        memset(&x, 0, sizeof x);
        CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
        sim.delivers = SAW_NUMBERS;
        sim.lag = run < 3u ? 0u : run == 3u ? 1u : 12u;
        CHECK(radio_ring_start(&x, run & 1u ? ORDER_SPREAD : ORDER_PLAIN) == EBM_RADIO_OK);
        u64 next = 0u;
        i64 offset = 0;
        for (u32 turn_ = 0u; turn_ < 80u; ++turn_) {
            const u32 breaks = g->breaks;
            if (run == 1u && turn_ == 30u) { sim.skip_at = (i64)sim.count + 3; sim.skip = 1; }   /* one sample left out */
            if (run == 2u && turn_ == 30u) { sim.skip_at = (i64)sim.count + 3; sim.skip = -1; }  /* one written twice */
            if (run == 5u) pass((u64)(rnd() % 12000u) * TICK_CYCLES); /* a CPU that is nearly too slow */
            CHECK(radio_ring_next(&x) == EBM_RADIO_OK && g->end > g->begin && g->end - g->begin <= RADIO_RING);
            CHECK(!next || g->begin == next);
            next = g->end;
            CHECK(g->breaks == breaks);
            const volatile u32 *const at = BANK(g->bank ^ 1u);
            for (u64 n = g->begin; n < g->end; ++n) {
                const u32 v = at[n % RADIO_RING], got = run & 1u ? (v & 0xFFFFu) | (v >> 8 & 0xFF0000u) : v;
                if (turn_ == 0u && n == g->begin) offset = (i64)(got & 0xFFFFFu) - (i64)(n & 0xFFFFFu);
                const i64 wrong_by = ((i64)(got & 0xFFFFFu) - (i64)(n & 0xFFFFFu) - offset) & 0xFFFFF;
                if (run != 1u && run != 2u) CHECK(wrong_by == 0);
                else CHECK(wrong_by == 0 || (turn_ >= 29u && wrong_by == (run == 1u ? 1 : 0xFFFFF)));
            }
        }
        CHECK(offset == 0 && g->turns == 80u && !g->restarts && !g->breaks);
        if (run != 5u) CHECK(!g->late && g->reach_min >= 1u && g->reach_max <= 16u);
        sync();
        CHECK(llabs((i64)(radio_now() - g->zero) - (i64)sim.count) < 24);
        radio_capture_off();
        nothing_forbidden();
    }

    /* A break exactly where the bank changes: the unit stops in one bank and does not go on at the next place of the other. That is what the markers are for. */
    for (u32 k = 0u; k < 2u; ++k) {
        sim_reset();
        memset(&x, 0, sizeof x);
        CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
        sim.delivers = SAW_NUMBERS;
        CHECK(radio_ring_start(&x, ORDER_PLAIN) == EBM_RADIO_OK);
        for (u32 n = 0u; n < 10u; ++n) CHECK(radio_ring_next(&x) == EBM_RADIO_OK);
        CHECK(!g->breaks);
        /* in the bank that the CPU gets with the next turn: one marker more or less where its samples begin */
        const u32 at = (u32)(g->expected % RADIO_RING);
        if (k) store(radio_host_bank(BANK_BASE(g->bank)) == sim_bank[1] ? 1u : radio_host_bank(BANK_BASE(g->bank)) == sim_bank[2] ? 2u : 3u, at, RADIO_MARKER);
        else store(radio_host_bank(BANK_BASE(g->bank)) == sim_bank[1] ? 1u : radio_host_bank(BANK_BASE(g->bank)) == sim_bank[2] ? 2u : 3u, at - 1u, 7u);
        CHECK(radio_ring_next(&x) == EBM_RADIO_OK && g->breaks == 1u && radio_ring_next(&x) == EBM_RADIO_OK && g->breaks == 1u);
        radio_capture_off();
    }

    /* A CPU that comes too late loses samples. That is counted, and afterwards it goes on. */
    sim_reset();
    memset(&x, 0, sizeof x);
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
    sim.delivers = SAW_NUMBERS;
    x.service = busy_cpu;
    CHECK(radio_ring_start(&x, ORDER_PLAIN) == EBM_RADIO_OK);
    for (u32 n = 0u; n < 20u; ++n) {
        pass(n % 5u == 4u ? 16000u * TICK_CYCLES : 100u); /* 1 ms */
        CHECK(radio_ring_next(&x) == EBM_RADIO_OK);
        const volatile u32 *const at = BANK(g->bank ^ 1u);
        for (u64 i = g->begin; i < g->end; ++i) CHECK(at[i % RADIO_RING] == (i & 0xFFFFFu));
    }
    CHECK(g->restarts == 4u && !g->breaks && work.calls > 100u);

    /* A CPU that comes just in time for a change, or a little too late. That may not look as if the unit had stood still, although it takes 7 samples itself, like an ESP32-C6. */
    sim_reset();
    memset(&x, 0, sizeof x);
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
    sim.delivers = SAW_NUMBERS;
    sim.lag = 7u;
    CHECK(radio_ring_start(&x, ORDER_PLAIN) == EBM_RADIO_OK);
    for (u32 n = 0u; n < 60u; ++n) {
        const u64 come = g->zero + g->due - 40u + n;
        pass((come - radio_now()) * TICK_CYCLES);
        CHECK(radio_ring_next(&x) == EBM_RADIO_OK && !g->restarts && !g->breaks);
    }
    CHECK(g->late > 5u && g->late < 55u);

    /* The unit stands still for a moment, and then samples are missing somewhere inside a bank. That bank is thrown away, and afterwards the time of each sample is right. */
    for (u32 k = 0u; k < 3u; ++k) {
        static const u32 missing[3] = { 5u, 40u, 5000u };
        sim_reset();
        memset(&x, 0, sizeof x);
        CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
        sim.delivers = SAW_NUMBERS;
        sim.lag = 3u; /* as on an ESP32-S3. What is missing shows if it is more than that */
        CHECK(radio_ring_start(&x, ORDER_PLAIN) == EBM_RADIO_OK);
        const u64 zero = g->zero;
        for (u32 n = 0u; n < 20u; ++n) {
            if (n == 10u) { sync(); sim.behind += missing[k]; sim.shift += missing[k]; }
            CHECK(radio_ring_next(&x) == EBM_RADIO_OK && g->restarts == (n >= 10u) && !g->breaks);
            const volatile u32 *const at = BANK(g->bank ^ 1u);
            for (u64 i = g->begin; i < g->end; ++i) CHECK(llabs((i64)(at[i % RADIO_RING] & 0xFFFFFu) - (i64)(i + g->zero - zero)) <= (n >= 10u));
        }
    }

    /* and a switch of the transmitter that goes on meanwhile ends it */
    sim.stuck_at = S_SWITCH; sim.stuck_mask = 3u << 16; sim.stuck_value = 0u;
    CHECK(radio_ring_next(&x) == EBM_RADIO_INTERLOCK && no_power() && !sim.running && x.tx_failed == 2u);

    /* so does a chip that gets too hot */
    sim_reset();
    memset(&x, 0, sizeof x);
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK && radio_ring_start(&x, ORDER_PLAIN) == EBM_RADIO_OK);
    sim.temp_c = 65.5;
    u32 good_turns = 0u;
    while (radio_ring_next(&x) == EBM_RADIO_OK) CHECK(++good_turns < 1100u); /* 0.85 s */
    CHECK(x.state == RADIO_DEAD && no_power() && !sim.running && ebm_radio_open(&x) == EBM_RADIO_HOT);

    /* a unit without a clock */
    sim_reset();
    memset(&x, 0, sizeof x);
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
    sim.stuck_at = CAPTURE_AT; sim.stuck_mask = 0x7FFFu; sim.stuck_value = 0u;
    CHECK(radio_ring_start(&x, ORDER_PLAIN) == EBM_RADIO_NO_DATA);
}

/* ---- Bursts ---- */

static i32 raw_i(i64 n) { return ten_bits(mixed((u64)n)); }
static i32 raw_q(i64 n) { return ten_bits(mixed((u64)n) >> 10); }
static i32 down(i32 v, i32 by) { return (i32)floor((double)v / by); }

/* What sample k of a burst has to be, if its first one is raw sample n. */
static u32 should_be(const ebm_radio_format_t *f, i64 n, u32 k)
{
    i32 i, q;
    if (f->bits == 10u) return mixed((u64)(n + k)) | 0x42u << 20;
    if (f->rate_hz == 16000000u) { i = down(raw_i(n + k), 64); q = down(raw_q(n + k), 64); }
    else if (f->rate_hz == 8000000u) {
        const i64 m = n + 2 * (i64)k;
        i = down(raw_i(m - 1) + 2 * raw_i(m) + raw_i(m + 1), 4 * 64);
        q = down(raw_q(m - 1) + 2 * raw_q(m) + raw_q(m + 1), 4 * 64);
    } else {
        const i64 m = n + 3 * (i64)k;
        i = down(raw_i(m - 2) + 2 * (raw_i(m - 1) + raw_i(m) + raw_i(m + 1)) + raw_i(m + 2), 8 * 64);
        q = down(raw_q(m - 2) + 2 * (raw_q(m - 1) + raw_q(m) + raw_q(m + 1)) + raw_q(m + 2), 8 * 64);
    }
    CHECK(i >= -8 && i <= 7 && q >= -8 && q <= 7);
    return ((u32)i & 15u) | ((u32)q & 15u) << 4;
}

static void some_bursts(void)
{
    static ebm_radio_t x;
    ebm_radio_caps_t c;
    ebm_radio_block_t b;
    (void)ebm_radio_caps(&c);
    sim_reset();
    memset(&x, 0, sizeof x);
    CHECK(ebm_radio_burst(&x, 0, 0) == EBM_RADIO_BUSY && ebm_radio_open(&x) == EBM_RADIO_OK);
    x.lo_offset_hz = 1;
    CHECK(ebm_radio_tune(&x, 2450000000ull, 0) == EBM_RADIO_OK);
    sim.delivers = SAW_MIXED;
    for (u32 f = 0u; f < c.bursts; ++f)
        for (u32 run = 0u; run < 12u; ++run) {
            const u32 in_word = c.burst[f].bits == 4u ? 4u : 1u, most = c.burst[f].rate_hz > 16000000u ? RADIO_RING : 60000u;
            const u32 words = run == 0u ? 1u : run == 1u ? most / in_word : 1u + rnd() % (most / in_word), pieces = 1u + rnd() % 4u;
            ebm_radio_piece_t to[4];
            u32 left = words;
            for (u32 k = 0u; k < pieces; ++k) { /* each allocated alone, so AddressSanitizer sees one byte too many */
                const u32 w = k + 1u == pieces ? left : rnd() % (left + 1u);
                to[k].bytes = 4u * w;
                to[k].at = malloc(4u * w + !w);
                left -= w;
            }
            const u64 when = run & 1u ? radio_now() - x.opened + 5600u + rnd() % 40000u : 0u;
            const ebm_radio_burst_t what = { c.burst[f].rate_hz, c.burst[f].bits, run & 2u ? words * in_word : 0u, when, to, pieces };
            CHECK(ebm_radio_burst(&x, &what, &b) == EBM_RADIO_OK && b.samples == words * in_word && b.rate_hz == what.rate_hz && b.bits == what.bits && !b.lost);
            CHECK(!when || llabs((i64)(b.first - when)) <= (c.burst[f].rate_hz > 16000000u ? 16 : 0));
            const i64 n = c.burst[f].rate_hz > 16000000u ? 0 : (i64)(b.first + x.opened - radio_ring.zero);
            u32 k = 0u, clipped = 0u;
            for (u32 p = 0u; p < pieces; ++p) {
                for (u32 i = 0u; i < to[p].bytes / 4u * in_word; ++i, ++k) {
                    const u32 is = c.burst[f].bits == 4u ? ((u8 *)to[p].at)[i] : ((u32 *)to[p].at)[i], i4 = is & 15u, q4 = is >> 4 & 15u;
                    CHECK(is == should_be(&c.burst[f], n, k));
                    if (c.burst[f].bits == 4u) clipped += i4 == 7u || i4 == 8u || q4 == 7u || q4 == 8u;
                    else clipped += ten_bits(is) > 505 || ten_bits(is) < -505 || ten_bits(is >> 10) > 505 || ten_bits(is >> 10) < -505;
                }
                free(to[p].at);
            }
            CHECK(k == b.samples && clipped == b.clipped && x.state == RADIO_TUNED && !sim.running);
        }

    /* what it refuses, without changing anything */
    static u32 memory[3000];
    ebm_radio_piece_t to = { memory, sizeof memory };
    ebm_radio_burst_t what = { 16000000u, 4u, 0u, 0u, &to, 1u };
    memory[100] = 77u;
#define REFUSED(change, why) do { const ebm_radio_burst_t good_ = what; const ebm_radio_piece_t fine = to; change; CHECK(ebm_radio_burst(&x, &what, 0) == (why)); what = good_; to = fine; } while (0)
    REFUSED(what.rate_hz = 2000000u, EBM_RADIO_RANGE);
    REFUSED(what.bits = 8u, EBM_RADIO_RANGE);
    REFUSED(what.samples = 12004u, EBM_RADIO_MEMORY);
    REFUSED(what.samples = 6u, EBM_RADIO_RANGE);
    REFUSED(what.pieces = 0u, EBM_RADIO_RANGE);
    REFUSED(what.when = 1u, EBM_RADIO_RANGE);
    REFUSED(what.to = 0, EBM_RADIO_RANGE);
    REFUSED(to.bytes = 402u, EBM_RADIO_RANGE);
    REFUSED(to.at = (u8 *)memory + 2, EBM_RADIO_RANGE);
    REFUSED(what.rate_hz = 80000000u; what.bits = 10u; what.samples = RADIO_RING + 1u, EBM_RADIO_RANGE);
    CHECK(memory[100] == 77u && x.tx_checks && !x.tx_failures);
    x.lo_offset_hz = 0;
    CHECK(ebm_radio_tune(&x, 2450000000ull, 0) == EBM_RADIO_OK && ebm_radio_burst(&x, &what, &b) == EBM_RADIO_OK && b.if_hz > 3999000 && b.samples == 12000u);
    REFUSED(what.rate_hz = 8000000u, EBM_RADIO_RANGE); /* its filter would keep nothing of a signal at 4 MHz */

    /* a CPU that comes too late, a chip that gets too hot, and a switch of the transmitter that goes on */
    static u32 large[40000];
    to.at = large;
    to.bytes = sizeof large;
    x.service = busy_cpu;
    work.cycles = 20000u * TICK_CYCLES;
    CHECK(ebm_radio_burst(&x, &what, &b) == EBM_RADIO_LOST && !sim.running && x.state == RADIO_TUNED);
    work.cycles = 0u;
    CHECK(ebm_radio_burst(&x, &what, &b) == EBM_RADIO_OK);
    sim.temp_c = 66.0;
    CHECK(ebm_radio_burst(&x, &what, &b) == EBM_RADIO_HOT && no_power());
    sim.temp_c = 41.0;
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK && ebm_radio_tune(&x, 2450000000ull, 0) == EBM_RADIO_OK);
    sim.stuck_at = S_SWITCH; sim.stuck_mask = 3u << 16; sim.stuck_value = 0u;
    CHECK(ebm_radio_burst(&x, &what, &b) == EBM_RADIO_INTERLOCK && no_power());
}

/* ---- Streams ---- */

/* Listens to a tone at this distance from the tuned frequency. Returns its size in steps of the converter, and how far its phase is from where it should be at the time
 * that the stream reports. The rest is what does not turn with the tone. */
typedef struct { double size, phase, rest, dc_i, dc_q; u32 clipped; } heard_t;
static heard_t hear(ebm_radio_t *x, u32 rate, u32 bits, double offset_hz, double size)
{
    static u8 v[8192];
    ebm_radio_block_t b;
    heard_t h = { 0.0, 0.0, 0.0, 0.0, 0.0, 0u };
    double re = 0.0, im = 0.0, all_ = 0.0;
    const double mirrored = x->flags & EBM_RADIO_CONJUGATE ? -1.0 : 1.0, step = (bits == 8u ? 1.0 : 4.0) * pow(2.0, -x->louder);
    sim.delivers = SAW_TONE;
    sim.tone_size = size;
    sim.tone_turns = 0.1;
    sim.tone_hz = x->if_hz + mirrored * offset_hz;
    CHECK(ebm_radio_stream_start(x, rate, bits) == EBM_RADIO_OK && ebm_radio_stream_read(x, v, sizeof v, 100000u, &b) == (int)sizeof v);
    CHECK(!b.lost && b.rate_hz == rate && b.bits == bits && b.samples == sizeof v / (bits == 8u ? 2u : 1u) && !(b.flags & EBM_RADIO_CONJUGATE) && abs(b.if_hz) < 300);
    CHECK(ebm_radio_stream_stop(x) == EBM_RADIO_OK);
    for (u32 k = 0u; k < b.samples; ++k) {
        const double i = bits == 8u ? v[2u * k] - 127.5 : (double)((i32)((v[k] & 15u) ^ 8u) - 8), q = bits == 8u ? v[2u * k + 1u] - 127.5 : (double)((i32)((v[k] >> 4) ^ 8u) - 8);
        const double n = (double)(b.first + x->opened - radio_ring.zero) + 16e6 / rate * k;
        const double at = 2.0 * PI * (mirrored * (fmod(sim.tone_hz / 16e6 * n, 1.0) + 0.1) - mirrored * fmod((x->if_hz > 0 ? 0.25 : -0.25) * n, 1.0));
        re += i * cos(at) + q * sin(at);
        im += q * cos(at) - i * sin(at);
        all_ += i * i + q * q;
        h.dc_i += i * step / b.samples;
        h.dc_q += q * step / b.samples;
    }
    h.size = hypot(re, im) / b.samples * step;
    h.phase = atan2(im, re);
    h.rest = sqrt(fmax(0.0, all_ / b.samples * step * step - h.size * h.size));
    h.clipped = b.clipped;
    return h;
}

static void streams(void)
{
    static ebm_radio_t x;
    static u8 v[4096];
    ebm_radio_block_t b;
    sim_reset();
    memset(&x, 0, sizeof x);
    CHECK(ebm_radio_stream_start(&x, 250000u, 8u) == EBM_RADIO_BUSY && ebm_radio_stream_read(&x, v, 8u, 0u, &b) == EBM_RADIO_BUSY && ebm_radio_stream_stop(&x) == EBM_RADIO_BUSY);
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);

    /* the oscillator above the signal and below it */
    for (u32 side = 0u; side < 2u; ++side) {
        x.lo_offset_hz = side ? -RADIO_IF_HZ : 0;
        x.louder = -1;
        CHECK(ebm_radio_tune(&x, 2450000000ull, 0) == EBM_RADIO_OK);
        for (i32 khz = -100; khz <= 100; khz += 20) {
            const heard_t h = hear(&x, 250000u, 8u, khz * 1000.0, 240.0);
            CHECK(fabs(h.phase) < 0.022 && h.size > 240.0 * 0.944 && h.size < 240.0 * 1.02 && h.rest < 240.0 * 0.006 && !h.clipped);
        }
        x.louder = 2;
        for (u32 wide = 0u; wide < 2u; ++wide) { /* what is cut off on the way may not leave a constant part: less than a fifth of a step of the converter, or of 4 */
            const heard_t h = hear(&x, wide ? 500000u : 250000u, wide ? 4u : 8u, 62500.0, wide ? 5.0 : 20.0);
            CHECK(fabs(h.dc_i) < (wide ? 0.8 : 0.2) && fabs(h.dc_q) < (wide ? 0.8 : 0.2) && !h.clipped);
        }
        x.louder = -2;
        for (i32 khz = -200; khz <= 200; khz += 50) {
            const heard_t h = hear(&x, 500000u, 4u, khz * 1000.0, 90.0);
            CHECK(fabs(h.phase) < 0.05 && h.size > 90.0 * 0.80 && h.size < 90.0 * 1.04 && !h.clipped);
        }
    }
    x.lo_offset_hz = 0;
    CHECK(ebm_radio_tune(&x, 2450000000ull, 0) == EBM_RADIO_OK);

    /* what the filters keep out: nothing that ends up in the middle may be stronger than promised */
    double worst[2] = { 0.0, 0.0 }, beside[2] = { 0.0, 0.0 };
    for (u32 wide = 0u; wide < 2u; ++wide) {
        const double rate = wide ? 500e3 : 250e3;
        x.louder = wide ? 1 : 4; /* so loud that the rest of the tone is more than a step, but still fits */
        for (i32 k = -(i32)(8e6 / rate); k <= (i32)(8e6 / rate); ++k)
            for (i32 part = -2; part <= 2; ++part) {
                const double f = k * rate + part * 0.2 * rate;
                if (!k || fabs(f) > 8e6) continue;
                const heard_t h = hear(&x, (u32)rate, wide ? 4u : 8u, f, 250.0);
                const double left = hypot(h.size, h.rest) / 250.0;
                CHECK(!h.clipped);
                double *const most = fabs(fabs(k * rate) - 4e6) < 1.0 || fabs(fabs(k * rate) - 8e6) < 1.0 ? &worst[wide] : &beside[wide];
                if (left > *most) *most = left;
            }
    }
    CHECK(20.0 * log10(worst[0]) < -31.0 && 20.0 * log10(beside[0]) < -39.5);
    CHECK(20.0 * log10(worst[1]) < -26.0 && 20.0 * log10(beside[1]) < -34.0);

    /* As loud as the filters can take it. Nothing may wrap around: the signs have to be right, with each phase */
    sim.delivers = SAW_SQUARE;
    sim.tone_size = 256.0;
    x.louder = 6;
    for (u32 wide = 0u; wide < 2u; ++wide)
        for (i32 eighths = 1; eighths < 8; eighths += 2) {
            sim.tone_hz = 4e6;
            sim.tone_turns = eighths / 8.0;
            const u32 bytes = 512u;
            const int i_up = eighths == 1 || eighths == 7, q_up = !(eighths == 1 || eighths == 3); /* mirrored */
            CHECK(ebm_radio_stream_start(&x, wide ? 500000u : 250000u, wide ? 4u : 8u) == EBM_RADIO_OK && ebm_radio_stream_read(&x, v, bytes, 100000u, &b) == (int)bytes);
            CHECK(ebm_radio_stream_stop(&x) == EBM_RADIO_OK && b.clipped == 2u * b.samples);
            for (u32 k = 0u; k < b.samples; ++k) {
                if (wide) CHECK(v[k] == ((i_up ? 7u : 8u) | (q_up ? 7u : 8u) << 4));
                else CHECK(v[2u * k] == (i_up ? 255u : 0u) && v[2u * k + 1u] == (q_up ? 255u : 0u));
            }
        }

    /* Louder than that, the result is wrong, and it has to say so. Even if the signal is 8 MHz beside the tuned frequency, where hardly anything comes through */
    x.louder = -2;
    sim.delivers = SAW_TONE;
    sim.tone_hz = -4e6 + 300000.0;
    for (u32 k = 0u; k < 4u; ++k) {
        const int too_loud = k & 1u, wide = k >> 1;
        sim.tone_size = too_loud ? 300.0 : 240.0;
        CHECK(ebm_radio_stream_start(&x, wide ? 500000u : 250000u, wide ? 4u : 8u) == EBM_RADIO_OK && ebm_radio_stream_read(&x, v, 512u, 100000u, &b) == 512);
        CHECK(ebm_radio_stream_stop(&x) == EBM_RADIO_OK && (too_loud ? b.clipped >= 16u : !b.clipped));
    }

    /* A CPU that is late now and then. Time, samples and losses have to add up, and the tone has to be where the time says, also behind a hole */
    x.louder = -1;
    x.service = busy_cpu;
    sim.delivers = SAW_TONE;
    sim.tone_hz = 4e6 - 10000.0; /* exactly 10 kHz in the stream, whatever the step of the PLL */
    sim.tone_size = 200.0;
    sim.tone_turns = 0.0;
    CHECK(ebm_radio_stream_start(&x, 250000u, 8u) == EBM_RADIO_OK);
    u64 next = 0u, lost = 0u;
    u32 holes = 0u, empty = 0u, bad = 0u, seen = 0u;
    for (u32 n = 0u; n < 4000u; ++n) {
        const u32 want = 32u * (1u + rnd() % 16u);
        if (n % 400u == 399u) pass((8000u + rnd() % 40000u) * TICK_CYCLES);
        const int got = ebm_radio_stream_read(&x, v, want, n % 3u ? 5000u : rnd() % 300u, &b);
        CHECK(got >= 0 && got <= (int)want && got % 32 == 0);
        if (!got) { ++empty; continue; }
        CHECK(!next || b.first == next + b.lost * 64u);
        next = b.first + b.samples * 64u;
        lost += b.lost;
        holes += b.lost != 0u;
        for (u32 k = b.lost ? 12u : 0u; k < b.samples; ++k, ++seen) { /* behind a hole, the filters still have older samples for a while */
            const double at = 2.0 * PI * fmod(10000.0 * (double)(b.first + x.opened - radio_ring.zero + 64u * k) / 16e6, 1.0);
            const double i = v[2u * k] - 127.5, q = v[2u * k + 1u] - 127.5;
            bad += hypot(i - hypot(i, q) * cos(at), q - hypot(i, q) * sin(at)) > 4.0 || hypot(i, q) < 90.0;
        }
    }
    if (!(holes >= 3u && lost > 1000u && empty > 10u && !bad && seen > 50000u)) printf("holes %u, lost %llu, empty %u, bad %u, seen %u\n", holes, (unsigned long long)lost, empty, bad, seen);
    CHECK(holes >= 3u && lost > 1000u && empty > 10u && !bad && seen > 50000u);
    CHECK(ebm_radio_set_gain(&x, 50u) == EBM_RADIO_BUSY && ebm_radio_tune(&x, 2450000000ull, 0) == EBM_RADIO_BUSY && ebm_radio_tx_interlock_ok(&x));
    sim.temp_c = 70.0;
    int end;
    while ((end = ebm_radio_stream_read(&x, v, sizeof v, 100000u, &b)) > 0) {}
    CHECK(end == EBM_RADIO_HOT && no_power() && ebm_radio_stream_read(&x, v, 8u, 0u, &b) == EBM_RADIO_BUSY);
    sim.temp_c = 41.0;
    nothing_forbidden();

    /* refused without touching anything */
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK);
    x.lo_offset_hz = 1;
    CHECK(ebm_radio_tune(&x, 2450000000ull, 0) == EBM_RADIO_OK && ebm_radio_stream_start(&x, 250000u, 8u) == EBM_RADIO_RANGE);
    x.lo_offset_hz = 0;
    CHECK(ebm_radio_tune(&x, 2450000000ull, 0) == EBM_RADIO_OK && ebm_radio_stream_start(&x, 250000u, 4u) == EBM_RADIO_RANGE);
    x.louder = 7;
    CHECK(ebm_radio_stream_start(&x, 250000u, 8u) == EBM_RADIO_RANGE && x.state == RADIO_TUNED);
    x.louder = 0;
    CHECK(ebm_radio_stream_start(&x, 250000u, 8u) == EBM_RADIO_OK && ebm_radio_stream_read(&x, v, 48u, 0u, &b) == EBM_RADIO_RANGE && ebm_radio_close(&x) == EBM_RADIO_OK && no_power());
}

/* ---- Levels and the constant part ---- */

static void levels(void)
{
    static ebm_radio_t x;
    radio_level_t l;
    static u32 v[4096];
    for (u32 k = 0u; k < 4096u; ++k) v[k] = ((k & 1u ? 30u : 10u) & 1023u) | ((u32)(k & 2u ? -7 : -1) & 1023u) << 10 | 57u << 20;
    radio_level(v, 4096u, &l);
    CHECK(l.dc_i == 20 * 16 && l.dc_q == -4 * 16 && l.power_i == 100u * 16u && l.power_q == 9u * 16u && l.cross == 0 && l.peak == 30 && !l.zeros && !l.markers);
    for (u32 k = 0u; k < 4096u; ++k) v[k] = (k & 1u ? 511u | 511u << 10 : 512u | 512u << 10);
    radio_level(v, 4096u, &l);
    CHECK(l.dc_i == -8 && l.power_i == (u32)(511.5 * 511.5 * 16.0) && l.cross == (i32)l.power_i && l.peak == 512);

    sim_reset();
    memset(&x, 0, sizeof x);
    CHECK(ebm_radio_open(&x) == EBM_RADIO_OK && ebm_radio_tune(&x, 2250000000ull, 0) == EBM_RADIO_OK);
    CHECK(radio_snapshot(0u, 4096u, RATE_16, ORDER_PLAIN, 0u) == EBM_RADIO_OK && radio_snapshot(1u, RADIO_RING, RATE_80, ORDER_PLAIN, 0u) == EBM_RADIO_OK);
    CHECK(radio_snapshot(0u, 0u, RATE_16, ORDER_PLAIN, 0u) == EBM_RADIO_RANGE && radio_snapshot(0u, RADIO_RING + 1u, RATE_16, ORDER_PLAIN, 0u) == EBM_RADIO_RANGE);
    radio_level(BANK(1u), RADIO_RING, &l);
    CHECK(!l.zeros && !l.markers && abs(l.dc_i) < 70 * 16 && abs(l.dc_q) < 70 * 16); /* less than one code of the first pair */
    const double noise = 4.5 * 4.5 + 9.0;
    CHECK(l.power_i / 16.0 > 0.8 * noise && l.power_i / 16.0 < 1.6 * noise);

    /* the constant part, at every gain and wherever it points, also if it is several times the range of the converter */
    ebm_radio_tune_info_t at;
    for (u32 mhz = 2260u; mhz < 2700u; mhz += 37u)
        for (u32 k = 0u; k < 3u; ++k) {
            sim.leak = k * 3000.0;
            CHECK(ebm_radio_tune(&x, mhz * 1000000ull, &at) == EBM_RADIO_OK && abs(at.dc_i_x16) < 70 * 16 && abs(at.dc_q_x16) < 70 * 16);
            for (u32 gain = 1u; gain < 80u; gain += 13u) CHECK(ebm_radio_set_gain(&x, gain) == EBM_RADIO_OK && abs(x.dc_left[0]) < 90 * 16 && abs(x.dc_left[1]) < 90 * 16);
            CHECK(ebm_radio_set_gain(&x, 57u) == EBM_RADIO_OK);
        }
    /* A beacon from near by comes in the middle of the search, and lasts about half as long. Once it is over, the receiver has to hear. */
    sim.leak = 290.0;
    for (u32 k = 0u; k < 40u; ++k) {
        sim.near_by = k & 1u ? 1500.0 : 700.0;
        sim.near_from = sim.t + k * 125u * CPU_MHZ;
        sim.near_until = sim.near_from + 2300u * CPU_MHZ;
        CHECK(ebm_radio_set_gain(&x, 55u + k % 12u) == EBM_RADIO_OK);
        if (sim.t < sim.near_until) pass(sim.near_until - sim.t);
        CHECK(radio_snapshot(0u, 4096u, RATE_16, ORDER_PLAIN, 0u) == EBM_RADIO_OK);
        radio_level(BANK(0u), 4096u, &l);
        CHECK(abs(l.dc_i) < 130 * 16 && abs(l.dc_q) < 130 * 16);
    }
    CHECK(x.priv[RADIO_AGAIN] >= 10u && x.priv[RADIO_AGAIN] <= 80u);
    sim.near_by = 0.0;
    sim.leak = 60000.0; /* more than the DACs can take away. It has to show in the report */
    CHECK(ebm_radio_tune(&x, 2437000000ull, &at) == EBM_RADIO_OK && (abs(at.dc_i_x16) > 7900 || abs(at.dc_q_x16) > 7900));
    nothing_forbidden();
}

/* ---- The firmware for the first run on a board ---- */

static const char *verdict(void)
{
    const char *const v = strstr(said, "VERDICT");
    CHECK(v && strstr(v, "DONE"));
    return v;
}

static void run(void)
{
    length = 0u;
    memset(&r, 0, sizeof r);
    memset(&good, 0, sizeof good);
    hot = 0u;
    CHECK(bringup() == 0);
}

static void firmware(int print)
{
    CHECK(db10(1u) == 0 && db10(10u) == 100 && db10(1000000000000ull) == 1200 && db10(2u) == 30 && db10(0u) == -999);
    for (double a = 0.0; a < 6.28; a += 0.01) CHECK(abs(half_turn(angle((i32)(1e6 * cos(a)), (i32)(1e6 * sin(a))) - (i32)(a / 2.0 / PI * 65536.0))) < 12);

    sim_reset();
    run();
    if (print) fwrite(said, 1u, length, stdout);
    CHECK(strstr(verdict(), "tx_off=1 pll=1 null=1 step=1 lines=1 ring=1 hot=0") && strstr(said, " tx_failures=0 tx_failed=0\nVERDICT") && no_power());
    nothing_forbidden();

    sim_reset();
    sim.deaf = 1u;
    run();
    CHECK(strstr(verdict(), "tx_off=1 pll=1 ") && strstr(verdict(), " lines=0 ") && no_power() && !sim.wrong_writes);

    /* A chip that gets too hot: from the start, and later. It has to come to the end all the same, without power. */
    for (u32 k = 0u; k < 2u; ++k) {
        sim_reset();
        sim.temp_c = k ? HOTTEST - 1.0 : HOTTEST + 1.0;
        sim.warming = k ? 1.5 : 0.0;
        run();
        CHECK(strstr(verdict(), " hot=1 ") && no_power() && !sim.wrong_writes && !sim.sending);
    }
}

int main(int argc, char **argv)
{
    (void)argv;
    sim_reset();
    arithmetic();
    plans();
    opening();
    faults();
    rings();
    some_bursts();
    streams();
    levels();
    firmware(argc > 1);
    puts("radio: all checks passed");
    return 0;
}
