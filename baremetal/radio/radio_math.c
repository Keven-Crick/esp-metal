/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Arithmetic behind ebm_radio.h: which product of the mixer and which PLL frequency receive a given frequency, and the codes for gain, filter and
 * calibration. No registers, so tests/test_radio_unified.c checks all of it on a PC.
 *
 * Several formulas here derive from analysis of Espressif's library esp-phy-lib, commit cecd9b9, which is under Apache-2.0: the law between tuning word and
 * frequency, the gain codes, the filter codes, the charge-pump code. So this file is under Apache-2.0 only. The library is neither linked nor needed. */
#include "radio_internal.h"

/* n / d, or 0xFFFFFFFF if that has more than 32 bits. Without libgcc there is no other 64-bit division. */
u32 radio_div(u64 n, u32 d)
{
    u32 rest = 0u, q = 0u, over = d == 0u;
    for (u32 k = 0u; k < 64u; ++k) {
        const u32 carry = rest >> 31;
        rest = rest << 1 | (u32)(n >> 63);
        n <<= 1;
        over |= q >> 31;
        q <<= 1;
        if (carry || rest >= d) { rest -= d; q |= 1u; }
    }
    return over ? 0xFFFFFFFFu : q;
}

static u32 size(i32 v) { return v < 0 ? 0u - (u32)v : (u32)v; }

/* PLL = unit * (32 + (word + plus) / 2^bits), and product n receives at |n| / 6 of it. So word + plus + 32 * 2^bits = lo * 2^bits / (unit / 6 * |n|).
 * nearest = 0 rounds down and leaves plus out, as Espressif's library does. Then the oscillator ends up to one step beside its place. */
u32 radio_word(const radio_synth_t *s, u64 lo_hz, i32 product, int nearest)
{
    const u32 unit = s->unit_hz / 6u * size(product);
    const u64 scaled = s->bits == 19u ? lo_hz << 19 : lo_hz << 16;
    return radio_div(scaled + (nearest ? unit / 2u : 0u), unit) - (32u << s->bits) - (nearest ? s->plus : 0u);
}

/* The same backwards, to the nearest Hz. product 6 gives the PLL itself. */
u64 radio_word_hz(const radio_synth_t *s, u32 word, i32 product)
{
    const u64 scaled = (u64)(word + s->plus + (32u << s->bits)) * (s->unit_hz / 6u * size(product));
    return s->bits == 19u ? (scaled + (1u << 18)) >> 19 : (scaled + (1u << 15)) >> 16;
}

/* The capacitor code for which the free oscillator would sit right on this frequency: a * (1000 MHz / PLL)^2 - b, the physics of an LC oscillator. */
u32 radio_expected_code(const radio_synth_t *s, u32 pll_khz)
{
    const u32 f = (pll_khz + 50u) / 100u;
    const i32 code = (i32)((radio_div((u64)s->curve_a * 1600000000u, f * f) + 8u) >> 4) - (i32)s->curve_b;
    return code < 0 ? 0u : code > 511 ? 511u : (u32)code;
}

static int try_lo(const radio_synth_t *s, const ebm_radio_band_t *b, u64 rf_hz, i64 offset, radio_plan_t *p)
{
    const i64 lo = (i64)rf_hz + offset;
    if (lo <= 0) return 0;
    const u32 word = radio_word(s, (u64)lo, b->product, 1);
    const u64 pll = radio_word_hz(s, word, 6);
    if (pll < s->pll_min_hz || pll > s->pll_max_hz) return 0;
    p->product = b->product;
    p->word = word;
    p->pll_hz = pll;
    p->lo_hz = radio_word_hz(s, word, b->product);
    /* The capture unit delivers oscillator minus signal. A negative product mirrors that once more. */
    const i32 above = (i32)((i64)p->lo_hz - (i64)rf_hz);
    p->if_hz = b->product > 0 ? above : -above;
    p->flags = b->flags & ~(u32)EBM_RADIO_ON_REQUEST;
    if (b->product > 0) p->flags |= EBM_RADIO_CONJUGATE;
    if (pll < s->sure_min_hz || pll > s->sure_max_hz) p->flags |= EBM_RADIO_EDGE;
    p->main_hz = b->flags & EBM_RADIO_HARMONIC ? radio_word_hz(s, word, b->flags & EBM_RADIO_LO_DIV_5_6 ? 5 : 6) : 0u;
    p->tier = b->tier;
    p->tier_elsewhere = b->tier_elsewhere;
    return 1;
}

/* With product 0 the band decides. Otherwise only the range of the PLL does. If the oscillator can't sit on the wanted side, it takes the other one. */
int radio_plan(const radio_synth_t *s, u64 rf_hz, i32 lo_offset_hz, i32 product, radio_plan_t *p)
{
    const i64 offset = lo_offset_hz ? lo_offset_hz : RADIO_IF_HZ;
    if (rf_hz > 8000000000ull || size(lo_offset_hz) > 40000000u) return 0;
    for (u32 k = 0u; k < s->bands; ++k) {
        const ebm_radio_band_t *b = &s->band[k];
        if (product ? b->product != product : (b->flags & EBM_RADIO_ON_REQUEST) || rf_hz < b->lo_hz || rf_hz >= b->hi_hz) continue;
        return try_lo(s, b, rf_hz, offset, p) || try_lo(s, b, rf_hz, -offset, p);
    }
    return 0;
}

/* Gain index = 6 * coarse + fine - 3 + RF. Three parts, and the last two share a word of the PBUS. The first amplifier sets the noise of everything behind it.
 * So RF gets as much as it can while at least 12 steps are left for the rest. */
static const u8 rf_steps[8] = { 0u, 6u, 16u, 22u, 28u, 34u, 40u, 48u }, rf_code[8] = { 0x00u, 0x01u, 0x03u, 0x2Bu, 0x37u, 0x39u, 0x3Bu, 0x3Fu };
static const u8 coarse_code[6] = { 0x00u, 0x20u, 0x30u, 0x38u, 0x3Cu, 0x3Eu };

void radio_gain_words(u32 index, u32 *coarse, u32 *rf)
{
    if (index > RADIO_GAIN_MAX) index = RADIO_GAIN_MAX;
    u32 k = 7u;
    while (k && rf_steps[k] + 12u > index + 3u) --k;
    const u32 rest = index + 3u - rf_steps[k];
    *coarse = coarse_code[rest / 6u];
    *rf = rf_code[k] | rest % 6u << 6;
}

/* -1 if these are not words of this table. */
i32 radio_gain_index(u32 coarse, u32 rf)
{
    for (u32 c = 0u; c < 6u; ++c)
        for (u32 k = 0u; k < 8u; ++k)
            if (coarse_code[c] == coarse && rf_code[k] == (rf & 63u)) return (i32)(6u * c + (rf >> 6) + rf_steps[k]) - 3;
    return -1;
}

/* rc: what the chip measured for its own resistors and capacitors. A higher code makes the filter narrower. */
u32 radio_filter_code(u32 rc, u32 divisor, u32 most)
{
    const u32 v = 82u * (rc + 56u) / divisor;
    return v < 10u ? 2u : v - 8u > most ? most : v - 8u;
}

u32 radio_charge_pump_code(u32 measured)
{
    const u32 v = 7u * measured / 6u + 9u;
    return v > 31u ? 31u : v;
}

/* range: 0 for -10 to 80 degrees, -1 for 20 to 100. */
i32 radio_temp_c_x100(u32 raw, i32 range)
{
    return ((i32)(raw & 255u) * 4386 - 278800 * range - 205200) / 100;
}

/* How many words of the ring come before the first marker (marker = 1), or before the first one that is none (marker = 0). count if there is none in reach. So in a
 * bank that the capture unit has left, the first finds the place where it stopped, and the second the place where it began. */
u32 radio_first(const volatile u32 *ring, u32 from, u32 count, int marker)
{
    u32 n = 0u;
    while (n < count && (ring[(from + n) % RADIO_RING] == RADIO_MARKER) != marker) ++n;
    return n;
}

u64 ebm_radio_period_q16(u32 period_us, i32 crystal_ppb, i32 doppler_ppb)
{
    const i32 change = crystal_ppb - doppler_ppb;
    if (period_us > 10000000u || size(crystal_ppb) > 100000u || size(doppler_ppb) > 100000u) return 0u;
    const u64 nominal = (u64)period_us << 20; /* 16 ticks per us, times 2^16 */
    const u32 by = radio_div(nominal * size(change), (u32)(1000000000 + doppler_ppb));
    return change < 0 ? nominal - by : nominal + by;
}
