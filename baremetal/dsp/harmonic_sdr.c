/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "harmonic_sdr.h"

const u8 ebm_harmonic_k[EBM_HARMONICS] = { 1u, 2u, 3u, 5u, 6u, 11u, 18u };

#define DATA_SHEET(from_mhz, to_mhz) \
    { from_mhz * 1000000ull, to_mhz * 1000000ull, 1000000u, 100000u, 6400000u, { 40u, 40u, 40u, 40u, 0u, 40u, 10u }, 1u << 6 }
const ebm_tuner_t ebm_tuners[4] = {
    DATA_SHEET(2402u, 2484u), DATA_SHEET(2402u, 2484u), DATA_SHEET(2402u, 2484u), DATA_SHEET(5180u, 5885u)
};

/* a / b rounded down, for b below 2^31. A plain division of 64 bits would need libgcc. */
static u64 divide(u64 a, u32 b)
{
    u32 rest = 0u;
    for (u32 n = 64u; n; --n) {
        rest = rest << 1 | (u32)(a >> 63);
        a <<= 1;
        if (rest >= b) {
            rest -= b;
            a |= 1u;
        }
    }
    return a;
}

static u64 smaller(u64 a, u64 b)
{
    return a < b ? a : b;
}

static u64 larger(u64 a, u64 b)
{
    return a > b ? a : b;
}

/* The PLL frequency that puts rf at this place in the baseband, rounded up or down to a multiple of its step. All of this is for
 * a harmonic that isn't mirrored. A mirrored one swaps the two sides of 0, and both are equally usable. */
static u64 tuning(const ebm_tuner_t *t, u64 rf, u32 k, i64 at, u32 up)
{
    const i64 six = 6 * ((i64)rf - at);
    const u32 step = k * t->pll_step;
    return six <= 0 ? 0u : divide((u64)six + (up ? step - 1u : 0u), step) * t->pll_step;
}

/* The other way round. Six times the place of rf in the baseband is always a whole number of Hz. */
static i64 six_times_at(u64 rf, u32 k, u64 pll)
{
    return 6 * (i64)rf - (i64)(k * pll);
}

int ebm_harmonic_plan(const ebm_tuner_t *t, u64 rf, u32 span, ebm_harmonic_plan_t *p)
{
    if (!t || !p || !t->pll_step) return 0;
    const i64 near = (i64)t->if_min + span / 2u, far = (i64)t->if_max - span / 2u;
    const u64 first = divide(t->pll_min + t->pll_step - 1u, t->pll_step) * t->pll_step;
    const u64 last = divide(t->pll_max, t->pll_step) * t->pll_step;
    u32 loss = 256u;
    if (near > far) return 0;
    for (u32 h = 0u; h < EBM_HARMONICS; ++h) {
        const u32 k = ebm_harmonic_k[h];
        u64 low = larger(first, tuning(t, rf, k, far, 1u)), high = smaller(last, tuning(t, rf, k, -far, 0u));
        /* If a limit of the PLL puts rf too close to 0, both tunings have to be on the other side of 0. */
        if (six_times_at(rf, k, low) < 6 * near) low = larger(low, tuning(t, rf, k, -near, 1u));
        if (six_times_at(rf, k, high) > -6 * near) high = smaller(high, tuning(t, rf, k, near, 0u));
        if (low >= high) continue;

        u32 gap = k; /* in sixths, to a spur that doesn't move */
        for (u32 o = 0u; o < EBM_HARMONICS; ++o) {
            const u32 other = ebm_harmonic_k[o], d = other > k ? other - k : k - other;
            if (d && d < gap) gap = d;
        }
        const u32 apart = (u32)divide((high - low) * gap, 6u);
        if (t->loss_db[h] > loss || (t->loss_db[h] == loss && apart <= p->apart)) continue;
        const i32 sign = t->mirrored >> h & 1u ? -1 : 1;
        loss = t->loss_db[h];
        p->k = sign * (i32)k;
        p->apart = apart;
        p->pll[0] = low;
        p->pll[1] = high;
        for (u32 n = 0u; n < 2u; ++n) {
            const i32 six = (i32)six_times_at(rf, k, p->pll[n]);
            p->at[n] = sign * ((six + (six < 0 ? -3 : 3)) / 6);
        }
    }
    return loss < 256u;
}

i32 ebm_harmonic_shift(const ebm_harmonic_plan_t *p, i32 k, u32 n, u32 rate)
{
    const u32 size = (u32)(k < 0 ? -k : k);
    const i32 bins = (i32)divide((p->pll[1] - p->pll[0]) * (size * n) + 3ull * rate, 6u * rate);
    return k < 0 ? bins : -bins;
}

/* The most power within one bin of this one, which counts from 0 in both directions. 0 outside the spectrum. */
static u32 around(const u32 *power, u32 n, i32 at)
{
    const i32 half = (i32)(n / 2u);
    u32 most = 0u;
    if (at < -half || at >= half) return 0u;
    for (i32 b = at > -half ? at - 1 : at; b <= at + 1 && b < half; ++b) {
        const u32 v = power[b < 0 ? b + (i32)n : b];
        if (v > most) most = v;
    }
    return most;
}

void ebm_harmonic_keep(const u32 *first, const u32 *second, u32 *out, u32 n, i32 shift)
{
    for (u32 b = 0u; b < n; ++b) {
        const u32 other = around(second, n, (i32)(b < n / 2u ? b : b - n) + shift);
        out[b] = first[b] < other ? first[b] : other;
    }
}

i32 ebm_harmonic_of(const ebm_harmonic_plan_t *p, const u32 *first, const u32 *second, u32 n, u32 rate, u32 bin)
{
    const i32 at = (i32)(bin < n / 2u ? bin : bin - n);
    const u32 a = first[bin];
    u32 low = 1u, high = 4u; /* the ratio to beat */
    i32 best = EBM_HARMONIC_NONE;
    for (u32 h = 0u; h <= 2u * EBM_HARMONICS; ++h) {
        const i32 k = !h ? 0 : h & 1u ? (i32)ebm_harmonic_k[h / 2u] : -(i32)ebm_harmonic_k[h / 2u - 1u];
        const u32 b = around(second, n, at + ebm_harmonic_shift(p, k, n, rate));
        if ((u64)(a < b ? a : b) * high > (u64)low * (a < b ? b : a)) {
            low = a < b ? a : b;
            high = a < b ? b : a;
            best = k;
        }
    }
    return best;
}
