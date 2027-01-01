/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. See rf_sense.h for what this can do and what it cannot.
 *
 * A frame becomes 1 to 64 channels. Ten times per second their averages take two ways:
 *
 *   minus the slow mean > first principal component > 25.6 s of history > spectrum > breathing
 *   high-pass at 0.5 Hz > energy > against the noise floor > motion and bursts
 *
 * Inside, 1 is 1/4096 of the mean amplitude for CSI, and 1/8 of a sensor step for I/Q and scalars. */
#include "rf_sense.h"
#include "ebm_fft.h"
#include "fft_tables.h"
#include "pie_kernels.h"

#define TICK_US      (1000000u / RF_SENSE_TICK_HZ)
#define GAP_TICKS    20u   /* without input for longer than this, everything but the noise floor starts over */
#define LEARN_TICKS  30u   /* until then the noise floor is unknown, so nothing counts as motion */
#define HOLD_TICKS   15u   /* motion lasts this long after the last tick that showed it */
#define IMPACT_TICKS 25u   /* a burst stays visible for five reports */
#define MEAN_MIN     16    /* time constant of the slow mean, in ticks: this short while something moves, */
#define MEAN_MAX     128   /* and up to this long in a calm room */
#define ENERGY_MAX   0x0fffffffu /* 16 of them fit in 32 bits */
#define MANY         8u    /* from this many subcarriers on, a frame is divided by its own mean */

/* Butterworth high-pass of second order at 0.5 Hz for 10 samples per second, times 4096. The bilinear transform gives
 * (0.80059, -2 * 0.80059, 0.80059) over (1, -1.56102, 0.64135). */
#define HP_B0 3279
#define HP_A1 6394
#define HP_A2 2627

/* Breathing: bins of 10/256 Hz. 0.15 to 0.45 Hz is 3.8 to 11.5. */
#define LINE_FIRST 4u
#define LINE_LAST  12u
#define MOTION_BIN 14u
#define LINE_REPORTS 25u /* The line has to stay for 12.5 s, half a window. Slow drift makes lines too, but most last 2 s. */
#define CALM_TICKS (RF_SENSE_WINDOW + LINE_REPORTS * RF_SENSE_TRACE)

const u8 rf_sense_band_edge[RF_SENSE_CELLS + 1u] = { 1, 2, 3, 4, 5, 6, 8, 10, 12, 14, 18, 25, 36, 52, 74, 100, 128 };

/* ---------- Arithmetic ---------- */

static i32 sat16(i32 v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : v; }
static i32 clamp(i32 v, i32 low, i32 high) { return v < low ? low : v > high ? high : v; }
static i32 magnitude(i32 v) { return v < 0 ? -v : v; }
static i32 scale12(i32 factor, i32 v) { return (i32)(((i64)factor * v) >> 12); }

static u32 root(u32 v)
{
    u32 r = 0u;
    for (u32 bit = 1u << 15; bit; bit >>= 1) if ((r | bit) * (r | bit) <= v) r |= bit;
    return r;
}

/* 256 * sqrt(v), with 16 correct bits also for small v */
static u32 root_q8(u32 v)
{
    u32 half = 0u;
    while (v && v < 1u << 30) { v <<= 2; ++half; }
    return (root(v) << 8) >> half;
}

/* 4096 * log2(v), 0 for 0. The parabola is within 0.03 dB. */
static i32 log2_q12(u32 v)
{
    u32 whole = 31u;
    if (!v) return 0;
    while (!(v >> 31)) { v <<= 1; --whole; }
    const u32 m = v >> 19 & 4095u;
    return (i32)((whole << 12) + m + (((m * (4096u - m)) >> 12) * 1405u >> 12));
}

/* The vector unit of the ESP32-S3 and plain C give the same bits. */
static i64 dot(u32 pie, const i16 *a, const i16 *b, u32 n)
{
    return pie ? ebm_pie_dot_i16(a, b, n) : ebm_c99_dot_i16(a, b, n);
}

static void square_pairs(u32 pie, const i16 *iq, u32 *out, u32 n)
{
    if (pie) ebm_pie_cmag2_i16(iq, out, n);
    else ebm_c99_cmag2_i16(iq, out, n);
}

static u32 mean_square(const rf_sense_t *s, const i16 *v)
{
    const u64 all = (u64)dot(s->pie, v, v, s->channels);
    const u32 mean = (all >> 32 ? 0xffffffffu : (u32)all) / s->channels;
    return mean < ENERGY_MAX ? mean : ENERGY_MAX;
}

/* From the sum of 16 squares inside to the unit of the report. */
static u32 power_out(const rf_sense_t *s, u32 sum16)
{
    return (u32)(s->kind == RF_SENSE_CSI ? ((u64)sum16 * 15625u) >> 22 : ((u64)sum16 * 25u) >> 8);
}

/* ---------- Breathing: one spectrum per report ---------- */

/* Subtract the straight line that fits best, and scale up to 14 bits: the FFT divides by 256. Returns how many times the input
 * was doubled. */
static i32 prepare_window(rf_sense_t *s)
{
    const i16 *h = s->history;
    i32 sum = 0, tilt = 0, most = 0, doubled = 0;
    for (i32 i = 0; i < 256; ++i) { sum += h[i]; tilt += h[i] * (2 * i - 255); }
    const i32 mean = sum / 256, slope = tilt / 1365; /* the squares of 2i - 255 add up to 1365.3 * 4096 */
    for (i32 i = 0; i < 256; ++i) {
        const i32 v = magnitude(h[i] - mean - ((slope * (2 * i - 255)) >> 12));
        if (v > most) most = v;
    }
    while (most && most < 8192 && doubled < 13) { most *= 2; ++doubled; }
    while (most >= 16384) { most /= 2; --doubled; }
    for (i32 i = 0; i < 256; ++i) {
        const i32 v = h[i] - mean - ((slope * (2 * i - 255)) >> 12);
        s->a.window[i] = (i16)(doubled >= 0 ? v * (1 << doubled) : v >> -doubled);
    }
    return doubled;
}

static u32 mean_bins(const u32 *power, u32 from, u32 end)
{
    u32 sum = 0u;
    for (u32 k = from; k < end; ++k) sum += power[k]; /* all bins together stay below 2^28 */
    return sum / (end - from);
}

/* Power in these bins, as the sum of 16 mean squares per channel. A tone of amplitude A has 3/32 A^2 in its three bins. */
static u32 band_power(const rf_sense_t *s, i32 doubled, u32 from, u32 end)
{
    u32 sum = 0u;
    for (u32 k = from; k < end; ++k) sum += s->b.half.power[k];
    u64 v = ((u64)sum * 21845u) >> 8;
    for (; doubled > 0; --doubled) v >>= 2;
    for (; doubled < 0; ++doubled) v <<= 2;
    return (v >> 32 ? 0xffffffffu : (u32)v) / s->channels;
}

/* Find the strongest line between 9 and 27 per minute, and say yes only if all of this is true: nothing moved for the whole
 * window; it is a peak and not the edge of something slower or faster; it is 12 dB above the noise, which is the largest of the
 * means below it, above it and in the motion band; it is larger than the rounding of the input. Then it still has to last. */
static int find_line(rf_sense_t *s, i32 doubled)
{
    const u32 *p = s->b.half.power;
    rf_sense_report_t *r = &s->report;
    u32 k = LINE_FIRST;
    for (u32 i = LINE_FIRST + 1u; i <= LINE_LAST; ++i) if (p[i] > p[k]) k = i;

    /* The window spreads a line over two bins to each side. */
    const u32 below = mean_bins(p, k > 6u ? k - 6u : 1u, k - 2u), above = mean_bins(p, k + 3u, k + 7u);
    u32 noise = mean_bins(p, MOTION_BIN, RF_SENSE_WINDOW / 2u);
    if (below > noise) noise = below;
    if (above > noise) noise = above;
    if (!noise) noise = 1u;
    r->breath_snr_db_x10 = clamp(((log2_q12(p[k]) - log2_q12(noise)) * 7706) >> 20, 0, 600);

    /* Where the peak of a Hann window lies between two bins. */
    const i32 mid = (i32)root(p[k]), left = (i32)root(p[k - 1u]), right = (i32)root(p[k + 1u]);
    const i32 next = right > left ? right : left;
    const i32 off = mid + next ? clamp(256 * (2 * next - mid) / (mid + next), 0, 128) : 0;
    const u32 bpm = (((k << 8) + (u32)(right > left ? off : -off)) * 6000u + 32768u) >> 16;

    const u32 size = doubled > 0 ? p[k] >> (2 * doubled) : p[k];
    const int good = s->calm >= RF_SENSE_WINDOW && p[k] >= p[k - 1u] && p[k] >= p[k + 1u] && noise <= p[k] / 16u &&
                     size >= 2u * s->channels && bpm >= 85u && bpm <= 275u;
    s->line_for = !good ? 0u : magnitude((i32)bpm - (i32)s->last_bpm) <= 15 ? s->line_for + 1u : 1u;
    s->last_bpm = bpm;
    return s->line_for >= LINE_REPORTS;
}

static void make_report(rf_sense_t *s, int over)
{
    rf_sense_report_t *r = &s->report;
    const i32 doubled = prepare_window(s);
    if (s->pie) (void)ebm_fft_q15_pie(s->a.window, s->b.bins, RF_SENSE_WINDOW, 1);
    else (void)ebm_fft_q15_scalar(s->a.window, s->b.bins, RF_SENSE_WINDOW, 1);
    square_pairs(s->pie, s->b.bins, s->b.half.power, RF_SENSE_WINDOW / 2u);

    r->breath_valid = (u32)find_line(s, doubled);
    r->breath_bpm_x10 = r->breath_valid ? s->last_bpm : 0u;
    r->state = s->impact_hold ? RF_SENSE_IMPACT_SPIKE : s->hold || (over && !r->breath_valid) ? RF_SENSE_MOVING :
               r->breath_valid ? RF_SENSE_PRESENT_STILL : RF_SENSE_QUIET;

    r->calm_pct = s->calm * 100u / CALM_TICKS;
    r->variance = power_out(s, s->total_sum);
    r->motion = power_out(s, s->motion_sum);
    r->threshold = power_out(s, s->threshold);
    r->breath = power_out(s, band_power(s, doubled, LINE_FIRST, LINE_LAST));
    r->spectral = power_out(s, band_power(s, doubled, 1u, RF_SENSE_WINDOW / 2u));
    if (s->kind == RF_SENSE_CSI) r->level_x10 = (i32)(s->level * 10u >> 8);
    else if (s->kind == RF_SENSE_SCALAR) r->level_x10 = (s->mean[0] >> 4) * 10 >> 11;
    else {
        const i32 a = s->mean[0] >> 12, b = s->mean[1] >> 12;
        r->level_x10 = (i32)(root_q8((u32)(a * a) + (u32)(b * b)) * 10u >> 11);
    }

    const u32 cells = s->channels < RF_SENSE_CELLS ? s->channels : RF_SENSE_CELLS;
    for (u32 c = 0u; c < RF_SENSE_CELLS; ++c) {
        const u32 wide = c < cells ? ((c + 1u) * s->channels + cells - 1u) / cells - (c * s->channels + cells - 1u) / cells : 1u;
        const u32 bins = mean_bins(s->b.half.power, rf_sense_band_edge[c], rf_sense_band_edge[c + 1u]);
        r->sub[c] = (u8)clamp((log2_q12(s->cell[c] / (wide * RF_SENSE_TRACE)) * 771 + (1 << 19)) >> 20, 0, 99);
        r->band[c] = (u8)clamp(((log2_q12(bins) - 8192 * doubled) * 771 + (1 << 19)) >> 20, 0, 99);
        s->cell[c] = 0u;
    }
    for (u32 i = 0u; i < RF_SENSE_TRACE; ++i) r->trace[i] = s->history[RF_SENSE_WINDOW - RF_SENSE_TRACE + i];
    r->t_ms = (s->ticks + s->skipped) * (TICK_US / 1000u);
    r->seq = s->reports++;
}

/* ---------- Ten times per second ---------- */

/* Weights for the movement that the channels share. Subcarriers move in opposite directions when somebody breathes, so a plain sum
 * would cancel. The products with the last result, averaged, point to the first principal component. */
static void follow_common(rf_sense_t *s, const i16 *moved, i32 result, i32 n)
{
    i16 *small = s->a.tick.fast;
    i32 most = 0;
    for (u32 k = 0u; k < s->channels; ++k) {
        s->common[k] += (moved[k] * result / 2 - s->common[k]) / n;
        if (magnitude(s->common[k]) > most) most = magnitude(s->common[k]);
    }
    if (!most) return;
    u32 down = 0u, up = 0u;
    while (most >> down >= 32768) ++down;
    while (most << up < 16384) ++up;
    for (u32 k = 0u; k < s->channels; ++k) small[k] = (i16)((s->common[k] >> down) * (1 << up));
    const i32 length = (i32)root((u32)(dot(s->pie, small, small, s->channels) >> 6)); /* an eighth of it, 2048 or more */
    for (u32 k = 0u; k < s->channels; ++k) s->weight[k] = (i16)sat16(small[k] * 4096 / length);
}

/* A burst is a jump far above both the noise and the activity of the last seconds, and 0.8 to 1.8 s later all is as calm as before
 * it. jump is for one tick, but the threshold for the sum of 16, so this asks for 16 times the motion threshold, or 4 times. */
static void watch_bursts(rf_sense_t *s, u32 jump, int known)
{
    if (jump > 1u << 26) jump = 1u << 26;
    if (s->impact_hold) --s->impact_hold;
    if (s->burst_age) {
        ++s->burst_age;
        if (s->burst_age <= 5u && jump > s->burst_peak) s->burst_peak = jump;
        if (s->burst_age > 8u) s->burst_after += jump / 10u;
        if (s->burst_age == 18u) {
            s->burst_age = 0u;
            if (s->burst_after < s->burst_before + s->burst_peak / 16u) { ++s->report.impacts; s->impact_hold = IMPACT_TICKS; }
        }
    } else if (known && jump > (s->channels < MANY ? s->threshold : s->threshold / 4u) && jump / 6u > s->activity >> 4) {
        s->burst_age = 1u;
        s->burst_peak = jump;
        s->burst_before = s->activity >> 4;
        s->burst_after = 0u;
        s->hold = HOLD_TICKS; /* it can be too short for the motion measure, but something moved */
    }
    const i32 more = (i32)(jump << 4) - (i32)s->activity;
    s->activity = (u32)((i32)s->activity + (more > 0 ? more / 8 : more / 64));
}

static int tick(rf_sense_t *s)
{
    i16 *moved = s->a.tick.moved, *fast = s->a.tick.fast, *jump = s->a.tick.jump;
    const u32 cells = s->channels < RF_SENSE_CELLS ? s->channels : RF_SENSE_CELLS;
    /* Calm begins with a fresh mean, so what moved before leaves no offset behind. */
    const i32 n = s->hold ? MEAN_MIN : s->calm < 2u ? 1 : clamp((i32)s->calm, MEAN_MIN, MEAN_MAX);

    for (u32 k = 0u; k < s->channels; ++k) {
        const i32 v = s->sum[k], in = (HP_B0 * v) >> 4;
        i32 *z = s->filter[k];
        s->mean[k] += (v * 4096 - s->mean[k]) / n;
        moved[k] = (i16)sat16(v - ((s->mean[k] + 2048) >> 12));
        if (s->fresh) { z[0] = -in; z[1] = in; s->before[k] = 0; } /* as if v had been there for ever */
        const i32 out = in + z[0];
        z[0] = z[1] - 2 * in + scale12(HP_A1, out);
        z[1] = in - scale12(HP_A2, out);
        fast[k] = (i16)sat16((out + 128) >> 8);
        jump[k] = (i16)sat16(fast[k] - s->before[k]);
        s->before[k] = fast[k];
        const u32 square = (u32)(moved[k] * moved[k]);
        s->cell[k * cells / s->channels] += square < 1u << 26 ? square : 1u << 26;
    }
    s->fresh = 0u;

    const u32 slot = s->ticks++ % RF_SENSE_AVERAGE, total = mean_square(s, moved), motion = mean_square(s, fast);
    s->total_sum += total - s->total_ring[slot];
    s->total_ring[slot] = total;
    s->motion_sum += motion - s->motion_ring[slot];
    s->motion_ring[slot] = motion;

    /* The noise floor falls within seconds and rises within a minute. While something moves it only doubles in 9 minutes. */
    const int known = s->ticks > LEARN_TICKS, over = known && s->motion_sum > s->threshold;
    if (!known) s->floor = (u64)s->motion_sum << 8;
    else if (over) { if (!(s->ticks & 63u)) s->floor += s->floor >> 7; }
    else {
        const i64 more = (i64)((u64)s->motion_sum << 8) - (i64)s->floor;
        s->floor = (u64)((i64)s->floor + (more > 0 ? more >> 9 : more >> 5));
    }
    /* The noise of one channel varies much more than the average over many: 9 dB above the floor, or 6 dB. */
    const u64 limit = s->channels < MANY ? s->floor >> 5 : s->floor >> 6;
    const u32 least = s->kind == RF_SENSE_CSI ? 6720u : 1024u; /* 0.5 % of the amplitude, or one sensor step */
    s->threshold = limit >> 32 ? 0xffffffffu : limit > least ? (u32)limit : least;
    watch_bursts(s, mean_square(s, jump), known);

    /* Fast breathing also leaks through the high-pass, but then most of the movement is below 0.5 Hz. */
    if (over && s->motion_sum > s->total_sum / 2u) s->hold = HOLD_TICKS;
    else if (s->hold) --s->hold;
    if (s->hold) s->calm = 0u;
    else if (s->calm < CALM_TICKS) ++s->calm;

    const i32 result = sat16((i32)((dot(s->pie, s->weight, moved, s->channels) + 16384) >> 15));
    for (u32 i = 1u; i < RF_SENSE_WINDOW; ++i) s->history[i - 1u] = s->history[i];
    s->history[RF_SENSE_WINDOW - 1u] = (i16)result;
    if (!s->hold) follow_common(s, moved, result, n);

    if (s->ticks % RF_SENSE_TRACE) return 0;
    make_report(s, over);
    return 1;
}

/* ---------- Input ---------- */

int rf_sense_init(rf_sense_t *s, u32 kind, u32 n_sub, u32 rate_hz)
{
    const u32 channels = kind == RF_SENSE_CSI ? n_sub : kind == RF_SENSE_IQ ? 2u : 1u;
    if (!s || kind > RF_SENSE_SCALAR || !channels || channels > RF_SENSE_MAX_SUB || rate_hz < RF_SENSE_TICK_HZ || rate_hz > 1000u) return 0;
    for (u32 i = 0u; i < sizeof *s; ++i) ((u8 *)s)[i] = 0u;
    s->kind = kind;
    s->channels = channels;
    s->pie = 1u;
    s->period_us = 1000000u / rate_hz;
    s->fresh = 1u;
    /* Mixed signs: the channels of a CSI frame are divided by their mean, so with equal weights the result would stay 0. */
    const i32 weight = (i32)(32767u * 256u / root_q8(channels));
    for (u32 k = 0u; k < channels; ++k) s->weight[k] = (i16)((k * 0x9e3779b9u) >> 31 ? -weight : weight);
    ebm_fft_pie_enable();
    return 1;
}

/* Let time pass, and work on the frames so far once a tick is complete. */
static int advance(rf_sense_t *s, u32 dt_us, u32 frame)
{
    if (!dt_us) dt_us = s->period_us;
    s->phase_us = dt_us > 0xffffffffu - s->phase_us ? 0xffffffffu : s->phase_us + dt_us;
    s->frames += frame;
    if (s->phase_us < TICK_US || !s->frames) return 0;
    u32 n = s->phase_us / TICK_US;
    int made = 0;
    s->phase_us -= n * TICK_US;
    if (n > GAP_TICKS) { /* a rate must not come from repeated values */
        s->skipped += n - 1u;
        s->calm = s->hold = s->burst_age = 0u;
        s->fresh = n = 1u;
    }
    for (u32 k = 0u; k < s->channels; ++k) s->sum[k] /= (i32)s->frames;
    while (n--) made |= tick(s); /* a frame that came late stands for the ticks before it too */
    for (u32 k = 0u; k < s->channels; ++k) s->sum[k] = 0;
    s->frames = 0u;
    return made;
}

static int push_values(rf_sense_t *s, i32 first, i32 second, u32 dt_us)
{
    if (s->frames >= 1000u) return advance(s, dt_us, 0u);
    s->sum[0] += sat16(first);
    s->sum[1] += sat16(second);
    return advance(s, dt_us, 1u);
}

int rf_sense_push_iq(rf_sense_t *s, i32 i, i32 q, u32 dt_us)
{
    return s->kind == RF_SENSE_IQ && push_values(s, i, q, dt_us);
}

int rf_sense_push_scalar(rf_sense_t *s, i32 value, u32 dt_us)
{
    return s->kind == RF_SENSE_SCALAR && push_values(s, value, 0, dt_us);
}

/* The pairs are in a.frame.iq. */
static int push_pairs(rf_sense_t *s, u32 dt_us)
{
    u32 *size = s->a.frame.power, sum = 0u, most = 0u, down = 0u;
    square_pairs(s->pie, s->a.frame.iq, size, s->channels);
    for (u32 k = 0u; k < s->channels; ++k) {
        size[k] = root_q8(size[k]);
        sum += size[k];
        if (size[k] > most) most = size[k];
    }
    if (!sum || s->frames >= 1000u) return advance(s, dt_us, 0u); /* an empty frame tells nothing */
    const u32 level = sum / s->channels;
    s->level = s->level ? s->level - s->level / 8u + level / 8u : level;
    while (most >> down >= 1u << 19) ++down;
    const u32 mean = level >> down;
    for (u32 k = 0u; k < s->channels; ++k) {
        if (s->channels < MANY) s->sum[k] += scale12(2839, log2_q12(size[k])); /* the natural logarithm: relative changes too */
        else s->sum[k] += sat16((i32)((size[k] >> down) * 4096u / mean));
    }
    return advance(s, dt_us, 1u);
}

int rf_sense_push_csi_i8(rf_sense_t *s, const i8 *iq, u32 dt_us)
{
    if (s->kind != RF_SENSE_CSI || !iq) return 0;
    for (u32 i = 0u; i < 2u * s->channels; ++i) s->a.frame.iq[i] = iq[i];
    return push_pairs(s, dt_us);
}

int rf_sense_push_csi_i16(rf_sense_t *s, const i16 *iq, u32 dt_us)
{
    if (s->kind != RF_SENSE_CSI || !iq) return 0;
    for (u32 i = 0u; i < 2u * s->channels; ++i) s->a.frame.iq[i] = iq[i];
    return push_pairs(s, dt_us);
}

u32 rf_sense_envelope(const i16 *iq, u32 n_pairs)
{
    if (!iq || !n_pairs || n_pairs > 65535u) return 0u;
    ebm_pie_dsp_enable(); /* this can run before the first rf_sense_init() */
    const u64 sum = (u64)dot(1u, iq, iq, 2u * n_pairs);
    /* Long division in two steps of 32 bits. */
    const u32 high = (u32)(sum >> 16), low = (high % n_pairs) << 16 | (u32)(sum & 0xffffu);
    return root_q8((high / n_pairs << 16) + low / n_pairs) >> 5;
}

/* ---------- One line of text per report ---------- */

static char *put_text(char *at, const char *text)
{
    while (*text) *at++ = *text++;
    return at;
}

static char *put_unsigned(char *at, u32 v)
{
    char digit[10];
    u32 n = 0u;
    do { digit[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) *at++ = digit[--n];
    return at;
}

static char *put_signed(char *at, i32 v)
{
    if (v < 0) *at++ = '-';
    return put_unsigned(at, v < 0 ? 0u - (u32)v : (u32)v);
}

const char *rf_sense_state_name(u32 state)
{
    static const char name[4][16] = { "QUIET", "PRESENT_STILL", "MOVING", "IMPACT_SPIKE" };
    return state <= RF_SENSE_IMPACT_SPIKE ? name[state] : "UNKNOWN";
}

u32 rf_sense_line(const rf_sense_t *s, const char *source, char *out)
{
    static const char kind[3][8] = { "csi", "iq", "scalar" };
    const rf_sense_report_t *r = &s->report;
    char *at = put_text(out, "SENSE1 {\"v\":1,\"src\":\"");
    for (u32 i = 0u; i < 15u && source[i]; ++i) *at++ = source[i];
    at = put_text(put_text(at, "\",\"kind\":\""), kind[s->kind]);
    at = put_unsigned(put_text(at, "\",\"n\":"), s->channels);
    at = put_unsigned(put_text(at, ",\"seq\":"), r->seq);
    at = put_unsigned(put_text(at, ",\"t_ms\":"), r->t_ms);
    at = put_text(put_text(at, ",\"state\":\""), rf_sense_state_name(r->state));
    at = put_unsigned(put_text(at, "\",\"calm_pct\":"), r->calm_pct);
    at = put_unsigned(put_text(at, ",\"breath_valid\":"), r->breath_valid);
    at = put_unsigned(put_text(at, ",\"breath_bpm_x10\":"), r->breath_bpm_x10);
    at = put_signed(put_text(at, ",\"snr_db_x10\":"), r->breath_snr_db_x10);
    at = put_unsigned(put_text(at, ",\"impacts\":"), r->impacts);
    at = put_signed(put_text(at, ",\"level_x10\":"), r->level_x10);
    at = put_unsigned(put_text(at, ",\"var\":"), r->variance);
    at = put_unsigned(put_text(at, ",\"motion\":"), r->motion);
    at = put_unsigned(put_text(at, ",\"limit\":"), r->threshold);
    at = put_unsigned(put_text(at, ",\"breath\":"), r->breath);
    at = put_unsigned(put_text(at, ",\"power\":"), r->spectral);
    at = put_text(at, ",\"trace\":[");
    for (u32 i = 0u; i < RF_SENSE_TRACE; ++i) { if (i) *at++ = ','; at = put_signed(at, r->trace[i]); }
    at = put_text(at, "],\"sub\":[");
    for (u32 i = 0u; i < RF_SENSE_CELLS && i < s->channels; ++i) { if (i) *at++ = ','; at = put_unsigned(at, r->sub[i]); }
    at = put_text(at, "],\"band\":[");
    for (u32 i = 0u; i < RF_SENSE_CELLS; ++i) { if (i) *at++ = ','; at = put_unsigned(at, r->band[i]); }
    at = put_text(at, "]}\n");
    *at = '\0';
    return (u32)(at - out);
}

/* ---------- Computed room and self-check ---------- */

static u32 next_random(u32 *seed)
{
    u32 x = *seed;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *seed = x;
}

/* 32767 * cos. 2^32 is one turn. */
static i32 cosine(u32 turn)
{
    u32 k = turn >> 22;
    if (k > 512u) k = 1024u - k;
    return k <= 256u ? g_ebm_qcos_257[k] : -g_ebm_qcos_257[512u - k];
}

void rf_sense_room_init(rf_sense_room_t *r, u32 seed, u32 rate_hz, u32 bpm_x10)
{
    for (u32 i = 0u; i < sizeof *r; ++i) ((u8 *)r)[i] = 0u;
    r->seed = seed * 0x9e3779b9u | 1u;
    r->rate_hz = rate_hz;
    r->bpm_x10 = bpm_x10;
}

void rf_sense_room_frame(rf_sense_room_t *r, u32 scene, i8 *iq, u32 n_sub)
{
    /* Paths: size in 1/256 of an int8 step, phase, and phase from one subcarrier to the next. The steps belong to detours of 0,
     * 30, 80 and 150 ns at 312.5 kHz. The way by the person takes 50 ns longer than the direct one. */
    static const struct path { i32 size; u32 turn, step; } fixed[4] = { { 30 * 256, 0x00000000u, 0u },
        { 14 * 256, 0x51eb851eu, 40265318u }, { 9 * 256, 0xb3333333u, 107374182u }, { 6 * 256, 0x23d70a3du, 201326592u } };
    struct path body, limb;
    if (scene != r->scene) { r->scene = scene; r->scene_frame = 0u; }
    const u32 one_per_s = 0xffffffffu / r->rate_hz; /* phase per frame of something that turns once per second */
    const int burst = scene == RF_SENSE_IMPACT_SPIKE && r->scene_frame * 10u < r->rate_hz * 3u;
    const i32 target = (scene == RF_SENSE_QUIET ? 0 : burst ? 12 : scene == RF_SENSE_IMPACT_SPIKE ? 2 : 5) * 256;
    r->size = burst ? target : r->size + (target - r->size) / (i32)(1u + r->rate_hz / 5u);
    u32 sway = 0u;
    if (scene == RF_SENSE_MOVING) { /* 1.8 wavelengths per second, and a limb that is faster */
        r->path_turn += one_per_s / 10u * 18u;
        r->limb_turn += one_per_s / 10u * 31u;
    } else if (burst) {
        r->path_turn += one_per_s * 9u;
    } else if (scene == RF_SENSE_PRESENT_STILL) { /* the chest moves the path by 0.4 rad. Not a pure sine: some second harmonic */
        r->breath_turn += one_per_s / 600u * r->bpm_x10;
        sway = (u32)((cosine(r->breath_turn) * 6 + cosine(2u * r->breath_turn)) * 1192);
    }
    body.size = r->size;
    body.turn = 0x70000000u + r->path_turn + sway;
    body.step = 67108864u;
    limb.size = scene == RF_SENSE_MOVING ? r->size * 3 / 5 : 0;
    limb.turn = r->limb_turn;
    limb.step = 87241523u;

    /* The gain wanders by 6 % from packet to packet and has a step of 2 dB every 8 s. */
    i32 gain = 4096 + (i32)(next_random(&r->seed) >> 23) - 256;
    if (r->frame / (8u * r->rate_hz) & 1u) gain = gain * 4 / 5;
    for (u32 k = 0u; k < n_sub; ++k) {
        i32 part[2] = { 0, 0 };
        for (u32 p = 0u; p < 6u; ++p) {
            const struct path *way = p < 4u ? &fixed[p] : p == 4u ? &body : &limb;
            const u32 turn = way->turn + k * way->step;
            part[0] += way->size * cosine(turn);
            part[1] += way->size * cosine(turn - 0x40000000u);
        }
        for (u32 i = 0u; i < 2u; ++i) { /* four random bytes make noise that is nearly Gaussian, with an effective value of one step */
            const u32 x = next_random(&r->seed);
            const i32 noise = (((i32)((x & 255u) + (x >> 8 & 255u) + (x >> 16 & 255u) + (x >> 24)) - 510) * 443) >> 8;
            iq[2u * k + i] = (i8)clamp(((part[i] >> 15) * gain / 4096 + noise + 128) >> 8, -127, 127);
        }
    }
    ++r->frame;
    ++r->scene_frame;
}

int rf_sense_check(rf_sense_t *s, u32 pie, u32 (*now)(void), void (*emit)(const char *line), rf_sense_check_t *result)
{
    enum { RATE = 20, CONTROL = 4 };
    static const u8 seconds[RF_SENSE_CHECK_SCENES] = { 46, 46, 26, 12, 60 };
    char line[RF_SENSE_LINE_MAX];
    i8 iq[2u * RF_SENSE_MAX_SUB];
    rf_sense_room_t room;
    u32 cycles_sum = 0u, frames = 0u;
    result->passed = result->false_breaths = result->report_cycles = 0u;
    result->hash = 0x811c9dc5u; /* FNV-1a */
    for (u32 scene = 0u; scene < RF_SENSE_CHECK_SCENES; ++scene) {
        u32 breaths = 0u, others = 0u, seen = 0u, flip = 12345u;
        (void)rf_sense_init(s, scene == CONTROL ? RF_SENSE_SCALAR : RF_SENSE_CSI, RF_SENSE_MAX_SUB, RATE);
        s->pie = pie;
        rf_sense_room_init(&room, scene + 1u, RATE, 150u);
        for (u32 f = 0u; f < seconds[scene] * (u32)RATE; ++f) {
            int made;
            if (scene == CONTROL) made = rf_sense_push_scalar(s, (2048 + (i32)(next_random(&flip) >> 31)) * RF_SENSE_STEP, 0u);
            else {
                rf_sense_room_frame(&room, f < 6u * RATE ? RF_SENSE_QUIET : scene, iq, RF_SENSE_MAX_SUB);
                const u32 start = now ? now() : 0u;
                made = rf_sense_push_csi_i8(s, iq, 0u);
                const u32 took = now ? now() - start : 0u;
                cycles_sum += took;
                ++frames;
                if (took > result->report_cycles) result->report_cycles = took;
            }
            if (!made) continue;
            breaths += s->report.breath_valid;
            if (s->report.state == scene) seen = 1u;
            if (s->report.state != RF_SENSE_QUIET) ++others;
            const u32 length = rf_sense_line(s, "selfcheck", line);
            for (u32 i = 0u; i < length; ++i) result->hash = (result->hash ^ (u8)line[i]) * 16777619u;
        }
        const rf_sense_report_t *r = &s->report;
        int ok;
        if (scene == RF_SENSE_PRESENT_STILL) ok = r->state == scene && r->breath_valid && r->breath_bpm_x10 >= 140u && r->breath_bpm_x10 <= 160u;
        else if (scene == RF_SENSE_MOVING) ok = r->state == scene && !breaths;
        else if (scene == RF_SENSE_IMPACT_SPIKE) ok = seen && r->impacts == 1u && !breaths;
        else ok = !others && !breaths && !r->impacts;
        if (scene != RF_SENSE_PRESENT_STILL) result->false_breaths += breaths;
        result->passed |= (u32)ok << scene;
        if (emit) emit(line);
    }
    result->frame_cycles = cycles_sum / frames;
    return result->passed == (1u << RF_SENSE_CHECK_SCENES) - 1u && !result->false_breaths && result->hash == RF_SENSE_CHECK_HASH;
}
