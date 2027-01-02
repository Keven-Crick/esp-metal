/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. The ESP32-C5 behind ebm_radio.h. Receive-only. A thin layer over c5/rf_rx.c, which knows the registers, and the streams of apps/live_sdr_c5_main.c as calls.
 *
 * No register is known that gives single values of this chip's converter. But its hardware adds them up, and the sums can be read while they grow. So a sample is the
 * difference between two looks, and nothing is lost in between. In return the CPU has to look at the right time, always: every microsecond with 250 kS/s, and the filters
 * take half of the time in between. So nobody can look while a program does something else. Each call of ebm_radio_stream_read() is a block of its own, as long as the memory.
 * Between two of them samples are missing, and the driver says exactly how many. That is also why there are no bursts.
 *
 *   250 kS/s    8 bits. Looks at four times the rate, then two filters
 *   480 kS/s    4 bits. Looks at twice the rate, then one filter
 *   1.92 MS/s   1 bit, no filter. Enough for weak signals. Strong ones drown the others
 *
 * A stream to a PC without an end needs USB between the looks as well: apps/live_sdr_c5_main.c does that. What each rate delivers, and how it was measured: docs/C5_RADIO.md. */
#include "radio_internal.h"
#include "rf_rx.h"

#define WINDOW  32767u /* the longest hardware window: this + 1 values of the converter, 98,304 cycles */
#define SPAN    96000u /* cycles from one start of it to the next */
#define BEHIND  15u    /* cycles from the first to the second read of a look */
#define GAP     39u    /* cycles from there to the start of the next window. Measured: 39 +- 2 */
#define TOO_LATE 60    /* cycles. A look may come so much after its time. After that, the block ends in front of it */
#define FILL    24     /* groups of looks before a block, until the filters are full */

#define FAST    __attribute__((optimize("O2", "no-move-loop-invariants"), noinline, section(".text.loops")))
#define RARE(c) __builtin_expect(!!(c), 0)

#if defined(EBM_HOST)
u64 radio_host_cycles(void);
#define now cycles
static u64 now_64(void) { return radio_host_cycles(); }
#else
RADIO_INLINE u32 now(void)
{
    u32 t;
    __asm__ volatile("csrr %0, mcycle" : "=r"(t));
    return t;
}

static u64 now_64(void)
{
    u32 high, low, again;
    do __asm__ volatile("csrr %0, mcycleh\n csrr %1, mcycle\n csrr %2, mcycleh" : "=r"(high), "=r"(low), "=r"(again)); while (high != again);
    return (u64)high << 32 | low;
}
#endif

#define LOOK_I()           ((i32)RD(C5_MODEM_FE_BASE + 0x464u))
#define LOOK_Q()           ((i32)RD(C5_MODEM_FE_BASE + 0x468u))
#define START(words)       do { WR(C5_MODEM_FE_BASE + 0x450u, (words)[0]); WR(C5_MODEM_FE_BASE + 0x450u, (words)[1]); } while (0)

/* The product says nothing here. Below 3.5 GHz the signal arrives mirrored. A stream is always the right way round. */
static const ebm_radio_band_t bands[] = {
    { 2096000000u, 2826000000u, 0, EBM_RADIO_FUNDAMENTAL, 4u, 0u },
    { 4730000000ull, 6364000000ull, 0, EBM_RADIO_FUNDAMENTAL, 3u, 0u },
};

int ebm_radio_caps(ebm_radio_caps_t *out)
{
    static const ebm_radio_format_t streams[] = { { 250000u, 8u }, { 480000u, 4u }, { 1920000u, 1u } };
    if (!out) return EBM_RADIO_RANGE;
    out->chip = "ESP32-C5";
    out->rx_only = 1u;
    out->modes = 0u;
    out->tick_hz = CPU_MHZ * 1000000u;
    out->gain_max = 49u;
    out->band = bands;
    out->bands = sizeof bands / sizeof *bands;
    out->stream = streams;
    out->streams = sizeof streams / sizeof *streams;
    out->burst = 0;
    out->bursts = 0u;
    return EBM_RADIO_OK;
}

/* ---- Transmitter and temperature ---- */

/* 1 its power, 2 its clock, 3 something has touched it once */
static u32 tx_failed(void)
{
    return ((c5_tx_power() & C5_TX_POWER) != 0u) | (u32)((c5_tx_clock() & C5_TX_CLOCK) != 0u) << 1 | (u32)(c5_rf_tx_touched_count() != 0u) << 2;
}

static int dead(ebm_radio_t *r, int why)
{
    c5_rf_rx_deinit();
    c5_tsens_power(0);
    r->state = RADIO_DEAD;
    return why;
}

static int tx_judge(ebm_radio_t *r, u32 bad)
{
    ++r->tx_checks;
    if (!bad) return EBM_RADIO_OK;
    ++r->tx_failures;
    r->tx_failed |= bad;
    c5_rf_tx_touched();
    return dead(r, EBM_RADIO_INTERLOCK);
}
static int tx_check(ebm_radio_t *r) { return tx_judge(r, tx_failed()); }

int ebm_radio_tx_interlock_ok(const ebm_radio_t *r)
{
    return r && !r->tx_failures && (r->state == RADIO_OPEN || r->state == RADIO_TUNED || r->state == RADIO_STREAMING) && !tx_failed();
}

/* The sensor stays on while the radio is open. Then this is a single read. */
static int is_hot(const ebm_radio_t *r, u32 raw) { return c5_tsens_cal_c_x100(raw) >= 100 * (r->temp_limit_c ? r->temp_limit_c : 65); }
static int too_hot(ebm_radio_t *r)
{
    r->temp_raw = c5_tsens_now();
    return is_hot(r, r->temp_raw);
}

/* ---- Open, tune, close ---- */

int ebm_radio_open(ebm_radio_t *r)
{
    if (!r || (r->state != RADIO_CLOSED && r->state != RADIO_DEAD)) return EBM_RADIO_BUSY;
    if (r->board != EBM_RADIO_BOARD_UNKNOWN || r->antenna) return EBM_RADIO_UNSUPPORTED;
    r->tx_checks = r->tx_failures = r->tx_failed = 0u;
    r->pll_word = 0u;
    r->priv[0] = ~0u; /* path and gain of the last tuning */
    (void)c5_tsens_read_raw(); /* sets the sensor up */
    c5_tsens_power(1);
    delay_us(2000u);
    r->opened = now_64();
    if (too_hot(r)) return dead(r, EBM_RADIO_HOT);
    if (!c5_rf_rx_init()) return dead(r, c5_rx_tx_is_clean() ? EBM_RADIO_BUS : EBM_RADIO_INTERLOCK);
    r->state = RADIO_OPEN;
    return tx_check(r);
}

/* The PLL has two ways out: a third of it, and three quarters of it. Steps of 122 and 275 Hz, because the lowest bit of the tuning word does nothing. */
static u32 high_path(u64 hz) { return hz > 3500000000ull; }

static void set_gain(ebm_radio_t *r, u32 lo_mhz, u32 path)
{
    const u32 step = (r->gain ? r->gain : 49u) / 7u, amplifiers = (1u << step) - 1u;
    c5_rx_set_lna_vga((u8)path, lo_mhz, 1, path ? 487u : 63u, amplifiers);
    delay_us(200u);
    c5_rx_null_offset(r->priv[0] != (path << 8 | step), r->dc_left); /* in 1/256 of a step */
    r->priv[0] = path << 8 | step;
}

int ebm_radio_tune(ebm_radio_t *r, u64 freq_hz, ebm_radio_tune_info_t *info)
{
    const ebm_radio_band_t *band = 0;
    c5_rfpll_point_t p;
    if (!r || (r->state != RADIO_OPEN && r->state != RADIO_TUNED)) return EBM_RADIO_BUSY;
    if (r->lo_offset_hz > 40000000 || r->lo_offset_hz < -40000000 || r->product || freq_hz > 7000000000ull) return EBM_RADIO_RANGE;
    const u64 lo = freq_hz + (u64)(i64)r->lo_offset_hz;
    for (u32 k = 0u; k < sizeof bands / sizeof *bands; ++k) if (freq_hz >= bands[k].lo_hz && freq_hz < bands[k].hi_hz && lo >= bands[k].lo_hz && lo < bands[k].hi_hz) band = &bands[k];
    if (!band) return EBM_RADIO_RANGE;
    int result = tx_check(r);
    if (result != EBM_RADIO_OK) return result;
    if (too_hot(r)) return dead(r, EBM_RADIO_HOT);

    const u32 path = high_path(lo), unit = path ? 140625u : 15625u;
    const u32 word = 2u * ebm_udiv64_32(lo * (path ? 512u : 128u) + unit / 2u, unit);
    const u64 real = path ? (u64)word * 140625u >> 10 : (u64)word * 15625u >> 8;
    const u32 lo_mhz = ebm_udiv64_32(real, 1000000u);
    c5_rfpll_tune_rx_khz(lo_mhz, 0, (u8)path, -1, 3u, -1, word - (1u << 24), &p);
    set_gain(r, lo_mhz, path);
    result = tx_check(r);
    if (result != EBM_RADIO_OK) return result;
    r->pll_word = word;
    r->if_hz = (i32)((i64)freq_hz - (i64)real);
    r->flags = band->flags | EBM_RADIO_TX_OFF;
    r->priv[1] = lo_mhz;
    r->priv[2] = path;
    r->state = RADIO_TUNED;
    if (info) {
        info->rf_hz = freq_hz;
        info->lo_hz = real;
        info->pll_hz = (u64)p.vco_mhz_x10 * 100000u;
        info->main_hz = 0u;
        info->if_hz = r->if_hz;
        info->word = word;
        info->product = 0;
        info->flags = r->flags;
        info->locked = p.cal_ok;
        info->code = info->code_low = info->code_high = p.reg11_cap;
        info->code_expected = 0u;
        info->tier = band->tier;
        info->tier_elsewhere = band->tier_elsewhere;
        info->tx_checks = r->tx_checks;
        info->tx_failures = r->tx_failures;
        info->temp_c_x100 = c5_tsens_cal_c_x100(r->temp_raw);
        info->dc_i_x16 = r->dc_left[0] / 16;
        info->dc_q_x16 = r->dc_left[1] / 16;
    }
    return p.cal_ok ? EBM_RADIO_OK : EBM_RADIO_NO_LOCK;
}

int ebm_radio_set_gain(ebm_radio_t *r, u32 index)
{
    if (!r || (r->state != RADIO_OPEN && r->state != RADIO_TUNED)) return EBM_RADIO_BUSY;
    if (index > 49u) return EBM_RADIO_RANGE;
    r->gain = index;
    if (r->state == RADIO_TUNED) set_gain(r, r->priv[1], r->priv[2]);
    return EBM_RADIO_OK;
}

/* The XIAO ESP32-C5 has one socket and no switch. */
int ebm_radio_set_antenna(ebm_radio_t *r, u32 ant) { (void)ant; return r ? EBM_RADIO_UNSUPPORTED : EBM_RADIO_BUSY; }

int ebm_radio_burst(ebm_radio_t *r, const ebm_radio_burst_t *what, ebm_radio_block_t *info)
{
    (void)what;
    (void)info;
    return r ? EBM_RADIO_UNSUPPORTED : EBM_RADIO_BUSY;
}

int ebm_radio_close(ebm_radio_t *r)
{
    if (!r) return EBM_RADIO_BUSY;
    if (r->state != RADIO_CLOSED && r->state != RADIO_DEAD) (void)tx_check(r);
    (void)dead(r, 0);
    r->state = RADIO_CLOSED;
    return r->tx_failures ? EBM_RADIO_INTERLOCK : EBM_RADIO_OK;
}

/* ---- Streams ----
 * Everything has to fit between two looks, and that is 125 to 250 cycles. Measured on this chip: 30 cycles for a look, and up to 90 to read the power register. */

static struct {
    u32 rate_hz, bits, period, looks, groups; /* period: cycles between two looks. looks: for a group, which makes one sample, or 4 with 1 bit. groups: in a hardware window */
    u32 shift, down, flip, clipped, hot;      /* hot: the first value of the sensor that is too much */
    u32 words[2];                             /* what starts a hardware window */
    i32 round_i, round_q, wide_i, wide_q, dc_i, dc_q;
    u32 begin;                                /* when the first window has to start */
    u32 turn, failed;                         /* of glance(). failed: bits of the transmitter's power or clock that were not 0, and 1 if it was too hot */
    u64 next;                                 /* end of the last block that the program got. 0: none yet */
    i32 lines[256];
} s;

/* What a loop needs all the time, in registers. left: groups that the hardware window still has. late: the look with the least time to spare, so negative if all is well */
typedef struct { u32 due, left; i32 i, q, last_i, last_q, late; } loop_t;

RADIO_INLINE void wait_until_due(loop_t *l, u32 period)
{
    l->due += period;
    i32 t = (i32)(now() - l->due);
    if (RARE(t > l->late)) l->late = t;
    while (t < 0) t = (i32)(now() - l->due);
}

/* The two sums can't be read at once. So with filters behind it, every other look reads them the other way round, and then their difference in time cancels out. */
RADIO_INLINE void look_iq(loop_t *l, u32 period) { wait_until_due(l, period); l->i = LOOK_I(); l->q = LOOK_Q(); }
RADIO_INLINE void look_qi(loop_t *l, u32 period) { wait_until_due(l, period); l->q = LOOK_Q(); l->i = LOOK_I(); }

RADIO_INLINE void difference(loop_t *l, i32 *x, i32 *y)
{
    *x = l->i - l->last_i;
    *y = l->q - l->last_q;
    l->last_i = l->i;
    l->last_q = l->q;
}

/* Right after a look. The first sample from the new window is GAP cycles short. */
RADIO_INLINE void new_window(loop_t *l, u32 groups, i32 *x, i32 *y)
{
    START(s.words);
    difference(l, x, y);
    l->last_i = l->last_q = 0;
    l->left = groups;
}

/* Last of all before the loop, because the first look comes right away. */
RADIO_INLINE loop_t begin(u32 groups)
{
    const loop_t l = { s.begin, groups, 0, 0, 0, 0, -0x7FFFFFFF };
    while ((i32)(now() - l.due) < 0) {}
    START(s.words);
    return l;
}

/* About once per millisecond: is the power of the transmitter off? Every other time instead: is its clock off, or is the chip cool enough? Returns whether to stop. Reading the
 * power register takes up to 90 cycles, so that has to do without a call. */
static FAST u32 glance(void) { return s.failed |= s.turn++ % 2u ? c5_tx_clock() & C5_TX_CLOCK : (u32)(c5_tsens_now() >= s.hot); }
#define GLANCE(other) RARE((other) ? glance() : (s.failed |= c5_tx_power() & C5_TX_POWER))
#define SERVE() do { if (r->service) r->service(r->context); } while (0)

/* Half-band filters halve the rate. Samples at odd places meet the coefficients, in 1/32768 and the outermost first. Of those at even places only the middle one counts, by
 * 1/2. This one has 7 places. part: what the next outputs already have. */
RADIO_INLINE i32 first_filter(i32 part[5], i32 even, i32 odd)
{
    const i32 p = 318 * odd, q = -1905 * odd, t = 9784 * odd, out = (part[0] + p + 16384) >> 15;
    part[0] = part[1] + q;
    part[1] = part[2] + t + 16384 * even;
    part[2] = part[3] + t;
    part[3] = part[4] + q;
    part[4] = p;
    return out;
}

/* 39 places. The result counts in 1/32768. Each line has 32 samples, stored twice so that every window lies in one piece. The even ones follow 64 places behind the odd
 * ones. back: how many places the newest odd sample is behind this one. */
enum { ODD_I = 0, EVEN_I = 64, ODD_Q = 128, EVEN_Q = 192 };
RADIO_INLINE i32 second_filter(const i32 *line, u32 back)
{
    static const i32 half[10] = { -21, 53, -116, 222, -389, 648, -1055, 1753, -3268, 10359 };
    const i32 *o = line + 32u - back, *z = o - 19;
    i32 sum = 16384 * o[EVEN_I - 9];
#pragma GCC unroll 10
    for (i32 k = 0; k < 10; ++k) sum += half[k] * (o[-k] + z[k]);
    return sum;
}
RADIO_INLINE void keep(i32 *line, u32 at, i32 v) { line[at] = line[at + 32u] = v; }

/* A sum as a number from 0 to top. dc: the constant part, less what rounds the result. It is followed slowly. */
RADIO_INLINE u32 level(i32 *dc, i32 sum, u32 down, i32 round, i32 top)
{
    const i32 v = sum - *dc;
    *dc += (v + 32768 - round) >> 16;
    i32 out = (v >> down) + (top + 1) / 2;
    if (RARE((u32)out > (u32)top)) { out = out < 0 ? 0 : top; ++s.clipped; }
    return (u32)out;
}

/* The three loops. Each fills its filters, then writes count groups, and returns how many it got. late: see loop_t. */

/* 8 bits: a group of four looks makes one sample. Rounded down, because programs take a byte as its value less 127.5. */
static FAST __attribute__((aligned(16))) i32 run_8(const ebm_radio_t *r, u8 *to, i32 count, i32 *late)
{
    const u32 p = s.period, shift = s.shift, down = s.down, flip = s.flip, groups = s.groups;
    i32 *line = s.lines, part_i[5] = { 0, 0, 0, 0, 0 }, part_q[5] = { 0, 0, 0, 0, 0 }, x0, y0, x, y, n;
    u8 unused[2 * FILL], *at = unused;
    loop_t l = begin(groups);
    for (n = -FILL; n < count; ++n) {
        if (RARE(!n)) { at = to; s.clipped = 0u; }
        look_iq(&l, p);
        difference(&l, &x0, &y0);
        x0 >>= shift;
        y0 >>= shift;
        *at++ = (u8)level(&s.dc_i, second_filter(line + ODD_I, 0u), down, 0, 255);

        look_qi(&l, p);
        if (--l.left) difference(&l, &x, &y); else new_window(&l, groups, &x, &y);
        if (++line == s.lines + 32) line = s.lines;
        keep(line, EVEN_I, first_filter(part_i, x0, x >> shift));
        keep(line, EVEN_Q, first_filter(part_q, y0, y >> shift));

        look_iq(&l, p);
        difference(&l, &x0, &y0);
        x0 >>= shift;
        y0 >>= shift;
        if (RARE(l.left == groups)) { x0 = x0 * s.wide_i >> 14; y0 = y0 * s.wide_q >> 14; }
        *at++ = (u8)(level(&s.dc_q, second_filter(line + ODD_Q, 1u), down, 0, 255) ^ flip);

        look_qi(&l, p);
        difference(&l, &x, &y);
        keep(line, ODD_I, first_filter(part_i, x0, x >> shift));
        keep(line, ODD_Q, first_filter(part_q, y0, y >> shift));
        if (RARE(l.late > TOO_LATE)) break;
        if (RARE(n % 256 == 0)) { if (GLANCE(n & 256)) break; }
        else SERVE();
    }
    *late = l.late;
    return n;
}

/* 4 bits: a group of two looks makes one sample. All bits of Q flipped are -Q - 1, so for -Q it has to be rounded the other way. */
static FAST i32 run_4(const ebm_radio_t *r, u8 *to, i32 count, i32 *late)
{
    const u32 p = s.period, shift = s.shift, down = s.down, flip = s.flip, groups = s.groups;
    i32 *line = s.lines, x0, y0, x, y, n;
    u8 unused[FILL], *at = unused;
    loop_t l = begin(groups);
    for (n = -FILL; n < count; ++n) {
        if (RARE(!n)) { at = to; s.clipped = 0u; }
        look_iq(&l, p);
        difference(&l, &x0, &y0);
        x0 >>= shift;
        y0 >>= shift;
        if (RARE(l.left == groups)) { x0 = x0 * s.wide_i >> 14; y0 = y0 * s.wide_q >> 14; }
        const u32 v = level(&s.dc_i, second_filter(line + ODD_I, 0u), down, s.round_i, 15);
        if (RARE(n % 512 == 0)) { if (GLANCE(n & 512)) break; }
        else SERVE();

        look_qi(&l, p);
        if (--l.left) difference(&l, &x, &y); else new_window(&l, groups, &x, &y);
        *at++ = (u8)((v | level(&s.dc_q, second_filter(line + ODD_Q, 0u), down, s.round_q, 15) << 4) ^ flip);
        if (++line == s.lines + 32) line = s.lines;
        keep(line, EVEN_I, x0);
        keep(line, EVEN_Q, y0);
        keep(line, ODD_I, x >> shift);
        keep(line, ODD_Q, y >> shift);
        if (RARE(l.late > TOO_LATE)) break;
    }
    *late = l.late;
    return n;
}

/* 1 bit: the signs of four looks in a byte, I below Q, the first look lowest. 1 is negative. */
static FAST i32 run_1(const ebm_radio_t *r, u8 *to, i32 count, i32 *late)
{
    const u32 p = s.period, flip = s.flip, groups = s.groups;
    const i32 share = (i32)(0xFFFFFFFFu / (4u * groups)); /* of one look in the sum of a whole window, times 2^32 */
    i32 base_i = s.dc_i, base_q = s.dc_q, sum_i = 0, sum_q = 0, x, y, n;
    u8 unused[FILL], *at = unused;
    loop_t l = begin(groups);
#define SIGNS(at) ((u32)(x - base_i) >> 31 << (at) | (u32)(y - base_q) >> 31 << ((at) + 1u))
    for (n = -FILL; n < count; ++n) {
        if (RARE(!n)) at = to;
        look_iq(&l, p);
        if (--l.left) difference(&l, &x, &y);
        else { sum_i = l.i; sum_q = l.q; new_window(&l, groups, &x, &y); }
        u32 v = SIGNS(0u);

        look_iq(&l, p);
        if (RARE(n % 512 == 0)) { /* this can take longer than a gap. So it gets two: the look between them is left out, and its sample repeats this one */
            if (GLANCE(n & 512)) break;
            difference(&l, &x, &y);
            v |= SIGNS(2u) | SIGNS(4u);
            l.due += p;
        } else {
            difference(&l, &x, &y);
            v |= SIGNS(2u);

            look_iq(&l, p);
            difference(&l, &x, &y);
            v |= SIGNS(4u);
            if (RARE(l.left == groups)) { /* follow the constant part */
                base_i += ((i32)((i64)sum_i * share >> 32) - base_i) >> 5;
                base_q += ((i32)((i64)sum_q * share >> 32) - base_q) >> 5;
            }
        }

        look_iq(&l, p);
        difference(&l, &x, &y);
        *at++ = (u8)((v | SIGNS(6u)) ^ flip);
        if (RARE(l.late > TOO_LATE)) break;
        SERVE();
    }
#undef SIGNS
    s.dc_i = base_i;
    s.dc_q = base_q;
    *late = l.late;
    return n;
}

int ebm_radio_stream_start(ebm_radio_t *r, u32 rate_hz, u32 bits)
{
    if (!r || r->state != RADIO_TUNED) return EBM_RADIO_BUSY;
    const u32 looks = bits == 8u && rate_hz == 250000u ? 4u : bits == 4u && rate_hz == 480000u ? 2u : bits == 1u && rate_hz == 1920000u ? 1u : 0u;
    if (!looks || r->louder < -2 || r->louder > 2) return EBM_RADIO_RANGE;
    const int result = tx_check(r);
    if (result != EBM_RADIO_OK) return result;
    for (u32 n = 0u; n < sizeof s; ++n) ((u8 *)&s)[n] = 0u;
    const u32 p = (CPU_MHZ * 1000000u / looks + rate_hz / 2u) / rate_hz, quiet = (r->priv[2] ? 1u : 2u) + 2u - (u32)(r->louder + 2);
    const int mirrored = !r->priv[2]; /* the lower path */
    s.rate_hz = rate_hz;
    s.bits = bits;
    s.period = p;
    s.looks = looks == 1u ? 4u : looks;
    s.groups = SPAN / (s.looks * p);
    s.shift = p <= 384u ? 9u : 10u; /* then no look has more than 16 bits */
    s.down = (bits == 8u ? 15u : 18u) + quiet;
    s.wide_i = (i32)(((p - BEHIND) << 14) / (p - BEHIND - GAP));
    s.wide_q = (i32)(((p + BEHIND) << 14) / (p - GAP));
    if (bits == 1u) {
        s.dc_i = r->dc_left[0] * (i32)p / 12; /* of 1/256 of a step, in a sum that counts 64 for each, with a value every 3 cycles */
        s.dc_q = r->dc_left[1] * (i32)p / 12;
        s.flip = mirrored ? 0xAAu : 0u;
    } else {
        const i32 unit = (i32)(p * 2731u >> s.shift);
        if (bits == 4u) { s.round_i = 1 << (s.down - 1u); s.round_q = mirrored ? -s.round_i : s.round_i; }
        s.dc_i = r->dc_left[0] * unit - s.round_i;
        s.dc_q = r->dc_left[1] * unit - s.round_q;
        s.flip = bits == 8u ? (mirrored ? 255u : 0u) : mirrored ? 0x78u : 0x88u;
    }
    while (s.hot < 256u && !is_hot(r, s.hot)) ++s.hot;
    r->service_cycles = bits == 8u ? 100u : bits == 4u ? 60u : 20u; /* measured: that leaves 6 to 11 at the tightest moment */
    c5_rx_iq_prepare(WINDOW, s.words);
    r->state = RADIO_STREAMING;
    return EBM_RADIO_OK;
}

int ebm_radio_stream_read(ebm_radio_t *r, void *to, u32 bytes, u32 timeout_us, ebm_radio_block_t *info)
{
    (void)timeout_us; /* the samples come while this looks at them, so they never let it wait */
    if (!r || r->state != RADIO_STREAMING) return EBM_RADIO_BUSY;
    if (!to || !bytes || bytes % 32u || bytes > 0x100000u) return EBM_RADIO_RANGE;
    const u32 group = s.looks * s.period, each = s.bits == 8u ? 2u : 1u, per_group = s.bits == 1u ? 4u : 1u;
    u64 at = now_64() + 3000u; /* the division takes up to 1,300 cycles */
    u32 skipped = 0u;
    if (s.next) { /* on the next place in the grid of the samples before */
        skipped = ebm_udiv64_32(at - s.next, group) + 1u;
        at = s.next + (u64)skipped * group;
        skipped += FILL;
    }
    s.begin = (u32)at;
    i32 late;
    const i32 n = (s.bits == 8u ? run_8 : s.bits == 4u ? run_4 : run_1)(r, to, (i32)(bytes / each), &late);
    r->spare_cycles = -late;
    r->tx_checks += s.turn / 2u;
    s.turn %= 2u;
    const int result = tx_judge(r, tx_failed() | ((s.failed & C5_TX_POWER) != 0u) | (u32)((s.failed & C5_TX_CLOCK) != 0u) << 1);
    if (result != EBM_RADIO_OK) return result;
    if (too_hot(r) || s.failed) return dead(r, EBM_RADIO_HOT);
    const u32 done = n > 0 ? (u32)n - (u32)n % (32u / each) : 0u; /* only whole multiples of 32 bytes count */
    if (!done) return 0;
    at += FILL * group;
    s.next = at + (u64)done * group;
    if (info) {
        /* A look stands for the time since the one before, and I and Q are read one after the other. The filters look back 43.5 and 19.5 looks from where a group begins. */
        info->first = at + BEHIND / 2u - (s.bits == 8u ? 87u * s.period / 2u : s.bits == 4u ? 39u * s.period / 2u : 0u) + (s.bits == 1u ? s.period / 2u : 0u) - r->opened;
        info->lost = (u64)skipped * per_group;
        info->samples = done * per_group;
        info->rate_hz = s.rate_hz;
        info->bits = s.bits;
        info->if_hz = r->if_hz;
        info->flags = r->flags;
        info->clipped = s.clipped;
    }
    return (int)(done * each);
}

int ebm_radio_stream_stop(ebm_radio_t *r)
{
    if (!r || r->state != RADIO_STREAMING) return EBM_RADIO_BUSY;
    r->state = RADIO_TUNED;
    return tx_check(r);
}
