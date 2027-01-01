/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. The ESP32-C5 as a live receiver for programs that speak rtl_tcp, through host/sdr_bridge.py. Receive-only, and only from RAM.
 *
 * The hardware adds up I and Q of its 80 MHz converter, and the sums can be read while they grow. So a sample is the difference between two looks,
 * and nothing is lost in between. There are three ways to send them, each with about 500 KB per second:
 *   up to 250 kS/s   8 bits each for I and Q. Looks at four times the rate, then two filters.
 *   up to 480 kS/s   4 bits each. Looks at twice the rate, then one filter.
 *   1.92 MS/s        1 bit each and no filter. Enough for weak signals. Strong ones drown the others. Q is read 62 ns after I, so a signal also shows
 *                    up on the other side, 26 dB weaker at 250 kHz from the middle and 14 dB at the edges. And 1 of the 7,952 samples in every
 *                    frame repeats the one before, because checking the transmitter takes the time of its look.
 * The middle 0.8 is flat within 0.2 dB with 8 bits and 0.6 dB with 4. With 8 bits, signals beside it are at least 60 dB down, except around multiples of
 * the rate of looks: there only 19 dB at the edges and 38 dB in the middle tenth.
 *
 * From the PC: G, then commands of 5 bytes as in rtl_tcp, a number and a value with its high byte first.
 *   1  frequency in Hz     2  samples per second     4  gain in 0.1 dB
 *  64  how many times 2^32 Hz to add to the next command 1, because the value of that ends at 4.29 GHz
 *  65  receive through a harmonic of the PLL: numerator * 256 + denominator, and 65536 more if it arrives mirrored. 0: directly
 * To the PC: TUNED or REFUSED after every change, ENDED after every stream, and in between EBM1 frames of 2,016 bytes.
 *   tx=0       the transmitter's power, clock and analog blocks are still off. That is checked for every frame, and if it is not so, the program stops
 *              for good
 *   late=0     every look was on time, with at least spare= CPU cycles left
 *   waiting=   the most frames that ever waited for the PC, out of 97. lost= counts those that found no place
 *
 * tests/test_live_sdr.c runs this file on a PC. */
#if defined(EBM_HOST)
#include "live_sdr_host.h" /* the test plays the radio, the port and the clock */
#else
#include "ebm_telemetry.h"
#include "rf_rx.h"

#define RING ((u8 *)0x40830000u) /* 192 KiB behind this program. Only the boot ROM used them, and nothing calls that any more */

static inline u32 now(void)
{
    u32 t;
    __asm__ volatile("csrr %0, mcycle" : "=r"(t));
    return t;
}

/* One CPU register for all registers of a peripheral. Without the asm, the compiler makes each address on its own. */
typedef volatile u32 *regs_t;
static inline regs_t regs_at(u32 base) { regs_t r = (regs_t)base; __asm__("" : "+r"(r)); return r; }
#define RADIO regs_at(C5_MODEM_FE_BASE)
#define USB   regs_at(C5_USJ_BASE)
static inline i32 look_i(regs_t radio) { return (i32)radio[0x464u / 4u]; }
static inline i32 look_q(regs_t radio) { return (i32)radio[0x468u / 4u]; }
static inline void window_start(regs_t radio, u32 off, u32 on) { radio[0x450u / 4u] = off; radio[0x450u / 4u] = on; }
static inline void port_put(regs_t usb, u32 b) { usb[0] = b; }
static inline void port_send(regs_t usb) { usb[1] = 1u; }
static inline u32 port_state(regs_t usb) { return usb[1]; } /* 2: room for a packet, 4: something has come from the PC */
static inline u32 tx_power(void) { return regs_at(C5_PMU_BASE)[(C5_PMU_RF_PWC - C5_PMU_BASE) / 4u]; }
#endif

#define PACKET  63u                /* 632 KB per second on our board. Full packets of 64 do not end the PC's transfer, and made 607 */
#define FRAME   (32u * PACKET)
#define PAYLOAD (FRAME - 28u)
#define SLOTS   (196608u / FRAME)  /* 97 frames, 0.4 s */
#define WINDOW  32767u             /* the longest hardware window: this + 1 values of the converter, 98,304 cycles */
#define SPAN    96000u             /* cycles from one start of it to the next */
#define BEHIND  15u                /* cycles from the first to the second read of a look */
#define GAP     39u                /* cycles from there to the start of the next window. Measured: 39 +- 2 */

enum { NOTHING, COMMAND, NOBODY, HOT, TRANSMITS }; /* why a stream ends */

static struct { u64 hz; u32 rate, gain, way; } g_want = { 2437000000ull, 250000u, 496u, 0u };
static struct { u32 period, bits, down, mirrored; } g_mode; /* down: how much louder the output could still get, in steps of 6 dB */
static struct { u32 why, frames, lost, late, clipped, temp_max, waiting; i32 spare; } g_run; /* waiting: the most frames that ever waited for the PC */
static i32 g_left[2];

/* ---- Tuning ---- */

static void mhz(const char *key, u64 hz)
{
    const u32 whole = ebm_udiv64_32(hz, 1000000u);
    u32 rest = (u32)(hz - (u64)whole * 1000000u);
    text(key);
    number(whole);
    put('.');
    for (u32 d = 100000u; d; d /= 10u) { put((u8)('0' + rest / d)); rest %= d; }
}

/* The PLL has two ways out: a third of it from 2096 to 2826 MHz and three quarters of it from 4730 to 6364 MHz, where it locked in every run. Steps of
 * 122 and 275 Hz: the lowest bit of the tuning word does nothing. */
static int tune(void)
{
    static u32 last_path = 2u, last_gain;
    const u32 num = g_want.way ? g_want.way >> 8 & 255u : 1u, den = g_want.way ? g_want.way & 255u : 1u;
    const u32 rate = g_want.rate, step = g_want.gain * 7u / 496u, gain = (1u << (step > 7u ? 7u : step)) - 1u;
    if (!num || !den || g_want.hz > 9000000000ull || g_want.hz * den > 6500000000ull * num) {
        text("REFUSED frequency"); newline();
        return 0;
    }
    const u32 path = g_want.hz * den > 3500000000ull * num;
    const u32 unit = num * (path ? 140625u : 15625u);
    const u32 word = 2u * ebm_udiv64_32(g_want.hz * den * (path ? 512u : 128u) + unit / 2u, unit);
    const u64 real = path ? (u64)word * 140625u >> 10 : (u64)word * 15625u >> 8;
    const u32 lo_mhz = ebm_udiv64_32(real, 1000000u);

    if (rate < 25000u || (rate > 480000u && rate != 1920000u)) { text("REFUSED rate"); newline(); return 0; }
    const u32 looks = rate <= 250000u ? 4u : rate <= 480000u ? 2u : 1u; /* for each sample */
    g_mode.bits = looks == 4u ? 8u : looks == 2u ? 4u : 1u;
    g_mode.period = (CPU_MHZ * 1000000u / looks + rate / 2u) / rate;
    if (path ? lo_mhz < 4730u || lo_mhz > 6364u : lo_mhz < 2096u || lo_mhz > 2826u) {
        text("REFUSED"); mhz(" lo_mhz=", real); text(" is out of reach"); newline();
        return 0;
    }
    c5_rfpll_point_t p;
    c5_rfpll_tune_rx_khz(lo_mhz, 0, (u8)path, -1, 3u, -1, word - (1u << 24), &p);
    c5_rx_set_lna_vga((u8)path, lo_mhz, 1, path ? 487u : 63u, gain);
    delay_us(200u);
    c5_rx_null_offset(path != last_path || gain != last_gain, g_left);
    last_path = path;
    last_gain = gain;
    g_mode.mirrored = (path ? 0u : 1u) ^ (g_want.way >> 16 & 1u);
    g_mode.down = path ? 1u : 2u; /* the noise of the receiver is then about 7 steps of 8 bits at full gain */
    text(p.cal_ok ? "TUNED" : "REFUSED no lock"); mhz(" rf_mhz=", g_want.hz); text(" way="); number(num); put('/'); number(den); mhz(" lo_mhz=", real);
    text(" path="); text(path ? "5g" : "2g"); text(" mirrored="); number(g_mode.mirrored); text(" rate="); number(CPU_MHZ * 1000000u / (looks * g_mode.period)); text(" bits="); number(g_mode.bits);
    text(" gain="); number(step > 7u ? 7u : step); text(" lock="); number(p.cal_ok); text(" tries="); number(p.retries);
    text(" offset="); snumber(g_left[0]); put('/'); snumber(g_left[1]);
    const int clean = c5_rx_tx_is_clean();
    text(" tx="); number(c5_rf_tx_touched_count());
    newline();
    return p.cal_ok && clean;
}

/* ---- Streaming ----
 * Everything has to fit between two looks, and at the highest rates that is 125 to 250 cycles. So the work is cut into pieces, each in a gap with room
 * for it. Some costs on this chip: 30 cycles for a look, 19 for each byte to USB, 69 to read the power register. */

#define INLINE  static inline __attribute__((always_inline))
/* For the three loops. Without no-move-loop-invariants, addresses that are rarely needed fill the CPU registers.
 * They share a section that begins at a multiple of 16, because their place in memory changes what their jumps cost. Measured at 480,000 samples per second, at the
 * tightest moment of 8 s: 17 and 11 cycles left in two runs at this place, 2 in one with the same code 74 bytes further on. */
#define FAST    __attribute__((optimize("O2", "no-move-loop-invariants"), noinline, section(".text.loops")))
#define RARE(c) __builtin_expect(!!(c), 0)
#define AFTER(v) __asm__ volatile("" : "+r"(v)) /* keeps calculations with v behind the last access to a register, where they cost nothing */
typedef u32 __attribute__((may_alias)) word;

/* What a loop needs all the time. Every function with it is inline, so that the compiler can hold it in registers. */
typedef struct {
    regs_t radio, usb;
    u32 due, left;                 /* when the last look was due, and how many groups of looks the hardware window still has */
    i32 latest;                    /* the look with the least time to spare: how long after its time, so negative if all is well */
    i32 i, q, last_i, last_q;      /* the sums at the last look and at the one before */
    u8 *to, *end;                  /* the next byte of the frame that is being filled, and its end */
    u32 crc;
    const u8 *from;                /* the next byte for USB */
    u32 packet;                    /* writes left for this packet, or 0 if the PC has to fetch the last one first */
    u32 job;                       /* the next of the small jobs that every frame brings, or 0 */
} loop_t;

/* And what it needs now and then. */
static struct {
    u32 off, on;                   /* what starts a hardware window */
    u8 *full, *next, *place;       /* the frame before, the one after, and the next place in the ring */
    u32 full_crc, next_crc;
    u32 given, head, tail;         /* places given to frames, frames ready for the PC, frames whose last packet is on its way */
    u32 packets;                   /* to come in the frame that is being sent */
    u32 moved, moved_tail, too_hot;
} g_now;
static struct { const u8 *from; u32 packet; } g_rest; /* what was still on its way when the stream ended */
static u8 g_spare[FRAME] __attribute__((aligned(4))); /* a place for frames that nobody gets: while the ring is full, and before the filters are */
static u32 g_head[6], g_change[32];

/* The first 24 bytes of a frame and their CRC. EBM1 counts I and Q one by one. 8 bits: no flag, so that I and Q pass for one raw 16-bit value, as from
 * sdr_dsp_bench. Otherwise flag 4, and codec 2 for 4 bits or 3 for 1 bit.
 * Only the number changes from frame to frame. Adding 1 flips its lowest bits up to the first 0, and a CRC is linear. So for each place of that 0 there
 * is one value that turns a CRC into the next. low * 0x077CB531 >> 27 is a different number below 32 for every single bit low. */
static u32 head_crc(u32 number)
{
    u32 c = 0xFFFFFFFFu;
    g_head[2] = number;
    for (u32 k = 0u; k < 24u; ++k) c = c5_crc32c_byte(c, g_head[k / 4u] >> 8u * (k % 4u));
    return c;
}

static void prepare_heads(void)
{
    const u32 bits = g_mode.bits;
    g_head[0] = 0x314D4245u; /* EBM1 */
    g_head[1] = bits == 8u ? 1u : 0x401u | (bits == 4u ? 2u : 3u) << 16;
    g_head[3] = 0u;
    g_head[4] = bits == 8u ? PAYLOAD / 2u : PAYLOAD * 8u / bits;
    g_head[5] = PAYLOAD;
    g_now.next_crc = head_crc(0u);
    for (u32 low = 1u; low; low <<= 1) g_change[low * 0x077CB531u >> 27] = head_crc(low * 2u - 1u) ^ g_now.next_crc;
}

/* Wait for the next look. */
INLINE void wait_until_due(loop_t *s, u32 period)
{
    s->due += period;
    i32 t = (i32)(now() - s->due);
    if (RARE(t > s->latest)) { s->latest = t; AFTER(s->latest); }
    if (RARE(t >= 0)) g_run.late += t > 0;
    else do t = (i32)(now() - s->due); while (t < 0);
}

/* The two sums can't be read at once. So with filters behind it, every other look reads them the other way round, and then their difference in time
 * cancels out. */
INLINE void look_iq(loop_t *s, u32 period) { wait_until_due(s, period); s->i = look_i(s->radio); s->q = look_q(s->radio); }
INLINE void look_qi(loop_t *s, u32 period) { wait_until_due(s, period); s->q = look_q(s->radio); s->i = look_i(s->radio); }

/* What has come in between the last two looks. */
INLINE void difference(loop_t *s, i32 *x, i32 *y)
{
    AFTER(s->last_i);
    AFTER(s->last_q);
    *x = s->i - s->last_i;
    *y = s->q - s->last_q;
    s->last_i = s->i;
    s->last_q = s->q;
}

/* Right after a look. The first sample from the new window is GAP cycles short. */
INLINE void new_window(loop_t *s, u32 groups, i32 *x, i32 *y)
{
    window_start(s->radio, g_now.off, g_now.on);
    difference(s, x, y);
    s->last_i = s->last_q = 0;
    s->left = groups;
}

/* The frame is full, and the place for the next one is known already. The rest waits for housekeeping(). */
INLINE void next_frame(loop_t *s)
{
    g_now.full = s->end - FRAME;
    g_now.full_crc = s->crc;
    s->to = g_now.next + 28u;
    s->end = g_now.next + FRAME;
    s->crc = g_now.next_crc;
    s->job = 1u;
}

INLINE void put_byte(loop_t *s, u32 v)
{
    *s->to++ = (u8)v;
    s->crc = c5_crc32c_byte(s->crc, v);
}

/* One of the small jobs. Returns 1 at the end of the stream. */
INLINE int housekeeping(loop_t *s)
{
    if (s->job == 1u) { /* the slowest one, so without the detour through a table */
        s->job = 2u;
        if (RARE(tx_power() & C5_TX_POWER)) g_run.why = TRANSMITS;
        return 0;
    }
    switch (s->job++) {
    case 2u:
        if (RARE(c5_tx_clock() & C5_TX_CLOCK)) g_run.why = TRANSMITS;
        break;
    case 3u: /* the full frame may go to the PC, if it is one */
        ((word *)(void *)g_now.full)[6] = ~g_now.full_crc;
        if (g_now.full != g_spare) ++g_now.head;
        else if (g_run.frames) ++g_run.lost;
        if (g_run.why) return 1;
        break;
    case 4u: {
        word *const h = (word *)(void *)(s->end - FRAME);
        h[0] = g_head[0]; h[1] = g_head[1]; h[2] = g_run.frames; h[3] = 0u; h[4] = g_head[4]; h[5] = PAYLOAD;
        break;
    }
    case 5u: /* a place for the next frame */
        g_now.next = g_spare;
        if (g_now.given - g_now.tail < SLOTS) {
            ++g_now.given;
            g_now.next = g_now.place;
            g_now.place += FRAME;
            if (g_now.place == RING + SLOTS * FRAME) g_now.place = RING;
        }
        break;
    case 6u:
        g_now.next_crc ^= g_change[(~g_run.frames & (g_run.frames + 1u)) * 0x077CB531u >> 27];
        ++g_run.frames;
        break;
    case 7u: {
        const u32 temp = g_run.frames > 8u ? c5_tsens_now() : 0u;
        if (temp > g_run.temp_max) g_run.temp_max = temp;
        if (temp >= g_now.too_hot && g_run.why != TRANSMITS) g_run.why = HOT;
        break;
    }
    default:
        if (g_now.head - g_now.tail > g_run.waiting) g_run.waiting = g_now.head - g_now.tail;
        if (g_now.tail != g_now.moved_tail) { g_now.moved_tail = g_now.tail; g_now.moved = s->due; }
        else if (s->due - g_now.moved > 10000000u * CPU_MHZ && !g_run.why) g_run.why = NOBODY;
        s->job = 0u;
    }
    return 0;
}

/* At most n writes to USB, or something short if the PC still has to fetch the last packet. The port holds only one. So the faster a packet is written,
 * the more of them fit in. A write goes on by itself for 19 cycles, and only what needs memory or the clock waits for it. So this comes right after a
 * look, and calculations after it. Returns 1 at the end of the stream. */
enum { USB_ONLY, OR_POLL, OR_JOB }; /* what else fits in while no packet is being written: nothing, a look at the port, or housekeeping() too */
INLINE int pump(loop_t *s, u32 n, u32 more)
{
    if (s->packet > n) {
        s->packet -= n;
#pragma GCC unroll 8
        for (u32 k = 0u; k < n; ++k) port_put(s->usb, *s->from++);
    } else if (s->packet) {
        while (--s->packet) port_put(s->usb, *s->from++);
        port_send(s->usb);
    } else if (more == OR_JOB && RARE(s->job)) {
        return housekeeping(s);
    } else if (more) {
        const u32 state = port_state(s->usb);
        if (RARE(state & 4u) && !g_run.why) g_run.why = COMMAND;
        if (RARE(state & 2u) && (g_now.packets || g_now.tail != g_now.head)) { /* room, and something to send */
            s->packet = PACKET + 1u; /* the last write hands it over */
            if (!g_now.packets) { /* a new frame */
                g_now.packets = FRAME / PACKET;
                if (s->from == RING + SLOTS * FRAME) s->from = RING;
            }
            if (!--g_now.packets) ++g_now.tail; /* its place is free: a new frame needs far longer to get to this last packet than USB does */
        }
    }
    return 0;
}

/* Last of all, because the first look comes right away. groups: in a hardware window. bytes: that each of them makes. */
INLINE void open_loop(loop_t *s, u32 period, u32 groups, u32 bytes)
{
    u32 words[2];
    prepare_heads();
    s->radio = RADIO;
    s->usb = USB;
    s->latest = -0x7FFFFFFF;
    s->left = groups;
    s->end = g_spare + FRAME;
    s->to = s->end - 64u * bytes; /* the filters have to fill first */
    s->crc = 0u;
    s->from = g_now.next = RING;
    s->packet = s->job = 0u;
    g_now.place = RING + FRAME;
    g_now.given = 1u;
    g_now.head = g_now.tail = g_now.moved_tail = g_now.packets = 0u;
    c5_rx_iq_prepare(WINDOW, words);
    g_now.off = words[0];
    g_now.on = words[1];
    window_start(s->radio, words[0], words[1]);
    g_now.moved = s->due = now();
    look_qi(s, period);
    s->last_i = s->i;
    s->last_q = s->q;
}

INLINE void close_loop(const loop_t *s)
{
    g_run.spare = -s->latest;
    g_rest.from = s->from;
    g_rest.packet = s->packet;
}

/* Half-band filters halve the rate. Samples at odd places meet the coefficients, in 1/32768 and the outermost first. Of those at even places only the
 * middle one counts, by 1/2. */

/* 7 places. part: what the next outputs already have. */
INLINE i32 first_filter(i32 part[5], i32 even, i32 odd)
{
    const i32 p = 318 * odd, q = -1905 * odd, t = 9784 * odd, out = (part[0] + p + 16384) >> 15;
    part[0] = part[1] + q;
    part[1] = part[2] + t + 16384 * even;
    part[2] = part[3] + t;
    part[3] = part[4] + q;
    part[4] = p;
    return out;
}

/* 39 places. The result counts in 1/32768. Each line has 32 samples, stored twice so that every window lies in one piece. The even ones follow 64 places
 * behind the odd ones. back: how many places the newest odd sample is behind this one. */
enum { ODD_I = 0, EVEN_I = 64, ODD_Q = 128, EVEN_Q = 192 };
INLINE i32 second_filter(const i32 *line, u32 back)
{
    static const i32 k_half[10] = { -21, 53, -116, 222, -389, 648, -1055, 1753, -3268, 10359 };
    const i32 *o = line + 32u - back, *z = o - 19;
    i32 sum = 16384 * o[EVEN_I - 9];
#pragma GCC unroll 10
    for (i32 k = 0; k < 10; ++k) sum += k_half[k] * (o[-k] + z[k]);
    return sum;
}

INLINE void keep(i32 *line, u32 at, i32 v) { line[at] = line[at + 32u] = v; }

/* A sum as a number from 0 to top. dc: the constant part, less what rounds the result. It is followed slowly. */
INLINE u32 level(i32 *dc, i32 sum, u32 down, i32 round, i32 top)
{
    const i32 v = sum - *dc;
    *dc += (v + 32768 - round) >> 16;
    i32 out = (v >> down) + (top + 1) / 2;
    if (RARE((u32)out > (u32)top)) { out = out < 0 ? 0 : top; ++g_run.clipped; }
    return (u32)out;
}

/* What 8 and 4 bits have in common. p: the period. No look has more than 16 bits after shift. */
#define FILTERS(looks) \
    const u32 p = g_mode.period, groups = SPAN / (looks * p), shift = p <= 384u ? 9u : p <= 768u ? 10u : p <= 1536u ? 11u : 12u; \
    const i32 wide_i = (i32)(((p - BEHIND) << 14) / (p - BEHIND - GAP)), wide_q = (i32)(((p + BEHIND) << 14) / (p - GAP)); \
    const i32 unit = (i32)(p * 2731u >> shift); /* of g_left, in a sum: 64 / 3 per cycle and step, times 32768 / 256 */ \
    i32 lines[256], *line = lines, x0, y0, x, y; \
    for (u32 k = 0u; k < 256u; ++k) lines[k] = 0

/* 8 bits: a group of four looks makes one sample. A path that mirrors gets -Q instead of Q. */
static FAST __attribute__((aligned(16))) void run_8(void)
{
    FILTERS(4u);
    const u32 down = 15u + g_mode.down, flip = g_mode.mirrored ? 255u : 0u;
    i32 dc_i = g_left[0] * unit, dc_q = g_left[1] * unit, part_i[5] = { 0, 0, 0, 0, 0 }, part_q[5] = { 0, 0, 0, 0, 0 };
    loop_t s;
    open_loop(&s, p, groups, 2u);
    for (;;) { /* rounded down, because programs take a byte as its value less 127.5 */
        look_iq(&s, p);
        (void)pump(&s, 3u, OR_POLL);
        difference(&s, &x0, &y0);
        x0 >>= shift;
        y0 >>= shift;
        put_byte(&s, level(&dc_i, second_filter(line + ODD_I, 0u), down, 0, 255));

        look_qi(&s, p);
        if (--s.left) { (void)pump(&s, 4u, OR_POLL); difference(&s, &x, &y); }
        else new_window(&s, groups, &x, &y);
        if (++line == lines + 32) line = lines;
        keep(line, EVEN_I, first_filter(part_i, x0, x >> shift));
        keep(line, EVEN_Q, first_filter(part_q, y0, y >> shift));

        look_iq(&s, p);
        (void)pump(&s, 2u, OR_POLL);
        difference(&s, &x0, &y0);
        x0 >>= shift;
        y0 >>= shift;
        if (RARE(s.left == groups)) { x0 = x0 * wide_i >> 14; y0 = y0 * wide_q >> 14; }
        put_byte(&s, level(&dc_q, second_filter(line + ODD_Q, 1u), down, 0, 255) ^ flip);
        if (RARE(s.to == s.end)) next_frame(&s);

        look_qi(&s, p);
        if (pump(&s, 4u, OR_JOB)) break;
        difference(&s, &x, &y);
        keep(line, ODD_I, first_filter(part_i, x0, x >> shift));
        keep(line, ODD_Q, first_filter(part_q, y0, y >> shift));
    }
    close_loop(&s);
}

/* 4 bits: a group of two looks makes one sample. All bits of Q flipped are -Q - 1, so for -Q it has to be rounded the other way. */
static FAST void run_4(void)
{
    FILTERS(2u);
    const u32 down = 18u + g_mode.down, flip = g_mode.mirrored ? 0x78u : 0x88u;
    const i32 half_i = 1 << (down - 1u), half_q = g_mode.mirrored ? -half_i : half_i;
    i32 dc_i = g_left[0] * unit - half_i, dc_q = g_left[1] * unit - half_q;
    loop_t s;
    open_loop(&s, p, groups, 1u);
    for (;;) {
        look_iq(&s, p);
        if (pump(&s, 3u, OR_JOB)) break;
        difference(&s, &x0, &y0);
        x0 >>= shift;
        y0 >>= shift;
        if (RARE(s.left == groups)) { x0 = x0 * wide_i >> 14; y0 = y0 * wide_q >> 14; }
        const u32 v = level(&dc_i, second_filter(line + ODD_I, 0u), down, half_i, 15);

        look_qi(&s, p);
        if (--s.left) { (void)pump(&s, 2u, OR_POLL); difference(&s, &x, &y); }
        else new_window(&s, groups, &x, &y);
        put_byte(&s, (v | level(&dc_q, second_filter(line + ODD_Q, 0u), down, half_q, 15) << 4) ^ flip);
        if (++line == lines + 32) line = lines;
        keep(line, EVEN_I, x0);
        keep(line, EVEN_Q, y0);
        keep(line, ODD_I, x >> shift);
        keep(line, ODD_Q, y >> shift);
        if (RARE(s.to == s.end)) next_frame(&s);
    }
    close_loop(&s);
}

/* 1 bit: the signs of four looks in a byte, I below Q, the first look lowest. 1 is negative. */
static FAST void run_1(void)
{
    enum { P = 125, GROUPS = SPAN / (4 * P) };
    const i32 share = (i32)(0xFFFFFFFFu / (4u * GROUPS)); /* of one look in the sum of a whole window, times 2^32 */
    const u32 flip = g_mode.mirrored ? 0xAAu : 0u;
    i32 base_i = g_left[0] * P / 12, base_q = g_left[1] * P / 12, x, y;
    static i32 sums[2]; /* of the last whole window */
    loop_t s;
    open_loop(&s, P, GROUPS, 1u);
#define SIGNS(at) ((u32)(x - base_i) >> 31 << (at) | (u32)(y - base_q) >> 31 << ((at) + 1u))
    for (;;) {
        look_iq(&s, P);
        if (--s.left) { (void)pump(&s, 2u, OR_POLL); difference(&s, &x, &y); }
        else { sums[0] = s.i; sums[1] = s.q; new_window(&s, GROUPS, &x, &y); }
        u32 v = SIGNS(0u);
        AFTER(v);

        look_iq(&s, P);
        if (RARE(!s.packet && s.job == 1u)) {
            /* Reading the power register takes most of a gap. So it gets two: the look between them is left out, and its sample repeats this one. */
            s.job = 2u;
            if (tx_power() & C5_TX_POWER) g_run.why = TRANSMITS;
            difference(&s, &x, &y);
            v |= SIGNS(2u) | SIGNS(4u);
            s.due += P;
        } else {
            if (pump(&s, 2u, OR_JOB)) break;
            difference(&s, &x, &y);
            v |= SIGNS(2u);
            AFTER(v);

            look_iq(&s, P);
            (void)pump(&s, 2u, USB_ONLY);
            difference(&s, &x, &y);
            v |= SIGNS(4u);
            if (RARE(s.to == s.end)) next_frame(&s);
            else if (RARE(s.left == GROUPS)) { /* follow the constant part */
                base_i += ((i32)((i64)sums[0] * share >> 32) - base_i) >> 5;
                base_q += ((i32)((i64)sums[1] * share >> 32) - base_q) >> 5;
            }
        }
        AFTER(v);

        look_iq(&s, P);
        (void)pump(&s, 1u, USB_ONLY);
        difference(&s, &x, &y);
        put_byte(&s, (v | SIGNS(6u)) ^ flip);
    }
#undef SIGNS
    close_loop(&s);
}

/* Send until a command comes. Then the frame that is on its way still goes out whole. The others are dropped: they belong to the old frequency. */
static void stream(void)
{
    static const char *const why[5] = { "", "command", "nobody reads", "too hot", "TRANSMIT SETTING" };
    g_run.why = g_run.frames = g_run.lost = g_run.late = g_run.clipped = g_run.temp_max = g_run.waiting = 0u;
    (void)temperature();
    c5_tsens_power(1);
    g_now.too_hot = c5_tsens_raw_too_hot();
    flush();
    (void)c5_usb_drain();
    if (g_mode.bits == 8u) run_8();
    else if (g_mode.bits == 4u) run_4();
    else run_1();
    c5_tsens_power(0);
    if (g_run.why == TRANSMITS) c5_rf_tx_touched();
    const u32 start = now();
    while ((g_rest.packet || g_now.packets) && now() - start < 1000000u * CPU_MHZ) {
        if (g_rest.packet > 1u) {
            port_put(USB, *g_rest.from++);
            --g_rest.packet;
        } else if (g_rest.packet) {
            port_send(USB);
            g_rest.packet = 0u;
        } else if (port_state(USB) & 2u) {
            g_rest.packet = PACKET + 1u;
            --g_now.packets;
        }
    }
    if (g_rest.packet || g_now.packets || g_run.why == NOBODY) return; /* nobody would read the text either */
    (void)c5_usb_drain();
    text("ENDED "); text(why[g_run.why]); text(" frames="); number(g_run.frames); text(" lost="); number(g_run.lost); text(" waiting="); number(g_run.waiting); text(" late="); number(g_run.late);
    text(" spare="); snumber(g_run.spare); text(" clipped="); number(g_run.clipped);
    text(" temp_c_x100="); snumber(g_run.temp_max ? c5_tsens_cal_c_x100(g_run.temp_max) : 0); text(" tx="); number(c5_rf_tx_touched_count());
    newline();
}

/* ---- Commands ---- */

/* Read commands until none has come for 3 ms, or for as long as it takes if there is nothing to do. Returns whether one has come. */
static int listen(int patient)
{
    static u32 high;
    u32 have = 0u, id = 0u, v = 0u, any = 0u, start = now();
    while (patient || now() - start < 3000u * CPU_MHZ) {
        u8 b;
        if (!try_get(&b)) { (void)c5_usb_can_write(); continue; }
        start = now();
        patient = 0;
        if (!have) { /* a PC that connects again starts with G */
            id = b;
            have = b != 'G';
            v = 0u;
            continue;
        }
        v = v << 8 | b;
        if (++have < 5u) continue;
        have = 0u;
        any = 1u;
        if (id == 1u) { g_want.hz = (u64)high << 32 | v; high = 0u; }
        else if (id == 2u) g_want.rate = v;
        else if (id == 4u) g_want.gain = v;
        else if (id == 64u) high = v;
        else if (id == 65u) g_want.way = v;
    }
    return (int)any;
}

int main(void)
{
    c5_crc32c_table_init();
    line("tsens_start", temperature());
    command('G');
    send_log();
    ebm_emit_who1("ebm-live-sdr-ram", 0u, 1);
    const int ready = c5_rf_rx_init();
    line("rf_init", (u32)ready);
    if (!ready) return 1;
    int more = listen(0);
    for (;;) {
        if (!more) more = listen(1);
        if (tune()) {
            stream();
            if (g_run.why >= HOT) break;
            more = g_run.why == COMMAND && listen(0);
        } else {
            if (!c5_rx_tx_is_clean()) break;
            more = 0;
        }
    }
    c5_rf_rx_deinit();
    line("tx_touched", c5_rf_tx_touched_count());
    line("DONE", temperature());
    return 0;
}
