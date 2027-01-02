/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. What baremetal/radio/ebm_radio.h delivers on an ESP32-S3 or ESP32-C6: bursts, streams, and signals from outside. Receive-only, and only from RAM. Run
 * radio_bringup_main.c first: this one takes for granted that the receiver works.
 *
 * It starts by itself, takes one to two minutes and ends with VERDICT and DONE. Samples go to the PC as EBM1 frames, behind a line DATA that says what they are.
 * bench/radio_samples.py takes them apart.
 *
 *   BURST    each format once, as long as the memory allows, and once more for a given time. spare: samples that the CPU was early for the next bank, at the worst moment.
 *            The start of each goes to the PC, with a harmonic of the board's crystal 1 MHz above the oscillator, which shows that the rate is right
 *   STREAM   250 and 500 kS/s without a gap. The phase of a line of the crystal shows every sample that is missing
 *   BEACON   signals of 1.3 to 4.5 ms on three Wi-Fi channels. Access points announce themselves with such ones, ten times in a second
 *   LONG     ESP32-S3 with 8 MiB of octal PSRAM: bursts go there as well, and then they are fifty times as long. 0.5 s at 16 MS/s, with a line of the crystal that shows every
 *            sample that is missing
 *   TAKE     where mobile networks send: a burst of 1.6 s into the PSRAM. Without PSRAM a stream of 6 s, which only has half of what each cell tells everybody about itself,
 *            but all the time. bench/lte_mib.py reads it
 *   SWEEP    0.26 ms at each of many frequencies, 10 MHz apart
 *   PACKET   short signals on the three channels where Bluetooth devices announce themselves
 *
 * If a switch of the transmitter is not off, or the chip gets too hot, the radio loses its power, and the program skips the rest.
 *
 * Build: make -C baremetal CHIP=s3 TARGET=ram APP=starter MAIN=../bench/firmware/radio_samples_main.c OUT=/tmp/samples EXTRA_INC="-Idrivers -Iradio" \
 *          EXTRA_SRC="drivers/crc32c.c radio/radio_math.c radio/radio_core.c radio/radio_capture.c radio/radio_stream.c radio/s3_radio_backend.c drivers/opi_psram.c"
 * For CHIP=c6: EXTRA_INC="-Ic6 -Idrivers -Iradio -DBOOT_WATCHDOG_S=300", and radio/c6_radio_backend.c instead of that of the S3. */
#include "opi_psram.h"
#include "radio_bench.h" /* with radio_internal.h, for the clock, the temperature and what the ring counts. The samples all come through ebm_radio.h */

#ifndef STREAM_MS
#define STREAM_MS 6000u
#endif
#ifndef LISTEN_MS
#define LISTEN_MS 3000u /* to each Bluetooth and Wi-Fi channel */
#endif
#ifndef SWEEP_STEP
#define SWEEP_STEP 10u
#endif
#ifndef OUTSIDE_BYTES
#define OUTSIDE_BYTES EBM_OPI_LEN
#endif

#if defined(C6)
#define BOARD   EBM_RADIO_BOARD_XIAO_C6
#define HOTTEST 73 /* the one that this was made for sits behind a sunny window and reaches 65 without doing anything */
#define BLOCK_AT 0x40830000u
#else
#define BOARD   EBM_RADIO_BOARD_UNKNOWN
#define HOTTEST 65
#define BLOCK_AT 0x3FCE0000u /* only the boot ROM used it, and nothing calls that any more */
#endif
#if defined(EBM_HOST)
static u8 block_[65536] __attribute__((aligned(4))), outside_[OUTSIDE_BYTES] __attribute__((aligned(4)));
#define BLOCK block_
#define OUTSIDE outside_
#else
#define BLOCK ((u8 *)BLOCK_AT) /* 64 KiB behind the stack that nobody else uses */
#define OUTSIDE ((u8 *)EBM_OPI_BASE)
#endif

#define FIRST   (65536u / FRAME)   /* frames that fit into the one piece of memory */
#define SLOTS   (FIRST + 92160u / FRAME) /* and into both: 68, 305 ms. The PC sometimes stops reading for longer than 100 */

static ebm_radio_t r;
static u8 second[92160] __attribute__((aligned(4)));
static const ebm_radio_piece_t memory[2] = { { BLOCK, 65536u }, { second, sizeof second } };
static const ebm_radio_piece_t *into = memory; /* where bursts go */
static u32 pieces = 2u;
#define MEMORY  (65536u + (u32)sizeof second)
static u8 *at_byte(u32 n) { const ebm_radio_piece_t *p = into; while (n >= p->bytes) n -= p++->bytes; return (u8 *)p->at + n; } /* of a burst */
static u8 *at_frame(u32 n) { n %= SLOTS; return n < FIRST ? BLOCK + n * FRAME : second + (n - FIRST) * FRAME; } /* of a stream */
static u32 box[FRAME / 4u];        /* one frame */
static u32 hot, whole = 1u, gapless = 1u, outside; /* outside: 1 if long bursts into PSRAM work, 2 if not, 0 if there is none */

/* What a burst has left in memory, from byte `from` on. Raw words become 8 bits each for I and Q, which drops the lowest 2. */
static void data(const char *name, const ebm_radio_block_t *b, u32 khz, u32 from, u32 bytes)
{
    const u32 raw = b->bits == 10u;
    u32 frame = 0u;
    text("DATA "); text(name); say("rate", b->rate_hz); say("bits", raw ? 8u : 4u); say("bytes", raw ? bytes / 2u : bytes); say("khz", khz); say_i("if_hz", b->if_hz);
    say("mirrored", (b->flags & EBM_RADIO_CONJUGATE) != 0u); say("gain", r.gain); say("clipped", b->clipped); say("antenna", r.antenna); say("first", (u32)b->first + (raw ? from / 4u : from)); /* right at 16 MS/s, and only there something is cut out */
    newline();
    flush();
    for (u32 k = 0u; k < bytes; ++frame) {
        u8 *to = (u8 *)(box + 7);
        u32 n = 0u;
        for (; n < PAYLOAD && k < bytes; k += 4u) {
            const u8 *const p = at_byte(from + k);
            if (raw) {
                const u32 v = (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16;
                to[n++] = (u8)(((v & 1023u) ^ 512u) >> 2);
                to[n++] = (u8)(((v >> 10 & 1023u) ^ 512u) >> 2);
            } else for (u32 i = 0u; i < 4u; ++i) to[n++] = p[i];
        }
        head(box, frame, raw ? 8u : 4u, n);
        write_all((const u8 *)box, 28u + n);
    }
    newline();
}

/* ---- Radio ---- */

static int alive(void) { return !hot && ebm_radio_tx_interlock_ok(&r); }

/* offset: how far the oscillator sits above, in Hz */
static int tune(u32 khz, i32 offset)
{
    if (!alive()) return 0;
    r.lo_offset_hz = offset;
    const int result = ebm_radio_tune(&r, (u64)khz * 1000u, 0);
    if (result == EBM_RADIO_HOT) hot = 1u;
    return result == EBM_RADIO_OK;
}

static int burst(u32 rate_hz, u32 bits, u32 samples, u64 when, ebm_radio_block_t *b)
{
    const ebm_radio_burst_t what = { rate_hz, bits, samples, when, into, pieces };
    const int result = ebm_radio_burst(&r, &what, b);
    if (result == EBM_RADIO_HOT) hot = 1u;
    return result;
}

/* As loud as the converter allows: so that 4 bits have something to show. */
static void fit_gain(void)
{
    static const u8 gains[] = { 76u, 72u, 68u, 64u, 60u, 56u, 50u, 44u, 36u, 28u, 20u };
    const u32 *const v = (const u32 *)(const void *)at_byte(0u);
    for (u32 g = 0u; g < sizeof gains; ++g) {
        ebm_radio_block_t b;
        u32 power = 0u;
        if (ebm_radio_set_gain(&r, gains[g]) != EBM_RADIO_OK || burst(16000000u, 10u, 1024u, 0u, &b) != EBM_RADIO_OK) return;
        for (u32 k = 0u; k < 1024u; ++k) { const i32 i = ten_bits(v[k]), q = ten_bits(v[k] >> 10); power += (u32)(i * i + q * q) >> 4; }
        if (power / 64u < 2u * 130u * 130u) return; /* 4 times this effective value is the end of the range */
    }
}

/* ---- The steps ---- */

static void about(u32 rate_hz, u32 bits, int result, const ebm_radio_block_t *b)
{
    say("rate", rate_hz); say("bits", bits); say_i("result", result); say("samples", b->samples); say("clipped", b->clipped);
    if (rate_hz <= 16000000u) { say("turns", radio_ring.turns); say("spare", radio_ring.spare_min); say("late", radio_ring.late); say("breaks", radio_ring.breaks); say("restarts", radio_ring.restarts); say("reach", radio_ring.reach_min); more('-', (i32)radio_ring.reach_max); }
    end();
}

static void bursts(void)
{
    ebm_radio_caps_t caps;
    (void)ebm_radio_caps(&caps);
    if (!tune(2239000u, 1)) { whole = 0u; return; }
    (void)ebm_radio_set_gain(&r, 66u);
    for (u32 f = 0u; f < caps.bursts; ++f)
        for (u32 timed = 0u; timed < 2u; ++timed) {
            ebm_radio_block_t b = { 0u, 0u, 0u, 0u, 0u, 0, 0u, 0u };
            const u64 when = timed ? radio_now() - r.opened + 160000u : 0u; /* in 10 ms */
            const int result = burst(caps.burst[f].rate_hz, caps.burst[f].bits, 0u, when, &b);
            const i32 off = timed ? (i32)(u32)(b.first - when) : 0;
            text("BURST"); say("timed", timed); say_i("off", off);
            about(caps.burst[f].rate_hz, caps.burst[f].bits, result, &b);
            if (result != EBM_RADIO_OK || off > 32 || off < -32) whole = 0u;
            else if (!timed) data("burst", &b, 2239000u, 0u, b.bits == 4u ? 16384u : 65536u);
        }
}

static void sweep(void)
{
#if defined(C6)
    static const u16 range[][2] = { { 735u, 765u }, { 1790u, 2920u } };
#else
    static const u16 range[][2] = { { 1850u, 2770u } };
#endif
    (void)ebm_radio_set_gain(&r, 66u);
    for (u32 k = 0u; k < sizeof range / sizeof *range; ++k)
        for (u32 mhz = range[k][0]; mhz <= range[k][1] && alive(); mhz += SWEEP_STEP) {
            ebm_radio_block_t b;
            if (tune(1000u * mhz, 1) && burst(16000000u, 10u, 4096u, 0u, &b) == EBM_RADIO_OK) data("sweep", &b, 1000u * mhz, 0u, 16384u);
        }
}

/* PSRAM is slower than the memory inside, and the CPU has to wait for it. Does it still keep up? */
static void long_bursts(void)
{
    static const u32 rates[] = { 5333333u, 8000000u, 16000000u };
    outside = 2u;
    if (!tune(2236000u, 1)) return; /* the line at 2240 MHz turns by a quarter from each raw sample to the next */
    (void)ebm_radio_set_gain(&r, 66u);
    for (u32 k = 0u; k < sizeof rates / sizeof *rates; ++k) {
        ebm_radio_block_t b = { 0u, 0u, 0u, 0u, 0u, 0, 0u, 0u };
        const int result = burst(rates[k], 4u, 0u, 0u, &b);
        text("LONG"); about(rates[k], 4u, result, &b);
        if (result != EBM_RADIO_OK) return;
        if (rates[k] == 16000000u) data("long", &b, 2236000u, 0u, b.samples);
    }
    outside = 1u;
}

/* Power of 64 raw samples in about 1 MHz around the channel. That lies a quarter of the sample rate beside the oscillator, so bringing it to 0 Hz only exchanges I and Q and
 * changes signs. It also takes away the constant part. */
static u32 in_channel(const u32 *v, int above)
{
    u32 sum = 0u;
    for (u32 n = 0u; n < 64u; n += 16u) {
        i32 i = 0, q = 0, turned_i = 0, turned_q = 0;
        for (u32 k = n; k < n + 16u; k += 4u) {
            i += ten_bits(v[k]) - ten_bits(v[k + 2u]);
            q += ten_bits(v[k] >> 10) - ten_bits(v[k + 2u] >> 10);
            turned_i += ten_bits(v[k + 1u] >> 10) - ten_bits(v[k + 3u] >> 10);
            turned_q += ten_bits(v[k + 3u]) - ten_bits(v[k + 1u]);
        }
        i += above ? turned_i : -turned_i;
        q += above ? turned_q : -turned_q;
        sum += (u32)(i * i + q * q) >> 6;
    }
    return sum;
}

/* Looks at 12,288 raw samples at a time, 0.77 ms, for something in the channel that is at least four times as strong as the quietest moment, 70 to 450 us long, and all inside. */
#define PARTS 192u /* of 64 samples, 4 us */
static void packets(u32 khz)
{
    static u32 power[PARTS];
    const u32 *const v = (const u32 *)(const void *)BLOCK;
    u32 looks = 0u, found = 0u;
    if (!tune(khz, 0)) return;
    (void)ebm_radio_set_gain(&r, 57u);
    const u64 until = radio_now() + 16000u * LISTEN_MS;
    while (radio_now() < until && found < 60u) {
        ebm_radio_block_t b;
        u32 least = ~0u, begin = PARTS;
        if (burst(16000000u, 10u, 64u * PARTS, 0u, &b) != EBM_RADIO_OK) break;
        ++looks;
        for (u32 p = 0u; p < PARTS; ++p) power[p] = in_channel(v + 64u * p, b.if_hz > 0);
        for (u32 p = 0u; p + 4u <= PARTS; p += 4u) { const u32 four = power[p] / 4u + power[p + 1u] / 4u + power[p + 2u] / 4u + power[p + 3u] / 4u; if (four < least) least = four; }
        for (u32 p = 0u; p < PARTS; ++p) {
            const int loud = power[p] > 4u * least;
            if (loud && begin == PARTS) begin = p;
            if (loud || begin == PARTS) continue;
            const u32 parts = p - begin;
            if (begin >= 4u && parts >= 18u && parts <= 112u && p + 4u <= PARTS) {
                text("PACKET"); say("khz", khz); say("us", 4u * parts); say("times_quiet", power[begin + parts / 2u] / (least / 16u + 1u)); say("ms", radio_div(b.first + 64u * begin, 16000u));
                newline();
                data("packet", &b, khz, 256u * (begin - 4u), 256u * (parts + 8u));
                ++found;
            }
            begin = PARTS;
        }
    }
    text("PACKETS"); say("khz", khz); say("looks", looks); say("found", found);
    end();
}

#define BLOCKS (MEMORY / 512u) /* of 512 samples, 32 us */
static void beacons(u32 khz)
{
    static const i8 half_steps[16] = { 1, 3, 5, 7, 9, 11, 13, 15, -15, -13, -11, -9, -7, -5, -3, -1 }; /* what 4 bits stand for */
    static u8 power_of[256];
    static u16 power[BLOCKS];
    u32 looks = 0u, found = 0u;
    for (u32 b = 0u; b < 256u; ++b) {
        const i32 i = half_steps[b & 15u], q = half_steps[b >> 4];
        power_of[b] = (u8)((u32)(i * i + q * q) / 2u);
    }
    if (!tune(khz, 1)) return;
    (void)ebm_radio_set_gain(&r, 62u);
    const u64 until = radio_now() + 16000u * LISTEN_MS;
    while (radio_now() < until && found < 16u) {
        ebm_radio_block_t b;
        u32 least = ~0u, begin = BLOCKS, quiet = 0u;
        if (burst(16000000u, 4u, 0u, 0u, &b) != EBM_RADIO_OK) break;
        ++looks;
        for (u32 p = 0u; p < BLOCKS; ++p) {
            u32 sum = 0u;
            i32 i = 0, q = 0;
            for (u32 k = 0u; k < 512u; k += 16u) {
                const u8 *const v = at_byte(512u * p + k);
                for (u32 n = 0u; n < 4u; ++n) { sum += power_of[v[n]]; i += half_steps[v[n] & 15u]; q += half_steps[v[n] >> 4]; }
            }
            sum -= (u32)(i * i + q * q) / 256u; /* without the receiver's own constant part. It wanders, and on an ESP32-C6 that looked like 47 signals */
            power[p] = (u16)sum;
            if (p && (sum + power[p - 1u]) / 2u < least) least = (sum + power[p - 1u]) / 2u;
        }
        for (u32 p = 0u; p < BLOCKS && found < 16u; ++p) {
            const int loud = power[p] > 3u * least;
            if (loud && begin == BLOCKS) begin = p;
            quiet = loud ? 0u : quiet + 1u;
            if (begin == BLOCKS || quiet < 2u) continue; /* one quiet moment can be inside */
            const u32 parts = p - 1u - begin;
            if (begin >= 2u && parts >= 40u && parts <= 140u) {
                data("beacon", &b, khz, 512u * (begin - 2u), 512u * (parts + 4u));
                ++found;
            }
            begin = BLOCKS;
        }
    }
    text("BEACONS"); say("khz", khz); say("looks", looks); say("found", found);
    end();
}

/* ---- Streams ---- */

static struct { u32 in, out, at, most, since; } fifo; /* frames that came and went, bytes of the next one that are sent, the most that ever waited, and the last packet */

/* The driver calls this every few microseconds. One packet is on its way for about 50, so before that there is no need to ask the port. */
static void pump(void *context)
{
    (void)context;
    if (cycles() - fifo.since < 45u * CPU_MHZ || fifo.in == fifo.out || !room()) return;
    fifo.since = cycles();
    packet(at_frame(fifo.out) + fifo.at, PACKET);
    fifo.at += PACKET;
    if (fifo.at == FRAME) { fifo.at = 0u; ++fifo.out; }
}

/* What is tuned already, at 4 MHz beside the oscillator. */
static void stream(const char *name, u32 khz, u32 rate_hz, u32 bits)
{
    const u32 frames = STREAM_MS * 500u / PAYLOAD, ticks = 16000000u / rate_hz; /* both formats make 500 bytes in a millisecond */
    u32 done = 0u, dropped = 0u, clipped = 0u, jumps = 0u;
    u64 lost = 0u, next = 0u;
    ebm_radio_block_t b;
    text("DATA "); text(name); say("rate", rate_hz); say("bits", bits); say("bytes", frames * PAYLOAD); say("khz", khz); say_i("if_hz", 0); say("mirrored", 0u); say("gain", r.gain); say("clipped", 0u);
    say("antenna", r.antenna); say("first", 0u);
    newline();
    flush();
    fifo.in = fifo.out = fifo.at = fifo.most = 0u;
    r.service = pump;
    int result = ebm_radio_stream_start(&r, rate_hz, bits);
    while (result >= 0 && done < frames) {
        const u32 waiting = fifo.in - fifo.out;
        u32 *const h = waiting == SLOTS ? box : (u32 *)(void *)at_frame(fifo.in);
        for (u32 n = 0u; n < PAYLOAD && (result = ebm_radio_stream_read(&r, (u8 *)(h + 7) + n, PAYLOAD - n < 320u ? PAYLOAD - n : 320u, 20000u, &b)) > 0; n += (u32)result) {
            jumps += next && b.first != next;
            next = b.first + b.samples * ticks;
            lost += b.lost;
            clipped += b.clipped;
        }
        if (result <= 0) break;
        head(h, done++, bits, PAYLOAD);
        if (waiting > fifo.most) fifo.most = waiting;
        if (waiting == SLOTS) ++dropped; else ++fifo.in;
    }
    if (result == EBM_RADIO_HOT) hot = 1u;
    const u32 spare = radio_ring.spare_min;
    int stopped = ebm_radio_stream_stop(&r);
    if (result <= 0) stopped = result;
    r.service = 0;
    for (const u32 t = cycles(); fifo.in != fifo.out && cycles() - t < CPU_MHZ * 5000000u;) pump(0);
    newline();
    text("STREAM"); say("khz", khz); say("rate", rate_hz); say("bits", bits); say_i("result", stopped); say("frames", done); say("of", frames); say("dropped", dropped); say("lost", (u32)lost); say("jumps", jumps);
    say("clipped", clipped); say("waited", fifo.most); say("turns", radio_ring.turns); say("spare", spare); say("late", radio_ring.late); say("breaks", radio_ring.breaks); say("restarts", radio_ring.restarts); say("reach", radio_ring.reach_min); more('-', (i32)radio_ring.reach_max);
    end();
    if (stopped != EBM_RADIO_OK || done != frames || dropped || lost || jumps) gapless = 0u;
}

/* ---- Mobile networks ---- */

static void take(u32 khz, int there)
{
    ebm_radio_block_t b;
    if (!tune(khz, there ? 1 : 0)) return;
    fit_gain();
    if (!there) {
        (void)ebm_radio_set_gain(&r, r.gain - 8u); /* the filters of a stream can only take half the range of the converter */
        stream("take", khz, 500000u, 4u);
        return;
    }
    const int result = burst(5333333u, 4u, 0u, 0u, &b);
    if (result == EBM_RADIO_OK) data("take", &b, khz, 0u, b.samples); /* a byte each */
    else { text("TAKE"); say("khz", khz); say_i("result", result); end(); whole = 0u; }
}

static void takes(void)
{
    static const ebm_radio_piece_t psram = { OUTSIDE, OUTSIDE_BYTES };
    static const u32 cells[] = { /* carriers of LTE. Our ESP32-C5 has read the first four */
        2120000u, 2147500u, 2172500u, 2355000u, 1992500u, 2130000u, 2132500u, 2135000u, 2160000u, 2162500u,
#if defined(C6)
        751000u, 763000u, 739000u, /* were reported where the ESP32-C6 stands */
#endif
    };
    const int tried = alive(), there = tried && ebm_opi_map_80mhz(0);
    if (there) {
        into = &psram;
        pieces = 1u;
        long_bursts();
    }
    for (u32 k = 0u; k < sizeof cells / sizeof *cells; ++k) take(cells[k], there);
    into = memory;
    pieces = 2u;
    if (tried) (void)ebm_opi_safe_handoff(0, 0); /* as the board's own firmware expects it, and also if it did not work: the PSRAM keeps its settings through a reset */
}

int main(void)
{
    watchdog();
    (void)ebm_radio_close(&r);
    send_log();
    ebm_crc32c_init();
    r.board = BOARD;
    r.antenna = BOARD == EBM_RADIO_BOARD_UNKNOWN ? 0u : 1u;
    r.temp_limit_c = HOTTEST;
    const int opened = ebm_radio_open(&r);
    const u64 t = radio_now();
    hot = opened == EBM_RADIO_HOT;
    text("RADIO_SAMPLES"); say("version", 7u); say("cpu_mhz", CPU_MHZ); say_i("open", opened); say_i("temp_c_x100", radio_temp_now(&r)); say("hottest", HOTTEST);
    end();

    bursts(); /* what matters most comes first, because the chip gets warmer and warmer */
    if (tune(2239950u, 0) && ebm_radio_set_gain(&r, 57u) == EBM_RADIO_OK) { /* then the line at 2240 MHz is 50 kHz above the middle */
        stream("stream", 2239950u, 250000u, 8u);
        stream("stream", 2239950u, 500000u, 4u);
    } else gapless = 0u;
    beacons(2412000u);
    beacons(2437000u);
    beacons(2462000u);
    takes();
    sweep();
    packets(2402000u);
    packets(2426000u);
    packets(2480000u);

    const u32 off = (u32)alive(), checks = r.tx_checks, failures = r.tx_failures;
    (void)ebm_radio_close(&r);
    text("VERDICT"); say("tx_off", off); say("tx_checks", checks); say("tx_failures", failures); say("bursts", whole); say("streams", gapless); say("psram", outside); say("hot", hot);
    say_i("temp_c_x100", radio_temp_now(&r)); say("ms", radio_div(radio_now() - t, 16000u));
    end();
    line("DONE", r.temp_raw);
    return 0;
}
