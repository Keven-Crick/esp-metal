/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* How fast the software radio runs on a chip. No radio is involved: the signal is computed.
 *   DECIM   cycles per input sample of dsp/sdr_decim.c, for every rate and both input formats: in plain C, and on the ESP32-S3
 *           also with vector instructions
 *   PLAN    dsp/harmonic_sdr.c: tunings for a few frequencies, and an image removed from a pair of spectra
 *   STREAM  an FM station at 8 or 16 MS/s, decimated and sent as unsigned 8-bit I/Q in EBM1 frames: as fast as the PC takes
 *           them, and in real time, where samples get lost if the chip or the PC is too slow. At 500 kS/s that is expected: it
 *           takes 1014 KB/s on the wire, and the most that an ESP32-S3 has reached here is 943
 * Apart from the times, every chip and a PC give the same results. ok=1 means that their CRC-32C is the known one.
 *
 * Send one ASCII G to start. If rtl_tcp commands follow at once, the station is sent in real time instead, until the PC stops
 * reading, and the commands tune it. This is how host/sdr_bridge.py uses the program.
 * tests/test_multiband_sdr.c runs this file on a PC. */
#if defined(C3)
#define PORT 0x60043000u
#elif defined(C5) || defined(C6)
#define PORT 0x6000f000u
#else
#define PORT 0x60038000u
#endif
#if defined(S3)
#include "usb_packets.h"
#else /* the same port at another address than usb_packets.c expects */
#define EBM_REG(a) (*(volatile u32 *)((a) - 0x60038000u + PORT))
#include "../drivers/usb_packets.c"
#endif
#include "crc32c.h"
#include "harmonic_sdr.h"
#include "pie_kernels.h"
#include "sdr_decim.h"

#if defined(S3)
#define VECTORS 1u /* the decimator has them, so it is fast enough to look at the port every few microseconds */
#else
#define VECTORS 0u
#endif

#if defined(EBM_HOST)
u32 ebm_host_ready(void);
i32 ebm_host_input(void);
#define FREE()  ebm_host_ready()
#define INPUT() ebm_host_input()
#else
#define FREE()  (REG(PORT + 4u) & 2u) /* the PC has taken the last packet */
#define INPUT() (REG(PORT + 4u) & 4u ? (i32)(REG(PORT) & 255u) : -1)
#endif

#define ALIGN16 __attribute__((aligned(16)))
#define SAMPLES 12800u     /* one period of the signal: whole blocks at every rate */
#define CHUNK   320u       /* the most input samples between two looks at the port */
#define FRAME   994u       /* complex samples. With the header that fills 32 packets */
#define BYTES   (28u + 2u * FRAME)
#define SLOTS   8u         /* frames in memory. Up to 7 can wait for the PC */
#define BINS    1024u
#define LATE_US 4000u      /* what a receiver with 64 KB of buffers could bridge at 16 MS/s */
#define STATION 100000000u /* where a client finds the station */

static u8 g_in[SAMPLES] ALIGN16;
static i16 g_iq[2u * (SAMPLES / 16u + EBM_SDR_BURST)];
static ebm_sdr_decim_t g_decim;
static union {
    u8 frame[SLOTS][BYTES];
    u32 power[3][BINS];
} g_buffer ALIGN16;

static u32 noise(void)
{
    static u32 x = 1u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

static void value(const char *name, u32 v)
{
    text(name);
    number(v);
}

/* v / 1000 with three digits after the point */
static void thousandths(const char *name, u32 v)
{
    value(name, v / 1000u);
    put('.');
    put((u8)('0' + v / 100u % 10u));
    put((u8)('0' + v / 10u % 10u));
    put((u8)('0' + v % 10u));
}

static u32 result(u32 ok)
{
    value(" ok=", ok);
    newline();
    return ok;
}

/* ---- Decimation ---- */

static u32 decimate_all(void)
{
    static const u32 k_by[7] = { 16u, 20u, 32u, 40u, 64u, 80u, 160u };
    static const u32 k_crc[2][7] = {
        { 0x63f81c77u, 0xa534dab0u, 0xabaf82ddu, 0xb69d86d9u, 0x5e780cafu, 0xb947eec8u, 0xfe315632u },
        { 0x6c27a78eu, 0xaa24d2aau, 0xe060c17au, 0x1490f20au, 0x2c560e20u, 0xa0332c4au, 0xeb0d47a8u },
    };
    u32 all = 1u;
    for (u32 n = 0u; n < SAMPLES; ++n) g_in[n] = (u8)(noise() >> 8);
    for (u32 fmt = EBM_SDR_PACK4; fmt <= EBM_SDR_CS8; ++fmt)
        for (u32 rate = 0u; rate < 7u; ++rate) {
            u32 ok = 1u;
            value("DECIM by=", k_by[rate]);
            text(fmt ? " cs8" : " pack4");
            for (u32 pie = 0u; pie <= VECTORS; ++pie) {
                u32 made = 0u, spent = 0u;
                ok &= (u32)ebm_sdr_decim_init(&g_decim, 1000u * k_by[rate], 1000u, fmt, 3u);
                for (u32 half = 0u; half < 2u; ++half) { /* as 8-bit samples, the same bytes twice */
                    const u8 *in = g_in + (fmt ? 0u : half * SAMPLES / 2u);
                    const u32 start = cycles();
                    made += (pie ? ebm_pie_sdr_decim : ebm_c99_sdr_decim)(&g_decim, in, SAMPLES / 2u, g_iq + 2u * made);
                    spent += cycles() - start;
                }
                thousandths(pie ? " pie=" : " c=", spent * 10u / (SAMPLES / 100u));
                ok &= made == SAMPLES / k_by[rate] && ~ebm_crc32c(~0u, (const u8 *)g_iq, 4u * made) == k_crc[fmt][rate];
            }
            all &= result(ok);
        }
    return all;
}

/* ---- Harmonics ---- */

static u32 plan_all(void)
{
    static const struct { u32 tuner, khz, span; } k_wanted[9] = {
        { EBM_TUNER_C6, 403500u, 200000u },      { EBM_TUNER_S3, 812500u, 25000u },     { EBM_TUNER_S3, 1090000u, 2000000u },
        { EBM_TUNER_C6, 1227600u, 1000000u },    { EBM_TUNER_C6, 2025000u, 12500u },    { EBM_TUNER_C5_2G4, 4460000u, 500000u },
        { EBM_TUNER_C5_2G4, 7300000u, 100000u }, { EBM_TUNER_C5_5G, 868300u, 125000u }, { EBM_TUNER_C6, 2442000u, 1000000u }
    };
    enum { WANTED = 330, IMAGE = 300, RATE = 16000000 };
    ebm_harmonic_plan_t p = { 0, { 0u, 0u }, { 0, 0 }, 0u };
    u32 crc = ~0u, planning = 0u, most = 0u;
    for (u32 n = 0u; n < 9u; ++n) {
        const u32 start = cycles();
        const u32 found = (u32)ebm_harmonic_plan(&ebm_tuners[k_wanted[n].tuner], k_wanted[n].khz * 1000ull, k_wanted[n].span, &p);
        planning += cycles() - start;
        const u32 words[9] = { found, (u32)p.k, (u32)p.pll[0], (u32)(p.pll[0] >> 32), (u32)p.pll[1], (u32)(p.pll[1] >> 32),
                               (u32)p.at[0], (u32)p.at[1], p.apart };
        crc = ebm_crc32c(crc, (const u8 *)words, sizeof words);
    }

    /* The spectra of the last plan: a line that comes in as wanted, and one ten times stronger through 5/6. */
    u32 *first = g_buffer.power[0], *second = g_buffer.power[1], *out = g_buffer.power[2];
    const i32 move = ebm_harmonic_shift(&p, p.k, BINS, RATE), other = ebm_harmonic_shift(&p, 5, BINS, RATE);
    for (u32 b = 0u; b < BINS; ++b) {
        first[b] = noise() >> 20;
        second[b] = noise() >> 20;
    }
    first[WANTED] = second[(u32)(WANTED + move) % BINS] = 1000000u;
    first[IMAGE] = second[(u32)(IMAGE + other) % BINS] = 10000000u;
    const u32 start = cycles();
    ebm_harmonic_keep(first, second, out, BINS, move);
    const u32 keeping = cycles() - start;
    for (u32 b = 1u; b < BINS; ++b) if (out[b] > out[most]) most = b;
    crc = ebm_crc32c(crc, (const u8 *)out, 4u * BINS);
    value("PLAN cycles=", planning / 9u);
    thousandths(" keep=", keeping * 125u / 128u); /* per bin */
    return result(most == WANTED && ebm_harmonic_of(&p, first, second, BINS, RATE, WANTED) == p.k &&
                  ebm_harmonic_of(&p, first, second, BINS, RATE, IMAGE) == 5 && ~crc == 0x9d9c50e1u);
}

/* ---- Streaming ---- */

/* 32768 * sin(2 pi * phase / 2^32), off by 5 at most */
static i32 sine(u32 phase)
{
    i32 x = (i32)phase >> 15; /* 32768 is a quarter turn */
    if (x > 32768) x = 65536 - x;
    if (x < -32768) x = -65536 - x;
    const i32 y = x * x >> 15;
    return x * (51466 - (y * (21077 - (y * 2383 >> 15)) >> 15)) >> 15;
}

/* One step is 1/SAMPLES of the sample rate, 1250 Hz at 16 MS/s. The station is this many steps from the middle. Its tone has a
 * frequency of one step and a deviation of two. Out of reach it is silent. */
static void station(i32 steps)
{
    const i32 far = (i32)SAMPLES / 2 - 4;
    for (u32 n = 0u; n < SAMPLES; ++n) {
        const u32 turn = n * 335544u + n * 8u / 25u; /* 2^32 * n / SAMPLES */
        const u32 phase = (u32)steps * turn + (u32)sine(turn) * 41722u;
        const i32 i = (sine(phase + (1u << 30)) * 7 + 16384) >> 15, q = (sine(phase) * 7 + 16384) >> 15;
        g_in[n] = steps < -far || steps > far ? 0u : (u8)((i & 15) | (q & 15) << 4);
    }
}

static struct { u32 hz, rate, gain; } g_tuned = { STATION, 250000u, 0u };

/* Takes the next byte of an rtl_tcp command, or -1 if there is none: a number, then a value with its high byte first. Returns 1
 * when one is complete. */
static u32 command_byte(i32 b)
{
    static u32 have, id, v, last;
    if (b < 0) {
        if (cycles() - last > 100000u * CPU_MHZ) have = 0u; /* the rest of this one will not come */
        return 0u;
    }
    last = cycles();
    if (!have) {
        id = (u32)b;
        have = b != 'G'; /* a PC that connects again starts with one */
        return 0u;
    }
    v = v << 8 | (u32)b;
    if (++have < 5u) return 0u;
    have = 0u;
    if (id == 1u) g_tuned.hz = v;
    if (id == 2u && ebm_sdr_decim_init(&g_decim, 16000000u, v, EBM_SDR_PACK4, 0u)) g_tuned.rate = v;
    if (id == 4u) g_tuned.gain = v / 60u > 6u ? 6u : v / 60u; /* from 0.1 dB to steps of 6 dB */
    return 1u;
}

static struct {
    u32 at, fill, crc, made, seq, lost;
    u32 begun;        /* when the first sample of the open frame was due */
    u32 sent, packet; /* frames that the port has got, and packets of the next one */
    u32 taken, us;    /* when it got the last packet, and how long the whole stream took */
} g_work;

/* Load the next packet if the PC has taken the last one. Returns 1 if it did.
 *
 * A packet has to be ready 12 us after the PC has taken the one before, or the PC can stay away for half a millisecond
 * (usb_packets.h). Loading takes 4 of these, so no other work should take longer than 8. */
static u32 feed_port(void)
{
    if (g_work.sent == g_work.made || !FREE()) return 0u;
    (void)ebm_usb_write(g_buffer.frame[g_work.sent % SLOTS] + g_work.packet * EBM_USB_PACKET, EBM_USB_PACKET, 0);
    g_work.taken = cycles();
    if (++g_work.packet == BYTES / EBM_USB_PACKET) {
        g_work.packet = 0u;
        ++g_work.sent;
    }
    return 1u;
}

/* Decimate the next samples of the signal into the frames. */
static void produce(u32 samples, u32 frame_time)
{
    static i16 iq[2u * (CHUNK / 16u + EBM_SDR_BURST)];
    const u32 n = ebm_pie_sdr_decim(&g_decim, g_in + g_work.at, samples, iq);
    g_work.at += samples;
    if (g_work.at == SAMPLES) g_work.at = 0u;
    if (VECTORS) (void)feed_port(); /* the rest takes long enough to look at the port in between */
    for (u32 done = 0u; done < n;) {
        u8 *frame = g_buffer.frame[g_work.made % SLOTS], *to = frame + 28u + 2u * g_work.fill;
        const u32 room = FRAME - g_work.fill, k = n - done < room ? n - done : room;
        if (!g_work.fill) g_work.crc = ebm_sdr_open(frame, g_work.seq, FRAME, 1);
        ebm_sdr_u8(iq + 2u * done, to, k);
        g_work.crc = ebm_crc32c(g_work.crc, to, 2u * k);
        g_work.fill += k;
        done += k;
        if (g_work.fill == FRAME) {
            ebm_sdr_seal(frame, g_work.crc);
            g_work.fill = 0u;
            g_work.begun += frame_time;
            ++g_work.made;
            ++g_work.seq;
        }
    }
}

/* Send this many frames of the signal. In real time, it arrives at its own pace and does not wait. Returns 1 when the PC has
 * all of them, or 0 if for 10 seconds it took none or none was ready. With live, a command from the PC ends it early.
 *
 * With vector instructions the decimator gets the input for 4 outputs at a time, and is done with it soon enough for the port.
 * Plain C takes longer in any case, and shorter steps would only cost it more. */
static u32 stream(u32 mhz, u32 rate, u32 gain, u32 frames, u32 real_time, u32 live)
{
    (void)ebm_sdr_decim_init(&g_decim, mhz * 1000000u, rate, EBM_SDR_PACK4, gain);
    const u32 step = VECTORS && 16u * g_decim.r < CHUNK ? 16u * g_decim.r : CHUNK;
    const u32 pace = step / mhz * CPU_MHZ, frame_time = FRAME * 1000u * CPU_MHZ / (rate / 1000u), second = 1000000u * CPU_MHZ;
    const u32 start = cycles();
    u32 due = start, checked = start, seconds = 0u, all = 1u;
    g_work.at = g_work.fill = g_work.made = g_work.lost = g_work.sent = g_work.packet = 0u;
    g_work.begun = g_work.taken = start;
    while (g_work.sent < frames) {
        const u32 now = cycles();
        if (feed_port()) continue;
        if (live && command_byte(INPUT())) {
            live = 0u;
            frames = g_work.made;
        } else if (now - checked >= second) {
            (void)temperature(); /* stops the program if the chip gets too hot */
            checked += second;
            ++seconds;
        } else if (real_time && g_work.made < frames && (i32)(now - due) > (i32)(LATE_US * CPU_MHZ)) {
            /* Go on with a frame that begins later. The numbers left out tell the PC how much is missing. This has to go on while
             * all frames wait for the PC, or due falls behind by more than 32 bits of cycles can tell. */
            for (; (i32)(now - g_work.begun) >= 0; g_work.begun += frame_time, ++g_work.seq) ++g_work.lost;
            (void)ebm_sdr_decim_init(&g_decim, mhz * 1000000u, rate, EBM_SDR_PACK4, gain);
            g_work.fill = 0u;
            due = g_work.begun;
        } else if (g_work.made < frames && g_work.made + 1u - g_work.sent < SLOTS && (!real_time || (i32)(now - due) >= 0)) {
            due += pace;
            produce(step, frame_time);
        } else if (now - g_work.taken > EBM_USB_PATIENCE_S * second) {
            all = 0u;
            break;
        }
    }
    if (all) all = (u32)ebm_usb_drain();
    g_work.us = seconds * 1000000u + (cycles() - checked) / CPU_MHZ;
    return all;
}

static void stream_once(u32 mhz, u32 rate, u32 real_time)
{
    static u8 end[53];
    value("\nSTREAM in=", mhz * 1000000u);
    value(" out=", rate);
    value(" real_time=", real_time);
    newline();
    g_work.seq = 0u;
    const u32 ok = stream(mhz, rate, 0u, rate / FRAME, real_time, 0u) && !g_work.lost; /* one second */
    ebm_sdr_close(end, g_work.seq, g_work.lost, (u64)g_work.seq * FRAME, (int)ok);
    (void)ebm_usb_write(end, sizeof end, 1);
    value("\nSENT samples=", g_work.sent * FRAME);
    value(" us=", g_work.us);
    value(" lost=", g_work.lost); /* frames, in real time */
    (void)result(ok);
}

/* Returns when G has come alone. If commands follow, it first serves them for as long as the PC reads. */
static void wait_for_start(void)
{
    for (;;) {
#if defined(C6)
        while (INPUT() != 'G') {} /* its command() gives up after 10 seconds */
#else
        command('G');
#endif
        send_log();
        const u32 start = cycles();
        i32 b;
        while ((b = INPUT()) < 0) if (cycles() - start > 50000u * CPU_MHZ) return;
        (void)command_byte(b);
        do {
            station((i32)(STATION - g_tuned.hz) / 1250);
        } while (stream(16u, g_tuned.rate, g_tuned.gain, ~0u, 1u, 1u));
    }
}

int main(void)
{
    static const u32 k_rates[4] = { 100000u, 250000u, 400000u, 500000u };
    ebm_crc32c_init();
    ebm_pie_dsp_enable();
    wait_for_start();
    line("tsens_start", temperature());
    u32 ok = decimate_all();
    ok &= plan_all();
    line("results_ok", ok);
    station(20);
    for (u32 n = 0u; n < 16u; ++n) stream_once(n & 1u ? 8u : 16u, k_rates[n / 4u], n >> 1 & 1u);
    line("DONE", temperature());
    return 0;
}
