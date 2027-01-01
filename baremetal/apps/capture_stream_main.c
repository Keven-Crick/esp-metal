/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Benchmark of lossless capture on the ESP32-S3, from samples in memory to bytes taken by the USB host.
 * It compares the original send path with buffered USB writes, with a table CRC, with both, and with
 * drivers/capture_stream.c, which adds the fast encoder. Every capture is a complete EBM1 stream.
 * Send one ASCII G within 10 seconds to start. tests/capture_report.py checks a recorded run and prints the
 * tables. */
#include "capture_stream.h"
#include "codec_pie_s3.h"
#include "crc32c.h"
#include "ebm_telemetry.h"
#include "usb_packets.h"

#define ALIGN16   __attribute__((aligned(16)))
#define N         512u  /* samples per frame */
#define SUSTAINED 1024u /* frames per capture when paths are compared */
#define LONG      8192u /* frames in the long capture */
#define REPS      16u
#define SINGLES   64u

/* The original path is ebm_encode_pie, ebm_stream_emit_encoded and put(). */
enum { ORIGINAL, FAST_USB, FAST_CRC, FAST_BOTH, CAPTURE };

/* 0 ADC step, 1 smooth I/Q, 2 square wave, 3 rail to rail, 4 to 7 one longer ADC capture. */
static i16 g_x[8][N] ALIGN16;
static const struct { u32 first, blocks; } k_stream[6] = {
    { 0u, 1u }, { 1u, 1u }, { 2u, 1u }, { 3u, 1u }, { 4u, 4u }, { 0u, 8u } /* all of them in turn */
};
static u32 g_u[N] ALIGN16;
static u8 g_old[2048] ALIGN16, g_new[2048] ALIGN16;

/* The fields of the writer in usb/src/iq_codec_rice.c. */
typedef struct { u32 *p, *end, acc, pos; } writer_t;
int rice_predict_only(const i16 *x, u32 groups, u32 lanes, writer_t *w);
int rice_predict_and_choose(const i16 *x, u32 groups, u32 lanes, writer_t *w);

static u32 lanes_of(u32 b)
{
    return b == 1u ? 2u : 1u;
}

/* ---- Samples ---- */

enum { DOWN = 28, UP = 27, MIDDLE = 0 };

/* ADC1 channel 0 (GPIO1) at 50 kS/s through GDMA. Only the internal weak pulls move the pin. */
static void pull(u32 where)
{
    EBM_REG(0x60008488u) = EBM_BIT(19) | (where == MIDDLE ? EBM_BIT(UP) | EBM_BIT(DOWN) : EBM_BIT(where));
    ebm_memw();
}

/* One pull setting per 256 samples. Returns the number of missing or mislabelled samples. */
static u32 adc_capture(i16 *out, const u8 *pulls, u32 parts)
{
    static u32 words[9u * 256u] ALIGN16;
    static struct { volatile u32 status; u32 buffer, next; } d[9] ALIGN16;
    u32 pad = EBM_REG(0x60009008u), rtc = EBM_REG(0x60008488u), bad = 0u, done = 0u;

    EBM_REG(0x600c0018u) |= EBM_BIT(28);
    EBM_REG(0x600c001cu) |= EBM_BIT(6);
    EBM_REG(0x600c0020u) |= EBM_BIT(28); EBM_REG(0x600c0020u) &= ~EBM_BIT(28);
    EBM_REG(0x600c0024u) |= EBM_BIT(6);  EBM_REG(0x600c0024u) &= ~EBM_BIT(6);
    EBM_REG(0x6003f3c8u) |= EBM_BIT(4);
    EBM_REG(0x60008034u) |= EBM_BIT(22);
    EBM_REG(0x6000e044u) &= ~EBM_BIT(18);
    EBM_REG(0x6000e048u) |= EBM_BIT(16);
    EBM_REG(0x60008904u) |= EBM_BIT(30);
    EBM_REG(0x6000883cu) |= 3u << 29;
    EBM_REG(0x60008810u) |= EBM_BIT(31);
    EBM_REG(0x6000880cu) |= EBM_BIT(31) | EBM_BIT(18);
    EBM_REG(0x60040004u) &= ~EBM_BIT(24);
    EBM_REG(0x6004006cu) &= ~EBM_BIT(31);
    EBM_REG(0x60040070u) = (2u << 21) | EBM_BIT(20) | (1u << 8) | 15u;
    EBM_REG(0x6004000cu) = (100u << 16) | (8u << 8) | 5u;
    EBM_REG(0x60004028u) = EBM_BIT(1); /* never drive the pin */
    EBM_REG(0x60009008u) = EBM_BIT(12);
    pull(pulls[0]);
    delay_us(1500u);

    for (u32 i = 0u; i < (parts + 1u) * 256u; ++i) words[i] = 0xdeadbeefu;
    for (u32 i = 0u; i <= parts; ++i) {
        d[i].buffer = (u32)(uptr)&words[i * 256u];
        d[i].next = i == parts ? 0u : (u32)(uptr)&d[i + 1u];
        d[i].status = EBM_BIT(31) | 1024u;
    }
    EBM_REG(0x6003f000u) = 13u; EBM_REG(0x6003f000u) = 12u;
    EBM_REG(0x6003f004u) = EBM_BIT(12);
    EBM_REG(0x6003f048u) = 8u;
    EBM_REG(0x6003f014u) = 0x1fffu;
    EBM_REG(0x60040000u) = (1u << 30) | (3u << 27) | (1u << 7) | EBM_BIT(6);
    EBM_REG(0x60040018u) = 3u << 18;
    EBM_REG(0x60040000u) |= EBM_BIT(23); EBM_REG(0x60040000u) &= ~EBM_BIT(23);
    EBM_REG(0x60040004u) = (50u << 12) | EBM_BIT(11);
    EBM_REG(0x6004006cu) = EBM_BIT(30) | 256u;
    EBM_REG(0x6004006cu) = 256u;
    ebm_memw();
    EBM_REG(0x6003f020u) = ((u32)(uptr)d & 0xfffffu) | EBM_BIT(22);
    EBM_REG(0x6004006cu) = EBM_BIT(31) | 256u;
    u32 t0 = cycles();
    EBM_REG(0x60040004u) |= EBM_BIT(24);
    while (done < parts && cycles() - t0 < 200000u * CPU_MHZ)
        if (!(d[done].status & EBM_BIT(31)) && ++done < parts) pull(pulls[done]);

    EBM_REG(0x60040004u) &= ~EBM_BIT(24);
    delay_us(30u);
    EBM_REG(0x6004006cu) &= ~EBM_BIT(31);
    EBM_REG(0x6004006cu) |= EBM_BIT(30); EBM_REG(0x6004006cu) &= ~EBM_BIT(30);
    EBM_REG(0x6003f020u) |= EBM_BIT(21);
    EBM_REG(0x60040000u) &= ~(3u << 27);
    EBM_REG(0x6000883cu) &= ~(3u << 29);
    EBM_REG(0x60008488u) = rtc;
    EBM_REG(0x60009008u) = pad;
    ebm_memw();
    for (u32 i = 0u; i < parts * 256u; ++i) {
        bad += words[i] == 0xdeadbeefu || (words[i] >> 13 & 0x1fu) != 0u;
        out[i] = (i16)(words[i] & 0xfffu);
    }
    return bad;
}

static i16 wave32(u32 a)
{
    static const i16 t[9] = { 0, 25, 49, 71, 90, 106, 117, 125, 127 };
    u32 i = a & 15u;
    i16 v = t[i > 8u ? 16u - i : i];
    return (a & 16u) ? (i16)-v : v;
}

/* ---- Is the new encoder still the old one? ---- */

static u32 differs(u32 lanes, const i16 *x, u32 n)
{
    u8 clip;
    u32 want = (u32)ebm_encode_pie(EBM_DELTA_RICE, lanes, x, n, g_old, sizeof g_old, &clip);
    u32 got = (u32)ebm_rice_encode(lanes, x, n, g_new, sizeof g_new), bad = want != got || !want;
    for (u32 i = 0u; i < want; ++i) bad |= g_old[i] != g_new[i];
    return bad;
}

static void compare_encoders(void)
{
    static i16 x[N] ALIGN16;
    u32 bad = 0u, s = 1u;
    for (u32 b = 0u; b < 8u; ++b) bad += differs(lanes_of(b), g_x[b], N);
    line("streams_differ", bad);
    bad = 0u;
    for (u32 round = 0u; round < 2000u; ++round) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        u32 r = s, n = 2u + (r >> 8 & 0x1feu), shift = r & 15u;
        for (u32 i = 0u; i < n; ++i) {
            s ^= s << 13; s ^= s >> 17; s ^= s << 5;
            x[i] = (r & 0x30u) == 0x30u ? ((s & 1u) ? 32767 : -32768) : (i16)((i16)s >> shift);
        }
        bad += differs(1u + (r >> 6 & 1u), x, n);
    }
    line("random_differ", bad); /* of 2,000 */
}

/* ---- Time per stage, for one frame of each of the first four streams: 2,048 samples ---- */

/* The part of ebm_rice between the predictor and the bit writer. */
static __attribute__((noinline)) u32 choose_k(const u32 *u)
{
    u32 sum = 0u, k = 0u;
    for (u32 j = 0u; j < 32u; ++j) sum += u[j];
    for (u32 mean = sum >> 5; mean > 1u; mean >>= 1) k++;
    return k;
}

static void stages(void)
{
    static const char *const names[12] = {
        "old_predict", "old_choose", "old_encode", "old_crc_rice", "old_crc_raw", "old_load",
        "new_predict", "new_choose", "new_encode", "new_crc_rice", "new_crc_raw", "new_load"
    };
    u32 v[12] = { 0u }, t0;
    u8 clip;
#define TIME(i, work) do { t0 = cycles(); work; v[i] += cycles() - t0; } while (0)
    for (u32 r = 0u; r < REPS; ++r) {
        for (u32 b = 0u; b < 4u; ++b) {
            const i16 *x = g_x[b];
            const u8 *raw = (const u8 *)x;
            u32 lanes = lanes_of(b), bytes = 0u;
            writer_t w = { (u32 *)(void *)g_new, (u32 *)(void *)(g_new + sizeof g_new), 0u, 0u };
            TIME(0, for (u32 i = 0u; i < N; i += 32u) ebm_delta_zigzag_pie(x, i, 32u, lanes, g_u + i));
            TIME(1, for (u32 i = 0u; i < N; i += 32u) (void)choose_k(g_u + i));
            TIME(2, bytes = (u32)ebm_encode_pie(EBM_DELTA_RICE, lanes, x, N, g_old, sizeof g_old, &clip));
            TIME(3, (void)ebm_crc32c_update(ebm_crc32c_update(0xffffffffu, raw, 24u), g_old, bytes));
            TIME(4, (void)ebm_crc32c_update(ebm_crc32c_update(0xffffffffu, raw, 24u), raw, 2u * N));
            TIME(6, (void)rice_predict_only(x, N / 32u, lanes, &w));
            TIME(7, (void)rice_predict_and_choose(x, N / 32u, lanes, &w)); /* includes prediction */
            TIME(8, bytes = (u32)ebm_rice_encode(lanes, x, N, g_new, sizeof g_new));
            TIME(9, (void)ebm_crc32c(ebm_crc32c(0xffffffffu, raw, 24u), g_new, bytes));
            TIME(10, (void)ebm_crc32c(ebm_crc32c(0xffffffffu, raw, 24u), raw, 2u * N));
        }
        /* Load one packet into an empty port: 60 bytes through put(), 63 bytes with ebm_usb_write. */
        (void)ebm_usb_drain();
        TIME(5, for (u32 i = 0u; i < 60u; ++i) ebm_serial_sink(NULL, (u8)'.'));
        (void)ebm_usb_drain();
        for (u32 i = 0u; i < EBM_USB_PACKET; ++i) g_new[i] = (u8)'.';
        TIME(11, (void)ebm_usb_write(g_new, EBM_USB_PACKET, 1));
    }
#undef TIME
    (void)ebm_usb_drain();
    newline();
    for (u32 i = 0u; i < 12u; ++i) line(names[i], v[i]);
}

/* ---- Whole captures ---- */

/* ebm_stream_emit_encoded with either part replaced. */
static int emit(u32 path, ebm_stream_out_t *st, u32 seq, u32 codec, u32 lanes, const u8 *payload, u32 bytes)
{
    u32 (*crc)(u32, const u8 *, u32) = path == FAST_USB ? ebm_crc32c_update : ebm_crc32c;
    u32 h[7] = { 0x314d4245u, 1u | (lanes == 2u ? 4u : 0u) << 8 | codec << 16, seq, 0u, N, bytes, 0u };
    const u8 *head = (const u8 *)h;
    h[6] = ~crc(crc(0xffffffffu, head, 24u), payload, bytes);
    if (path != FAST_CRC) return ebm_usb_write(head, sizeof h, 0) && ebm_usb_write(payload, bytes, 1);
    for (u32 i = 0u; i < sizeof h; ++i) st->sink(st->ctx, head[i]);
    for (u32 i = 0u; i < bytes; ++i) st->sink(st->ctx, payload[i]);
    return 1;
}

/* Send frames of n samples each. Returns the cycles from the first sample to the last byte taken by the host,
 * close record included, or 0 if something failed. With each set, the port is idle before every frame and
 * each[k] is the time until frame k was taken. Frame lose is counted but not sent. */
static u32 measure(u32 path, u32 codec, u32 s, u32 frames, u32 n, u32 *each, u32 lose)
{
    static ebm_capture_t c;
    static ebm_stream_out_t o;
    u32 start = cycles();
    int ok = 1;
    ebm_capture_start(&c);
    ebm_stream_init(&o, ebm_serial_sink, NULL);
    for (u32 k = 0u; k < frames && ok; ++k) {
        u32 b = k_stream[s].first + k * (n / N) % k_stream[s].blocks, lanes = lanes_of(b), bytes = 2u * N;
        const i16 *x = g_x[b];
        const u8 *payload = (const u8 *)x;
        u8 clip;
        if (each) delay_us(700u + k * 37u % 600u);
        u32 t0 = cycles();
        if (k == lose) {
            ++c.dropped;
            c.samples += N;
            continue;
        }
        if (path == CAPTURE) {
            ok = ebm_capture_send(&c, codec, lanes, x, n);
        } else {
            if (codec == EBM_DELTA_RICE) {
                bytes = (u32)ebm_encode_pie(codec, lanes, x, N, g_old, sizeof g_old, &clip);
                payload = g_old;
            }
            if (path == ORIGINAL)
                ok = ebm_stream_emit_encoded(&o, (u8)codec, lanes == 2u ? 4u : 0u, N, payload, bytes);
            else
                ok = emit(path, &o, k, codec, lanes, payload, bytes);
            ++c.frames;
            c.samples += N;
        }
        if (each) {
            flush();
            ok &= ebm_usb_drain();
            each[k] = cycles() - t0;
        }
    }
    if (path == ORIGINAL) {
        ok &= ebm_stream_close(&o, ok);
        flush();
        ok &= ebm_usb_drain();
    } else {
        flush();
        ok = ebm_capture_finish(&c, ok);
    }
    return ok ? cycles() - start : 0u;
}

static void run(u32 path, u32 codec, u32 s, u32 frames, u32 n, u32 *each, u32 lose)
{
    text("\nEBM1 path="); number(path);
    text(" codec="); number(codec);
    text(" stream="); number(s);
    text(" frames="); number(frames);
    text(" samples="); number(n);
    text(each ? " single" : lose < frames ? " lose" : frames == LONG ? " long" : " sustained");
    newline();
    (void)ebm_usb_drain();
    u32 t = measure(path, codec, s, frames, n, each, lose);
    newline();
    line("cycles", t);
    for (u32 k = 0u; each && k < frames; ++k) line("single", each[k]);
}

int main(void)
{
    static u32 each[SINGLES];
    command('G');
    send_log();
    line("tsens_start", temperature());
    ebm_emit_who1(HF ? "ebm-s3-capture-flash" : "ebm-s3-capture-ram", 8388608u, 0);
    ebm_codec_pie_enable();
    ebm_crc32c_init();

    static const u8 step[2] = { DOWN, UP }, walk[8] = { DOWN, MIDDLE, MIDDLE, UP, MIDDLE, DOWN, UP, MIDDLE };
    line("adc_start", adc_start_value());
    line("adc_step_bad", adc_capture(g_x[0], step, 2u));
    line("adc_long_bad", adc_capture(g_x[4], walk, 8u));
    for (u32 i = 0u; i < N; ++i) {
        g_x[1][i] = (i16)(120 * (i32)wave32((i >> 1) + ((i & 1u) ? 8u : 0u)));
        g_x[2][i] = (i >> 5 & 1u) ? (i16)12000 : (i16)-12000;
        g_x[3][i] = (i & 1u) ? (i16)32767 : (i16)-32768;
    }
    compare_encoders();
    stages();
    for (u32 codec = EBM_RAW; codec <= EBM_DELTA_RICE; ++codec) {
        for (u32 path = ORIGINAL; path <= CAPTURE; ++path) run(path, codec, 5u, SUSTAINED, N, NULL, SUSTAINED);
        for (u32 path = ORIGINAL; path <= CAPTURE; ++path) run(path, codec, 5u, SINGLES, N, each, SUSTAINED);
        line("tsens_mid", temperature());
    }
    for (u32 s = 0u; s < 5u; ++s)
        for (u32 codec = EBM_RAW; codec <= EBM_DELTA_RICE; ++codec) {
            run(ORIGINAL, codec, s, 64u, N, NULL, SUSTAINED);
            run(CAPTURE, codec, s, 64u, N, NULL, SUSTAINED);
        }
    for (u32 codec = EBM_RAW; codec <= EBM_DELTA_RICE; ++codec) {
        run(CAPTURE, codec, 4u, 64u, 2u * N, NULL, SUSTAINED);
        run(CAPTURE, codec, 5u, LONG, N, NULL, LONG);
    }
    run(CAPTURE, EBM_DELTA_RICE, 5u, 8u, N, NULL, 5u); /* the host has to notice the missing frame */
    line("tsens_end", temperature());
    line("DONE", temperature());
    return 0;
}
