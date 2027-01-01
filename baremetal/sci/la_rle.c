/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Zero-SDK 8-channel PIE RLE logic analyzer:
 * Zero-SDK 8-channel Logic Analyzer with Xtensa PIE 128-bit SIMD RLE/Edge-Delta Encoder.
 * RLE binary encoding (always even byte length, direct EBM1 16-bit component transport):
 *   - Run length 1..255: 2 bytes [state, (u8)len]
 *   - Run length >= 256: 6 bytes [state, 0x00, le32(len)]
 * Thus a muted 65,536-sample capture encodes as exactly 1 constant run (0 transitions) in 6 bytes. */
#include "sci_common.h"

#ifdef S3
#define SYS(x) REG(0x600c0000u + (x))
#define LED(x) REG(0x60019000u + (x))
#define CAM(x) REG(0x60041000u + (x))
#define DMA(x) REG(0x6003f000u + (x))
#define IN(s)  REG(0x60004154u + 4u * (s))
#define OUT(p) REG(0x60004554u + 4u * (p))
#define PAD(p) REG(0x60009004u + 4u * (p))

enum { LO = 0xbc, HI = 0xb8, RLE_REPS = 8 };

__attribute__((noinline))
static u32 emit_run_long(u8 *dst, u32 pos, u32 cap, u8 st, u32 len) {
    if (pos + 6u > cap) return 0xffffffffu;
    dst[pos]     = st;
    dst[pos + 1] = 0u;
    dst[pos + 2] = (u8)len;
    dst[pos + 3] = (u8)(len >> 8);
    dst[pos + 4] = (u8)(len >> 16);
    dst[pos + 5] = (u8)(len >> 24);
    return pos + 6u;
}

static inline u32 emit_run(u8 *dst, u32 pos, u32 cap, u8 st, u32 len) {
    if (len <= 255u) {
        if (pos + 2u > cap) return 0xffffffffu;
        dst[pos]     = st;
        dst[pos + 1] = (u8)len;
        return pos + 2u;
    }
    return emit_run_long(dst, pos, cap, st, len);
}

__attribute__((noinline, noclone))
static u32 la_rle_scalar(const u8 *src, u32 n, u8 *dst, u32 cap, u32 *out_runs) {
    u32 pos = 0, runs = 0, len = 1u;
    u8 cur = src[0];
    for (u32 i = 1u; i < n; ++i) {
        u8 v = src[i];
        if (v == cur) {
            len++;
        } else {
            pos = emit_run(dst, pos, cap, cur, len);
            if (pos == 0xffffffffu) return pos;
            runs++;
            cur = v;
            len = 1u;
        }
    }
    pos = emit_run(dst, pos, cap, cur, len);
    if (pos == 0xffffffffu) return pos;
    *out_runs = runs + 1u;
    return pos;
}

/* Xtensa PIE 128-bit SIMD edge-delta / RLE encoder:
 * Uses ee.vld.128.ip + ee.src.q (SAR_BYTE=15) + ee.xorq to test 16 consecutive
 * 8-channel samples in parallel. Unchanged 16-byte chunks advance in one branch;
 * words with zero XOR skip 4 bytes at once. Exact match against la_rle_scalar. */
__attribute__((noinline, noclone))
static u32 la_rle_pie(const u8 *src, u32 n, u8 *dst, u32 cap, u32 *out_runs) {
    static u8 seed_vec[16] __attribute__((aligned(16)));
    u8 cur = src[0];
    seed_vec[15] = cur;
    const u8 *sp = seed_vec;
    u32 sar = 15u;
    __asm__ volatile(
        "wur.sar_byte %1\n"
        "ee.vld.128.ip q0, %0, 0\n"
        : "+&a"(sp) : "a"(sar) : "memory");

    u32 pos = 0, runs = 0, len = 0;
    const u8 *p = src;
    const u8 *end = src + n;
    while (p < end) {
        u32 w0, w1, w2, w3;
        const u8 *chunk = p;
        __asm__ volatile(
            "ee.vld.128.ip q1, %0, 16\n"
            "ee.src.q      q2, q0, q1\n"
            "ee.xorq       q3, q1, q2\n"
            "ee.orq        q0, q1, q1\n"
            "ee.movi.32.a  q3, %1, 0\n"
            "ee.movi.32.a  q3, %2, 1\n"
            "ee.movi.32.a  q3, %3, 2\n"
            "ee.movi.32.a  q3, %4, 3\n"
            : "+&a"(p), "=&a"(w0), "=&a"(w1), "=&a"(w2), "=&a"(w3)
            :
            : "memory");
        u32 any = (w0 | w1) | (w2 | w3);
        if (!any) {
            len += 16u;
            continue;
        }
        for (u32 g = 0; g < 4u; ++g) {
            u32 w = (g == 0u) ? w0 : (g == 1u) ? w1 : (g == 2u) ? w2 : w3;
            if (!w) {
                len += 4u;
                continue;
            }
            const u8 *q = chunk + (g << 2);
            if (w & 0x000000ffu) {
                pos = emit_run(dst, pos, cap, cur, len);
                if (pos == 0xffffffffu) return pos;
                runs++; cur = q[0]; len = 1u;
            } else { len++; }
            if (w & 0x0000ff00u) {
                pos = emit_run(dst, pos, cap, cur, len);
                if (pos == 0xffffffffu) return pos;
                runs++; cur = q[1]; len = 1u;
            } else { len++; }
            if (w & 0x00ff0000u) {
                pos = emit_run(dst, pos, cap, cur, len);
                if (pos == 0xffffffffu) return pos;
                runs++; cur = q[2]; len = 1u;
            } else { len++; }
            if (w & 0xff000000u) {
                pos = emit_run(dst, pos, cap, cur, len);
                if (pos == 0xffffffffu) return pos;
                runs++; cur = q[3]; len = 1u;
            } else { len++; }
        }
    }
    pos = emit_run(dst, pos, cap, cur, len);
    if (pos == 0xffffffffu) return pos;
    *out_runs = runs + 1u;
    return pos;
}

typedef struct {
    u32 mismatch;
    u32 decoded_n;
    u32 recon_crc;
    u32 raw_crc;
    u32 ch0_edges;
    u32 ch0_hi_min, ch0_hi_max;
    u32 ch0_lo_min, ch0_lo_max;
    u32 guard_bad;
} ReconAudit;

static void verify_reconstruct(const u8 *rle, u32 rle_bytes, const u8 *raw, u32 n, ReconAudit *a) {
    a->mismatch = 0;
    a->decoded_n = 0;
    a->ch0_edges = 0;
    a->ch0_hi_min = 0xffffffffu; a->ch0_hi_max = 0;
    a->ch0_lo_min = 0xffffffffu; a->ch0_lo_max = 0;
    a->guard_bad = 0;

    u32 rc = ~0u;
    u32 out_i = 0, pos = 0;
    u32 prev_edge = 0, seen_edge = 0;
    u8 prev_b = raw[0];

    while (pos < rle_bytes) {
        if (pos + 2u > rle_bytes) { a->mismatch++; break; }
        u8 st = rle[pos];
        u32 len = rle[pos + 1u];
        pos += 2u;
        if (len == 0u) {
            if (pos + 4u > rle_bytes) { a->mismatch++; break; }
            len = (u32)rle[pos] | ((u32)rle[pos + 1u] << 8) |
                  ((u32)rle[pos + 2u] << 16) | ((u32)rle[pos + 3u] << 24);
            pos += 4u;
        }
        if ((st >> 6) != 1u) a->guard_bad += len;
        if (out_i > 0u && ((st ^ prev_b) & 1u)) {
            a->ch0_edges++;
            if (seen_edge) {
                u32 w = out_i - prev_edge;
                if (prev_b & 1u) {
                    if (w < a->ch0_hi_min) a->ch0_hi_min = w;
                    if (w > a->ch0_hi_max) a->ch0_hi_max = w;
                } else {
                    if (w < a->ch0_lo_min) a->ch0_lo_min = w;
                    if (w > a->ch0_lo_max) a->ch0_lo_max = w;
                }
            }
            prev_edge = out_i;
            seen_edge = 1u;
        }
        prev_b = st;
        for (u32 k = 0; k < len; ++k) {
            if (out_i >= n) { a->mismatch++; break; }
            if (raw[out_i] != st) a->mismatch++;
            rc = crc(rc, &st, 1u);
            out_i++;
        }
    }
    a->decoded_n = out_i;
    a->recon_crc = ~rc;
    a->raw_crc = ~crc(~0u, raw, n);
}

static void la_hw_init(void) {
    u32 cp, en;
    __asm__ volatile("rsr.cpenable %0" : "=a"(cp));
    __asm__ volatile("wsr.cpenable %1; rsync; rsr.cpenable %0" : "=a"(en) : "a"(cp | 9u) : "memory");

    SYS(0x18) |= BIT(11);
    SYS(0x1c) |= BIT(6) | BIT(8);
    SYS(0x20) |= BIT(11);
    SYS(0x24) |= BIT(6) | BIT(8);
    SYS(0x20) &= ~BIT(11);
    SYS(0x24) &= ~(BIT(6) | BIT(8));
    DMA(0x3c8) |= BIT(4);

    /* GPIO17 = CAM_CLK loopback; GPIO18 = LEDC0 (D0), GPIO38 = LEDC1 (D1) */
    PAD(17) = BIT(12) | (3u << 10) | BIT(9);
    PAD(18) = BIT(12) | (2u << 10) | BIT(9);
    PAD(38) = BIT(12) | (2u << 10) | BIT(9);
    OUT(17) = BIT(10) | 149u;
    OUT(18) = BIT(10) | 73u;
    OUT(38) = BIT(10) | 74u;
    REG(0x60004024u) = BIT(17) | BIT(18);
    REG(0x60004030u) = BIT(38u - 32u);

    IN(149) = BIT(7) | 17u;
    IN(150) = HI; IN(151) = HI; IN(152) = HI;
    IN(133) = BIT(7) | 18u;
    IN(134) = BIT(7) | 38u;
    for (u32 i = 2; i < 8u; ++i) IN(133u + i) = (i == 6u) ? HI : LO;
}

static void la_set_ledc(u32 div0, u32 res0, u32 enable0, u32 div1, u32 res1, u32 enable1) {
    LED(0xd0) = BIT(31) | 3u; /* XTAL 40 MHz */
    if (enable0) {
        LED(0xa0) = BIT(25) | (div0 << 4) | res0;
        LED(0x04) = 0;
        LED(0x08) = (1u << (res0 - 1u)) << 4; /* 50% duty */
        LED(0x0c) = BIT(31) | BIT(30) | BIT(20) | BIT(10);
        LED(0x00) = BIT(4) | BIT(2) | 0u;
    } else {
        LED(0x00) = BIT(4); /* disable, idle low */
        LED(0xa0) |= BIT(25) | BIT(22);
    }
    if (enable1) {
        LED(0xa8) = BIT(25) | (div1 << 4) | res1;
        LED(0x18) = 0;
        LED(0x1c) = (1u << (res1 - 1u)) << 4;
        LED(0x20) = BIT(31) | BIT(30) | BIT(20) | BIT(10);
        LED(0x14) = BIT(4) | BIT(2) | 1u;
    } else {
        LED(0x14) = BIT(4);
        LED(0xa8) |= BIT(25) | BIT(22);
    }
    delay_us(200);
}

static int la_capture_case(const char *tag, u32 cap_mhz,
                           u32 div0, u32 res0, u32 en0,
                           u32 div1, u32 res1, u32 en1,
                           int stream_rle, int stream_raw) {
    if (!safe_temp()) halt();
    la_set_ledc(div0, res0, en0, div1, res1, en1);

    u8 *samples = sci_arena.la.samples;
    u8 *rle_buf = sci_arena.la.rle_buf;
    EbmDesc *desc = sci_arena.la.desc;

    for (u32 i = 0; i < LA_SAMPLES + LA_SPARE * LA_CHUNK; ++i) samples[i] = 0x80;
    for (u32 i = 0; i < LA_FRAMES + LA_SPARE; ++i) {
        desc[i].buffer = (u32)&samples[i * LA_CHUNK];
        desc[i].next   = (i + 1u == LA_FRAMES + LA_SPARE) ? 0u : (u32)&desc[i + 1u];
        desc[i].status = BIT(31) | LA_CHUNK;
    }
    mem_barrier();

    DMA(0) = 13u; DMA(0) = 12u;
    DMA(4) = BIT(12) | 12u;
    DMA(0x48) = 5u;
    CAM(8) = 0;
    /* PLL_F160M (sel=3) / (160 / cap_mhz) -> 10 MHz (div=16) or 20 MHz (div=8) */
    CAM(4) = (3u << 29) | ((160u / cap_mhz) << 9);
    CAM(8) = LA_CHUNK - 1u;
    CAM(12) = 0;
    CAM(4) |= BIT(4);
    delay_us(50);
    IN(152) = LO;
    CAM(8) |= BIT(30); CAM(8) &= ~BIT(30);
    CAM(8) |= BIT(31); CAM(8) &= ~BIT(31);
    DMA(0x14) = 0x3ffu;
    DMA(0x20) = ((u32)desc & 0xfffffu) | BIT(22);
    CAM(4) |= BIT(4);
    CAM(8) |= BIT(29);
    delay_us(5);

    u32 t0 = cycles(), flags = 0;
    IN(152) = HI;
    while (desc[LA_FRAMES - 1u].status & BIT(31)) {
        flags |= DMA(8);
        if ((flags & 0x3dcu) || (cycles() - t0 > 6000000u)) break;
    }
    u32 cap_cyc = cycles() - t0;
    CAM(8) &= ~BIT(29);
    CAM(4) |= BIT(4);
    DMA(0x20) |= BIT(21);
    flags |= DMA(8);
    mem_barrier();

    u32 bad_desc = 0;
    for (u32 i = 0; i < LA_FRAMES; ++i) {
        if ((desc[i].status & 0xd0ffffffu) != (BIT(30) | (LA_CHUNK << 12) | LA_CHUNK)) bad_desc++;
    }

    /* Benchmark scalar vs PIE SIMD RLE (RLE_REPS matched iterations into identical rle_buf) */
    u32 sc_bytes = 0, sc_runs = 0, pie_bytes = 0, pie_runs = 0;
    u32 t_sc = cycles();
    for (u32 r = 0; r < RLE_REPS; ++r) {
        sc_bytes = la_rle_scalar(samples, LA_SAMPLES, rle_buf, LA_RLE_CAP, &sc_runs);
        __asm__ volatile("" ::: "memory");
    }
    u32 sc_cyc = cycles() - t_sc;
    u32 sc_crc = (sc_bytes != 0xffffffffu) ? ~crc(~0u, rle_buf, sc_bytes) : 0u;

    u32 t_pie = cycles();
    for (u32 r = 0; r < RLE_REPS; ++r) {
        pie_bytes = la_rle_pie(samples, LA_SAMPLES, rle_buf, LA_RLE_CAP, &pie_runs);
        __asm__ volatile("" ::: "memory");
    }
    u32 pie_cyc = cycles() - t_pie;
    u32 pie_crc = (pie_bytes != 0xffffffffu) ? ~crc(~0u, rle_buf, pie_bytes) : 0u;

    ReconAudit ra;
    if (pie_bytes != 0xffffffffu) {
        verify_reconstruct(rle_buf, pie_bytes, samples, LA_SAMPLES, &ra);
    } else {
        ra.mismatch = 999999u; ra.decoded_n = 0; ra.recon_crc = 0; ra.raw_crc = 1;
        ra.ch0_edges = 0; ra.ch0_hi_min = 0; ra.ch0_hi_max = 0;
        ra.ch0_lo_min = 0; ra.ch0_lo_max = 0; ra.guard_bad = 0;
    }

    int ok = (bad_desc == 0) && ((flags & ~32u) == 3u) &&
             (sc_bytes != 0xffffffffu) && (pie_bytes == sc_bytes) &&
             (pie_runs == sc_runs) && (pie_crc == sc_crc) &&
             (ra.mismatch == 0) && (ra.decoded_n == LA_SAMPLES) &&
             (ra.recon_crc == ra.raw_crc) && (ra.guard_bad == 0);
    if (!en0 && !en1) {
        ok = ok && (pie_runs == 1u) && (ra.ch0_edges == 0u);
    } else {
        ok = ok && (pie_runs > 100u) && (ra.ch0_edges > 100u);
    }

    text("LA_RLE tag="); text(tag);
    dec_field(" mhz=", cap_mhz);
    dec_field(" cap_cyc=", cap_cyc);
    field(" raw=", flags);
    dec_field(" bdesc=", bad_desc);
    dec_field(" sc_cyc=", sc_cyc);
    dec_field(" pie_cyc=", pie_cyc);
    dec_field(" reps=", RLE_REPS);
    dec_field(" runs=", pie_runs);
    dec_field(" trans=", pie_runs ? (pie_runs - 1u) : 0u);
    dec_field(" rle_b=", pie_bytes);
    dec_field(" raw_b=", LA_SAMPLES);
    field(" sc_crc=", sc_crc);
    field(" pie_crc=", pie_crc);
    field(" raw_crc=", ra.raw_crc);
    field(" rec_crc=", ra.recon_crc);
    dec_field(" mism=", ra.mismatch);
    dec_field(" grd=", ra.guard_bad);
    dec_field(" e0=", ra.ch0_edges);
    if (ra.ch0_edges >= 2u) {
        dec_field(" hi_min=", ra.ch0_hi_min); dec_field(" hi_max=", ra.ch0_hi_max);
        dec_field(" lo_min=", ra.ch0_lo_min); dec_field(" lo_max=", ra.ch0_lo_max);
    }
    dec_field(" ok=", (u32)ok);
    dec_field(" temp=", temperature());
    newline();

    if (ok && stream_rle) {
        sci_stream_ebm1(tag, rle_buf, pie_bytes);
    }
    if (ok && stream_raw) {
        /* Stream full 64 KiB raw reference alongside RLE for independent host verification */
        static const char raw_suffix[] = "_RAW";
        char rtag[48];
        u32 k = 0;
        while (tag[k] && k < 40u) { rtag[k] = tag[k]; k++; }
        for (u32 j = 0; j < 5u; ++j) rtag[k + j] = raw_suffix[j];
        sci_stream_ebm1(rtag, samples, LA_SAMPLES);
    }
    return ok;
}

int la_rle_run(void) {
    la_hw_init();
    int ok = 1;
    /* 1. 10 MHz x8 active: 1 MHz on D0 (half-period 5), 125 kHz on D1 */
    ok &= la_capture_case("LA_10M_1M",    10u,  2560u, 2u, 1u, 20480u, 2u, 1u, 1, 0);
    /* 2. 20 MHz x8 active: 1 MHz on D0 (half-period 10), 125 kHz on D1 + raw ref */
    ok &= la_capture_case("LA_20M_1M",    20u,  2560u, 2u, 1u, 20480u, 2u, 1u, 1, 1);
    /* 3. 20 MHz x8 sparse: 100 kHz on D0 (half-period 100) */
    ok &= la_capture_case("LA_20M_100K",  20u, 25600u, 2u, 1u,     0u, 2u, 0u, 1, 0);
    /* 4. 20 MHz x8 quiet (fail-closed negative control: muted LEDC -> 0 transitions, 1 run!) */
    ok &= la_capture_case("LA_20M_QUIET", 20u,     0u, 2u, 0u,     0u, 2u, 0u, 1, 1);
    la_set_ledc(0, 2, 0, 0, 2, 0);
    line("la_rle_ok", (u32)ok);
    return ok;
}
#endif
