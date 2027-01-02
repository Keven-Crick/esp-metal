/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host checks for the software radio: dsp/sdr_decim.c, dsp/harmonic_sdr.c and apps/sdr_dsp_bench_main.c.
 *
 *   test_multiband_sdr [IMAGE.asm]   all checks. Given the disassembly of a built ESP32-S3 image, they also execute its vector
 *                                    code and watch every load and store.
 *   test_multiband_sdr --run         the benchmark program from start to end with a simulated clock and USB port, on stdout
 *   test_multiband_sdr --board       the same in real time or slower, with stdin and stdout as its USB port
 *
 * It is built as for the ESP32-S3, so dsp/sdr_decim.c has its vector version too. The functions of dsp/sdr_decim_s3.S are
 * replaced by what their comments promise. */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <complex.h>
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "crc32c.h"
#include "ebm_fft.h"
#include "harmonic_sdr.h"
#include "pie_kernels.h"
#include "sdr_decim.h"

#define PI 3.14159265358979323846

static u32 rnd(void)
{
    static u32 seed = 1u;
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed;
}

static double uniform(double from, double to)
{
    return from + (to - from) * rnd() / 4294967296.0;
}

/* To the next integer, with noise that keeps the rounding error of a tone from being a tone itself. */
static i32 dithered(double v)
{
    return (i32)floor(v + uniform(0.0, 1.0));
}

/* ---- The vector code: executed from the disassembly of an image ---- */

enum { ADDI, CLAMPS, LOOPNEZ, MOV, MOVI, NOP, RET, S16I, S8I, SRLI, SSAI, ANDQ, LD_ACCX, SRS_ACCX, VLD, VLDBC8, VMUL8,
       VMULAS, VST, VUNZIP8, VZIP8, ZERO_Q, OPS };
static const char *const k_op[OPS] = {
    "addi", "clamps", "loopnez", "or", "movi", "nop", "ret", "s16i", "s8i", "srli", "ssai", "ee.andq", "ee.ld.accx.ip",
    "ee.srs.accx", "ee.vld.128.ip", "ee.vldbc.8.ip", "ee.vmul.s8", "ee.vmulas.s16.accx.ld.ip", "ee.vst.128.ip", "ee.vunzip.8",
    "ee.vzip.8", "ee.zero.q"
};
typedef struct { u32 pc, op, function; i64 v[5]; } code_t; /* register numbers and constants */
static code_t g_code[2000];
static char g_function[20][40];
static u32 g_codes, g_functions, g_executed;

static void read_listing(const char *path)
{
    FILE *f = fopen(path, "r");
    char line[400];
    int inside = 0;
    assert(f);
    while (fgets(line, sizeof line, f)) {
        char *name = strchr(line, '<'), *field[4] = { line }, *op;
        u32 fields = 1u, k = 0u;
        if (name && line[0] != ' ' && strstr(name, ">:")) {
            inside = !strncmp(name, "<ebm_sdr_split", 14u) || !strncmp(name, "<ebm_sdr_copy", 13u) || !strncmp(name, "<ebm_sdr_fir", 12u);
            if (inside) {
                assert(g_functions < 20u);
                snprintf(g_function[g_functions++], 40u, "%.*s", (int)(strstr(name, ">:") - name - 1), name + 1);
            }
            continue;
        }
        for (char *c = line; inside && *c && fields < 4u; ++c)
            if (*c == '\t') {
                *c = 0;
                field[fields++] = c + 1;
            }
        if (!inside || fields < 3u) continue;
        op = strtok(field[2], "\n");
        if (strstr(op, ".n") && !strstr(op, "ee.")) *strstr(op, ".n") = 0;
        if (!strcmp(op, "ill")) continue; /* padding between functions */
        code_t *c = &g_code[g_codes++];
        assert(g_codes < 2000u);
        c->pc = (u32)strtoul(line, NULL, 16);
        c->function = g_functions - 1u;
        for (c->op = 0u; c->op < OPS && strcmp(op, k_op[c->op]); ++c->op) {}
        if (c->op == OPS) {
            fprintf(stderr, "no model of the instruction %s\n", op);
            exit(1);
        }
        for (char *p = fields > 3u ? strtok(field[3], ", \n") : NULL; p && k < 5u; p = strtok(NULL, ", \n"), ++k)
            c->v[k] = c->op == LOOPNEZ && k ? strtol(p, NULL, 16) : *p == 'a' || *p == 'q' ? atoi(p + 1) : (i32)strtol(p, NULL, 0);
    }
    fclose(f);
    assert(g_functions == 12u);
}

/* What a function may touch. step is the distance between the places it may write. */
static struct { uintptr_t from, to; u32 step; } g_may[5];
static u32 g_mays;
static const char *g_running;

static void may(const void *p, size_t bytes, u32 step)
{
    g_may[g_mays].from = (uintptr_t)p;
    g_may[g_mays].to = (uintptr_t)p + bytes;
    g_may[g_mays++].step = step;
}

static void *touch(uintptr_t at, u32 bytes, int write)
{
    for (u32 k = 0u; k < g_mays; ++k)
        if (at >= g_may[k].from && at + bytes <= g_may[k].to && (!write || (g_may[k].step && !((at - g_may[k].from) % g_may[k].step))))
            return (void *)at;
    fprintf(stderr, "%s: %s of %u bytes outside its buffers\n", g_running, write ? "store" : "load", bytes);
    abort();
}

typedef union { u8 b[16]; i8 s[16]; i16 h[8]; } vector_t;

/* Semantics from the ESP32-S3 technical reference manual, version 1.8, section 1.8. */
static void execute(const char *function, const uintptr_t *args, u32 n)
{
    static u8 stack[32] __attribute__((aligned(16)));
    uintptr_t a[16] = { 0u };
    vector_t q[8], t;
    i64 accx = 0x5555555555;
    u32 at = 0u, sar = 63u, loops = 0u, begin = 0u, end = 0u;
    memset(q, 0xa5, sizeof q);
    g_running = function;
    while (at < g_codes && strcmp(g_function[g_code[at].function], function)) ++at;
    assert(at < g_codes);
    for (u32 k = 0u; k < n; ++k) a[2u + k] = args[k];
    a[1] = (uintptr_t)stack + sizeof stack;
    may(stack, sizeof stack, 1u);
    for (;;) {
        const code_t *c = &g_code[at++];
        const i64 *v = c->v;
        ++g_executed;
        switch (c->op) {
        case NOP: break;
        case RET: g_mays = 0u; return;
        case ADDI: a[v[0]] = a[v[1]] + (uintptr_t)v[2]; break;
        case MOV: assert(v[1] == v[2]); a[v[0]] = a[v[1]]; break;
        case MOVI: a[v[0]] = (uintptr_t)v[1]; break;
        case SRLI: a[v[0]] = (u32)a[v[1]] >> v[2]; break;
        case SSAI: sar = (u32)v[0]; break;
        case CLAMPS: {
            const i32 x = (i32)(u32)a[v[1]], most = (1 << v[2]) - 1;
            a[v[0]] = (u32)(x > most ? most : x < -most - 1 ? -most - 1 : x);
            break;
        }
        case S8I: *(u8 *)touch(a[v[1]] + (uintptr_t)v[2], 1u, 1) = (u8)a[v[0]]; break;
        case S16I: *(i16 *)touch(a[v[1]] + (uintptr_t)v[2], 2u, 1) = (i16)(u16)a[v[0]]; break;
        case LOOPNEZ:
            begin = at;
            end = (u32)v[1];
            loops = (u32)a[v[0]];
            if (loops) --loops;
            else while (g_code[at].pc != end) ++at;
            break;
        case ANDQ: for (u32 k = 0u; k < 16u; ++k) q[v[0]].b[k] = q[v[1]].b[k] & q[v[2]].b[k]; break;
        case ZERO_Q: memset(&q[v[0]], 0, 16u); break;
        case VLDBC8:
            memset(&q[v[0]], *(u8 *)touch(a[v[1]], 1u, 0), 16u);
            a[v[1]] += (uintptr_t)v[2];
            break;
        case VLD:
            assert(!(a[v[1]] & 15u)); /* the chip would ignore these bits */
            memcpy(&q[v[0]], touch(a[v[1]], 16u, 0), 16u);
            a[v[1]] += (uintptr_t)v[2];
            break;
        case VST:
            assert(!(a[v[1]] & 15u));
            memcpy(touch(a[v[1]], 16u, 1), &q[v[0]], 16u);
            a[v[1]] += (uintptr_t)v[2];
            break;
        case VMUL8: for (u32 k = 0u; k < 16u; ++k) q[v[0]].s[k] = (i8)(u8)(q[v[1]].s[k] * q[v[2]].s[k] >> sar); break;
        case VZIP8:
            t = q[v[0]];
            for (u32 k = 0u; k < 8u; ++k) q[v[0]].b[2u * k] = t.b[k];
            for (u32 k = 0u; k < 8u; ++k) q[v[0]].b[2u * k + 1u] = q[v[1]].b[k];
            for (u32 k = 0u; k < 8u; ++k) q[v[1]].b[2u * k + 1u] = q[v[1]].b[8u + k], q[v[1]].b[2u * k] = t.b[8u + k];
            break;
        case VUNZIP8: {
            const vector_t x = q[v[0]], y = q[v[1]];
            for (u32 k = 0u; k < 16u; ++k) {
                const vector_t *from = k < 8u ? &x : &y;
                q[v[0]].b[k] = from->b[2u * (k & 7u)];
                q[v[1]].b[k] = from->b[2u * (k & 7u) + 1u];
            }
            break;
        }
        case LD_ACCX: {
            u64 x;
            assert(!(a[v[0]] & 7u));
            memcpy(&x, touch(a[v[0]], 8u, 0), 8u);
            accx = (i64)(x << 24) >> 24;
            a[v[0]] += (uintptr_t)v[1];
            break;
        }
        case VMULAS: {
            const i64 most = ((i64)1 << 39) - 1;
            for (u32 k = 0u; k < 8u; ++k) accx += q[v[3]].h[k] * q[v[4]].h[k];
            assert(accx <= most && accx >= -most - 1); /* the chip would saturate */
            assert(!(a[v[1]] & 15u));
            memcpy(&q[v[0]], touch(a[v[1]], 16u, 0), 16u);
            a[v[1]] += (uintptr_t)v[2];
            break;
        }
        case SRS_ACCX:
            accx >>= a[v[1]] & 63u;
            a[v[0]] = (u32)(accx > 2147483647 ? 2147483647 : accx < -2147483648LL ? -2147483648LL : accx);
            break;
        }
        if (loops && g_code[at].pc == end) {
            --loops;
            at = begin;
        }
    }
}

/* The same functions as their comments describe them. With a listing, its code runs as well and has to agree. */
static void split(const char *name, const u8 *in, i16 *i, i16 *q, u32 groups, u32 cs8)
{
    i16 want[2][656];
    const u32 n = 16u * groups;
    assert(n <= 656u && !(((uintptr_t)in | (uintptr_t)i | (uintptr_t)q) & 15u));
    for (u32 k = 0u; k < n; ++k) {
        want[0][k] = (i16)(u16)(cs8 ? in[2u * k] << 8 : in[k] << 12);
        want[1][k] = (i16)(u16)(cs8 ? in[2u * k + 1u] << 8 : (in[k] & 0xf0) << 8);
    }
    if (g_codes) {
        const uintptr_t args[4] = { (uintptr_t)in, (uintptr_t)i, (uintptr_t)q, groups };
        may(in, n * (cs8 + 1u), 0u);
        may(i, 2u * n, 16u);
        may(q, 2u * n, 16u);
        execute(name, args, 4u);
        assert(!memcmp(i, want[0], 2u * n) && !memcmp(q, want[1], 2u * n));
    }
    memcpy(i, want[0], 2u * n);
    memcpy(q, want[1], 2u * n);
}

void ebm_sdr_split_pack4(const u8 *in, i16 *i, i16 *q, u32 groups);
void ebm_sdr_split_cs8(const u8 *in, i16 *i, i16 *q, u32 groups);
void ebm_sdr_copy(i16 *to, const i16 *from, u32 vectors);

void ebm_sdr_split_pack4(const u8 *in, i16 *i, i16 *q, u32 groups)
{
    split("ebm_sdr_split_pack4", in, i, q, groups, 0u);
}

void ebm_sdr_split_cs8(const u8 *in, i16 *i, i16 *q, u32 groups)
{
    split("ebm_sdr_split_cs8", in, i, q, groups, 1u);
}

void ebm_sdr_copy(i16 *to, const i16 *from, u32 vectors)
{
    i16 want[80];
    assert(vectors <= 10u && to < from && !(((uintptr_t)to | (uintptr_t)from) & 15u));
    memcpy(want, from, 16u * vectors);
    if (g_codes) {
        const uintptr_t args[3] = { (uintptr_t)to, (uintptr_t)from, vectors };
        may(to, 16u * vectors, 16u);
        may(from, 16u * vectors, 0u);
        execute("ebm_sdr_copy", args, 3u);
        assert(!memcmp(to, want, 16u * vectors));
    }
    memcpy(to, want, 16u * vectors);
}

static void fir(const char *name, u32 vectors, u32 decim, u32 first, u32 y_step, const i16 *x, const i16 *taps, i16 *y, u32 n,
                u32 shift, const u32 *half_step)
{
    const u32 sets = decim & 1u ? 8u : decim & 2u ? 4u : decim & 4u ? 2u : 1u;
    const u32 last = (first + (n - 1u) * decim) / 8u + vectors, next = (first + n * decim) / 8u + 1u;
    i16 want[160];
    assert(n <= 160u && !(((uintptr_t)x | (uintptr_t)taps) & 15u) && !((uintptr_t)half_step & 7u) && !half_step[1]);
    for (u32 m = 0u; m < n; ++m) {
        const i16 *w = x + (first + m * decim) / 8u * 8u, *h = taps + m % sets * 8u * vectors;
        i64 sum = half_step[0];
        for (u32 k = 0u; k < 8u * vectors; ++k) sum += w[k] * h[k];
        sum >>= shift;
        want[m] = (i16)(sum > 32767 ? 32767 : sum < -32768 ? -32768 : sum);
        assert(decim == 2u || want[m] == sum); /* stage 1 has no clipping */
    }
    if (g_codes) {
        const uintptr_t args[6] = { (uintptr_t)x, (uintptr_t)taps, (uintptr_t)y, n, shift, (uintptr_t)half_step };
        may(x, 16u * (last > next ? last : next), 0u);
        may(taps, 16u * vectors * sets, 0u);
        may(y, 2u * y_step * n, 2u * y_step);
        may(half_step, 8u, 0u);
        execute(name, args, 6u);
        for (u32 m = 0u; m < n; ++m) assert(y[m * y_step] == want[m]);
    }
    for (u32 m = 0u; m < n; ++m) y[m * y_step] = want[m];
}

#define FIR(name, vectors, decim, first, y_step) \
    void name(const i16 *x, const i16 *taps, i16 *y, u32 n, u32 shift, const u32 *half_step); \
    void name(const i16 *x, const i16 *taps, i16 *y, u32 n, u32 shift, const u32 *half_step) \
    { \
        fir(#name, vectors, decim, first, y_step, x, taps, y, n, shift, half_step); \
    }
FIR(ebm_sdr_fir_r4, 2u, 4u, 2u, 1u)
FIR(ebm_sdr_fir_r5, 3u, 5u, 0u, 1u)
FIR(ebm_sdr_fir_r8, 3u, 8u, 2u, 1u)
FIR(ebm_sdr_fir_r10, 5u, 10u, 6u, 1u)
FIR(ebm_sdr_fir_r16, 6u, 16u, 2u, 1u)
FIR(ebm_sdr_fir_r20, 8u, 20u, 2u, 1u)
FIR(ebm_sdr_fir_r40, 15u, 40u, 2u, 1u)
FIR(ebm_sdr_fir_droop, 2u, 2u, 0u, 1u)
FIR(ebm_sdr_fir_half, 6u, 2u, 0u, 2u)

/* ---- Decimation ---- */

static const u32 k_r[7] = { 4u, 5u, 8u, 10u, 16u, 20u, 40u };
static const i32 k_shift[7] = { -2, -1, 1, 2, 4, 5, 8 };
static const i32 k_droop[7][5] = {
    { 265, -859, -2295, 3928, 15275 }, { 272, -883, -2368, 4012, 15666 }, { 268, -865, -2331, 3909, 15327 },
    { 275, -886, -2391, 4001, 15701 }, { 270, -866, -2340, 3905, 15340 }, { 276, -887, -2397, 3998, 15709 },
    { 277, -888, -2399, 3999, 15713 }
};
static const i32 k_half[20] = { -21, 0, 53, 0, -116, 0, 222, 0, -389, 0, 648, 0, -1055, 0, 1753, 0, -3268, 0, 10359, 16384 };

enum { LONGEST = 4600 };
static i32 g_x[2][LONGEST]; /* the input as 8-bit samples */

static i32 clip16(i64 v)
{
    return (i32)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

/* The three filters one after the other, from their definition. Returns the number of outputs. */
static u32 define(u32 rate, u32 gain, u32 n, i16 *out)
{
    static i32 a[LONGEST / 4 + 8], b[LONGEST / 8 + 37];
    const u32 r = k_r[rate];
    const i32 s = k_shift[rate];
    for (u32 c = 0u; c < 2u; ++c) {
        for (u32 m = 0u; m < n / r; ++m) {
            i64 sum = 0;
            for (u32 k = 0u; k < 3u * r - 2u && k <= m * r + r - 1u; ++k) { /* a triangle convolved with r ones */
                i32 h = 0;
                for (u32 j = 0u; j < r; ++j) {
                    const i32 t = (i32)k - (i32)j;
                    if (t >= 0 && t < (i32)(2u * r - 1u)) h += t < (i32)r ? t + 1 : (i32)(2u * r - 1u) - t;
                }
                sum += (i64)h * g_x[c][m * r + r - 1u - k];
            }
            a[8u + m] = (i32)(s < 0 ? sum * (1 << -s) : (sum + (1 << s >> 1)) >> s);
        }
        for (u32 m = 0u; m < n / r / 2u; ++m) {
            i64 sum = 16384;
            for (u32 k = 0u; k < 10u; ++k) sum += (i64)k_droop[rate][k < 5u ? k : 9u - k] * a[2u * m + k];
            b[37u + m] = clip16(sum >> 15);
        }
        for (u32 m = 0u; m < n / r / 4u; ++m) {
            i64 sum = 1 << (14u - gain);
            for (u32 k = 0u; k < 39u; ++k) sum += (i64)k_half[k < 20u ? k : 38u - k] * b[2u * m + k];
            out[2u * m + c] = (i16)clip16(sum >> (15u - gain));
        }
    }
    return n / r / 4u;
}

/* n samples of g_x in either format, in memory of exactly that size, so that a read beyond it is noticed. at shifts the start
 * away from a multiple of 16. */
static u8 *packed(u32 fmt, u32 from, u32 n, u32 at, u8 **memory)
{
    u8 *p;
    assert(!posix_memalign((void **)memory, 16u, at + n * (fmt + 1u)));
    p = *memory + at;
    for (u32 k = 0u; k < n; ++k) {
        const i32 i = g_x[0][from + k], q = g_x[1][from + k];
        if (fmt == EBM_SDR_CS8) p[2u * k] = (u8)i, p[2u * k + 1u] = (u8)q;
        else p[k] = (u8)((i / 16 & 15) | (q / 16 & 15) << 4);
    }
    return p;
}

/* Both versions against the definition, for all rates, formats and gains, with any split into calls. */
static void test_exact(void)
{
    static ebm_sdr_decim_t d[2];
    static i16 want[LONGEST / 8 + 200], got[LONGEST / 8 + 200];
    u32 outputs = 0u;
    for (u32 round = 0u; round < 7u * 2u * 7u * 3u; ++round) {
        const u32 rate = round % 7u, fmt = round / 7u % 2u, gain = round / 14u % 7u, kind = round / 98u, r = k_r[rate];
        const u32 block = r == 16u ? 512u : 640u, n = 2600u + rnd() % 2000u;
        for (u32 k = 0u; k < n; ++k)
            for (u32 c = 0u; c < 2u; ++c) {
                i32 v = (i32)(rnd() >> 24) - 128;
                if (kind == 1u) v = (k / 97u & 1u) ? 127 : -128;
                if (kind == 2u) v = (i32)lrint(127.0 * cos(2.0 * PI * k * 0.21 / (4.0 * r) - 0.5 * PI * c));
                g_x[c][k] = fmt == EBM_SDR_PACK4 ? v & ~15 : v;
            }
        (void)define(rate, gain, n, want);
        for (u32 pie = 0u; pie < 2u; ++pie) {
            const u32 group = pie ? 16u * r : block; /* the vector version doesn't wait for a whole block */
            u32 at = 0u, done = 0u;
            assert(ebm_sdr_decim_init(&d[pie], 1000000u * r, 250000u, fmt, gain));
            while (at < n) {
                u32 k = 1u + rnd() % 900u;
                u8 *memory, *p;
                if (rnd() & 1u) k = (k + 15u) / 16u * 16u;
                if (k > n - at) k = n - at;
                p = packed(fmt, at, k, rnd() % 3u ? 0u : rnd() % 16u, &memory);
                done += (pie ? ebm_pie_sdr_decim : ebm_c99_sdr_decim)(&d[pie], p, k, got + 2u * done);
                at += k;
                free(memory);
                assert(done == at / group * group / (4u * r));
            }
            assert(!memcmp(got, want, 4u * done));
            outputs += done;
        }
    }
    assert(!ebm_sdr_decim_init(d, 16000000u, 300000u, 0u, 0u) && !ebm_sdr_decim_init(d, 16000000u, 250000u, 2u, 0u));
    assert(!ebm_sdr_decim_init(d, 16000000u, 250000u, 0u, 7u) && !ebm_sdr_decim_init(d, 16000000u, 0u, 0u, 0u));
    printf("decimator: %u outputs of both versions equal their definition\n", outputs);
}

/* By how much the decimator changes the level of a tone, in dB. f is its frequency in units of the output rate. */
static double level(u32 rate, double f)
{
    enum { OUT = 400, SETTLE = 24 };
    static ebm_sdr_decim_t d;
    static u8 in[(OUT + SETTLE + 48) * 160 * 2] __attribute__((aligned(16)));
    static i16 out[2 * (OUT + SETTLE + 100)];
    const u32 by = 4u * k_r[rate], n = (OUT + SETTLE + 48u) * by / 640u * 640u;
    const double complex step = cexp(2.0 * I * PI * f / by);
    double complex z = 126.0, sum = 0.0;
    for (u32 k = 0u; k < n; ++k, z *= step) {
        in[2u * k] = (u8)dithered(creal(z));
        in[2u * k + 1u] = (u8)dithered(cimag(z));
    }
    assert(ebm_sdr_decim_init(&d, 1000u * by, 1000u, EBM_SDR_CS8, 0u) && ebm_c99_sdr_decim(&d, in, n, out) >= OUT + SETTLE);
    for (u32 k = 0u; k < OUT; ++k)
        sum += (out[2 * (SETTLE + k)] + I * out[2 * (SETTLE + k) + 1]) * cexp(-2.0 * I * PI * f * k);
    return 20.0 * log10(cabs(sum) / OUT / (256.0 * 126.0));
}

/* The figures in sdr_decim.h, measured with tones: the passband, and everything outside that folds into it. */
static void test_response(void)
{
    static const double k_from[7] = { 0.4, 0.35, 0.275, 0.2, 0.125, 0.05, 0.0 }, k_limit[3] = { -55.0, -58.0, -65.0 };
    static const u32 k_edge[3] = { 0u, 1u, 3u };
    for (u32 rate = 0u; rate < 7u; ++rate) {
        const u32 by = 4u * k_r[rate];
        double low = 0.0, high = -99.0, fold[3] = { -199.0, -199.0, -199.0 };
        for (i32 k = -16; k <= 16; ++k) {
            const double db = level(rate, k * 0.025);
            low = fmin(low, db);
            high = fmax(high, db);
        }
        for (u32 m = 1u; m <= by / 2u; m += m < 12u ? 1u : 5u)
            for (u32 o = 0u; o < 7u; ++o) {
                const double db = fmax(level(rate, m - k_from[o]), m < by / 2u ? level(rate, m + k_from[o]) : -199.0);
                for (u32 e = 0u; e < 3u; ++e) if (o >= k_edge[e]) fold[e] = fmax(fold[e], db);
            }
        printf("response, 1/%-3u  passband %+.3f to %+.3f dB, folded signals %.1f, %.1f, %.1f dB up to 0.4, 0.35, 0.2\n", by, low,
               high, fold[0], fold[1], fold[2]);
        assert(low > -0.1 && high < 0.1);
        for (u32 e = 0u; e < 3u; ++e) assert(fold[e] < k_limit[e] + 0.5); /* measuring adds that much */
    }
}

/* ---- Modulation ---- */

/* A root raised cosine with a roll-off of 0.2, t in symbols. */
static double pulse(double t)
{
    const double b = 0.2, x = 4.0 * b * t;
    if (fabs(t) < 1e-9) return 1.0 - b + 4.0 * b / PI;
    if (fabs(fabs(x) - 1.0) < 1e-9) return b / sqrt(2.0) * ((1.0 + 2.0 / PI) * sin(PI / 4.0 / b) + (1.0 - 2.0 / PI) * cos(PI / 4.0 / b));
    return (sin(PI * t * (1.0 - b)) + x * cos(PI * t * (1.0 + b))) / (PI * t * (1.0 - x * x));
}

/* A narrow station at 16 MS/s, with one twice as strong 1.5 MHz above, which folds right onto it. What comes out as unsigned
 * bytes at 250 kS/s has to give the audio tone and every symbol of a 4-level signal like DMR, at the right time. */
static void test_modulation(void)
{
    enum { IN = 640000, BY = 64, OUT = IN / BY, SYMBOLS = 180 };
    static const double k_station = 30000.0, k_fs = 16e6, k_baud = 4800.0;
    static u8 in[2 * IN] __attribute__((aligned(16))), bytes[2 * OUT + 2 * EBM_SDR_BURST];
    static i16 iq[2 * OUT + 2 * EBM_SDR_BURST];
    static double f[OUT];
    static ebm_sdr_decim_t d;
    i32 symbol[SYMBOLS];
    for (u32 k = 0u; k < SYMBOLS; ++k) symbol[k] = 2 * (i32)(rnd() >> 30) - 3;
    for (u32 data = 0u; data < 2u; ++data) {
        double phase = 0.0, above = 0.0, hz = 0.0, step = 0.0, worst = 0.0, sum = 0.0;
        for (u32 n = 0u; n < IN; ++n) {
            if (n % 64u == 0u) { /* the frequency, with straight lines in between */
                const double t = (n + 64u) / k_fs;
                double next = 3000.0 * sin(2.0 * PI * 1000.0 * t);
                if (data) {
                    const i32 k = (i32)(t * k_baud);
                    next = 0.0;
                    for (i32 j = k - 6; j <= k + 7; ++j)
                        if (j >= 0 && j < SYMBOLS) next += 648.0 * symbol[j] * pulse(t * k_baud - j);
                }
                step = (next - hz) / 64.0;
            }
            hz += step;
            phase += 2.0 * PI * (k_station + hz) / k_fs;
            above += 2.0 * PI * (k_station + 1500000.0) / k_fs;
            in[2u * n] = (u8)dithered(40.0 * cos(phase) + 80.0 * cos(above));
            in[2u * n + 1u] = (u8)dithered(40.0 * sin(phase) + 80.0 * sin(above));
        }
        assert(ebm_sdr_decim_init(&d, 16000000u, 250000u, EBM_SDR_CS8, 1u));
        const u32 out = ebm_pie_sdr_decim(&d, in, IN, iq);
        ebm_sdr_u8(iq, bytes, out);
        for (u32 m = 1u; m < out; ++m) {
            const double complex z = (bytes[2u * m] - 127.5) + I * (bytes[2u * m + 1u] - 127.5);
            const double complex y = (bytes[2u * m - 2u] - 127.5) + I * (bytes[2u * m - 1u] - 127.5);
            f[m] = carg(z * conj(y)) * 250000.0 / 2.0 / PI - k_station; /* half a sample before m */
        }
        if (!data) {
            double complex tone = 0.0;
            u32 n = 0u;
            for (u32 m = 100u; m < 100u + 9500u; ++m, ++n) tone += f[m] * cexp(-2.0 * I * PI * m / 250.0);
            tone *= 2.0 / n;
            for (u32 m = 100u; m < 100u + 9475u; m += 25u) { /* noise in the audio band */
                double e = 0.0;
                for (u32 j = 0u; j < 25u; ++j) e += f[m + j] - creal(tone * cexp(2.0 * I * PI * (m + j) / 250.0));
                sum += e * e / 625.0;
            }
            const double sinad = 10.0 * log10(cabs(tone) * cabs(tone) / 2.0 / (sum / 379.0));
            printf("narrow FM: deviation %.0f Hz instead of 3000, signal to noise and distortion %.1f dB\n", cabs(tone), sinad);
            assert(fabs(cabs(tone) - 3000.0) < 30.0 && sinad > 40.0);
        } else {
            for (u32 k = 8u; k < SYMBOLS - 8u; ++k) {
                double v = 0.0; /* matched filter around the middle of the symbol. The decimator is 10 samples late */
                const double middle = k / k_baud * 250000.0 + 10.0 + 0.5;
                for (i32 m = (i32)(middle - 6.0 * 250000.0 / k_baud); m <= (i32)(middle + 6.0 * 250000.0 / k_baud); ++m)
                    v += f[m] * pulse((m - middle) * k_baud / 250000.0) * k_baud / 250000.0;
                worst = fmax(worst, fabs(v / 648.0 - symbol[k]));
                sum += (v / 648.0 - symbol[k]) * (v / 648.0 - symbol[k]);
            }
            printf("4-level FSK: %d symbols, error %.3f rms and %.3f at most, where 1 would be a wrong symbol\n", SYMBOLS - 16,
                   sqrt(sum / (SYMBOLS - 16)), worst);
            assert(worst < 0.25);
        }
    }
}

/* ---- Harmonics ---- */

/* The planner against a search through all settings of the PLL. */
static void test_plan(void)
{
    u32 found = 0u, both = 0u;
    for (u32 round = 0u; round < 3000u; ++round) {
        static const u32 k_step[4] = { 1000000u, 500000u, 2000000u, 5000000u };
        ebm_tuner_t t = ebm_tuners[round % 4u];
        ebm_harmonic_plan_t p;
        u32 best = 256u;
        double widest = 0.0;
        if (round >= 400u) {
            t.pll_min = (u64)uniform(8e8, 5e9);
            t.pll_max = t.pll_min + (u64)uniform(0.0, 6e8);
            t.pll_step = k_step[rnd() % 4u];
            t.if_max = (u32)uniform(1e5, 2e7);
            t.if_min = (u32)uniform(0.0, 0.3 * t.if_max);
            for (u32 h = 0u; h < EBM_HARMONICS; ++h) t.loss_db[h] = (u8)(rnd() % 4u * 10u);
            t.mirrored = (u8)(rnd() >> 25);
        }
        const u32 h = rnd() % EBM_HARMONICS, span = (u32)uniform(0.0, 0.9 * t.if_max);
        const u64 rf = (u64)(uniform((double)t.pll_min, (double)t.pll_max) * ebm_harmonic_k[h] / 6.0 + uniform(-2e7, 2e7));
        for (u32 o = 0u; o < EBM_HARMONICS; ++o) {
            const i64 k = ebm_harmonic_k[o];
            u64 low = 0u, high = 0u;
            for (u64 pll = (t.pll_min + t.pll_step - 1u) / t.pll_step * t.pll_step; pll <= t.pll_max; pll += t.pll_step) {
                const i64 six = llabs(6 * (i64)rf - k * (i64)pll);
                if (six < 6 * ((i64)t.if_min + span / 2u) || six > 6 * ((i64)t.if_max - span / 2u)) continue;
                if (!low) low = pll;
                high = pll;
            }
            if (low == high) continue;
            double gap = (double)k;
            for (u32 other = 0u; other < EBM_HARMONICS; ++other)
                if (other != o) gap = fmin(gap, fabs((double)k - ebm_harmonic_k[other]));
            const double apart = gap * (double)(high - low) / 6.0;
            if (t.loss_db[o] < best || (t.loss_db[o] == best && apart > widest)) {
                best = t.loss_db[o];
                widest = apart;
            }
        }
        assert(ebm_harmonic_plan(&t, rf, span, &p) == (best < 256u));
        if (best == 256u) continue;
        ++found;
        both += (p.at[0] > 0) != (p.at[1] > 0);
        assert(fabs(p.apart - widest) <= 1.0);
        u32 taken = 0u;
        while (ebm_harmonic_k[taken] != abs(p.k)) ++taken;
        assert((p.k < 0) == (t.mirrored >> taken & 1u));
        for (u32 n = 0u; n < 2u; ++n) {
            const double at = (p.k < 0 ? -1.0 : 1.0) * (double)rf - p.k * (double)p.pll[n] / 6.0;
            assert(p.pll[n] >= t.pll_min && p.pll[n] <= t.pll_max && p.pll[n] % t.pll_step == 0u && fabs(at - p.at[n]) <= 0.51);
        }
        for (u32 o = 0u; o < EBM_HARMONICS; ++o) {
            const i32 k = (i32)ebm_harmonic_k[o];
            const double bins = k * (double)(p.pll[1] - p.pll[0]) / 6.0 / 16e6 * 1024.0;
            assert(fabs(ebm_harmonic_shift(&p, k, 1024u, 16000000u) + bins) <= 0.51);
            assert(ebm_harmonic_shift(&p, -k, 1024u, 16000000u) == -ebm_harmonic_shift(&p, k, 1024u, 16000000u));
        }
    }
    printf("planner: %u of 3000 frequencies in reach, all with the best pair of tunings, %u of them on both sides\n", found, both);
    assert(found > 1500u);
}

enum { LINES = 14, POINTS = 1024, AVERAGE = 8 };
typedef struct { double hz, level; i32 k; } line_t; /* k < 0: mirrored. k = 0: a spur at hz in the baseband */

static double in_baseband(const line_t *l, u64 pll)
{
    return (l->k < 0 ? -l->hz : l->hz) - l->k * (double)pll / 6.0;
}

/* Power spectrum of one tuning, with the same functions as on the chip. Lines outside the band are filtered out. The I/Q pair
 * is uneven, so everything has a mirror image at -26 dB. */
static void spectrum(const line_t *lines, u64 pll, u32 *power)
{
    static i16 iq[2][POINTS] __attribute__((aligned(16))), bins[2][2 * POINTS] __attribute__((aligned(16))), z[2 * POINTS];
    static u32 one[POINTS];
    double complex turn[LINES], step[LINES];
    for (u32 l = 0u; l < LINES; ++l) {
        const double f = in_baseband(&lines[l], pll);
        turn[l] = fabs(f) < 7.2e6 ? lines[l].level * cexp(I * uniform(0.0, 2.0 * PI)) : 0.0;
        step[l] = cexp(2.0 * I * PI * f / 16e6);
    }
    memset(power, 0, 4u * POINTS);
    for (u32 a = 0u; a < AVERAGE; ++a) {
        for (u32 n = 0u; n < POINTS; ++n) {
            double complex v = 0.0;
            for (u32 l = 0u; l < LINES; ++l) v += turn[l], turn[l] *= step[l];
            v += 0.05 * conj(v);
            assert(cabs(v) < 127.0); /* as set by a receiver's gain: clipping would add noise everywhere */
            iq[0][n] = (i16)(256 * dithered(creal(v)));
            iq[1][n] = (i16)(256 * dithered(cimag(v)));
        }
        for (u32 c = 0u; c < 2u; ++c) assert(ebm_fft_q15_scalar(iq[c], bins[c], POINTS, 1));
        for (u32 b = 0u; b < POINTS; ++b) { /* spectrum of I + j * spectrum of Q */
            z[2u * b] = (i16)(bins[0][2u * b] - bins[1][2u * b + 1u]);
            z[2u * b + 1u] = (i16)(bins[0][2u * b + 1u] + bins[1][2u * b]);
        }
        ebm_c99_cmag2_i16(z, one, POINTS);
        for (u32 b = 0u; b < POINTS; ++b) power[b] += one[b] / AVERAGE;
    }
}

static i32 bin_of(double hz)
{
    return (i32)lrint(hz / 16e6 * POINTS);
}

/* Two different signals can line up by chance. Returns 1 if a line or its mirror image does so in this pair of tunings. Nearer
 * than 8 bins, the side lobes of the FFT's window overlap at a level that test_images would notice. */
static int by_chance(const line_t *lines, const ebm_harmonic_plan_t *p)
{
    const i32 move = ebm_harmonic_shift(p, p->k, POINTS, 16000000u);
    for (u32 a = 0u; a < 2u * LINES; ++a)
        for (u32 b = 0u; b < 2u * LINES; ++b) {
            const double x = in_baseband(&lines[a / 2u], p->pll[0]), y = in_baseband(&lines[b / 2u], p->pll[1]);
            if ((a | b) == 0u || fabs(x) > 7.2e6 || fabs(y) > 7.2e6) continue;
            if (abs(bin_of(a & 1u ? -x : x) + move - bin_of(b & 1u ? -y : y)) < 8) return 1;
        }
    return 0;
}

/* One wanted signal for every k, among images that are 14 dB stronger, spurs and mirror images. Any harmonic can be mirrored. */
static void test_images(void)
{
    static u32 power[2][POINTS], kept[POINTS];
    u32 chance = 0u, named = 0u, lines_seen = 0u;
    for (u32 round = 0u; round < 10u * EBM_HARMONICS; ++round) {
        const u32 h = round % EBM_HARMONICS;
        ebm_tuner_t t = { 2000000000u, 2900000000u, 1000000u, 100000u, 6400000u, { 40u, 40u, 40u, 40u, 40u, 40u, 40u }, 0u };
        ebm_harmonic_plan_t p;
        i32 k[EBM_HARMONICS];
        t.mirrored = (u8)(rnd() >> 25);
        for (u32 o = 0u; o < EBM_HARMONICS; ++o) k[o] = t.mirrored >> o & 1u ? -(i32)ebm_harmonic_k[o] : (i32)ebm_harmonic_k[o];
        line_t lines[LINES] = { { (2450e6 + uniform(-2e7, 2e7)) * abs(k[h]) / 6.0, 1.5, k[h] } };
        t.loss_db[h] = 0u;
        assert(ebm_harmonic_plan(&t, (u64)lines[0].hz, 200000u, &p) && p.k == k[h]);
        lines[0].hz += uniform(-1e5, 1e5);
        do { /* the others: six in reach of the first tuning, five of the second, a spur and the offset at 0 */
            for (u32 l = 1u; l < LINES - 2u; ++l) {
                u32 o = rnd() % (EBM_HARMONICS - 1u);
                o += o >= h;
                lines[l].k = k[o];
                lines[l].level = 7.5;
                lines[l].hz = abs(k[o]) * (double)p.pll[l & 1u] / 6.0 + uniform(-6.4e6, 6.4e6);
            }
            lines[LINES - 2] = (line_t){ 2500000.0, 2.5, 0 };
            lines[LINES - 1] = (line_t){ 0.0, 1.0, 0 };
        } while (by_chance(lines, &p) && ++chance);
        spectrum(lines, p.pll[0], power[0]);
        spectrum(lines, p.pll[1], power[1]);
        ebm_harmonic_keep(power[0], power[1], kept, POINTS, ebm_harmonic_shift(&p, p.k, POINTS, 16000000u));

        const i32 at = bin_of(in_baseband(&lines[0], p.pll[0]));
        u32 image = 0u, left = 0u, wanted = 0u;
        for (i32 b = -POINTS / 2; b < POINTS / 2; ++b) {
            const u32 v = power[0][b & (POINTS - 1)], w = kept[b & (POINTS - 1)];
            if (abs(b - at) > 3) image = v > image ? v : image, left = w > left ? w : left;
            else wanted = w > wanted ? w : wanted;
        }
        assert(image > 15u * wanted && wanted > 100u * left); /* from 12 dB above to 20 dB below */
        for (u32 l = 0u; l < LINES; ++l) { /* what gets in where */
            const double x = in_baseband(&lines[l], p.pll[0]), y = in_baseband(&lines[l], p.pll[1]);
            if (fabs(x) > 7e6 || fabs(y) > 7e6 || abs(bin_of(x) - bin_of(in_baseband(&lines[0], p.pll[0]))) < (l ? 6 : 0)) continue;
            u32 near = 0u;
            for (u32 o = 0u; o < LINES; ++o) near += o != l && abs(bin_of(x) - bin_of(in_baseband(&lines[o], p.pll[0]))) < 6;
            if (near) continue;
            ++lines_seen;
            named += ebm_harmonic_of(&p, power[0], power[1], POINTS, 16000000u, (u32)bin_of(x) & (POINTS - 1)) == lines[l].k;
        }
    }
    printf("images: %u times, 14 dB stronger ones end up 20 dB below the wanted signal. %u more times, two lined up by chance\n",
           10u * EBM_HARMONICS, chance);
    printf("harmonic slope: right for %u of %u lines\n", named, lines_seen);
    assert(named * 10u > lines_seen * 9u); /* the others have a second line where another k would put them */
}

/* ---- The program, with a board around it ---- */

static u8 g_wire[16u << 20]; /* everything it has sent */
static u32 g_wired, g_open, g_break, g_away; /* after g_break more packets, the PC stays away for g_away cycles */
static u64 g_now, g_taken;
static int g_board; /* at the end of a serial line */
#define STEP 200u   /* cycles between two looks at the clock */

/* Cycles since the last call, at 240 MHz, but never more than without a serial line. With those, test_program() loses nothing at any rate, so the board
 * does not either, however slow or busy this PC is. In real time alone, a slow PC would lose every frame before it is full. */
static u32 elapsed(void)
{
    static u64 last;
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    const u64 now = (u64)t.tv_sec * 240000000u + (u64)t.tv_nsec * 240u / 1000u, since = now - last;
    last = now;
    return since < STEP ? (u32)since : STEP;
}

/* At the end of a serial line, this is real time or slower. It stands still while the PC does something else, so nothing gets lost. */
u32 cycles(void)
{
    return (u32)(g_now += g_board ? elapsed() : STEP);
}

static void flush(void)
{
    for (u32 done = 0u; g_board && done < g_wired;) {
        const ssize_t n = write(1, g_wire + done, g_wired - done);
        if (n <= 0) exit(1);
        done += (u32)n;
    }
    if (!g_board) return;
    g_wired = 0u;
    (void)elapsed(); /* waiting for the PC takes no time */
}

u32 ebm_host_ready(void)
{
    (void)cycles();
    return g_now >= g_taken;
}

void ebm_host_port(u32 offset, u32 v)
{
    assert(g_wired < sizeof g_wire && (offset || ++g_open < 64u)); /* a full packet would stall the PC */
    if (offset == 0u) {
        g_wire[g_wired++] = (u8)v;
    } else {
        assert(offset == 4u && v == 1u && g_open);
        g_open = 0u;
        g_taken = g_now + 5000u + rnd() % 15000u + (g_break && !--g_break ? g_away : 0u);
        flush();
    }
}

i32 ebm_host_input(void)
{
    struct pollfd p = { 0, POLLIN, 0 };
    u8 b;
    if (!g_board || poll(&p, 1, 0) <= 0) return -1;
    if (read(0, &b, 1u) != 1) exit(0);
    return b;
}

static void put(u8 b)
{
    assert(g_wired < sizeof g_wire && !g_open);
    g_wire[g_wired++] = b;
}

static void text(const char *t)
{
    while (*t) put((u8)*t++);
}

static void number(u32 v)
{
    char t[12];
    snprintf(t, sizeof t, "%u", v);
    text(t);
}

static void newline(void)
{
    put('\n');
    flush();
}

static void line(const char *name, u32 v)
{
    char t[12];
    snprintf(t, sizeof t, "=%08x", v);
    text(name);
    text(t);
    newline();
}

static void command(u8 expected)
{
    text("Send G to start");
    newline();
    while (g_board && ebm_host_input() != expected) (void)poll(NULL, 0, 1);
}

static void send_log(void) {}

static u32 temperature(void)
{
    return 100u;
}

/* The models above are too slow to stream with, and the C version gives the same. */
#define ebm_pie_sdr_decim(d, in, n, out) ebm_c99_sdr_decim(d, in, n, out)
#define main program
#include "../apps/sdr_dsp_bench_main.c"
#undef main

static u32 count(const char *what)
{
    u32 n = 0u;
    for (u32 k = 0u; k + strlen(what) <= g_wired; ++k) n += !memcmp(g_wire + k, what, strlen(what));
    return n;
}

static void test_program(void)
{
    assert(program() == 0);
    printf("program: %u results with ok=1, %u with ok=0, %u bytes sent\n", count(" ok=1\n"), count(" ok=0\n"), g_wired);
    assert(count(" ok=1\n") == 14u + 1u + 16u && count("results_ok=00000001\n") == 1u && count("DONE=") == 1u);
}

/* What is lost in real time must show in the numbers of the frames that follow, and in the closing record. */
static void test_loss(u32 away_ms)
{
    u32 at = 0u, frames = 0u, gaps = 0u, h[7];
    g_wired = 0u;
    g_break = 3000u;
    g_away = away_ms * 1000u * CPU_MHZ;
    stream_once(16u, 250000u, 1u);
    while (memcmp(g_wire + at, "EBM1\1\0", 6u)) ++at;
    for (;; at += 28u + h[5], ++frames) {
        memcpy(h, g_wire + at, sizeof h);
        assert(at + 28u + h[5] < g_wired && h[2] >= frames + gaps);
        assert(h[0] == 0x314d4245u && h[6] == ~ebm_crc32c(ebm_crc32c(~0u, g_wire + at, 24u), g_wire + at + 28, h[5]));
        if (g_wire[at + 5u] & 1u) break;
        gaps = h[2] - frames;
    }
    memcpy(h, g_wire + at + 28, 24u); /* produced, sent, lost */
    assert(gaps && g_work.lost == gaps && h[2] == frames && h[4] == gaps && h[0] == (frames + gaps) * FRAME && !g_wire[at + 52u]);
    assert(count(" ok=0\n") == 1u && frames == 250000u / FRAME);
    /* What fits into the buffers survives: up to 7 frames and 4 ms. */
    const double lasts = FRAME / 250.0;
    assert(gaps * lasts < away_ms && (gaps + 8u) * lasts + 4.0 > away_ms);
    printf("loss: a break of %u ms costs %u of %u frames, and all of them are accounted for\n", away_ms, gaps, frames + gaps);
}

int main(int argc, char **argv)
{
    const char *arg = argc > 1 ? argv[1] : "";
    g_board = !strcmp(arg, "--board");
    if (g_board) return program();
    if (!strcmp(arg, "--run")) return program() || fwrite(g_wire, 1u, g_wired, stdout) != g_wired;
    setvbuf(stdout, NULL, _IOLBF, 0u);
    if (*arg) read_listing(arg);
    test_exact();
    test_modulation();
    test_plan();
    test_images();
    test_response();
    test_program();
    test_loss(125u);
    test_loss(9500u); /* more than 2^31 cycles, but less than the program's patience */
    if (*arg) printf("%u instructions of the ESP32-S3 executed\n", g_executed);
    puts("multiband_sdr: ALL CHECKS PASSED");
    return 0;
}
