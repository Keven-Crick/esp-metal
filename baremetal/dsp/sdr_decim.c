/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "sdr_decim.h"
#include "crc32c.h"

typedef u32 __attribute__((may_alias)) word;

/* Coefficients in 1/32768. Stage 2 also makes up for the gain of stage 1, which is not always a power of two. */
typedef struct {
    u8 r;
    u8 first[2]; /* the part of r that C takes with I and Q in one word, for 4-bit and 8-bit samples: I must not outgrow 16 bits */
    u8 block;    /* a multiple of 16, so that block * r input samples fit ebm_sdr_decim_t.x */
    i8 shift;
    i16 droop[5];
} rate_t;

static const rate_t k_rates[7] = {
    { 4, { 4, 4 }, 160, -2, { 265, -859, -2295, 3928, 15275 } },
    { 5, { 5, 5 }, 128, -1, { 272, -883, -2368, 4012, 15666 } },
    { 8, { 8, 4 }, 80, 1, { 268, -865, -2331, 3909, 15327 } },
    { 10, { 10, 5 }, 64, 2, { 275, -886, -2391, 4001, 15701 } },
    { 16, { 16, 4 }, 32, 4, { 270, -866, -2340, 3905, 15340 } },
    { 20, { 10, 5 }, 32, 5, { 276, -887, -2397, 3998, 15709 } },
    { 40, { 10, 5 }, 16, 8, { 277, -888, -2399, 3999, 15713 } },
};
/* Every second coefficient of the half-band filter. The others are 0, except for the 16384 in the middle. */
static const i16 k_half[10] = { -21, 53, -116, 222, -389, 648, -1055, 1753, -3268, 10359 };

/* I + 65536 * Q for every byte of two signed 4-bit values. */
static u32 pack4_sum[256];

/* v / 2^shift, clipped to 16 bits. Right shifts of negative numbers are arithmetic, as GCC and Clang define them. */
static inline i32 scale(i32 v, u32 shift)
{
    const u32 limit = 32768u << shift;
    return (u32)v + limit < 2u * limit ? v >> shift : v >> 31 ^ 32767;
}

#if defined(S3)
/* sdr_decim_s3.S. All pointers but y are 16-byte aligned. A group is 16 samples, a vector 8 values. */
void ebm_sdr_split_pack4(const u8 *in, i16 *i, i16 *q, u32 groups);
void ebm_sdr_split_cs8(const u8 *in, i16 *i, i16 *q, u32 groups);
void ebm_sdr_copy(i16 *to, const i16 *from, u32 vectors);
/* n outputs of one filter. ebm_sdr_fir_half writes every second i16 of y. */
typedef void fir_t(const i16 *x, const i16 *taps, i16 *y, u32 n, u32 shift, const u32 *half_step);
fir_t ebm_sdr_fir_r4, ebm_sdr_fir_r5, ebm_sdr_fir_r8, ebm_sdr_fir_r10, ebm_sdr_fir_r16, ebm_sdr_fir_r20, ebm_sdr_fir_r40;
fir_t ebm_sdr_fir_droop, ebm_sdr_fir_half;
static const struct { fir_t *run; u32 vectors; } k_stage1[7] = {
    { ebm_sdr_fir_r4, 2u }, { ebm_sdr_fir_r5, 3u }, { ebm_sdr_fir_r8, 3u }, { ebm_sdr_fir_r10, 5u },
    { ebm_sdr_fir_r16, 6u }, { ebm_sdr_fir_r20, 8u }, { ebm_sdr_fir_r40, 15u }
};

/* Window m starts at sample first + m * decim, but vectors load from multiples of 8. So each way a window can start within a
 * vector has its own copy of the coefficients, shifted into place with zeros around them. */
static void place(i16 *taps, const i16 *h, u32 n, u32 first, u32 decim, u32 vectors)
{
    const u32 starts = decim & 1u ? 8u : decim & 2u ? 4u : decim & 4u ? 2u : 1u;
    for (u32 s = 0u; s < starts; ++s)
        for (u32 k = 0u; k < 8u * vectors; ++k) {
            const u32 at = k - (first + s * decim) % 8u;
            *taps++ = at < n ? h[at] : 0;
        }
}

/* Samples in x before the open block. Stage 1 looks back 2r - 2 of them, and the block starts at a whole vector. */
static u32 lead(u32 r)
{
    return (2u * r - 2u + 7u) & ~7u;
}

static void pie_init(ebm_sdr_decim_t *d, const i16 *droop)
{
    i16 h[3u * 40u - 2u];
    const u32 r = d->r, n = 3u * r - 2u;
    for (u32 k = 0u; k < n; ++k) { /* three runs of r ones, convolved */
        u32 sum = 0u;
        for (u32 m = k < r ? 0u : k - r + 1u; m <= k && m < 2u * r - 1u; ++m) sum += m < r ? m + 1u : 2u * r - 1u - m;
        h[k] = (i16)sum;
    }
    place(d->taps1, h, n, lead(r) - (2u * r - 2u), r, k_stage1[d->rate].vectors);
    for (u32 k = 0u; k < 10u; ++k) h[k] = droop[k < 5u ? k : 9u - k];
    place(d->taps2, h, 10u, 0u, 2u, 2u);
    for (u32 k = 0u; k < 39u; ++k) h[k] = k == 19u ? 16384 : k & 1u ? 0 : k_half[k < 19u ? k / 2u : 19u - k / 2u];
    place(d->taps3, h, 39u, 0u, 2u, 6u);
    d->half_step[0][0] = 1u << (d->shift + 7); /* x is 256 times larger than bytes */
    d->half_step[1][0] = 1u << 14;
    d->half_step[2][0] = 1u << (d->half_shift - 1u);
}
#endif

int ebm_sdr_decim_init(ebm_sdr_decim_t *d, u32 fs_in, u32 fs_out, u32 fmt, u32 gain)
{
    u32 at = 0u;
    if (!d || !fs_out || fmt > EBM_SDR_CS8 || gain > 6u) return 0;
    while (at < 7u && (u64)fs_out * (4u * k_rates[at].r) != fs_in) ++at;
    if (at == 7u) return 0;
    const rate_t *k = &k_rates[at];

    for (u32 n = 0u; n < sizeof *d; ++n) ((u8 *)d)[n] = 0u;
    d->fmt = fmt;
    d->r = k->r;
    d->first = d->left = k->first[fmt];
    d->second = d->r / d->first;
    d->rate = at;
    d->block = k->block;
    d->shift = k->shift;
    d->half_shift = 15u - gain;
    if (!pack4_sum[1])
        for (u32 b = 0u; b < 256u; ++b) {
            const i32 i = (i32)(b & 15u) - (i32)(b << 1 & 16u), q = (i32)(b >> 4) - (i32)(b >> 3 & 16u);
            pack4_sum[b] = (u32)i + ((u32)q << 16);
        }
#if defined(S3)
    pie_init(d, k->droop);
#endif
    return 1;
}

/* The filters of the C version. x and y hold I, Q, I, Q ..., and each call handles one of the two. Stages 2 and 3 make two
 * outputs at a time, because these share most of their samples. The coefficients add up to less than 2 in size, so no sum
 * reaches 2^31. The attribute keeps GCC from carrying samples over in registers, of which there are too few. */
#define FILTER static __attribute__((optimize("no-predictive-commoning"))) void

FILTER droop(const i16 *restrict x, const i16 *restrict h, i16 *restrict y, u32 n)
{
    const i32 h0 = h[0], h1 = h[1], h2 = h[2], h3 = h[3], h4 = h[4];
    for (; n; n -= 2u, x += 8, y += 4) {
        const i32 x2 = x[4], x3 = x[6], x4 = x[8], x5 = x[10], x6 = x[12], x7 = x[14], x8 = x[16], x9 = x[18];
        y[0] = (i16)scale(16384 + h0 * (x[0] + x9) + h1 * (x[2] + x8) + h2 * (x2 + x7) + h3 * (x3 + x6) + h4 * (x4 + x5), 15u);
        y[2] = (i16)scale(16384 + h0 * (x2 + x[22]) + h1 * (x3 + x[20]) + h2 * (x4 + x9) + h3 * (x5 + x8) + h4 * (x6 + x7), 15u);
    }
}

FILTER half(const i16 *restrict x, i16 *restrict y, u32 n, u32 shift)
{
    const i32 round = 1 << (shift - 1u);
    for (; n; n -= 2u, x += 8, y += 4) {
        i32 a = round + 16384 * x[38], b = round + 16384 * x[42], low = x[0], high = x[80];
#pragma GCC unroll 10
        for (u32 k = 0u; k < 10u; ++k) {
            const i32 next_low = x[4u * k + 4u], next_high = x[76u - 4u * k];
            a += k_half[k] * (low + next_high);
            b += k_half[k] * (next_low + high);
            low = next_low;
            high = next_high;
        }
        y[0] = (i16)scale(a, shift);
        y[2] = (i16)scale(b, shift);
    }
}

/* The second part of stage 1, by 2, 4 or 8. It is a third-order CIC filter too, but written as a sum over its window. */
static const i16 k_part[3][11] = { { 1, 3 }, { 1, 3, 6, 10, 12 }, { 1, 3, 6, 10, 15, 21, 28, 36, 42, 46, 48 } };
#define PART(by, row) \
    FILTER part##by(const i16 *restrict x, i16 *restrict y, u32 n, u32 shift) \
    { \
        for (; n; --n, x += 2 * by, y += 2) { \
            i32 sum = 1 << (shift - 1u); \
            _Pragma("GCC unroll 11") \
            for (u32 k = 0u; k < 3u * by / 2u - 1u; ++k) sum += k_part[row][k] * (x[2u * k] + x[6u * by - 6u - 2u * k]); \
            *y = (i16)(sum >> shift); \
        } \
    }
PART(2, 0)
PART(4, 1)
PART(8, 2)

static void copy(i16 *to, const i16 *from, u32 words)
{
    word *t = (word *)(void *)to;
    const word *f = (const word *)(const void *)from;
    for (; words; --words) *t++ = *f++;
}

/* Everything after the first part of stage 1, for a full block. */
static __attribute__((noinline)) u32 finish(ebm_sdr_decim_t *d, i16 *out)
{
    const u32 n = d->block, by = d->second, shift = (u32)(d->fmt == EBM_SDR_CS8 ? d->shift : d->shift - 4);
    for (u32 c = 0u; c < 2u; ++c) {
        if (by > 1u) (by == 2u ? part2 : by == 4u ? part4 : part8)(d->t + c, d->a + 16u + c, n, shift);
        droop(d->a + c, k_rates[d->rate].droop, d->b + 74u + c, n / 2u);
        half(d->b + c, out + c, n / 4u, d->half_shift);
    }
    copy(d->t, d->t + 2u * n * by, 2u * by - 2u);
    copy(d->a, d->a + 2u * n, 8u);
    copy(d->b, d->b + n, 37u);
    d->fill = 0u;
    return n / 4u;
}

/* The first part of stage 1, for constant first and fmt, so that the compiler can unroll the inner loop. */
static inline __attribute__((always_inline)) u32 stage1(ebm_sdr_decim_t *d, const u8 *in, u32 n, i16 *out, const u32 first,
                                                         const u32 fmt)
{
    const u32 size = fmt + 1u, block = d->block * d->second;
    /* If there is no second part, this one leads to stage 2. There, 4-bit samples have to become 16 times larger. */
    const u32 up = d->second > 1u ? 0u : (u32)(fmt ? -d->shift : 4 - d->shift);
    word *const begin = (word *)(void *)(d->second > 1u ? d->t + 4u * d->second - 4u : d->a + 16);
    u32 s1 = d->i[0], s2 = d->i[1], s3 = d->i[2], o1 = d->c[0], o2 = d->c[1], o3 = d->c[2], made = 0u;
/* I + 65536 * Q goes into the sums. */
#define ADD(p) \
    do { \
        s1 += fmt ? (u32)(i32)(i8)(p)[0] + ((u32)(i32)(i8)(p)[1] << 16) : pack4_sum[(p)[0]]; \
        s2 += s1; \
        s3 += s2; \
    } while (0)
/* Two i16 come out. The 32768 keeps a negative I from taking 1 from Q. */
#define OUTPUT(to) \
    do { \
        const u32 u1 = s3 - o1, u2 = u1 - o2, u3 = u2 - o3; \
        o1 = s3; \
        o2 = u1; \
        o3 = u2; \
        (to) = ((u3 << up) + 32768u) ^ 32768u; \
    } while (0)
    while (n) {
        word *to = begin + d->fill;
        u32 whole = d->left == first ? n / first : 0u;
        if (whole > block - d->fill) whole = block - d->fill;
        d->fill += whole;
        n -= whole * first;
        for (; whole; --whole, in += size * first, ++to) {
#pragma GCC unroll 16
            for (u32 k = 0u; k < first; ++k) ADD(in + size * k);
            OUTPUT(*to);
        }
        if (d->fill < block) { /* only part of a group is left, or missing */
            u32 k = d->left < n ? d->left : n;
            n -= k;
            d->left -= k;
            for (; k; --k, in += size) ADD(in);
            if (!d->left) {
                d->left = first;
                OUTPUT(begin[d->fill]);
                ++d->fill;
            }
        }
        if (d->fill == block) made += finish(d, out + 2u * made);
    }
    d->i[0] = s1, d->i[1] = s2, d->i[2] = s3;
    d->c[0] = o1, d->c[1] = o2, d->c[2] = o3;
    return made;
#undef OUTPUT
#undef ADD
}

u32 ebm_c99_sdr_decim(ebm_sdr_decim_t *d, const u8 *in, u32 n, i16 *out)
{
    if (!d || !in || !out || !d->r) return 0u;
    if (d->fmt == EBM_SDR_CS8) return d->first == 4u ? stage1(d, in, n, out, 4u, 1u) : stage1(d, in, n, out, 5u, 1u);
    switch (d->first) {
    case 4u: return stage1(d, in, n, out, 4u, 0u);
    case 5u: return stage1(d, in, n, out, 5u, 0u);
    case 8u: return stage1(d, in, n, out, 8u, 0u);
    case 10u: return stage1(d, in, n, out, 10u, 0u);
    default: return stage1(d, in, n, out, 16u, 0u);
    }
}

#if defined(S3)
/* All three stages for the input that is there, as far as it completes groups of 16 outputs of stage 1. In every stage, a group
 * starts at a whole vector. Stage 1 is a plain filter here. Its impulse response is that of the sums in the C version, so the
 * results are the same. */
static u32 pie_filter(ebm_sdr_decim_t *d, i16 *out)
{
    const u32 from = d->done, n = (d->fill / d->r & ~15u) - from, all = d->block;
    if (!n) return 0u;
    d->done += n;
    for (u32 c = 0u; c < 2u; ++c) {
        i16 *x = d->x[c], *a = d->a + c * 168u, *b = d->b + c * 120u;
        k_stage1[d->rate].run(x + from * d->r, d->taps1, a + 8u + from, n, (u32)(d->shift + 8), d->half_step[0]);
        ebm_sdr_fir_droop(a + from, d->taps2, b + 37u + from / 2u, n / 2u, 15u, d->half_step[1]);
        ebm_sdr_fir_half(b + from / 2u, d->taps3, out + c, n / 4u, d->half_shift, d->half_step[2]);
        if (d->done < all) continue;
        ebm_sdr_copy(x, x + all * d->r, lead(d->r) / 8u); /* what the next block looks back to */
        ebm_sdr_copy(a, a + all, 1u);
        ebm_sdr_copy(b, b + all / 2u, 5u);
    }
    if (d->done == all) d->fill = d->done = 0u;
    return n / 4u;
}

u32 ebm_pie_sdr_decim(ebm_sdr_decim_t *d, const u8 *in, u32 n, i16 *out)
{
    if (!d || !in || !out || !d->r) return 0u;
    const u32 full = d->block * d->r, size = d->fmt + 1u;
    u32 made = 0u;
    while (n) {
        i16 *i = d->x[0] + lead(d->r) + d->fill, *q = d->x[1] + lead(d->r) + d->fill;
        u32 m = full - d->fill;
        if (m > n) m = n;
        n -= m;
        d->fill += m;
        if (m >= 16u && !(((uptr)in | (uptr)i) & 15u)) {
            const u32 groups = m / 16u;
            (d->fmt == EBM_SDR_CS8 ? ebm_sdr_split_cs8 : ebm_sdr_split_pack4)(in, i, q, groups);
            in += 16u * size * groups;
            i += 16u * groups;
            q += 16u * groups;
            m %= 16u;
        }
        for (; m; --m, in += size) {
            *i++ = (i16)(d->fmt == EBM_SDR_CS8 ? in[0] << 8 : in[0] << 12);
            *q++ = (i16)(d->fmt == EBM_SDR_CS8 ? in[1] << 8 : (in[0] & 0xf0) << 8);
        }
        made += pie_filter(d, out + 2u * made);
    }
    return made;
}
#else
u32 ebm_pie_sdr_decim(ebm_sdr_decim_t *d, const u8 *in, u32 n, i16 *out)
{
    return ebm_c99_sdr_decim(d, in, n, out);
}
#endif

void ebm_sdr_u8(const i16 *iq, u8 *out, u32 n)
{
    for (n *= 2u; n; --n) *out++ = (u8)((*iq++ >> 8) + 128);
}

static void put32(u8 *p, u32 v)
{
    p[0] = (u8)v;
    p[1] = (u8)(v >> 8);
    p[2] = (u8)(v >> 16);
    p[3] = (u8)(v >> 24);
}

static u32 header(u8 *frame, u32 flags, u32 seq, u32 n, u32 bytes)
{
    const u32 head[6] = { 0x314d4245u, 1u | flags << 8, seq, 0u, n, bytes }; /* "EBM1" */
    for (u32 k = 0u; k < 6u; ++k) put32(frame + 4u * k, head[k]);
    return ebm_crc32c(0xffffffffu, frame, 24u);
}

u32 ebm_sdr_open(u8 *frame, u32 seq, u32 n, int u8_iq)
{
    return u8_iq ? header(frame, 0u, seq, n, 2u * n) : header(frame, 4u, seq, 2u * n, 4u * n);
}

void ebm_sdr_seal(u8 *frame, u32 crc)
{
    put32(frame + 24, ~crc);
}

void ebm_sdr_close(u8 *frame, u32 seq, u32 lost, u64 samples, int ok)
{
    const u32 body[6] = { (u32)samples, (u32)(samples >> 32), seq - lost, 0u, lost, 0u };
    for (u32 k = 0u; k < 6u; ++k) put32(frame + 28u + 4u * k, body[k]);
    frame[52] = ok ? 1u : 0u;
    ebm_sdr_seal(frame, ebm_crc32c(header(frame, 1u, seq, 0u, 25u), frame + 28, 25u));
}
