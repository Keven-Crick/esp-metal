/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level hardware AES-256 (0x6003A000), SHA-256 (0x6003B000), and RF-free TRNG
 * (S3 0x6003507C / C3 0x600260B0) + portable C99 reference implementations. */
#include "crypto_hw.h"
#include "ebm_telemetry.h"

static inline u32 load_be32(const u8 *p)
{
    return ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | (u32)p[3];
}

static inline void store_be32(u8 *p, u32 v)
{
    p[0] = (u8)(v >> 24);
    p[1] = (u8)(v >> 16);
    p[2] = (u8)(v >> 8);
    p[3] = (u8)(v & 0xffu);
}

static inline u32 load_le32(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static inline void store_le32(u8 *p, u32 v)
{
    p[0] = (u8)(v & 0xffu);
    p[1] = (u8)((v >> 8) & 0xffu);
    p[2] = (u8)((v >> 16) & 0xffu);
    p[3] = (u8)((v >> 24) & 0xffu);
}

static inline u32 rotr32(u32 x, u32 n) { return (x >> n) | (x << (32u - n)); }

static int bytes_eq(const u8 *a, const u8 *b, u32 n)
{
    u32 diff = 0u;
    for (u32 i = 0u; i < n; ++i) diff |= (u32)(a[i] ^ b[i]);
    return diff == 0u;
}

static void ctr128_inc(u8 ctr[16])
{
    for (int i = 15; i >= 0; --i) {
        ctr[i] = (u8)(ctr[i] + 1u);
        if (ctr[i] != 0u) break;
    }
}

u32 ebm_crypto_fill_prbs(u8 *buf, u32 len, u32 state)
{
    u32 x = state ? state : 0x11b0ae52u;
    u32 i = 0u;
    while (i + 4u <= len) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        store_le32(buf + i, x);
        i += 4u;
    }
    while (i < len) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        buf[i++] = (u8)(x & 0xffu);
    }
    return x;
}

/* ==================== Portable C99 AES-256 (NIST FIPS-197) ==================== */

static const u8 k_aes_sbox[256] = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

static u8 g_aes_rsbox[256];

static inline u8 gf_xtime(u8 x)
{
    return (u8)((x << 1) ^ ((x & 0x80u) ? 0x1bu : 0x00u));
}

static void aes_mix_columns(u8 s[16])
{
    for (u32 c = 0u; c < 4u; ++c) {
        u8 *p = s + 4u * c;
        u8 a0 = p[0], a1 = p[1], a2 = p[2], a3 = p[3];
        u8 x = (u8)(a0 ^ a1 ^ a2 ^ a3);
        p[0] ^= (u8)(x ^ gf_xtime((u8)(a0 ^ a1)));
        p[1] ^= (u8)(x ^ gf_xtime((u8)(a1 ^ a2)));
        p[2] ^= (u8)(x ^ gf_xtime((u8)(a2 ^ a3)));
        p[3] ^= (u8)(x ^ gf_xtime((u8)(a3 ^ a0)));
    }
}

static u32 sub_word(u32 w)
{
    return ((u32)k_aes_sbox[(w >> 24) & 0xffu] << 24) |
           ((u32)k_aes_sbox[(w >> 16) & 0xffu] << 16) |
           ((u32)k_aes_sbox[(w >> 8)  & 0xffu] << 8)  |
           ((u32)k_aes_sbox[w & 0xffu]);
}

void ebm_aes256_sw_init(ebm_aes256_sw_t *ctx, const u8 key[32])
{
    for (u32 i = 0u; i < 256u; ++i) g_aes_rsbox[k_aes_sbox[i]] = (u8)i;
    for (u32 i = 0u; i < 8u; ++i) ctx->rk[i] = load_be32(key + 4u * i);
    u8 rc = 1u;
    for (u32 i = 8u; i < 60u; ++i) {
        u32 t = ctx->rk[i - 1u];
        if ((i & 7u) == 0u) {
            t = sub_word((t << 8) | (t >> 24)) ^ ((u32)rc << 24);
            rc = gf_xtime(rc);
        } else if ((i & 7u) == 4u) {
            t = sub_word(t);
        }
        ctx->rk[i] = ctx->rk[i - 8u] ^ t;
    }
}

static void add_round_key(u8 s[16], const u32 rk[4])
{
    for (u32 c = 0u; c < 4u; ++c) {
        u32 w = rk[c];
        s[4u * c + 0u] ^= (u8)(w >> 24);
        s[4u * c + 1u] ^= (u8)(w >> 16);
        s[4u * c + 2u] ^= (u8)(w >> 8);
        s[4u * c + 3u] ^= (u8)(w & 0xffu);
    }
}

__attribute__((noinline))
void ebm_aes256_sw_ecb_enc(const ebm_aes256_sw_t *ctx, const u8 in[16], u8 out[16])
{
    u8 s[16];
    for (u32 i = 0u; i < 16u; ++i) s[i] = in[i];
    add_round_key(s, &ctx->rk[0]);

    for (u32 r = 1u; r <= 14u; ++r) {
        for (u32 i = 0u; i < 16u; ++i) s[i] = k_aes_sbox[s[i]];
        /* ShiftRows */
        u8 t = s[1];  s[1] = s[5];  s[5] = s[9];  s[9] = s[13]; s[13] = t;
        t = s[2];     s[2] = s[10]; s[10] = t;
        t = s[6];     s[6] = s[14]; s[14] = t;
        t = s[15];    s[15] = s[11]; s[11] = s[7]; s[7] = s[3]; s[3] = t;
        if (r < 14u) aes_mix_columns(s);
        add_round_key(s, &ctx->rk[4u * r]);
    }
    for (u32 i = 0u; i < 16u; ++i) out[i] = s[i];
}

__attribute__((noinline))
void ebm_aes256_sw_ecb_dec(const ebm_aes256_sw_t *ctx, const u8 in[16], u8 out[16])
{
    u8 s[16];
    for (u32 i = 0u; i < 16u; ++i) s[i] = in[i];
    add_round_key(s, &ctx->rk[56]);

    for (u32 r = 13u; ; --r) {
        /* InvShiftRows */
        u8 t = s[13]; s[13] = s[9];  s[9] = s[5];  s[5] = s[1];  s[1] = t;
        t = s[2];     s[2] = s[10];  s[10] = t;
        t = s[6];     s[6] = s[14];  s[14] = t;
        t = s[3];     s[3] = s[7];   s[7] = s[11]; s[11] = s[15]; s[15] = t;
        for (u32 i = 0u; i < 16u; ++i) s[i] = g_aes_rsbox[s[i]];
        add_round_key(s, &ctx->rk[4u * r]);
        if (r == 0u) break;
        /* Compact exact InvMixColumns: pre-mix (04*a0^04*a2), then MixColumns */
        for (u32 c = 0u; c < 4u; ++c) {
            u8 *p = s + 4u * c;
            u8 u = gf_xtime(gf_xtime((u8)(p[0] ^ p[2])));
            u8 v = gf_xtime(gf_xtime((u8)(p[1] ^ p[3])));
            p[0] ^= u; p[1] ^= v; p[2] ^= u; p[3] ^= v;
        }
        aes_mix_columns(s);
    }
    for (u32 i = 0u; i < 16u; ++i) out[i] = s[i];
}

void ebm_aes256_sw_ctr_blocks(const ebm_aes256_sw_t *ctx, u8 ctr[16],
                              const u8 *in, u8 *out, u32 n_blocks)
{
    u8 ks[16];
    for (u32 b = 0u; b < n_blocks; ++b) {
        ebm_aes256_sw_ecb_enc(ctx, ctr, ks);
        ctr128_inc(ctr);
        const u8 *pi = in + 16u * b;
        u8 *po = out + 16u * b;
        for (u32 i = 0u; i < 16u; ++i) po[i] = (u8)(pi[i] ^ ks[i]);
    }
}

/* ==================== Portable C99 SHA-256 (NIST FIPS-180-4) ==================== */

static const u32 k_sha256_k[64] = {
    0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
    0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
    0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
    0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
    0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
    0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
    0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
    0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u
};

static void sha256_sw_compress(u32 h[8], const u8 block[64])
{
    u32 w[64];
    for (u32 i = 0u; i < 16u; ++i) w[i] = load_be32(block + 4u * i);
    for (u32 i = 16u; i < 64u; ++i) {
        u32 s0 = rotr32(w[i - 15u], 7u) ^ rotr32(w[i - 15u], 18u) ^ (w[i - 15u] >> 3);
        u32 s1 = rotr32(w[i - 2u], 17u) ^ rotr32(w[i - 2u], 19u) ^ (w[i - 2u] >> 10);
        w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }
    u32 a = h[0], b = h[1], c = h[2], d = h[3];
    u32 e = h[4], f = h[5], g = h[6], hh = h[7];
    for (u32 i = 0u; i < 64u; ++i) {
        u32 S1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
        u32 ch = (e & f) ^ ((~e) & g);
        u32 t1 = hh + S1 + ch + k_sha256_k[i] + w[i];
        u32 S0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
        u32 maj = (a & b) ^ (a & c) ^ (b & c);
        u32 t2 = S0 + maj;
        hh = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d;
    h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
}

void ebm_sha256_sw_init(ebm_sha256_sw_t *ctx)
{
    ctx->h[0] = 0x6a09e667u; ctx->h[1] = 0xbb67ae85u;
    ctx->h[2] = 0x3c6ef372u; ctx->h[3] = 0xa54ff53au;
    ctx->h[4] = 0x510e527fu; ctx->h[5] = 0x9b05688cu;
    ctx->h[6] = 0x1f83d9abu; ctx->h[7] = 0x5be0cd19u;
    ctx->total_lo = 0u;
    ctx->total_hi = 0u;
    ctx->buf_len = 0u;
}

void ebm_sha256_sw_update(ebm_sha256_sw_t *ctx, const u8 *data, u32 len)
{
    u32 prev = ctx->total_lo;
    ctx->total_lo += len;
    if (ctx->total_lo < prev) ctx->total_hi++;

    u32 off = 0u;
    if (ctx->buf_len > 0u) {
        while (off < len && ctx->buf_len < 64u) ctx->buf[ctx->buf_len++] = data[off++];
        if (ctx->buf_len == 64u) {
            sha256_sw_compress(ctx->h, ctx->buf);
            ctx->buf_len = 0u;
        }
    }
    while (off + 64u <= len) {
        sha256_sw_compress(ctx->h, data + off);
        off += 64u;
    }
    while (off < len) ctx->buf[ctx->buf_len++] = data[off++];
}

void ebm_sha256_sw_final(ebm_sha256_sw_t *ctx, u8 out[32])
{
    u32 bits_hi = (ctx->total_hi << 3) | (ctx->total_lo >> 29);
    u32 bits_lo = ctx->total_lo << 3;
    ctx->buf[ctx->buf_len++] = 0x80u;
    if (ctx->buf_len > 56u) {
        while (ctx->buf_len < 64u) ctx->buf[ctx->buf_len++] = 0u;
        sha256_sw_compress(ctx->h, ctx->buf);
        ctx->buf_len = 0u;
    }
    while (ctx->buf_len < 56u) ctx->buf[ctx->buf_len++] = 0u;
    store_be32(ctx->buf + 56u, bits_hi);
    store_be32(ctx->buf + 60u, bits_lo);
    sha256_sw_compress(ctx->h, ctx->buf);
    for (u32 i = 0u; i < 8u; ++i) store_be32(out + 4u * i, ctx->h[i]);
}

__attribute__((noinline))
void ebm_sha256_sw_oneshot(const u8 *data, u32 len, u8 out[32])
{
    ebm_sha256_sw_t c;
    ebm_sha256_sw_init(&c);
    ebm_sha256_sw_update(&c, data, len);
    ebm_sha256_sw_final(&c, out);
}

/* ==================== Direct TRM Hardware Drivers (S3 & C3) ==================== */

#if !defined(EBM_HOST) && (defined(S3) || defined(C3))

#define AES_BASE       0x6003a000u
#define AES_REG(off)   EBM_REG(AES_BASE + (off))
#define SHA_BASE       0x6003b000u
#define SHA_REG(off)   EBM_REG(SHA_BASE + (off))
#define SYSCON_WCLKEN  EBM_REG(0x60026014u)

#if defined(S3)
#define CR_SYS_CLK0    0x600c0018u
#define CR_SYS_CLK1    0x600c001cu
#define CR_SYS_RST0    0x600c0020u
#define CR_SYS_RST1    0x600c0024u
#define CR_RTC_CLKCONF 0x60008074u
#define CR_RNG_DATA    0x6003507cu /* ESP32-S3 WDEV_RND_REG */
#else /* C3 */
#define CR_SYS_CLK0    0x600c0010u
#define CR_SYS_CLK1    0x600c0014u
#define CR_SYS_RST0    0x600c0018u
#define CR_SYS_RST1    0x600c001cu
#define CR_RTC_CLKCONF 0x60008070u
#define CR_RNG_DATA    0x600260b0u /* ESP32-C3 SYSCON_RND_DATA_REG */
#endif

void ebm_aes_hw_enable(void)
{
    EBM_REG(CR_SYS_CLK1) |= EBM_BIT(1); /* SYSTEM_CRYPTO_AES_CLK_EN */
    EBM_REG(CR_SYS_RST1) |= EBM_BIT(1);
    ebm_memw();
    /* Clear CRYPTO_AES_RST (bit 1) AND CRYPTO_DS_RST (bit 4) so AES is not held in reset. */
    EBM_REG(CR_SYS_RST1) &= ~(EBM_BIT(1) | EBM_BIT(4));
    ebm_memw();
    AES_REG(0x90u) = 0u; /* AES_DMA_ENABLE = 0 (CPU block mode) */
    AES_REG(0x44u) = 0u; /* AES_ENDIAN = 0 (standard LE word byte mapping) */
    ebm_memw();
}

void ebm_aes_hw_disable(void)
{
    EBM_REG(CR_SYS_RST1) |= EBM_BIT(1);
    EBM_REG(CR_SYS_CLK1) &= ~EBM_BIT(1);
    ebm_memw();
}

static int aes_hw_wait_idle(void)
{
    u32 t0 = cycles();
    while (AES_REG(0x4cu) != 0u) {
        if ((u32)(cycles() - t0) > 10000u * (u32)CPU_MHZ) return 0;
    }
    return 1;
}

static void aes_hw_load_key256(const u8 key[32], int encrypt)
{
    /* AES_MODE_REG: 2 = AES-256 encrypt, 6 = AES-256 decrypt */
    AES_REG(0x40u) = encrypt ? 2u : 6u;
    for (u32 i = 0u; i < 8u; ++i) {
        AES_REG(0x00u + 4u * i) = load_le32(key + 4u * i);
    }
    ebm_memw();
}

__attribute__((noinline))
int ebm_aes256_hw_ecb(const u8 key[32], const u8 in[16], u8 out[16], int encrypt)
{
    if (!aes_hw_wait_idle()) return 0;
    aes_hw_load_key256(key, encrypt);
    AES_REG(0x20u) = load_le32(in + 0u);
    AES_REG(0x24u) = load_le32(in + 4u);
    AES_REG(0x28u) = load_le32(in + 8u);
    AES_REG(0x2cu) = load_le32(in + 12u);
    AES_REG(0x48u) = 1u;
    if (!aes_hw_wait_idle()) return 0;
    store_le32(out + 0u,  AES_REG(0x30u));
    store_le32(out + 4u,  AES_REG(0x34u));
    store_le32(out + 8u,  AES_REG(0x38u));
    store_le32(out + 12u, AES_REG(0x3cu));
    return 1;
}

__attribute__((noinline))
int ebm_aes256_hw_ctr_blocks(const u8 key[32], u8 ctr[16],
                             const u8 *in, u8 *out, u32 n_blocks)
{
    if (!aes_hw_wait_idle()) return 0;
    aes_hw_load_key256(key, 1);
    for (u32 b = 0u; b < n_blocks; ++b) {
        u32 k0, k1, k2, k3;
        AES_REG(0x20u) = load_le32(ctr + 0u);
        AES_REG(0x24u) = load_le32(ctr + 4u);
        AES_REG(0x28u) = load_le32(ctr + 8u);
        AES_REG(0x2cu) = load_le32(ctr + 12u);
        AES_REG(0x48u) = 1u;
        ctr128_inc(ctr);
        while (AES_REG(0x4cu) != 0u) {}
        k0 = AES_REG(0x30u);
        k1 = AES_REG(0x34u);
        k2 = AES_REG(0x38u);
        k3 = AES_REG(0x3cu);
        const u8 *pi = in + 16u * b;
        u8 *po = out + 16u * b;
        store_le32(po + 0u,  load_le32(pi + 0u)  ^ k0);
        store_le32(po + 4u,  load_le32(pi + 4u)  ^ k1);
        store_le32(po + 8u,  load_le32(pi + 8u)  ^ k2);
        store_le32(po + 12u, load_le32(pi + 12u) ^ k3);
    }
    return 1;
}

void ebm_sha_hw_enable(void)
{
    EBM_REG(CR_SYS_CLK1) |= EBM_BIT(2); /* SYSTEM_CRYPTO_SHA_CLK_EN */
    EBM_REG(CR_SYS_RST1) |= EBM_BIT(2);
    ebm_memw();
    /* Clear CRYPTO_SHA_RST (bit 2), CRYPTO_DS_RST (bit 4), and CRYPTO_HMAC_RST (bit 5). */
    EBM_REG(CR_SYS_RST1) &= ~(EBM_BIT(2) | EBM_BIT(4) | EBM_BIT(5));
    ebm_memw();
    SHA_REG(0x00u) = 2u; /* SHA2_256 */
    ebm_memw();
}

void ebm_sha_hw_disable(void)
{
    EBM_REG(CR_SYS_RST1) |= EBM_BIT(2);
    EBM_REG(CR_SYS_CLK1) &= ~EBM_BIT(2);
    ebm_memw();
}

static int sha_hw_wait_idle(void)
{
    u32 t0 = cycles();
    while (SHA_REG(0x18u) != 0u) {
        if ((u32)(cycles() - t0) > 10000u * (u32)CPU_MHZ) return 0;
    }
    return 1;
}

static int sha_hw_push_block(const u8 blk[64], int first)
{
    if (!sha_hw_wait_idle()) return 0;
    for (u32 i = 0u; i < 16u; ++i) {
        SHA_REG(0x80u + 4u * i) = load_le32(blk + 4u * i);
    }
    SHA_REG(first ? 0x10u : 0x14u) = 1u; /* SHA_START / SHA_CONTINUE */
    return 1;
}

static int sha_hw_finish_pad(u8 tail[64], u32 tail_len, u32 total_bytes, int first, u8 out[32])
{
    u32 bits_hi = total_bytes >> 29;
    u32 bits_lo = total_bytes << 3;
    tail[tail_len++] = 0x80u;
    if (tail_len > 56u) {
        while (tail_len < 64u) tail[tail_len++] = 0u;
        if (!sha_hw_push_block(tail, first)) return 0;
        first = 0;
        tail_len = 0u;
    }
    while (tail_len < 56u) tail[tail_len++] = 0u;
    store_be32(tail + 56u, bits_hi);
    store_be32(tail + 60u, bits_lo);
    if (!sha_hw_push_block(tail, first)) return 0;
    if (!sha_hw_wait_idle()) return 0;
    for (u32 i = 0u; i < 8u; ++i) {
        store_le32(out + 4u * i, SHA_REG(0x40u + 4u * i));
    }
    return 1;
}

__attribute__((noinline))
int ebm_sha256_hw_oneshot(const u8 *data, u32 len, u8 out[32])
{
    SHA_REG(0x00u) = 2u; /* SHA2_256 */
    int first = 1;
    u32 off = 0u;
    while (off + 64u <= len) {
        if (!sha_hw_push_block(data + off, first)) return 0;
        first = 0;
        off += 64u;
    }
    u8 tail[64];
    u32 rem = len - off;
    for (u32 i = 0u; i < rem; ++i) tail[i] = data[off + i];
    return sha_hw_finish_pad(tail, rem, len, first, out);
}

__attribute__((noinline))
int ebm_sha256_hw_repeat_byte(u8 val, u32 count, u8 out[32])
{
    u8 blk[64];
    for (u32 i = 0u; i < 64u; ++i) blk[i] = val;
    SHA_REG(0x00u) = 2u;
    int first = 1;
    u32 full = count >> 6;
    u32 rem  = count & 63u;
    u32 wval = (u32)val | ((u32)val << 8) | ((u32)val << 16) | ((u32)val << 24);
    for (u32 b = 0u; b < full; ++b) {
        while (SHA_REG(0x18u) != 0u) {}
        for (u32 i = 0u; i < 16u; ++i) SHA_REG(0x80u + 4u * i) = wval;
        SHA_REG(first ? 0x10u : 0x14u) = 1u;
        first = 0;
    }
    return sha_hw_finish_pad(blk, rem, count, first, out);
}

int ebm_sha256_hw_prbs(u32 seed, u32 total_bytes, u8 *scratch_4k, u8 out[32])
{
    SHA_REG(0x00u) = 2u;
    int first = 1;
    u32 state = seed;
    u32 done = 0u;
    u8 tail[64];
    u32 rem = 0u;
    while (done < total_bytes) {
        u32 chunk = (total_bytes - done > 4096u) ? 4096u : (total_bytes - done);
        state = ebm_crypto_fill_prbs(scratch_4k, chunk, state);
        u32 off = 0u;
        while (off + 64u <= chunk) {
            if (!sha_hw_push_block(scratch_4k + off, first)) return 0;
            first = 0;
            off += 64u;
        }
        while (off < chunk) tail[rem++] = scratch_4k[off++]; /* only the last chunk has a remainder */
        done += chunk;
    }
    return sha_hw_finish_pad(tail, rem, total_bytes, first, out);
}

static void rng_entropy_enable(void)
{
    /* Enable RNG bus clock + RC_FAST 8 MHz digital clock entropy source (0 RF TX). */
    SYSCON_WCLKEN |= EBM_BIT(15);          /* SYSTEM_WIFI_CLK_RNG_EN */
    EBM_REG(CR_RTC_CLKCONF) |= EBM_BIT(10);/* RTC_CNTL_DIG_CLK8M_EN */

    /* Additionally enable SAR ADC internal sampling (RF-free secondary entropy source). */
    EBM_REG(CR_SYS_CLK0) |= EBM_BIT(28);   /* SYSTEM_APB_SARADC_CLK_EN */
    EBM_REG(CR_SYS_RST0) |= EBM_BIT(28);
    ebm_memw();
    EBM_REG(CR_SYS_RST0) &= ~EBM_BIT(28);
    ebm_memw();

#if defined(S3)
    EBM_REG(0x60008034u) |= EBM_BIT(22);                           /* RTC_CNTL_ANA_CONF SAR_I2C_PU */
    EBM_REG(0x60008904u) |= EBM_BIT(30);                           /* SENS_SAR_PERI_CLK_GATE_CONF */
    EBM_REG(0x6000883cu) = (EBM_REG(0x6000883cu) & ~(3u << 29)) | (3u << 29); /* FORCE_XPD_SAR=3 */
    EBM_REG(0x60008810u) |= EBM_BIT(31);                           /* SAR1_DIG_FORCE */
    EBM_REG(0x60008834u) &= ~EBM_BIT(31);                          /* SAR2_RTC_FORCE=0 */
    EBM_REG(0x60040070u) = (2u << 21) | EBM_BIT(20) | 3u;          /* APB_CLK, div=4 */
    EBM_REG(0x60040000u) = (1u << 3) | (3u << 7) | EBM_BIT(6);     /* WORK_MODE=1, SAR_CLK_DIV=3, GATED */
    EBM_REG(0x60040018u) = 0x00afffffu;                            /* SAR1 internal ch 0xa */
    EBM_REG(0x60040028u) = 0x00afffffu;                            /* SAR2 internal ch 0xa */
    EBM_REG(0x60040004u) = (70u << 12) | EBM_BIT(11) | EBM_BIT(24);/* TIMER_TARGET=70, TIMER_EN=1 */
#else /* C3 */
    EBM_REG(0x6000811cu) = (EBM_REG(0x6000811cu) & ~(3u << 30)) | (3u << 30); /* FORCE_XPD_SAR=3 */
    EBM_REG(0x60008034u) |= EBM_BIT(22);                           /* RTC_CNTL_SAR_I2C_PU */
    EBM_REG(0x60040054u) = (2u << 21) | EBM_BIT(20) | 15u;         /* APB_CLK, div=16 */
    EBM_REG(0x60040000u) = (3u << 27) | (1u << 7) | EBM_BIT(6);    /* XPD_SAR_FORCE=3, CLK_DIV=1, GATED */
    EBM_REG(0x6004000cu) = (100u << 16) | (8u << 8) | 5u;          /* FSM_WAIT */
    EBM_REG(0x60040018u) = 0x009cffffu;                            /* SAR2 internal ref ch */
    EBM_REG(0x6004001cu) = 0x00ffffffu;
    EBM_REG(0x60040000u) |= EBM_BIT(23); EBM_REG(0x60040000u) &= ~EBM_BIT(23);
    EBM_REG(0x60040050u) |= EBM_BIT(31);                           /* APB_ADC_TRANS */
    EBM_REG(0x60040004u) = (100u << 12) | EBM_BIT(24);             /* TIMER_TARGET=100, TIMER_EN=1 */
#endif
    ebm_memw();
    delay_us(1000u);
}

static void rng_entropy_disable(void)
{
    /* Stop SAR ADC cleanly so TSENS reads remain undisturbed; leave 8M clock harmlessly off/idle. */
    EBM_REG(0x60040004u) &= ~EBM_BIT(24);
#if defined(S3)
    EBM_REG(0x6000883cu) &= ~(3u << 29);
    EBM_REG(0x60008810u) &= ~EBM_BIT(31);
#else
    EBM_REG(0x60040050u) &= ~EBM_BIT(31);
    EBM_REG(0x60040000u) &= ~(3u << 27);
    EBM_REG(0x6000811cu) &= ~(3u << 30);
#endif
    EBM_REG(CR_SYS_RST0) |= EBM_BIT(28);
    EBM_REG(CR_SYS_RST0) &= ~EBM_BIT(28);
    ebm_memw();
}

static u32 popcnt32(u32 v)
{
    v = v - ((v >> 1) & 0x55555555u);
    v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
    return (((v + (v >> 4)) & 0x0f0f0f0fu) * 0x01010101u) >> 24;
}

int ebm_rng_hw_sample(u32 *out_words, u32 n_words, ebm_rng_stats_t *st)
{
    if (!out_words || !st || n_words == 0u) return 0;
    rng_entropy_enable();

    u32 t0 = cycles();
    u32 pop = 0u, zeros = 0u, ones = 0u, max_run = 1u, cur_run = 1u;
    u32 prev = 0u;
    for (u32 i = 0u; i < n_words; ++i) {
        /* Space reads by 12 us so RC_FAST + SAR ADC replenish fresh entropy per 32-bit word. */
        delay_us(12u);
        u32 w = EBM_REG(CR_RNG_DATA);
        out_words[i] = w;
        pop += popcnt32(w);
        if (w == 0u) zeros++;
        if (w == 0xffffffffu) ones++;
        if (i > 0u) {
            if (w == prev) {
                cur_run++;
                if (cur_run > max_run) max_run = cur_run;
            } else {
                cur_run = 1u;
            }
        }
        prev = w;
    }
    st->sample_cyc = cycles() - t0;
    rng_entropy_disable();

    st->words = n_words;
    st->popcnt_bits = pop;
    st->zero_words = zeros;
    st->all1_words = ones;
    st->max_eq_word_run = max_run;
    st->crc32c = ~ebm_crc32c_update(0xffffffffu, (const u8 *)out_words, n_words * 4u);

    /* Basic on-chip sanity: monobit within 46%..54% and no stuck repeating words. */
    u32 total_bits = n_words * 32u;
    u32 lo = (total_bits * 46u) / 100u;
    u32 hi = (total_bits * 54u) / 100u;
    st->ok = (pop >= lo && pop <= hi && zeros < 4u && ones < 4u && max_run <= 2u) ? 1 : 0;
    return st->ok;
}

#else /* EBM_HOST */

static u32 host_cycles(void) { return 0u; }
#ifndef cycles
#define cycles() host_cycles()
#endif

void ebm_aes_hw_enable(void) {}
void ebm_aes_hw_disable(void) {}

__attribute__((noinline))
int ebm_aes256_hw_ecb(const u8 key[32], const u8 in[16], u8 out[16], int encrypt)
{
    ebm_aes256_sw_t ctx;
    ebm_aes256_sw_init(&ctx, key);
    if (encrypt) ebm_aes256_sw_ecb_enc(&ctx, in, out);
    else         ebm_aes256_sw_ecb_dec(&ctx, in, out);
    return 1;
}

__attribute__((noinline))
int ebm_aes256_hw_ctr_blocks(const u8 key[32], u8 ctr[16],
                             const u8 *in, u8 *out, u32 n_blocks)
{
    ebm_aes256_sw_t ctx;
    ebm_aes256_sw_init(&ctx, key);
    ebm_aes256_sw_ctr_blocks(&ctx, ctr, in, out, n_blocks);
    return 1;
}

void ebm_sha_hw_enable(void) {}
void ebm_sha_hw_disable(void) {}

__attribute__((noinline))
int ebm_sha256_hw_oneshot(const u8 *data, u32 len, u8 out[32])
{
    ebm_sha256_sw_oneshot(data, len, out);
    return 1;
}

__attribute__((noinline))
int ebm_sha256_hw_repeat_byte(u8 val, u32 count, u8 out[32])
{
    u8 blk[64];
    for (u32 i = 0u; i < 64u; ++i) blk[i] = val;
    ebm_sha256_sw_t c;
    ebm_sha256_sw_init(&c);
    u32 rem = count;
    while (rem >= 64u) { ebm_sha256_sw_update(&c, blk, 64u); rem -= 64u; }
    if (rem > 0u) ebm_sha256_sw_update(&c, blk, rem);
    ebm_sha256_sw_final(&c, out);
    return 1;
}

int ebm_sha256_hw_prbs(u32 seed, u32 total_bytes, u8 *scratch_4k, u8 out[32])
{
    ebm_sha256_sw_t c;
    ebm_sha256_sw_init(&c);
    u32 state = seed, done = 0u;
    while (done < total_bytes) {
        u32 chunk = (total_bytes - done > 4096u) ? 4096u : (total_bytes - done);
        state = ebm_crypto_fill_prbs(scratch_4k, chunk, state);
        ebm_sha256_sw_update(&c, scratch_4k, chunk);
        done += chunk;
    }
    ebm_sha256_sw_final(&c, out);
    return 1;
}

int ebm_rng_hw_sample(u32 *out_words, u32 n_words, ebm_rng_stats_t *st)
{
    if (!out_words || !st || n_words == 0u) return 0;
    u32 x = 0x9e3779b9u, pop = 0u;
    for (u32 i = 0u; i < n_words; ++i) {
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        out_words[i] = x;
        u32 v = x;
        while (v) { pop += v & 1u; v >>= 1; }
    }
    st->words = n_words;
    st->popcnt_bits = pop;
    st->zero_words = 0u;
    st->all1_words = 0u;
    st->max_eq_word_run = 1u;
    st->crc32c = ~ebm_crc32c_update(0xffffffffu, (const u8 *)out_words, n_words * 4u);
    st->sample_cyc = 0u;
    st->ok = 1;
    return 1;
}

#endif

/* ==================== Full Pillar 1 Verification & A/B Suite ==================== */

int ebm_crypto_run_suite(u8 *scratch_4k_a, u8 *scratch_4k_b,
                         u32 *rng_words_4096, ebm_crypto_suite_t *res)
{
    if (!scratch_4k_a || !scratch_4k_b || !rng_words_4096 || !res) return 0;

    /* NIST FIPS-197 Appendix C.3 AES-256-ECB KAT */
    u8 key[32];
    for (u32 i = 0u; i < 32u; ++i) key[i] = (u8)i;
    static const u8 pt_kat[16] = {
        0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xaa,0xbb,0xcc,0xdd,0xee,0xff
    };
    static const u8 ct_exp[16] = {
        0x8e,0xa2,0xb7,0xca,0x51,0x67,0x45,0xbf,0xea,0xfc,0x49,0x90,0x4b,0x49,0x60,0x89
    };

    ebm_aes256_sw_t sw_aes;
    ebm_aes256_sw_init(&sw_aes, key);
    u8 sw_ct[16], sw_pt[16], neg_out[16];
    ebm_aes256_sw_ecb_enc(&sw_aes, pt_kat, sw_ct);
    ebm_aes256_sw_ecb_dec(&sw_aes, sw_ct, sw_pt);

    ebm_aes_hw_enable();
    int hw_e = ebm_aes256_hw_ecb(key, pt_kat, res->aes_kat_ct, 1);
    int hw_d = ebm_aes256_hw_ecb(key, res->aes_kat_ct, res->aes_kat_pt_dec, 0);
    res->aes_kat_enc_ok = (hw_e && bytes_eq(sw_ct, ct_exp, 16u) &&
                           bytes_eq(res->aes_kat_ct, ct_exp, 16u)) ? 1 : 0;
    res->aes_kat_dec_ok = (hw_d && bytes_eq(sw_pt, pt_kat, 16u) &&
                           bytes_eq(res->aes_kat_pt_dec, pt_kat, 16u)) ? 1 : 0;

    /* Fail-closed negative controls: 1-bit ciphertext flip and 1-bit key flip */
    u8 bad_ct[16];
    for (u32 i = 0u; i < 16u; ++i) bad_ct[i] = ct_exp[i];
    bad_ct[15] ^= 0x01u;
    (void)ebm_aes256_hw_ecb(key, bad_ct, neg_out, 0);
    res->aes_neg_ct_caught = (!bytes_eq(neg_out, pt_kat, 16u)) ? 1 : 0;

    key[31] ^= 0x01u;
    (void)ebm_aes256_hw_ecb(key, pt_kat, neg_out, 1);
    res->aes_neg_key_caught = (!bytes_eq(neg_out, ct_exp, 16u)) ? 1 : 0;
    key[31] ^= 0x01u;

    /* Matched 64 KiB (16 x 4 KiB = 4096 blocks) AES-256-CTR benchmark: SW vs HW */
    u8 ctr_sw[16], ctr_hw[16], ctr_dec[16];
    for (u32 i = 0u; i < 16u; ++i) ctr_sw[i] = ctr_hw[i] = ctr_dec[i] = (u8)(0xf0u + i);

    u32 pt_crc = 0xffffffffu, sw_crc = 0xffffffffu, hw_crc = 0xffffffffu, dec_crc = 0xffffffffu;
    u32 sw_cyc = 0u, hw_cyc = 0u;
    u32 ctr_mism = 0u, dec_mism = 0u;
    u32 prbs_state = 0x11b0ae52u;

    for (u32 c = 0u; c < 16u; ++c) {
        prbs_state = ebm_crypto_fill_prbs(scratch_4k_a, 4096u, prbs_state);
        pt_crc = ebm_crc32c_update(pt_crc, scratch_4k_a, 4096u);

        /* Time SW AES-256-CTR over 256 blocks (4 KiB) */
        u32 t0 = cycles();
        ebm_aes256_sw_ctr_blocks(&sw_aes, ctr_sw, scratch_4k_a, scratch_4k_b, 256u);
        sw_cyc += (u32)(cycles() - t0);
        sw_crc = ebm_crc32c_update(sw_crc, scratch_4k_b, 4096u);

        /* Time HW AES-256-CTR over the exact same 256 blocks (4 KiB) into scratch_4k_a,
         * comparing byte-for-byte against SW ciphertext in scratch_4k_b. */
        t0 = cycles();
        (void)ebm_aes256_hw_ctr_blocks(key, ctr_hw, scratch_4k_a, scratch_4k_a, 256u);
        hw_cyc += (u32)(cycles() - t0);
        hw_crc = ebm_crc32c_update(hw_crc, scratch_4k_a, 4096u);
        for (u32 i = 0u; i < 4096u; ++i) {
            if (scratch_4k_a[i] != scratch_4k_b[i]) ctr_mism++;
        }

        /* Decrypt HW ciphertext back with HW CTR and check exact plaintext recovery */
        (void)ebm_aes256_hw_ctr_blocks(key, ctr_dec, scratch_4k_a, scratch_4k_b, 256u);
        dec_crc = ebm_crc32c_update(dec_crc, scratch_4k_b, 4096u);
    }
    ebm_aes_hw_disable();

    /* Re-verify recovered plaintext CRC against original PRBS CRC */
    res->aes_pt_crc    = ~pt_crc;
    res->aes_sw_ct_crc = ~sw_crc;
    res->aes_hw_ct_crc = ~hw_crc;
    res->aes_dec_crc   = ~dec_crc;
    res->aes_sw_cyc    = sw_cyc;
    res->aes_hw_cyc    = hw_cyc;
    res->aes_ctr_mism  = ctr_mism;
    res->aes_dec_mism  = (res->aes_dec_crc == res->aes_pt_crc) ? dec_mism : 1u;

    /* ==================== SHA-256 Hardware & Reference Suite ==================== */
    static const u8 exp_empty[32] = {
        0xe3,0xb0,0xc4,0x42,0x98,0xfc,0x1c,0x14,0x9a,0xfb,0xf4,0xc8,0x99,0x6f,0xb9,0x24,
        0x27,0xae,0x41,0xe4,0x64,0x9b,0x93,0x4c,0xa4,0x95,0x99,0x1b,0x78,0x52,0xb8,0x55
    };
    static const u8 exp_abc[32] = {
        0xba,0x78,0x16,0xbf,0x8f,0x01,0xcf,0xea,0x41,0x41,0x40,0xde,0x5d,0xae,0x22,0x23,
        0xb0,0x03,0x61,0xa3,0x96,0x17,0x7a,0x9c,0xb4,0x10,0xff,0x61,0xf2,0x00,0x15,0xad
    };
    static const u8 exp_2blk[32] = {
        0x24,0x8d,0x6a,0x61,0xd2,0x06,0x38,0xb8,0xe5,0xc0,0x26,0x93,0x0c,0x3e,0x60,0x39,
        0xa3,0x3c,0xe4,0x59,0x64,0xff,0x21,0x67,0xf6,0xec,0xed,0xd4,0x19,0xdb,0x06,0xc1
    };
    static const u8 exp_1m_a[32] = {
        0xcd,0xc7,0x6e,0x5c,0x99,0x14,0xfb,0x92,0x81,0xa1,0xc7,0xe2,0x84,0xd7,0x3e,0x67,
        0xf1,0x80,0x9a,0x48,0xa4,0x97,0x20,0x0e,0x04,0x6d,0x39,0xcc,0xc7,0x11,0x2c,0xd0
    };
    static const u8 msg_abc[3] = { 'a', 'b', 'c' };
    static const u8 msg_abb[3] = { 'a', 'b', 'b' }; /* 1-bit flip in 'c' -> 'b' */
    static const u8 msg_2blk[56] = { /* abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq */
        'a','b','c','d','b','c','d','e','c','d','e','f','d','e',
        'f','g','e','f','g','h','f','g','h','i','g','h','i','j',
        'h','i','j','k','i','j','k','l','j','k','l','m','k','l',
        'm','n','l','m','n','o','m','n','o','p','n','o','p','q'
    };

    u8 dig_sw[32], dig_hw[32];
    ebm_sha_hw_enable();

    ebm_sha256_sw_oneshot(msg_abc, 0u, dig_sw);
    int s0 = ebm_sha256_hw_oneshot(msg_abc, 0u, dig_hw);
    res->sha_kat_empty_ok = (s0 && bytes_eq(dig_sw, exp_empty, 32u) &&
                             bytes_eq(dig_hw, exp_empty, 32u)) ? 1 : 0;

    ebm_sha256_sw_oneshot(msg_abc, 3u, dig_sw);
    int s1 = ebm_sha256_hw_oneshot(msg_abc, 3u, res->sha_abc_dig);
    res->sha_kat_abc_ok = (s1 && bytes_eq(dig_sw, exp_abc, 32u) &&
                           bytes_eq(res->sha_abc_dig, exp_abc, 32u)) ? 1 : 0;

    ebm_sha256_sw_oneshot(msg_2blk, 56u, dig_sw);
    int s2 = ebm_sha256_hw_oneshot(msg_2blk, 56u, dig_hw);
    res->sha_kat_2blk_ok = (s2 && bytes_eq(dig_sw, exp_2blk, 32u) &&
                            bytes_eq(dig_hw, exp_2blk, 32u)) ? 1 : 0;

    /* NIST FIPS-180-4 1,000,000 x 'a' multi-block KAT in hardware */
    int s3 = ebm_sha256_hw_repeat_byte((u8)'a', 1000000u, res->sha_1m_a_dig);
    res->sha_kat_1m_a_ok = (s3 && bytes_eq(res->sha_1m_a_dig, exp_1m_a, 32u)) ? 1 : 0;

    /* Fail-closed 1-bit mutation negative control */
    (void)ebm_sha256_hw_oneshot(msg_abb, 3u, dig_hw);
    res->sha_neg_caught = (!bytes_eq(dig_hw, exp_abc, 32u)) ? 1 : 0;

    /* Matched 64 KiB (16 x 4 KiB) SHA-256 timing benchmark: SW vs HW */
    ebm_sha256_sw_t sha_sw;
    ebm_sha256_sw_init(&sha_sw);
    u32 sha_sw_cyc = 0u, sha_hw_cyc = 0u;
    u32 s_st = 0x11b054a2u;
    for (u32 c = 0u; c < 16u; ++c) {
        s_st = ebm_crypto_fill_prbs(scratch_4k_a, 4096u, s_st);
        u32 t0 = cycles();
        ebm_sha256_sw_update(&sha_sw, scratch_4k_a, 4096u);
        sha_sw_cyc += (u32)(cycles() - t0);
    }
    {
        u32 t0 = cycles();
        ebm_sha256_sw_final(&sha_sw, dig_sw);
        sha_sw_cyc += (u32)(cycles() - t0);
    }

    /* Hardware SHA-256 over the exact same 64 KiB PRBS stream (timing strictly hashing blocks) */
#if !defined(EBM_HOST) && (defined(S3) || defined(C3))
    SHA_REG(0x00u) = 2u;
    int first = 1;
    s_st = 0x11b054a2u;
    for (u32 c = 0u; c < 16u; ++c) {
        s_st = ebm_crypto_fill_prbs(scratch_4k_a, 4096u, s_st);
        u32 t0 = cycles();
        for (u32 off = 0u; off < 4096u; off += 64u) {
            (void)sha_hw_push_block(scratch_4k_a + off, first);
            first = 0;
        }
        (void)sha_hw_wait_idle();
        sha_hw_cyc += (u32)(cycles() - t0);
    }
    {
        u8 tail[64];
        u32 t0 = cycles();
        (void)sha_hw_finish_pad(tail, 0u, 65536u, first, res->sha_64k_dig);
        sha_hw_cyc += (u32)(cycles() - t0);
    }
#else
    (void)ebm_sha256_hw_prbs(0x11b054a2u, 65536u, scratch_4k_a, res->sha_64k_dig);
#endif
    ebm_sha_hw_disable();

    res->sha_sw_cyc = sha_sw_cyc;
    res->sha_hw_cyc = sha_hw_cyc;
    res->sha_64k_match = bytes_eq(dig_sw, res->sha_64k_dig, 32u) ? 1 : 0;

    /* ==================== Hardware TRNG (4,096 words = 16 KiB, 0 RF TX) ==================== */
    (void)ebm_rng_hw_sample(rng_words_4096, 4096u, &res->rng);

    res->all_ok = (res->aes_kat_enc_ok && res->aes_kat_dec_ok &&
                   res->aes_neg_ct_caught && res->aes_neg_key_caught &&
                   res->aes_ctr_mism == 0u && res->aes_dec_mism == 0u &&
                   res->aes_sw_ct_crc == res->aes_hw_ct_crc &&
                   res->sha_kat_empty_ok && res->sha_kat_abc_ok &&
                   res->sha_kat_2blk_ok && res->sha_kat_1m_a_ok &&
                   res->sha_neg_caught && res->sha_64k_match &&
                   res->rng.ok) ? 1 : 0;
    return res->all_ok;
}
