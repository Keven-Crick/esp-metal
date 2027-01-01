/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Hardware RSA / MPI Multi-Precision Bignum Accelerator Driver
 * across ESP32-S3 (0x6003C000), ESP32-C3 (0x6003C000), and Classic ESP32 LX6 (0x3FF02000),
 * paired with a CIOS 32-bit-limb Montgomery C99 software baseline.
 * Zero mbedTLS, zero ROM calls, zero libgcc, zero heap. */
#include "rsa_mpi_hw.h"
#include "ebm_telemetry.h"

#if !defined(EBM_HOST)
#include "ebm.h"
#endif

/* Exact Python pow(X, Y, M) Castagnoli CRC-32C ground-truth digests for our deterministic KATs. */
#define KAT_CRC_512          0xa345644bu
#define KAT_CRC_1024         0x1ed0daa3u
#define KAT_CRC_2048         0x5f2d292fu
#define KAT_CRC_2048_E65537  0x76311db3u
#define KAT_CRC_2048_NEG_M   0xdf989335u
#define KAT_CRC_2048_NEG_Y   0xb70ea0b7u

static u32 crc_words_le(const u32 *w, u32 n)
{
    u32 c = 0xffffffffu;
    for (u32 i = 0u; i < n; ++i) {
        u32 v = w[i];
        u8 b[4] = {
            (u8)(v & 0xffu),
            (u8)((v >> 8) & 0xffu),
            (u8)((v >> 16) & 0xffu),
            (u8)((v >> 24) & 0xffu)
        };
        c = ebm_crc32c_update(c, b, 4u);
    }
    return ~c;
}

static int words_eq(const u32 *a, const u32 *b, u32 n)
{
    u32 diff = 0u;
    for (u32 i = 0u; i < n; ++i) diff |= (a[i] ^ b[i]);
    return diff == 0u;
}

static u32 find_msb_bit(const u32 *y, u32 n)
{
    for (u32 wi = n; wi > 0u; --wi) {
        u32 w = y[wi - 1u];
        if (w != 0u) {
            u32 bit = 31u;
            while (((w >> bit) & 1u) == 0u) --bit;
            return (wi - 1u) * 32u + bit;
        }
    }
    return 0u;
}

void ebm_rsa_gen_kat(u32 n_words, u32 seed, int pub_e65537, u32 *m, u32 *x, u32 *y)
{
    u32 s = seed;
    for (u32 i = 0u; i < n_words; ++i) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        m[i] = s;
    }
    for (u32 i = 0u; i < n_words; ++i) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        x[i] = s;
    }
    for (u32 i = 0u; i < n_words; ++i) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        y[i] = s;
    }
    m[0] |= 1u;                  /* Odd modulus required by Montgomery arithmetic */
    m[n_words - 1u] |= 0x80000000u; /* Full bit-width modulus */
    x[n_words - 1u] &= 0x7fffffffu; /* Guarantees 0 <= X < M */
    if (pub_e65537) {
        y[0] = 0x00010001u;
        for (u32 i = 1u; i < n_words; ++i) y[i] = 0u;
    } else {
        y[0] |= 1u;
        y[n_words - 1u] |= 0x80000000u;
    }
}

/* Compute M' = -M^{-1} mod 2^32 via 5 Newton-Raphson iterations (exact for all odd m0). */
u32 ebm_rsa_calc_m_prime(u32 m0)
{
    u32 inv = 1u;
    for (u32 i = 0u; i < 5u; ++i) {
        inv *= (2u - m0 * inv);
    }
    return (u32)(0u - inv);
}

/* Compute R^2 mod M where R = 2^(32 * n_words) via exact repeated modular doubling. */
void ebm_rsa_calc_r2_mod_m(u32 *r2, const u32 *m, u32 n_words)
{
    for (u32 i = 0u; i < n_words; ++i) r2[i] = 0u;
    r2[0] = 1u;

    u32 doublings = 64u * n_words; /* 2 * 32 * n_words */
    for (u32 step = 0u; step < doublings; ++step) {
        u32 carry = 0u;
        for (u32 i = 0u; i < n_words; ++i) {
            u32 w = r2[i];
            r2[i] = (w << 1) | carry;
            carry = w >> 31;
        }
        int ge = (carry != 0u);
        if (!ge) {
            ge = 1;
            for (u32 i = n_words; i > 0u; --i) {
                if (r2[i - 1u] != m[i - 1u]) {
                    ge = (r2[i - 1u] > m[i - 1u]);
                    break;
                }
            }
        }
        if (ge) {
            u64 borrow = 0u;
            for (u32 i = 0u; i < n_words; ++i) {
                u64 diff = (u64)r2[i] - (u64)m[i] - borrow;
                r2[i] = (u32)diff;
                borrow = (diff >> 63) & 1u;
            }
        }
    }
}

/* ==================== Pure-C99 CIOS 32-Bit-Limb Montgomery Baseline ==================== */

static void mont_mul_cios(u32 *res, const u32 *a, const u32 *b,
                          const u32 *m, u32 n, u32 m_prime)
{
    u32 t[EBM_RSA_MAX_WORDS + 2u];
    for (u32 i = 0u; i <= n + 1u; ++i) t[i] = 0u;

    for (u32 i = 0u; i < n; ++i) {
        u64 ai = (u64)a[i];
        u64 carry = 0u;
        for (u32 j = 0u; j < n; ++j) {
            u64 prod = ai * (u64)b[j] + (u64)t[j] + carry;
            t[j] = (u32)prod;
            carry = prod >> 32;
        }
        u64 sum = (u64)t[n] + carry;
        t[n] = (u32)sum;
        t[n + 1u] = (u32)(sum >> 32);

        u32 q = t[0] * m_prime;
        u64 q64 = (u64)q;
        carry = (q64 * (u64)m[0] + (u64)t[0]) >> 32;
        for (u32 j = 1u; j < n; ++j) {
            u64 prod = q64 * (u64)m[j] + (u64)t[j] + carry;
            t[j - 1u] = (u32)prod;
            carry = prod >> 32;
        }
        sum = (u64)t[n] + carry;
        t[n - 1u] = (u32)sum;
        t[n] = t[n + 1u] + (u32)(sum >> 32);
    }

    int ge = (t[n] != 0u);
    if (!ge) {
        ge = 1;
        for (u32 i = n; i > 0u; --i) {
            if (t[i - 1u] != m[i - 1u]) {
                ge = (t[i - 1u] > m[i - 1u]);
                break;
            }
        }
    }
    if (ge) {
        u64 borrow = 0u;
        for (u32 i = 0u; i < n; ++i) {
            u64 diff = (u64)t[i] - (u64)m[i] - borrow;
            res[i] = (u32)diff;
            borrow = (diff >> 63) & 1u;
        }
    } else {
        for (u32 i = 0u; i < n; ++i) res[i] = t[i];
    }
}

__attribute__((noinline))
int ebm_rsa_sw_modexp(u32 *z, const u32 *x, const u32 *y, const u32 *m,
                      const u32 *r2, u32 m_prime, u32 n_words)
{
    if (!z || !x || !y || !m || !r2 || n_words == 0u || n_words > EBM_RSA_MAX_WORDS || (m[0] & 1u) == 0u) {
        return 0;
    }
    u32 one[EBM_RSA_MAX_WORDS];
    u32 xm[EBM_RSA_MAX_WORDS];
    u32 acc[EBM_RSA_MAX_WORDS];
    u32 tmp[EBM_RSA_MAX_WORDS];
    for (u32 i = 0u; i < n_words; ++i) one[i] = 0u;
    one[0] = 1u;

    /* Convert X and 1 into Montgomery form: xm = X*R mod M, acc = R mod M. */
    mont_mul_cios(xm,  x,   r2, m, n_words, m_prime);
    mont_mul_cios(acc, one, r2, m, n_words, m_prime);

    /* Check for zero exponent (X^0 mod M = 1). */
    int y_zero = 1;
    for (u32 i = 0u; i < n_words; ++i) {
        if (y[i] != 0u) { y_zero = 0; break; }
    }
    if (!y_zero) {
        u32 msb = find_msb_bit(y, n_words);
        for (u32 bit = msb + 1u; bit > 0u; --bit) {
            u32 idx = bit - 1u;
            mont_mul_cios(tmp, acc, acc, m, n_words, m_prime);
            if ((y[idx >> 5] >> (idx & 31u)) & 1u) {
                mont_mul_cios(acc, tmp, xm, m, n_words, m_prime);
            } else {
                for (u32 k = 0u; k < n_words; ++k) acc[k] = tmp[k];
            }
        }
    }

    /* Convert back out of Montgomery form: Z = acc * 1 * R^{-1} mod M. */
    mont_mul_cios(z, acc, one, m, n_words, m_prime);
    return 1;
}

/* ==================== Direct Zero-SDK Hardware RSA / MPI Driver ==================== */

#if !defined(EBM_HOST) && (defined(S3) || defined(C3) || defined(LX6))

#if defined(S3) || defined(C3)
#define RSA_BASE              0x6003c000u
#define RSA_MEM_M             (RSA_BASE + 0x000u)
#define RSA_MEM_RB            (RSA_BASE + 0x200u)
#define RSA_MEM_Z             (RSA_BASE + 0x200u)
#define RSA_MEM_Y             (RSA_BASE + 0x400u)
#define RSA_MEM_X             (RSA_BASE + 0x600u)
#define RSA_M_DASH            EBM_REG(RSA_BASE + 0x800u)
#define RSA_LENGTH            EBM_REG(RSA_BASE + 0x804u)
#define RSA_QUERY_CLEAN       EBM_REG(RSA_BASE + 0x808u)
#define RSA_MODEXP_START      EBM_REG(RSA_BASE + 0x80cu)
#define RSA_QUERY_INT         EBM_REG(RSA_BASE + 0x818u)
#define RSA_CLEAR_INT         EBM_REG(RSA_BASE + 0x81cu)
#define RSA_CONST_TIME        EBM_REG(RSA_BASE + 0x820u)
#define RSA_SEARCH_OPEN       EBM_REG(RSA_BASE + 0x824u)
#define RSA_SEARCH_POS        EBM_REG(RSA_BASE + 0x828u)
#if defined(S3)
#define RSA_SYS_CLK1          EBM_REG(0x600c001cu)
#define RSA_SYS_RST1          EBM_REG(0x600c0024u)
#define RSA_PD_CTRL           EBM_REG(0x600c0040u)
#else /* C3 */
#define RSA_SYS_CLK1          EBM_REG(0x600c0014u)
#define RSA_SYS_RST1          EBM_REG(0x600c001cu)
#define RSA_PD_CTRL           EBM_REG(0x600c0038u)
#endif
#else /* LX6 */
#define RSA_BASE              0x3ff02000u
#define RSA_MEM_M             (RSA_BASE + 0x000u)
#define RSA_MEM_RB            (RSA_BASE + 0x200u)
#define RSA_MEM_Z             (RSA_BASE + 0x200u)
#define RSA_MEM_Y             (RSA_BASE + 0x400u)
#define RSA_MEM_X             (RSA_BASE + 0x600u)
#define RSA_M_DASH            EBM_REG(RSA_BASE + 0x800u)
#define RSA_MODEXP_MODE       EBM_REG(RSA_BASE + 0x804u)
#define RSA_MODEXP_START      EBM_REG(RSA_BASE + 0x808u)
#define RSA_INT_REG           EBM_REG(RSA_BASE + 0x814u)
#define RSA_CLEAN_REG         EBM_REG(RSA_BASE + 0x818u)
#define RSA_DPORT_CLK         EBM_REG(0x3ff0001cu)
#define RSA_DPORT_RST         EBM_REG(0x3ff00020u)
#define RSA_DPORT_PD          EBM_REG(0x3ff00490u)
#endif

void ebm_rsa_hw_enable(void)
{
#if defined(S3) || defined(C3)
    RSA_PD_CTRL &= ~EBM_BIT(0);          /* Power up RSA SRAM (RSA_MEM_PD = 0) */
    RSA_SYS_CLK1 |= EBM_BIT(3);          /* SYSTEM_CRYPTO_RSA_CLK_EN */
    RSA_SYS_RST1 |= EBM_BIT(3);          /* Assert CRYPTO_RSA_RST */
    ebm_memw();
    /* Clear CRYPTO_RSA_RST (bit 3) AND CRYPTO_DS_RST (bit 4) so RSA is not held in reset. */
    RSA_SYS_RST1 &= ~(EBM_BIT(3) | EBM_BIT(4));
    ebm_memw();
    u32 t0 = cycles();
    while ((RSA_QUERY_CLEAN & 1u) == 0u) {
        if ((u32)(cycles() - t0) > 100000u * (u32)CPU_MHZ) break;
    }
#else /* LX6 */
    RSA_DPORT_PD &= ~EBM_BIT(0);         /* DPORT_RSA_PD = 0 */
    RSA_DPORT_CLK |= EBM_BIT(2);         /* DPORT_PERI_EN_RSA */
    RSA_DPORT_RST |= EBM_BIT(2);
    ebm_memw();
    /* Clear RSA (bit 2) and Digital Signature (bit 4) reset bits. */
    RSA_DPORT_RST &= ~(EBM_BIT(2) | EBM_BIT(4));
    ebm_memw();
    u32 t0 = cycles();
    while ((RSA_CLEAN_REG & 1u) == 0u) {
        if ((u32)(cycles() - t0) > 100000u * (u32)CPU_MHZ) break;
    }
#endif
    ebm_memw();
}

void ebm_rsa_hw_disable(void)
{
#if defined(S3) || defined(C3)
    RSA_SYS_RST1 |= EBM_BIT(3);
    RSA_SYS_CLK1 &= ~EBM_BIT(3);
    RSA_PD_CTRL |= EBM_BIT(0);
#else /* LX6 */
    RSA_DPORT_RST |= EBM_BIT(2);
    RSA_DPORT_CLK &= ~EBM_BIT(2);
    RSA_DPORT_PD |= EBM_BIT(0);
#endif
    ebm_memw();
}

static void write_mem_block(u32 base_addr, const u32 *src, u32 n_words)
{
    volatile u32 *dst = (volatile u32 *)(uptr)base_addr;
    for (u32 i = 0u; i < n_words; ++i) {
        dst[i] = src[i];
    }
    ebm_memw();
}

static void read_mem_block(u32 *dst, u32 base_addr, u32 n_words)
{
    volatile u32 *src = (volatile u32 *)(uptr)base_addr;
    ebm_memw();
    for (u32 i = 0u; i < n_words; ++i) {
        dst[i] = src[i];
    }
    ebm_memw();
}

__attribute__((noinline))
int ebm_rsa_hw_modexp(u32 *z, const u32 *x, const u32 *y, const u32 *m,
                      const u32 *r2, u32 m_prime, u32 n_words)
{
    if (!z || !x || !y || !m || !r2 || (n_words != 16u && n_words != 32u && n_words != 64u) || (m[0] & 1u) == 0u) {
        return 0;
    }
    /* Exponent 0 has no top bit to start the hardware's search from. */
    u32 msb = find_msb_bit(y, n_words);
    if (msb == 0u && y[0] == 0u) return ebm_rsa_sw_modexp(z, x, y, m, r2, m_prime, n_words);
#if defined(S3) || defined(C3)
    RSA_LENGTH = n_words - 1u;
    RSA_M_DASH = m_prime;
    RSA_CONST_TIME = 0u; /* Non-constant-time binary square-and-multiply (matched to SW baseline) */
    RSA_SEARCH_OPEN = 1u;
    RSA_SEARCH_POS = msb;
    write_mem_block(RSA_MEM_M,  m,  n_words);
    write_mem_block(RSA_MEM_RB, r2, n_words);
    write_mem_block(RSA_MEM_Y,  y,  n_words);
    write_mem_block(RSA_MEM_X,  x,  n_words);
    RSA_CLEAR_INT = 1u;
    ebm_memw();
    RSA_MODEXP_START = 1u;
    ebm_memw();

    u32 t0 = cycles();
    u32 limit = 2000000u * (u32)CPU_MHZ; /* 2 s safety timeout */
    while ((RSA_QUERY_INT & 1u) == 0u) {
        if ((u32)(cycles() - t0) >= limit) return 0;
    }
    read_mem_block(z, RSA_MEM_Z, n_words);
    RSA_CLEAR_INT = 1u;
    ebm_memw();
    return 1;
#else /* LX6 */
    /* Classic ESP32 LX6: mode = (bits / 512) - 1 = (n_words / 16) - 1. */
    RSA_MODEXP_MODE = (n_words >> 4) - 1u;
    RSA_M_DASH = m_prime;
    write_mem_block(RSA_MEM_M,  m,  n_words);
    write_mem_block(RSA_MEM_RB, r2, n_words);
    write_mem_block(RSA_MEM_Y,  y,  n_words);
    write_mem_block(RSA_MEM_X,  x,  n_words);
    RSA_INT_REG = 1u; /* Clear any prior completion flag */
    ebm_memw();
    RSA_MODEXP_START = 1u;
    ebm_memw();

    u32 t0 = cycles();
    u32 limit = 2000000u * (u32)CPU_MHZ;
    while ((RSA_INT_REG & 1u) == 0u) {
        if ((u32)(cycles() - t0) >= limit) return 0;
    }
    read_mem_block(z, RSA_MEM_Z, n_words);
    RSA_INT_REG = 1u;
    ebm_memw();
    return 1;
#endif
}

static int run_one_case(u32 n_words, u32 seed, int pub_e65537, u32 expected_crc,
                        u32 *out_hw_z, ebm_rsa_case_res_t *res)
{
    static u32 m[EBM_RSA_MAX_WORDS];
    static u32 x[EBM_RSA_MAX_WORDS];
    static u32 y[EBM_RSA_MAX_WORDS];
    static u32 r2[EBM_RSA_MAX_WORDS];
    static u32 z_sw[EBM_RSA_MAX_WORDS];

    res->bits = n_words * 32u;
    res->expected_crc = expected_crc;
    ebm_rsa_gen_kat(n_words, seed, pub_e65537, m, x, y);

    u32 t0 = cycles();
    u32 mp = ebm_rsa_calc_m_prime(m[0]);
    ebm_rsa_calc_r2_mod_m(r2, m, n_words);
    res->r2_cyc = cycles() - t0;

    t0 = cycles();
    int hw_ok = ebm_rsa_hw_modexp(out_hw_z, x, y, m, r2, mp, n_words);
    res->hw_core_cyc = cycles() - t0;
    res->hw_total_cyc = res->hw_core_cyc + res->r2_cyc;

    t0 = cycles();
    int sw_ok = ebm_rsa_sw_modexp(z_sw, x, y, m, r2, mp, n_words);
    res->sw_cyc = cycles() - t0;

    res->hw_crc = crc_words_le(out_hw_z, n_words);
    res->sw_crc = crc_words_le(z_sw, n_words);
    res->z_word0 = out_hw_z[0];
    res->z_word_hi = out_hw_z[n_words - 1u];
    res->sw_match_hw = (hw_ok && sw_ok && words_eq(out_hw_z, z_sw, n_words)) ? 1 : 0;
    res->kat_ok = (res->sw_match_hw && res->hw_crc == expected_crc && res->sw_crc == expected_crc) ? 1 : 0;
    return res->kat_ok;
}

int ebm_rsa_run_suite(ebm_rsa_suite_t *out)
{
    if (!out) return 0;
    u8 *p = (u8 *)out;
    for (u32 i = 0u; i < sizeof(*out); ++i) p[i] = 0u;

    ebm_rsa_hw_enable();

    int o512  = run_one_case(16u, 0x51200001u, 0, KAT_CRC_512,         out->z512,         &out->r512);
    int o1024 = run_one_case(32u, 0x10240001u, 0, KAT_CRC_1024,        out->z1024,        &out->r1024);
    int o2048 = run_one_case(64u, 0x20480001u, 0, KAT_CRC_2048,        out->z2048,        &out->r2048);
    int oe65  = run_one_case(64u, 0x20480001u, 1, KAT_CRC_2048_E65537, out->z2048_e65537, &out->r2048_e65537);

    /* Fail-closed 1-bit corrupted modulus (M ^ 4, stays odd) & 1-bit corrupted exponent (Y ^ 1) negative controls. */
    static u32 m[EBM_RSA_MAX_WORDS], x[EBM_RSA_MAX_WORDS], y[EBM_RSA_MAX_WORDS];
    static u32 r2[EBM_RSA_MAX_WORDS], z_neg[EBM_RSA_MAX_WORDS];

    ebm_rsa_gen_kat(64u, 0x20480001u, 0, m, x, y);
    m[0] ^= 4u; /* Flip 1 bit of modulus M (still odd) */
    u32 mp = ebm_rsa_calc_m_prime(m[0]);
    ebm_rsa_calc_r2_mod_m(r2, m, 64u);
    int nm_ok = ebm_rsa_hw_modexp(z_neg, x, y, m, r2, mp, 64u);
    out->neg_m_crc = crc_words_le(z_neg, 64u);
    out->neg_m_caught = (nm_ok && out->neg_m_crc == KAT_CRC_2048_NEG_M &&
                         out->neg_m_crc != KAT_CRC_2048 && !words_eq(z_neg, out->z2048, 64u)) ? 1 : 0;

    ebm_rsa_gen_kat(64u, 0x20480001u, 0, m, x, y);
    y[0] ^= 1u; /* Flip 1 bit of exponent Y */
    mp = ebm_rsa_calc_m_prime(m[0]);
    ebm_rsa_calc_r2_mod_m(r2, m, 64u);
    int ny_ok = ebm_rsa_hw_modexp(z_neg, x, y, m, r2, mp, 64u);
    out->neg_y_crc = crc_words_le(z_neg, 64u);
    out->neg_y_caught = (ny_ok && out->neg_y_crc == KAT_CRC_2048_NEG_Y &&
                         out->neg_y_crc != KAT_CRC_2048 && !words_eq(z_neg, out->z2048, 64u)) ? 1 : 0;

    ebm_rsa_hw_disable();

    out->ok = (o512 && o1024 && o2048 && oe65 && out->neg_m_caught && out->neg_y_caught) ? 1 : 0;
    return out->ok;
}

#else

void ebm_rsa_hw_enable(void) {}
void ebm_rsa_hw_disable(void) {}
int ebm_rsa_hw_modexp(u32 *z, const u32 *x, const u32 *y, const u32 *m,
                      const u32 *r2, u32 m_prime, u32 n_words)
{
    return ebm_rsa_sw_modexp(z, x, y, m, r2, m_prime, n_words);
}

int ebm_rsa_run_suite(ebm_rsa_suite_t *out)
{
    if (!out) return 0;
    u8 *p = (u8 *)out;
    for (u32 i = 0u; i < sizeof(*out); ++i) p[i] = 0u;

    static u32 m[EBM_RSA_MAX_WORDS], x[EBM_RSA_MAX_WORDS], y[EBM_RSA_MAX_WORDS], r2[EBM_RSA_MAX_WORDS];
    u32 mp;

    ebm_rsa_gen_kat(16u, 0x51200001u, 0, m, x, y);
    mp = ebm_rsa_calc_m_prime(m[0]); ebm_rsa_calc_r2_mod_m(r2, m, 16u);
    (void)ebm_rsa_sw_modexp(out->z512, x, y, m, r2, mp, 16u);
    out->r512.hw_crc = out->r512.sw_crc = crc_words_le(out->z512, 16u);
    out->r512.kat_ok = (out->r512.sw_crc == KAT_CRC_512);

    ebm_rsa_gen_kat(32u, 0x10240001u, 0, m, x, y);
    mp = ebm_rsa_calc_m_prime(m[0]); ebm_rsa_calc_r2_mod_m(r2, m, 32u);
    (void)ebm_rsa_sw_modexp(out->z1024, x, y, m, r2, mp, 32u);
    out->r1024.hw_crc = out->r1024.sw_crc = crc_words_le(out->z1024, 32u);
    out->r1024.kat_ok = (out->r1024.sw_crc == KAT_CRC_1024);

    ebm_rsa_gen_kat(64u, 0x20480001u, 0, m, x, y);
    mp = ebm_rsa_calc_m_prime(m[0]); ebm_rsa_calc_r2_mod_m(r2, m, 64u);
    (void)ebm_rsa_sw_modexp(out->z2048, x, y, m, r2, mp, 64u);
    out->r2048.hw_crc = out->r2048.sw_crc = crc_words_le(out->z2048, 64u);
    out->r2048.kat_ok = (out->r2048.sw_crc == KAT_CRC_2048);

    ebm_rsa_gen_kat(64u, 0x20480001u, 1, m, x, y);
    mp = ebm_rsa_calc_m_prime(m[0]); ebm_rsa_calc_r2_mod_m(r2, m, 64u);
    (void)ebm_rsa_sw_modexp(out->z2048_e65537, x, y, m, r2, mp, 64u);
    out->r2048_e65537.hw_crc = out->r2048_e65537.sw_crc = crc_words_le(out->z2048_e65537, 64u);
    out->r2048_e65537.kat_ok = (out->r2048_e65537.sw_crc == KAT_CRC_2048_E65537);

    u32 z_neg[EBM_RSA_MAX_WORDS];
    ebm_rsa_gen_kat(64u, 0x20480001u, 0, m, x, y);
    m[0] ^= 4u; mp = ebm_rsa_calc_m_prime(m[0]); ebm_rsa_calc_r2_mod_m(r2, m, 64u);
    (void)ebm_rsa_sw_modexp(z_neg, x, y, m, r2, mp, 64u);
    out->neg_m_crc = crc_words_le(z_neg, 64u);
    out->neg_m_caught = (out->neg_m_crc == KAT_CRC_2048_NEG_M && out->neg_m_crc != KAT_CRC_2048 &&
                         !words_eq(z_neg, out->z2048, 64u));

    ebm_rsa_gen_kat(64u, 0x20480001u, 0, m, x, y);
    y[0] ^= 1u; mp = ebm_rsa_calc_m_prime(m[0]); ebm_rsa_calc_r2_mod_m(r2, m, 64u);
    (void)ebm_rsa_sw_modexp(z_neg, x, y, m, r2, mp, 64u);
    out->neg_y_crc = crc_words_le(z_neg, 64u);
    out->neg_y_caught = (out->neg_y_crc == KAT_CRC_2048_NEG_Y && out->neg_y_crc != KAT_CRC_2048 &&
                         !words_eq(z_neg, out->z2048, 64u));

    out->ok = (out->r512.kat_ok && out->r1024.kat_ok && out->r2048.kat_ok &&
               out->r2048_e65537.kat_ok && out->neg_m_caught && out->neg_y_caught) ? 1 : 0;
    return out->ok;
}

#endif
