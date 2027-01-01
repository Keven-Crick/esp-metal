/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Register-level hardware AES-256 (0x6003A000), SHA-256 (0x6003B000), and TRNG
 * (S3 0x6003507C / C3 0x600260B0) + portable C99 reference implementations. */
#ifndef EBM_CRYPTO_HW_H
#define EBM_CRYPTO_HW_H

#include "ebm_types.h"

/* Portable C99 NIST FIPS-197 AES-256 reference */
typedef struct {
    u32 rk[60]; /* 15 round keys x 4 words */
} ebm_aes256_sw_t;

void ebm_aes256_sw_init(ebm_aes256_sw_t *ctx, const u8 key[32]);
void ebm_aes256_sw_ecb_enc(const ebm_aes256_sw_t *ctx, const u8 in[16], u8 out[16]);
void ebm_aes256_sw_ecb_dec(const ebm_aes256_sw_t *ctx, const u8 in[16], u8 out[16]);
void ebm_aes256_sw_ctr_blocks(const ebm_aes256_sw_t *ctx, u8 ctr[16],
                              const u8 *in, u8 *out, u32 n_blocks);

/* Portable C99 NIST FIPS-180-4 SHA-256 reference */
typedef struct {
    u32 h[8];
    u32 total_lo;
    u32 total_hi;
    u8  buf[64];
    u32 buf_len;
} ebm_sha256_sw_t;

void ebm_sha256_sw_init(ebm_sha256_sw_t *ctx);
void ebm_sha256_sw_update(ebm_sha256_sw_t *ctx, const u8 *data, u32 len);
void ebm_sha256_sw_final(ebm_sha256_sw_t *ctx, u8 out[32]);
void ebm_sha256_sw_oneshot(const u8 *data, u32 len, u8 out[32]);

/* Deterministic PRBS generator (shared with host verifier) */
u32 ebm_crypto_fill_prbs(u8 *buf, u32 len, u32 state);

/* Direct TRM hardware accelerators (fall back to SW reference on EBM_HOST) */
void ebm_aes_hw_enable(void);
void ebm_aes_hw_disable(void);
int  ebm_aes256_hw_ecb(const u8 key[32], const u8 in[16], u8 out[16], int encrypt);
int  ebm_aes256_hw_ctr_blocks(const u8 key[32], u8 ctr[16],
                              const u8 *in, u8 *out, u32 n_blocks);

void ebm_sha_hw_enable(void);
void ebm_sha_hw_disable(void);
int  ebm_sha256_hw_oneshot(const u8 *data, u32 len, u8 out[32]);
int  ebm_sha256_hw_repeat_byte(u8 val, u32 count, u8 out[32]);
int  ebm_sha256_hw_prbs(u32 seed, u32 total_bytes, u8 *scratch_4k, u8 out[32]);

/* Hardware TRNG (RF-free RC_FAST + SAR ADC entropy source; 0 RF TX) */
typedef struct {
    u32 words;
    u32 popcnt_bits;
    u32 zero_words;
    u32 all1_words;
    u32 max_eq_word_run;
    u32 crc32c;
    u32 sample_cyc;
    int ok;
} ebm_rng_stats_t;

int ebm_rng_hw_sample(u32 *out_words, u32 n_words, ebm_rng_stats_t *st);

/* Full Pillar 1 verification & benchmark result */
typedef struct {
    int aes_kat_enc_ok;
    int aes_kat_dec_ok;
    int aes_neg_ct_caught;
    int aes_neg_key_caught;
    u32 aes_sw_cyc;
    u32 aes_hw_cyc;
    u32 aes_pt_crc;
    u32 aes_sw_ct_crc;
    u32 aes_hw_ct_crc;
    u32 aes_dec_crc;
    u32 aes_ctr_mism;
    u32 aes_dec_mism;

    int sha_kat_empty_ok;
    int sha_kat_abc_ok;
    int sha_kat_2blk_ok;
    int sha_kat_1m_a_ok;
    int sha_neg_caught;
    u32 sha_sw_cyc;
    u32 sha_hw_cyc;
    int sha_64k_match;

    ebm_rng_stats_t rng;

    /* Raw digests exported into EBM1 proof frame for offline verification */
    u8  aes_kat_ct[16];
    u8  aes_kat_pt_dec[16];
    u8  sha_abc_dig[32];
    u8  sha_64k_dig[32];
    u8  sha_1m_a_dig[32];
    int all_ok;
} ebm_crypto_suite_t;

int ebm_crypto_run_suite(u8 *scratch_4k_a, u8 *scratch_4k_b,
                         u32 *rng_words_4096, ebm_crypto_suite_t *res);

#endif
