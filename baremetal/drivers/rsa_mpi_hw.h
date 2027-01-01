/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Zero-SDK Hardware RSA / MPI Multi-Precision Bignum Accelerator Driver
 * across ESP32-S3 (0x6003C000), ESP32-C3 (0x6003C000), and Classic ESP32 LX6 (0x3FF02000),
 * paired with a CIOS 32-bit-limb Montgomery C99 software baseline. */
#ifndef EBM_RSA_MPI_HW_H
#define EBM_RSA_MPI_HW_H

#include "ebm_types.h"

#define EBM_RSA_MAX_WORDS 64u /* Up to 2048-bit (64 x 32-bit limbs) */

typedef struct {
    u32 bits;
    int kat_ok;
    int sw_match_hw;
    u32 sw_crc;
    u32 hw_crc;
    u32 expected_crc;
    u32 z_word0;
    u32 z_word_hi;
    u32 r2_cyc;       /* Cycles to compute M' and R^2 mod M on-chip */
    u32 sw_cyc;       /* Pure-C99 CIOS Montgomery modexp cycles (given M', R^2) */
    u32 hw_core_cyc;  /* Hardware RSA/MPI modexp cycles (given M', R^2) */
    u32 hw_total_cyc; /* Hardware RSA/MPI modexp + on-chip M'/R^2 cycles */
} ebm_rsa_case_res_t;

typedef struct {
    int ok;
    ebm_rsa_case_res_t r512;
    ebm_rsa_case_res_t r1024;
    ebm_rsa_case_res_t r2048;
    ebm_rsa_case_res_t r2048_e65537;
    int neg_m_caught;
    u32 neg_m_crc;
    int neg_y_caught;
    u32 neg_y_crc;
    /* Full raw hardware Z outputs for bit-exact offline Python pow(X, Y, M) verification:
     * 16 + 32 + 64 + 64 = 176 u32 words = 704 bytes. */
    u32 z512[16];
    u32 z1024[32];
    u32 z2048[64];
    u32 z2048_e65537[64];
} ebm_rsa_suite_t;

/* Deterministic KAT generator (matching offline Python pow(X, Y, M) verifier). */
void ebm_rsa_gen_kat(u32 n_words, u32 seed, int pub_e65537, u32 *m, u32 *x, u32 *y);

/* Montgomery parameter helpers (pure C99, zero heap, zero division). */
u32  ebm_rsa_calc_m_prime(u32 m0);
void ebm_rsa_calc_r2_mod_m(u32 *r2, const u32 *m, u32 n_words);

/* Pure-C99 CIOS 32-bit-limb Montgomery modular exponentiation Z = X^Y mod M. */
int ebm_rsa_sw_modexp(u32 *z, const u32 *x, const u32 *y, const u32 *m,
                      const u32 *r2, u32 m_prime, u32 n_words);

/* Direct zero-SDK hardware RSA/MPI modular exponentiation (S3, C3, LX6). */
void ebm_rsa_hw_enable(void);
void ebm_rsa_hw_disable(void);
/* Returns 0 if the modulus is even. */
int  ebm_rsa_hw_modexp(u32 *z, const u32 *x, const u32 *y, const u32 *m,
                       const u32 *r2, u32 m_prime, u32 n_words);

/* Run complete RSA-512, RSA-1024, RSA-2048, RSA-2048 (e=65537) + 1-bit M/Y negative suite. */
int ebm_rsa_run_suite(ebm_rsa_suite_t *out);

#endif
