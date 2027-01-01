/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Host C99 + ASan/UBSan test suite for the accelerator drivers:
 *   1. Lossless Delta-Rice codec (4 streams + rail-to-rail + naive-16-bit-wrap negative control
 *      + EBM1 encoded frame framing/CRC-32C + 1-bit mutation reject).
 *   2. SMP deterministic compute block, fold digest, and Shell sort verifier.
 *   3. PCNT 4x quadrature state-transition model (+400 / 0 / -400 / 0).
 *   4. RSA / MPI Montgomery M', R^2 mod M, CIOS modexp KATs (512/1024/2048/e=65537)
 *      + 1-bit corrupted modulus/exponent fail-closed negative controls. */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "ebm_types.h"
#include "ebm_codec.h"
#include "ebm_telemetry.h"
#include "smp_ipc.h"
#include "pcnt_hw.h"
#include "rsa_mpi_hw.h"

static i16 wave32(u32 a)
{
    static const i16 t[9] = { 0, 25, 49, 71, 90, 106, 117, 125, 127 };
    u32 i = a & 15u;
    i16 v = t[i > 8u ? (16u - i) : i];
    return (a & 16u) ? (i16)(-v) : v;
}

typedef struct {
    u8 buf[16384];
    u32 len;
} mem_sink_t;

static void mem_sink_fn(void *ctx, u8 b)
{
    mem_sink_t *ms = (mem_sink_t *)ctx;
    assert(ms->len < sizeof(ms->buf));
    ms->buf[ms->len++] = b;
}

static void test_codec(void)
{
    static i16 s[4][512] __attribute__((aligned(16)));
    static u32 u_sc[512] __attribute__((aligned(16)));
    static u32 u_pie[512] __attribute__((aligned(16)));
    static u8 enc_sc[2048], enc_pie[2048];
    static i16 dec[512];

    for (u32 i = 0u; i < 512u; ++i) {
        s[0][i] = (i16)((i < 256u) ? (120u + (i & 15u)) : (3800u - (i & 15u)));
        s[2][i] = ((i >> 5) & 1u) ? (i16)12000 : (i16)(-12000);
        s[3][i] = (i & 1u) ? (i16)32767 : (i16)(-32768);
    }
    for (u32 i = 0u; i < 512u; i += 2u) {
        u32 t = i >> 1;
        s[1][i]      = (i16)(120 * (i32)wave32(t));
        s[1][i + 1u] = (i16)(120 * (i32)wave32(t + 8u));
    }

    const u32 lanes[4] = { 1u, 2u, 1u, 1u };
    mem_sink_t sink;
    sink.len = 0u;
    ebm_stream_out_t st;
    ebm_stream_init(&st, mem_sink_fn, &sink);

    for (u32 k = 0u; k < 4u; ++k) {
        ebm_delta_zigzag_scalar(s[k], 0u, 512u, lanes[k], u_sc);
        ebm_delta_zigzag_pie(s[k], 0u, 512u, lanes[k], u_pie);
        assert(memcmp(u_sc, u_pie, sizeof(u_sc)) == 0);

        u8 ov1 = 1u, ov2 = 1u;
        size_t n1 = ebm_encode(EBM_DELTA_RICE, lanes[k], s[k], 512u, enc_sc, sizeof(enc_sc), &ov1);
        size_t n2 = ebm_encode_pie(EBM_DELTA_RICE, lanes[k], s[k], 512u, enc_pie, sizeof(enc_pie), &ov2);
        assert(n1 > 0 && n1 == n2 && ov1 == 0u && ov2 == 0u);
        assert(memcmp(enc_sc, enc_pie, n1) == 0);

        size_t dn = ebm_decode(EBM_DELTA_RICE, lanes[k], enc_pie, n2, dec, 512u, 512u);
        assert(dn == 512u && memcmp(dec, s[k], sizeof(dec)) == 0);

        assert(ebm_stream_emit_encoded(&st, EBM_DELTA_RICE, (lanes[k] == 2u) ? 4u : 0u,
                                       512u, enc_pie, (u32)n2) == 1);
    }
    assert(ebm_stream_close(&st, 1) == 1);
    assert(sink.len > 200u);

    /* Fail-closed naive 16-bit wrap negative control on rail-to-rail stream */
    ebm_delta_zigzag_scalar(s[3], 0u, 512u, 1u, u_sc);
    ebm_delta_zigzag_naive16_wrap(s[3], 0u, 512u, 1u, u_pie);
    u32 diff = 0u;
    for (u32 i = 0u; i < 512u; ++i) {
        if (u_sc[i] != u_pie[i]) diff++;
    }
    assert(diff == 511u);
    size_t n_bad = ebm_rice(s[3], 512u, 1u, enc_sc, sizeof(enc_sc), ebm_delta_zigzag_naive16_wrap);
    assert(n_bad > 0);
    size_t d_bad = ebm_decode(EBM_DELTA_RICE, 1u, enc_sc, n_bad, dec, 512u, 512u);
    assert(d_bad == 0u || memcmp(dec, s[3], sizeof(dec)) != 0);

    puts("accel_suite: codec + rail-to-rail + naive16-wrap negative PASSED");
}

static void test_smp_helpers(void)
{
    u32 arr[10] = { 90u, 10u, 50u, 30u, 70u, 20u, 80u, 40u, 60u, 10u };
    ebm_u32_sort(arr, 10u);
    for (u32 i = 1u; i < 10u; ++i) assert(arr[i - 1u] <= arr[i]);

    u32 c1[EBM_SMP_PAR_BLOCKS], c2[EBM_SMP_PAR_BLOCKS];
    for (u32 i = 0u; i < EBM_SMP_PAR_BLOCKS; ++i) c1[i] = ebm_smp_compute_block(i);
    for (u32 i = EBM_SMP_PAR_BLOCKS / 2u; i < EBM_SMP_PAR_BLOCKS; ++i) c2[i] = ebm_smp_compute_block(i);
    for (u32 i = 0u; i < EBM_SMP_PAR_BLOCKS / 2u; ++i) c2[i] = ebm_smp_compute_block(i);
    u32 d1 = ebm_smp_fold_blocks(c1, EBM_SMP_PAR_BLOCKS);
    u32 d2 = ebm_smp_fold_blocks(c2, EBM_SMP_PAR_BLOCKS);
    assert(d1 == d2 && d1 != 0u);

    puts("accel_suite: smp deterministic block + sort PASSED");
}

static void test_pcnt_model(void)
{
    static const u8 gray[4] = { 0u, 2u, 3u, 1u }; /* bit1=A, bit0=B */
    i32 cnt = 0;
    u32 idx = 0u;
    for (u32 e = 0u; e < 400u; ++e) {
        u32 nxt = (idx + 1u) & 3u;
        cnt += ebm_pcnt_quad4x_model_step(gray[idx], gray[nxt]);
        idx = nxt;
    }
    assert(cnt == 400);
    for (u32 e = 0u; e < 800u; ++e) {
        u32 nxt = (idx + 3u) & 3u;
        cnt += ebm_pcnt_quad4x_model_step(gray[idx], gray[nxt]);
        idx = nxt;
    }
    assert(cnt == -400);
    for (u32 e = 0u; e < 400u; ++e) {
        u32 nxt = (idx + 1u) & 3u;
        cnt += ebm_pcnt_quad4x_model_step(gray[idx], gray[nxt]);
        idx = nxt;
    }
    assert(cnt == 0);

    puts("accel_suite: pcnt 4x quadrature model PASSED");
}

static void test_rsa_mpi(void)
{
    assert((0x12345679u * ebm_rsa_calc_m_prime(0x12345679u)) == 0xffffffffu);
    ebm_rsa_suite_t rsa;
    int ok = ebm_rsa_run_suite(&rsa);
    assert(ok == 1);
    assert(rsa.r512.kat_ok == 1 && rsa.r512.sw_crc == 0xa345644bu);
    assert(rsa.r1024.kat_ok == 1 && rsa.r1024.sw_crc == 0x1ed0daa3u);
    assert(rsa.r2048.kat_ok == 1 && rsa.r2048.sw_crc == 0x5f2d292fu);
    assert(rsa.r2048_e65537.kat_ok == 1 && rsa.r2048_e65537.sw_crc == 0x76311db3u);
    assert(rsa.neg_m_caught == 1 && rsa.neg_m_crc == 0xdf989335u);
    assert(rsa.neg_y_caught == 1 && rsa.neg_y_crc == 0xb70ea0b7u);

    puts("accel_suite: rsa-512/1024/2048/e65537 + M/Y negative controls PASSED");
}

int main(void)
{
    test_codec();
    test_smp_helpers();
    test_pcnt_model();
    test_rsa_mpi();
    puts("accel_suite: ALL CHECKS PASSED");
    return 0;
}
