/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Hand-written ESP32-S3 Xtensa PIE 128-bit SIMD DSP kernels (Xtensa CALL0 ABI).
 * Exact 0-LSB bit-for-bit parity with dsp/pie_kernels_c99.c across the entire signed
 * 16-bit input range [-32768, +32767], arbitrary lengths, and alignment edge cases.
 *
 * CALL0 ABI discipline:
 *   Arguments:    a2..a7
 *   Return value: a2 (32-bit), a2=lo / a3=hi (64-bit)
 *   Caller-saved: a2..a11, q0..q7, ACCX, SAR, SAR_BYTE
 *   Callee-saved: a0 (if modified), a1 (16-byte aligned SP), a12..a15 */
#if defined(S3) && !defined(EBM_HOST)
    .text
    .align 4

/* ============================================================================
 * 1. i64 ebm_pie_dot_i16(const i16 *a, const i16 *b, u32 n)
 *      a2 = a, a3 = b, a4 = n
 *      returns (a2 = sum_lo, a3 = sum_hi)
 *
 * Uses 3-way double-buffered EE.VMULAS.S16.ACCX.LD.IP (6 cycles / 24 samples =
 * 0.25 cycles/sample, zero pipeline stalls, zero load/MAC register aliasing,
 * zero out-of-bounds over-reads). Flushes 40-bit ACCX via RUR.ACCX_0 / RUR.ACCX_1
 * + SEXT 7 every <= 62 vectors (496 samples) into 64-bit (a8, a9) so even
 * rail-to-rail (-32768 * -32768) streams of arbitrary length never saturate ACCX.
 * No callee-saved registers touched; zero stack frame.
 * ============================================================================ */
    .balign 4
    .global ebm_pie_dot_i16
    .type ebm_pie_dot_i16,@function
ebm_pie_dot_i16:
    movi    a8, 0                   /* acc_lo = 0 */
    movi    a9, 0                   /* acc_hi = 0 */
    beqz    a2, .Ldot_ret
    beqz    a3, .Ldot_ret
    beqz    a4, .Ldot_ret

    or      a5, a2, a3
    extui   a5, a5, 0, 4
    bnez    a5, .Ldot_scalar        /* unaligned pointer -> exact scalar */
    srli    a5, a4, 3               /* a5 = remaining 8-sample vectors */
    beqz    a5, .Ldot_scalar        /* n < 8 -> exact scalar */

.Ldot_chunk:
    movi    a6, 62                  /* max 62 * 8 = 496 samples: 496 * 2^30 < 2^39 - 1 */
    minu    a6, a5, a6              /* a6 = V in [1..62] */
    sub     a5, a5, a6              /* remaining_vecs -= V */
    ee.zero.accx

    bltui   a6, 5, .Ldot_small_vecs
    /* Compute T = (V - 2) / 3 for V - 2 in [3..60] via exact magic 0x5556 >> 16.
     * Preload 2 vectors + loop T * 3 vectors + 2 epilogue MACs = 3*T + 2 vectors. */
    addi    a7, a6, -2
    movi    a10, 0x55
    slli    a10, a10, 8
    addi    a10, a10, 0x56          /* 0x5556 = ceil(65536 / 3) */
    mull    a7, a7, a10
    srli    a7, a7, 16              /* a7 = T in [1..20] */
    addx2   a10, a7, a7             /* a10 = 3 * T */
    addi    a10, a10, 2             /* a10 = 3 * T + 2 */
    sub     a6, a6, a10             /* a6 = rem_v in [0..2] */

    ee.vld.128.ip   q0, a2, 16      /* a[0] */
    ee.vld.128.ip   q1, a3, 16      /* b[0] */
    ee.vld.128.ip   q2, a2, 16      /* a[1] */
    ee.vld.128.ip   q3, a3, 16      /* b[1] */

    loop    a7, .Ldot_pipe_end
    ee.vmulas.s16.accx.ld.ip    q4, a2, 16, q0, q1
    ee.vld.128.ip               q5, a3, 16
    ee.vmulas.s16.accx.ld.ip    q0, a2, 16, q2, q3
    ee.vld.128.ip               q1, a3, 16
    ee.vmulas.s16.accx.ld.ip    q2, a2, 16, q4, q5
    ee.vld.128.ip               q3, a3, 16
.Ldot_pipe_end:
    ee.vmulas.s16.accx          q0, q1
    ee.vmulas.s16.accx          q2, q3
    beqz    a6, .Ldot_flush

.Ldot_small_vecs:
    loop    a6, .Ldot_flush
    ee.vld.128.ip               q0, a2, 16
    ee.vld.128.ip               q1, a3, 16
    ee.vmulas.s16.accx          q0, q1

.Ldot_flush:
    rur.accx_0  a10                 /* low 32 bits of 40-bit signed ACCX */
    rur.accx_1  a11                 /* high 8 bits of ACCX (zero-extended by hardware) */
    sext        a11, a11, 7         /* sign-extend bit 7 into bits 31..8 */
    add         a8, a8, a10
    add         a9, a9, a11
    bgeu        a8, a10, .Ldot_nc
    addi        a9, a9, 1
.Ldot_nc:
    bnez        a5, .Ldot_chunk

    extui   a4, a4, 0, 3            /* tail = n & 7 */
    beqz    a4, .Ldot_ret

.Ldot_scalar:
    l16si   a10, a2, 0
    l16si   a11, a3, 0
    mull    a10, a10, a11           /* exact signed 32-bit product in [-2^30+2^15, +2^30] */
    srai    a11, a10, 31            /* sign-extend product to 64 bits */
    add     a8, a8, a10
    add     a9, a9, a11
    bgeu    a8, a10, .Ldot_snc
    addi    a9, a9, 1
.Ldot_snc:
    addi    a2, a2, 2
    addi    a3, a3, 2
    addi    a4, a4, -1
    bnez    a4, .Ldot_scalar

.Ldot_ret:
    mov     a2, a8
    mov     a3, a9
    ret
    .size ebm_pie_dot_i16, .-ebm_pie_dot_i16


/* ============================================================================
 * 2a. The filter with one result at a time. ebm_pie_fir_q15() below takes it for fewer than 8 results or more than 64 taps.
 *      a2 = x, a3 = h, a4 = y, a5 = n_out, a6 = n_taps
 *
 * Computes y[i] = sat16((16384 + sum_{k=0}^{n_taps-1} x[i + k] * h[k]) >> 15).
 *   - 16-byte aligned h and 8 <= n_taps <= 504:
 *       * Initializes 40-bit ACCX to 16384 (+0.5 LSB Q15 rounding).
 *       * When (&x[i] & 15) != 0 (7/8 of samples): uses EE.LD.128.USAR.IP +
 *         period-4 32-tap zero-stall EE.VMULAS.S16.ACCX.LD.IP.QUP pipeline
 *         (8 cycles / 32 taps = 0.25 cycles/tap). Every 16-byte word it
 *         loads holds at least one input sample.
 *       * When (&x[i] & 15) == 0 (1/8 of samples): uses 3-way zero-stall
 *         EE.VMULAS.S16.ACCX.LD.IP pipeline (0.25 cycles/tap).
 *       * When n_taps % 8 == 0: finishes directly via EE.SRS.ACCX (>>15) + CLAMPS 15.
 *       * When n_taps % 8 != 0: reads ACCX via RUR.ACCX_0/1 + SEXT 7, adds the
 *         1..7 scalar tail taps in 64-bit, shifts >> 15 via SRC, and CLAMPS 15.
 *   - Unaligned h, n_taps < 8, or n_taps > 504: exact 64-bit scalar fallback.
 * ============================================================================ */
    .balign 4
    .type fir_one_by_one,@function
fir_one_by_one:
    beqz    a2, .Lfir_early_ret
    beqz    a3, .Lfir_early_ret
    beqz    a4, .Lfir_early_ret
    beqz    a5, .Lfir_early_ret
    bnez    a6, .Lfir_push
    /* n_taps == 0: (16384 + 0) >> 15 == 0 for all n_out samples */
    movi    a7, 0
    loop    a5, .Lfir_early_ret
    s16i    a7, a4, 0
    addi    a4, a4, 2
.Lfir_early_ret:
    ret

.Lfir_push:
    addi    a1, a1, -16
    s32i    a12, a1, 0
    s32i    a13, a1, 4
    s32i    a14, a1, 8
    s32i    a15, a1, 12

    mov     a12, a6                 /* a12 = n_taps */
    movi    a14, 1
    slli    a14, a14, 14            /* a14 = 16384 (+0.5 LSB rounding) */
    movi    a15, 15                 /* a15 = 15 (Q15 right shift for EE.SRS.ACCX) */

    extui   a7, a3, 0, 4
    bnez    a7, .Lfir_scalar_all    /* unaligned h -> exact 64-bit scalar */
    bltui   a6, 8, .Lfir_scalar_all
    movi    a7, 505
    bgeu    a6, a7, .Lfir_scalar_all

    srli    a13, a6, 3              /* a13 = V = n_taps >> 3 in [1..63] */

.Lfir_out_loop:
    movi    a8, 0
    wur.accx_0  a14                 /* ACCX = 16384 */
    wur.accx_1  a8
    mov     a6, a2                  /* px = &x[i] */
    mov     a7, a3                  /* ph = &h[0] */
    extui   a8, a6, 0, 4            /* px & 15 */
    beqz    a8, .Lfir_aligned_x

    /* --- Unaligned px path: SAR_BYTE in {2,4,6,8,10,12,14}, loads V+1 aligned 16B words --- */
    bltui   a13, 6, .Lfir_unalign_small

    addi    a9, a13, -2
    srli    a8, a9, 2               /* a8 = Q = (V - 2) >> 2 >= 1 */
    extui   a9, a9, 0, 2            /* a9 = rem_v = (V - 2) & 3 in [0..3] */

    /* Prime period-4 32-tap zero-stall pipeline: X[0], X[1], X[2] and H[0], H[1] */
    ee.ld.128.usar.ip   q3, a6, 16  /* q3 = X[0], SAR_BYTE = px & 15 */
    ee.vld.128.ip       q0, a6, 16  /* q0 = X[1] */
    ee.vld.128.ip       q1, a6, 16  /* q1 = X[2] */
    ee.vld.128.ip       q4, a7, 16  /* q4 = H[0] */
    ee.src.q            q2, q3, q0  /* q2 = U[0] = shift(X[0], X[1]) */
    ee.vld.128.ip       q5, a7, 16  /* q5 = H[1] */

    loop    a8, .Lfir_u_pipe_end
    ee.vmulas.s16.accx.ld.ip.qup    q3, a6, 16, q2, q4, q0, q1
    ee.vld.128.ip                   q4, a7, 16
    ee.vmulas.s16.accx.ld.ip.qup    q2, a6, 16, q0, q5, q1, q3
    ee.vld.128.ip                   q5, a7, 16
    ee.vmulas.s16.accx.ld.ip.qup    q0, a6, 16, q1, q4, q3, q2
    ee.vld.128.ip                   q4, a7, 16
    ee.vmulas.s16.accx.ld.ip.qup    q1, a6, 16, q3, q5, q2, q0
    ee.vld.128.ip                   q5, a7, 16
.Lfir_u_pipe_end:
    /* Epilogue: q2=U[4Q], q4=H[4Q], q0=X[4Q+1], q1=X[4Q+2], q5=H[4Q+1] */
    ee.src.q            q0, q0, q1  /* q0 = U[4Q+1]; q1 still holds X[4Q+2] */
    ee.vmulas.s16.accx  q2, q4
    ee.vmulas.s16.accx  q0, q5

    beqz    a9, .Lfir_unalign_done
    loop    a9, .Lfir_u_rem_end
    ee.vld.128.ip       q0, a6, 16
    ee.vld.128.ip       q4, a7, 16
    ee.src.q.qup        q2, q1, q0
    ee.vmulas.s16.accx  q2, q4
.Lfir_u_rem_end:
    j       .Lfir_unalign_done

.Lfir_unalign_small:
    ee.ld.128.usar.ip   q1, a6, 16  /* q1 = X[0], SAR_BYTE = px & 15 */
    loop    a13, .Lfir_unalign_done
    ee.vld.128.ip       q0, a6, 16
    ee.vld.128.ip       q4, a7, 16
    ee.src.q.qup        q2, q1, q0
    ee.vmulas.s16.accx  q2, q4

.Lfir_unalign_done:
    /* a6 incremented by 16*(V+1) = px + 16*V + 16; rewind 16B so a6 == &x[i + 8*V]. */
    addi    a6, a6, -16
    j       .Lfir_vec_done

    /* --- 16-byte aligned px path (1/8 of samples): loads exact V aligned words --- */
.Lfir_aligned_x:
    mov     a8, a13
    bltui   a8, 5, .Lfir_align_small
    addi    a9, a8, -2
    movi    a10, 0x55
    slli    a10, a10, 8
    addi    a10, a10, 0x56          /* 0x5556 = ceil(65536 / 3) */
    mull    a9, a9, a10
    srli    a9, a9, 16              /* T = (V - 2) / 3 */
    addx2   a10, a9, a9
    addi    a10, a10, 2
    sub     a8, a8, a10             /* rem_v in [0..2] */

    ee.vld.128.ip   q0, a6, 16
    ee.vld.128.ip   q1, a7, 16
    ee.vld.128.ip   q2, a6, 16
    ee.vld.128.ip   q3, a7, 16

    loop    a9, .Lfir_a_pipe_end
    ee.vmulas.s16.accx.ld.ip    q4, a6, 16, q0, q1
    ee.vld.128.ip               q5, a7, 16
    ee.vmulas.s16.accx.ld.ip    q0, a6, 16, q2, q3
    ee.vld.128.ip               q1, a7, 16
    ee.vmulas.s16.accx.ld.ip    q2, a6, 16, q4, q5
    ee.vld.128.ip               q3, a7, 16
.Lfir_a_pipe_end:
    ee.vmulas.s16.accx          q0, q1
    ee.vmulas.s16.accx          q2, q3
    beqz    a8, .Lfir_vec_done

.Lfir_align_small:
    loop    a8, .Lfir_vec_done
    ee.vld.128.ip               q0, a6, 16
    ee.vld.128.ip               q1, a7, 16
    ee.vmulas.s16.accx          q0, q1

.Lfir_vec_done:
    extui   a8, a12, 0, 3           /* rem_taps = n_taps & 7 */
    bnez    a8, .Lfir_tail_taps

    /* n_taps % 8 == 0: shift ACCX >> 15 and saturate to Q15 in 2 cycles */
    ee.srs.accx a10, a15, 0
    clamps      a10, a10, 15
    s16i        a10, a4, 0
    addi        a2, a2, 2
    addi        a4, a4, 2
    addi        a5, a5, -1
    bnez        a5, .Lfir_out_loop
    j           .Lfir_pop_ret

.Lfir_tail_taps:
    /* n_taps is invariant across n_out, so EE.SRS.ACCX is never reached on this call
     * and a15 is free as a scratch register (restored from stack at .Lfir_pop_ret). */
    rur.accx_0  a9
    rur.accx_1  a10
    sext        a10, a10, 7
.Lfir_tail_loop:
    l16si       a11, a6, 0
    l16si       a15, a7, 0
    mull        a11, a11, a15
    srai        a15, a11, 31
    add         a9, a9, a11
    add         a10, a10, a15
    bgeu        a9, a11, .Lfir_tnc
    addi        a10, a10, 1
.Lfir_tnc:
    addi        a6, a6, 2
    addi        a7, a7, 2
    addi        a8, a8, -1
    bnez        a8, .Lfir_tail_loop
    ssai        15
    src         a9, a10, a9         /* n_taps <= 504 => |acc >> 15| < 2^24 < 2^31 */
    clamps      a9, a9, 15
    s16i        a9, a4, 0
    addi        a2, a2, 2
    addi        a4, a4, 2
    addi        a5, a5, -1
    bnez        a5, .Lfir_out_loop
    j           .Lfir_pop_ret

    /* --- Exact 64-bit scalar fallback (unaligned h, n_taps < 8, or n_taps > 504) --- */
.Lfir_scalar_all:
    mov     a6, a2
    mov     a7, a3
    mov     a8, a12                 /* k = n_taps (> 0) */
    mov     a9, a14                 /* acc_lo = 16384 */
    movi    a10, 0                  /* acc_hi = 0 */
.Lfir_sc_inner:
    l16si   a11, a6, 0
    l16si   a15, a7, 0
    mull    a11, a11, a15
    srai    a15, a11, 31
    add     a9, a9, a11
    add     a10, a10, a15
    bgeu    a9, a11, .Lfir_sc_nc
    addi    a10, a10, 1
.Lfir_sc_nc:
    addi    a6, a6, 2
    addi    a7, a7, 2
    addi    a8, a8, -1
    bnez    a8, .Lfir_sc_inner

    ssai    15
    src     a9, a10, a9             /* q_lo = (acc >> 15)[31:0] */
    srai    a10, a10, 15            /* q_hi = (acc >> 15)[63:32] */
    srai    a11, a9, 31             /* expected q_hi if q fits in s32 */
    beq     a10, a11, .Lfir_sc_clamp
    movi    a9, 1
    slli    a9, a9, 15
    addi    a9, a9, -1              /* +32767 */
    bgez    a10, .Lfir_sc_store
    movi    a9, -1
    slli    a9, a9, 15              /* -32768 */
    j       .Lfir_sc_store
.Lfir_sc_clamp:
    clamps  a9, a9, 15
.Lfir_sc_store:
    s16i    a9, a4, 0
    addi    a2, a2, 2
    addi    a4, a4, 2
    addi    a5, a5, -1
    bnez    a5, .Lfir_scalar_all

.Lfir_pop_ret:
    l32i    a12, a1, 0
    l32i    a13, a1, 4
    l32i    a14, a1, 8
    l32i    a15, a1, 12
    addi    a1, a1, 16
    ret
    .size fir_one_by_one, .-fir_one_by_one


/* ============================================================================
 * 3. void ebm_pie_cmag2_i16(const i16 *iq, u32 *out_mag2, u32 n_pairs)
 *      a2 = iq (interleaved {I, Q}), a3 = out_mag2, a4 = n_pairs
 *
 * Computes exact u32 out_mag2[k] = I_k^2 + Q_k^2 for 8 complex bins per loop
 * iteration (~2.125 cycles/bin).
 *
 * Exactness proof at rail-to-rail (-32768, -32768):
 *   I^2, Q^2 in [0, 0x40000000]; high16(I^2) in [0, 0x4000].
 *   Subtracting 0x4000 from high16 before EE.VZIP.16 yields exact signed 32-bit
 *   (I^2 - 2^30) and (Q^2 - 2^30) in [-2^30, 0].
 *   EE.VADDS.S32 produces exact (I^2 + Q^2 - 2^31) in [-2^31, 0] with zero saturation.
 *   EE.XORQ with 0x80000000 restores exact u32 (I^2 + Q^2) in [0, 0x80000000].
 * ============================================================================ */
    .balign 4
    .global ebm_pie_cmag2_i16
    .type ebm_pie_cmag2_i16,@function
ebm_pie_cmag2_i16:
    beqz    a2, .Lcm_ret
    beqz    a3, .Lcm_ret
    beqz    a4, .Lcm_ret

    or      a5, a2, a3
    extui   a5, a5, 0, 4
    bnez    a5, .Lcm_scalar
    srli    a5, a4, 3               /* a5 = n8 = n_pairs / 8 */
    beqz    a5, .Lcm_scalar

    addi    a1, a1, -16
    movi    a6, 1
    slli    a7, a6, 14              /* 0x4000 */
    s16i    a7, a1, 0
    slli    a7, a6, 31              /* 0x80000000 */
    s32i    a7, a1, 4
    mov     a8, a1
    ee.vldbc.16.ip  q7, a8, 4       /* q7 = {0x4000 x 8}, a8 -> a1 + 4 */
    ee.vldbc.32.ip  q6, a8, 0       /* q6 = {0x80000000 x 4} */
    movi    a6, 0                   /* SAR = 0 */
    movi    a7, 16                  /* SAR = 16 */

    /* Preload first 8 complex pairs (zero over-reads via n8 - 1 pipelined loop) */
    ee.vld.128.ip   q0, a2, 16      /* [I0, Q0, I1, Q1, I2, Q2, I3, Q3] */
    ee.vld.128.ip   q1, a2, 16      /* [I4, Q4, I5, Q5, I6, Q6, I7, Q7] */
    addi    a8, a5, -1
    beqz    a8, .Lcm_last_block

    loop    a8, .Lcm_last_block
    wsr.sar             a6                  /* SAR = 0 */
    ee.vunzip.16        q0, q1              /* q0 = I[0..7], q1 = Q[0..7] */
    ee.vmul.s16         q2, q0, q0          /* q2 = low16(I^2) */
    ee.vmul.s16         q3, q1, q1          /* q3 = low16(Q^2) */
    wsr.sar             a7                  /* SAR = 16 */
    ee.vmul.s16         q4, q0, q0          /* q4 = high16(I^2) in [0..0x4000] */
    ee.vmul.s16         q5, q1, q1          /* q5 = high16(Q^2) in [0..0x4000] */
    ee.vsubs.s16        q4, q4, q7          /* q4 = high16(I^2) - 0x4000 */
    ee.vsubs.s16        q5, q5, q7          /* q5 = high16(Q^2) - 0x4000 */
    ee.vzip.16          q2, q4              /* q2 = I[0..3]^2 - 2^30, q4 = I[4..7]^2 - 2^30 */
    ee.vzip.16          q3, q5              /* q3 = Q[0..3]^2 - 2^30, q5 = Q[4..7]^2 - 2^30 */
    ee.vadds.s32.ld.incp q0, a2, q2, q2, q3 /* q2 = mag2[0..3]-2^31; preload next q0 */
    ee.vadds.s32.ld.incp q1, a2, q4, q4, q5 /* q4 = mag2[4..7]-2^31; preload next q1 */
    ee.xorq             q2, q2, q6          /* q2 = exact u32 mag2[0..3] */
    ee.xorq             q4, q4, q6          /* q4 = exact u32 mag2[4..7] */
    ee.vst.128.ip       q2, a3, 16
    ee.vst.128.ip       q4, a3, 16

.Lcm_last_block:
    wsr.sar             a6
    ee.vunzip.16        q0, q1
    ee.vmul.s16         q2, q0, q0
    ee.vmul.s16         q3, q1, q1
    wsr.sar             a7
    ee.vmul.s16         q4, q0, q0
    ee.vmul.s16         q5, q1, q1
    ee.vsubs.s16        q4, q4, q7
    ee.vsubs.s16        q5, q5, q7
    ee.vzip.16          q2, q4
    ee.vzip.16          q3, q5
    ee.vadds.s32        q2, q2, q3
    ee.vadds.s32        q4, q4, q5
    ee.xorq             q2, q2, q6
    ee.xorq             q4, q4, q6
    ee.vst.128.ip       q2, a3, 16
    ee.vst.128.ip       q4, a3, 16
    addi    a1, a1, 16

    extui   a4, a4, 0, 3            /* tail = n_pairs & 7 */
    beqz    a4, .Lcm_ret

.Lcm_scalar:
    loop    a4, .Lcm_ret
    l16si   a5, a2, 0
    l16si   a6, a2, 2
    mull    a5, a5, a5
    mull    a6, a6, a6
    add     a5, a5, a6
    s32i    a5, a3, 0
    addi    a2, a2, 4
    addi    a3, a3, 4
.Lcm_ret:
    ret
    .size ebm_pie_cmag2_i16, .-ebm_pie_cmag2_i16


/* ============================================================================
 * 4. void ebm_pie_window_q15(const i16 *in, const i16 *win, i16 *out, u32 n)
 *      a2 = in, a3 = win, a4 = out, a5 = n
 *
 * Computes exact Q15 saturating out[i] = sat16(((i32)in[i] * (i32)win[i]) >> 15).
 * Uses ping-pong EE.VMUL.S16.LD.INCP (10 cycles / 16 samples = 0.625 cyc/sample,
 * zero pipeline stalls, zero load/mul register aliasing, zero over-reads, safe
 * for in-place out == in).
 *
 * Exact Q15 saturation proof:
 *   Across all 2^32 (i16, i16) pairs, (a * b) >> 15 lies in [-32767, +32767]
 *   except for the sole pair (-32768, -32768) where EE.VMUL.S16 wraps +32768 to
 *   0x8000 (-32768). Since no pair produces -32768 legitimately, EE.VCMP.EQ.S16
 *   against -32768 followed by EE.XORQ maps 0x8000 -> 0x7FFF (+32767) exactly.
 * ============================================================================ */
    .balign 4
    .global ebm_pie_window_q15
    .type ebm_pie_window_q15,@function
ebm_pie_window_q15:
    beqz    a2, .Lwin_ret
    beqz    a3, .Lwin_ret
    beqz    a4, .Lwin_ret
    beqz    a5, .Lwin_ret

    or      a6, a2, a3
    or      a6, a6, a4
    extui   a6, a6, 0, 4
    bnez    a6, .Lwin_scalar
    srli    a6, a5, 3               /* a6 = V = n / 8 */
    beqz    a6, .Lwin_scalar

    addi    a1, a1, -16
    movi    a7, 15
    wsr.sar a7
    movi    a7, -1
    slli    a7, a7, 15              /* -32768 (0xFFFF8000) */
    s16i    a7, a1, 0
    mov     a8, a1
    ee.vldbc.16.ip  q7, a8, 0       /* q7 = {-32768 x 8} */

    /* Preload vector 0 */
    ee.vld.128.ip   q0, a2, 16
    ee.vld.128.ip   q1, a3, 16
    addi    a7, a6, -1              /* a7 = V - 1 >= 0 */
    srli    a8, a7, 1               /* a8 = P = (V - 1) >> 1 */
    beqz    a8, .Lwin_epilogue

    loop    a8, .Lwin_epilogue
    ee.vmul.s16.ld.incp q2, a2, q4, q0, q1  /* q4 = (in[2k]*win[2k])>>15; ld in[2k+1]->q2 */
    ee.vld.128.ip       q3, a3, 16          /* ld win[2k+1]->q3 */
    ee.vcmp.eq.s16      q6, q4, q7          /* 0xFFFF where wrapped to -32768 */
    ee.xorq             q4, q4, q6          /* 0x8000 -> 0x7FFF (+32767) */
    ee.vst.128.ip       q4, a4, 16          /* store out[2k] */
    ee.vmul.s16.ld.incp q0, a2, q5, q2, q3  /* q5 = (in[2k+1]*win[2k+1])>>15; ld in[2k+2]->q0 */
    ee.vld.128.ip       q1, a3, 16          /* ld win[2k+2]->q1 */
    ee.vcmp.eq.s16      q6, q5, q7
    ee.xorq             q5, q5, q6
    ee.vst.128.ip       q5, a4, 16          /* store out[2k+1] */

.Lwin_epilogue:
    ee.vmul.s16         q4, q0, q1
    ee.vcmp.eq.s16      q6, q4, q7
    ee.xorq             q4, q4, q6
    ee.vst.128.ip       q4, a4, 16

    /* If V was even (V - 1 is odd), process the final vector */
    bbci    a7, 0, .Lwin_vec_done
    ee.vld.128.ip       q0, a2, 16
    ee.vld.128.ip       q1, a3, 16
    ee.vmul.s16         q4, q0, q1
    ee.vcmp.eq.s16      q6, q4, q7
    ee.xorq             q4, q4, q6
    ee.vst.128.ip       q4, a4, 16

.Lwin_vec_done:
    addi    a1, a1, 16
    extui   a5, a5, 0, 3            /* tail = n & 7 */
    beqz    a5, .Lwin_ret

.Lwin_scalar:
    loop    a5, .Lwin_ret
    l16si   a6, a2, 0
    l16si   a7, a3, 0
    mull    a6, a6, a7
    srai    a6, a6, 15
    clamps  a6, a6, 15
    s16i    a6, a4, 0
    addi    a2, a2, 2
    addi    a3, a3, 2
    addi    a4, a4, 2
.Lwin_ret:
    ret
    .size ebm_pie_window_q15, .-ebm_pie_window_q15

/* ============================================================================
 * 2b. The filter with eight results at once. In a section of its own, so that programs without it stay as they are.
 *
 * Result j of a pass is the sum of x[j + k] * h[k]. Sorted by samples instead of taps, sample x[t] goes into result j with
 * the tap h[t - j]. So one instruction can work on eight results: it multiplies one sample by the window h[t], h[t - 1] ...
 * h[t - 7]. EE.VSMULAS.S16.QACC.LD.INCP does that, adds the products to eight sums of 40 bits and loads another window, all
 * in one cycle. For that, all n_taps + 7 windows have to be in memory, 16 bytes each. ebm_pie_fir_prepare() writes them.
 *
 * No sum can overflow: it is at most 504 * 2^30 + 2^14, which is less than 2^39.
 *
 * The table, EBM_PIE_FIR_TABLE(n_taps) bytes: 16,384 in each lane | room for eight results | n_taps and a count |
 * 7 empty windows | n_taps + 7 windows | 9 empty ones
 * ============================================================================ */
    .section .text.ebm_pie_fir,"ax",@progbits
    .align 4

/* int ebm_pie_fir_prepare(void *table, const i16 *h, u32 n_taps): a2, a3, a4. 1 if it is done */
    .global ebm_pie_fir_prepare
    .type ebm_pie_fir_prepare,@function
ebm_pie_fir_prepare:
    mov     a7, a2
    movi    a2, 0
    beqz    a7, 2f
    beqz    a3, 2f
    extui   a5, a7, 0, 4
    bnez    a5, 2f
    addi    a5, a4, -1
    movi    a6, 504
    bgeu    a5, a6, 2f
    mov     a2, a7
    movi    a5, 1
    slli    a5, a5, 14
    s16i    a5, a2, 0
    ee.vldbc.16 q4, a2
    ee.vst.128.ip q4, a2, 32            /* 16,384 in each lane, for rounding */
    s32i    a4, a2, 0
    addi    a2, a2, 16
    /* Window t has h[t], h[t - 1] ... h[t - 7] in its lanes, and 0 outside the filter. Seven empty ones come first. */
    ee.zero.q q4
    movi    a5, 7
    loop    a5, 1f
    ee.vst.128.ip q4, a2, 16
1:  movi    a5, 14
    wur.sar_byte a5
    ee.vldbc.16.ip q5, a3, 2
    addi    a5, a4, -1
    loopnez a5, 1f
    ee.src.q q4, q5, q4                 /* all taps one lane up, and h[t] into lane 0 */
    ee.vldbc.16.ip q5, a3, 2
    ee.vst.128.ip q4, a2, 16
1:  ee.src.q q4, q5, q4
    ee.vst.128.ip q4, a2, 16
    ee.zero.q q5
    movi    a5, 16                      /* the filter leaves the lanes, then nine empty ones */
    loop    a5, 1f
    ee.src.q q4, q5, q4
    ee.vst.128.ip q4, a2, 16
1:  movi    a2, 1
2:  ret
    .size ebm_pie_fir_prepare, .-ebm_pie_fir_prepare

/* Eight samples, one lane of \x after the other. Each instruction multiplies one sample by a window of eight taps, adds the
 * products to eight results, and loads the window after next. In between, \next gets the next eight samples.
 * That load also multiplies q5 into ACCX, which nobody reads. EE.VLD.128.IP would do as well, but it has 3 bytes and this
 * one 4. So each FIR_8 has 36 bytes, or 32 without \next, and a loop can begin at any of them without losing a cycle. */
.macro FIR_8 x, next, step
    ee.vsmulas.s16.qacc.ld.incp q0, a8, q0, \x, 0
    ee.vsmulas.s16.qacc.ld.incp q1, a8, q1, \x, 1
    ee.vsmulas.s16.qacc.ld.incp q0, a8, q0, \x, 2
    ee.vsmulas.s16.qacc.ld.incp q1, a8, q1, \x, 3
    ee.vsmulas.s16.qacc.ld.incp q0, a8, q0, \x, 4
    ee.vsmulas.s16.qacc.ld.incp q1, a8, q1, \x, 5
    .ifnb \step
    ee.vmulas.s16.accx.ld.xp    \next, a10, \step, q5, q5
    .else
    .ifnb \next
    ee.vmulas.s16.accx.ld.ip    \next, a10, 16, q5, q5
    .endif
    .endif
    ee.vsmulas.s16.qacc.ld.incp q0, a8, q0, \x, 6
    ee.vsmulas.s16.qacc.ld.incp q1, a8, q1, \x, 7
.endm

/* void ebm_pie_fir_run(void *table, const i16 *x, i16 *y, u32 n_out): a2 ... a5 */
    .balign 4
.Lat_last:  .word .Llast
.Lat_end:   .word .Lend
.Lat_odd:   .word .Lodd
.Lat_even:  .word .Leven
    .global ebm_pie_fir_run
    .type ebm_pie_fir_run,@function
ebm_pie_fir_run:
    beqz    a2, 5f
    beqz    a3, 5f
    beqz    a4, 5f
    beqz    a5, 5f
    l32i    a6, a2, 32                  /* n_taps, or 0 in a table that nobody has prepared */
    beqz    a6, 5f
    addi    a1, a1, -16
    s32i    a0, a1, 0
    s32i    a12, a1, 4
    s32i    a13, a1, 8
    s32i    a14, a1, 12
    ee.vld.128.ip q7, a2, 16            /* a2: room for eight results, from here on */
    addi    a7, a2, 32 + 112            /* window 0 */
    beqi    a6, 1, 3f

    /* y has to begin at 16 bytes. Until then, and for the rest at the end, a pass gives 1 to 7 results. */
    extui   a13, a4, 1, 3
    beqz    a13, 1f
    neg     a13, a13
    extui   a13, a13, 0, 3
    minu    a13, a13, a5
    call0   .Lfew
1:  srli    a14, a5, 3
    beqz    a14, 2f
    slli    a14, a14, 4
    add     a12, a4, a14                /* the end of the results */
    addi    a13, a6, 14
    mov     a11, a4
    call0   .Lpasses
    mov     a4, a11
    add     a3, a3, a14
2:  extui   a13, a5, 0, 3
    beqz    a13, 4f
    call0   .Lfew
    j       4f

    /* With one tap, a pass can need a single vector of samples. The next one may not exist then, so this takes one pass
     * at a time. */
3:  movi    a13, 8
    minu    a13, a13, a5
    call0   .Lfew
    bnez    a5, 3b

4:  l32i    a0, a1, 0
    l32i    a12, a1, 4
    l32i    a13, a1, 8
    l32i    a14, a1, 12
    addi    a1, a1, 16
5:  ret

/* a13 results, 1 to 8. Moves x, y and n_out on. */
    .balign 4
.Lfew:
    mov     a14, a0
    sub     a5, a5, a13
    mov     a11, a2
    addi    a12, a2, 16
    s32i    a13, a2, 20                 /* behind n_taps */
    add     a13, a13, a6
    addi    a13, a13, 6
    call0   .Lpasses
    l32i    a13, a2, 20
    mov     a8, a2
    loop    a13, 1f
    l16si   a9, a8, 0
    addi    a8, a8, 2
    s16i    a9, a4, 0
    addi    a4, a4, 2
1:  addx2   a3, a13, a3
    jx      a14

/* a3: first sample, a11: where the results go, a12: their end, a13: n_taps + 6 + results per pass.
 * Changes a8 ... a11, a13 and q0 ... q4. */
    .balign 4
.Lpasses:
    addi    a1, a1, -32
    s32i    a0, a1, 0
    s32i    a5, a1, 4
    s32i    a14, a1, 8
    s32i    a15, a1, 12
    extui   a8, a3, 1, 3                /* what lies before the first sample in its vector gets empty windows */
    add     a14, a13, a8
    srli    a14, a14, 3                 /* vectors of samples in a pass */
    slli    a8, a8, 4
    sub     a8, a7, a8
    ee.vld.128.ip q0, a8, 16
    ee.vld.128.ip q1, a8, 16
    mov     a9, a8                      /* the third window */
    sub     a0, a12, a11
    srli    a0, a0, 4
    addi    a0, a0, -1                  /* passes after the first */
    movi    a15, 0
    beqz    a0, 1f
    slli    a15, a14, 7                 /* so that a pass ends by loading the first two windows for the next one */
    add     a15, a15, a8
    addi    a15, a15, -32
    mov     a5, a15
    ee.vst.128.ip q0, a5, 16
    ee.vst.128.ip q1, a5, 16
1:  s32i    a15, a1, 16

    mov     a10, a3                     /* an even number of vectors begins with q3, an odd one with q2 */
    ee.vld.128.ip q2, a10, 0
    ee.vld.128.ip q3, a10, 0
    ee.mov.s16.qacc q7
    movi    a15, 15
    addi    a5, a14, -1
    beqz    a5, 1f                      /* with a single vector, the loads at the end get the same one again */
    addi    a10, a10, 16
1:  addi    a13, a5, -1
    slli    a13, a13, 4
    neg     a13, a13                    /* from the last vector back to the second one */
    bgeui   a5, 10, 2f

    /* Up to 10 vectors, which is always enough for 66 taps: the loop is a whole pass without any jump. It begins at the
     * place from where as many vectors are left. */
    addx8   a5, a5, a5
    slli    a5, a5, 2                   /* 36 bytes for each but the last */
    l32r    a14, .Lat_last
    sub     a14, a14, a5
    l32r    a5, .Lat_end
    wsr.lbeg a14
    wsr.lend a5
    wsr.lcount a0
    isync
    jx      a14

    /* More: first a loop over pairs of vectors, and a jump back at the end. */
2:  addi    a5, a14, -10
    srli    a5, a5, 1
    bbci    a14, 0, 1f
    l32r    a14, .Lat_odd
    jx      a14
1:  l32r    a14, .Lat_even
    jx      a14

    .balign 4
.Lodd:
    FIR_8   q2, q3
    nop.n                               /* 5 bytes, so that the loop begins at 4 bytes as well */
    nop
.Leven:
    loopnez a5, .Lten
    FIR_8   q3, q2
    FIR_8   q2, q3
.Lten:
    FIR_8   q3, q2
    FIR_8   q2, q3
    FIR_8   q3, q2
    FIR_8   q2, q3
    FIR_8   q3, q2
    FIR_8   q2, q3
    FIR_8   q3, q2
    FIR_8   q2, q3
    FIR_8   q3, q2, a13
    .org    .Lten + 9 * 36              /* the way in counts on that */
.Llast:
    FIR_8   q2
    mov     a8, a9
    ee.srcmb.s16.qacc q4, a15, 0        /* eight sums, shifted by 15 and saturated */
    ee.vld.128.ip q2, a10, 0            /* the second vector of this pass is the first one of the next */
    ee.vld.128.ip q3, a10, 16
    ee.mov.s16.qacc q7
    ee.vst.128.ip q4, a11, 16
.Lend:
    beq     a11, a12, 1f
    jx      a14

1:  l32i    a8, a1, 16
    beqz    a8, 1f
    ee.zero.q q4                        /* the table as it was */
    ee.vst.128.ip q4, a8, 16
    ee.vst.128.ip q4, a8, 16
1:  l32i    a0, a1, 0
    l32i    a5, a1, 4
    l32i    a14, a1, 8
    l32i    a15, a1, 12
    addi    a1, a1, 32
    ret
    .size ebm_pie_fir_run, .-ebm_pie_fir_run

/* void ebm_pie_fir_q15(const i16 *x, const i16 *h, i16 *y, u32 n_out, u32 n_taps): a2 ... a6. With a table on the stack.
 * With fewer than 8 results, the table can take longer than it saves. Above 64 taps, it would need too much of the stack. */
    .balign 4
    .global ebm_pie_fir_q15
    .type ebm_pie_fir_q15,@function
ebm_pie_fir_q15:
    beqz    a2, 1f
    beqz    a3, 1f
    beqz    a4, 1f
    bltui   a5, 8, fir_by_ones          /* no results, or only a few */
    addi    a7, a6, -1
    bgeui   a7, 64, fir_by_ones         /* more than 64 taps, or none */
    addi    a1, a1, -32
    s32i    a0, a1, 0
    s32i    a2, a1, 4
    s32i    a4, a1, 8
    s32i    a5, a1, 12
    s32i    a12, a1, 16
    mov     a12, a1
    addi    a7, a6, 26
    slli    a7, a7, 4
    sub     a1, a1, a7
    mov     a2, a1
    mov     a4, a6
    call0   ebm_pie_fir_prepare
    mov     a2, a1
    l32i    a3, a12, 4
    l32i    a4, a12, 8
    l32i    a5, a12, 12
    call0   ebm_pie_fir_run
    mov     a1, a12
    l32i    a0, a1, 0
    l32i    a12, a1, 16
    addi    a1, a1, 32
1:  ret
fir_by_ones:
    j       fir_one_by_one
    .size ebm_pie_fir_q15, .-ebm_pie_fir_q15
#endif
