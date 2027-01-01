/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3 PIE 128-bit SIMD Q15 FFT kernels (Xtensa CALL0 ABI).
 * Exact bit-for-bit match to dsp/fft_q15.c scalar reference across all inputs.
 * All vector pointers entering these kernels are 16-byte aligned. */
#if defined(S3)
    .text
    .align 4

/* void ebm_pie_hann_mul_q15(const i16 *in_real, const i16 *win, i16 *out_real, u32 n8)
 * a2 = in_real, a3 = win, a4 = out_real, a5 = n8 (N / 8)
 * Computes out[i] = ((i32)in[i] * (i32)win[i]) >> 15 for 8 samples per loop iteration. */
    .balign 4
    .global ebm_pie_hann_mul_q15
    .type ebm_pie_hann_mul_q15,@function
ebm_pie_hann_mul_q15:
    beqz    a5, .Lhann_done
    movi    a6, 15
    wsr.sar a6
    loop    a5, .Lhann_done
    ee.vld.128.ip   q0, a2, 16
    ee.vld.128.ip   q1, a3, 16
    ee.vmul.s16     q2, q0, q1
    ee.vst.128.ip   q2, a4, 16
.Lhann_done:
    ret
    .size ebm_pie_hann_mul_q15, .-ebm_pie_hann_mul_q15

/* void ebm_pie_fft_stage0_q15(i16 *cplx, u32 n_groups8)
 * a2 = cplx (16-byte aligned), a3 = N / 8 (number of 8-complex groups = 32 or 128).
 * Processes 4 Radix-2 butterflies (8 complex points) per loop iteration with W=(1,0),
 * 1/2 scaling via (x * 32767) >> 16, and zero-preserving +1 sum-bias cancellation. */
    .balign 4
    .global ebm_pie_fft_stage0_q15
    .type ebm_pie_fft_stage0_q15,@function
ebm_pie_fft_stage0_q15:
    beqz    a3, .Ls0_ret
    addi    a1, a1, -16
    movi    a6, 16
    wsr.sar a6
    movi    a6, 1
    slli    a6, a6, 15
    addi    a6, a6, -1
    s16i    a6, a1, 0
    movi    a6, 1
    s16i    a6, a1, 2
    mov     a6, a1
    ee.vldbc.16.ip  q6, a6, 2       /* q6 = {32767 x 8} */
    ee.vldbc.16.ip  q7, a6, 0       /* q7 = {1 x 8} */
    ee.zero.q       q5              /* q5 = {0 x 8} */
    mov     a4, a2                  /* read ptr */
    loop    a3, .Ls0_done
    ee.vld.128.ip   q0, a4, 16      /* [c0, c1, c2, c3] */
    ee.vld.128.ip   q1, a4, 16      /* [c4, c5, c6, c7] */
    ee.vunzip.32    q0, q1          /* q0=[c0,c2,c4,c6], q1=[c1,c3,c5,c7] */
    ee.vmul.s16     q0, q0, q6      /* a' = (a * 32767) >> 16 */
    ee.vmul.s16     q1, q1, q6      /* b' = (b * 32767) >> 16 */
    ee.vadds.s16    q2, q0, q1      /* sum = a' + b' */
    ee.vsubs.s16    q3, q0, q1      /* diff = a' - b' */
    ee.vcmp.eq.s16  q4, q2, q5      /* -1 where sum == 0, else 0 */
    ee.vadds.s16    q2, q2, q7      /* sum + 1 */
    ee.vadds.s16    q2, q2, q4      /* sum + (sum != 0 ? 1 : 0) */
    ee.vzip.32      q2, q3          /* [s0,d0,s2,d2], [s4,d4,s6,d6] */
    ee.vst.128.ip   q2, a2, 16
    ee.vst.128.ip   q3, a2, 16
.Ls0_done:
    addi    a1, a1, 16
.Ls0_ret:
    ret
    .size ebm_pie_fft_stage0_q15, .-ebm_pie_fft_stage0_q15

/* void ebm_pie_fft_stage1_q15(i16 *cplx, u32 n_groups8, const i16 *tw_stage1)
 * a2 = cplx (16-byte aligned), a3 = N / 8, a4 = tw_stage1 ({(32767,0),(0,-32767)} x2).
 * Processes two 4-point groups (4 butterflies, 8 complex points) per loop iteration. */
    .balign 4
    .global ebm_pie_fft_stage1_q15
    .type ebm_pie_fft_stage1_q15,@function
ebm_pie_fft_stage1_q15:
    beqz    a3, .Ls1_ret
    addi    a1, a1, -16
    movi    a6, 16
    wsr.sar a6
    movi    a6, 1
    slli    a6, a6, 15
    addi    a6, a6, -1
    s16i    a6, a1, 0
    movi    a6, 1
    s16i    a6, a1, 2
    mov     a6, a1
    ee.vldbc.16.ip  q6, a6, 2       /* q6 = {32767 x 8} */
    ee.vldbc.16.ip  q7, a6, 0       /* q7 = {1 x 8} */
    ee.zero.q       q5              /* q5 = {0 x 8} */
    ee.vld.128.ip   q2, a4, 0       /* q2 = [W0, W1, W0, W1] */
    mov     a5, a2                  /* read ptr */
    loop    a3, .Ls1_done
    ee.vld.l.64.ip  q0, a5, 8       /* q0.lo = [c0, c1] */
    ee.vld.l.64.ip  q1, a5, 8       /* q1.lo = [c2, c3] */
    ee.vld.h.64.ip  q0, a5, 8       /* q0.hi = [c4, c5] */
    ee.vld.h.64.ip  q1, a5, 8       /* q1.hi = [c6, c7] */
    ee.vmul.s16     q0, q0, q6      /* a' = (a * 32767) >> 16 */
    ee.cmul.s16     q3, q1, q2, 0   /* t[0..1] = (b[0..1] * W[0..1]) >> 16 */
    ee.cmul.s16     q3, q1, q2, 1   /* t[2..3] = (b[2..3] * W[2..3]) >> 16 */
    ee.vadds.s16    q4, q0, q3      /* sum */
    ee.vsubs.s16    q1, q0, q3      /* diff */
    ee.vcmp.eq.s16  q3, q4, q5      /* -1 where sum == 0 */
    ee.vadds.s16    q4, q4, q7      /* sum + 1 */
    ee.vadds.s16    q4, q4, q3      /* sum + (sum != 0 ? 1 : 0) */
    ee.vst.l.64.ip  q4, a2, 8       /* [s0, s1] */
    ee.vst.l.64.ip  q1, a2, 8       /* [d0, d1] */
    ee.vst.h.64.ip  q4, a2, 8       /* [s4, s5] */
    ee.vst.h.64.ip  q1, a2, 8       /* [d4, d5] */
.Ls1_done:
    addi    a1, a1, 16
.Ls1_ret:
    ret
    .size ebm_pie_fft_stage1_q15, .-ebm_pie_fft_stage1_q15

/* void ebm_pie_fft_stage_ge4_q15(i16 *cplx, u32 n, u32 half, const i16 *tw_stage)
 * a2 = cplx (16-byte aligned), a3 = n, a4 = half (>= 4, multiple of 4), a5 = tw_stage (16-byte aligned).
 * Processes 4 contiguous Radix-2 butterflies per inner loop iteration with zero pipeline stalls. */
    .balign 4
    .global ebm_pie_fft_stage_ge4_q15
    .type ebm_pie_fft_stage_ge4_q15,@function
ebm_pie_fft_stage_ge4_q15:
    addi    a1, a1, -16
    s32i    a12, a1, 0
    movi    a6, 16
    wsr.sar a6
    movi    a6, 1
    slli    a6, a6, 15
    addi    a6, a6, -1
    s16i    a6, a1, 4
    movi    a6, 1
    s16i    a6, a1, 6
    addi    a6, a1, 4
    ee.vldbc.16.ip  q6, a6, 2       /* q6 = {32767 x 8} */
    ee.vldbc.16.ip  q7, a6, 0       /* q7 = {1 x 8} */
    ee.zero.q       q5              /* q5 = {0 x 8} */

    slli    a7, a4, 2               /* a7 = half_bytes = half * 4 */
    slli    a6, a4, 3               /* a6 = step_bytes = half * 8 */
    slli    a8, a3, 2               /* a8 = n * 4 */
    add     a8, a2, a8              /* a8 = cplx_end */
    srli    a9, a4, 2               /* a9 = quads = half / 4 (>= 1) */

.Lge4_group:
    mov     a10, a2                 /* pa = base */
    add     a11, a2, a7             /* pb = base + half_bytes */
    mov     a12, a5                 /* ptw = tw_stage */
    loop    a9, .Lge4_inner_end
    ee.vld.128.ip   q0, a10, 0      /* load 4 complex a */
    ee.vld.128.ip   q1, a11, 0      /* load 4 complex b */
    ee.vld.128.ip   q2, a12, 16     /* load 4 complex twiddles */
    ee.vmul.s16     q0, q0, q6      /* a' = (a * 32767) >> 16 */
    ee.cmul.s16     q3, q1, q2, 0   /* t[0..1] = (b[0..1] * w[0..1]) >> 16 */
    ee.cmul.s16     q3, q1, q2, 1   /* t[2..3] = (b[2..3] * w[2..3]) >> 16 */
    ee.vadds.s16    q4, q0, q3      /* sum = a' + t */
    ee.vsubs.s16    q1, q0, q3      /* diff = a' - t */
    ee.vcmp.eq.s16  q3, q4, q5      /* -1 where sum == 0 */
    ee.vadds.s16    q4, q4, q7      /* sum + 1 */
    ee.vst.128.ip   q1, a11, 16     /* store 4 complex diff */
    ee.vadds.s16    q4, q4, q3      /* sum + (sum != 0 ? 1 : 0) */
    ee.vst.128.ip   q4, a10, 16     /* store 4 complex sum */
.Lge4_inner_end:
    add     a2, a2, a6              /* base += step_bytes */
    bltu    a2, a8, .Lge4_group

    l32i    a12, a1, 0
    addi    a1, a1, 16
    ret
    .size ebm_pie_fft_stage_ge4_q15, .-ebm_pie_fft_stage_ge4_q15
#endif
