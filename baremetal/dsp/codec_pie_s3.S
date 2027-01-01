/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3 Xtensa PIE 128-bit SIMD widened delta + zigzag kernel (CALL0 ABI).
 * Processes 8 signed 16-bit samples per loop iteration with exact 32-bit widening
 * so rail-to-rail [-32768, +32767] transitions (delta = +/-65535, zigzag <= 131070)
 * never wrap, clip, or overflow. Zero heap; matches usb/src/iq_codec_c99.c bit-for-bit. */
#if defined(S3)
    .text
    .align 4

/* void ebm_pie_delta_zigzag_s3(const int16_t *x, uint32_t b, uint32_t m,
 *                              uint32_t lanes, uint32_t *u)
 *   a2 = x (16-byte aligned base of int16 stream)
 *   a3 = b (starting sample index, multiple of 8)
 *   a4 = m (number of samples to transform)
 *   a5 = lanes (1 or 2)
 *   a6 = u (16-byte aligned output array of m uint32 zigzag values) */
    .balign 4
    .global ebm_pie_delta_zigzag_s3
    .type ebm_pie_delta_zigzag_s3,@function
ebm_pie_delta_zigzag_s3:
    beqz    a4, .Ldz_ret
    slli    a7, a5, 1               /* a7 = 2 * lanes */
    movi    a8, 16
    sub     a8, a8, a7              /* sar_byte = 16 - 2*lanes (14 for l=1, 12 for l=2) */
    wur.sar_byte a8
    ee.zero.q q7                    /* q7 = {0} */

    slli    a7, a3, 1               /* b * 2 bytes */
    add     a7, a2, a7              /* a7 = &x[b] (16-byte aligned) */
    srli    a9, a4, 3               /* a9 = n8 = m / 8 */
    beqz    a9, .Ldz_tail_prep

    beqz    a3, .Ldz_zero_prev
    addi    a8, a7, -16
    ee.vld.128.ip q6, a8, 0         /* q6 = x[b-8 .. b-1] */
    j       .Ldz_vec_loop
.Ldz_zero_prev:
    ee.zero.q q6                    /* q6 = {0} so predecessors for i < lanes are 0 */

.Ldz_vec_loop:
    loop    a9, .Ldz_vec_done
    ee.vld.128.ip   q0, a7, 16      /* q0 = [x0..x7] (8 x int16) */
    ee.src.q        q1, q6, q0      /* q1 = [x[-l]..x[7-l]] (8 x int16) */
    ee.orq          q6, q0, q0      /* save current 8 samples for next iteration */
    ee.vcmp.lt.s16  q2, q0, q7      /* q2 = sign mask of x (0xFFFF if < 0, else 0) */
    ee.vcmp.lt.s16  q3, q1, q7      /* q3 = sign mask of prev */
    ee.vzip.16      q0, q2          /* q0 = int32[x0..x3], q2 = int32[x4..x7] */
    ee.vzip.16      q1, q3          /* q1 = int32[p0..p3], q3 = int32[p4..p7] */
    ee.vsubs.s32    q0, q0, q1      /* q0 = d[0..3] in [-65535, +65535] (exact) */
    ee.vsubs.s32    q2, q2, q3      /* q2 = d[4..7] in [-65535, +65535] (exact) */
    ee.vadds.s32    q4, q0, q0      /* q4 = 2*d[0..3] in [-131070, +131070] (exact) */
    ee.vadds.s32    q5, q2, q2      /* q5 = 2*d[4..7] in [-131070, +131070] (exact) */
    ee.vcmp.lt.s32  q1, q0, q7      /* q1 = (d[0..3] < 0) ? 0xFFFFFFFF : 0 */
    ee.vcmp.lt.s32  q3, q2, q7      /* q3 = (d[4..7] < 0) ? 0xFFFFFFFF : 0 */
    ee.xorq         q4, q4, q1      /* q4 = zigzag u[0..3] in [0, 131070] */
    ee.xorq         q5, q5, q3      /* q5 = zigzag u[4..7] in [0, 131070] */
    ee.vst.128.ip   q4, a6, 16      /* store u[0..3] */
    ee.vst.128.ip   q5, a6, 16      /* store u[4..7] */
.Ldz_vec_done:
    slli    a8, a9, 3
    add     a3, a3, a8              /* a3 = current sample index i */

.Ldz_tail_prep:
    extui   a4, a4, 0, 3            /* a4 = rem = m & 7 */
    beqz    a4, .Ldz_ret
    slli    a10, a5, 1              /* a10 = 2 * lanes (byte stride) */
.Ldz_tail_loop:
    l16si   a8, a7, 0               /* a8 = (int32_t)x[i] */
    movi    a9, 0                   /* prev = 0 when i < lanes */
    bltu    a3, a5, .Ldz_tail_sub
    sub     a11, a7, a10
    l16si   a9, a11, 0              /* a9 = (int32_t)x[i - lanes] */
.Ldz_tail_sub:
    sub     a8, a8, a9              /* exact 32-bit delta */
    slli    a9, a8, 1               /* 2 * d */
    srai    a11, a8, 31             /* sign mask */
    xor     a9, a9, a11             /* zigzag u */
    s32i    a9, a6, 0
    addi    a7, a7, 2
    addi    a6, a6, 4
    addi    a3, a3, 1
    addi    a4, a4, -1
    bnez    a4, .Ldz_tail_loop
.Ldz_ret:
    ret
    .size ebm_pie_delta_zigzag_s3, .-ebm_pie_delta_zigzag_s3
#endif
