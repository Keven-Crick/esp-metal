/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* ESP32-S3 Rice coder for whole groups of 32 samples (CALL0 ABI). PIE SIMD predicts and sums a group,
 * then one scalar loop writes its codes. Same bytes as usb/src/iq_codec_c99.c.
 * RICE_STOP 1 or 2 ends each group after prediction or after choosing k. Only the timing builds in apps/ set it. */
#if defined(S3)
    .text
    .align 4

/* int ebm_rice_groups_s3(const int16_t *x, uint32_t groups, uint32_t lanes, writer *w)
 *   x starts the frame and is 16-byte aligned; lanes is 1 or 2.
 *   w: 0 next word, 4 end, 8 word being filled, 12 its used bits (usb/src/iq_codec_rice.c).
 *   Returns 0 if the output is full, otherwise 1. */
    .global ebm_rice_groups_s3
    .type ebm_rice_groups_s3,@function
ebm_rice_groups_s3:
    addi    a1, a1, -160            /* 0: u[32], 128: saved registers */
    s32i    a0, a1, 128
    s32i    a12, a1, 132
    s32i    a13, a1, 136
    s32i    a14, a1, 140
    s32i    a15, a1, 144
    l32i    a7, a5, 0
    l32i    a8, a5, 4
    l32i    a9, a5, 8
    l32i    a10, a5, 12
    movi    a15, 1
    beqz    a3, .Ldone
    movi    a6, 16
    sub     a6, a6, a4
    sub     a6, a6, a4
    wur.sar_byte a6                 /* look back 2 * lanes bytes */
    ee.zero.q q6                    /* the samples before x[0] count as zero */
    ee.zero.q q7

.Lgroup:
    ee.zero.q q4                    /* sum of u */
    mov     a6, a1
    movi    a0, 4
    loop    a0, .Lpredicted
    ee.vld.128.ip   q0, a2, 16
    ee.src.q.qup    q1, q6, q0      /* q1 = predecessors, q6 = q0 for the next round */
    ee.vcmp.lt.s16  q2, q0, q7
    ee.vcmp.lt.s16  q3, q1, q7
    ee.vzip.16      q0, q2          /* widen, so that -32768 to 32767 stays exact */
    ee.vzip.16      q1, q3
    ee.vsubs.s32    q0, q0, q1
    ee.vsubs.s32    q2, q2, q3
    ee.vcmp.lt.s32  q1, q0, q7
    ee.vcmp.lt.s32  q3, q2, q7
    ee.vadds.s32    q0, q0, q0
    ee.vadds.s32    q2, q2, q2
    ee.xorq         q0, q0, q1      /* u = 2d, or -2d - 1 if d is negative */
    ee.xorq         q2, q2, q3
    ee.vadds.s32.st.incp q0, a6, q4, q4, q0
    ee.vadds.s32.st.incp q2, a6, q4, q4, q2
.Lpredicted:
#if RICE_STOP == 1
    j       .Lwritten
#endif

    ee.movi.32.a q4, a0, 0
    ee.movi.32.a q4, a11, 1
    ee.movi.32.a q4, a12, 2
    ee.movi.32.a q4, a13, 3
    add     a0, a0, a11
    add     a12, a12, a13
    add     a0, a0, a12
    nsau    a0, a0
    movi    a11, 26
    sub     a11, a11, a0            /* floor(log2(sum / 32)) */
    movi    a0, 0
    max     a11, a11, a0            /* k */
#if RICE_STOP == 2
    j       .Lwritten
#endif

    ssl     a10
    sll     a0, a11
    or      a9, a9, a0
    addi    a10, a10, 5
    bltui   a10, 32, 1f
    beq     a7, a8, .Lfull
    s32i    a9, a7, 0
    addi    a7, a7, 4
    addi    a10, a10, -32
    srl     a9, a11
1:  ssl     a11
    sll     a12, a15
    addi    a12, a12, -1            /* mask of the k low bits */
    addi    a13, a11, 1             /* width of a one and k bits */
    mov     a6, a1
    movi    a0, 32
    loop    a0, .Lwritten
    l32i    a14, a6, 0
    ssr     a11
    srl     a0, a14                 /* quotient, written as zeros */
    and     a14, a14, a12
    addx2   a14, a14, a15
    add     a10, a10, a0
    bgeui   a10, 32, .Lzeros
.Lvalue:
    ssl     a10
    sll     a0, a14
    or      a9, a9, a0
    add     a10, a10, a13
    bltui   a10, 32, .Lnext
    beq     a7, a8, .Lfull
    s32i    a9, a7, 0
    addi    a7, a7, 4
    addi    a10, a10, -32
    srl     a9, a14                 /* SAR is still 32 - the old position */
.Lnext:
    addi    a6, a6, 4
.Lwritten:
    addi    a3, a3, -1
    bnez    a3, .Lgroup

.Ldone:
    s32i    a7, a5, 0
    s32i    a9, a5, 8
    s32i    a10, a5, 12
    movi    a2, 1
.Lreturn:
    l32i    a0, a1, 128
    l32i    a12, a1, 132
    l32i    a13, a1, 136
    l32i    a14, a1, 140
    l32i    a15, a1, 144
    addi    a1, a1, 80              /* not +160 at once: the assembler would make that +256 and -96, and an */
    addi    a1, a1, 80              /* interrupt in between would overwrite the caller's frame */
    ret

.Lzeros:
    beq     a7, a8, .Lfull
    s32i    a9, a7, 0
    addi    a7, a7, 4
    movi    a9, 0
    addi    a10, a10, -32
    bgeui   a10, 32, .Lzeros
    j       .Lvalue
.Lfull:
    movi    a2, 0
    j       .Lreturn
    .size ebm_rice_groups_s3, .-ebm_rice_groups_s3
#endif
