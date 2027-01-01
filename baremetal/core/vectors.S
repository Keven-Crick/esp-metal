/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Link KEEP(*(.vectors)) on a 1024-byte boundary, near .text. */
    .section .vectors,"ax",@progbits
    .global ebm_vectors
#ifdef C3
    .option push
    .option norvc
    .option norelax
ebm_vectors:
    j ebm_vectors             /* synchronous trap: fail closed */
    j ebm_t0_isr              /* CPU interrupt 1 */
    .rept 30
    j ebm_vectors
    .endr
    .option pop
#else
    .begin no-transform
ebm_vectors:
    /* Window slots unused (call0). Park unexpected exceptions. */
    .rept 6
    j ebm_vectors
    .space 61
    .endr
    j ebm_t0_isr              /* VECBASE + 0x180: level 2 */
    .space 61
    .rept 9
    j ebm_vectors
    .space 61
    .endr
    .end no-transform

    .text
    .balign 4
    .begin no-transform
.Ltimer:
#ifdef LX6
    .long 0x3ff5f000
#else
    .long 0x6001f000
#endif
.Lticks:
    .long ebm_irq_ticks
    .global ebm_t0_isr
ebm_t0_isr:
    /* No calls or changes to SAR/loop registers; keep EPC2/EPS2 intact. */
    addi a1, a1, -16
    s32i a2, a1, 0
    s32i a3, a1, 4
    s32i a4, a1, 8
    l32r a2, .Ltimer
    movi a3, 1
#ifdef LX6
    s32i a3, a2, 0xa4
#else
    s32i a3, a2, 0x7c
#endif
    memw
    l32i a3, a2, 0
    movi a4, 1024             /* T0_ALARM_EN */
    or a3, a3, a4
    s32i a3, a2, 0
    memw
    l32r a2, .Lticks
    l32i a3, a2, 0
    addi a3, a3, 1
    s32i a3, a2, 0
    l32i a4, a1, 8
    l32i a3, a1, 4
    l32i a2, a1, 0
    addi a1, a1, 16
    rfi 2
    .end no-transform
#endif
