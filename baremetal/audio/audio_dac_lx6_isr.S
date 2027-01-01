/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Classic ESP32 (LX6) TG0/T0 level-2 sample-rate ISR driving DAC1 (GPIO25) from lock-free SPSC ring,
 * with optional live hardware readback capture from RTC_IO_PAD_DAC1_REG[26:19].
 * Leaves core/vectors.S untouched; installed into VECBASE when DAC playback starts. */
#if defined(LX6)
    .text
    .balign 1024
    .begin no-transform
    .global ebm_dac_vectors
ebm_dac_vectors:
    /* Window slots unused (CALL0). Park unexpected exceptions safely. */
    .rept 6
    j ebm_dac_vectors
    .space 61
    .endr
    j ebm_dac_t0_isr            /* VECBASE + 0x180: level-2 external interrupt 19 */
    .space 61
    .rept 9
    j ebm_dac_vectors
    .space 61
    .endr
    .end no-transform

    .text
    .balign 4
    .begin no-transform
.Ldac_timg:
    .long 0x3ff5f000            /* TIMG0 base */
.Ldac_pad1:
    .long 0x3ff48484            /* RTC_IO_PAD_DAC1_REG (GPIO25) */
.Ldac_ring_ptr:
    .long ebm_dac_active_ring
.Ldac_en_mask:
    .long 0x00060400            /* XPD_DAC | MUX_SEL | DAC_XPD_FORCE */
.Ldac_samples:
    .long ebm_dac_isr_count
.Ldac_trace_buf:
    .long ebm_dac_trace_buf
.Ldac_trace_len:
    .long ebm_dac_trace_len
.Ldac_trace_cap:
    .long ebm_dac_trace_cap

    .global ebm_dac_t0_isr
ebm_dac_t0_isr:
    /* Save caller/temp registers a2..a7 without touching SAR or loop registers. */
    addi    a1, a1, -32
    s32i    a2, a1, 0
    s32i    a3, a1, 4
    s32i    a4, a1, 8
    s32i    a5, a1, 12
    s32i    a6, a1, 16
    s32i    a7, a1, 20

    /* Clear TIMG0 T0 interrupt and re-arm T0_ALARM_EN (bit 10). */
    l32r    a2, .Ldac_timg
    movi    a3, 1
    s32i    a3, a2, 0xa4
    memw
    l32i    a3, a2, 0
    movi    a4, 1024
    or      a3, a3, a4
    s32i    a3, a2, 0
    memw

    /* Load ring pointer: ebm_spsc_u8_t {head@0, tail@4, mask@8, buf@12, underruns@16, consumed@20}. */
    l32r    a2, .Ldac_ring_ptr
    l32i    a2, a2, 0
    beqz    a2, .Ldac_exit

    l32i    a3, a2, 0           /* head */
    l32i    a4, a2, 4           /* tail */
    bne     a3, a4, .Ldac_have_sample

    /* Ring empty: increment underruns@16. */
    l32i    a5, a2, 16
    addi    a5, a5, 1
    s32i    a5, a2, 16
    j       .Ldac_exit

.Ldac_have_sample:
    l32i    a5, a2, 8           /* mask */
    and     a5, a4, a5          /* tail & mask */
    l32i    a6, a2, 12          /* buf */
    add     a6, a6, a5
    l8ui    a7, a6, 0           /* u8 sample */
    memw
    addi    a4, a4, 1
    s32i    a4, a2, 4           /* tail++ */
    l32i    a5, a2, 20          /* consumed++ */
    addi    a5, a5, 1
    s32i    a5, a2, 20

    /* Write DAC1 bits [26:19] preserving XPD_DAC|MUX_SEL|DAC_XPD_FORCE. */
    slli    a7, a7, 19
    l32r    a5, .Ldac_en_mask
    or      a7, a7, a5
    l32r    a6, .Ldac_pad1
    s32i    a7, a6, 0
    memw

    /* Live silicon readback of RTC_IO_PAD_DAC1_REG[26:19] into optional trace buffer. */
    l32i    a7, a6, 0
    extui   a7, a7, 19, 8
    l32r    a2, .Ldac_trace_len
    l32i    a3, a2, 0
    l32r    a4, .Ldac_trace_cap
    l32i    a4, a4, 0
    bgeu    a3, a4, .Ldac_inc_cnt
    l32r    a5, .Ldac_trace_buf
    l32i    a5, a5, 0
    beqz    a5, .Ldac_inc_cnt
    add     a5, a5, a3
    s8i     a7, a5, 0
    addi    a3, a3, 1
    s32i    a3, a2, 0

.Ldac_inc_cnt:
    /* Increment global ISR sample counter. */
    l32r    a5, .Ldac_samples
    l32i    a6, a5, 0
    addi    a6, a6, 1
    s32i    a6, a5, 0

.Ldac_exit:
    l32i    a7, a1, 20
    l32i    a6, a1, 16
    l32i    a5, a1, 12
    l32i    a4, a1, 8
    l32i    a3, a1, 4
    l32i    a2, a1, 0
    addi    a1, a1, 32
    rfi     2
    .end no-transform
#endif
