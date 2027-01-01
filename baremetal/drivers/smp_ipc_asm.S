/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Xtensa Level-1 ASM ISR Vector Tables for PRO_CPU & APP_CPU (FROM_CPU_INTR_0/1 + PCNT),
 * plus S32C1I Hardware Atomic CAS and Intentional Non-Atomic RMW Negative Control.
 * Supports ESP32-S3 (LX7) and Classic ESP32 (LX6) under CALL0 ABI. */
#if (defined(S3) || defined(LX6)) && !defined(EBM_HOST)

#if defined(S3)
#define ASM_FROM_CPU0_REG   0x600c0030
#define ASM_FROM_CPU1_REG   0x600c0034
#define ASM_PCNT_CNT_REG    0x60017030
#define ASM_PCNT_INT_CLR    0x6001704c
#define ASM_PCNT_STAT_REG   0x60017050
#else /* LX6 */
#define ASM_FROM_CPU0_REG   0x3ff000dc
#define ASM_FROM_CPU1_REG   0x3ff000e0
#define ASM_PCNT_CNT_REG    0x3ff57060
#define ASM_PCNT_INT_CLR    0x3ff5708c
#define ASM_PCNT_STAT_REG   0x3ff57090
#endif

/* ==================== PRO_CPU 1024-Byte Aligned Vector Table ==================== */
    .text
    .balign 1024
    .begin no-transform
    .global ebm_smp_pro_vectors
ebm_smp_pro_vectors:
    /* Slots 0..5 (0x000..0x17F): Window overflow/underflow unused (CALL0) */
    .rept 6
    j ebm_smp_pro_vectors
    .space 61
    .endr
    /* Slot 6 (0x180): Level-2 interrupt (keep TIMG0 T0 ISR compatible) */
    j ebm_t0_isr
    .space 61
    /* Slots 7..11 (0x1C0..0x2FF): Levels 3..7 parked */
    .rept 5
    j ebm_smp_pro_vectors
    .space 61
    .endr
    /* Slot 12 (0x300): KernelExceptionVector (PS.UM == 0 -> Level-1 IRQ!) */
    j ebm_smp_pro_l1_isr
    .space 61
    /* Slot 13 (0x340): UserExceptionVector (PS.UM == 1 -> Level-1 IRQ!) */
    j ebm_smp_pro_l1_isr
    .space 61
    /* Slots 14..15 (0x380..0x3FF): Unused / DoubleException parked */
    .rept 2
    j ebm_smp_pro_vectors
    .space 61
    .endr
    .end no-transform

/* ==================== APP_CPU 1024-Byte Aligned Vector Table ==================== */
    .text
    .balign 1024
    .begin no-transform
    .global ebm_smp_app_vectors
ebm_smp_app_vectors:
    /* Slots 0..11 (0x000..0x2FF): Parked */
    .rept 12
    j ebm_smp_app_vectors
    .space 61
    .endr
    /* Slot 12 (0x300): KernelExceptionVector (Level-1 FROM_CPU_0 IRQ!) */
    j ebm_smp_app_l1_isr
    .space 61
    /* Slot 13 (0x340): UserExceptionVector (Level-1 FROM_CPU_0 IRQ!) */
    j ebm_smp_app_l1_isr
    .space 61
    /* Slots 14..15 (0x380..0x3FF): Parked */
    .rept 2
    j ebm_smp_app_vectors
    .space 61
    .endr
    .end no-transform

/* ==================== PRO_CPU Level-1 ASM ISR (Bit 9: FROM_CPU_1, Bit 12: PCNT) ==================== */
    .text
    .balign 4
    .begin no-transform
.Lpro_from1:      .long ASM_FROM_CPU1_REG
.Lpro_pong_cyc:   .long g_smp_pro_pong_cyc
.Lpro_pong_flag:  .long g_smp_pro_pong_flag
.Lpro_irq_cnt:    .long g_smp_pro_irq_count
.Lpro_pcnt_cnt:   .long ASM_PCNT_CNT_REG
.Lpro_pcnt_clr:   .long ASM_PCNT_INT_CLR
.Lpro_pcnt_stat:  .long ASM_PCNT_STAT_REG
.Lpro_pcnt_fires: .long g_pcnt_irq_fires
.Lpro_pcnt_csnap: .long g_pcnt_irq_cnt_snap
.Lpro_pcnt_ssnap: .long g_pcnt_irq_status_snap

    .global ebm_smp_pro_l1_isr
ebm_smp_pro_l1_isr:
    addi    a1, a1, -16
    s32i    a2, a1, 0
    s32i    a3, a1, 4
    s32i    a4, a1, 8
    s32i    a5, a1, 12

    /* Fail closed on non-Level1Interrupt exceptions (EXCCAUSE != 4). */
    rsr.exccause a2
    movi    a3, 4
    beq     a2, a3, .Lpro_ex_ok
.Lpro_trap:
    j       .Lpro_trap
.Lpro_ex_ok:

    rsr.interrupt a2
    rsr.intenable a3
    and     a2, a2, a3

    /* Check CPU interrupt 9 (FROM_CPU_INTR_1 from APP_CPU) */
    bbci    a2, 9, .Lpro_chk_pcnt
    rsr.ccount a3                   /* Capture exact arrival CCOUNT first! */
    l32r    a4, .Lpro_pong_cyc
    s32i    a3, a4, 0
    l32r    a4, .Lpro_from1         /* Clear FROM_CPU_INTR_1 = 0 + synchronous readback */
    movi    a5, 0
    s32i    a5, a4, 0
    memw
    l32i    a5, a4, 0               /* Force posted write flush before rfe */
    memw
    l32r    a4, .Lpro_irq_cnt
    l32i    a5, a4, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0
    l32r    a4, .Lpro_pong_flag
    movi    a5, 1
    s32i    a5, a4, 0
    memw

.Lpro_chk_pcnt:
    /* Check CPU interrupt 12 (PCNT Unit 0 hardware threshold IRQ) */
    bbci    a2, 12, .Lpro_exit
    l32r    a4, .Lpro_pcnt_cnt
    l32i    a3, a4, 0
    l32r    a5, .Lpro_pcnt_csnap
    s32i    a3, a5, 0
    l32r    a4, .Lpro_pcnt_stat
    l32i    a3, a4, 0
    l32r    a5, .Lpro_pcnt_ssnap
    s32i    a3, a5, 0
    l32r    a4, .Lpro_pcnt_clr
    movi    a3, 1
    s32i    a3, a4, 0
    memw
    addi    a4, a4, -12             /* PCNT_INT_RAW_REG = PCNT_INT_CLR_REG - 12 on both S3 & LX6 */
    l32i    a3, a4, 0               /* Force posted APB write flush before rfe */
    memw
    l32r    a4, .Lpro_pcnt_fires
    l32i    a3, a4, 0
    addi    a3, a3, 1
    s32i    a3, a4, 0
    memw

.Lpro_exit:
    l32i    a5, a1, 12
    l32i    a4, a1, 8
    l32i    a3, a1, 4
    l32i    a2, a1, 0
    addi    a1, a1, 16
    rfe
    .end no-transform

/* ==================== APP_CPU Level-1 ASM ISR (Bit 9: FROM_CPU_0 -> fires FROM_CPU_1) ==================== */
    .text
    .balign 4
    .begin no-transform
.Lapp_from0:      .long ASM_FROM_CPU0_REG
.Lapp_from1:      .long ASM_FROM_CPU1_REG
.Lapp_irq_cnt:    .long g_smp_app_irq_count

    .global ebm_smp_app_l1_isr
ebm_smp_app_l1_isr:
    addi    a1, a1, -16
    s32i    a2, a1, 0
    s32i    a3, a1, 4
    s32i    a4, a1, 8
    s32i    a5, a1, 12

    rsr.exccause a2
    movi    a3, 4
    beq     a2, a3, .Lapp_ex_ok
.Lapp_trap:
    j       .Lapp_trap
.Lapp_ex_ok:

    rsr.interrupt a2
    rsr.intenable a3
    and     a2, a2, a3
    bbci    a2, 9, .Lapp_exit

    /* Clear FROM_CPU_INTR_0 = 0 + synchronous readback, increment count, fire FROM_CPU_INTR_1 = 1! */
    l32r    a4, .Lapp_from0
    movi    a5, 0
    s32i    a5, a4, 0
    memw
    l32i    a5, a4, 0               /* Flush posted write before rfe */
    memw
    l32r    a4, .Lapp_irq_cnt
    l32i    a5, a4, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0
    memw
    l32r    a4, .Lapp_from1
    movi    a5, 1
    s32i    a5, a4, 0
    memw

.Lapp_exit:
    l32i    a5, a1, 12
    l32i    a4, a1, 8
    l32i    a3, a1, 4
    l32i    a2, a1, 0
    addi    a1, a1, 16
    rfe
    .end no-transform

/* ==================== Xtensa S32C1I Hardware Atomic CAS Increment Loop ==================== */
/* u32 ebm_s32c1i_inc_loop(volatile u32 *addr, u32 iters)
 *   a2 = addr (4-byte aligned internal SRAM counter)
 *   a3 = iters (e.g. 100000)
 *   returns total CAS contention retries in a2. */
    .text
    .balign 4
    .global ebm_s32c1i_inc_loop
    .type ebm_s32c1i_inc_loop,@function
ebm_s32c1i_inc_loop:
    movi    a6, 0                   /* retry count */
    beqz    a3, .Lcas_done
.Lcas_next:
.Lcas_try:
    l32i    a4, a2, 0               /* old = *addr */
    wsr     a4, scompare1           /* SCOMPARE1 = old */
    addi    a5, a4, 1               /* new = old + 1 */
    memw
    s32c1i  a5, a2, 0               /* atomic CAS: *addr = (old==*addr) ? new : *addr; a5 = old_mem */
    beq     a5, a4, .Lcas_ok
    addi    a6, a6, 1               /* contention retry */
    j       .Lcas_try
.Lcas_ok:
    addi    a3, a3, -1
    bnez    a3, .Lcas_next
.Lcas_done:
    mov     a2, a6
    ret
    .size ebm_s32c1i_inc_loop, .-ebm_s32c1i_inc_loop

/* ==================== Intentional Non-Atomic RMW Negative Control Loop ==================== */
/* void ebm_nonatomic_inc_loop(volatile u32 *addr, u32 iters)
 *   a2 = addr, a3 = iters
 * Uses a 16-nop load-to-store window (>75% of the loop period) so two concurrent cores
 * cannot settle into an accidental anti-phase interleaving on a shared-clock pipeline
 * (by the Pigeonhole Principle, both cores' [l32i..s32i] intervals overlap on every turn). */
    .text
    .balign 4
    .global ebm_nonatomic_inc_loop
    .type ebm_nonatomic_inc_loop,@function
ebm_nonatomic_inc_loop:
    beqz    a3, .Lna_done
.Lna_loop:
    l32i    a4, a2, 0
    .rept 16
    nop
    .endr
    addi    a4, a4, 1
    s32i    a4, a2, 0
    memw
    addi    a3, a3, -1
    bnez    a3, .Lna_loop
.Lna_done:
    ret
    .size ebm_nonatomic_inc_loop, .-ebm_nonatomic_inc_loop

#if defined(LX6)
/* ==================== Position-Independent Split-Bank Compute Kernel (Classic ESP32 LX6) ====================
 * SRAM0 and SRAM1 consist of 32 KiB banks, and each bank serves one access at a time. From one bank,
 * two cores reach 1.97x with this routine and 1.11x with the C version in smp_ipc.c. Copying this
 * position-independent leaf block (PC-relative literals inside [begin..end], zero stack accesses)
 * into SRAM0 gives each core a bank of its own: 1.9996x. New code can use EBM_SRAM0 instead
 * (core/split_bank.h), which works for C and needs no copy at run time. */
    .text
    .balign 4
    .begin no-transform
    .global ebm_smp_pic_begin
ebm_smp_pic_begin:
.Lpic_mult:  .long 0x9e3779b9
.Lpic_seed:  .long 0x51a70001
.Lpic_poly:  .long 0x82f63b78
    .global ebm_smp_pic_entry
    .type ebm_smp_pic_entry,@function
ebm_smp_pic_entry:
    l32r    a8, .Lpic_mult
    l32r    a9, .Lpic_seed
    l32r    a6, .Lpic_poly
    mull    a3, a2, a8
    xor     a3, a3, a9
    movi    a2, -1
    movi    a4, 0
    movi    a5, 256
    movi    a7, 32
.Lpic_outer:
    slli    a8, a3, 13
    xor     a3, a3, a8
    extui   a8, a3, 17, 15
    xor     a3, a3, a8
    slli    a8, a3, 5
    xor     a3, a3, a8
    srai    a8, a3, 16
    sub     a9, a8, a4
    mov     a4, a8
    slli    a8, a9, 1
    srai    a10, a9, 31
    xor     a8, a8, a10
    xor     a2, a2, a8
    loop    a7, .Lpic_crc_done
    extui   a8, a2, 0, 1
    neg     a8, a8
    srli    a2, a2, 1
    and     a8, a8, a6
    xor     a2, a2, a8
.Lpic_crc_done:
    addi    a5, a5, -1
    bnez    a5, .Lpic_outer
    movi    a8, -1
    xor     a2, a2, a8
    ret
    .balign 4
    .global ebm_smp_pic_end
ebm_smp_pic_end:
    .end no-transform
#endif

#endif
