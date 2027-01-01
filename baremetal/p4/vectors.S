/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. ESP32-P4 RV32IMAFC CLIC trap entry and hardware-vectored MTVT table.
 * Anchors: ESP32-P4 TRM Ch. Interrupt Matrix & CLIC; ESP-IDF components/riscv/vectors_clic.S
 * and components/soc/esp32p4/include/soc/clic_reg.h:
 *   - mtvec (MODE=3, 64-byte aligned) points to ebm_vectors (exceptions / non-vectored traps)
 *   - mtvt  (CSR 0x307, 64-byte aligned) points to ebm_mtvt_table (48 32-bit handler addresses)
 *   - Lines 0..15: internal CLIC traps -> fail-closed ebm_vectors
 *   - Line 17 (CLIC_EXT_INTR_NUM_OFFSET=16 + CPU intr 1): TIMG0 T0 hardware-vectored ISR */
.section .vectors,"ax",@progbits
.option push
.option norvc
.option norelax

.global ebm_vectors
.type ebm_vectors,@function
.balign 64
ebm_vectors:
    j ebm_vectors             /* synchronous exception / unexpected trap: fail closed */
.size ebm_vectors,.-ebm_vectors

.global ebm_mtvt_table
.type ebm_mtvt_table,@object
.balign 64
ebm_mtvt_table:
    .rept 17
    .word ebm_vectors         /* 0..15 internal CLIC lines + 16 (ext 0): fail closed */
    .endr
    .word ebm_t0_isr          /* 17 (CLIC_EXT_INTR_NUM_OFFSET + 1): TIMG0 T0 ISR */
    .rept 30
    .word ebm_vectors         /* 18..47 (ext 2..31): fail closed */
    .endr
.size ebm_mtvt_table,.-ebm_mtvt_table
.option pop
