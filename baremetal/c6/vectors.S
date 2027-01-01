/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. ESP32-C6 RV32IMAC 256-byte aligned vectored trap table for mtvec (MODE=1).
 * Anchors: ESP32-C6 TRM Ch. Interrupt Matrix & PLIC; ESP-IDF esp_system/ld/esp32c6/memory.ld.in
 * (ALIGN_VECTOR_TABLE = 0x100). Entry 0 traps fail-closed; entry 1 dispatches TIMG0 T0 ISR. */
.section .vectors,"ax",@progbits
.global ebm_vectors
.balign 256
.option push
.option norvc
.option norelax
ebm_vectors:
    j ebm_vectors             /* synchronous exception / trap: fail closed */
    j ebm_t0_isr              /* CPU machine external interrupt 1 (TIMG0 T0 via INTMTX + PLIC_MX) */
    .rept 30
    j ebm_vectors
    .endr
.option pop
