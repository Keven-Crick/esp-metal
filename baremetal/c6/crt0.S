/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Zero-ROM ESP32-C6 (RV32IMAC) startup entry.
 * Anchors: ESP32-C6 TRM Ch. HP CPU (ESP-RISC-V); ESP-IDF soc/esp32c6/include/soc/soc_caps.h
 * (SOC_CPU_HAS_CSR_PC=1) and riscv/include/riscv/rv_utils.h:
 *   CSR 0x7E0 (mpcer): bit 0 selects CPU cycle count
 *   CSR 0x7E1 (mpcmr): bit 0 COUNT_EN=1, bit 1 COUNT_SAT=0 (free-running wrap)
 *   CSR 0x7E2 (mpccr): 32-bit machine cycle counter
 * Interrupts are masked via mstatus.MIE (CSR 0x300 bit 3). irq.c sets the bit for its own one in the mie CSR. */
.section .entry,"ax",@progbits
.global _start
.type _start,@function
.balign 4
_start:
    csrci mstatus, 8
    csrwi 0x7e0, 1
    csrwi 0x7e1, 1
    fence.i
    la sp, _stack_top
    la a0, _zero_begin
    la a1, _zero_end
1:  bgeu a0, a1, 2f
    sw zero, 0(a0)
    addi a0, a0, 4
    j 1b
2:  call boot
3:  wfi
    j 3b
.size _start,.-_start
