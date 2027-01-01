/* SPDX-License-Identifier: Apache-2.0 */
/* Keven Crick. Zero-ROM ESP32-P4 (RV32IMAFC) startup entry.
 * Anchors: ESP32-P4 TRM Ch. HP CPU (ESP-RISC-V); ESP-IDF components/soc/esp32p4/include/soc/soc_caps.h
 * (SOC_CPU_HAS_FPU=1, !SOC_CPU_HAS_CSR_PC -> standard RISC-V mcycle/cycle CSR) and
 * components/riscv/include/riscv/rv_utils.h:
 *   - Mask machine interrupts via mstatus.MIE (CSR 0x300 bit 3)
 *   - Enable FPU (mstatus.FS bit 13 = 0x2000) for RV32IMAFC
 *   - Zero .bss and branch to boot() */
.section .entry,"ax",@progbits
.global _start
.type _start,@function
.balign 4
_start:
    csrci mstatus, 8
    li t0, 0x2000
    csrs mstatus, t0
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
