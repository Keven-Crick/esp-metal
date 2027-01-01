/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#if defined(C3) || defined(C5)
/* RISC-V (ESP32-C3, ESP32-C5) ROM entry. No ROM entry points or runtime initializers. */
.section .entry,"ax",@progbits
.global _start
.type _start,@function
.balign 4
_start:
    csrci mstatus,8
    fence.i
    la sp,_stack_top
    la a0,_zero_begin
    la a1,_zero_end
1:  bgeu a0,a1,2f
    sw zero,0(a0)
    addi a0,a0,4
    j 1b
2:  call boot
3:  wfi
    j 3b
.size _start,.-_start
#else
/* No calls into ROM. CALL0 flat stack, no windows, no interrupts. */
.section .entry,"ax",@progbits
.balign 4
.Lstack: .word _stack_top
.Lbegin: .word _zero_begin
.Lend:   .word _zero_end
.global _start
.type _start,@function
_start:
    movi a2, 15
    wsr.ps a2
    rsync
    l32r a1, .Lstack
    l32r a3, .Lbegin
    l32r a4, .Lend
    movi a2, 0
1:  bgeu a3, a4, 2f
    s32i a2, a3, 0
    addi a3, a3, 4
    j 1b
2:  memw
    call0 boot
3:  waiti 15
    j 3b
.size _start,.-_start
#endif
