/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* CPU1 reset entry for persistent dual-core worker loops (Xtensa CALL0 ABI). */
#if defined(S3) || defined(LX6)
    .text
    .literal_position
    .align 4
    .global ebm_cpu1_rt_entry
    .type ebm_cpu1_rt_entry,@function
ebm_cpu1_rt_entry:
    movi    a2, 15
    wsr     a2, ps              /* INTLEVEL=15, EXCM=WOE=0 */
    movi    a3, 0
    wsr     a3, intenable
    rsync
    movi    a1, _stack1_top
    memw
    call0   ebm_cpu1_rt_trampoline
1:  waiti   15
    j       1b
    .size ebm_cpu1_rt_entry, .-ebm_cpu1_rt_entry
#endif
