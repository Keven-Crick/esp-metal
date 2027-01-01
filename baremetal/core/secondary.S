/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* CPU1 reset handoff. No dependency on the incoming stack or window ABI. */
    .text
    .literal_position
    .align 4
    .global secondary_entry
    .type secondary_entry,@function
secondary_entry:
    movi    a2, 15
    wsr     a2, ps              /* INTLEVEL=15, EXCM=WOE=0 */
    movi    a3, 0
    wsr     a3, intenable
    rsync
    movi    a1, _stack1_top
    memw
    call0   secondary_main
1:  j       1b
    .size secondary_entry, .-secondary_entry
