# TG0/T0 periodic interrupt

Compile `vectors.S` via the
compiler driver with the same chip define as irq.c. Place `KEEP(*(.vectors))`
at 1024 alignment in IRAM, then `.text*` close enough for a direct jump
(Xtensa ±128 KiB); keep constants and BSS/small BSS in accessible internal
memory. Check the map/disassembly for `ebm_vectors` at that boundary and
`j ebm_t0_isr` at +4 (C3) or +0x180 (LX6/S3). C3 uses GCC's machine interrupt
attribute for save/restore and mret. Xtensa uses level 2, saves only the three
registers it touches on the active internal stack and returns with rfi 2.
Unexpected vectors park; no debug, exception recovery or windowed ABI support.

CPU0 exclusively owns the selected interrupt line, vector base, CPU interrupt
enables and timer. Assumes privileged startup, no other live sources routed to
that line, watchdog handled by caller, stable APB 80 MHz and cycles() running
at CPU_MHZ. C3 matrix line 1 level/priority 2, threshold 1; Xtensa line 19
level/priority 2. irq_start(period_us) resets the count and globally enables
interrupts; choose a nonzero period comfortably longer than worst ISR latency
(e.g. 1000 us). irq_stop() after start disables interrupts, clears the source,
retains count and does not restore previous routing or vectors. No nesting.

irq_test() runs two 32.5 ms gates, resetting timer and software count each time.
The measured interval brackets the enable write and CPU mask; both gates must
end in [32.5,32.75) ms. At 1 ms per alarm this gives exactly 32 expected ticks
(0x20), with margin for instruction, bus and ISR latency. Positive: count 32,
RAW clear. Negative: same timer and peripheral enable, global CPU mask held,
count zero, RAW set. Both require RAW initially clear. Pending is sampled before
cleanup. The alarm disarms on match: without ISR rearm the masked gate proves
one pending event, not 32 queued events. Printing is outside measured intervals.
Returns 1 only if both pass; leaves interrupts disabled and timer stopped.

Register references (Espressif public CMSIS-SVD repository at
https://github.com/espressif/svd , device versions esp32.svd 16, esp32s3.svd 21,
esp32c3.svd 18, and [register anchors](../docs/TRM_ZERO_SDK_ANCHORS.md)):

- TIMG0 T0CONFIG, T0ALARMLO/HI, T0LOADLO/HI, T0LOAD (S3 indexed T%s),
  INT_{ENA,RAW,CLR}_TIMERS bit 0 and C3 REGCLK.TIMER_CLK_IS_ACTIVE.
- SYSTEM PERIP_CLK_EN0/PERIP_RST_EN0 bit 13, INTERRUPT_CORE0 TG_T0_INT_MAP
  and C3 CPU_INT_ENABLE/TYPE/PRI_1/THRESH. Classic DPORT PERIP_CLK_EN,
  PERIP_RST_EN and PRO_TG_T0_LEVEL_INT_MAP; T0CONFIG.LEVEL_INT_EN.
- Espressif ESP32 TRM v5.9, §8.3 tables 8.3-1/2 (line 19), ch. 10 TIMG.
  Public manuals for integration: https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf ,
  https://www.espressif.com/sites/default/files/documentation/esp32-s3_technical_reference_manual_en.pdf ,
  https://www.espressif.com/sites/default/files/documentation/esp32-c3_technical_reference_manual_en.pdf .
