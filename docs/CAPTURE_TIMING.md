# Capture timing and loss accounting

## ESP32-D0WD-V3 (LX6): timing model and measured proxy

DMA words are not independent conversions. See the [measured run lengths](BENCH_RESULTS.md) for stock and retimed settings. Equal adjacent codes alone do not prove repetition.

With the receiver stopped, set SYSCON + 0x18 to 0x02080808. From high byte to low these are sample, start, standby and reset: 2/8/8/8. At +0x10 enable bit 6 and put 2 in bits 14:7. This shortens the conversion sequence; the sum of the waits is not a complete conversion-time model.

I2S0 + 0xac selects 160 MHz divided by N + B/A = 2 + 1/2, giving 64 MHz. At +0xb0 set RX width to 16 and RX BCK bits 11:6 to 13. In this ADC receive mode the measured word cadence is BCK/4, not ordinary stereo audio framing. The nominal 64 MHz / 13 / 4 = 1.2308 MHz is a timing estimate, not an independent sample rate. The bench example separately explores dividers below 13.

`ebm_lx6_solve` chooses the smallest divider from 13 through 63 whose integer Hz fits the request. Rates are truncated, not exact oscillator guarantees. It rejects faster requests and the programmer rejects altered waits. Slower derived plans: SDK model (see separate bench firmware results). This policy addresses stale conversions, not signal aliasing. Low-pass the input below half the actual sample rate and check settling and noise at the chosen source impedance.

## S3 ADC1: SDK model (see separate bench firmware results)

Supply a 5 MHz digital controller clock, powered ADC1 with known transfer characteristics, configured pads and a ready GDMA receiver. The timer advances at half that clock. For target T in 30..4095, aggregate Hz = floor(2,500,000 / T). For example T=50 yields 50 kS/s; two alternating channels each get 25 kS/s. A request sets an integer upper bound; inspect the returned rate.

**Measured on an ESP32-S3 and an ESP32-C3:** the first sample is taken half a period after the timer starts. ESP-IDF allows T = 30 and longer. An S3 was still right at T = 27, but at 26 and 25 it delivered every conversion twice. A C3 took only every second sample at 25. [No error bit tells](BENCH_RESULTS.md#what-happens-above-83333-samples-per-second).

**On the S3, connect only the pin.** ESP-IDF's boot loader connects the ADC to voltages inside the chip for a moment at every start, to make random numbers. A USB reset at that moment leaves the connection in place, and every later program reads wrong values: about 1,320 on an open pin, which otherwise reads between 0 and 220. Writing 0 to register 7 of the analog block 0x69 takes it away. [adc.c](../baremetal/core/adc.c) does that.

**On the C3, clear the sample counter before each capture.** The ADC counts samples to know when a DMA buffer is full. At T = 30 it takes one more after a capture has ended, and no reset clears that count. The next capture then closes its first buffer one sample too early. Only an EOF number equal to the count clears it, so write every number from 0 up once. ESP-IDF does the same on this chip.

At APB SAR base 0x60040000, +4 selects the timer (bit 11), sets T in 23:12 and removes the measurement limit. With timer disabled, +0 selects SAR1, resets the pattern pointer and sets length minus one in 18:15. Starting at +0x18 pack four six-bit entries per register, shifts 18,12,6,0. Channels 0..9 occupy the high four bits, attenuation the low two. DMA +0x6c takes EOF count in samples and transfer enable in bit 31. Timer enable is the last write. Use whole scans per EOF.

## Parallel input: SDK model (see separate bench firmware results)

On S3, LCD_CAM +4 selects 160 MHz with source 3, integer divisor in 16:9 and update bit 4. Divisors 8 and 4 give 20 and 40 MHz XCLK. Route a corresponding pixel clock back to PCLK: the input edge, not XCLK alone, samples the bus. At +8 bit 24 selects two bytes per edge and low 16 bits hold frame bytes minus one. Configure sync, polarity, pins and GDMA before asserting camera start. Above 40 MHz an integer clock plan is not evidence of reliable input timing.

An 8-bit logic analyzer at 20 MHz writes 20 MB/s. A 16-bit external ADC at 40 MHz writes 80 MB/s before any CPU reads. For a 1090 MHz envelope detector, filter and detect RF externally, then digitize the envelope with an external ADC or comparator. The parallel pins cannot directly sample that carrier.

C6 and P4 PARLIO plans allow 8 or 16 bits; C5 and H2 use 8. Supply a supported parent clock and map the exact integer ratio to the target clock peripheral. This planner does not program PARLIO pins or channel registers. Set separate sustainable SRAM and PSRAM budgets in bytes/s under actual competing traffic. Zero means unavailable. Only request PSRAM with a DMA-accessible path and aligned buffers; use 64-byte alignment for the external plan. A fast SRAM measurement says nothing about PSRAM or USB throughput.

## From acquisition to close

Use ordered, exclusive masked MMIO updates. These routines retime configured peripherals, not reset-state board startup. On a failed write stop and reset the peripheral before reuse. For LX6 supply the SAR pattern and I2S ADC route, FIFO and RX DMA setup. For GDMA enable ownership checks and completion writeback. Place three-word descriptors in coherent internal memory. Supply actual mapped 32-bit bus addresses and enough nonoverlapping storage. The chain uses aligned equal blocks up to 4092 bytes and wraps to its first descriptor. Apply required target cache maintenance and device barriers separately; CPU atomics cannot flush PSRAM.

1. Initialize a power-of-two software queue. One producer calls `ebm_acquire` once per completed DMA block, with its actual sample count. One transport frame means one block, not necessarily a whole camera image. Validate expected lengths at the source. The zero-based 64-bit ID advances before testing capacity. A full queue drops the block, not its ID. Recycle rejected CPU-owned blocks only when safe.
2. One consumer calls `ebm_peek`, sends the ID and payload directly from the buffer, then calls `ebm_release` with the actual send outcome. Only after the last reader finishes may it call `ebm_dma_rearm`. A failed send counts as a drop. Size the hardware ring for peak service latency; stop on descriptor starvation rather than overwriting unread buffers.
3. Stop hardware, account for pending completions, then call `ebm_finalize` once with any latched hardware errors. Report upstream loss even when the missing sample count is unknown. No software queue can infer an unreported peripheral overrun.
4. Drain and call `ebm_ring_close` on the consumer. Its poll budget counts attempts, not milliseconds. A release/acquire handshake publishes producer totals without racing 64-bit reads on 32-bit CPUs. False means no receipt, including timeout. True means totals are available; only `finalized_ok` means no reported loss. Check both. Transmit fields individually, not native struct padding. The receiver must check IDs and totals too: a local send completion is not proof of remote delivery.

## Cross-build scope

CMake built static libraries for ESP32 and ESP32-S3 with `-mlongcalls` and for ESP32-C3 with `-march=rv32imc_zicsr_zifencei -mabi=ilp32`. The C3 `gdma_ring.c` object used acquire/release fences and had only `memset` undefined, with no atomic runtime helpers. This checks code generation without the A extension, not firmware linkage, DMA coherence or ring operation on a board.
