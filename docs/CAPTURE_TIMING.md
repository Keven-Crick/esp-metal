# Capture timing and loss accounting

The traps of the ADC, and how the C99 library in [capture/](../capture/include/ebm_capture.h) sets the timing of peripherals in a program of yours with ESP-IDF or Arduino. Without an SDK, take [ebm_adc.h](../baremetal/drivers/ebm_adc.h): it already avoids these traps.

## ADC traps of the ESP32-S3 and ESP32-C3

Measured on real boards:

* **The converter needs the start value that the factory stored in the eFuses.** Without it, 0 V reads about 1,960 on the S3, 1,680 on the C3 and 1,990 on the C5, and the readings reach 4,095 too early. All programs here set it, those for S3 and C3 in [adc.c](../baremetal/core/adc.c).
* **Fewer than 30 timer ticks per sample can give wrong samples,** and ESP-IDF does not allow them. An S3 was still right at 27, but at 26 and 25 it delivered every conversion twice. A C3 took only every second sample at 25. [No error bit tells](BENCH_RESULTS.md#what-happens-above-83333-samples-per-second).
* **The first sample** is taken half a period after the timer starts.
* **On the S3, connect only the pin.** ESP-IDF's boot loader connects the ADC to voltages inside the chip for a moment at every start, to make random numbers. A USB reset at that moment leaves the connection in place, and every later program reads wrong values: about 1,320 on an open pin, which otherwise reads between 0 and 220. Writing 0 to register 7 of the analog block 0x69 takes it away. `adc.c` does that, too.
* **On the C3, clear the sample counter before each capture.** The ADC counts samples to know when a DMA buffer is full. At 30 ticks it takes one more after a capture has ended, and no reset clears that count. The next capture then closes its first buffer one sample too early. Only an EOF number equal to the count clears it, so write every number from 0 up once, as ESP-IDF does.

## What the library programs

The settings for the classic ESP32 were measured on an ESP32-D0WD-V3. Those for the S3, for parallel input and for DMA are checked against the manuals and on a PC, but have not run on a board.

### Classic ESP32 (`ebm_lx6_program`)

Stop the receiver first.

| Register | Setting |
|---|---|
| SYSCON + 0x18 | 0x02080808: waits of 2, 8, 8 and 8 for sample, start, standby and reset |
| SYSCON + 0x10 | Bit 6 on, and 2 in bits 14:7 |
| I2S0 + 0xac | 160 MHz / (2 + 1/2) = 64 MHz |
| I2S0 + 0xb0 | RX width 16, and 13 in the RX BCK bits 11:6 |

DMA words then come at a quarter of BCK, as measured: 64 MHz / 13 / 4 = 1.2308 MHz. They are not independent conversions. `ebm_lx6_solve` takes the smallest divider from 13 to 63 whose rate is not above the one you ask for, and refuses faster ones. That prevents stale conversions, not aliasing: filter the input below half the real rate, and check settling and noise with your source. [bench_esp32_lx6](../examples/bench_esp32_lx6/) also tries dividers below 13.

### ADC1 of the S3 (`ebm_s3_adc`)

It needs a 5 MHz controller clock, ADC1 switched on, the pads set and the DMA ready. The timer runs at 2.5 MHz. With T ticks from 30 to 4,095, all channels together get 2,500,000 / T samples per second: 50,000 at T = 50, or 25,000 for each of two channels. The function returns the real rate, which is at most the one you asked for.

| Register from 0x60040000 | Setting |
|---|---|
| + 4 | Selects the timer (bit 11), T in 23:12, no limit of measurements. Bit 24 starts it, as the last write |
| + 0 | SAR1, pattern pointer reset, pattern length minus one in 18:15 |
| + 0x18 and up | Four entries of six bits each, at shifts 18, 12, 6 and 0: the channel in the upper four bits, the attenuation in the lower two |
| + 0x6c | EOF count in samples, in whole scans. Bit 31 enables the transfer |

### Parallel input (`ebm_s3_camera`, `ebm_parallel_plan`)

On the S3, LCD_CAM + 4 selects 160 MHz with source 3, the divisor in 16:9 and the update bit 4. Divisors 8 and 4 give an XCLK of 20 and 40 MHz. Lead a matching pixel clock back to PCLK: its edge samples the bus, not XCLK. At + 8, bit 24 selects two bytes per edge, and the low 16 bits hold the frame bytes minus one. Set sync, polarity, pins and GDMA before you start the camera.

An 8-bit bus at 20 MHz writes 20 MB/s, and a 16-bit one at 40 MHz 80 MB/s. Tell the planner how many bytes per second SRAM and PSRAM can take beside your other traffic, or 0 if you have none. PSRAM needs buffers aligned to 64 bytes. The planner also covers PARLIO, with 8 or 16 bits on C6 and P4 and 8 bits on C5 and H2, but programs none of its registers.

## From acquisition to close

You set up the peripheral and its DMA, with ownership checks and write-back of completed descriptors. Keep the descriptors in coherent internal memory and make each register write ordered and exclusive. If one fails, stop and reset the peripheral. The chain has equal blocks of up to 4,092 bytes and wraps to its first descriptor. CPU atomics don't flush PSRAM, so the cache is your job.

1. **One producer** calls `ebm_acquire` once per completed DMA block, with its real sample count. The 64-bit number advances before the queue is checked, so a full queue drops the block but not its number.
2. **One consumer** calls `ebm_peek`, sends the number and the samples straight from the buffer, and then `ebm_release` with what really happened. A failed send counts as a drop. Only after that may it call `ebm_dma_rearm`. Make the hardware ring large enough for the longest wait, and stop if it runs out of descriptors rather than overwrite unread buffers.
3. **Stop the hardware,** account for what is still pending, and call `ebm_finalize` once with any hardware errors. No queue can notice an overrun that the peripheral does not report.
4. **Drain, then call `ebm_ring_close`** on the consumer. Its budget counts attempts, not milliseconds. False means no receipt, and true only that the totals are there, so check `finalized_ok` as well. Send the fields one by one, not the struct with its padding. The receiver has to check numbers and totals, too: sent is not delivered.
