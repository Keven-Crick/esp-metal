<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Full-Silicon Zero-SDK Toolkit Guide

Sections 8 to 11 show how to use the parts that need more than their header: two cores, vector instructions, radio filters and motion sensing. Sections 1 to 7 say in short what the demo programs do, and where to read on.

* **Your own program:** [what is ready to call](DEVELOPER_CAPABILITIES.md), on which chips, and what is missing
* **The programs here:** [all of them](../baremetal/README.md) with their chips and how they start, and [the files behind each part](../baremetal/PILLARS.md)
* **Evidence:** [results](BENCH_RESULTS.md) and the [level of each image](PROVENANCE.md). Never carry a level over to another chip, mode or build

All commands run from the root of this repo. Read [DISCLAIMER.md](../DISCLAIMER.md) before you connect anything.

## 1. Scientific Instruments & Zero-Programmed-Discard `40 MHz` EDMA (`APP=sci_instrument`, `APP=edma40_zero_discard`)

`edma40_zero_discard` records eight lanes at 40 MHz into the PSRAM of an ESP32-S3, and keeps the capture from its first byte on. Flash and PSRAM share a bus, so flash traffic at the start can break such a capture. There are two ways around that:

* **Keep the bus quiet.** The capture code runs from internal RAM, with the other core parked and interrupts masked, and begins when the bus and the cache are idle.
* **Begin in internal RAM.** One DMA chain fills up to 32 KiB there and goes on in PSRAM. That works even if the other core uses the flash, as long as it is done before the internal part is full.

[Results and limits](BENCH_RESULTS.md#zero-programmed-discard-40-mhz-x-8-xip--hybrid-sram-opi-psram-gdma-edma40_zero_discard-l3--l4): the signals came from the chip's own timers, so this says nothing about external pins, and the first sample is not aligned with a trigger. The older `sci_instrument` drops the first 8,192 samples instead. It also has a logic analyzer with run-length encoding at 10 and 20 MHz, a frequency counter, and an ADC scope at 50,000 samples per second.

## 2. Gaming, Graphics, Physical QSPI Display & Polyphonic Audio (`APP=gfx_bench`, `gfx_amoled18`, `audio_i2c`, `dac_audio`, `toolkit_stress`)

To build something of your own, start with the template `game_2d`, `gfx_display` or `synth_audio`.

* **Synthesizer:** four voices of sine, square, triangle or noise, each with its own envelope. S3, C3 and classic ESP32 compute the same samples, and play them through I2S or a single pin (S3, C3) or the 8-bit DAC on GPIO25 (classic ESP32). [Calls](../baremetal/audio/ebm_audio.h)
* **Drawing:** RGB565, with 128-bit SIMD on the S3 and the same pixels in plain C. [Calls](../baremetal/gfx/ebm_gfx.h)
* **A full picture in PSRAM:** draw strips of 16 rows in internal RAM and copy each of them once. Drawing into PSRAM directly is slower, because the cache has only 32 KiB.
* **Three speeds, never to be mixed up:** drawing in internal RAM, drawing into PSRAM, and sending to a display. [All three](BENCH_RESULTS.md#side-by-side-graphics--display-throughput-sram-pie-vs-opi-psram-double-buffers-vs-physical-co5300-4-wire-qspi)
* **Not shown:** nobody has looked at a picture or listened to a sound yet.

## 3. Interactive USB/UART MCP Hardware RPC & Static Web Console (`APP=mcp_rpc`, `host/mcp_server.py`, `web/`)

`mcp_rpc` is the program on the board behind two tools: the [MCP server](MCP.md) for AI agents and the [oscilloscope in the browser](BROWSER_SCOPE.md). It needs no PSRAM and refuses the pins of USB, flash, UART0 and start-up. [web/logic.html](../web/logic.html) opens recordings of eight lines, such as those of `edma40_zero_discard`, without a board.

**Its ADC readings are raw 12-bit codes, not volts.** In a program of your own, [ebm_adc_read_mv()](../baremetal/drivers/ebm_adc.h) gives millivolts. [Traps of the ADC](CAPTURE_TIMING.md#adc-traps-of-the-esp32-s3-and-esp32-c3)

## 4. Control, Robotics, Security, Industrial Buses & Stress (`APP=dsp_rmt`, `sec_bus`, `toolkit_stress`)

These programs test FFT, RMT, MCPWM, hardware crypto, CAN, SPI, UART and RTC memory, with signals that are looped back inside the chip. `toolkit_stress` runs three DMA channels and most of them at once. [Results](BENCH_RESULTS.md#simultaneous-3-channel-gdma-stress--other-verified-pillars)

[DEVELOPER_CAPABILITIES.md](DEVELOPER_CAPABILITIES.md) says which of them you can call, and which only run in a self-test. The random numbers passed a basic health check and are not certified for anything.

## 5. Accelerators: Lossless Codec, Two Cores, Pulse Counter and RSA (`APP=accel_suite`)

* **Lossless codec:** in a program of your own, take [capture_stream.h](../baremetal/drivers/capture_stream.h). Its encoder is [newer and faster](USB_THROUGHPUT.md#lossless-capture-on-the-esp32-s3).
* **RSA:** keep the precomputed `R^2` with the key. Computing it for a single operation can cost more than the hardware saves. On the classic ESP32, software is faster for the common public exponent 65537.
* **Two cores:** see [section 8](#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank).

[Results and limits](BENCH_RESULTS.md#accelerator-suite-accel_suite-l3-and-l4)

## 6. ESP32-C5 Bring-Up and SX1262 Receiver (`CHIP=c5`, `APP=sx1262_rx`)

`bringup` checks a XIAO ESP32-C5 without its radio. The [receivers for 2.4 and 5 GHz](C5_RADIO.md) have their own page, with their limits and where their driver comes from.

`sx1262_rx` tests the receive-only [driver](../baremetal/drivers/sx1262_rx.h) for the SX1262 of a Heltec WiFi LoRa 32 V4.3. That chip locks far outside its data sheet range, but has received no outside signal yet: read [what the radio measurements show](RF_EVIDENCE.md) before you rely on it. Pins and traps of both boards are in [boards/](../boards/).

## 7. Optional Standalone ELF / Hardware-Debug Workflow (Zero Dependencies)

Each build also leaves `.elf`, `.map`, `.nm`, `.size`, `.readelf`, `.asm` and `.json` beside the `.bin`. A debugger, or a tool such as [Hardwire](https://github.com/Keven-Crick/hardwire), can use them. Nothing here depends on one.

## 8. Two Cores at Full Speed on the Classic ESP32 (`EBM_SRAM0`, `APP=split_bank`)

The SRAM of the classic ESP32 is made of 32 KiB banks, and each bank serves one access at a time ([ESP32 manual](https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf) v5.9, section 3.3.5.3). Code in this project normally runs from SRAM1, where two busy cores keep waiting for each other. `EBM_SRAM0` puts a C function in SRAM0, which has banks of its own. To share a job between the cores, give the second one its own copy:

```c
#include "split_bank.h"

static u32 filter(u32 first, u32 last) { /* your code */ }                              /* SRAM1, core 0 */
EBM_SRAM0 static u32 filter_core1(u32 first, u32 last) { return filter(first, last); }  /* SRAM0, core 1 */
```

The boot ROM loads both, so nothing is copied at run time. [split_bank_main.c](../baremetal/apps/split_bank_main.c) is a complete example that also starts the second core. Build it with `make -C baremetal CHIP=esp32 APP=split_bank TARGET=ram`:

```text
one core                 21375 us
two cores, one bank      20999 us, same result
two cores, a bank each   10688 us, same result
```

**Results.** `APP=split_bank_bench` times ordinary C jobs in three ways. This is one ESP32-D0WD-V3 (revision 3.1) at 160 MHz, in one RAM run and two flash boots after a hard reset. All three gave the same cycle counts. The speedup over one core is in brackets:

| Job | One core | Two cores, one bank | Two cores, a bank each |
|---|---:|---:|---:|
| CRC-32C checksum, bit by bit | 75.0 ms | 72.1 ms (1.04x) | 37.5 ms (2.00x) |
| SHA-256 | 65.0 ms | 43.5 ms (1.50x) | 32.6 ms (2.00x) |
| 32-tap low-pass filter | 75.4 ms | 55.2 ms (1.37x) | 37.7 ms (2.00x) |
| Parser for decimal numbers | 45.6 ms | 36.3 ms (1.26x) | 23.0 ms (1.98x) |
| Frame copy, all in one 32 KiB block of data RAM | 33.0 ms | 26.3 ms (1.25x) | 26.3 ms (1.25x) |
| Frame copy, a data block for each core | 33.0 ms | 16.6 ms (1.99x) | 16.5 ms (2.00x) |

* **It helps when fetching code is the limit,** as in the first four jobs. The tightest loop gains the most: from one bank, the second core adds almost nothing to the checksum.
* **It does not help when data RAM is the limit.** Eight of the ten instructions in the copy loop access data RAM, which has the same 32 KiB banks. Give each core's data a block of its own instead, for example with `__attribute__((aligned(32768)))` on one array per core.
* **The bank counts, not whether it is SRAM0 or SRAM1.** Code without loops or data reaches 1.33x from one bank, 2.00x with the second core in SRAM0, and also 2.00x from two banks of SRAM1. The linker ignores bank borders inside SRAM1, so `EBM_SRAM0` is the dependable way.
* **The loss from a shared bank depends on the compiled code.** The assembly checksum in `drivers/smp_ipc_asm.S` does the same work as the first job and still reaches 1.97x from one bank. Its inner loop most likely runs from the CPU's own loop buffer, and the loop that GCC makes from C does not. With a bank for each core, that no longer matters.

**Limits**

* **One side only:** mark the copy for the second core, not both. Two cores that run marked code from the same 32 KiB of SRAM0 wait for each other again.
* **Room:** 96 KiB from `0x40080000`. The flash caches use the 64 KiB below, and `accel_suite` uses the memory right above. If the marked code does not fit, the build stops with ``region `SRAM0' overflowed by ... bytes``.
* **Flash images:** all code and initialized data must also fit below the mapped flash code. That is 20 KiB by default and 52 KiB with `XIP_OFF=0xe000`. If it does not fit, the build stops and names both sizes.
* **What moves:** the function, with a copy of every function it calls in the same file. Functions from other files and recursive ones stay outside SRAM0. The build lists them, but it cannot see calls through pointers that are stored in data.
* **What stays:** constants, variables and stacks are in data RAM. SRAM0 only allows access to whole 32-bit words.
* **Not measured:** 240 MHz, other boards and other chip revisions. On other chips the macro does nothing.

## 9. Vector DSP Kernels on the ESP32-S3 (`dsp/pie_kernels.h`, `APP=pie_dsp_bench`)

Four building blocks that use the 128-bit vector instructions of the S3: dot product, Q15 FIR filter, squared magnitude of complex samples, and Q15 window. Each has a plain C version with exactly the same results.

```c
#include "pie_kernels.h"

static i16 x[256 + 64 - 1], h[64], y[256];

ebm_pie_dsp_enable();                /* once on each core that uses them */
ebm_pie_fir_q15(x, h, y, 256u, 64u); /* 256 outputs, 64 taps */
```

All four are [3.6 to 60 times as fast](BENCH_RESULTS.md#vector-dsp-kernels-pie_dsp_bench-l3-and-l4) as the plain C versions. [pie_kernels.h](../baremetal/dsp/pie_kernels.h) says which alignment the fast path needs and what it reads.

**The filter works on eight results at once.** Each instruction multiplies one sample by eight taps and adds the products to eight sums. For that it needs a table of the taps. With up to 64 taps and at least 8 results, `ebm_pie_fir_q15()` makes it on the stack in each call, where it takes up to 1.5 KB. Otherwise it computes one result at a time, which takes longer. So make the table yourself if you have more taps or short blocks, or if both cores filter:

```c
static u8 table[EBM_PIE_FIR_TABLE(64)] __attribute__((aligned(16)));

ebm_pie_fir_prepare(table, h, 64u); /* once */
ebm_pie_fir_run(table, x, y, 256u); /* for each block */
```

**With both cores,** give each a table of its own, in another 64 KB block of memory. In the same block, the two wait for each other and take up to 1.7 times as long. With our linker script, variables begin at `0x3fca0000`, and both stacks are in the block from `0x3fcb0000`. So if all your variables fit into 64 KB, one table can be a variable, and the other one can be on the stack of the second core. [An example](../examples/bench_fir64_usb/esp_metal/main.c) does that.

## 10. Software Radio (`dsp/sdr_decim.h`, `APP=sdr_dsp_bench`)

A receiver delivers millions of I/Q samples per second, far more than fits through USB. This filter turns 8 or 16 million per second into 100,000 to 500,000. The middle 80% of the new band is usable: it is flat within 0.1 dB, and signals from outside are at least 55 dB weaker there. In your own program:

```c
#include "pie_kernels.h"
#include "sdr_decim.h"

static ebm_sdr_decim_t radio;
static u8 in[6400] __attribute__((aligned(16)));  /* 6,400 samples: 4 bits I and 4 bits Q each */
static i16 iq[2 * (6400 / 64 + EBM_SDR_BURST)];   /* 64 times fewer, and room for a burst */

ebm_pie_dsp_enable();                                               /* once */
ebm_sdr_decim_init(&radio, 16000000u, 250000u, EBM_SDR_PACK4, 0u);  /* once */
u32 n = ebm_pie_sdr_decim(&radio, in, 6400u, iq);                   /* n samples, I and Q in turn */
```

On the S3 this uses the vector instructions, on the other chips it is plain C with the same results. [sdr_decim.h](../baremetal/dsp/sdr_decim.h) lists the rates and formats.

**No receiver feeds it yet.** `sdr_dsp_bench` computes an FM station itself, at 100 MHz with a tone of 1,250 Hz. To receive something real, use [`live_sdr`](C5_RADIO.md#the-live-receiver) on an ESP32-C5. It works with the same script:

```bash
make -C baremetal CHIP=s3 APP=sdr_dsp_bench TARGET=ram
esptool --chip esp32s3 --port "$PORT" --no-stub --after no-reset load-ram baremetal/build/ebm_s3_sdr_dsp_bench_ram.bin
python3 -B host/sdr_bridge.py serve --port "$PORT"
```

The last command waits at `127.0.0.1:1234` for a program that speaks `rtl_tcp`. SDR++ and GQRX have not been tried yet, but [every sample arrived](BENCH_RESULTS.md#software-radio-with-a-computed-signal-sdr_dsp_bench-l3-and-l4) at a test client of our own.

To repeat those results, send the board a single ASCII `G` instead, save everything up to the line that begins with `DONE=`, about 10 MB, and run `python3 -B host/sdr_bridge.py report RUN.raw`.

## 11. Motion and Breathing (`dsp/rf_sense.h`, `APP=rf_sense`)

This program watches how one signal changes and reports twice per second: `QUIET`, `MOVING`, `IMPACT_SPIKE`, or `PRESENT_STILL` with a breathing rate. [rf_sense.h](../baremetal/dsp/rf_sense.h) says what each state means and what it does not. **It has only worked with [computed signals](BENCH_RESULTS.md#motion-and-breathing-with-computed-signals-rf_sense-l3-and-l4). Nobody has tried it in a real room yet, and it is not for medical or safety use.**

Connect a sensor whose output changes with the room, such as a radar module or an envelope detector. The pin must never see more than 3.3 V:

| Chip | Pin | Range |
|---|---|---|
| ESP32-S3 | GPIO1 | 0 to 3.1 V |
| ESP32-C3 | GPIO3 | 0 to 2.5 V |
| Classic ESP32 | GPIO34 | 0.15 to 2.45 V |

```bash
make -C baremetal CHIP=s3 APP=rf_sense TARGET=ram
esptool --chip esp32s3 --port "$PORT" --no-stub --after no-reset load-ram baremetal/build/ebm_s3_rf_sense_ram.bin
stty -F "$PORT" min 1
```

The last line is only for Linux. Without it, Chrome loses the port at once, because of a setting that esptool leaves behind.

Then open [web/sense.html](../web/sense.html) in Chrome, press **Connect board** and **Start**. Keep the room still for the first 3 seconds, because that is when it learns the noise. A breathing rate needs 38 seconds without motion. Without the page, `G` starts it and any other byte stops it, and each report is one line that begins with `SENSE1`. On the ESP32-C5 the program only checks itself.

In your own program, feed it one number at a time:

```c
#include "rf_sense.h"

static rf_sense_t room;

rf_sense_init(&room, RF_SENSE_SCALAR, 1u, 100u);    /* one number, 100 times per second */

if (rf_sense_push_scalar(&room, 8 * reading, 0u))   /* 1 when there is a new report */
    use(room.report.state, room.report.breath_bpm_x10);
```

It also takes I/Q samples and Wi-Fi channel estimates. [examples/csi_streamer](../examples/csi_streamer/) gets those through ESP-IDF and Espressif's closed Wi-Fi library. It has been built for five chips, but has not run on a board yet.
