<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Full-Silicon Zero-SDK Toolkit Guide

Keven Crick. Every pillar below builds from one unified freestanding C99 and assembly source tree under [`baremetal/`](../baremetal/README.md) with `-std=c99 -nostdlib -nostdinc -ffreestanding -Wall -Wextra -Werror`, empty `nm -u`, zero `-lgcc`, and zero linked ROM API calls (`-O2` for compute/DMA pillars; `-Os` for `mcp_rpc`). Every app except `otg_stream`, which runs only from RAM, supports both `TARGET=ram` (non-destructive `--no-stub load-ram`) and `TARGET=flash` (starts on its own after a reset, from `0x0`, `0x1000` or `0x2000` depending on the chip).

Verification levels follow the strict per-hash scale in [BENCH_RESULTS.md](BENCH_RESULTS.md) and [PROVENANCE.md](PROVENANCE.md): **L2** built and host-checked only, **L3** run on one device, from RAM with `0` changed flash bytes or with a single flash boot, **L4** repeated independent flash hard resets on one device, **L5** reproduced across multiple boards. Never transfer a verification level across chips, modes, or modified binaries. Read [DISCLAIMER.md](../DISCLAIMER.md) before touching hardware.

## 1. Scientific Instruments & Zero-Programmed-Discard `40 MHz` EDMA (`APP=sci_instrument`, `APP=edma40_zero_discard`)

* **Zero-Programmed-Discard `40 MHz x 8` Flash-XIP & Hybrid SRAM->OPI-PSRAM GDMA (`baremetal/apps/edma40_zero_discard_main.c`, `baremetal/sci/zero_discard_{audit,xip}.{c,h}`, S3):** Retires the `8,192`-sample (`204.8 us`) startup discard prefix with zero programmed GDMA discard (`disc=0`) via two verified mechanisms on ESP32-S3:
  1. **IRAM-quiesced Flash-XIP orchestration:** Outer loop runs from Flash XIP (`0x42008774`, touching Flash `.xconst` at `0x3c00a000`) while `.iram1`-pinned capture parks `CPU1` in IRAM, masks interrupts (`RSIL 15`), waits for `EXTMEM` and `SPI0` idle (`32` consecutive polls), and captures `1 MiB`/`4 MiB` at `39.9989-39.9998 MB/s` (`60/60` trials = `150 MiB`, `icm=ica=dfm=dpm=0`, `0` guard errors from byte `0`, `0` interior width errors after each lane's first observed transition).
  2. **Single-chain Hybrid Internal-SRAM Lead-In -> `80 MHz DDR` OPI-PSRAM GDMA:** Chains internal-DRAM descriptors (`8-32 KiB`, `204.8-819.2 us`, zero `SPI0` traffic) directly into external `80 MHz DDR` OPI-PSRAM descriptors (`1-4 MiB`) in one contiguous GDMA RX chain, achieving `0` guard errors from byte `0`, `0` interior width errors after each lane's first observed transition, and a `0`-error SRAM->OPI-PSRAM boundary seam (`16/16` 1-sample seam-drop negative controls caught) even while live `150 us` `CPU1` `SPI0` bursts or `116` `40 MHz DIO` Flash ICache misses fire at `VSYNC=1` (`82/82` clean trials > `172 MiB`), alongside honest physical cliff runs whenever contention outlasts the SRAM lead-in.
  * **Exact measurement boundary:** Internal `LEDC` -> `GPIO` matrix loopback verifies internal `LCD_CAM + GDMA + SRAM + OPI-PSRAM + SPI0` timing and bus arbitration only, not external pad qualification. Because `LEDC` is free-running and `zero_discard_audit.c` checks guard bits from byte `0` and pulse widths after each lane's first observed transition, this proves **zero programmed GDMA discard (`disc=0`) and clean captured interior/seam timing**, explicitly distinct from independently VSYNC-phase-anchored absolute first-sample alignment.
* **Legacy Discard-Prefix Instruments (`baremetal/sci/edma40.c`, `la_rle.c`, `freq_cnt.c`, `sar_scope.c`, S3 & C3):** Preserves the earlier `8,192`-sample (`204.8 us`) startup-discard `40 MHz` cure (`edma40.c`), 8-channel `PIE` 128-bit SIMD RLE logic analyzer (`10/20 MHz`), `16 MHz` `SYSTIMER` gated `PCNT`/GPIO frequency counter, and `50 kS/s` `APB_SARADC + GDMA` oscilloscope (`APP=sci_instrument`).

```bash
make -C baremetal CHIP=s3 APP=edma40_zero_discard TARGET=flash
```

## 2. Gaming, Graphics, Physical QSPI Display & Polyphonic Audio (`APP=gfx_bench`, `gfx_amoled18`, `audio_i2c`, `dac_audio`, `toolkit_stress`)

* **RGB565 Rasterizer & PIE 128-Bit SIMD (`baremetal/gfx/`):** Portable C99 scalar core (`fill`, `blit_opaque`, `blit_colorkey`, bit-exact 50/50 `blend50`, `bswap16`, clipped tilemap, `8x8` ASCII font) paired with ESP32-S3 Xtensa `PIE` 128-bit SIMD span kernels (`gfx_pie_s3.S`), including in-place `ee.vunzip.8` + `ee.vzip.8` `bswap16` (`540.80 MPix/s`, `15.781x` over scalar) and `fill` (`900.94 MPix/s` in-SRAM at `368x32` x 8).
* **Three Distinct Display Regimes (Never Conflated):**
  1. **In-memory internal-SRAM `PIE` kernels:** `900.94 MPix/s` `fill`, `540.80 MPix/s` `bswap16`, full `368x448` game scene `4.716 ms` (`212.04 FPS`) in internal SRAM only.
  2. **Full-frame `8 MiB` OPI PSRAM double buffers (`toolkit_stress`):** Direct multi-layer PSRAM rendering saturates the `32 KiB` DCache (`52.39 FPS` @ `320x480`, `48.95 FPS` @ `368x448`, `1.014x-1.016x` PIE vs scalar); 16-row internal-SRAM strip compositing committed once per strip into full-frame PSRAM double buffers reaches `73.95 FPS` (`320x480`) and `69.66 FPS` (`368x448`) including DCache writeback (`0` pixel mismatches).
  3. **True physical 4-wire `CO5300` QSPI wire (`gfx_amoled18`, `GPSPI2 + GDMA`, `PLL_CLK_80M`):** Dual-core overlapped ping-pong (`CPU1 PIE || CPU0 GDMA`, `368x448` = `329,728 B/frame`, `1 us` CPU0 wait, `0` GDMA errors across `1,044` transfers/boot, OLED `DISPOFF` + `SLPIN` thermal shutdown before `DONE`): **`30.14 FPS`** @ `20 MHz` (`9.938 MB/s`), **`60.13 FPS`** @ `40 MHz` (`19.825 MB/s`), and **`119.60 FPS`** @ `80 MHz` (**`39.436 MB/s` = `98.59%` of `40 MB/s` ceiling**). Electrical/GDMA wire throughput and live `6/6` `I2C0` slaves (`CST820`, `ES8311`, `TCA9554`, `AXP2101`, `PCF85063`, `QMI8658`) verified on silicon; no camera/eye inspection of pixels on glass.
* **Polyphonic Audio (`baremetal/audio/`):** 4-voice fixed-point synthesizer (`SINE`, `SQUARE`, `TRIANGLE`, 16-bit `LFSR` noise + `ADSR`, cross-ISA bit-identical PCM `CRC-32C = 0xc20dc191`), `S3`/`C3` 1-pin `SDM` and `I2S0 + GDMA` CH1 stereo TX (`16 kHz`), plus classic ESP32 (`LX6`) 8-bit `DAC1` (`GPIO25`) driven by a `TG0/T0` level-2 assembly ISR (`16 kHz` / `8 kHz`, `0` underruns, `512/512` live `RTC_IO_PAD_DAC1[26:19]` hardware readbacks matching expected synth CRC `0x1d9c41f0`, muted midpoint `0x80` negative control, no oscilloscope/speaker check).

```bash
make -C baremetal CHIP=s3 APP=gfx_amoled18 TARGET=flash
```

To build something of your own from these parts, start with the template `game_2d`, `gfx_display` or `synth_audio`. [What you can build on](DEVELOPER_CAPABILITIES.md) says which parts are ready and what is missing.

## 3. Interactive USB/UART MCP Hardware RPC & Static Web Console (`APP=mcp_rpc`, `host/mcp_server.py`, `web/`)

* **Ultra-Tiny Zero-SDK RPC Firmware (`baremetal/apps/mcp_rpc_main.c`, `drivers/mcp_rpc_core.{c,h}`):** Compiles for ESP32-S3 (`15,472 B` RAM / `20,544 B` flash), ESP32-C3 (`14,192 B` / `20,544 B`), and classic ESP32 (`13,872 B` / `20,544 B`) with zero PSRAM, zero Wi-Fi/RF TX, and silicon-enforced protected-pin allowlists blocking USB, SPI flash, UART0, strapping, and input-only pins.
* **Pure-Stdlib MCP Server (`host/mcp_server.py`):** Zero external pip dependencies on POSIX (`termios` + `select`). Exposes 7 JSON-RPC 2.0 stdio tools (`esp_whoami`, `esp_temp`, `esp_gpio`, `esp_pwm`, `esp_adc`, `esp_i2c_scan`, `esp_scope`) with fail-closed `EBM1` CRC-32C verification. Physically verified (`L3` RAM + `2x L4` flash boots after a hard reset) across **all three chip families (`ESP32-S3`, `ESP32-C3`, and classic `ESP32 LX6`)**.
* **ADC readings of this server are raw 12-bit codes, not volts.** In a program of your own, [ebm_adc_read_mv()](../baremetal/drivers/ebm_adc.h) gives millivolts. The ADC of all chips but the classic ESP32 needs a start value that the factory stored in the eFuses. It is different for each chip: 2,206 and 2,225 on our two XIAO ESP32-S3. **Every zero-SDK program that measures with the ADC sets it,** as ESP-IDF does. Without it, 0 V reads about 1,960 on the S3, 1,680 on the C3 and 1,990 on the C5, and the readings reach 4,095 too early. With it, a pulled-down pin reads 0 or 1 on the S3, up to 7 on the C3 and up to 17 on the C5. The programs for ESP32-C6 and ESP32-P4 set it too, but have not run on a board.
* **`esp_scope` takes up to 4,096 samples at 10,000 to 83,333 per second** and reports the rate that the timer really had. [Above that the ADC gives wrong values without an error](BENCH_RESULTS.md#what-happens-above-83333-samples-per-second). The same program is behind the [oscilloscope in the browser](BROWSER_SCOPE.md). To measure for longer without gaps, use [`live_scope`](BROWSER_SCOPE.md#without-gaps-live_scope) on an S3.
* **Web console (`web/index.html`):** an [oscilloscope in the browser](BROWSER_SCOPE.md) for the XIAO ESP32-S3. It opens from disk or any static server, without a build step and without a request to another server. It decodes the `EBM1` captures itself and shows the signal, its pulse widths, the spectrum and the upper ADC bits (D11-D4). Under **Advanced** it loads your own images. Its loader for the chip's ROM is checked against a simulated ROM and against what `esptool` sends ([test](../tests/test_web_slip_ebm1.mjs)). From Chrome on Linux it has loaded a classic ESP32, a XIAO ESP32-S3, an ESP32-C3 and a XIAO ESP32-C5, from RAM and to flash ([details](BENCH_RESULTS.md#loading-a-board-from-chrome)).
* **Logic analyzer (`web/logic.html`):** a page of its own for recordings of eight digital lines, such as the bursts of `edma40_zero_discard`. It measures every pulse and marks the odd ones, reads SPI, I2C and UART, and writes VCD files for other programs. It opens from disk and needs no board. It does not record by itself ([test](../tests/test_logic_web.mjs)).
* **Honest Comparison With `espressif/esp-claw` (commit `497c316a`, read 2026-12-30, not run here):** The two projects solve different problems. `esp-claw` runs an autonomous AI agent (plus scripting, chat apps, Wi-Fi, displays, audio, and automation, and a separate network MCP app) directly on-device using ESP-IDF + Rust + Lua, targeting S3/P4/C5/S31 with `8 MB` flash and `8 MB` PSRAM (and typically an API key on-device, though custom endpoints and one keyless trial board exist). `esp-metal` (`APP=mcp_rpc`) is strictly a host-tethered USB/UART bench instrument with 7 fixed tools: it does nothing standalone without a host computer, but runs in `<= 20.5 KiB` flash (or zero flash in RAM mode), requires zero PSRAM, keeps zero credentials on silicon, works on `$3` `ESP32-C3` and classic `ESP32` alongside `S3`, and has zero SDK/RTOS dependencies.

```bash
make -C baremetal CHIP=esp32 APP=mcp_rpc TARGET=ram
```

```bash
python3 -B host/mcp_server.py --port "$PORT"
```

## 4. Control, Robotics, Security, Industrial Buses & Stress (`APP=dsp_rmt`, `sec_bus`, `toolkit_stress`)

* **Q15 FFT & OS-Free Dual-Core Live Spectrum (`baremetal/dsp/`, `drivers/sar_adc_dma.c`, S3 & C3):** Radix-2 DIT Q15 FFT (`N=256`, `N=1024`) with zero-preserving bias-cancelled S3 `PIE` 128-bit SIMD matching portable scalar C99 at `0` LSB difference across Xtensa and RISC-V (`76.90 dB` SFDR vs float).
* **Pulse & Motor Control (`rmt_hw.c`, `mcpwm_hw.c`):** Register-direct `RMT` TX->RX (`1 MHz` NEC IR, `40/10 MHz` WS2812B) and `MCPWM0` (`50 Hz` servo, `20 kHz` complementary H-bridge with `1.0 us` dead-time, `80 MHz` `CAP0`/`CAP1`).
* **Hardware Crypto, TRNG, Buses & Warm-Reset Persistence (`crypto_hw.c`, `twai_hw.c`, `spi_uart_loop.c`, `i2c_master.c`, `rtc_persist.c`):** Hardware `AES-256` (FIPS-197 C.3 KAT + `64 KiB` CTR) and `SHA-256` (FIPS-180-4), RF-free `TRNG` basic health sampler (**not** NIST SP 800-90B or FIPS 140-3 certified), `TWAI` CAN 2.0B (`500 kbps` / `1 Mbps`), `10/20/40 MHz` `GPSPI2 + GDMA`, `2 Mbps` `UART1`, fail-closed `I2C0` master, and CRC-32C `RTC_FAST_MEM` warm-reset persistence.
* **Concurrent Full-Silicon Stress (`APP=toolkit_stress`):** Simultaneous 3-channel GDMA (`CH0 GPSPI2` + `CH1 I2S0` + `CH2 APB_SARADC`) + `TG0/T0` `1 kHz` IRQ + HW crypto + `TWAI` + `RMT` + `MCPWM0`/`UART1` + `I2C0` in one window with zero DMA collisions, paired on S3 with full-frame `8 MiB` OPI PSRAM double-buffered `PIE` rendering and `MR8[2:0]=5` handoff.
* **Strictly Passive Radio Inspection (`baremetal/radio/`):** Zero RF TX registers touched (`tx_touched=0`). Measures `TIMG0` clock calibration, raw `TSENS` interlock, uncalibrated `SAR ADC1` noise floor (including classic `ESP32` Hall/LNA disable + `CH5` weak mid-rail bias), and RX-only capture ring validation.

## 5. Accelerators: Lossless Codec, Two Cores, Pulse Counter and RSA (`APP=accel_suite`)

* **Lossless sample codec (`usb/src/iq_codec_*.c`, `baremetal/dsp/codec_pie_s3.S`; S3, C3, classic ESP32):** Delta-Rice coding of 16-bit samples. On the S3 the predictor uses PIE SIMD and is `6.34x` faster, but the scalar bit writer limits the whole encoder to `1.18x`. `ebm_rice_encode` writes the same bytes about three times faster, and `APP=capture_stream` sends them [up to 4.9 times faster](USB_THROUGHPUT.md#lossless-capture-on-the-esp32-s3), depending on the PC.
* **Two cores (`drivers/smp_ipc.{c,h}`, `smp_ipc_asm.S`; S3, classic ESP32):** interrupts between the cores with a round trip under 1 us, atomic counters with `S32C1I`, and a two-core speed test. On the classic ESP32 the second core runs a copy of the code in the other SRAM bank, because both cores fetching from one bank slow each other down.
* **Pulse counter (`drivers/pcnt_hw.{c,h}`; S3, classic ESP32):** 4x quadrature decoding, a threshold interrupt and the hardware glitch filter.
* **RSA (`drivers/rsa_mpi_hw.{c,h}`; S3, C3, classic ESP32):** modular exponentiation up to 2,048 bits. Keep the precomputed `R^2` value with the key: computing it for a single operation can cost more than the hardware saves. On the classic ESP32, software is faster for the common public exponent 65537.

[Measured results and limits](BENCH_RESULTS.md#accelerator-suite-accel_suite-l3-and-l4).

```bash
make -C baremetal CHIP=s3 APP=accel_suite TARGET=ram
```

## 6. ESP32-C5 Bring-Up and SX1262 Receiver (`CHIP=c5`, `APP=sx1262_rx`)

* **ESP32-C5 (`baremetal/c5/`, Seeed XIAO ESP32-C5):** `APP=bringup` checks clocks, memory, flash mapping and basic peripherals. It prints `Send G to start`, waits for an ASCII `G` and needs the byte `0x06` after each framed packet. The [receiver for 2.4 and 5 GHz](C5_RADIO.md) has its own programs: `live_sdr`, `rf_rx` and `c5_iq_probe`.
* **SX1262 (`drivers/sx1262_rx.{c,h}`, Heltec WiFi LoRa 32 V4.3):** a receive-only driver under 7 KiB over SPI and DMA, with frequency, RSSI and LoRa listening functions. The app also overwrites and checks the board's 2 MiB PSRAM (`drivers/quad_psram.{c,h}`).
* **Limits:** the SX1262 locks far outside its data sheet range, but no signal has been decoded. Read [what the radio measurements show](RF_EVIDENCE.md) before you rely on it. The receiver of the ESP32-C5 has its [own page](C5_RADIO.md), with its limits and where its driver comes from. Pins and traps for both boards are in [boards/](../boards/).

```bash
make -C baremetal CHIP=c5 APP=bringup TARGET=ram
```

```bash
make -C baremetal CHIP=s3 APP=sx1262_rx TARGET=ram
```

## 7. Optional Standalone ELF / Hardware-Debug Workflow (Zero Dependencies)

`esp-metal` is 100% standalone (GNU Make, Python 3, Espressif GCC). Every build emits `.elf`, `.map`, `.nm`, `.size`, `.readelf`, `.asm`, and `.json` alongside `.bin`, plus canonical `WHO1` (`host/bench.py whoami --json`) and CRC-32C `EBM1` streams (`host/ebm_stream.py`). External ELF/PC-to-source debuggers (such as [`Keven-Crick/hardwire`](https://github.com/Keven-Crick/hardwire)) can optionally consume these standard artifacts directly without adding any dependency to this repository.

## 8. Two Cores at Full Speed on the Classic ESP32 (`EBM_SRAM0`, `APP=split_bank`)

The SRAM of the classic ESP32 is made of 32 KiB banks, and each bank serves one access at a time ([ESP32 manual](https://www.espressif.com/sites/default/files/documentation/esp32_technical_reference_manual_en.pdf) v5.9, section 3.3.5.3). Code in this project normally runs from SRAM1, where two busy cores keep waiting for each other. `EBM_SRAM0` puts a C function in SRAM0, which has banks of its own. To share a job between the cores, give the second one its own copy:

```c
#include "split_bank.h"

static u32 filter(u32 first, u32 last) { /* your code */ }                              /* SRAM1, core 0 */
EBM_SRAM0 static u32 filter_core1(u32 first, u32 last) { return filter(first, last); }  /* SRAM0, core 1 */
```

The boot ROM loads both, so nothing is copied at run time. [split_bank_main.c](../baremetal/apps/split_bank_main.c) is a complete example that also starts the second core:

```bash
make -C baremetal CHIP=esp32 APP=split_bank TARGET=ram
```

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

The hashes and levels of the four images are in [PROVENANCE.md](PROVENANCE.md#current-image-sha-256-hashes).

## 9. Vector DSP Kernels on the ESP32-S3 (`dsp/pie_kernels.h`, `APP=pie_dsp_bench`)

Four building blocks that use the 128-bit vector instructions of the S3: dot product, Q15 FIR filter, squared magnitude of complex samples, and Q15 window. Each has a plain C version with exactly the same results.

```c
#include "pie_kernels.h"

static i16 x[256 + 64 - 1], y[256];
static i16 h[64] __attribute__((aligned(16)));

ebm_pie_dsp_enable();                /* once on each core that uses them */
ebm_pie_fir_q15(x, h, y, 256u, 64u); /* 256 outputs, 64 taps */
```

They are [3.6 to 29 times faster](BENCH_RESULTS.md#vector-dsp-kernels-pie_dsp_bench-l3-and-l4) than the plain C versions. [pie_kernels.h](../baremetal/dsp/pie_kernels.h) says which alignment the fast path needs and what it reads.

```bash
make -C baremetal CHIP=s3 APP=pie_dsp_bench TARGET=ram
```

## 10. Software Radio (`dsp/sdr_decim.h`, `APP=sdr_dsp_bench`)

A receiver delivers millions of I/Q samples per second, far more than fits through USB. This filter turns 8 or 16 million per second into 100,000 to 500,000. The middle 80% of the new band is usable: it is flat within 0.1 dB, and signals from outside are at least 55 dB weaker there. **No receiver feeds it yet.** The program computes an FM station itself, at 100 MHz with a tone of 1,250 Hz. To receive something real, use [`live_sdr`](C5_RADIO.md#the-live-receiver) on an ESP32-C5. It works with the same script.

```bash
make -C baremetal CHIP=s3 APP=sdr_dsp_bench TARGET=ram
esptool --chip esp32s3 --port "$PORT" --no-stub --after no-reset load-ram baremetal/build/ebm_s3_sdr_dsp_bench_ram.bin
python3 -B host/sdr_bridge.py serve --port "$PORT"
```

The last command waits at `127.0.0.1:1234` for a program that speaks rtl_tcp, such as SDR++ or GQRX. Those two have not been tried yet. From a real XIAO ESP32-S3 to a test client of our own, [every sample arrived](BENCH_RESULTS.md#software-radio-with-a-computed-signal-sdr_dsp_bench-l3-and-l4).

To check a board instead, send it a single ASCII `G`, save everything up to the line that begins with `DONE=`, about 10 MB, and let the same script judge it. This is how the [results](BENCH_RESULTS.md#software-radio-with-a-computed-signal-sdr_dsp_bench-l3-and-l4) were made:

```bash
python3 -B host/sdr_bridge.py report RUN.raw
```

In your own program:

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

## 11. Motion and Breathing (`dsp/rf_sense.h`, `APP=rf_sense`)

This program watches how one signal changes and reports twice per second: `QUIET`, `MOVING`, `IMPACT_SPIKE`, or `PRESENT_STILL` with a breathing rate. [rf_sense.h](../baremetal/dsp/rf_sense.h) says what each state means and what it does not. **Nobody has tried it in a real room yet, and it is not for medical or safety use.**

These images have no Wi-Fi. Connect a sensor whose output changes with the room, such as a radar module or an envelope detector. The pin must never see more than 3.3 V:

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

The program first checks itself with computed signals ([results](BENCH_RESULTS.md#motion-and-breathing-with-computed-signals-rf_sense-l3-and-l4)). Then open [web/sense.html](../web/sense.html) in Chrome or Edge, press **Connect board** and **Start**. Keep the room still for the first 3 seconds, because that is when it learns the noise. A breathing rate needs 38 seconds without motion. Without the page, `G` starts it and any other byte stops it, and each report is one line that begins with `SENSE1`. The page has been used with a real XIAO ESP32-S3, in Chrome on Linux. On the ESP32-C5 the program only checks itself.

In your own program, feed it one number at a time:

```c
#include "rf_sense.h"

static rf_sense_t room;

rf_sense_init(&room, RF_SENSE_SCALAR, 1u, 100u);    /* one number, 100 times per second */

if (rf_sense_push_scalar(&room, 8 * reading, 0u))   /* 1 when there is a new report */
    use(room.report.state, room.report.breath_bpm_x10);
```

It also takes I/Q samples and Wi-Fi channel estimates. [examples/csi_streamer](../examples/csi_streamer/) gets those through ESP-IDF and Espressif's closed Wi-Fi library. It has been built for five chips, but has not run on a board yet.
