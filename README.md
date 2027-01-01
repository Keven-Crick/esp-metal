# esp-metal

This project has no coin or token. Any that uses its name or links here isn't ours.

Build an ESP32 program that starts directly from flash, or load a temporary instrument into RAM. Both use [one freestanding C99 and assembly core](baremetal/README.md), with no SDK, RTOS, libc, libgcc or linked ROM routines. The chip still starts through its mask ROM.

**[Start here: your own program on an ESP32](docs/GETTING_STARTED.md)** | [Reference](SKILL.md) | [Toolkit guide](docs/TOOLKIT_GUIDE.md) | [Web console](web/index.html) | [Live receiver](docs/C5_RADIO.md) | [Logic analyzer](web/logic.html) | [Safety](DISCLAIMER.md) | [Bench results](docs/BENCH_RESULTS.md) | [Radio evidence](docs/RF_EVIDENCE.md) | [Exact image evidence](docs/PROVENANCE.md)

## A USB oscilloscope in your browser

Plug in a XIAO ESP32-S3, open `web/index.html` in Chrome or Edge, and press **Try in RAM**. A few seconds later you see a signal.

![The page marks the one pulse that is too long](docs/images/browser-scope.png)

* **Nothing to install:** the page works from disk and without the internet. The board's flash is not written, and a reset brings its own firmware back.
* **It finds odd pulses:** the page marks every pulse that is clearly longer or shorter than the others.
* **It says what went wrong:** it shows the sample rate that the chip really had, up to 83,333 per second. If the board reports a failed measurement, or the data arrives damaged, you see the reason and no signal.
* **Save a capture** and open it again later, also without a board.

**[How to use it, and what it cannot do](docs/BROWSER_SCOPE.md)**

## A live 2.4 and 5 GHz receiver

Load one program into the RAM of a Seeed XIAO ESP32-C5, and the board becomes a radio receiver. Tune it in the browser with [web/sdr.html](web/sdr.html), or from a program that speaks `rtl_tcp`.

```bash
make -C baremetal CHIP=c5 APP=live_sdr TARGET=ram
```

* **Range:** 2096 to 2826 MHz and 4730 to 6364 MHz. Nothing below, between or above. We tried 13,385 register settings and found none that opens another range.
* **Checked with real signals:** LTE, 5G, Bluetooth and Wi-Fi between 2.1 and 2.6 GHz were decoded on a PC from its recordings, with right checksums. At 5 GHz, so far only the beacons of two Wi-Fi access points are confirmed.
* **Without a gap:** up to 250,000 samples per second with 8 bits, 480,000 with 4 bits, or 1.92 million with 1 bit.
* **Receive-only:** the driver refuses the power and the clock of the transmitter. That is a check inside the chip, not a measurement of its spectrum.
* **Where the driver comes from:** Espressif does not document this radio. The driver was worked out by analysing Espressif's library `libphy.a`, which is under Apache-2.0. The library itself is not in here and not needed.

All of this comes from one board. **[How to use it, what it can't do, and how it was measured](docs/C5_RADIO.md)**

## Build without a board

Use Espressif GCC `esp-14.4.0_20261030`, Python 3 and GNU Make. [Getting started](docs/GETTING_STARTED.md) installs them, with the Xtensa compiler for ESP32 and ESP32-S3. ESP32-C3 and C5 need the RISC-V one, [named here](docs/PROVENANCE.md#what-zero-sdk-means). This creates binaries in `baremetal/build/`; it does not touch hardware.

```bash
make -C baremetal CHIP=s3 TARGET=flash
```

```bash
make -C baremetal CHIP=esp32 APP=mcp_rpc TARGET=ram
```

To keep your own program in a folder outside this project, let a script make one. It gets `main.c`, a Makefile and the commands for your chip:

```bash
bash scripts/new_app.sh ../my-program --chip s3 --template starter
```

For the host libraries, bare-metal unit suites, MCP server checks, and offline regressions, use CMake, C99, C++17 and Python 3:

```bash
make check
```

The web console has its own tests. They build the firmware they load, so both compilers must be on PATH, and they simulate the board. The first needs Node 18, the second Node 22 and Chrome:

```bash
node tests/test_web_slip_ebm1.mjs
```

```bash
node tests/shot_web.mjs
```

`tests/test_logic_web.mjs` tests the logic analyzer, `tests/test_sense_web.mjs` the page for `rf_sense`, and `tests/test_new_app.py` builds a program from each template. `tests/board_web.mjs` tests the web console with a real board. It has passed on a classic ESP32, a XIAO ESP32-S3, an ESP32-C3 and a XIAO ESP32-C5.

## Choose the right mode

* **Zero-SDK Flash:** 24 apps on four chip families, booting directly from `0x0` (S3/C3), `0x1000` (classic) or `0x2000` (C5). 42 of the 43 flash images have booted repeatedly on a real board after a hard reset, one of them on two boards. The one for the AMOLED display has only run in the build before. What a real power-up showed is in the [bench results](docs/BENCH_RESULTS.md#starting-after-a-real-power-up). [App list](baremetal/README.md).
* **Zero-SDK RAM:** `--no-stub load-ram`, no flash writes ([how that was checked](docs/BENCH_RESULTS.md#evidence-by-chip-and-mode)). 46 of the 47 RAM images ran on a real board at their exact current SHA-256 hashes (L3), again all but the one for the AMOLED display. A reset discards the program. Check exact per-hash evidence in the [per-image table](docs/BENCH_RESULTS.md#memory-by-image); never transfer a level across modified hashes.
* **USB MCP Hardware RPC & Static Web Console:** `APP=mcp_rpc` (`13-20.5 KiB`, zero PSRAM, zero Wi-Fi/RF TX) turns an ESP32-S3, ESP32-C3, or classic ESP32 into an interactive 7-tool bench instrument controlled over USB/UART by pure-stdlib [host/mcp_server.py](host/mcp_server.py) (live L3/L4 silicon receipts on all three chips). The zero-install static browser console ([web/index.html](web/index.html)) decodes real silicon `EBM1` captures offline and has its own Web Serial ROM loader for these images and for your own, verified against mock ROM and `esptool` wire vectors. It has loaded a classic ESP32, a XIAO ESP32-S3, an ESP32-C3 and a XIAO ESP32-C5 from Chrome on Linux, from RAM and to flash.
* **Zero-Programmed-Discard `40 MHz x 8` XIP & Hybrid SRAM->OPI-PSRAM GDMA (`APP=edma40_zero_discard`):** Retires the `8,192`-sample (`204.8 us`) startup discard prefix on ESP32-S3 with `disc=0` via both IRAM-quiesced Flash XIP and single-chain SRAM lead-in -> `80 MHz DDR` OPI-PSRAM GDMA (`0` guard errors from byte `0`, `0` interior width errors after each lane's first observed transition, `0`-error seam verified by `16/16` seam-drop controls; explicitly distinct from VSYNC-phase-anchored absolute first-sample alignment).
* **Full-Silicon Pillars ([Toolkit Guide](docs/TOOLKIT_GUIDE.md)):** Unified zero-SDK drivers for `PIE` 128-bit SIMD graphics (in-SRAM `900.94 MPix/s` fill / `540.80 MPix/s` `bswap16`, full-frame `8 MiB` OPI PSRAM double buffers `73.95 / 69.66 FPS` unified, and physical `CO5300` 4-wire QSPI `30.14 / 60.13 / 119.60 FPS` = `39.436 MB/s` electrical/GDMA verified without camera), live `6/6` `I2C0` slaves, 4-voice synth + `SDM` + `I2S0/GDMA` + classic `ESP32 DAC1` `16/8 kHz` level-2 ASM ISR, `PIE` Q15 FFT, `RMT`, `MCPWM0`, HW `AES-256`/`SHA-256`, RF-free `TRNG` health sampling, `TWAI`, `GPSPI2`, `UART1`, `RTC_FAST_MEM` warm-reset persistence, and passive RX-only clock/SAR inspection.
* **Accelerators (`APP=accel_suite`, S3, C3 and classic ESP32):** lossless sample compression with S3 SIMD, interrupts and atomics between the two cores, the hardware pulse counter, and hardware RSA up to 2,048 bits ([results](docs/BENCH_RESULTS.md#accelerator-suite-accel_suite-l3-and-l4)).
* **Lossless capture over USB (`APP=capture_stream`, S3):** 455,000 raw or 819,000 compressed 16-bit samples per second from the chip's memory into a PC. The longest captures had 4,194,304 samples and took 9.2 s or 5.1 s. A lost or damaged block is always noticed. On a second setup it was slower ([measurements and limits](docs/USB_THROUGHPUT.md#lossless-capture-on-the-esp32-s3)).
* **Over the other USB controller (`APP=otg_stream`, S3, from RAM only):** 1,024 KB per second, which is 505,000 raw or 1.83 million compressed 16-bit samples per second from memory. On a real board, 5 of 5 captures arrived without an error. The serial port is gone meanwhile and comes back by itself ([measurements and limits](docs/USB_THROUGHPUT.md#over-the-other-usb-controller-otg_stream)).
* **One pin without gaps (`APP=live_scope`, S3):** measures up to 83,333 times per second and sends the samples to a PC meanwhile. A real board did that for 10 minutes without losing one. If samples are lost, it says how many ([how to use it](docs/BROWSER_SCOPE.md#without-gaps-live_scope), [results](docs/BENCH_RESULTS.md#measuring-without-gaps-live_scope)).
* **Two cores at full speed on the classic ESP32 (`EBM_SRAM0`, `APP=split_bank`):** one word in front of a C function puts it in the second code bank. Four ordinary jobs then ran 1.98x to 2.00x faster on two cores ([results and limits](docs/TOOLKIT_GUIDE.md#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank)).
* **Filters for a software radio, with a computed signal (`APP=sdr_dsp_bench`, S3, C3 and C5):** filters 8 or 16 million I/Q samples per second down to what fits through USB and sends them to a PC. In real time, an S3 sent 400,000 samples per second without losing one, a C5 250,000 and a C3 100,000. No radio feeds these filters yet: the chip computes an FM station itself. The [live receiver](#a-live-24-and-5-ghz-receiver) has its own. [host/sdr_bridge.py](host/sdr_bridge.py) passes the samples on to programs that speak rtl_tcp. From a real S3 to a test client of our own, every sample arrived. SDR++ and GQRX have not been tried yet ([how to use it](docs/TOOLKIT_GUIDE.md#10-software-radio-dspsdr_decimh-appsdr_dsp_bench), [results](docs/BENCH_RESULTS.md#software-radio-with-a-computed-signal-sdr_dsp_bench-l3-and-l4)).
* **Radio spectrum and waterfall in the browser ([web/sdr.html](web/sdr.html)):** shows the live receiver of the ESP32-C5, the I/Q samples of `sdr_dsp_bench` and the sweeps of `sx1262_rx` in Chrome, opens `.ebm1` and `.u8` recordings, measures bursts, and compares two tunings to rule out images and spurs. It works from disk, without the internet, and comes with recorded SX1262 sweeps and two computed scenes to look at without a board. **The live view has been tried with a real ESP32-C5.** With the other two programs, only simulated boards have been tried so far.
* **Motion and breathing from one changing signal (`APP=rf_sense`, S3, C3 and classic ESP32, on the C5 only its self-check):** meant to tell from a radar module or another sensor on an ADC pin whether something moves or breathes. With computed signals, real boards give exactly the results of a PC. **Nobody has tried it in a real room yet.** [web/sense.html](web/sense.html) draws the results live in Chrome and has two computed recordings to look at without a board. An [example with ESP-IDF](examples/csi_streamer/) uses Wi-Fi signals instead, but has only been built. Not for medical or safety use ([how to use it](docs/TOOLKIT_GUIDE.md#11-motion-and-breathing-dsprf_senseh-apprf_sense), [results](docs/BENCH_RESULTS.md#motion-and-breathing-with-computed-signals-rf_sense-l3-and-l4)).
* **Logic analyzer for recorded bursts ([web/logic.html](web/logic.html)):** opens eight channels at 40 MHz, measures every pulse and marks the odd ones, reads SPI, I2C and UART, and writes VCD files. It works from disk, without a board and without the internet. It does not record by itself.
* **Clocks compared (`APP=rx_timing`, S3, C3 and C5):** compares the clocks of a chip with each other and with the USB clock of the PC ([results](docs/BENCH_RESULTS.md#comparing-clocks-rx_timing-l3-and-l4)).
* **ESP32-P4 (`CHIP=p4`):** `starter` and `mcp_rpc` are built and checked on the PC. No board has run them yet.
* **Receive-only SX1262 (`APP=sx1262_rx`):** runs the SX1262 on the Heltec WiFi LoRa 32 V4.3 with a driver under 7 KiB. It refuses transmit commands, but [the Heltec's own firmware transmits by itself](docs/RF_EVIDENCE.md#transmit-protection). It locks far outside the data sheet range, but **no signal has been decoded yet**: see [what the measurements show](docs/RF_EVIDENCE.md). Pins and traps are in [boards/](boards/).
* **Flashed SDK Bench & Cross-Compiled Scaffold:** Historical Arduino/ESP-IDF [examples](examples/) and [C99 libraries](docs/LIBRARY_API.md) for seven chips. The libraries have L2 build evidence only on ESP32-C6, C5, H2 and P4.

The S3 `instrument` (flash), `sci_instrument`, `edma40_zero_discard`, and `toolkit_stress` apps **overwrite 8 MiB of PSRAM** and restore 32-byte hybrid bursts (`MR8[2:0]=5`, `final_mr4589=29050540`, L4 on one XIAO S3; not yet tested on a second board). `sx1262_rx` overwrites its board's 2 MiB. Start with the passive starter instead. [See the OPI limits](baremetal/OPI.md).

## Raw images and recovery

**Back up all flash twice and verify before use.** Use only an isolated, matching board with a known pinout and reset path. No encrypted or secure-boot devices. Follow [backup, install and recovery](SKILL.md#backup-first). Flash starts at `0x0` for S3/C3, `0x1000` for classic and `0x2000` for C5. Never install a RAM image. Keep private backups out of the project. Verify downloads in their asset directory:

```bash
sha256sum --strict -c SHA256SUMS
```

## Reading a recording

Extract just the EBM1 stream, not the serial diagnostics. Verify sequence numbers, CRC32C and the final counts before interpreting the samples:

```bash
python3 -B host/ebm_stream.py capture.ebm
```

[Capture timing](docs/CAPTURE_TIMING.md), [USB throughput](docs/USB_THROUGHPUT.md), [related work](docs/STAGE0_FRONTIER.md) and [external wiring](docs/EXTERNAL_BENCH_WIRING.md) explain what these checks cannot show. The [Observatory adapter](bridges/observatory_rx_adapter/) is receive-only. The RP2350 reference has host-vector checks only.

Keven Crick | Independent Verification and Rediscovery + Extension, not Original Discovery or Formalization. Compounding Leverage: one unified freestanding zero-SDK core (90 images, 88 of them run on real boards from four ESP32 chip families) and offline CRC-32C verifier scales from a 2 KiB starter to zero-programmed-discard 40 MHz hybrid SRAM->PSRAM DMA, 119.60 FPS dual-core QSPI overlap, and 3-chip USB MCP hardware control across Xtensa and RISC-V.

## Your own board port

For a custom application (not the bench images), bring a board port:
`ports/esp32s3/CMakeLists.txt` must define `add_executable(firmware ...)` with
startup, application and linker script for your boot layout. Use esptool 5,
pin compiler and port versions and avoid build timestamps. With a fresh output
directory, build one chip (omit CHIP for all seven ports):

```bash
make release CHIP=esp32s3 BOARD=ports
```

Project code: [MIT](LICENSE-MIT) OR [Apache-2.0](LICENSE-APACHE) unless marked otherwise. Files written after ESP-IDF, and all files that drive the radio of the ESP32-C5, are under Apache-2.0 only and say so in their first line. That radio driver was worked out by analysing Espressif's `libphy.a` ([what came from where](docs/C5_RADIO.md#where-the-driver-comes-from)). The RP2350 tool keeps its MIT notices. Third-party runtimes retain their own licenses.
