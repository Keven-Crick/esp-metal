# esp-metal

### Give your AI coding agent a head start on real hardware.

esp-metal is an open-source, bare-metal ESP32 development toolkit designed for AI coding agents and developers. Build custom firmware using reusable, hardware-tested implementations of performance-critical operations, low-level drivers, silicon-quirk notes and MCP hardware tools, without a mandatory Arduino, ESP-IDF runtime or RTOS.

**[For coding agents: AGENTS.md](AGENTS.md)** | **[What is ready to call](docs/DEVELOPER_CAPABILITIES.md)** | [MCP server](docs/MCP.md) | **[Live demos](https://keven-crick.github.io/esp-metal/)** | [Clone and start](#start-in-4-seconds)

**Start with one command.** Name your chip and the parts that you want, and you get a project of your own. This one has an analog input, PWM and vector filters for an ESP32-S3:

```bash
bash scripts/new_app.sh ../my-app \
  --chip s3 \
  --template starter \
  --drivers adc,pwm,pie-dsp
```

Its `main.c` already includes the three headers. `make -C ../my-app` builds it, and only what you call ends up in the image. Other parts are `gpio`, `i2c-master`, `spi`, `uart`, `gfx`, `i2s-audio`, `fft`, `capture-stream` and `radio`. There are six templates. [What you need first](#start-in-4-seconds)

* **Get more performance.** Handwritten 128-bit SIMD on the ESP32-S3, both cores of the classic ESP32 at full speed, DMA and fast USB.
* **Work with physical hardware.** Over MCP, an agent can see which boards are connected, load its program into RAM, set pins and take captures.
* **Check against real measurements and limits.** Each number says which chip it's from and what was measured. Each part says whether it has run on a board.
* **Stay independent.** Plain C99 and assembly that you can read and change. No libc, no libgcc and no calls into the chip's ROM.

It has run on ESP32, S3, C3 and C5 boards. On a C6, only the starter and the receiver have run, on one board and from RAM. For the P4 it only builds.

## What real boards taught us

You and your agent can start from the answer:

| What we found out | What you get |
|---|---|
| **Two cores of the classic ESP32 wait for each other** if both run code from the same memory bank | `EBM_SRAM0` in front of a C function moves it to a second bank. In four jobs limited by fetching code, two cores were then 1.98x to 2.00x as fast as one, instead of 1.04x to 1.50x. [How it works](docs/TOOLKIT_GUIDE.md#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank) |
| **A full USB packet can make the next one late** | Drivers that send 63 bytes per packet instead of 64. On one PC, that made an Arduino program on an S3 2.5 to 3.2 times as fast. On two other connections it cost about the missing byte. [Measurements](docs/USB_THROUGHPUT.md) |
| **The S3 has a vector unit that plain C doesn't reach** | 128-bit SIMD for graphics, filters, FFT and compression, which you call from C. [Kernels](docs/TOOLKIT_GUIDE.md#9-vector-dsp-kernels-on-the-esp32-s3-dsppie_kernelsh-apppie_dsp_bench) |
| **Without an SDK, each chip has its own traps at the start** | Start-up code for six chips, tested on four: clocks, watchdogs, core voltage, flash and the factory value of the ADC. [What went wrong first](docs/BENCH_RESULTS.md#starting-after-a-real-power-up), [traps of the ADC](docs/CAPTURE_TIMING.md#adc-traps-of-the-esp32-s3-and-esp32-c3) |
| **Flash traffic can break a 40 MHz capture into PSRAM** | A program to start from: DMA that begins in internal RAM and goes on in PSRAM, eight lanes at 40 MHz. In 82 of 82 bursts, every pulse that was checked had the right width. The chip recorded its own timers: no external pin has been tested. [Results](docs/BENCH_RESULTS.md#zero-programmed-discard-40-mhz-x-8-xip--hybrid-sram-opi-psram-gdma-edma40_zero_discard-l3--l4) |
| **Espressif doesn't document the radios inside its chips** | One receive-only interface for the S3, C6 and C5, without Espressif's radio library in the image. It gives you raw samples. From those, a PC has decoded Wi-Fi beacons and Bluetooth (S3, C6) and LTE cells (C6, C5). [Guide and results](docs/RADIO.md), [more about the C5](docs/C5_RADIO.md) |

## Where esp-metal sits

| | Choose it for | What runs under your code |
|---|---|---|
| **Arduino** | The quickest start and the most libraries | The Arduino core on ESP-IDF and FreeRTOS |
| **ESP-IDF** | Products, Wi-Fi and Bluetooth | Espressif's framework with FreeRTOS |
| **MicroPython** | Trying ideas line by line, in Python | A Python interpreter on ESP-IDF |
| **esp-metal** | **Direct, lightweight control for speed and exact timing, in C and assembly** | **Start-up code and the parts you choose** |

There is no Wi-Fi or Bluetooth stack here. If your project needs one, take one of the other three.

**How fast is it beside ESP-IDF?** In our test on an ESP32-S3, with ESP-IDF tuned well, the filter of esp-metal was still about 5.4 times as fast as Espressif's esp-dsp on one core, and 5.8 times on both. Over USB, both were about even. esp-metal needed less memory and built faster. [Results and limits](docs/BENCH_RESULTS.md#a-filter-and-usb-for-60-s-beside-esp-idf-l3), [both programs to run yourself](examples/bench_fir64_usb/)

**Together with an agent:** it writes your program, and esp-metal gives it parts, the traps of each chip, and tools for a real board. [Hardwire](https://github.com/Keven-Crick/hardwire), a project of its own, plans the parts and the wiring if you like. Each works without the other.

## What agents and developers can build

These are parts to build from, not a finished game or synthesizer. Each row links to the functions that you call, a template or an example:

| You want to build | What is already here |
|---|---|
| **2D games** | Fills, sprites, blending, tile maps and text, in 128-bit SIMD on the ESP32-S3 and in plain C elsewhere. [Calls](baremetal/gfx/ebm_gfx.h), [template](templates/game_2d/main.c) |
| **Handheld devices** | Drivers for SPI and QSPI displays, one core that draws while the other sends, and I2C for touch. [Template](templates/gfx_display/main.c), [example](baremetal/apps/game_demo_s3_main.c) |
| **Synthesizers** | Four voices of sine, square, triangle or noise, each with its own envelope. Out through I2S or a single pin (S3, C3), or the DAC of the classic ESP32. [Calls](baremetal/audio/ebm_audio.h), [template](templates/synth_audio/main.c) |
| **Audio and DSP processors** | FIR filter, FFT, window and dot product in SIMD, with plain C versions that give the same bits. [Calls](baremetal/dsp/pie_kernels.h), [example](baremetal/apps/pie_dsp_bench_main.c) |
| **Scientific instruments** | An ADC pin read without gaps, eight lanes at 40 MHz by DMA, and streams to the PC in which a lost block is always noticed. [ADC](baremetal/drivers/ebm_adc.h), [40 MHz example](baremetal/apps/edma40_zero_discard_main.c) |
| **Software-defined radios** | Raw I/Q from the radio inside an ESP32-S3, C6 or C5, and filters for 8 or 16 million samples per second. For the C5 also a live receiver, with a bridge to programs that speak `rtl_tcp`. [Guide](docs/RADIO.md), [calls](baremetal/radio/ebm_radio.h), [live receiver](baremetal/apps/live_sdr_c5_main.c) |
| **Robots** | [PWM](baremetal/drivers/ebm_pwm.h) for servos and motor drivers, and [analog pins](baremetal/drivers/ebm_adc.h) for sensors. An H-bridge with dead time, quadrature counting and CAN are tested register code, so far only as self-tests: [H-bridge](baremetal/drivers/mcpwm_hw.c), [counter](baremetal/drivers/pcnt_hw.c), [CAN](baremetal/drivers/twai_hw.c) |

GPIO, I2C, SPI, a second serial port, timers and pins that call your function, and AES-256, SHA-256, RSA and random numbers in hardware are there to call as well. Not every chip has every part: **[what is ready to call, and what is missing](docs/DEVELOPER_CAPABILITIES.md)**.

## Measured on real boards

**Each row is a separate benchmark of one thing.** A scene drawn 212 times per second in RAM is not 212 frames per second on a screen.

| Benchmark | Result | What exactly was measured |
|---|---:|---|
| SIMD pixel fill | **900.94 MPix/s** | ESP32-S3, internal RAM, 7.7x plain C ¹ |
| SIMD byte swap, RGB565 | **540.80 MPix/s** | ESP32-S3, internal RAM, 15.8x plain C ¹ |
| Game scene, drawn in internal RAM | **212.04 per second** | ESP32-S3, 368 x 448, drawing only, no screen ¹ |
| Full frames, double-buffered in PSRAM | **69.66 to 73.95 FPS** | ESP32-S3, 368 x 448 and 320 x 480, no screen |
| Display bus, QSPI at 80 MHz | **119.60 FPS** | ESP32-S3, 368 x 448 to a CO5300 panel, 39.4 MB/s. The bus was measured, not the picture ¹ |
| FIR filter with 64 taps | **11.2 cycles per sample** | ESP32-S3, one core. Espressif's esp-dsp needs 60.7 at its best. On both cores it is 5.5 and 32.1. For that, a table of the taps is made once, with 1,440 bytes for each core |
| SIMD dot product | **640 million samples/s** | ESP32-S3, 29.4x plain C. A window is 23.8x and an FIR filter 59.6x as fast |
| Two cores with `EBM_SRAM0` | **1.98x to 2.00x** | Classic ESP32 against one of its cores, in four jobs limited by fetching code |
| Native USB-OTG | **1,024 kB/s** | ESP32-S3 to a Linux PC, from memory, 5 of 5 captures complete. That leaves more than 99% of the core's time. Compressed, it is 1.83 million samples per second |
| USB-OTG, and a PC that pauses | **0 of 30,014,460 samples lost** | ESP32-S3, a computed live source of 500,000 samples per second for 60 s. The PC stopped reading for 100, 150 and 200 ms. Catching up took up to 9.7 s, and another pause in that time can still be too much |
| Raw I/Q into PSRAM | **8,388,608 samples in one piece** | ESP32-S3, its own radio at 16 million samples per second for 0.52 s, with 4 bits each for I and Q |
| One ADC pin without a gap | **83,333 samples/s** | ESP32-S3, 10 minutes, 49,999,360 samples and none lost ¹ |

¹ With the build before the current one. [All results, with their conditions](docs/BENCH_RESULTS.md).

## Start in 4 seconds

**With your agent,** give it your idea and this:

```text
Clone https://github.com/Keven-Crick/esp-metal and read its AGENTS.md.
I have an ESP32-S3 and want to build ...
```

**By hand,** with [Espressif's compiler](docs/GETTING_STARTED.md) installed:

```bash
git clone https://github.com/Keven-Crick/esp-metal && cd esp-metal
bash scripts/new_app.sh ../my-app --chip s3 --template starter
make -C ../my-app
```

The last two take about 4 seconds and give an image of about 4 KB. Clone rather than download a [release](https://github.com/Keven-Crick/esp-metal/releases): that is a snapshot, and can lack what this page describes.

Then make `main.c` yours. This is a whole program:

```c
#include "ebm.h"

int main(void)
{
    send_log();
    for (;;) {
        delay_us(1000000);
        text("temperature sensor: ");
        number(temperature());
        newline();
    }
}
```

* **Try it from RAM,** and the board's flash stays as it is. A reset brings its own firmware back.
* **Write it to flash,** and it starts after every reset. [Back up the board first](SKILL.md#backup-first). A script does that and can put everything back.

| Template | Chips | What it does |
|---|---|---|
| [`starter`](templates/starter/main.c) | S3, C3, ESP32, C5, C6 | Says hello and reads the temperature sensor every second |
| [`game_2d`](templates/game_2d/main.c) | S3 | A maze with a scrolling map and coins, for keys on the PC or a touch screen |
| [`gfx_display`](templates/gfx_display/main.c) | S3 | Moving pictures on a QSPI or SPI display |
| [`synth_audio`](templates/synth_audio/main.c) | S3, C3, ESP32 | Four voices, played from the keyboard, to an I2S amplifier or the DAC |
| [`dualcore_sram0`](templates/dualcore_sram0/main.c) | ESP32 | Zooms into the Mandelbrot set on both cores, each with its own code bank |
| [`pie_stream`](templates/pie_stream/main.c) | S3 | Runs SIMD code, then sends samples to the PC without losing one |

**The game, display and synthesizer templates have run on real boards, but only from RAM and with nothing connected.** [What they did](docs/BENCH_RESULTS.md#the-templates-for-games-graphics-and-sound-l3)

**New to this?** [Getting started](docs/GETTING_STARTED.md) leads from a fresh Ubuntu computer to your program on a board, command by command.

## Let your agent use a real board

Ask Claude, Cursor or Codex: *"My sensor doesn't answer. Scan the I2C bus, look at the signal on the pin and tell me what's wrong."* With an ESP32-S3, an ESP32-C3 or a classic ESP32 on USB, the agent can do that through an MCP server with three tools:

* **`board_status()`** shows which boards are connected, and which program has their ports. It opens none.
* **`find()`** looks up C parts to call, guides and the traps of a chip, by task, chip or driver.
* **`run()`** builds, loads into RAM, backs up, flashes, sets pins and measures. A lost or damaged block of a capture is always noticed.

It writes to flash only with a verified backup and a confirmation. While it loads a board, it keeps other programs off the port: in our test, all 754,788 attempts were refused. So it also works next to [Hardwire](https://github.com/Keven-Crick/hardwire). **[Set it up](docs/MCP.md)**

## Demos built on the stack

They run in your browser, on a phone too, without a board and with nothing to install. The examples in these pages are recorded or computed, and each says which. To connect a board, use Chrome on a computer. The pages also work offline: clone this repo and open them from `web/`.

### USB oscilloscope

Turn a spare XIAO ESP32-S3 into a probe for slow signals, such as sensors, servos and audio. Chrome loads the program into its RAM, measures up to 83,333 times per second and marks pulses that are too long or too short. Press **Give the board back**, and the board's own firmware runs again. **[Open it](https://keven-crick.github.io/esp-metal/web/index.html)** | [Guide](docs/BROWSER_SCOPE.md)

[![The oscilloscope page marks the one pulse that is too long](docs/images/browser-scope.png)](https://keven-crick.github.io/esp-metal/web/index.html)

### SDR and waterfall

See live what a XIAO ESP32-C5 receives, or look through recorded sweeps of an SX1262. [sdr_bridge.py](host/sdr_bridge.py) passes the samples of the C5 on to programs that speak `rtl_tcp`: `rtl_433` has recorded through it, SDR++ and GQRX have not been tried. **[Open it](https://keven-crick.github.io/esp-metal/web/sdr.html)** | [Guide](docs/C5_RADIO.md#the-live-receiver)

[![Spectrum and waterfall around 5,280 MHz, recorded with an ESP32-C5](docs/images/sdr-waterfall.png)](https://keven-crick.github.io/esp-metal/web/sdr.html)

The SX1262 of a Heltec WiFi LoRa 32 V4.3 locks from 37 to 1,430 MHz, far outside its data sheet, and shows signal strength. It has not received an outside signal yet. [Evidence](docs/RF_EVIDENCE.md)

### Logic analyzer

Open recorded bursts of eight channels at 40 MHz. The page measures every pulse, reads SPI, I2C and UART, and exports `.vcd` files. It does not record by itself. **[Open it](https://keven-crick.github.io/esp-metal/web/logic.html)**

[![Eight channels on the logic analyzer page, recorded at 40 MHz](docs/images/logic-analyzer.png)](https://keven-crick.github.io/esp-metal/web/logic.html)

### An experiment

[RF sensing](https://keven-crick.github.io/esp-metal/web/sense.html) looks for motion and breathing in a signal. It has only seen computed signals, never a real room.

## What it runs on

### ESP32 chips

| Chip | Tested on | Images that ran on a board |
|---|---|---:|
| **ESP32-S3** | Seeed XIAO ESP32-S3, Heltec WiFi LoRa 32 V4.3 | 37 of 39 |
| **ESP32-C3** | An ESP32-C3 board | 24 of 24 |
| **ESP32** (classic) | Two boards, one of them an ESP-WROOM-32 | 16 of 16 |
| **ESP32-C5** | Seeed XIAO ESP32-C5 | 11 of 11 |
| **ESP32-C6** | Seeed XIAO ESP32-C6, only from RAM. Besides the starter, two [radio programs](docs/RADIO.md#on-a-board) ran that are not counted here | 1 of 10 |
| **ESP32-P4** | None yet, it only builds | 0 of 4 |

That makes 104 images from 28 programs. Building them twice gives the same bytes. [PROVENANCE.md](docs/PROVENANCE.md) lists each one by its SHA-256 and says whether exactly that file has run. The two S3 images that have not are for an AMOLED board. They ran in the build before.

**Not supported:** the ESP32-S2, C2, C61 and H2. For the H2, only the [C99 libraries](docs/LIBRARY_API.md) build. There is no stack for Wi-Fi, Bluetooth or TCP/IP on any chip, and boards with secure boot or flash encryption are not supported either.

### Your computer

| Computer | Build, and ask `find()` | Use a board over USB | Connect it to the browser tools |
|---|---|---|---|
| **Linux on x86-64** | Yes | **Yes:** load, back up, flash and measure | Yes, with Chrome |
| **Linux on 64-bit Arm** | Yes ¹ | Not tried yet | Not tried yet |
| **macOS on Apple silicon** | Yes ¹ | `board_status()` finds it. Nobody has loaded one yet | Not tried yet |
| **macOS on Intel** | Not tried yet. [doctor.py](scripts/doctor.py) can get the compiler | Not tried yet | Not tried yet |
| **Windows** | Not tried yet. `find()` needs only Python. To build, use WSL2 | Not tried yet. In WSL2, with [usbipd-win](https://learn.microsoft.com/windows/wsl/connect-usb) | Not tried yet. With Chrome or Edge |

¹ All 104 images come out bit for bit as on x86-64. The Mac was a MacBook Air with macOS 26.6, with its own `make` and shell.

## Good to know before you start

* **One bench:** most results come from a single board of each kind. Nobody else has repeated them yet.
* **Power cuts:** programs started from flash after hard resets. The current images have not been through a real power cut yet.
* **Oscilloscope:** 0 to 3.3 V only, or the chip can break. It shows raw ADC values, no volts. So far it has only measured the chip's own test signal, none from outside.
* **Screen, touch and sound:** checked only through registers, DMA and checksums. Nobody has looked at a picture, tried touch or listened to the synthesizer yet.
* **Radio:** being able to tune to a frequency doesn't show that anything can be received there. What came in is listed [for all three chips](docs/RADIO.md), and [in more detail for the C5](docs/C5_RADIO.md). These were two boards with an S3, one with a C6 and one with a C5, all at one place. Nobody has measured how sensitive they are, and on the S3 and C6 no stream has run for longer than 6 s. They only receive: the drivers check inside the chip that its transmitter is off. Beside one S3, a second one listened and heard no transmission, but nobody has shown how well it would hear one.
* **Before you flash:** back up the board, and don't use one with secure boot or flash encryption. [Some programs overwrite the PSRAM](baremetal/README.md#before-you-run-them), and the Heltec's own firmware [transmits by itself](docs/RF_EVIDENCE.md#transmit-protection). Read [safety and radio law](DISCLAIMER.md).

## Documentation

* **Start:** [for coding agents](AGENTS.md), [getting started](docs/GETTING_STARTED.md), [back up, flash and restore](SKILL.md), [safety](DISCLAIMER.md)
* **Build:** [what is ready to call](docs/DEVELOPER_CAPABILITIES.md), [toolkit guide](docs/TOOLKIT_GUIDE.md), [all programs](baremetal/README.md), [module map](baremetal/PILLARS.md), [C99 libraries](docs/LIBRARY_API.md), [register sources](docs/TRM_ZERO_SDK_ANCHORS.md)
* **Tools:** [MCP server](docs/MCP.md), [oscilloscope](docs/BROWSER_SCOPE.md), [scripts for the bench](bench/README.md), [board files](boards/)
* **Measurements:** [bench results](docs/BENCH_RESULTS.md), [USB throughput](docs/USB_THROUGHPUT.md), [capture timing](docs/CAPTURE_TIMING.md), [every image by hash](docs/PROVENANCE.md), [external wiring](docs/EXTERNAL_BENCH_WIRING.md)
* **Radio:** [receiver for S3, C6 and C5](docs/RADIO.md), [more about the ESP32-C5](docs/C5_RADIO.md), [what the radio measurements show](docs/RF_EVIDENCE.md), [timing of received packets](docs/RX_MAC_TIMESTAMPING_RESEARCH.md)

<details>
<summary>Run the tests, or bring a board port</summary>

These need Linux, but no board. The first runs the checks on the PC, with CMake, a C and a C++ compiler and Python 3. The second builds all 104 images twice and compares them:

```bash
make check
(cd baremetal && bash tools/matrix_all.sh)
```

The browser tools have their own tests in `tests/*.mjs`. They need Node 22 and Chrome, and some also both Espressif compilers. Only `tests/board_web.mjs` uses a real board.

The C99 libraries can also go into firmware of your own with CMake. What each chip's library can do is in `targets/`, which says nothing about the images. `ports/esp32s3/CMakeLists.txt` has to define `add_executable(firmware ...)` with start-up code, program and linker script for your board. Use esptool 5, and leave `CHIP` out to build all seven ports:

```bash
make release CHIP=esp32s3 BOARD=ports
```

</details>

## License and credits

[MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), as you prefer. Files written after ESP-IDF, and all files that control the registers of the radios inside the ESP32-S3, C6 and C5, are under Apache-2.0 only and say so in their first line. The RP2350 tool keeps its MIT notices.

**Where the radio drivers come from:** Espressif does not document these radios. `baremetal/c5/rf_rx.c` was worked out by analyzing Espressif's library `libphy.a`, which is under Apache-2.0: [esp-phy-lib](https://github.com/espressif/esp-phy-lib) at commit `5695f4f3`, SHA-256 `dbf33c41...`. For the S3 and C6, many register values come from the same library at commit `cecd9b9`. The library itself is not in this repo, not linked and not needed. What came from where: [C5](docs/C5_RADIO.md#where-the-driver-comes-from), [S3 and C6](docs/RADIO.md#where-the-driver-comes-from)

**Earlier work:** [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) by ESPARGOS received raw I/Q on ESP32 chips before this project. It supports many more of them, at up to 80 million samples per second. For bare metal, look at [cpq/mdk](https://github.com/cpq/mdk), [Baremetal_esp32s3_nosdk](https://github.com/Chalandi/Baremetal_esp32s3_nosdk) and, in Rust, [esp-hal](https://github.com/esp-rs/esp-hal). For instruments, look at [ok-home/logic_analyzer](https://github.com/ok-home/logic_analyzer) and [esp-scope](https://github.com/MatAtBread/esp-scope). [More related work](docs/STAGE0_FRONTIER.md)

Made by Keven Crick.
