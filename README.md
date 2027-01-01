# esp-metal

### Get more out of your ESP32.

Build games, handheld devices, synthesizers, radios, scientific instruments and custom embedded apps with a lightweight C99 and assembly bare-metal development stack. You get direct silicon access, handwritten 128-bit SIMD, graphics and 4-voice audio, dual-core SRAM bank scaling, DMA, native USB and unlocked radio hardware, with no mandatory Arduino, ESP-IDF runtime or RTOS.

**[Build your own app](#build-your-own-app)** | **[Try the live demos](https://keven-crick.github.io/esp-metal/)** | [Oscilloscope](https://keven-crick.github.io/esp-metal/web/index.html) | [SDR and waterfall](https://keven-crick.github.io/esp-metal/web/sdr.html) | [Logic analyzer](https://keven-crick.github.io/esp-metal/web/logic.html) | [Download v0.1.0](https://github.com/Keven-Crick/esp-metal/releases/tag/v0.1.0)

The demos run in your browser, on a phone too. You need no board, and there is nothing to install.

## Where esp-metal sits

| | Choose it for | What runs under your code |
|---|---|---|
| **Arduino** | The quickest start and the most libraries | The Arduino core on ESP-IDF and FreeRTOS |
| **ESP-IDF** | Products, Wi-Fi and Bluetooth | Espressif's framework with FreeRTOS |
| **MicroPython** | Trying ideas line by line, in Python | A Python interpreter on ESP-IDF |
| **esp-metal** | **Direct, lightweight control for speed and exact timing, in C and assembly** | **Start-up code and the parts you choose** |

Once the chip's boot ROM has loaded your program, only code from this repo and your own runs: no libc, no libgcc and no calls back into the ROM. There is no Wi-Fi or Bluetooth stack either. If your project needs one, take one of the other three.

## What you can build

| You want to build | What is already here |
|---|---|
| **2D games** | Fills, sprites, blending, tile maps and text, in 128-bit SIMD on the ESP32-S3 and in plain C elsewhere. [Calls](baremetal/gfx/ebm_gfx.h), [template](templates/game_2d/main.c) |
| **Handheld devices** | Drivers for SPI and QSPI displays, one core that draws while the other sends, and I2C for touch. [Display template](templates/gfx_display/main.c), [example](baremetal/apps/game_demo_s3_main.c) |
| **Synthesizers** | Four voices of sine, square, triangle or noise, each with its own envelope. Out through I2S or a single pin (S3, C3), or the DAC of the classic ESP32. [Calls](baremetal/audio/ebm_audio.h), [template](templates/synth_audio/main.c) |
| **Audio and DSP processors** | FIR filter, FFT, window and dot product in SIMD, with plain C versions that give the same bits. [Calls](baremetal/dsp/pie_kernels.h), [example](baremetal/apps/pie_dsp_bench_main.c) |
| **Scientific instruments** | An ADC pin read without gaps, eight lanes at 40 MHz by DMA, and streams to the PC in which a lost block is always noticed. [ADC example](baremetal/apps/live_scope_main.c), [40 MHz example](baremetal/apps/edma40_zero_discard_main.c) |
| **Software-defined radios** | Raw I/Q from an ESP32-C5 at 2.4 and 5 GHz, filters for 8 or 16 million samples per second, and a bridge to programs that speak `rtl_tcp`. [Guide](docs/C5_RADIO.md), [example](baremetal/apps/live_sdr_c5_main.c) |
| **Robots** | Tested register code for motor PWM with dead time, servo pulses, quadrature counting and CAN. So far it runs as self-tests, so you build your driver from it. [PWM](baremetal/drivers/mcpwm_hw.c), [counter](baremetal/drivers/pcnt_hw.c), [CAN](baremetal/drivers/twai_hw.c) |
| **Hardware that an AI agent controls** | Firmware that answers over USB, and an MCP server for Claude, Cursor or Codex. [Setup](docs/MCP.md) |
| **Your own firmware** | Six templates, start-up code for six chips, and AES-256, SHA-256 and RSA in hardware. [Steps](#build-your-own-app), [templates](templates/) |

There is no finished game or synthesizer in here. These are the parts to build one from, small templates to start with, and programs that exercise them. **[What is ready to call, and what is missing](docs/DEVELOPER_CAPABILITIES.md)**

## Measured on real boards

**Each row is a separate benchmark of one thing.** A scene drawn 212 times per second in RAM is not 212 frames per second on a screen.

| Benchmark | Result | What exactly was measured |
|---|---:|---|
| SIMD pixel fill | **900.94 MPix/s** | ESP32-S3, internal RAM, 7.7x plain C ¹ |
| SIMD byte swap, RGB565 | **540.80 MPix/s** | ESP32-S3, internal RAM, 15.8x plain C ¹ |
| Game scene, drawn in internal RAM | **212.04 per second** | ESP32-S3, 368 x 448, drawing only, no screen ¹ |
| Full frames, double-buffered in PSRAM | **69.66 to 73.95 FPS** | ESP32-S3, 368 x 448 and 320 x 480, no screen |
| Display bus, QSPI at 80 MHz | **119.60 FPS** | ESP32-S3, 368 x 448 to a CO5300 panel, 39.4 MB/s. The bus was measured, not the picture ¹ |
| SIMD dot product | **640 million samples/s** | ESP32-S3, 29.4x plain C. A window is 23.8x and an FIR filter 12.6x as fast |
| Two cores with `EBM_SRAM0` | **1.98x to 2.00x** | Classic ESP32 against one of its cores, in four jobs limited by fetching code. From one shared bank it is 1.04x to 1.50x |
| Native USB-OTG | **1,024 kB/s** | ESP32-S3 to a Linux PC, from memory, 5 of 5 captures complete. Compressed, that is 1.83 million samples per second |
| One ADC pin without a gap | **83,333 samples/s** | ESP32-S3, 10 minutes, 49,999,360 samples and none lost ¹ |

¹ With the build before the current one. [All results, with their conditions](docs/BENCH_RESULTS.md).

## Build your own app

```bash
git clone https://github.com/Keven-Crick/esp-metal && cd esp-metal
bash scripts/new_app.sh ../my-app --chip s3 --template starter
make -C ../my-app
```

With [Espressif's compiler](docs/GETTING_STARTED.md) installed, that takes about 4 seconds and gives an image of about 4 KB. Then make `main.c` yours. This is a whole program:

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

**New to this?** [Getting started](docs/GETTING_STARTED.md) leads from a fresh Ubuntu computer to your program on a board, command by command.

## What is unlocked

* **Two cores that don't slow each other down.** On the classic ESP32, two cores that run code from the same SRAM bank keep waiting for each other. Put `EBM_SRAM0` in front of a C function, and it moves to a second bank. [How it works](docs/TOOLKIT_GUIDE.md#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank)
* **The vector unit of the ESP32-S3.** Call 128-bit SIMD code for graphics, filters, FFT and compression from plain C. [Kernels](docs/TOOLKIT_GUIDE.md#9-vector-dsp-kernels-on-the-esp32-s3-dsppie_kernelsh-apppie_dsp_bench)
* **Fast USB.** The second USB controller of the S3 runs without an SDK, and 0.7 to 0.8 seconds after a capture the serial port comes back by itself. On the normal port, sending 63 bytes per packet instead of 64 made an Arduino program 2.5 to 3.2 times as fast, up to 829 KB/s. [Measurements](docs/USB_THROUGHPUT.md)
* **DMA capture into PSRAM at 40 MHz x 8.** A burst begins in internal RAM and goes on in PSRAM. In 82 of 82 bursts, every pulse that was checked had the right width. The chip recorded its own timers: no external pin has been tested. [Results](docs/BENCH_RESULTS.md#zero-programmed-discard-40-mhz-x-8-xip--hybrid-sram-opi-psram-gdma-edma40_zero_discard-l3--l4)
* **The radio of the ESP32-C5.** It tunes from 2,096 to 2,826 MHz and from 4,730 to 6,364 MHz without Espressif's radio library in the image, and sends 250,000 samples per second with 8 bits, 480,000 with 4 bits or 1.92 million with 1 bit. Signals from outside have been shown at 17 frequencies from 2,120 to 2,600.55 MHz, and at 5,220 and 5,745 MHz. [Guide](docs/C5_RADIO.md)
* **The SX1262, far outside its data sheet.** On a Heltec WiFi LoRa 32 V4.3 it locks from 37 to 1,430 MHz and shows signal strength. It has not received an outside signal yet. [Evidence](docs/RF_EVIDENCE.md)
* **The ADC with its factory calibration.** One pin at up to 83,333 samples per second through DMA. Without the calibration value, 0 V would read about 1,960 of 4,095 on an S3. [Details](docs/TOOLKIT_GUIDE.md#3-interactive-usbuart-mcp-hardware-rpc--static-web-console-appmcp_rpc-hostmcp_serverpy-web)

Also here: GPIO, I2C, SPI, UART, I2S, RMT for LEDs and infrared, hardware crypto and random numbers. Not every chip has every part, so see the [module map](baremetal/PILLARS.md).

## Demos and developer tools built with the stack

The examples in these pages are recorded or computed, and each says which. To connect a board, use Chrome on a computer. The pages also work offline: unpack `esp-metal-web.zip` from the [release](https://github.com/Keven-Crick/esp-metal/releases/tag/v0.1.0).

### USB oscilloscope

Turn a spare XIAO ESP32-S3 into a probe for slow signals, such as sensors, servos and audio. Chrome loads the program into its RAM, measures up to 83,333 times per second and marks pulses that are too long or too short. Press **Give the board back**, and the board's own firmware runs again. **[Open it](https://keven-crick.github.io/esp-metal/web/index.html)** | [Guide](docs/BROWSER_SCOPE.md)

[![The oscilloscope page marks the one pulse that is too long](docs/images/browser-scope.png)](https://keven-crick.github.io/esp-metal/web/index.html)

### SDR and waterfall

See live what a XIAO ESP32-C5 receives, or look through recorded sweeps of an SX1262. [sdr_bridge.py](host/sdr_bridge.py) passes the samples of the C5 on to programs that speak `rtl_tcp`. **[Open it](https://keven-crick.github.io/esp-metal/web/sdr.html)** | [Guide](docs/C5_RADIO.md#the-live-receiver)

[![Spectrum and waterfall around 5,280 MHz, recorded with an ESP32-C5](docs/images/sdr-waterfall.png)](https://keven-crick.github.io/esp-metal/web/sdr.html)

### Logic analyzer

Open recorded bursts of eight channels at 40 MHz. The page measures every pulse, reads SPI, I2C and UART, and exports `.vcd` files. It does not record by itself. **[Open it](https://keven-crick.github.io/esp-metal/web/logic.html)**

[![Eight channels on the logic analyzer page, recorded at 40 MHz](docs/images/logic-analyzer.png)](https://keven-crick.github.io/esp-metal/web/logic.html)

### MCP server for AI agents

Ask Claude, Cursor or Codex: *"My sensor doesn't answer. Scan the I2C bus, look at the signal on the pin and tell me what's wrong."* With an ESP32-S3, an ESP32-C3 or a classic ESP32 on USB, the agent can do that. It can also build your program, load it into RAM, set pins and PWM, and take captures.

The server announces only three tools, about 403 tokens. It writes to flash only with a verified backup and a confirmation. While it loads a board, it keeps other programs off the port: in our test, all 754,788 attempts were refused. So it also works next to [Hardwire](https://github.com/Keven-Crick/hardwire), which plans the wiring. **[Set it up](docs/MCP.md)**

### An experiment

[RF sensing](https://keven-crick.github.io/esp-metal/web/sense.html) looks for motion and breathing in a signal. It has only seen computed signals, never a real room.

## What it runs on

| Chip | Tested on | Images that ran on a board |
|---|---|---:|
| **ESP32-S3** | Seeed XIAO ESP32-S3, Heltec WiFi LoRa 32 V4.3 | 37 of 39 |
| **ESP32-C3** | An ESP32-C3 board | 24 of 24 |
| **ESP32** (classic) | Two boards, one of them an ESP-WROOM-32 | 16 of 16 |
| **ESP32-C5** | Seeed XIAO ESP32-C5 | 11 of 11 |
| **ESP32-C6** | None yet, it only builds | 0 of 10 |
| **ESP32-P4** | None yet, it only builds | 0 of 4 |

That makes 104 images from 28 programs. Building them twice gives the same bytes. [PROVENANCE.md](docs/PROVENANCE.md) lists each one by its SHA-256 and says whether exactly that file has run. The two S3 images that have not are for an AMOLED board. They ran in the build before.

## Good to know before you start

* **Computers:** we use Linux, and Chrome for the browser tools. Nobody has connected a board from Windows or macOS, or with Edge, yet.
* **One bench:** most results come from a single board of each kind. Nobody else has repeated them yet.
* **Power cuts:** programs started from flash after hard resets. The current images have not been through a real power cut yet.
* **Oscilloscope:** 0 to 3.3 V only, or the chip can break. It shows raw ADC values, no volts. So far it has only measured the chip's own test signal, none from outside.
* **Screen and sound:** both were checked through registers, DMA and checksums. Nobody has looked at the picture or listened to the synthesizer yet.
* **ESP32-C5 radio, what came in:** from its recordings, a PC decoded LTE on 8 carriers, 5G on 3, and Bluetooth and 2.4 GHz Wi-Fi on 3 channels each, all with right checksums. At 5 GHz, the beacons of two Wi-Fi access points are confirmed. This was one board at one place, and the decoding scripts are not in this repo.
* **ESP32-C5 radio, its limits:** being able to tune to a frequency doesn't show that anything can be received there. Signals from outside are confirmed only at the frequencies in the [guide](docs/C5_RADIO.md). Below 2,096 MHz and between its two ranges, we have received nothing in any setup that we tried, and none of 13,385 register settings changed that. It only receives: the driver refuses to switch the transmitter on. That is a check inside the chip, not a measurement of its spectrum.
* **Programs for `rtl_tcp`:** `rtl_433` has recorded through the bridge. SDR++ and GQRX have not been tried.
* **Before you flash:** back up the board, and don't use one with secure boot or flash encryption. [Some programs overwrite the PSRAM](baremetal/README.md#two-deployments-one-core), and the Heltec's own firmware [transmits by itself](docs/RF_EVIDENCE.md#transmit-protection). Read [safety and radio law](DISCLAIMER.md).

## Documentation

* **Start:** [Getting started](docs/GETTING_STARTED.md), [short reference, also for AI agents](SKILL.md), [safety](DISCLAIMER.md)
* **Build:** [toolkit guide](docs/TOOLKIT_GUIDE.md), [all programs](baremetal/README.md), [module map](baremetal/PILLARS.md), [C99 libraries](docs/LIBRARY_API.md), [register sources](docs/TRM_ZERO_SDK_ANCHORS.md)
* **Tools:** [oscilloscope](docs/BROWSER_SCOPE.md), [MCP server](docs/MCP.md), [scripts for the bench](bench/README.md), [board files](boards/)
* **Measurements:** [bench results](docs/BENCH_RESULTS.md), [USB throughput](docs/USB_THROUGHPUT.md), [capture timing](docs/CAPTURE_TIMING.md), [every image by hash](docs/PROVENANCE.md), [external wiring](docs/EXTERNAL_BENCH_WIRING.md)
* **Radio:** [ESP32-C5 receiver](docs/C5_RADIO.md), [what the radio measurements show](docs/RF_EVIDENCE.md), [timing of received packets](docs/RX_MAC_TIMESTAMPING_RESEARCH.md)

<details>
<summary>Run the tests, or bring a board port</summary>

These need no board. The first runs the checks on the PC, with CMake, a C and a C++ compiler and Python 3. The second builds all 104 images twice and compares them:

```bash
make check
```

```bash
(cd baremetal && bash tools/matrix_all.sh)
```

The browser tools have their own tests in `tests/*.mjs`. They need Node 22 and Chrome, and some also both Espressif compilers. `tests/board_web.mjs` is the one that uses a real board.

The C99 libraries can also go into firmware of your own with CMake. For that, `ports/esp32s3/CMakeLists.txt` has to define `add_executable(firmware ...)` with start-up code, program and linker script for your board. Use esptool 5, and leave `CHIP` out to build all seven ports:

```bash
make release CHIP=esp32s3 BOARD=ports
```

</details>

## License and credits

[MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), as you prefer. Files written after ESP-IDF, and all files that drive the radio of the ESP32-C5, are under Apache-2.0 only and say so in their first line. The RP2350 tool keeps its MIT notices.

**Where the ESP32-C5 radio driver comes from:** Espressif does not document this radio. `baremetal/c5/rf_rx.c` was worked out by analyzing Espressif's library `libphy.a`, which is under Apache-2.0: [esp-phy-lib](https://github.com/espressif/esp-phy-lib) at commit `5695f4f3`, SHA-256 `dbf33c41...`. The library itself is not in this repo, not linked and not needed. [What came from where](docs/C5_RADIO.md#where-the-driver-comes-from)

**Earlier work:** [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) by ESPARGOS received raw I/Q on ESP32 chips before this project. It supports many more of them, at up to 80 million samples per second. For bare metal, look at [cpq/mdk](https://github.com/cpq/mdk), [Baremetal_esp32s3_nosdk](https://github.com/Chalandi/Baremetal_esp32s3_nosdk) and, in Rust, [esp-hal](https://github.com/esp-rs/esp-hal). For instruments, look at [ok-home/logic_analyzer](https://github.com/ok-home/logic_analyzer) and [esp-scope](https://github.com/MatAtBread/esp-scope). [More related work](docs/STAGE0_FRONTIER.md)

Made by Keven Crick.
