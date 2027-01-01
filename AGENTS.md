# esp-metal, for coding agents

Reusable C99 and assembly for the ESP32 firmware that you write for your user: drivers, SIMD kernels, six templates, the quirks of each chip, and an MCP server with three tools for real boards. No Arduino, ESP-IDF runtime, RTOS, libc, libgcc or ROM calls. It has run on ESP32, S3, C3 and C5 boards, and the docs say which part on which chip. For C6 and P4 it only builds: no board has run it yet.

The loop is always the same: **look it up, start a project of its own, check it from RAM.** All commands here run from the root of this repo.

## 1. Look it up before you write it

* **[What is ready to call](docs/DEVELOPER_CAPABILITIES.md)** lists every part with its header, chips and evidence. It also says what exists only inside a demo, and what doesn't exist at all. If your user needs one of those, say so before you start.
* **[ebm.h](baremetal/core/ebm.h)** is what every program can call: text, time, temperature, keys from the PC.
* **With the [MCP server](#mcp-tools-for-a-real-board) attached,** call `board_status()`, then `find()` with your task in words, or with a prefix: `find("driver:gpio chip:s3")`, `find("guide:all")`.

## 2. Start a project of its own

```bash
bash scripts/new_app.sh ../my-app --chip s3 --template starter && make -C ../my-app
```

With [Espressif's compiler](docs/GETTING_STARTED.md) on the `PATH`, that takes about 4 seconds.

| Template | `--chip` | Begin with it for |
|---|---|---|
| `starter` | `s3`, `c3`, `esp32`, `c5`, `c6` | Everything that isn't below |
| `game_2d` | `s3` | Games, scrolling maps, touch |
| `gfx_display` | `s3` | Moving pictures on a QSPI or SPI display |
| `synth_audio` | `s3`, `c3`, `esp32` | Sound, through I2S or the DAC of the classic ESP32 |
| `dualcore_sram0` | `esp32` | Work for both cores |
| `pie_stream` | `s3` | SIMD, and samples to the PC without loss |

* **Your program is `../my-app/main.c`.** The core stays here: `EBM_ROOT` in the new Makefile points to this folder, so don't move it.
* **To add a driver,** put its source files into `EXTRA_SRC` and the folders of its headers into `EXTRA_INC`, both in `../my-app/Makefile`. For the ADC these are `EXTRA_SRC = drivers/ebm_adc.c` and `EXTRA_INC = -Idrivers`.
* **`../my-app/README.md` has the commands for your chip:** load, watch, back up, flash.

## 3. Check it, from RAM first

**The build checks itself.** It stops at a missing symbol, which is usually libc or libgcc, and at a call into the ROM. It can't see calls through a pointer that is read from memory.

**If you changed anything in this repo,** run the host tests with AddressSanitizer and UBSan. They need no board and take about half a minute:

```bash
make -C baremetal check
```

**Load it into RAM.** The flash stays as it is, and a reset brings the board's own firmware back. This needs esptool 5. `PORT` is the board's name in `/dev/serial/by-id/`, and `esptool --port "$PORT" read-mac` prints its `MAC`:

```bash
esptool --chip esp32s3 --port "$PORT" --no-stub --after no-reset load-ram ../my-app/build/ebm_s3_starter_ram.bin
```

**Write flash only if your user wants that, and only after a backup.** The script reads the whole flash twice and compares. Don't do it on a board with secure boot or flash encryption:

```bash
bash scripts/bench_backup_flash.sh backup "$PORT" esp32s3 "$MAC" ../my-app-backup
make -C ../my-app TARGET=flash
esptool --chip esp32s3 --port "$PORT" --no-stub write-flash 0x0 ../my-app/build/ebm_s3_starter_flash.bin
```

## Chips and flash offsets

| Chip | `CHIP` | `esptool --chip` | Flash image goes to | Has it run on a board? |
|---|---|---|---|---|
| ESP32-S3 | `s3` | `esp32s3` | `0x0` | Yes |
| ESP32-C3 | `c3` | `esp32c3` | `0x0` | Yes |
| ESP32 (classic) | `esp32` | `esp32` | `0x1000` | Yes |
| ESP32-C5 | `c5` | `esp32c5` | `0x2000` | Yes |
| ESP32-C6 | `c6` | `esp32c6` | `0x0` | No, it only builds |
| ESP32-P4 | `p4` | `esp32p4` | `0x2000` | No, it only builds |

Images are called `ebm_<CHIP>_<APP>_ram.bin` and `_flash.bin`. On the C5, the image of the starter is called `bringup`. **Never write a `_ram.bin` to flash.** The P4 has no template yet: `make -C baremetal CHIP=p4 APP=starter`.

## Traps, and what you can't assume

* **There is no C library.** No `printf`, `malloc` or `memcpy`. 64-bit division, `float` division, `double`, any `float` on the C3, and copying some large structs don't link (``undefined reference to `__udivdi3'``). Use 32-bit integers and loops.
* **Memory is small.** Code gets 64 KiB. Data and stacks share 128 KiB on the S3, 104 on the classic ESP32 and 64 on the C3. In flash, code and constants get 24 KiB together, 20 on the classic ESP32. `make TARGET=flash XIP_OFF=0xe000` makes that 56 and 52. [All limits](docs/DEVELOPER_CAPABILITIES.md#limits-of-every-program)
* **No Wi-Fi, no Bluetooth, no files, no sleep.** For those, take ESP-IDF or Arduino. [What is missing](docs/DEVELOPER_CAPABILITIES.md#not-there-at-all)
* **Printing can wait for the PC.** Nothing appears before `send_log()`, and after it every byte that nobody reads costs 0.2 s on S3 and C3. A program that has to go on without a PC leaves `send_log()` out and prints only when `can_print()` returns 1 (S3, C3, classic ESP32).
* **USB Serial/JTAG: at most 63 bytes per packet.** A full one of 64 can make the next one late. `text()` and `ebm_usb_write()` already keep to that. [Measurements](docs/USB_THROUGHPUT.md#is-63-bytes-ever-slower)
* **Two busy cores on the classic ESP32 wait for each other** if both run code from one memory bank. Put `EBM_SRAM0` in front of the second core's copy of the function. In four jobs limited by fetching code, two cores then were 1.98x to 2.00x as fast as one, instead of 1.04x to 1.50x. [How](docs/TOOLKIT_GUIDE.md#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank)
* **Three parts take the same timer:** `irq_start()`, `radio/rx_timing.h` and the DAC of the classic ESP32. Use one at a time.
* **The ADC fails quietly.** Above 83,333 samples per second, S3 and C3 can repeat or skip samples without an error. [ebm_adc.h](baremetal/drivers/ebm_adc.h) keeps below that and gives millivolts. The demos and the MCP server give raw codes, not volts. [What happened](docs/BENCH_RESULTS.md#what-happens-above-83333-samples-per-second)
* **S3 with 8 MiB of PSRAM:** call `ebm_opi_safe_handoff()` before you stop. Otherwise other firmware can fail until the power has been off.
* **Classic ESP32, pins such as GPIO26 and GPIO33** ignore the pull-up of `gpio_hal.h`. Use a resistor.
* **A C5 that no longer starts from flash** has a stuck bus inside. Any firmware can cause that. This brings it back ([why](bench/README.md#when-an-esp32-c5-stops-starting-from-flash)): `esptool --chip esp32c5 --port "$PORT" --no-stub --after watchdog-reset read-mac`
* **The Heltec WiFi LoRa 32 V4.3 transmits by itself** near 868 MHz as soon as its own firmware starts, and that band is licensed in the US. Keep `APP=heltec_park` in its flash instead. To receive only, hold GPIO5 and GPIO46 low. [Pins and traps](boards/heltec_wifi_lora_32_v4_3_s3r2.json)
* **Tuning isn't receiving.** The C5 tunes from 2,096 to 2,826 and from 4,730 to 6,364 MHz. Signals from outside are confirmed only at 17 frequencies from 2,120 to 2,600.55 MHz, and at 5,220 and 5,745 MHz. The SX1262 locks from 37 to 1,430 MHz and has received nothing from outside yet. Both only receive. [C5](docs/C5_RADIO.md), [SX1262](docs/RF_EVIDENCE.md)
* **A level belongs to one exact file.** L2 is only built, L3 has run from RAM, L4 has started from flash after at least two resets, L5 did so on two boards. Your program starts at L2, even if it is made of L4 parts. Never carry a level over to another chip, mode or build. [Every image by its SHA-256](docs/PROVENANCE.md)

## MCP tools for a real board

```bash
claude mcp add esp-metal -- python3 -B "$PWD/host/mcp_server.py"
```

[Codex, Cursor and others](docs/MCP.md#10-line-client-setup) work the same way. Start your agent where the compiler and the Python with esptool are on the `PATH`, because the server uses both.

* **`board_status()`** lists the boards and who holds their ports. It opens none.
* **`find(query)`** searches by task, chip or driver. It gives you the C parts that a program can call, each with its header, build command and traps. It also knows the traps of each chip, guides, and the arguments of each tool. [Examples](docs/MCP.md#before-you-write-code-reusable-c-parts-chip-quirks-and-gaps)
* **`run(name, arguments)`** builds, loads into RAM, backs up, flashes, sets pins and takes captures. `firmware_build` also says whether its image is one that has run on a board (`provenance_level`). `firmware_flash` wants the SHA-256 of a checked backup and `confirm_flash: true`, so ask your user first.
* **The `esp_*` tools need `mcp_rpc` on the board** (S3, C3 or classic ESP32). Build it with `firmware_build` and load it with `firmware_load_ram`.
* **`device_busy` means that another program has the port.** The server locks each port that it uses and never takes one away. Don't stop the other program, ask your user.
* **[Hardwire](https://github.com/Keven-Crick/hardwire)** plans the parts and the wiring. Attach it as a second MCP server if you need that. Each of the two also works alone.

## If you change esp-metal itself

* `make check` runs the tests that need neither a board nor a browser. `(cd baremetal && bash tools/matrix_all.sh)` builds all 104 images twice and compares them. An image whose bytes change is L2 again until it has run.
* Keep the license line of each file. Code written after ESP-IDF and all files that drive the radio of the C5 are under Apache-2.0 only. `baremetal/c5/rf_rx.c` was worked out by analyzing Espressif's `libphy.a`, so say that wherever you describe it.

**More:** [short reference](SKILL.md), [getting started](docs/GETTING_STARTED.md), [all programs](baremetal/README.md), [registers and start-up](docs/TRM_ZERO_SDK_ANCHORS.md), [bench results](docs/BENCH_RESULTS.md), [safety](DISCLAIMER.md)
