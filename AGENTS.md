# esp-metal, for coding agents

C99 and assembly to reuse in the ESP32 firmware you write for your user: no Arduino, ESP-IDF, RTOS, libc, libgcc or ROM calls.

Run commands from this folder. `python3 scripts/doctor.py` says what is missing. `--install-toolchain` gets the compiler.

## 1. Look it up

* **With the [MCP server](#mcp-tools-for-a-real-board):** `find()` with your task in words, or `find("driver:gpio chip:s3")`.
* **Without it:** [what is ready to call](docs/DEVELOPER_CAPABILITIES.md), what is only in a demo, and what is missing. If your user needs one of the last two, say so first.
* **Read a part's header, not its `.c`.** [ebm.h](baremetal/core/ebm.h) has what every program can call.

## 2. Start a project

```bash
bash scripts/new_app.sh ../my-app --chip s3 --template starter --drivers adc,pwm && make -s -C ../my-app info
```

* **Templates:** `starter` (all but P4), `synth_audio` (S3, C3, ESP32), `dualcore_sram0` (ESP32), `game_2d`, `gfx_display`, `pie_stream` (S3).
* **Drivers:** named as in `find()`. It refuses two for the same hardware.
* **Write `../my-app/main.c`.** `info` builds it and prints path and SHA-256.

## 3. Check it, from RAM first

`../my-app/README.md` has your chip's commands. `python3 bench/run_image.py "$PORT" IMAGE` loads into RAM, then your script can read the port. A reset brings the board's own firmware back. **Write flash only if your user wants it, after [a backup](SKILL.md#backup-first).** Never write a `_ram.bin` to flash.

| `CHIP` | `esptool --chip` | Flash offset | Has run on a board |
|---|---|---|---|
| `s3` | `esp32s3` | `0x0` | Yes |
| `c3` | `esp32c3` | `0x0` | Yes |
| `esp32` | `esp32` | `0x1000` | Yes |
| `c5` | `esp32c5` | `0x2000` | Yes |
| `c6` | `esp32c6` | `0x0` | No |
| `p4` | `esp32p4` | `0x2000` | No |

## Traps

* **No C library:** `printf`, `malloc`, `memcpy`, 64-bit or `float` division, `double`, any `float` on the C3 and some large struct copies don't link. Use 32-bit integers and loops.
* **Memory:** 64 KiB for code. Data and stacks: 128 KiB on S3 and C5, 104 on classic ESP32, 64 on C3. [Flash images get less](docs/DEVELOPER_CAPABILITIES.md#limits-of-every-program).
* **No Wi-Fi, Bluetooth, files or sleep:** take ESP-IDF or Arduino.
* **Printing:** nothing appears before `send_log()`. After it, each byte that nobody reads costs 0.2 s on S3 and C3. Without a PC, leave it out and print only if `can_print()` returns 1.
* **USB Serial/JTAG:** at most 63 bytes per packet. A full one of 64 [can delay the next](docs/USB_THROUGHPUT.md#is-63-bytes-ever-slower).
* **Timer TG0/T0** serves `ebm_irq.h`, `irq_start()`, `radio/rx_timing.h` and the classic ESP32's DAC: use only one.
* **ADC:** above 83,333 samples per second, S3 and C3 can repeat or skip some without an error. [ebm_adc.h](baremetal/drivers/ebm_adc.h) stays below.
* **S3, from RAM:** GPIO38 to 40 start as outputs. To read one, see `gpio_hal.h`.
* **S3 with 8 MiB of PSRAM:** `ebm_opi_safe_handoff()` before you stop, or other firmware can fail until a power-off.
* **Classic ESP32:** two busy cores wait for each other if their code shares a memory bank: use [EBM_SRAM0](baremetal/core/split_bank.h). GPIO26, GPIO33 and others ignore the pull-up of `gpio_hal.h`: use a resistor.
* **A C5 that no longer starts from flash** has a [stuck bus](bench/README.md#when-an-esp32-c5-stops-starting-from-flash): `esptool --chip esp32c5 --port "$PORT" --no-stub --after watchdog-reset read-mac`
* **A [Heltec V4.3](boards/heltec_wifi_lora_32_v4_3_s3r2.json) transmits by itself** near 868 MHz, licensed in the US, when its own firmware starts. Keep `APP=heltec_park` in its flash.
* **Radios only receive, and tuning isn't receiving.** [ebm_radio.h](docs/RADIO.md) gives raw I/Q on S3, C6 and C5, only from RAM. That page and [the C5's](docs/C5_RADIO.md) say where something came in. The [SX1262](docs/RF_EVIDENCE.md) locks from 37 to 1,430 MHz and has received nothing yet.
* **Levels:** L2 is only built, L3 ran from RAM, L4 started from flash after two or more resets, L5 on two boards. Each belongs to [one exact file](docs/PROVENANCE.md). Yours starts at L2.

## MCP tools for a real board

```bash
claude mcp add esp-metal -- python3 -B "$PWD/host/mcp_server.py"
```

[Codex, Cursor and others](docs/MCP.md#10-line-client-setup). `board_status()` lists boards, `run()` builds, loads, backs up, flashes and measures. Its `esp_*` tools need `mcp_rpc` on the board (S3, C3, ESP32). Ask your user before `firmware_flash`, and if a port is `device_busy`: never stop the program that has it.

For parts and wiring, also attach [Hardwire](https://github.com/Keven-Crick/hardwire).

## If you change esp-metal itself

`make check` and `(cd baremetal && bash tools/matrix_all.sh)` need no board. Keep each license line: code after ESP-IDF and files with registers of a chip's radio are Apache-2.0 only. `baremetal/c5/rf_rx.c` comes from analyzing Espressif's `libphy.a`, and `baremetal/radio` has values from it: say so when you describe them.
