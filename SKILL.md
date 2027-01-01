---
name: esp-metal
description: Build freestanding ESP32 flash firmware, RAM instruments, USB MCP RPC, and full-silicon toolkit apps; verify captures offline.
---
# esp-metal

Use one zero-SDK, zero-RTOS, zero-libgcc C99/asm core (`baremetal/`) for permanent `TARGET=flash` firmware and non-destructive `TARGET=ram` load-ram apps. Start with the passive starter. RAM mode writes no flash but changes volatile hardware state.

New here? Read [AGENTS.md](AGENTS.md) first: how to look up what is ready, start a project of its own, check it, and which traps to avoid. With the [MCP server](docs/MCP.md) attached, `find()` searches tools, guides, C parts to call and chip quirks by task, chip or driver, for example `find("driver:gpio chip:s3")`, and `board_status()` shows the boards.

## Pick the profile

| Chip | Make CHIP | Flash offset | Best exact-hash evidence, not a rating for every image |
|---|---|---|---|
| ESP32-S3 | s3 | 0x0 | L5 `starter`, 17 L4 flash + 19 L3 RAM across 19 of 20 apps, `gfx_amoled18` is L2 |
| ESP32 LX6 | esp32 | 0x1000 | 8 L4 flash + 8 L3 RAM (`starter`, `instrument`, `dac_audio`, `mcp_rpc`, `accel_suite`, `split_bank`, `split_bank_bench`, `rf_sense`) |
| ESP32-C3 | c3 | 0x0 | 12 L4 flash + 12 L3 RAM across all 12 C3 apps |
| ESP32-C5 | c5 | 0x2000 | 4 L4 flash + 7 L3 RAM (`bringup`, `sdr_dsp_bench`, `rf_sense`, `rx_timing`, and only from RAM the [receiver](docs/C5_RADIO.md): `live_sdr`, `rf_rx`, `c5_iq_probe`) |
| ESP32-C6 | c6 | 0x0 | L2: `starter`, `mcp_rpc`, `sdr_dsp_bench`, `rf_sense` and `rx_timing` are built but never ran |
| ESP32-P4 | p4 | 0x2000 | L2: `starter` and `mcp_rpc` are built but never ran |
| ESP32-H2 | none | none | L2, library scaffolds only |

L0 proposed, L1 authored, L2 built, L3 one device from RAM or one flash boot, L4 repeated flash hard resets on one device, L5 multiple boards.
Never transfer a result across chips, modes or modified images. Exact hashes and levels for all 104 images are in `docs/PROVENANCE.md`.

## First build

[Getting started](docs/GETTING_STARTED.md) installs GNU Make, Python 3, esptool 5 and Espressif GCC `esp-14.4.0_20261030`, and puts your own program on a board. Run from the repo root on a writable copy.

```bash
make -C baremetal CHIP=s3 APP=starter TARGET=flash
```

Supported `APP` values (28 apps, 90 images, and 10 for the C6 and 4 for the P4): `starter`, `instrument`, `sci_instrument`, `edma40_zero_discard`, `gfx_bench`, `gfx_amoled18`, `audio_i2c`, `dac_audio`, `dsp_rmt`, `sec_bus`, `toolkit_stress`, `mcp_rpc`, `accel_suite`, `capture_stream`, `live_scope`, `otg_stream` (only `TARGET=ram`), `sx1262_rx`, `heltec_park`, `split_bank`, `split_bank_bench`, `pie_dsp_bench`, `sdr_dsp_bench`, `rf_sense`, `rx_timing`, and only for `c5` `bringup` and, with `TARGET=ram`, `live_sdr`, `rf_rx` and `c5_iq_probe`. [Which chip runs which app](baremetal/README.md). Check the matching `.json` in `baremetal/build/` for entry, offset, IRAM/DRAM/BSS bytes and full-file SHA-256.

## Backup first

Use only a single isolated matching development board with unrestricted ROM download and a working hardware reset.
Read [safety](DISCLAIMER.md). Do not use secure-boot or encrypted boards.
Set PORT to its unique Linux serial by-id or by-path node, MAC to its known identity and CHIP to `esp32s3`, `esp32c3`, `esp32c5` or `esp32`.
Use one private XDG_RUNTIME_DIR and a new private backup directory outside the repo. Stop on any mismatch.

```bash
bash scripts/bench_backup_flash.sh backup "$PORT" "$CHIP" "$MAC" "$BACKUP"
```

## Zero-SDK Flash

Only after the entire backup passes both reads and hashes, select **one** matching build below.
These replace boot data. Use esptool 5, preserve header values and verify the written range.

```bash
esptool --chip esp32s3 --port "$PORT" --no-stub write-flash 0x0 baremetal/build/ebm_s3_starter_flash.bin
```

```bash
esptool --chip esp32c3 --port "$PORT" --no-stub write-flash 0x0 baremetal/build/ebm_c3_starter_flash.bin
```

```bash
esptool --chip esp32 --port "$PORT" --no-stub write-flash 0x1000 baremetal/build/ebm_esp32_starter_flash.bin
```

For the C5 use `--chip esp32c5`, offset `0x2000` and `ebm_c5_bringup_flash.bin`. It was tested with esptool 4.12.0 `write_flash`, without `--no-stub`. If it does not start afterwards, its internal bus is stuck: run `read_mac` with `--no-stub --after watchdog_reset` ([why](bench/README.md#when-an-esp32-c5-stops-starting-from-flash)). The web console can load it too and prevents this. Press its Start button when `bringup` asks for `G`.
Release BOOT and hard reset. From the starter expect hexadecimal `uptime_ms` increments near 1000 decimal without sending a command.
Restore the original verified image to the same board when done, then reset. Exception: the Heltec V4.3 [transmits as soon as its own firmware starts](docs/RF_EVIDENCE.md#transmit-protection), so leave `heltec_park` in its flash.

```bash
bash scripts/bench_backup_flash.sh restore "$PORT" "$CHIP" "$MAC" "$BACKUP"
```

## Zero-SDK RAM, USB MCP & Web Console

After backup, leave test pins unloaded and keep the serial reader open across download.

```bash
make -C baremetal CHIP=esp32 APP=mcp_rpc TARGET=ram
esptool --chip esp32 --port "$PORT" --no-stub --after no-reset load-ram baremetal/build/ebm_esp32_mcp_rpc_ram.bin
python3 -B host/mcp_server.py --port "$PORT"
```

`instrument`, `sci_instrument`, `edma40_zero_discard` and the C5 `bringup` print `Send G to start`, wait for ASCII `G`, then need `0x06` after each packet (`capture_stream`, `live_scope`, `sdr_dsp_bench` and `live_sdr` need only `G`); `rf_sense` checks itself, then `G` starts live sensing; `mcp_rpc` speaks JSON lines over stdio via `host/mcp_server.py` (7 tools, protected pins enforced on silicon); other pillar apps stream `WHO1` and `EBM1` automatically. Open [web/index.html](web/index.html) in Chrome for the [oscilloscope](docs/BROWSER_SCOPE.md): **Try in RAM** loads it into a XIAO ESP32-S3, and recordings open without a board. Under **Advanced** it loads your own image and shows what the program prints (tested on a classic ESP32, a XIAO ESP32-S3, an ESP32-C3 and a XIAO ESP32-C5 from Chrome on Linux). Never write a RAM image to flash.

## Extend or verify

Write `baremetal/main.c`, call `send_log()` before you print, and build with `APP=hello MAIN=main.c`. `APP` names the image. Keep vectors, stacks, cache setup and PSRAM mode changes internal. Do not touch flash pins.
The web tests need Node 22, Chrome and both compilers. Neither command needs a board.

```bash
make check
node tests/test_web_slip_ebm1.mjs && node tests/shot_web.mjs
```

* [What you can build on](docs/DEVELOPER_CAPABILITIES.md): which drivers a new program can call, with header, chips and evidence, and what exists only inside a demo or not at all. `bash scripts/new_app.sh` without arguments lists the templates: game, display, synthesizer and three more.
* [Toolkit Guide](docs/TOOLKIT_GUIDE.md): full pillar map, zero-programmed-discard EDMA, QSPI/DAC, USB MCP vs ESP-Claw, and optional ELF workflow.
* [Library API](docs/LIBRARY_API.md): C99 and C++17 entry points, EBM1 and RX-only bridge.
* [Register anchors](docs/TRM_ZERO_SDK_ANCHORS.md): addresses, startup and download assumptions.
* [Live receiver on the ESP32-C5](docs/C5_RADIO.md): tunes 2096 to 2826 and 4730 to 6364 MHz, receive-only, in the browser or over rtl_tcp. [Radio evidence](docs/RF_EVIDENCE.md): what each receiver has and has not shown. Pins and traps in [boards/](boards/).
* [Bench results](docs/BENCH_RESULTS.md): 104-image footprints, SRAM vs PSRAM vs QSPI wire FPS, 3-chip MCP latencies, and limits.
* [Provenance](docs/PROVENANCE.md): match the exact SHA-256 hash before citing any run.
* `targets/<chip>.json`: capabilities of the C99 libraries, not of these images, by esptool name, e.g. [S3](targets/esp32s3.json).
