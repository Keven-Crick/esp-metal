---
name: esp-metal
description: Build freestanding ESP32 flash firmware, RAM instruments, USB MCP RPC, and full-silicon toolkit apps; verify captures offline.
---
# esp-metal

**Read [AGENTS.md](AGENTS.md) first.** It says how to look a part up, start a project and check it from RAM, and it has the flash offsets and the traps. This page only adds how to back up, flash and restore a board.

## Backup first

Use one isolated board of the right chip, with a working reset and without secure boot or flash encryption. Read [safety](DISCLAIMER.md), and stop at any mismatch.

* `PORT`: its path in `/dev/serial/by-id/` or `/dev/serial/by-path/`
* `CHIP`: `esp32s3`, `esp32c3`, `esp32c5` or `esp32`
* `MAC`: what `esptool --port "$PORT" read-mac` prints for this board
* `BACKUP`: a new private folder outside this repo
* `XDG_RUNTIME_DIR`: a desktop login sets it. Elsewhere, name a private folder

```bash
bash scripts/bench_backup_flash.sh backup "$PORT" "$CHIP" "$MAC" "$BACKUP"
```

## Write flash

Only after the backup: it reads the flash twice and ends with three lines saying `OK`. Writing replaces the boot data, so chip, offset and file have to match. Never write a `_ram.bin`. Keep the `&&`: after a failed build, an older image can still be there and would be written instead.

```bash
make -C baremetal CHIP=s3 APP=starter TARGET=flash &&
  esptool --chip esp32s3 --port "$PORT" --no-stub write-flash 0x0 baremetal/build/ebm_s3_starter_flash.bin
```

* **Other chips:** names and offsets are in [AGENTS.md](AGENTS.md). For the C5, leave `--no-stub` out, as in our test with esptool 4.12.0.
* **Then** release BOOT and reset the board. The starter prints `uptime_ms` once per second, in hexadecimal. The C5's `bringup` waits for an ASCII `G`.

## Restore

**Never restore a Heltec V4.3, not even without a reset afterwards:** its own firmware [transmits as soon as it starts](docs/RF_EVIDENCE.md#transmit-protection). Leave `heltec_park` in its flash.

```bash
bash scripts/bench_backup_flash.sh restore "$PORT" "$CHIP" "$MAC" "$BACKUP"
```

Reset the board afterwards.

## The programs in this repo

[All of them](baremetal/README.md), with their chips, how they start and which ones overwrite the PSRAM. `python3 -B host/bench.py verify capture.ebm1` checks what they recorded. Before you cite a result, compare the image's SHA-256 with [the list](docs/PROVENANCE.md).
