<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Gated USB MCP Server (`host/mcp_server.py`)

Keven Crick. Pure Python standard-library Model Context Protocol (MCP, JSON-RPC 2.0 over `stdio`) server for zero-SDK ESP32 bench instruments, `EBM1` waveform captures, and reproducible firmware builds. Zero external pip dependencies on POSIX, lazy `<100 ms` startup, and strict `stdout` framing purity.

## 10-Line Client Setup

Add the server to Claude Desktop (`claude_desktop_config.json`), Cursor (`.cursor/mcp.json`), Claude Code, Codex, or generic stdio MCP clients:

```json
{
  "mcpServers": {
    "esp-metal": {
      "command": "python3",
      "args": ["-B", "/path/to/esp-metal/host/mcp_server.py"]
    }
  }
}
```

Pass `"--port", "/dev/serial/by-id/..."` in `args` only if you want a fixed default board; otherwise omit `--port` and select boards dynamically by `/dev/serial/by-id/...` or `/dev/serial/by-path/...` (on macOS `/dev/cu.*`) after calling `board_status()`.

- **Claude Code CLI:** `claude mcp add esp-metal -- python3 -B /path/to/esp-metal/host/mcp_server.py`
- **Codex CLI (`~/.codex/config.toml`):** `[mcp_servers.esp-metal]` with `command = "python3"` and `args = ["-B", "/path/to/esp-metal/host/mcp_server.py"]`
- **Generic stdio MCP clients:** point the stdio transport at `python3 -B host/mcp_server.py`

**Without a checkout,** [uv](https://docs.astral.sh/uv/) gets the server and starts it:

```sh
claude mcp add esp-metal -- uvx --with 'esptool>=5,<6' --from git+https://github.com/Keven-Crick/esp-metal esp-metal-mcp
```

In other clients, `command` is `uvx`, and the rest goes into `args`. This has all drivers and the list of tested images, but no templates. So if you want a program of your own, `find()` tells your agent to clone this project first.

Either way, building needs GNU Make and Espressif's compiler on the `PATH`. Loading needs esptool 5 in the Python that runs the server: `--with` adds it here, and in a checkout you install it yourself. [doctor.py](../scripts/doctor.py) says what is missing.

## Supported Computers and ESP32 Chips

| Computer | `find()` | `board_status()` | `firmware_build` | Tools that open a board |
|---|---|---|---|---|
| **Linux on x86-64** | Tested | Tested | Tested | **Tested on real boards** |
| **Linux on 64-bit Arm** | Tested | Not tried with a board yet | Tested ¹ | Not tried yet |
| **macOS on Apple silicon** | Tested | Tested ² | Tested ¹ | Not tried yet |
| **macOS on Intel** | Not tried yet | Not tried yet | Not tried yet. [doctor.py](../scripts/doctor.py) can get the compiler | Not tried yet |
| **Windows** | Not tried yet. Needs only Python | Sees no ports, and says so | Not tried yet. Only in WSL2 | Not tried yet. Only in WSL2, with [usbipd-win](https://learn.microsoft.com/windows/wsl/connect-usb) |

¹ All 104 images come out bit for bit as on x86-64.

² On a MacBook Air with macOS 26.6, it found a board without opening its port. macOS doesn't tell who has a port, so `lock_state` is `"unknown"` there, and the USB IDs are missing. If another program has locked the port, the tool that opens it returns `device_busy`.

| Chip | `firmware_build` | Has run on a board | `esp_*` tools |
|---|---|---|---|
| **ESP32-S3, ESP32-C3, ESP32** | Yes | Yes | Yes |
| **ESP32-C5** | Yes | Yes. The programs that receive run only from RAM | No |
| **ESP32-C6** | Yes | Only from RAM: 1 of the 10 listed images, and two [radio programs](RADIO.md#on-a-board) | Built, but never run |
| **ESP32-P4** | Yes | No | Built, but never run |
| **ESP32-S2, C2, C61, H2** | No | No | No |

There is no stack for Wi-Fi, Bluetooth or TCP/IP. Boards with secure boot or flash encryption are not supported.

## Static 3-Tool `tools/list` (`find` + `run` + `board_status`)

To avoid `tools/list` token bloat and preserve warm LLM prompt-prefix caching, the server exposes **only 3 static top-level tools** (`~1.6 KB` raw JSON, `~400` tokens) and **never mutates `tools/list` mid-session**:

| Tool | Purpose |
|---|---|
| `board_status(port?)` | Read-only serial inventory (`/dev/serial/by-id`, `/dev/serial/by-path`, sysfs VID/PID/serial, `/proc/locks` lock state; on macOS the USB serial ports in `/dev/cu.*`). Never opens or resets any port. |
| `find(query, category?, detail?)` | Instant BM25 + typed-prefix search (`verb:`, `chip:`, `app:`, `driver:`, `guide:`) returning tool descriptions, flat schemas, workflow guides, and [reusable C parts with their quirks](#before-you-write-code-reusable-c-parts-chip-quirks-and-gaps) in 1 round-trip. |
| `run(name, arguments)` | Executes any gated tool by exact name with strict server-side validation (`additionalProperties: false`, zero fuzzy coercion, reserved `id`/`op` rejection) and `<=24 KiB` bounded output. |

### Typical 3-Step Session

1. `board_status()` -> locate stable `/dev/serial/by-id/...` port and confirm `lock_state: "free"` (on macOS `/dev/cu.*` and `"unknown"`).
2. `find(query="chip:s3 verb:capture")` -> inspect `esp_scope` + `capture_*` flat schemas and the `scope-capture` guide in one call.
3. `run(name="esp_scope", arguments={"port": "/dev/serial/by-id/...", "ch": 0, "rate_hz": 50000, "n": 256})` -> returns a compact `capture_id` handle and summary stats (never dumps raw waveform arrays inline).

## Before You Write Code: Reusable C Parts, Chip Quirks and Gaps

`find()` also knows what a new program can build on. Give it the task in words, or a prefix:

| Ask | Answer |
|---|---|
| `find("continuous sensor data esp32 s3 filtering send to computer")` | The parts for the job, such as the ADC, the FIR filter and the lossless capture over USB, and what a project needs to use them together |
| `find("chip:s3 driver:adc driver:pwm")`, or shorter `find("chip:s3 driver:adc pwm")` | Exactly these parts, with one set of lines for the `Makefile` |
| `find("driver:i2c")`, `find("driver:capture-stream")` | The parts with that name, tag or header |
| `find("chip:c6 driver:radio")` | The receiver inside the chip, with the files that it needs there. They are not the same on the S3, C6 and C5 |
| `find("chip:c5 quirks")` | The chip: flash offset, memory, how many images have run on it, its traps, those of its boards in [boards/](../boards/), and the parts that it doesn't have |
| `find("chip:c5")` | The same, and a list of the parts that it has |
| `find("save high score deep sleep")` | What is missing in this project, and what to do instead |
| `find("all", category="capability")` | All parts, demos and gaps in one short list |

Answers are short, because an agent pays for every character: about 1,300 for one part, and rarely more than 3,500 for several. What a card in `capabilities` says:

* **`inc`, `src` and `api`:** the headers to include, the files to link as the `Makefile` in `baremetal/` sees them, and the functions that most programs need, as they are in the header. If the files are not the same on each chip, `src` says so until you name yours.
* **`quirk`:** what you have to know to call them: units, limits, traps.
* **`measured`:** the main numbers, such as samples per second or CPU time.
* **`self_contained`:** the card is enough to call the part. There is no need to open a `.c` file.
* **`chips`:** the evidence on each chip, from `L2` (only built) to `L5` (two boards). Never carry it over to another chip. `not_on` marks a part that your chip doesn't have.
* **`status`:** a card without it is ready to call. `demo_only` runs inside a program or a self-test of this project, and `missing` says what you would have to write first. `not_implemented` isn't there at all, so tell your user before you start.

`detail="full"` adds more functions, what the part takes for itself (`claims`), more limits, all measurements with their conditions, an example with its size, and a template that already has the part in it. Other parts that fit are only named in `more_capabilities`, and so are one guide and the tools for the same thing. `find("driver:<id>")`, `find("esp_scope")` and `find("guide:scope-capture")` open them.

### Several Parts in One Program

If you ask with `driver:`, or if at least one part is ready, the answer also has `compose`: `includes`, `extra_src` and `extra_inc` for all of them together, each file once. `extra_inc` also has the flags that a part needs, such as `-DEBM_PROBE`. **Check two fields before you build:**

* **`ok`:** there are parts in `resolved`, and they go together.
* **`complete`:** nothing that you asked for is missing. If it's `false`, `unresolved` has the names that are unknown or unclear, that your chip doesn't have, or that are only a demo. `warnings` says why. So `driver:adc driver:pwmm` gives you the ADC with `ok: true`, but `complete: false`.

**If you know the names, use `driver:`.** Then each of them is in `resolved` or in `unresolved`, whatever else you write:

* **A word that is the name of a part counts, too:** `driver:adc pwm` gives you both.
* **Other words can only tell what an unclear name means:** `driver:psram octal` is the `opi-psram`. If they fit another part as well, `warnings` and `more_capabilities` name it, but it isn't added.

**Without `driver:`,** `find()` works out from your words what you need, and skips those that it doesn't know. You get four cards at most. If you need more parts, they are in `unresolved`, and `warnings` has the question that gets all of them.

The `hint` has the two commands that make a project with them and build it: [new_app.sh](../scripts/new_app.sh) `--drivers` writes these lines for you. In a project that you already have, they go into its `Makefile`. Two parts can want the same hardware:

| Hardware | Examples | In the answer |
|---|---|---|
| Only one driver can have it | a timer, SPI2, the USB port | `ok` is `false`, with an entry in `conflicts`. There is nothing to build |
| There are several of it, so each part needs its own | DMA channels, PWM channels, pins | a sentence in `warnings` |
| Parts share it, because they use the same driver | the I2C bus, a display | nothing |

`warnings` also names parts that your chip doesn't have, that are only a demo, or that only work from RAM.

Scripts get the same from the command line:

```sh
python3 host/mcp_catalog.py compose --chip s3 --drivers adc,pwm --json
```

This prints one JSON object with `ok`, `chip`, `drivers`, `includes`, `extra_src`, `extra_inc`, `conflicts`, `warnings` and `errors`. The exit status is 0 if the drivers go together, and 2 if there is a conflict, a name is unknown, or a driver isn't ready for this chip. There are no partial results here, so `complete`, `resolved` and `unresolved` are only in the answers of `find()`. With `--template game_2d`, the drivers of that template count as well.

The entries are in [mcp_catalog.py](../host/mcp_catalog.py), written by hand from the headers and from the pages in this folder. If you change one of those, change the entry, too. Nothing of this is in `tools/list`, so it costs no tokens until an agent asks.

## Gated Tool Suite

### Live Bench Hardware RPC (`category: "rpc"`)

Requires `APP=mcp_rpc` running on the target (`ESP32-S3`, `ESP32-C3` or classic `ESP32`; the images for `ESP32-C6` and `ESP32-P4` are built but have never run on a board):

- `esp_identify` (alias `esp_whoami`): canonical `WHO1` silicon descriptor, flash size, USB mode, uptime, and live `TSENS`.
- `esp_temp`: live on-die `TSENS` code and thermal interlock status.
- `esp_gpio`: configure/read/drive safe GPIO pins (USB, flash, UART0, and strapping pins blocked on silicon).
- `esp_pwm`: hardware LEDC PWM (`freq_hz=0` stops PWM) with 2 ms live pad edge readback.
- `esp_adc`: hardware SAR ADC1 burst (`1..64` samples, raw 12-bit codes, not calibrated volts).
- `esp_i2c_scan`: hardware `I2C0` 9-clock bus recovery + 7-bit scan (`0x08..0x77`).
- `esp_scope`: hardware SAR ADC + GDMA oscilloscope (`64..4,096` samples, `10,000..83,333 Hz`, timer divider `>= 30` at `2.5 MHz`). The upper rate is Espressif's documented `SOC_ADC_SAMPLE_FREQ_THRES_HIGH` limit for continuous mode; above it, real S3/C3 hardware silently duplicates or drops samples. Reports both requested `rate_hz` and true `actual_rate_hz` (`timer_hz / timer_div`), verifies `EBM1` CRC-32C fail-closed, and stores the raw stream under a `capture_id`.

Direct `tools/call` for registered gated tool names remains accepted so existing bench scripts such as `bench/rpc_check.py` continue to work unmodified while `tools/list` stays strictly at 3 tools.

### Capture-Handle Artifact Store (`category: "capture"`)

Verified `EBM1` captures live in `~/.cache/esp-metal/captures/` (override with `ESP32_MCP_CAPTURE_DIR` or `--capture-dir`), LRU-bounded to **50 captures / 256 MiB**:

- `capture_list(limit?)`: list capture handles and cache usage.
- `capture_summary(capture_id, threshold?)`: min, max, mean, std_dev, `vpp_codes`, rising/falling edge count, estimated frequency, duty cycle, and narrow-glitch scan.
- `capture_slice(capture_id, start_sample, count, max_points=200)`: exact sample window when `<= max_points`, or spike-preserving `[index, min, max]` envelope for larger windows.
- `capture_verify(capture_id?, file_path?)`: strict `host/ebm_stream.py` CRC-32C, sequence, and zero-drop close conservation check.
- `capture_export_vcd(capture_id, out_path?, threshold?, include_bits=true)`: standard IEEE 1364 `.vcd` export (`dig` + `adc[11:0]`) for GTKWave or PulseView.

Any `run` result exceeding **24 KiB UTF-8** is automatically spilled to a tracked JSON file in the capture directory and returned with `truncated: true`, `file_path`, `sha256`, and a bounded `head`.

### Firmware Catalog, Build & Safe Lifecycle (`category: "firmware"`)

- `firmware_catalog(chip?, app?, target?)`: parses the current image hashes, their levels from `L2` to `L5`, flash offsets, and footprints directly from `docs/PROVENANCE.md` and `docs/BENCH_RESULTS.md`. Without any of the three it gives an overview of the levels. `buildable_without_listed_hash` names the apps that can be built but have no hash in that list.
- `firmware_build(chip, app, target, reproducible?, out_dir?)`: invokes `make -C baremetal ...` (optional 2x independent build `cmp=0` check across `.elf`, `.bin`, `.json`). The ESP32-P4 has `starter` and `mcp_rpc`. `otg_stream` for the S3 and the [receiver](C5_RADIO.md) for the C5 (`live_sdr`, `rf_rx`, `c5_iq_probe`) only run from RAM; `target="flash"` is refused.
- `firmware_build(project_dir, target)`: builds a project of your own, as [new_app.sh](../scripts/new_app.sh) makes them, with the `Makefile` in that folder. Give the full path, because a relative one starts in the folder where the server was started. The answer has `binary_path`, `bytes`, `sha256`, `chip`, `target` and `rom_calls`, and for a RAM image also the call that loads it, in `next`. If the compiler finds mistakes, `detail` has its lines. A folder whose `Makefile` doesn't set `EBM_ROOT` is refused, but that is no protection: `make` runs whatever the `Makefile` says, so only build projects that you trust.
- `firmware_load_ram(port, bin_path, chip, mac?, baud?)`: loads an image into RAM and lets it run, with `0` flash writes. Afterwards the port is free for your own script, and `port_is_free` in the answer says how to open it. From a shell: `python3 bench/run_image.py "$PORT" IMAGE.bin`. `otg_stream` then takes the serial port away: it disappears about 2 s after the start and is back about 15 s later at the latest. The answer says so in `port_goes_away`.
- `firmware_backup_flash(port, chip, out_path, mac?, baud?)`: 2x full-flash readback verifying byte-for-byte `cmp=0` + `.sha256` sidecar.
- `firmware_flash(port, bin_path, chip, backup_sha256, confirm_flash, ...)`: protected by a hard server-side `safety_gate` requiring `confirm_flash === true` and a valid 64-hex `backup_sha256`, validating the 24-byte ESP ROM v2 header (`0xE9` magic, matching `chip_id`, checksum/SHA-256, and flash XIP layout), pre-verifying expected `mac` via sysfs + read-only `esptool read-mac` before `write-flash`, and refusing RAM-only images, wrong chip boot offsets, bare `ttyACM`/`ttyUSB` paths, and accidental Heltec V4.3 stock firmware restores (which auto-transmit LoRa near 868 MHz on boot; flash `APP=heltec_park` instead).

### Compact Workflow Guides (`find("guide:...")`)

Discoverable via `find("guide:all")` or `find("guide:<topic>")`:
`quickstart`, `wiring-safety`, `scope-capture`, `logic-vcd`, `dual-core-sram0`, `pie-simd`, `rf-safety`, `serial-coexistence`.

## Side-by-Side Coexistence With Sibling Hardware MCPs (e.g., Hardwire)

This server is designed to run alongside sibling hardware MCP servers such as [Hardwire](https://github.com/Keven-Crick/hardwire) on the same workstation with zero coupling and zero port collisions:

1. **Lazy init:** `initialize` and `tools/list` never open serial ports or touch locks (`<100 ms`).
2. **Read-only discovery:** `board_status()` inspects `/dev/serial/by-id`, `/dev/serial/by-path`, sysfs, and `/proc/locks`, or the names in `/dev/cu.*` on macOS, without opening any tty or toggling DTR/RTS.
3. **OS-level exclusivity:** On Linux and macOS, the server locks every port right after opening it, with `fcntl.flock(fd, LOCK_EX | LOCK_NB)` and then `ioctl(fd, TIOCEXCL)`, before it changes any setting. If another program has the port locked, the call fails at once with `code: "device_busy"` and, on Linux, the holder. On Linux, that also happens if another program already has the port open without a lock, as far as the server's user can see that program.
   - **RPC tools** keep the port open and locked until the server ends or a firmware tool needs the port.
   - **`firmware_load_ram`, `firmware_backup_flash` and `firmware_flash`** lock the port once for the whole call: before the chip's MAC is read, through every `esptool` run and the time between them, until `VMIN=1` is set at the end, also after an error or a timeout. `esptool` does not open the port itself. `bench/one_port_esptool.py --fd N` gives it copies of the server's locked descriptor.
   - **If the board leaves USB and comes back** during a call, the system drops the lock together with the old device. The port is then opened and locked again. Another program can be faster in that moment; the call then ends with `device_busy`.
   - `TIOCEXCL` does not stop root. A program that runs as root can still open the port, unless it respects `flock`.
4. **Clean teardown:** `atexit`, `SIGTERM`, and `SIGINT` handlers restore `VMIN=1` (`stty min 1` equivalent so Chrome/Web Serial keeps seeing the port), release `TIOCNXCL` and `flock`, and close all fds.
5. **Stdout purity:** `serve_stdio()` duplicates OS file descriptor `1` for private newline-delimited JSON-RPC framing and redirects both `sys.stdout` and fd `1` to `stderr`, so prints or subprocess noise never corrupt MCP frames.

## Structured Self-Healing Errors

Tool errors never emit raw Python tracebacks. Every refusal returns deterministic JSON with `ok: false` and a machine-readable `code`:

- `unknown_tool`: includes top-3 `did_you_mean` suggestions.
- `invalid_arguments`: includes `field`, `accepted_fields`, ready-to-retry `valid_shape`, and `hint`.
- `device_busy`: includes `port`, `realpath`, `holder` (PID/process when visible), and recovery hint.
- `safety_gate`: names the exact unmet safety precondition.
- `hardware_error`: reports CRC-32C / silicon / toolchain failures cleanly.
- `timeout`: includes `timeout_s` and `partial_progress`.
