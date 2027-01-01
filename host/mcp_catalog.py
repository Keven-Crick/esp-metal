# SPDX-License-Identifier: MIT OR Apache-2.0
"""Single-source-of-truth gated tool registry, strict schema validator, BM25+prefix search,
live repository firmware catalog reader, and compact workflow guides."""

from __future__ import annotations

import difflib
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any

SERVER_INSTRUCTIONS = (
    "Pure-stdlib gated MCP server for zero-SDK ESP32 bench hardware, EBM1 captures, and reproducible firmware. "
    "Call board_status() for read-only serial inventory, find(query) to discover tools and workflow guides "
    "(prefixes: verb:, chip:, app:, driver:, guide:), and run(name, arguments) to execute."
)

CHIPS = ("s3", "c3", "c5", "c6", "p4", "esp32")
ESPTOOL_CHIPS = ("esp32s3", "esp32c3", "esp32c5", "esp32c6", "esp32p4", "esp32")

# What only runs from RAM, and why.
RAM_ONLY = {("s3", "otg_stream"): "it takes the USB port away from esptool, and from flash it would do so at every start"}
RAM_ONLY |= {("c5", app): "a reset ends the reception, and the board's own firmware is back" for app in ("live_sdr", "rf_rx", "c5_iq_probe")}

# What an app has to do with radio, where its name could suggest more than it does.
RF_NOTES = {
    "sx1262_rx": "RX-only Tier 2 (PLL lock + on-board response; no signal decoded)",
    "heltec_park": "Keeps Heltec V4.3 silent (stock auto-TXs 868 MHz)",
    "sdr_dsp_bench": "No radio: the chip computes the signal itself",
    "live_sdr": "RX-only, tunes 2096-2826 and 4730-6364 MHz: Tier 4 (LTE, 5G, Bluetooth and Wi-Fi decoded) at 2.1-2.6 GHz, Tier 3 at two 5 GHz channels",
    "c5_iq_probe": "RX-only I/Q of the same receiver as live_sdr, in short bursts or with gaps",
    "rf_rx": "RX-only scan of both ranges: PLL lock and power per channel (Tier 2)",
    "rx_timing": "No radio: compares the chip's clocks with each other and with USB",
    "rf_sense": "No radio: live input is an ADC pin (S3, C3, classic ESP32). Not for medical or safety use",
}

FLASH_OFFSETS = {
    "s3": "0x0",
    "c3": "0x0",
    "c6": "0x0",
    "esp32": "0x1000",
    "c5": "0x2000",
    "p4": "0x2000",
    "esp32s3": "0x0",
    "esp32c3": "0x0",
    "esp32c6": "0x0",
    "esp32c5": "0x2000",
    "esp32p4": "0x2000",
}

ROM_CHIP_IDS = {
    "esp32": 0,
    "c3": 5,
    "esp32c3": 5,
    "s3": 9,
    "esp32s3": 9,
    "c6": 13,
    "esp32c6": 13,
    "p4": 18,
    "esp32p4": 18,
    "c5": 23,
    "esp32c5": 23,
}

CHIP_NORMALIZE = {
    "s3": "s3",
    "esp32s3": "s3",
    "esp32-s3": "s3",
    "c3": "c3",
    "esp32c3": "c3",
    "esp32-c3": "c3",
    "c5": "c5",
    "esp32c5": "c5",
    "esp32-c5": "c5",
    "c6": "c6",
    "esp32c6": "c6",
    "esp32-c6": "c6",
    "p4": "p4",
    "esp32p4": "p4",
    "esp32-p4": "p4",
    "esp32": "esp32",
    "lx6": "esp32",
    "classic": "esp32",
}

_PROV_LINE_RE = re.compile(
    r"^([0-9a-f]{64})\s+ebm_(s3|c3|c5|c6|p4|esp32)_([a-z0-9_]+)_(ram|flash)\.bin\s+\[(L[0-5])\]\s*$"
)
_MEM_ROW_RE = re.compile(
    r"^\|\s*(s3|c3|c5|c6|p4|esp32)_([a-z0-9_]+)_(ram|flash)\s*\|\s*(L[0-5])\s*\|\s*"
    r"(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|"
)
_PAIR_RE = re.compile(r'^\s*"(s3|c3|c5|c6|p4|esp32)\s+([a-z0-9_]+)"\s*$')

_CATALOG_CACHE: dict[str, tuple[tuple[float, float, float], list[dict[str, Any]], set[tuple[str, str]]]] = {}


def _mtime(path: Path) -> float:
    try:
        return path.stat().st_mtime
    except OSError:
        return 0.0


def load_firmware_catalog_data(repo_root: Path) -> tuple[list[dict[str, Any]], set[tuple[str, str]]]:
    """Parse verified image hashes, levels, footprints, and chip/app pairs directly from repo docs."""
    prov_path = repo_root / "docs" / "PROVENANCE.md"
    bench_path = repo_root / "docs" / "BENCH_RESULTS.md"
    matrix_path = repo_root / "baremetal" / "tools" / "matrix_all.sh"

    key = str(repo_root.resolve())
    sig = (_mtime(prov_path), _mtime(bench_path), _mtime(matrix_path))
    cached = _CATALOG_CACHE.get(key)
    if cached and cached[0] == sig:
        return cached[1], cached[2]

    mem_map: dict[tuple[str, str, str], dict[str, int]] = {}
    if bench_path.is_file():
        for line in bench_path.read_text(encoding="utf-8", errors="replace").splitlines():
            m = _MEM_ROW_RE.match(line)
            if m:
                chip, app, target = m.group(1), m.group(2), m.group(3)
                mem_map[(chip, app, target)] = {
                    "packed_bytes": int(m.group(5)),
                    "iram_bytes": int(m.group(6)),
                    "dram_bytes": int(m.group(7)),
                    "bss_bytes": int(m.group(8)),
                    "psram_bytes": int(m.group(12)),
                    "rom_calls": int(m.group(13)),
                }

    images: list[dict[str, Any]] = []
    pairs: set[tuple[str, str]] = set()
    if prov_path.is_file():
        in_current = False
        for line in prov_path.read_text(encoding="utf-8", errors="replace").splitlines():
            if line.startswith("## Current image SHA-256 hashes"):
                in_current = True
                continue
            if in_current and line.startswith("## "):
                break
            if not in_current:
                continue
            m = _PROV_LINE_RE.match(line.strip())
            if not m:
                continue
            sha256_hex, chip, app, target, level = m.groups()
            pairs.add((chip, app))
            entry: dict[str, Any] = {
                "image": f"ebm_{chip}_{app}_{target}.bin",
                "chip": chip,
                "app": app,
                "target": target,
                "level": level,
                "sha256": sha256_hex,
                "flash_offset": FLASH_OFFSETS[chip] if target == "flash" else None,
            }
            mem = mem_map.get((chip, app, target))
            if mem:
                entry["packed_bytes"] = mem["packed_bytes"]
                if mem["psram_bytes"] > 0:
                    entry["overwrites_psram_bytes"] = mem["psram_bytes"]
            if app in RF_NOTES:
                entry["rf_note"] = RF_NOTES[app]
            images.append(entry)

    if matrix_path.is_file():
        for line in matrix_path.read_text(encoding="utf-8", errors="replace").splitlines():
            m = _PAIR_RE.match(line)
            if m:
                pairs.add((m.group(1), m.group(2)))
        # What the Makefile can build even if neither list names it: the apps in a chip's own folder, and those only for RAM.
        for main in (repo_root / "baremetal").glob("*/*_main.c"):
            if main.parent.name in CHIPS:
                pairs.add((main.parent.name, main.name.removesuffix("_main.c")))
        pairs.update(RAM_ONLY)

    _CATALOG_CACHE[key] = (sig, images, pairs)
    return images, pairs


ALL_APPS = tuple(sorted({app for _, app in load_firmware_catalog_data(Path(__file__).resolve().parents[1])[1]}))


def _schema(props: dict[str, Any], required: list[str] | None = None) -> dict[str, Any]:
    out: dict[str, Any] = {
        "type": "object",
        "properties": props,
        "additionalProperties": False,
    }
    if required:
        out["required"] = list(required)
    return out


# Static 3-tool tools/list: NEVER mutated mid-session (preserves LLM prompt-prefix caching).
TOP_LEVEL_TOOLS: list[dict[str, Any]] = [
    {
        "name": "find",
        "description": (
            "Search gated ESP32 hardware RPC, capture, firmware, and guide tools by keyword or typed prefix "
            "(verb:, chip:, app:, driver:, guide:). Returns descriptions, flat schemas, and workflow guides."
        ),
        "inputSchema": _schema(
            {
                "query": {
                    "type": "string",
                    "minLength": 1,
                    "description": "Keywords, exact tool name, or typed prefix (verb:/chip:/app:/driver:/guide:).",
                },
                "category": {
                    "type": "string",
                    "enum": ["all", "rpc", "capture", "firmware", "guide"],
                    "description": "Optional category filter.",
                },
                "detail": {
                    "type": "string",
                    "enum": ["summary", "full"],
                    "description": "Include full flat schemas (auto-enabled for <=4 matches or exact name).",
                },
            },
            ["query"],
        ),
    },
    {
        "name": "run",
        "description": (
            "Execute one gated tool by exact name from find with strict server-side argument validation, "
            "safety gates, and <=24 KiB bounded output."
        ),
        "inputSchema": _schema(
            {
                "name": {
                    "type": "string",
                    "minLength": 1,
                    "description": "Exact gated tool name returned by find.",
                },
                "arguments": {
                    "type": "object",
                    "description": "Tool arguments matching the flat schema from find.",
                },
            },
            ["name"],
        ),
    },
    {
        "name": "board_status",
        "description": (
            "Read-only serial inventory (/dev/serial/by-id, /dev/serial/by-path, VID/PID/serial, lock state) "
            "without opening, probing, or resetting unselected ports."
        ),
        "inputSchema": _schema(
            {
                "port": {
                    "type": "string",
                    "minLength": 1,
                    "description": "Optional specific /dev/serial/by-id or /dev/serial/by-path port to inspect.",
                },
            }
        ),
    },
]


@dataclass(frozen=True)
class GuideSpec:
    id: str
    title: str
    summary: str
    chips: tuple[str, ...]
    apps: tuple[str, ...]
    drivers: tuple[str, ...]
    keywords: tuple[str, ...]
    body: str


WORKFLOW_GUIDES: tuple[GuideSpec, ...] = (
    GuideSpec(
        id="quickstart",
        title="Quickstart: Zero-SDK ESP32 Bench Workflow",
        summary="Discover ports read-only, load mcp_rpc into RAM with zero flash writes, identify chip, and run live RPC.",
        chips=CHIPS,
        apps=("mcp_rpc", "starter"),
        drivers=("esptool", "serial"),
        keywords=("start", "setup", "ram", "mcp_rpc", "hello", "identify", "whoami", "workflow"),
        body=(
            "1. Call board_status() first to list /dev/serial/by-id and /dev/serial/by-path devices and confirm lock_state is free. "
            "Never guess bare /dev/ttyACM0 or /dev/ttyUSB0.\n"
            "2. Call find('chip:s3') or run('firmware_catalog', {'chip': 's3', 'app': 'mcp_rpc'}) to inspect verified L2-L5 hashes.\n"
            "3. Build non-destructive RAM firmware: run('firmware_build', {'chip': 's3', 'app': 'mcp_rpc', 'target': 'ram'}).\n"
            "4. Load into RAM without touching flash: run('firmware_load_ram', {'port': '<by-id>', 'bin_path': '<ram.bin>', 'chip': 'esp32s3'}). "
            "A hardware reset discards RAM images cleanly.\n"
            "5. Identify silicon and check thermals: run('esp_identify', {'port': '<by-id>'}) then run('esp_temp', {'port': '<by-id>'}).\n"
            "6. Run bench instruments: esp_gpio, esp_pwm, esp_adc, esp_i2c_scan, and esp_scope (returns a capture_id handle instead of raw arrays).\n"
            "7. Inspect waveforms with capture_summary, capture_slice, capture_verify, and capture_export_vcd.\n"
            "8. Before any persistent flash write, run firmware_backup_flash (2x full readback cmp=0) and pass its 64-hex backup_sha256 plus confirm_flash=true to firmware_flash."
        ),
    ),
    GuideSpec(
        id="wiring-safety",
        title="Wiring, Pin Allowlists, and Thermal Safety",
        summary="3.3 V limits, silicon-enforced protected pins, free-pin pull verification, and flash backup discipline.",
        chips=CHIPS,
        apps=("mcp_rpc", "starter", "instrument"),
        drivers=("gpio", "ledc", "i2c", "sar_adc", "tsens"),
        keywords=("pin", "protected", "voltage", "3.3v", "pullup", "pulldown", "thermal", "safety", "wiring", "strapping"),
        body=(
            "Hardware limits:\n"
            "- All ESP32 GPIOs are strictly 3.3 V; none tolerate 5 V. Power down before changing external wiring. Never tie two driven outputs together or drive an unpowered input.\n"
            "- mcp_rpc enforces a chip-aware protected-pin allowlist on silicon and refuses USB D-/D+ (S3: 19,20; C3: 18,19; C5: 13,14), SPI flash/PSRAM buses (S3: 26-37; C3: 11-17; classic: 6-12), UART0 console (classic: 1,3), strapping pins, and classic input-only pins (34-39 for output).\n"
            "- Before driving any pin with esp_gpio(mode='out') or esp_pwm, verify it is unloaded by checking esp_gpio(mode='pullup') reads 1 and esp_gpio(mode='pulldown') reads 0.\n"
            "- Firmware runs a thermal interlock (<68 C raw TSENS threshold) before every RPC command. Check esp_temp if a board heats up.\n"
            "- Destructive PSRAM apps (S3 flash instrument, sci_instrument, edma40_zero_discard, toolkit_stress, sx1262_rx) overwrite PSRAM; S3 OPI apps restore MR8[2:0]=5 on clean exit, otherwise remove power to reset PSRAM state.\n"
            "- Never flash any *_ram.bin image. Always take a verified 2x backup before writing flash."
        ),
    ),
    GuideSpec(
        id="scope-capture",
        title="Oscilloscope Capture, Rate Limits, and Capture Handles",
        summary="SAR ADC + GDMA rate cap (<=83,333 Hz, 64..4,096 samples), actual_rate_hz, CRC-32C EBM1, and handle workflow.",
        chips=("s3", "c3", "esp32", "c6", "p4"),
        apps=("mcp_rpc", "live_scope", "sci_instrument", "capture_stream"),
        drivers=("sar_adc", "gdma", "ebm1"),
        keywords=("scope", "adc", "rate_hz", "actual_rate_hz", "83333", "4096", "waveform", "ebm1", "crc32c", "capture", "dma"),
        body=(
            "Hardware rate limits and accuracy:\n"
            "- Espressif's documented SAR-ADC continuous-mode limit is 83,333 S/s (SOC_ADC_SAMPLE_FREQ_THRES_HIGH, timer divider >= 30 at 2.5 MHz); above it, real ESP32-S3 and ESP32-C3 hardware silently duplicates or drops samples without reporting an error. Both firmware and server enforce rate_hz in 10,000..83,333 Hz across 64..4,096 samples (up to 8 EBM1 frames).\n"
            "- rate_hz is only what was requested; actual_rate_hz (computed from the board's timer_hz / timer_div) is the true sample rate of the captured samples.\n"
            "- ADC values are raw 12-bit codes (0..4095), not calibrated volts. mcp_rpc programs the factory eFuse ADC start value on S3 and C3 so 0 V starts near 0.\n"
            "- esp_scope verifies every EBM1 stream fail-closed (CRC-32C, frame sequence, zero-drop close conservation), stores the raw .ebm1 in the LRU capture store (~/.cache/esp-metal/captures/, max 50 captures / 256 MiB), and returns a compact capture_id + summary instead of dumping raw arrays.\n"
            "- Drill down selectively: call capture_summary(capture_id), capture_slice(capture_id, start_sample, count, max_points), capture_verify(capture_id), and capture_export_vcd(capture_id). For continuous streaming on S3, see APP=live_scope."
        ),
    ),
    GuideSpec(
        id="logic-vcd",
        title="Logic Analysis, EBM1 Verification, and IEEE 1364 VCD Export",
        summary="Exporting captures to .vcd for GTKWave/PulseView, offline EBM1 verification, and 40 MHz zero-discard scope boundaries.",
        chips=("s3", "c3", "esp32", "c6", "p4"),
        apps=("mcp_rpc", "edma40_zero_discard", "sci_instrument", "capture_stream"),
        drivers=("ebm1", "gdma", "lcd_cam"),
        keywords=("vcd", "logic", "gtkwave", "pulseview", "export", "verify", "ebm1", "edma40", "zero_discard", "trace"),
        body=(
            "Working with traces and VCD files:\n"
            "- Call run('capture_export_vcd', {'capture_id': '<id>'}) to emit standard IEEE 1364 .vcd containing both thresholded 1-bit 'dig' and 12-bit vector bus 'adc[11:0]' with 1 ns timescale delta encoding.\n"
            "- Pass an optional threshold (0..4095) to tune digital slicing, or out_path to save outside the LRU cache; open the resulting .vcd in GTKWave or PulseView.\n"
            "- Verify any recorded .ebm1 file offline via run('capture_verify', {'file_path': '...'}) or 'python3 -B host/ebm_stream.py file.ebm1'. Any 1-bit CRC-32C mutation, dropped sample, sequence gap, or trailing byte fails closed.\n"
            "- High-rate 8-channel S3 capture: APP=edma40_zero_discard achieves 40 MHz x 8 (39.99 MB/s) with zero programmed GDMA discard (disc=0) using IRAM-quiesced Flash XIP or hybrid 16-32 KiB SRAM lead-in -> 80 MHz DDR OPI-PSRAM GDMA. Internal LEDC loopback validates internal DMA/memory arbitration, not external pad timing or VSYNC-anchored first-sample alignment."
        ),
    ),
    GuideSpec(
        id="dual-core-sram0",
        title="Classic ESP32 Dual-Core Full Speed via EBM_SRAM0",
        summary="Eliminating SRAM1 instruction-fetch bank contention on classic ESP32 with EBM_SRAM0 for ~2.0x scaling.",
        chips=("esp32",),
        apps=("split_bank", "split_bank_bench", "accel_suite"),
        drivers=("smp_ipc", "split_bank"),
        keywords=("sram0", "sram1", "dual-core", "multicore", "bank", "contention", "lx6", "speedup", "cpu1"),
        body=(
            "Why two cores stall on classic ESP32:\n"
            "- Classic ESP32 SRAM is organized in 32 KiB banks serving one access at a time. Normal code runs from SRAM1, so two busy cores fetching instructions from the same bank stall each other (1.04x-1.50x speedup).\n"
            "- Annotate CPU1's hot function with EBM_SRAM0 (include 'split_bank.h') to place its copy in SRAM0 (96 KiB from 0x40080000). The ROM loader loads both copies at boot with zero runtime copy overhead.\n"
            "- Measured on ESP32-D0WD-V3 (160 MHz, L3/L4): bit-by-bit CRC-32C (1.04x -> 2.00x), SHA-256 (1.50x -> 2.00x), 32-tap filter (1.37x -> 2.00x), decimal parser (1.26x -> 1.98x).\n"
            "- Limits: mark only CPU1's copy (not both cores); functions in other files or recursive calls stay outside SRAM0; SRAM0 requires 32-bit aligned word access so constants/stacks stay in data RAM.\n"
            "- For data-bound loops (e.g. frame copy), separate each core's data arrays into distinct 32 KiB blocks using __attribute__((aligned(32768))). For larger flash images, raise XIP_OFF=0xe000 (52 KiB)."
        ),
    ),
    GuideSpec(
        id="pie-simd",
        title="ESP32-S3 128-Bit PIE SIMD DSP and Graphics Kernels",
        summary="Using S3 Xtensa PIE vector kernels (dot, FIR, mag2, window, FFT, RGB565), alignment rules, and PSRAM strip rendering.",
        chips=("s3",),
        apps=("pie_dsp_bench", "dsp_rmt", "gfx_bench", "gfx_amoled18", "toolkit_stress", "accel_suite", "sdr_dsp_bench", "rf_sense"),
        drivers=("pie", "dsp", "fft", "gfx", "psram"),
        keywords=("pie", "simd", "vector", "dsp", "fir", "dot", "fft", "q15", "rgb565", "bswap16", "psram", "strip"),
        body=(
            "ESP32-S3 128-bit PIE SIMD guidelines:\n"
            "- Call ebm_pie_dsp_enable() once on each core before executing PIE instructions (dsp/pie_kernels.h).\n"
            "- Every PIE kernel has a bit-exact portable C99 reference (dsp/pie_kernels_c99.c, 0 LSB delta across ISAs). Align hot buffers to 16 bytes (__attribute__((aligned(16)))).\n"
            "- Verified S3 240 MHz speedups vs plain C99 (-O2, L3/L4): 1024-sample dot product 29.4x (0.375 cyc/sample), Q15 window 23.8x (0.673 cyc/sample), 64-tap FIR 12.6x (0.917 cyc/tap), complex mag2 3.6x (2.21 cyc/sample), radix-2 Q15 FFT N=1024 7.9x (252.8 us).\n"
            "- RGB565 graphics in internal SRAM: fill 900.94 MPix/s (7.68x), in-place bswap16 540.80 MPix/s (15.78x).\n"
            "- Full-frame OPI PSRAM buffers: direct multi-layer writes thrash the 32 KiB DCache (~49-52 FPS). Composite into a 16-row internal-SRAM strip and commit once per strip to reach 73.95 FPS (320x480) / 69.66 FPS (368x448) including DCache writeback."
        ),
    ),
    GuideSpec(
        id="rf-safety",
        title="RF Safety, Transmit Protection, and Heltec V4.3 Park Mode",
        summary="Receive-only radio rules, Tier 1-5 evidence scale, and why Heltec V4.3 stock firmware must not boot unchecked.",
        chips=("s3", "c5"),
        apps=("sx1262_rx", "heltec_park", "live_sdr", "rf_rx", "c5_iq_probe", "bringup", "sdr_dsp_bench", "rf_sense"),
        drivers=("sx1262", "radio"),
        keywords=("rf", "radio", "tx", "rx", "receiver", "lte", "wifi", "bluetooth", "lora", "868", "heltec", "park", "sx1262", "antenna", "tier", "compliance", "sdr", "iq", "rtl_tcp", "sensing", "motion", "breathing", "radar"),
        body=(
            "Radio safety and evidence tiers:\n"
            "- No zero-SDK image in this repository switches on an RF transmitter. A register setting is never legal permission to transmit; follow local spectrum regulations.\n"
            "- APP=sx1262_rx (Heltec V4.3) is receive-only: it rejects SX1262 TX commands (0x83, 0xD1, 0xD2), holds front-end CTX (GPIO5) and CPS (GPIO46) low, and releases the stock pin holds on GPIO2/GPIO7 only after setting safe levels. Tier 2: it locks 37.0-1430.0 MHz and responds to on-board crystal harmonics, but NO external signal has been received or decoded.\n"
            "- CHIP=c5 APP=live_sdr, rf_rx and c5_iq_probe (XIAO ESP32-C5, RAM only) tune 2096-2826 and 4730-6364 MHz, nothing else. The driver refuses the transmitter's power, clock and analog blocks. Tier 4 between 2120 and 2600.55 MHz (LTE, 5G, Bluetooth and Wi-Fi decoded), Tier 3 at 5220 and 5745 MHz. Use web/sdr.html or host/sdr_bridge.py (rtl_tcp). Limits and origin of the driver: docs/C5_RADIO.md.\n"
            "- APP=sdr_dsp_bench and APP=rf_sense use no radio. The first streams a computed signal. The second checks itself, then G starts live sensing on an ADC pin (S3 GPIO1, C3 GPIO3, classic GPIO34; at most 3.3 V) for web/sense.html. Not tried in a real room. Not for medical or safety use.\n"
            "- CRITICAL HELTEC V4.3 TRAP: Stock firmware auto-transmits LoRa near 868 MHz on boot (~every 7 s), which is licensed in the US. Never boot it unless authorized to transmit there. Instead flash APP=heltec_park (1,008 B) to hold SX1262 in reset and cut front-end power. firmware_flash enforces a safety_gate against accidental Heltec stock restores."
        ),
    ),
    GuideSpec(
        id="serial-coexistence",
        title="Serial Locking and Coexistence With Sibling Hardware MCPs",
        summary="OS-level flock + TIOCEXCL exclusivity, by-id/by-path port binding, lazy init, and clean Hardwire MCP coexistence.",
        chips=CHIPS,
        apps=("mcp_rpc",),
        drivers=("serial", "esptool", "termios"),
        keywords=("coexistence", "hardwire", "lock", "flock", "tiocexcl", "busy", "by-id", "by-path", "tty", "stty", "udev"),
        body=(
            "Zero-collision coexistence alongside sibling hardware MCP servers (such as Hardwire):\n"
            "- Server startup and MCP initialize are lazy (<100 ms) and touch zero serial ports or locks until a hardware tool is called.\n"
            "- board_status() inspects /dev/serial/by-id, /dev/serial/by-path, sysfs VID/PID/serial, and /proc/locks purely read-only without opening any tty or toggling DTR/RTS.\n"
            "- Always pass a stable /dev/serial/by-id/... or /dev/serial/by-path/... path (and optional expected MAC) rather than bare /dev/ttyACM0, which renumbers on reset or replug.\n"
            "- On Linux, every opened serial fd acquires BOTH fcntl.flock(LOCK_EX|LOCK_NB) and ioctl(TIOCEXCL) before touching termios. If Hardwire or another tool holds the board, calls fail closed immediately with code='device_busy' instead of corrupting bytes or resetting the target.\n"
            "- Clean teardown (atexit + SIGTERM/SIGINT) restores termios VMIN=1 (equivalent to 'stty min 1' so Web Serial/Chrome keeps seeing the device), clears TIOCNXCL, and unlocks flock.\n"
            "- Standard ELF/MAP/ASM/WHO1/EBM1 build outputs can be handed straight to external debuggers with zero coupling."
        ),
    ),
)

GUIDES_BY_ID: dict[str, GuideSpec] = {g.id: g for g in WORKFLOW_GUIDES}


@dataclass(frozen=True)
class ToolSpec:
    name: str
    category: str
    description: str
    input_schema: dict[str, Any]
    verbs: tuple[str, ...]
    chips: tuple[str, ...]
    apps: tuple[str, ...]
    drivers: tuple[str, ...]
    guides: tuple[str, ...]
    keywords: tuple[str, ...]
    safety: str = "read_only"
    aliases: tuple[str, ...] = ()
    rpc_op: str | None = None


_PORT_PROP = {
    "type": "string",
    "minLength": 1,
    "description": "Optional /dev/serial/by-id/... or /dev/serial/by-path/... path (defaults to --port).",
}

GATED_TOOLS: tuple[ToolSpec, ...] = (
    # ---- Live Bench Hardware RPC (7 canonical tools, esp_whoami aliased to esp_identify) ----
    ToolSpec(
        name="esp_identify",
        aliases=("esp_whoami",),
        category="rpc",
        description="Read canonical WHO1 silicon descriptor, chip family, flash size, USB mode, uptime, and live TSENS code.",
        input_schema=_schema(
            {
                "port": _PORT_PROP,
                "mac": {
                    "type": "string",
                    "pattern": r"^([0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}$",
                    "description": "Optional expected board MAC (aa:bb:cc:dd:ee:ff) for identity check.",
                },
            }
        ),
        verbs=("read", "identify", "inspect", "whoami"),
        chips=("s3", "c3", "esp32", "c6", "p4"),
        apps=("mcp_rpc",),
        drivers=("serial", "tsens"),
        guides=("quickstart", "serial-coexistence"),
        keywords=("whoami", "who1", "identify", "chip", "flash", "usb", "descriptor", "board", "info"),
        safety="read_only",
        rpc_op="whoami",
    ),
    ToolSpec(
        name="esp_temp",
        category="rpc",
        description="Read live on-die TSENS raw sensor code, safe window, and thermal interlock status.",
        input_schema=_schema({"port": _PORT_PROP}),
        verbs=("read", "measure", "inspect"),
        chips=("s3", "c3", "esp32", "c6", "p4"),
        apps=("mcp_rpc",),
        drivers=("tsens",),
        guides=("quickstart", "wiring-safety"),
        keywords=("temp", "temperature", "tsens", "thermal", "interlock", "sensor", "heat"),
        safety="read_only",
        rpc_op="temp",
    ),
    ToolSpec(
        name="esp_gpio",
        category="rpc",
        description="Configure, read, or drive a safe hardware GPIO pin (USB/flash/UART0/strapping blocked on silicon).",
        input_schema=_schema(
            {
                "pin": {"type": "integer", "minimum": 0, "maximum": 54},
                "mode": {"type": "string", "enum": ["in", "out", "pullup", "pulldown"]},
                "val": {"type": "integer", "minimum": 0, "maximum": 1},
                "port": _PORT_PROP,
            },
            ["pin", "mode"],
        ),
        verbs=("read", "write", "drive", "configure", "toggle"),
        chips=("s3", "c3", "esp32", "c6", "p4"),
        apps=("mcp_rpc",),
        drivers=("gpio",),
        guides=("wiring-safety", "quickstart"),
        keywords=("gpio", "pin", "digital", "pullup", "pulldown", "input", "output", "readback"),
        safety="drives_pin",
        rpc_op="gpio",
    ),
    ToolSpec(
        name="esp_pwm",
        category="rpc",
        description="Drive hardware LEDC PWM (freq_hz=0 stops PWM) with 2 ms live pad edge readback verification.",
        input_schema=_schema(
            {
                "pin": {"type": "integer", "minimum": 0, "maximum": 54},
                "freq_hz": {"type": "integer", "minimum": 0, "maximum": 10000000},
                "duty_pct": {"type": "integer", "minimum": 0, "maximum": 100},
                "port": _PORT_PROP,
            },
            ["pin", "freq_hz", "duty_pct"],
        ),
        verbs=("write", "drive", "generate", "stop"),
        chips=("s3", "c3", "esp32", "c6", "p4"),
        apps=("mcp_rpc",),
        drivers=("ledc", "gpio"),
        guides=("wiring-safety",),
        keywords=("pwm", "ledc", "frequency", "duty", "clock", "square", "signal", "stimulus"),
        safety="drives_pin",
        rpc_op="pwm",
    ),
    ToolSpec(
        name="esp_adc",
        category="rpc",
        description="Capture a hardware SAR ADC1 burst (1..64 samples) returning stats and raw 12-bit codes (not volts).",
        input_schema=_schema(
            {
                "ch": {"type": "integer", "minimum": 0, "maximum": 9},
                "n": {"type": "integer", "minimum": 1, "maximum": 64},
                "pull": {"type": "string", "enum": ["none", "down", "up", "mid"]},
                "port": _PORT_PROP,
            },
            ["ch"],
        ),
        verbs=("read", "measure", "sample", "capture"),
        chips=("s3", "c3", "esp32", "c6", "p4"),
        apps=("mcp_rpc",),
        drivers=("sar_adc",),
        guides=("scope-capture", "wiring-safety"),
        keywords=("adc", "sar", "analog", "burst", "12bit", "channel", "sample", "voltage", "pull"),
        safety="read_only",
        rpc_op="adc",
    ),
    ToolSpec(
        name="esp_i2c_scan",
        category="rpc",
        description="Run hardware I2C0 9-clock bus recovery and 7-bit address scan (0x08..0x77) on safe pins.",
        input_schema=_schema(
            {
                "sda": {"type": "integer", "minimum": 0, "maximum": 54},
                "scl": {"type": "integer", "minimum": 0, "maximum": 54},
                "hz": {"type": "integer", "minimum": 10000, "maximum": 400000},
                "port": _PORT_PROP,
            },
            ["sda", "scl"],
        ),
        verbs=("scan", "probe", "discover", "read"),
        chips=("s3", "c3", "esp32", "c6", "p4"),
        apps=("mcp_rpc", "audio_i2c", "gfx_amoled18"),
        drivers=("i2c",),
        guides=("wiring-safety",),
        keywords=("i2c", "bus", "scan", "sda", "scl", "slave", "address", "ack", "nack", "recover"),
        safety="drives_pin",
        rpc_op="i2c_scan",
    ),
    ToolSpec(
        name="esp_scope",
        category="rpc",
        description=(
            "Record 64..4096 raw 12-bit ADC samples (<=83333 Hz) as a CRC-32C verified EBM1 stream; "
            "reports requested rate_hz and true actual_rate_hz (timer_hz/timer_div), storing raw data under capture_id."
        ),
        input_schema=_schema(
            {
                "ch": {"type": "integer", "minimum": 0, "maximum": 9},
                "rate_hz": {"type": "integer", "minimum": 10000, "maximum": 83333},
                "n": {"type": "integer", "enum": [64, 128, 256, 512, 1024, 2048, 4096]},
                "stim": {"type": "integer", "minimum": 0, "maximum": 1},
                "chip": {"type": "string", "enum": ["esp32s3", "esp32c3", "esp32", "esp32c6", "esp32p4"]},
                "port": _PORT_PROP,
            }
        ),
        verbs=("capture", "sample", "acquire", "measure"),
        chips=("s3", "c3", "esp32", "c6", "p4"),
        apps=("mcp_rpc", "live_scope"),
        drivers=("sar_adc", "gdma", "ebm1"),
        guides=("scope-capture", "logic-vcd"),
        keywords=("scope", "oscilloscope", "waveform", "dma", "gdma", "ebm1", "capture", "83333", "4096", "rate", "actual_rate_hz"),
        safety="read_only",
        rpc_op="scope",
    ),
    # ---- Capture-Handle Artifact Store (5 tools) ----
    ToolSpec(
        name="capture_list",
        category="capture",
        description="List stored EBM1 waveform capture handles and LRU cache usage (cap 50 captures / 256 MiB).",
        input_schema=_schema(
            {
                "limit": {"type": "integer", "minimum": 1, "maximum": 50},
            }
        ),
        verbs=("list", "read", "inspect"),
        chips=CHIPS,
        apps=("mcp_rpc", "capture_stream", "sci_instrument"),
        drivers=("ebm1",),
        guides=("scope-capture",),
        keywords=("capture", "list", "handles", "cache", "lru", "ebm1", "store", "artifacts"),
        safety="read_only",
    ),
    ToolSpec(
        name="capture_summary",
        category="capture",
        description="Compute waveform stats (min/max/mean/Vpp/edge count/est freq/duty/glitch scan) for a capture_id.",
        input_schema=_schema(
            {
                "capture_id": {"type": "string", "minLength": 1, "maxLength": 64},
                "threshold": {"type": "integer", "minimum": -32768, "maximum": 32767},
            },
            ["capture_id"],
        ),
        verbs=("analyze", "summarize", "inspect", "read"),
        chips=CHIPS,
        apps=("mcp_rpc", "capture_stream", "sci_instrument"),
        drivers=("ebm1",),
        guides=("scope-capture",),
        keywords=("summary", "stats", "vpp", "edges", "frequency", "duty", "glitch", "waveform", "capture"),
        safety="read_only",
    ),
    ToolSpec(
        name="capture_slice",
        category="capture",
        description="Read an exact sample window (<=max_points) or spike-preserving min/max envelope from a capture_id.",
        input_schema=_schema(
            {
                "capture_id": {"type": "string", "minLength": 1, "maxLength": 64},
                "start_sample": {"type": "integer", "minimum": 0},
                "count": {"type": "integer", "minimum": 1, "maximum": 1000000},
                "max_points": {"type": "integer", "minimum": 2, "maximum": 1000},
            },
            ["capture_id", "start_sample", "count"],
        ),
        verbs=("slice", "read", "window", "downsample"),
        chips=CHIPS,
        apps=("mcp_rpc", "capture_stream", "sci_instrument"),
        drivers=("ebm1",),
        guides=("scope-capture",),
        keywords=("slice", "window", "zoom", "envelope", "downsample", "samples", "waveform", "capture"),
        safety="read_only",
    ),
    ToolSpec(
        name="capture_verify",
        category="capture",
        description="Strictly verify an EBM1 stream (by capture_id or file_path) for CRC-32C, sequence, and zero-drop close.",
        input_schema=_schema(
            {
                "capture_id": {"type": "string", "minLength": 1, "maxLength": 64},
                "file_path": {"type": "string", "minLength": 1, "maxLength": 4096},
            }
        ),
        verbs=("verify", "check", "validate", "audit"),
        chips=CHIPS,
        apps=("mcp_rpc", "capture_stream", "sci_instrument"),
        drivers=("ebm1",),
        guides=("scope-capture", "logic-vcd"),
        keywords=("verify", "crc32c", "ebm1", "sequence", "drop", "integrity", "conservation", "audit"),
        safety="read_only",
    ),
    ToolSpec(
        name="capture_export_vcd",
        category="capture",
        description="Export a verified capture_id to standard IEEE 1364 .vcd (1-bit dig + 12-bit adc bus) for GTKWave/PulseView.",
        input_schema=_schema(
            {
                "capture_id": {"type": "string", "minLength": 1, "maxLength": 64},
                "out_path": {"type": "string", "minLength": 1, "maxLength": 4096},
                "threshold": {"type": "integer", "minimum": -32768, "maximum": 32767},
                "include_bits": {"type": "boolean"},
            },
            ["capture_id"],
        ),
        verbs=("export", "convert", "write"),
        chips=CHIPS,
        apps=("mcp_rpc", "capture_stream", "sci_instrument"),
        drivers=("ebm1",),
        guides=("logic-vcd", "scope-capture"),
        keywords=("vcd", "export", "gtkwave", "pulseview", "logic", "trace", "ieee1364", "digital"),
        safety="writes_file",
    ),
    # ---- Firmware Catalog, Build & Safe Hardware Lifecycle (5 tools) ----
    ToolSpec(
        name="firmware_catalog",
        category="firmware",
        description="List verified zero-SDK apps and their L2-L5 levels from repo docs. With a chip, app or target also SHA-256 hashes, flash offsets, and footprints.",
        input_schema=_schema(
            {
                "chip": {"type": "string", "enum": list(CHIPS)},
                "app": {"type": "string", "minLength": 1, "maxLength": 64},
                "target": {"type": "string", "enum": ["ram", "flash"]},
            }
        ),
        verbs=("list", "read", "inspect", "discover"),
        chips=CHIPS,
        apps=ALL_APPS,
        drivers=("pie", "sx1262", "psram", "smp_ipc", "i2c", "sar_adc", "gdma"),
        guides=("quickstart", "dual-core-sram0", "pie-simd", "rf-safety"),
        keywords=("catalog", "firmware", "images", "sha256", "provenance", "l2", "l3", "l4", "l5", "apps", "hashes"),
        safety="read_only",
    ),
    ToolSpec(
        name="firmware_build",
        category="firmware",
        description="Build one zero-SDK firmware image via baremetal/Makefile (optional 2x reproducible cmp=0 verification).",
        input_schema=_schema(
            {
                "chip": {"type": "string", "enum": list(CHIPS)},
                "app": {"type": "string", "minLength": 1, "maxLength": 64},
                "target": {"type": "string", "enum": ["ram", "flash"]},
                "reproducible": {"type": "boolean"},
                "out_dir": {"type": "string", "minLength": 1, "maxLength": 4096},
            },
            ["chip", "app", "target"],
        ),
        verbs=("build", "compile", "verify"),
        chips=CHIPS,
        apps=ALL_APPS,
        drivers=("gcc", "make"),
        guides=("quickstart", "dual-core-sram0", "pie-simd"),
        keywords=("build", "compile", "make", "reproducible", "cmp", "elf", "bin", "toolchain"),
        safety="writes_file",
    ),
    ToolSpec(
        name="firmware_load_ram",
        category="firmware",
        description="Load a RAM firmware image via --no-stub load-ram (0 flash writes) and restore termios VMIN=1 on Linux.",
        input_schema=_schema(
            {
                "port": {
                    "type": "string",
                    "minLength": 1,
                    "description": "Stable /dev/serial/by-id/... or /dev/serial/by-path/... path.",
                },
                "bin_path": {"type": "string", "minLength": 1, "maxLength": 4096},
                "chip": {"type": "string", "enum": list(ESPTOOL_CHIPS)},
                "mac": {
                    "type": "string",
                    "pattern": r"^([0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}$",
                },
                "baud": {"type": "integer", "minimum": 115200, "maximum": 921600},
            },
            ["port", "bin_path", "chip"],
        ),
        verbs=("load", "run", "boot"),
        chips=CHIPS,
        apps=("mcp_rpc", "starter", "instrument", "split_bank", "pie_dsp_bench", "bringup", "otg_stream", "sdr_dsp_bench", "rf_sense"),
        drivers=("esptool", "serial"),
        guides=("quickstart", "serial-coexistence", "wiring-safety"),
        keywords=("load", "ram", "load-ram", "no-stub", "esptool", "non-destructive", "volatile", "boot"),
        safety="ram_only",
    ),
    ToolSpec(
        name="firmware_backup_flash",
        category="firmware",
        description="Read full flash twice via esptool and verify byte-for-byte cmp=0 before saving backup + SHA-256.",
        input_schema=_schema(
            {
                "port": {
                    "type": "string",
                    "minLength": 1,
                    "description": "Stable /dev/serial/by-id/... or /dev/serial/by-path/... path.",
                },
                "chip": {"type": "string", "enum": list(ESPTOOL_CHIPS)},
                "out_path": {"type": "string", "minLength": 1, "maxLength": 4096},
                "mac": {
                    "type": "string",
                    "pattern": r"^([0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}$",
                },
                "baud": {"type": "integer", "minimum": 115200, "maximum": 921600},
            },
            ["port", "chip", "out_path"],
        ),
        verbs=("backup", "read", "save", "verify"),
        chips=CHIPS,
        apps=("starter", "mcp_rpc", "heltec_park"),
        drivers=("esptool", "serial"),
        guides=("quickstart", "wiring-safety", "rf-safety"),
        keywords=("backup", "flash", "read-flash", "cmp", "sha256", "recovery", "dump", "restore"),
        safety="read_only",
    ),
    ToolSpec(
        name="firmware_flash",
        category="firmware",
        description=(
            "Safety-gated flash write + verify-flash. Requires confirm_flash=true and a valid 64-hex backup_sha256; "
            "refuses RAM images, wrong chip offsets, bare tty paths, and Heltec V4.3 stock auto-TX restores."
        ),
        input_schema=_schema(
            {
                "port": {
                    "type": "string",
                    "minLength": 1,
                    "description": "Stable /dev/serial/by-id/... or /dev/serial/by-path/... path.",
                },
                "bin_path": {"type": "string", "minLength": 1, "maxLength": 4096},
                "chip": {"type": "string", "enum": list(ESPTOOL_CHIPS)},
                "backup_sha256": {
                    "type": "string",
                    "minLength": 1,
                    "maxLength": 128,
                    "description": "64-hex SHA-256 from firmware_backup_flash (enforced by safety_gate).",
                },
                "confirm_flash": {
                    "type": "boolean",
                    "description": "Must be true to pass safety_gate and write non-volatile flash.",
                },
                "offset": {
                    "type": "string",
                    "pattern": r"^0x[0-9a-fA-F]+$",
                    "description": "Optional flash offset (defaults to 0x0 S3/C3/C6, 0x1000 classic ESP32, 0x2000 C5/P4).",
                },
                "mac": {
                    "type": "string",
                    "pattern": r"^([0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}$",
                },
                "baud": {"type": "integer", "minimum": 115200, "maximum": 921600},
                "allow_heltec_stock_restore": {
                    "type": "boolean",
                    "description": "Override Heltec V4.3 868 MHz stock auto-TX guard only when authorized to transmit.",
                },
            },
            ["port", "bin_path", "chip", "backup_sha256", "confirm_flash"],
        ),
        verbs=("flash", "write", "program", "install"),
        chips=CHIPS,
        apps=("starter", "mcp_rpc", "heltec_park", "instrument"),
        drivers=("esptool", "serial"),
        guides=("wiring-safety", "rf-safety", "serial-coexistence"),
        keywords=("flash", "write-flash", "program", "install", "persistent", "safety_gate", "backup", "heltec"),
        safety="flash_write_gated",
    ),
)

TOOLS_BY_NAME: dict[str, ToolSpec] = {t.name: t for t in GATED_TOOLS}
ALIASES_TO_TOOL: dict[str, ToolSpec] = {
    alias: t for t in GATED_TOOLS for alias in t.aliases
}
ALL_DISPATCHABLE: dict[str, ToolSpec] = {**TOOLS_BY_NAME, **ALIASES_TO_TOOL}


def resolve_tool(name: str) -> ToolSpec | None:
    if not isinstance(name, str):
        return None
    return ALL_DISPATCHABLE.get(name)


def suggest_tools(name: str, limit: int = 3) -> list[str]:
    """Return up to `limit` canonical closest tool names for unknown_tool errors."""
    if not isinstance(name, str) or not name.strip():
        return [t.name for t in GATED_TOOLS[:limit]]
    q = name.strip().lower()
    candidates = list(ALL_DISPATCHABLE.keys())
    hits: list[str] = []
    for m in difflib.get_close_matches(q, candidates, n=limit * 2, cutoff=0.35):
        canon = ALL_DISPATCHABLE[m].name
        if canon not in hits:
            hits.append(canon)
    if len(hits) < limit:
        q_tokens = set(re.findall(r"[a-z0-9]+", q))
        scored: list[tuple[int, str]] = []
        for t in GATED_TOOLS:
            if t.name in hits:
                continue
            t_tokens = set(re.findall(r"[a-z0-9]+", t.name)) | set(t.keywords)
            overlap = len(q_tokens & t_tokens)
            sub = 1 if (q in t.name or t.name in q) else 0
            if overlap or sub:
                scored.append((overlap * 2 + sub, t.name))
        scored.sort(key=lambda x: (-x[0], x[1]))
        for _, cname in scored:
            if cname not in hits:
                hits.append(cname)
                if len(hits) >= limit:
                    break
    if not hits:
        hits = [t.name for t in GATED_TOOLS[:limit]]
    return hits[:limit]


def _placeholder_for_prop(prop: dict[str, Any]) -> Any:
    if "enum" in prop and prop["enum"]:
        return prop["enum"][0]
    ptype = prop.get("type")
    if ptype == "integer":
        if "minimum" in prop:
            return prop["minimum"]
        return 0
    if ptype == "boolean":
        return True
    if ptype == "object":
        return {}
    if ptype == "string":
        if "pattern" in prop:
            pat = prop["pattern"]
            if "0x" in pat:
                return "0x0"
            if ":" in pat:
                return "aa:bb:cc:dd:ee:ff"
        return "<string>"
    return "<value>"


def _value_matches_prop(val: Any, prop: dict[str, Any]) -> bool:
    ptype = prop.get("type")
    if ptype == "integer":
        if type(val) is not int:
            return False
        if "minimum" in prop and val < prop["minimum"]:
            return False
        if "maximum" in prop and val > prop["maximum"]:
            return False
    elif ptype == "boolean":
        if type(val) is not bool:
            return False
    elif ptype == "string":
        if type(val) is not str:
            return False
        if "minLength" in prop and len(val) < prop["minLength"]:
            return False
        if "maxLength" in prop and len(val) > prop["maxLength"]:
            return False
        if "pattern" in prop and not re.fullmatch(prop["pattern"], val):
            return False
    elif ptype == "object":
        if type(val) is not dict:
            return False
    if "enum" in prop and val not in prop["enum"]:
        return False
    return True


def build_valid_shape(
    tool_name: str,
    schema: dict[str, Any],
    given: Any = None,
    *,
    wrap_run: bool = True,
) -> dict[str, Any]:
    """Build a self-healing example call filled in with the caller's valid arguments."""
    props = schema.get("properties", {})
    req = schema.get("required", [])
    filled: dict[str, Any] = {}
    if isinstance(given, dict):
        for k, v in given.items():
            if k in props:
                if _value_matches_prop(v, props[k]):
                    filled[k] = v
                elif props[k].get("type") == "integer" and type(v) is int:
                    if "maximum" in props[k] and v > props[k]["maximum"]:
                        filled[k] = props[k]["maximum"]
                    elif "minimum" in props[k] and v < props[k]["minimum"]:
                        filled[k] = props[k]["minimum"]
    for k in req:
        if k not in filled and k in props:
            filled[k] = _placeholder_for_prop(props[k])
    if wrap_run:
        return {"name": tool_name, "arguments": filled}
    return filled


def validate_arguments(
    schema: dict[str, Any],
    arguments: Any,
    *,
    tool_name: str,
    forbid_keys: tuple[str, ...] = (),
    wrap_run: bool = True,
) -> dict[str, Any] | None:
    """Strictly validate flat object arguments with zero fuzzy coercion.

    Returns None when valid, or a self-healing invalid_arguments error dict.
    """
    props: dict[str, Any] = schema.get("properties", {})
    accepted = sorted(props.keys())

    def fail(field: str, message: str, hint: str) -> dict[str, Any]:
        return {
            "ok": False,
            "code": "invalid_arguments",
            "tool": tool_name,
            "field": field,
            "message": message,
            "accepted_fields": accepted,
            "valid_shape": build_valid_shape(tool_name, schema, arguments, wrap_run=wrap_run),
            "hint": hint,
        }

    if type(arguments) is not dict:
        return fail(
            "arguments",
            f"arguments must be a JSON object, got {type(arguments).__name__}",
            "Pass a JSON object mapping parameter names to typed values.",
        )

    # Explicit anti-injection check before general unknown-field handling.
    for key in forbid_keys:
        if key in arguments:
            return fail(
                key,
                f"argument '{key}' is reserved for internal protocol framing and cannot be supplied",
                f"Remove '{key}' from arguments; accepted fields: {', '.join(accepted) or '(none)'}.",
            )

    if schema.get("additionalProperties") is False:
        unknown = sorted(set(arguments.keys()) - set(props.keys()))
        if unknown:
            bad = unknown[0]
            near = difflib.get_close_matches(bad, accepted, n=1, cutoff=0.5)
            extra_hint = f" Did you mean '{near[0]}'?" if near else ""
            return fail(
                bad,
                f"unknown argument(s) for {tool_name}: {', '.join(unknown)}",
                f"Use only accepted fields ({', '.join(accepted) or 'none'}).{extra_hint}",
            )

    for req_key in schema.get("required", []):
        if req_key not in arguments:
            return fail(
                req_key,
                f"missing required argument '{req_key}' for {tool_name}",
                f"Provide '{req_key}' matching valid_shape.",
            )

    for key, val in arguments.items():
        if key not in props:
            continue
        prop = props[key]
        ptype = prop.get("type")
        if ptype == "integer":
            if type(val) is not int:
                return fail(
                    key,
                    f"argument '{key}' must be an integer (no coercion), got {type(val).__name__}",
                    f"Pass an unquoted integer for '{key}'.",
                )
            if "minimum" in prop and val < prop["minimum"]:
                return fail(
                    key,
                    f"argument '{key}'={val} is below minimum {prop['minimum']}",
                    f"Set '{key}' >= {prop['minimum']}.",
                )
            if "maximum" in prop and val > prop["maximum"]:
                return fail(
                    key,
                    f"argument '{key}'={val} exceeds maximum {prop['maximum']}",
                    f"Set '{key}' <= {prop['maximum']}.",
                )
        elif ptype == "boolean":
            if type(val) is not bool:
                return fail(
                    key,
                    f"argument '{key}' must be a boolean (true/false), got {type(val).__name__}",
                    f"Pass JSON true or false for '{key}'.",
                )
        elif ptype == "string":
            if type(val) is not str:
                return fail(
                    key,
                    f"argument '{key}' must be a string, got {type(val).__name__}",
                    f"Pass a string for '{key}'.",
                )
            if "minLength" in prop and len(val) < prop["minLength"]:
                return fail(
                    key,
                    f"argument '{key}' length must be >= {prop['minLength']}",
                    f"Pass a non-empty string for '{key}'.",
                )
            if "maxLength" in prop and len(val) > prop["maxLength"]:
                return fail(
                    key,
                    f"argument '{key}' length exceeds maximum {prop['maxLength']}",
                    f"Shorten '{key}' to <= {prop['maxLength']} characters.",
                )
            if "pattern" in prop and not re.fullmatch(prop["pattern"], val):
                return fail(
                    key,
                    f"argument '{key}'={val!r} does not match required pattern {prop['pattern']}",
                    f"Format '{key}' according to valid_shape.",
                )
        elif ptype == "object":
            if type(val) is not dict:
                return fail(
                    key,
                    f"argument '{key}' must be an object, got {type(val).__name__}",
                    f"Pass a JSON object for '{key}'.",
                )
        if "enum" in prop and val not in prop["enum"]:
            return fail(
                key,
                f"argument '{key}'={val!r} is not in allowed enum {prop['enum']}",
                f"Choose one of {prop['enum']} for '{key}'.",
            )

    return None


# ---------------- BM25 + Typed-Prefix Discovery Engine ----------------

_TOKEN_RE = re.compile(r"[a-z0-9]+")
_PREFIX_RE = re.compile(r"^(verb|chip|app|driver|guide):(.*)$", re.IGNORECASE)


def _tokenize(text: str) -> list[str]:
    return _TOKEN_RE.findall(text.lower())


class _BM25Index:
    def __init__(self, docs: list[list[str]], k1: float = 1.2, b: float = 0.75):
        self.docs = docs
        self.k1 = k1
        self.b = b
        self.n = len(docs)
        self.avgdl = (sum(len(d) for d in docs) / self.n) if self.n else 1.0
        self.df: dict[str, int] = {}
        self.tfs: list[dict[str, int]] = []
        for doc in docs:
            tf: dict[str, int] = {}
            for tok in doc:
                tf[tok] = tf.get(tok, 0) + 1
            self.tfs.append(tf)
            for tok in tf:
                self.df[tok] = self.df.get(tok, 0) + 1

    def score(self, doc_idx: int, terms: list[str]) -> float:
        if not terms or not self.n:
            return 0.0
        tf = self.tfs[doc_idx]
        dl = len(self.docs[doc_idx])
        total = 0.0
        for term in terms:
            f = tf.get(term, 0)
            if f == 0:
                # Mild prefix credit for partial terms (e.g. "ident" -> "identify")
                f = sum(v for k, v in tf.items() if len(term) >= 3 and k.startswith(term))
                if f == 0:
                    continue
                df = sum(1 for d_tf in self.tfs if any(k.startswith(term) for k in d_tf))
            else:
                df = self.df.get(term, 0)
            idf = math.log(1.0 + (self.n - df + 0.5) / (df + 0.5))
            denom = f + self.k1 * (1.0 - self.b + self.b * dl / self.avgdl)
            total += idf * (f * (self.k1 + 1.0)) / denom
        return total


def _tool_doc(t: ToolSpec) -> list[str]:
    parts = [
        t.name,
        t.name,
        " ".join(t.aliases),
        t.category,
        t.description,
        " ".join(t.verbs),
        " ".join(t.chips),
        " ".join(t.apps),
        " ".join(t.drivers),
        " ".join(t.keywords),
        " ".join(t.input_schema.get("properties", {}).keys()),
    ]
    return _tokenize(" ".join(parts))


def _guide_doc(g: GuideSpec) -> list[str]:
    parts = [
        g.id,
        g.id,
        g.title,
        g.summary,
        " ".join(g.chips),
        " ".join(g.apps),
        " ".join(g.drivers),
        " ".join(g.keywords),
        g.body,
    ]
    return _tokenize(" ".join(parts))


_TOOL_INDEX = _BM25Index([_tool_doc(t) for t in GATED_TOOLS])
_GUIDE_INDEX = _BM25Index([_guide_doc(g) for g in WORKFLOW_GUIDES])


def search_catalog(
    query: str,
    category: str = "all",
    detail: str | None = None,
) -> dict[str, Any]:
    """Search gated tools and compact workflow guides using BM25 + typed prefixes."""
    raw_query = query.strip()
    prefixes: dict[str, list[str]] = {"verb": [], "chip": [], "app": [], "driver": [], "guide": []}
    free_tokens: list[str] = []
    guide_only_request = False

    for piece in raw_query.split():
        m = _PREFIX_RE.match(piece)
        if m:
            kind = m.group(1).lower()
            val = m.group(2).strip().lower()
            if kind == "chip" and val:
                val = CHIP_NORMALIZE.get(val, val)
            if kind == "guide":
                guide_only_request = True
            prefixes[kind].append(val)
        else:
            free_tokens.extend(_tokenize(piece))

    exact_tool = resolve_tool(raw_query.lower())
    all_terms = list(free_tokens)
    for k, vals in prefixes.items():
        if k != "guide":
            for v in vals:
                all_terms.extend(_tokenize(v))

    # Score gated tools (unless pure guide query or category=='guide').
    scored_tools: list[tuple[float, ToolSpec]] = []
    want_tools = category != "guide" and not (guide_only_request and not any(prefixes[k] for k in ("verb", "chip", "app", "driver")) and not free_tokens)
    if want_tools:
        for idx, t in enumerate(GATED_TOOLS):
            if category not in ("all", t.category):
                continue
            # Hard filters for explicit typed prefixes.
            if prefixes["verb"] and not any(
                any(v == pv or v.startswith(pv) for v in t.verbs) for pv in prefixes["verb"] if pv
            ):
                continue
            if prefixes["chip"] and not any(pc in t.chips for pc in prefixes["chip"] if pc):
                continue
            if prefixes["app"] and not any(
                any(pa in a or a in pa for a in t.apps) for pa in prefixes["app"] if pa
            ):
                continue
            if prefixes["driver"] and not any(
                any(pd in d or d in pd for d in t.drivers) for pd in prefixes["driver"] if pd
            ):
                continue

            score = _TOOL_INDEX.score(idx, all_terms)
            if exact_tool is t:
                score += 100.0
            elif raw_query.lower() in t.name:
                score += 15.0
            elif any(prefixes[k] for k in ("verb", "chip", "app", "driver")) and score == 0.0:
                score = 1.0
            elif raw_query.lower() in ("*", "all"):
                score = 1.0

            if score > 0.0:
                scored_tools.append((score, t))

    scored_tools.sort(key=lambda item: (-item[0], item[1].name))
    matched_tools = [t for _, t in scored_tools]

    include_schema = (
        detail == "full"
        or exact_tool is not None
        or (detail != "summary" and len(matched_tools) <= 4)
    )

    tools_out: list[dict[str, Any]] = []
    for t in matched_tools:
        entry: dict[str, Any] = {
            "name": t.name,
            "category": t.category,
            "description": t.description,
            "safety": t.safety,
        }
        if t.aliases:
            entry["aliases"] = list(t.aliases)
        if include_schema:
            entry["inputSchema"] = t.input_schema
        tools_out.append(entry)

    # Score / attach workflow guides.
    guide_terms = list(free_tokens)
    for gv in prefixes["guide"]:
        guide_terms.extend(_tokenize(gv))
    for k in ("chip", "app", "driver"):
        for v in prefixes[k]:
            guide_terms.extend(_tokenize(v))

    scored_guides: list[tuple[float, GuideSpec]] = []
    list_all_guides = (
        (guide_only_request and any(v in ("", "all", "*") for v in prefixes["guide"]))
        or (category == "guide" and raw_query.lower() in ("*", "all", "guide", "guides"))
    )
    if list_all_guides:
        scored_guides = [(1.0, g) for g in WORKFLOW_GUIDES]
    else:
        for idx, g in enumerate(WORKFLOW_GUIDES):
            score = _GUIDE_INDEX.score(idx, guide_terms)
            for gv in prefixes["guide"]:
                if gv and (gv == g.id or gv in g.id):
                    score += 50.0
            if score > 0.0:
                scored_guides.append((score, g))
        # Also pull guides explicitly linked by top matched tools (1 round-trip guidance).
        linked_ids: list[str] = []
        for t in matched_tools[:3]:
            for gid in t.guides:
                if gid not in linked_ids:
                    linked_ids.append(gid)
        seen_g = {g.id for _, g in scored_guides}
        for gid in linked_ids:
            if gid not in seen_g and gid in GUIDES_BY_ID:
                scored_guides.append((0.5, GUIDES_BY_ID[gid]))

        scored_guides.sort(key=lambda item: (-item[0], item[1].id))
        if not guide_only_request and category != "guide":
            scored_guides = scored_guides[:2]

    include_guide_body = (
        guide_only_request
        or category == "guide"
        or detail == "full"
        or (detail != "summary" and len(scored_guides) <= 2 and len(matched_tools) <= 2)
    )

    guides_out: list[dict[str, Any]] = []
    for _, g in scored_guides:
        ge: dict[str, Any] = {
            "id": g.id,
            "title": g.title,
            "summary": g.summary,
        }
        if include_guide_body and not (list_all_guides and detail == "summary"):
            ge["body"] = g.body
        guides_out.append(ge)

    result: dict[str, Any] = {
        "ok": True,
        "query": raw_query,
        "category": category,
        "detail": "full" if include_schema else "summary",
        "tool_count": len(tools_out),
        "tools": tools_out,
        "guides": guides_out,
    }
    if prefixes["app"]:
        result["hint"] = "Call run('firmware_catalog', {'app': ...}) for exact SHA-256 hashes and L2-L5 levels."
    elif not tools_out and not guides_out:
        result["did_you_mean"] = suggest_tools(raw_query)
        result["hint"] = "Try find('all'), find('guide:all'), or prefixes verb:/chip:/app:/driver:/guide:."
    return result


# ---------------- Live Repo Firmware Catalog Parser ----------------

def query_firmware_catalog(
    repo_root: Path,
    *,
    chip: str | None = None,
    app: str | None = None,
    target: str | None = None,
) -> dict[str, Any]:
    images, pairs = load_firmware_catalog_data(repo_root)
    filtered = [
        img for img in images
        if (chip is None or img["chip"] == chip)
        and (app is None or img["app"] == app)
        and (target is None or img["target"] == target)
    ]
    listed = {(img["chip"], img["app"]) for img in images}
    if chip or app or target:
        answer: dict[str, Any] = {"images": filtered}
    else:  # all images with everything about them would not fit into one answer
        levels: dict[str, dict[str, dict[str, str]]] = {}
        for img in images:
            levels.setdefault(img["chip"], {}).setdefault(img["app"], {})[img["target"]] = img["level"]
        answer = {"levels": levels, "hint": "Give a chip, app or target for SHA-256 hashes, flash offsets and footprints."}
    unlisted = [f"{c} {a}" for c, a in sorted(pairs - listed) if chip in (None, c) and app in (None, a)]
    return {
        "ok": True,
        "source": "docs/PROVENANCE.md + docs/BENCH_RESULTS.md",
        "total_images_in_repo": len(images),
        "supported_chip_app_pairs": len(pairs),
        "matched": len(filtered),
        "buildable_without_listed_hash": unlisted,
        "level_scale": "L2=built, L3=one board RAM/single boot, L4=repeated flash hard resets, L5=multiple boards",
        **answer,
    }
