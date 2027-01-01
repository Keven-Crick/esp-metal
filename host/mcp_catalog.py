# SPDX-License-Identifier: MIT OR Apache-2.0
"""Single-source-of-truth gated tool registry, strict schema validator, BM25+prefix search,
live repository firmware catalog reader, compact workflow guides, and the reusable C parts with their chips and quirks."""

from __future__ import annotations

import difflib
import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

_REPO_ROOT = Path(__file__).resolve().parents[1]

SERVER_INSTRUCTIONS = (
    "ESP32 bench hardware and firmware without an SDK. Before you write code, call find(query): it knows the "
    "reusable C drivers, what is only a demo or missing, chip quirks, tools and guides "
    "(prefixes: verb:, chip:, app:, driver:, guide:). board_status() lists ports, run(name, arguments) executes."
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


ALL_APPS = tuple(sorted({app for _, app in load_firmware_catalog_data(_REPO_ROOT)[1]}))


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
            "Search ESP32 bench tools, guides and reusable C drivers by keyword or typed prefix "
            "(verb:, chip:, app:, driver:, guide:). Returns schemas, signatures, tested status and quirks."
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
                    "enum": ["all", "rpc", "capture", "firmware", "guide", "capability"],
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


# ---------------- Reusable C Parts and Chip Profiles ----------------

@dataclass(frozen=True)
class CapabilitySpec:
    """A part of this project that a new program can call, that only a demo has so far, or that is missing.

    The status is that of docs/DEVELOPER_CAPABILITIES.md, and the rest comes from the headers and the other pages in docs/.
    Whoever changes one of those has to change the entry, too.
    """

    id: str
    name: str
    status: str  # ready_to_call, demo_only or not_implemented
    doc_ref: str
    keywords: str  # what else people call it
    drivers: tuple[str, ...] = ()  # for driver:, besides the names of its files
    chips: dict[str, str] = field(default_factory=dict)  # evidence for each chip that has it, never carried over to another
    header: str = ""
    sources: tuple[str, ...] = ()  # if it is ready, all that has to be linked. Otherwise where to copy from
    signatures: tuple[str, ...] = ()
    template: str = "starter"  # to begin with, on the chips that it supports
    example: str = ""
    apps: tuple[str, ...] = ()  # images and templates with this part in them
    missing: str = ""
    performance: tuple[str, ...] = ()
    quirks: tuple[str, ...] = ()


@dataclass(frozen=True)
class ChipProfile:
    name: str
    cpu: str
    memory: str
    tested_on: str
    quirks: tuple[str, ...]
    doc_ref: str


TEMPLATE_CHIPS: dict[str, tuple[str, ...]] = {
    "starter": ("s3", "c3", "esp32", "c5", "c6"),
    "game_2d": ("s3",),
    "gfx_display": ("s3",),
    "synth_audio": ("s3", "c3", "esp32"),
    "dualcore_sram0": ("esp32",),
    "pie_stream": ("s3",),
}

LEVEL_SCALE = (
    "L2 only built. L3 ran on a board from RAM. L4 also started from flash after two or more resets. L5 on two boards. "
    "Your own program starts at L2, even if it is made of L4 parts."
)

_READY = "docs/DEVELOPER_CAPABILITIES.md#ready-to-call"
_DEMO = "docs/DEVELOPER_CAPABILITIES.md#only-inside-a-demo-or-a-self-test"
_ABSENT = "docs/DEVELOPER_CAPABILITIES.md#not-there-at-all"
_ADC_PWM = "docs/BENCH_RESULTS.md#adc-and-pwm-to-call-l3"
_PILLARS = "docs/BENCH_RESULTS.md#simultaneous-3-channel-gdma-stress--other-verified-pillars"
_ACCEL = "docs/BENCH_RESULTS.md#accelerator-suite-accel_suite-l3-and-l4"
_GRAPHICS = (
    "docs/BENCH_RESULTS.md#side-by-side-graphics--display-throughput-"
    "sram-pie-vs-opi-psram-double-buffers-vs-physical-co5300-4-wire-qspi"
)
_SPI_DMA = "Takes GPSPI2 and GDMA channel 0. So do the displays, sx1262_rx.h and spi_uart_loop.c: one of them at a time."
_TG0 = "Takes timer TG0/T0, which irq_start() needs as well: use only one of them."
_DMA_MAP = (
    "GDMA channel 0 is for the displays and SPI, channel 1 for I2S sound, channel 2 for ebm_adc.h. "
    "The demos with ADC code of their own reset all channels when a capture starts."
)

CAPABILITIES: tuple[CapabilitySpec, ...] = (
    # ---- Ready to call ----
    CapabilitySpec(
        id="core",
        name="Start-up, text to and from the PC, cycle counter, delays, chip temperature",
        status="ready_to_call",
        doc_ref=_READY,
        keywords="hello world boot serial console print log uart key keyboard time millis micros wait tsens main skeleton",
        drivers=("serial", "tsens"),
        chips={"s3": "L5", "c3": "L4", "esp32": "L4", "c5": "L4", "c6": "L2", "p4": "L2"},
        header="baremetal/core/ebm.h",
        sources=("baremetal/core/boot.c", "baremetal/core/serial.c", "baremetal/core/sensor.c"),
        signatures=(
            "void send_log(void)", "void text(const char *)", "void number(u32)", "void newline(void)", "int try_get(u8 *)",
            "int can_print(void)", "u32 cycles(void)", "void delay_us(u32)", "u32 temperature(void)",
        ),
        apps=("starter", "bringup", "instrument"),
        quirks=(
            "put(), text() and number() give up on a byte after 0.2 s if the PC does not read it. For data that must arrive, see capture-stream.",
            "Nothing appears before send_log(). A program that must run without a PC leaves it out and asks can_print() in every round of its main loop.",
            "try_get() and can_print() are L3 on S3, C3 and classic ESP32. The C5 only has try_get(), L2. C6 and P4 have c6_serial_getc_nb() and p4_serial_getc_nb().",
            "cycles() starts over every 12 to 27 s, so only use differences. The clocks in timestamp-clock do not.",
            "On S3 and C3, temperature() stops the program at about 65 C, on the classic ESP32 at 63 C.",
        ),
    ),
    CapabilitySpec(
        id="gpio",
        name="Digital pins: buttons, LEDs, open drain, routing a signal to any pin",
        status="ready_to_call",
        doc_ref=_READY,
        keywords="gpio pin digital input output button switch led blink relay pullup pull-up toggle iomux matrix gpio26 gpio33",
        drivers=("gpio",),
        chips={"s3": "L4", "c3": "L4", "esp32": "L4"},
        header="baremetal/drivers/gpio_hal.h",
        signatures=(
            "void ebm_gpio_simple_out(u32 pin, int initial_level)", "void ebm_gpio_write(u32 pin, int level)",
            "int ebm_gpio_read(u32 pin)", "void ebm_gpio_pad_cfg(u32 pin, int input_en, int pull_up, u32 drive)",
            "void ebm_gpio_out_enable(u32 pin, int en)", "void ebm_gpio_route_out(u32 pin, u32 sig, int force_oen)",
        ),
        example="baremetal/apps/mcp_rpc_main.c",
        apps=("mcp_rpc",),
        quirks=(
            "Empty on C5, C6 and P4 on purpose: something else is at these addresses there. C6 and P4 have c6_gpio_write(), p4_gpio_write() "
            "and so on in their own headers, L2. The C5 only has the self-test c5_gpio_test().",
            "Classic ESP32: pins such as GPIO26 and GPIO33 ignore its pull-up. Use a resistor there.",
            "No pull-down and no pin interrupts. Pins to leave alone: guide wiring-safety.",
        ),
    ),
    CapabilitySpec(
        id="gfx",
        name="2D drawing in RGB565: rectangles, sprites with a transparent colour, 50% blending, tile maps, text",
        status="ready_to_call",
        doc_ref=_GRAPHICS,
        keywords="graphics game sprite blit fill tilemap font text number draw screen picture image framebuffer animation simd pie vector ui",
        drivers=("gfx", "graphics", "pie", "simd"),
        chips={
            "s3": "L4 with vector code. Large text and numbers L3", "c3": "L4 for rectangles and text, else L2",
            "esp32": "L2", "c5": "L2", "c6": "L2", "p4": "L2",
        },
        header="baremetal/gfx/ebm_gfx.h",
        sources=("baremetal/gfx/gfx.c", "baremetal/gfx/gfx_font8x8.c", "baremetal/gfx/gfx_pie_s3.S"),
        signatures=(
            "int ebm_fb_init(ebm_fb_t *fb, u16 *pixels, i32 w, i32 h, i32 stride)",
            "void ebm_gfx_fill_rect(ebm_fb_t *fb, i32 x, i32 y, i32 w, i32 h, u16 color)",
            "void ebm_gfx_blit_colorkey(ebm_fb_t *fb, i32 dx, i32 dy, const u16 *src, i32 sw, i32 sh, i32 src_stride, u16 key)",
            "void ebm_gfx_draw_text_scaled(ebm_fb_t *fb, i32 x, i32 y, const char *str, i32 scale, u16 fg)",
            "i32 ebm_gfx_draw_number(ebm_fb_t *fb, i32 x, i32 y, u32 value, i32 scale, u16 fg)",
            "void ebm_gfx_pie_enable(void)",
        ),
        template="gfx_display",
        example="templates/game_2d/main.c",
        apps=("gfx_bench", "gfx_amoled18", "audio_i2c", "toolkit_stress", "game_2d", "gfx_display"),
        performance=(
            "S3 at 240 MHz in internal RAM, in the build before the current one: fill 900.94 MPix/s (7.675x plain C), byte swap 540.80 (15.781x), "
            "opaque blit 416.85 (7.041x), transparent blit 183.18 (3.967x), 50% blend 115.43 (6.288x)",
            "The same build drew a 368 x 448 game scene 212.04 times per second into internal RAM. That is no display rate",
            "S3, full frames in PSRAM without a display, by way of 16-row strips in internal RAM: 73.95 per second at 320 x 480, 69.66 at 368 x 448. "
            "Drawn straight into PSRAM: 52.39 and 48.95",
        ),
        quirks=(
            "Call ebm_gfx_pie_enable() once on each core that draws. ebm_screen_init() does it for the core that calls it.",
            "Vector code only helps if picture and target are equally far from a multiple of 8 pixels.",
            "Do not draw straight into PSRAM: the 32 KiB data cache thrashes. Use strips, see screen-strips.",
            "RGB565 only. It cannot turn, mirror or scale pictures. Displays want the high byte first: ebm_gfx_bswap_span().",
            "Checked by checksums. Nobody has looked at a picture yet.",
        ),
    ),
    CapabilitySpec(
        id="screen-strips",
        name="Pictures larger than the RAM: draw one strip while DMA sends the one before to the display",
        status="ready_to_call",
        doc_ref="docs/BENCH_RESULTS.md#the-templates-for-games-graphics-and-sound-l3",
        keywords="screen frame loop game fps framebuffer double buffer strip tearing animation handheld display draw",
        drivers=("gfx", "graphics", "display", "screen"),
        chips={"s3": "L3 for drawing, L2 for sending meanwhile", "c3": "L2"},
        header="baremetal/gfx/ebm_screen.h",
        sources=(
            "baremetal/gfx/screen.c", "baremetal/gfx/gfx.c", "baremetal/gfx/gfx_font8x8.c", "baremetal/gfx/gfx_pie_s3.S",
            "baremetal/drivers/qspi_display.c", "baremetal/drivers/spi_display.c", "baremetal/drivers/i2c_master.c",
            "baremetal/drivers/i2c_devices.c",
        ),
        signatures=(
            "int ebm_screen_init(ebm_screen_t *s, const ebm_panel_t *panel, int connected, u16 *pixels, i32 rows)",
            "ebm_fb_t *ebm_screen_next(ebm_screen_t *s)", "void ebm_screen_report(ebm_screen_t *s)",
        ),
        template="game_2d",
        example="templates/gfx_display/main.c",
        apps=("game_2d", "gfx_display"),
        performance=(
            "S3, 368 x 448 pixels, drawn only and nothing sent: game_2d 761 to 762 pictures per second, gfx_display 516 to 536",
        ),
        quirks=(
            _SPI_DMA,
            "pixels holds two strips in internal RAM, 16-byte aligned, at most 32,736 bytes each.",
            "Fill all of every strip: an older one is still in it.",
            "ebm_screen_report() never waits for the PC. Its line fits into one USB packet, also with the largest numbers.",
            "Without a display pass connected = 0. It draws and measures all the same.",
        ),
    ),
    CapabilitySpec(
        id="display-co5300",
        name="QSPI display of the Waveshare ESP32-S3-Touch-AMOLED-1.8 V2 (CO5300, 368 x 448)",
        status="ready_to_call",
        doc_ref=_GRAPHICS,
        keywords="qspi display drive screen panel lcd oled amoled waveshare co5300 fps dma brightness tearing sh8601",
        drivers=("display", "qspi", "panel", "screen", "amoled"),
        chips={
            "s3": "L4 in the build before the current one. ebm_panel_start_amoled18(), ebm_panel_start_window_dma() and ebm_panel_set_brightness() are L2",
            "c3": "L2, sending only",
        },
        header="baremetal/drivers/qspi_display.h",
        sources=(
            "baremetal/drivers/qspi_display.c", "baremetal/drivers/spi_display.h", "baremetal/drivers/spi_display.c",
            "baremetal/drivers/i2c_master.c", "baremetal/drivers/i2c_devices.c",
        ),
        signatures=(
            "int ebm_panel_start_amoled18(ebm_panel_t *p)",
            "int ebm_panel_start_window_dma(const ebm_panel_t *p, u16 x0, u16 y0, u16 w, u16 h, const u16 *rgb565_be, "
            "ebm_gdma_tx_desc_t *descs, u32 max_descs)",
            "int ebm_spi_disp_wait_dma(void)", "int ebm_panel_set_brightness(const ebm_panel_t *p, u8 level)",
        ),
        template="gfx_display",
        example="baremetal/apps/game_demo_s3_main.c",
        apps=("gfx_amoled18", "game_2d", "gfx_display"),
        performance=(
            "Bus to the CO5300 with both cores, in the build before the current one: 119.60 FPS at 80 MHz (39.436 MB/s), 60.13 at 40 MHz, "
            "30.14 at 20 MHz. The bus was measured, not the picture",
        ),
        quirks=(
            _SPI_DMA,
            "I2S sound uses GDMA channel 1 and runs beside it.",
            "Only version 2 of the board. On any other, also version 1 with its SH8601, ebm_panel_start_amoled18() returns 0 and leaves the display pins alone.",
            "Call ebm_spi_disp_wait_dma() before you touch the pixels again or send anything else. ebm_panel_push_window_dma() takes the same arguments and waits itself.",
            "Pictures can tear, because the TE pin is not used. Nobody has looked at the glass yet.",
        ),
    ),
    CapabilitySpec(
        id="touch",
        name="Touch screens (CST816, CST820, FT3168, FT6336) and the TCA9554 I/O chip, over I2C",
        status="ready_to_call",
        doc_ref=_READY,
        keywords="touch touchscreen finger tap capacitive cst816 cst820 ft3168 ft6336 tca9554 expander input",
        drivers=("touch", "i2c"),
        chips={
            "s3": "L4 in the build before the current one, with a CST820 and a TCA9554",
            "c3": "L2, none connected yet", "esp32": "L2, none connected yet",
        },
        header="baremetal/drivers/i2c_devices.h",
        sources=("baremetal/drivers/i2c_devices.c", "baremetal/drivers/i2c_master.c"),
        signatures=(
            "ebm_i2c_err_t ebm_touch_read(u8 addr7, u16 max_x, u16 max_y, ebm_touch_pt_t *out)",
            "ebm_i2c_err_t ebm_tca9554_write_reg(u8 addr7, u8 reg, u8 val)",
            "ebm_i2c_err_t ebm_i2c_read_reg8(u8 addr7, u8 reg, u8 *val)",
        ),
        template="gfx_display",
        apps=("gfx_amoled18", "game_2d", "gfx_display"),
        quirks=(
            "After ebm_panel_start_amoled18() the bus is open already. Otherwise call ebm_i2c_init() first.",
            "The touch chip answers. Nobody has checked whether it finds a finger in the right place.",
        ),
    ),
    CapabilitySpec(
        id="i2c-master",
        name="I2C master: read and write the registers of sensors and other chips",
        status="ready_to_call",
        doc_ref=_READY,
        keywords="i2c iic twi bus sda scl scan address register sensor module breakout qwiic 400khz",
        drivers=("i2c",),
        chips={
            "s3": "L4. Six chips answered in the build before the current one", "c3": "L4, with an empty bus", "esp32": "L4, with an empty bus",
        },
        header="baremetal/drivers/i2c_master.h",
        sources=("baremetal/drivers/i2c_master.c",),
        signatures=(
            "ebm_i2c_err_t ebm_i2c_init(u32 pin_sda, u32 pin_scl, u32 bus_hz)", "ebm_i2c_err_t ebm_i2c_probe(u8 addr7)",
            "ebm_i2c_err_t ebm_i2c_write(u8 addr7, const u8 *tx, u32 tx_len)",
            "ebm_i2c_err_t ebm_i2c_write_read(u8 addr7, const u8 *tx, u32 tx_len, u8 *rx, u32 rx_len)",
            "u32 ebm_i2c_scan(u32 found_bitmap[4])",
        ),
        example="baremetal/drivers/i2c_devices.c",
        apps=("mcp_rpc", "gfx_amoled18", "gfx_bench", "audio_i2c", "dac_audio", "game_2d", "gfx_display"),
        quirks=(
            "One bus, I2C0, at 100,000 or 400,000 Hz. At most 31 bytes at a time, 30 for the write part of ebm_i2c_write_read(). Your program waits for them.",
            "Only built so far (L2): ebm_i2c_scan() and ebm_i2c_read(), and on C3 and classic ESP32 also ebm_i2c_write().",
            "Not on C5, C6 and P4. The C5 only has the scan of its bring-up, c5_i2c0_scan().",
        ),
    ),
    CapabilitySpec(
        id="synth",
        name="Synthesizer: four voices of sine, square, triangle or noise, each with an envelope",
        status="ready_to_call",
        doc_ref="docs/BENCH_RESULTS.md#the-templates-for-games-graphics-and-sound-l3",
        keywords="synthesizer synth audio sound play music note tone beep melody polyphonic voice adsr envelope oscillator chiptune",
        drivers=("audio", "synth", "sound"),
        chips={"s3": "L4", "c3": "L4", "esp32": "L4", "c5": "L2", "c6": "L2", "p4": "L2"},
        header="baremetal/audio/ebm_audio.h",
        sources=("baremetal/audio/audio_synth.c",),
        signatures=(
            "void ebm_synth_init(ebm_synth_t *s, u32 sample_rate_hz)",
            "void ebm_synth_note_on(ebm_synth_t *s, u32 voice_idx, ebm_wave_t wave, u32 freq_hz, u16 gain, u16 attack_step, u16 decay_step, "
            "u16 sustain_level, u16 release_step, u8 duty)",
            "void ebm_synth_note_off(ebm_synth_t *s, u32 voice_idx)",
            "void ebm_synth_render_i16(ebm_synth_t *s, i16 *out_pcm, u32 count)",
        ),
        template="synth_audio",
        apps=("gfx_bench", "audio_i2c", "dac_audio", "toolkit_stress", "gfx_amoled18", "synth_audio", "game_2d"),
        performance=("The synth_audio template takes 1% of the CPU on the S3, 2% on the C3 and 3% on the classic ESP32, from RAM",),
        quirks=(
            "Needs a way out of the chip: i2s-audio on S3 and C3, dac-audio on the classic ESP32.",
            "Notes are in whole Hz. templates/synth_audio/main.c shows how to get low ones exactly. It is also the only program with ebm_synth_note_off(), so that is L3.",
            "No fifth voice, no effects, no recorded sounds. Nobody has listened to it yet.",
        ),
    ),
    CapabilitySpec(
        id="i2s-audio",
        name="Sound out on ESP32-S3 and C3: an I2S amplifier, or a single pin with a filter",
        status="ready_to_call",
        doc_ref="docs/DEVELOPER_CAPABILITIES.md#new-taken-out-of-the-demos",
        keywords="i2s audio sound speaker amplifier max98357a play playback output pcm dma sdm sigma-delta bclk lrc",
        drivers=("audio", "i2s", "sdm", "sound"),
        chips={
            "s3": "L4 in blocks of 8 ms and from a single pin. Without an end (ebm_i2s_ring_*) L3",
            "c3": "L4 in blocks of 8 ms and from a single pin. Without an end (ebm_i2s_ring_*) L3",
        },
        header="baremetal/audio/ebm_audio.h",
        sources=("baremetal/audio/audio_hw.c", "baremetal/drivers/spi_display.c"),
        signatures=(
            "int ebm_i2s_tx_init(const ebm_i2s_cfg_t *cfg)",
            "int ebm_i2s_ring_start(ebm_i2s_ring_t *r, i16 *stereo_frames, u32 block_bytes)",
            "i16 *ebm_i2s_ring_next(ebm_i2s_ring_t *r)", "void ebm_i2s_tx_stop(void)",
            "int ebm_i2s_calc_clkm(u32 src_hz, u32 sample_rate_hz, ebm_i2s_clk_plan_t *out)",
            "int ebm_sdm_init(u32 gpio_pin, u32 channel, u8 prescale)", "void ebm_sdm_write_i8(u32 channel, i8 duty)",
        ),
        template="synth_audio",
        apps=("gfx_bench", "audio_i2c", "toolkit_stress", "synth_audio", "game_2d"),
        performance=("A version of synth_audio with counters: no block came late on S3 and C3",),
        quirks=(
            "Takes I2S0 and GDMA channel 1. A display on channel 0 runs beside it.",
            "Fill each block again within 3 blocks, or old sound is heard again.",
            "The real rate can differ: 16,000 is 16,026, but 44,100 is 44,643, a fifth of a semitone too high. ebm_i2s_calc_clkm() tells you.",
            "synth_audio expects BCLK on GPIO4, LRC on GPIO5 and DIN on GPIO6.",
            "Single pin: your program writes every value on time. Nothing was measured at the pin.",
        ),
    ),
    CapabilitySpec(
        id="dac-audio",
        name="Sound from the 8-bit DAC of the classic ESP32, on GPIO25",
        status="ready_to_call",
        doc_ref="docs/BENCH_RESULTS.md#classic-esp32-lx6-8-bit-dac1--level-2-asm-isr-dac_audio",
        keywords="dac audio sound speaker amplifier play playback output analog waveform gpio25",
        drivers=("audio", "dac", "sound"),
        chips={"esp32": "L4, with the values read back"},
        header="baremetal/audio/ebm_audio.h",
        sources=("baremetal/audio/audio_hw.c", "baremetal/audio/audio_dac_lx6_isr.S", "baremetal/drivers/spi_display.c", "baremetal/drivers/ebm_spsc.h"),
        signatures=(
            "int ebm_dac_lx6_init(u32 channel_mask)", "int ebm_dac_lx6_irq_start(u32 sample_rate_hz, ebm_spsc_u8_t *ring)",
            "void ebm_dac_lx6_irq_stop(void)", "u32 ebm_dac_lx6_isr_underruns(void)",
            "int ebm_spsc_u8_push(ebm_spsc_u8_t *r, u8 val)", "u8 ebm_audio_i16_to_dac_u8(i16 sample)",
        ),
        template="synth_audio",
        example="baremetal/apps/dac_audio_esp32_main.c",
        apps=("dac_audio", "synth_audio"),
        performance=("A version of synth_audio with counters: one sample was missing at the very start, and none of the 959,489 after it",),
        quirks=(
            _TG0,
            "1,000 to 40,000 samples per second, 8 bits.",
            "The pin is too weak for a speaker: connect it to the input of an amplifier. Nobody has listened to it yet.",
        ),
    ),
    CapabilitySpec(
        id="dual-core",
        name="Second core: run a function on it, with lock-free queues between the two",
        status="ready_to_call",
        doc_ref=_READY,
        keywords="dual core multicore cpu1 appcpu parallel thread task worker queue fifo ring buffer spsc speedup smp",
        drivers=("cpu1", "spsc", "multicore", "queue"),
        chips={"s3": "L4", "esp32": "L4 with the 8-bit queue (ebm_spsc_u8_*), the 16-bit one is L2"},
        header="baremetal/drivers/cpu1_rt.h",
        sources=("baremetal/drivers/cpu1_rt.c", "baremetal/drivers/cpu1_entry.S", "baremetal/drivers/ebm_spsc.h"),
        signatures=(
            "int ebm_cpu1_start(ebm_cpu1_fn_t fn)", "void ebm_cpu1_stop(void)",
            "int ebm_spsc_i16_init(ebm_spsc_i16_t *r, i16 *storage, u32 cap)",
            "u32 ebm_spsc_i16_push_many(ebm_spsc_i16_t *r, const i16 *src, u32 n)", "int ebm_spsc_i16_pop(ebm_spsc_i16_t *r, i16 *out)",
            "int ebm_spsc_u8_push(ebm_spsc_u8_t *r, u8 val)",
        ),
        template="dualcore_sram0",
        example="baremetal/apps/live_scope_main.c",
        apps=("live_scope", "dsp_rmt", "split_bank", "dac_audio", "split_bank_bench", "dualcore_sram0"),
        performance=("S3: the same checksum work is 1.982x as fast on two cores as on one. Classic ESP32: see sram0-code-bank",),
        quirks=(
            "Classic ESP32: two cores that fetch code from one SRAM bank keep waiting for each other. Give the second one a bank of its own: sram0-code-bank.",
            "One writer and one reader per queue. Its size has to be a power of two.",
            "On the S3, vector code needs ebm_pie_dsp_enable() on the second core, too.",
            "ebm_cpu1_start() restarts the core, so it runs one function at a time. Its stack has 8 KiB.",
        ),
    ),
    CapabilitySpec(
        id="sram0-code-bank",
        name="Two cores at full speed on the classic ESP32: EBM_SRAM0 gives the second one its own code bank",
        status="ready_to_call",
        doc_ref="docs/TOOLKIT_GUIDE.md#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank",
        keywords="dual core multicore parallel speedup contention stall slow bank sram sram0 sram1 split_bank memory lx6 iram",
        drivers=("split_bank", "sram0", "multicore"),
        chips={"esp32": "L4"},
        header="baremetal/core/split_bank.h",
        signatures=("EBM_SRAM0 static u32 filter_core1(u32 first, u32 last) { return filter(first, last); }",),
        template="dualcore_sram0",
        example="baremetal/apps/split_bank_main.c",
        apps=("split_bank", "split_bank_bench", "dualcore_sram0"),
        performance=(
            "Four jobs limited by fetching code, two cores against one on an ESP32-D0WD-V3 at 160 MHz: 1.98x to 2.00x with a code bank each, "
            "1.04x to 1.50x from one shared bank. A frame copy limited by data RAM stays at 1.25x either way",
        ),
        quirks=(
            "Mark only the copy for the second core, not both.",
            "It does not help where data RAM is the limit. Give each core's data a 32 KiB block of its own: __attribute__((aligned(32768))).",
            "Room for 96 KiB from 0x40080000. smp_ipc.c uses the memory right above it.",
            "Constants, variables and stacks stay in data RAM. Functions from other files stay outside, and the build lists them.",
            "Not measured: 240 MHz, other boards and chip revisions.",
        ),
    ),
    CapabilitySpec(
        id="pie-dsp",
        name="FIR filter, window, dot product and squared magnitude: SIMD on the ESP32-S3, the same bits in plain C elsewhere",
        status="ready_to_call",
        doc_ref="docs/TOOLKIT_GUIDE.md#9-vector-dsp-kernels-on-the-esp32-s3-dsppie_kernelsh-apppie_dsp_bench",
        keywords="filter fir low-pass high-pass band-pass lowpass highpass bandpass smooth denoise convolution correlate energy dsp simd pie vector q15 signal process processing continuous",
        drivers=("pie", "simd", "dsp", "fir", "filter", "vector"),
        chips={
            "s3": "L4", "c3": "L4 for the dot product, else L2", "esp32": "L4 for the dot product, else L2",
            "c5": "L4 for the dot product, else L2", "c6": "L2",
        },
        header="baremetal/dsp/pie_kernels.h",
        sources=("baremetal/dsp/pie_kernels_c99.c", "baremetal/dsp/pie_kernels_s3.S"),
        signatures=(
            "void ebm_pie_dsp_enable(void)", "void ebm_pie_fir_q15(const i16 *x, const i16 *h, i16 *y, u32 n_out, u32 n_taps)",
            "void ebm_pie_window_q15(const i16 *in, const i16 *win, i16 *out, u32 n)",
            "i64 ebm_pie_dot_i16(const i16 *a, const i16 *b, u32 n)", "void ebm_pie_cmag2_i16(const i16 *iq, u32 *out_mag2, u32 n_pairs)",
        ),
        template="pie_stream",
        example="baremetal/apps/pie_dsp_bench_main.c",
        apps=("pie_dsp_bench", "rf_sense", "pie_stream"),
        performance=(
            "S3 at 240 MHz against plain C at -O2 (not against esp-dsp): dot product 29.4x (0.375 cycles per sample), window 23.8x (0.673), "
            "64-tap FIR 12.6x (0.917 cycles per tap), squared magnitude 3.6x (2.21)",
        ),
        quirks=(
            "Call ebm_pie_dsp_enable() once on each core that uses them.",
            "Fast path: buffers aligned to 16 bytes, for the FIR its coefficients h, with 8 to 504 taps. Anything else gives the same result, more slowly.",
            "x holds n_out + n_taps - 1 samples. In a stream, put the last n_taps - 1 of each block in front of the next.",
            "An asymmetric filter needs its coefficients in reverse order.",
        ),
    ),
    CapabilitySpec(
        id="fft",
        name="FFT with 256 or 1,024 points, Hann window, magnitudes and peak",
        status="ready_to_call",
        doc_ref=_PILLARS,
        keywords="fft fourier spectrum frequency analyzer analyser analysis bins hann pitch vibration dsp simd pie q15",
        drivers=("fft", "dsp", "pie", "simd", "vector"),
        chips={
            "s3": "L4 with vector code", "c3": "L4", "esp32": "L4 for the FFT itself, L2 for magnitudes and peak",
            "c5": "L4 for the FFT itself, L2 for magnitudes and peak", "c6": "L2",
        },
        header="baremetal/dsp/ebm_fft.h",
        sources=("baremetal/dsp/fft_q15.c", "baremetal/dsp/fft_pie_s3.S"),
        signatures=(
            "void ebm_fft_pie_enable(void)", "int ebm_fft_q15_pie(const i16 *in_real, i16 *out_cplx, u32 n, int apply_hann)",
            "void ebm_fft_mag_q15(const i16 *cplx, u16 *mag_out, u32 n_half)",
            "u32 ebm_fft_peak_bin(const u16 *mag, u32 start_bin, u32 end_bin, u16 *out_peak)",
        ),
        example="baremetal/apps/dsp_rmt_s3_main.c",
        apps=("dsp_rmt", "rf_sense"),
        performance=("S3: 256 points in 61.51 us (6.828x plain C), 1,024 points in 252.82 us (7.905x)",),
        quirks=(
            "Call ebm_fft_pie_enable() once on each core that uses it. Other chips run plain C with the same bits.",
            "Vector code needs both buffers aligned to 16 bytes. out_cplx holds 2 x n values.",
            "The result is divided by n.",
        ),
    ),
    CapabilitySpec(
        id="capture-stream",
        name="Samples to the PC over USB without loss, raw or compressed",
        status="ready_to_call",
        doc_ref="docs/USB_THROUGHPUT.md#lossless-capture-on-the-esp32-s3",
        keywords="stream send transfer log logger record continuous samples data results computer pc host usb serial jtag 63 64 bytes packet fast lossless compress ebm1",
        drivers=("usb", "stream", "ebm1", "capture"),
        chips={"s3": "L4. Over the second USB controller L3"},
        header="baremetal/drivers/capture_stream.h",
        sources=(
            "baremetal/drivers/capture_stream.c", "baremetal/drivers/usb_packets.c", "baremetal/drivers/usb_packets.h",
            "baremetal/drivers/crc32c.c", "usb/src/iq_codec_rice.c", "baremetal/dsp/rice_pie_s3.S",
        ),
        signatures=(
            "void ebm_capture_start(ebm_capture_t *c)",
            "int ebm_capture_send(ebm_capture_t *c, u32 codec, u32 lanes, const i16 *x, u32 n)",
            "int ebm_capture_finish(ebm_capture_t *c, int ok)", "int ebm_usb_write(const u8 *p, u32 n, int end)",
        ),
        template="pie_stream",
        example="On the PC: host/ebm_stream.py. In the new folder, make record PORT=... saves and checks a capture",
        apps=("capture_stream", "live_scope", "otg_stream", "pie_stream"),
        performance=(
            "Setup A, an S3 straight on a PC with an AMD 500 series controller: 455,000 raw or 819,000 compressed samples per second from memory. "
            "Setup B, another S3 board behind a USB hub on another PC, with the build before: 306,000 and 650,000. That does not show what a hub costs",
            "Packets of 63 instead of 64 bytes made an Arduino program on setup A 3.2x as fast with raw samples: 829 KB/s against 259 KB/s",
        ),
        quirks=(
            "Use packets of 63 bytes (EBM_USB_PACKET), not 64: after a full one, the next is too late on setup A. In the C3 and C5 cases that were measured, "
            "63 bytes cost about the missing byte or nothing. Other PCs and hubs may differ.",
            "ebm_capture_send() blocks until the port has the block. Fill the next one by DMA or on the other core, as live_scope_main.c does.",
            "Print nothing between ebm_capture_start() and ebm_capture_finish().",
            "If the PC stops reading, ebm_capture_send() waits up to 10 s and returns 0. Count what you skip in dropped and samples, and the PC rejects the capture.",
            "Up to 1,024 signed 16-bit samples per block. Compressed, 512 was faster on setup A and 1,024 on B. ESP32-S3 only: other chips have ebm1-frames.",
        ),
    ),
    CapabilitySpec(
        id="usb-otg-bulk",
        name="Faster USB to the PC over the second controller (USB-OTG), only from RAM",
        status="ready_to_call",
        doc_ref="docs/USB_THROUGHPUT.md#over-the-other-usb-controller-otg_stream",
        keywords="usb otg bulk dwc2 native faster throughput stream send samples data computer pc host",
        drivers=("usb", "otg", "dwc2", "stream"),
        chips={"s3": "L3, from RAM only"},
        header="baremetal/drivers/dwc2_otg_s3.h",
        sources=("baremetal/drivers/dwc2_otg_s3.c",),
        signatures=("int ebm_otg_open(u32 seconds)", "void ebm_otg_begin(void)", "int ebm_otg_poll(void)", "void ebm_otg_close(void)"),
        example="baremetal/apps/otg_stream_main.c, with host/otg_capture.py on the PC",
        apps=("otg_stream",),
        performance=(
            "1,024 KB per second from memory, straight on a Linux PC with an AMD 500 series controller: 505,000 raw or 1,831,000 compressed samples per second. "
            "5 of 5 captures complete",
        ),
        quirks=(
            "RAM images only. It takes the USB pins from the serial port, which was back 0.7 to 0.8 s after a capture, with the chip in its ROM loader. Close every program that has the port open.",
            "Link it instead of usb_packets.c: ebm_usb_write() and capture_stream.h then send over it.",
            "Call ebm_otg_poll() at least every 0.5 ms while sending. A link lasts 1 to 60 s.",
            "The way back by watchdog after a hang has only run with a simulated chip.",
            "A vendor interface for host/otg_capture.py on Linux, no serial port, and its USB number is only for private tests.",
        ),
    ),
    CapabilitySpec(
        id="ebm1-frames",
        name="Samples to the PC in checked EBM1 frames from any chip, and CRC-32C",
        status="ready_to_call",
        doc_ref="docs/USB_THROUGHPUT.md#wire-contract",
        keywords="telemetry frame protocol send log samples computer pc host serial uart checksum crc crc32c ebm1",
        drivers=("ebm1", "telemetry", "crc", "stream"),
        chips={"s3": "L4", "c3": "L4", "esp32": "L4", "c5": "L2", "c6": "L2", "p4": "L2"},
        header="baremetal/drivers/ebm_telemetry.h",
        sources=("baremetal/drivers/ebm_telemetry.c",),
        signatures=(
            "void ebm_stream_init(ebm_stream_out_t *st, ebm_byte_sink_t sink, void *ctx)",
            "int ebm_stream_emit_i16(ebm_stream_out_t *st, const i16 *samples, u32 sample_count)",
            "int ebm_stream_close(ebm_stream_out_t *st, int finalized_ok)", "void ebm_serial_sink(void *ctx, u8 byte)",
            "u32 ebm_crc32c_update(u32 crc, const u8 *buf, u32 len)",
        ),
        example="On the PC: host/ebm_stream.py",
        apps=("sec_bus", "dac_audio", "mcp_rpc", "audio_i2c", "gfx_bench", "toolkit_stress"),
        performance=("S3 straight on a PC with an AMD 500 series controller: 98,000 raw samples per second this way, 455,000 with capture-stream",),
        quirks=(
            "1 to 512 samples per frame. Print nothing between the first frame and ebm_stream_close().",
            "ebm_serial_sink() goes through put(): a byte that nobody reads for 0.2 s is lost. The PC finds the wrong checksum, the chip does not notice.",
            "Classic ESP32: its serial port at 115,200 baud carries at most 11,520 bytes per second.",
            "ebm_crc32c() in baremetal/drivers/crc32c.h is a faster CRC-32C with 4 KiB of tables. Call ebm_crc32c_init() before it.",
        ),
    ),
    CapabilitySpec(
        id="timestamp-clock",
        name="Clocks for timestamps, at 16 MHz and 40 MHz, that do not start over as cycles() does",
        status="ready_to_call",
        doc_ref="docs/BENCH_RESULTS.md#comparing-clocks-rx_timing-l3-and-l4",
        keywords="timestamp clock timer microsecond uptime systimer timg0 64-bit wrap drift crystal ppm measure interval",
        drivers=("timer", "systimer", "clock"),
        chips={"s3": "L4", "c3": "L4", "c5": "L4", "c6": "L2"},
        header="baremetal/radio/rx_timing.h",
        sources=("baremetal/radio/rx_timing.c",),
        signatures=(
            "int ebm_rx_timing_hw_init(void)", "int ebm_rx_timing_read_systimer52(u64 *out_ticks)",
            "int ebm_rx_timing_read_timg0_54(u64 *out_ticks)",
        ),
        example="baremetal/apps/rx_timing_main.c",
        apps=("rx_timing",),
        quirks=(
            _TG0,
            "64-bit division does not link. Shift instead: 16 ticks of the 16 MHz clock are 1 us.",
            "It uses no radio. The functions for Wi-Fi beacons only work on data that you hand to them.",
        ),
    ),
    CapabilitySpec(
        id="crypto",
        name="AES-256, SHA-256 and random numbers in hardware",
        status="ready_to_call",
        doc_ref=_PILLARS,
        keywords="crypto encryption encrypt decrypt aes ctr ecb sha sha256 hash hmac random rng trng entropy security",
        drivers=("crypto", "aes", "sha", "rng", "trng"),
        chips={"s3": "L4", "c3": "L4"},
        header="baremetal/drivers/crypto_hw.h",
        sources=("baremetal/drivers/crypto_hw.c", "baremetal/drivers/ebm_telemetry.c"),
        signatures=(
            "void ebm_aes_hw_enable(void)", "int ebm_aes256_hw_ctr_blocks(const u8 key[32], u8 ctr[16], const u8 *in, u8 *out, u32 n_blocks)",
            "void ebm_sha_hw_enable(void)", "int ebm_sha256_hw_oneshot(const u8 *data, u32 len, u8 out[32])",
            "int ebm_rng_hw_sample(u32 *out_words, u32 n_words, ebm_rng_stats_t *st)",
        ),
        example="baremetal/apps/sec_bus_main.c",
        apps=("sec_bus", "toolkit_stress"),
        performance=("AES-256-CTR: 12.887 MB/s on the S3, 10.880 on the C3. SHA-256: 38.334 MB/s on the S3, 19.93 on the C3 from flash",),
        quirks=(
            "ebm_rng_hw_sample() takes over the ADC and resets it afterwards: not during a measurement.",
            "The random numbers are not certified for anything.",
        ),
    ),
    CapabilitySpec(
        id="rsa",
        name="RSA in hardware: modular exponentiation with up to 2,048 bits",
        status="ready_to_call",
        doc_ref=_ACCEL,
        keywords="rsa bignum mpi modexp montgomery public key signature verify crypto security",
        drivers=("rsa", "mpi", "crypto"),
        chips={"s3": "L4", "c3": "L4", "esp32": "L4"},
        header="baremetal/drivers/rsa_mpi_hw.h",
        sources=("baremetal/drivers/rsa_mpi_hw.c", "baremetal/drivers/ebm_telemetry.c"),
        signatures=(
            "void ebm_rsa_hw_enable(void)",
            "int ebm_rsa_hw_modexp(u32 *z, const u32 *x, const u32 *y, const u32 *m, const u32 *r2, u32 m_prime, u32 n_words)",
            "u32 ebm_rsa_calc_m_prime(u32 m0)", "void ebm_rsa_calc_r2_mod_m(u32 *r2, const u32 *m, u32 n_words)",
        ),
        example="baremetal/apps/accel_suite_main.c",
        apps=("accel_suite",),
        performance=("2,048 bits: 162.9 ms on S3 and C3, 114.9 ms on the classic ESP32. In plain C 1,402 ms (S3), 3,287 ms (C3) and 2,816 ms",),
        quirks=(
            "Keep R^2 with the key: computing it for a single operation can cost more than the hardware saves.",
            "Classic ESP32 with the exponent 65537: plain C is faster, 20.5 ms against 114.9 ms.",
        ),
    ),
    CapabilitySpec(
        id="opi-psram",
        name="8 MiB of octal PSRAM on an ESP32-S3R8",
        status="ready_to_call",
        doc_ref="baremetal/OPI.md",
        keywords="psram spiram external memory octal opi ram large buffer framebuffer cache aps6408l handoff mr8 heap",
        drivers=("psram", "opi"),
        chips={"s3": "L4, on one board"},
        header="baremetal/drivers/opi_psram.h",
        sources=("baremetal/drivers/opi_psram.c",),
        signatures=(
            "int ebm_opi_map_80mhz(u32 *out_init_mr4589)", "int ebm_opi_dcache_sync(u32 addr, u32 len, u32 cmd)",
            "int ebm_opi_safe_handoff(u32 *out_final_mr0123, u32 *out_final_mr4589)",
        ),
        example="baremetal/apps/toolkit_stress_main.c",
        apps=("toolkit_stress", "edma40_zero_discard", "sci_instrument"),
        performance=(
            "Full frames without a display, by way of 16-row strips in internal RAM and with cache writeback: 73.95 per second at 320 x 480, 69.66 at 368 x 448",
        ),
        quirks=(
            "Call ebm_opi_safe_handoff() before you stop: it sets MR8[2:0]=5 again. If the program is cut off earlier, other firmware can fail until the power has been off.",
            "ebm_opi_map_80mhz() puts it at 0x3C800000 and overwrites 256 KiB of it as a test.",
            "With DMA, write the cache back before it reads (cmd 2) and invalidate it after it wrote (cmd 1): ebm_opi_dcache_sync().",
            "GPIO26 and GPIO33 to GPIO37 belong to it. An ESP32-S3R2 has 2 MiB of another kind: quad-psram.",
        ),
    ),
    CapabilitySpec(
        id="sx1262-rx",
        name="SX1262 receiver of the Heltec WiFi LoRa 32 V4.3: frequency, signal strength, listening for LoRa",
        status="ready_to_call",
        doc_ref="docs/RF_EVIDENCE.md#sx1262",
        keywords="lora sx1262 radio receiver rx rssi heltec 868 915 433 mhz subghz sweep spectrum gfsk semtech antenna",
        drivers=("sx1262", "lora", "radio"),
        chips={"s3": "L4 for the driver. Radio tier 2: no outside signal received or decoded yet"},
        header="baremetal/drivers/sx1262_rx.h",
        sources=("baremetal/drivers/sx1262_rx.c",),
        signatures=(
            "void ebm_sx1262_default_heltec_v43_pins(ebm_sx1262_pins_t *pins)",
            "int ebm_sx1262_init_bus(ebm_sx1262_t *dev, const ebm_sx1262_pins_t *pins, u32 spi_hz)",
            "void ebm_sx1262_set_fem_rx(ebm_sx1262_t *dev, int lna_on)", "int ebm_sx1262_set_rf_freq(ebm_sx1262_t *dev, u32 freq_hz)",
            "int ebm_sx1262_get_rssi_inst(ebm_sx1262_t *dev, u8 *rssi_raw)",
        ),
        example="baremetal/apps/sx1262_rx_main.c",
        apps=("sx1262_rx",),
        performance=("Locked at every point tried from 37.0 to 1430.0 MHz. Locking is not receiving",),
        quirks=(
            "The board's own firmware transmits LoRa near 868 MHz by itself as soon as it starts, about every 7 s for at least 45 s. That band is licensed in the US. "
            "Unless you may transmit there, never let it start: keep APP=heltec_park in flash.",
            "Receive only: the driver refuses transmit commands. Keep GPIO5 and GPIO46 low.",
            _SPI_DMA,
        ),
    ),
    CapabilitySpec(
        id="c5-radio",
        name="Receive-only radio of the ESP32-C5: raw I/Q at 2.4 and 5 GHz, only from RAM",
        status="ready_to_call",
        doc_ref="docs/C5_RADIO.md",
        keywords="radio sdr receiver iq 2.4ghz 5ghz ghz tune pll spectrum waterfall rtl_tcp wifi bluetooth lte antenna libphy",
        drivers=("radio", "sdr", "rf"),
        chips={"c5": "L3, from RAM only"},
        header="baremetal/c5/rf_rx.h",
        sources=("baremetal/c5/rf_rx.c", "baremetal/c5/rf_math.c", "baremetal/c5/stream.c"),
        signatures=(
            "int c5_rf_rx_init(void)",
            "int c5_rfpll_tune_rx(u32 freq_mhz, u8 band_5g, i8 tm7_override, u32 sdm_override, c5_rfpll_point_t *out)",
            "int c5_rx_set_lna_vga(u8 band_5g, u32 freq_mhz, int lna_on, u32 lna_mix, u32 vga_therm)",
            "int c5_rx_iq_window(u32 n_samples, int fast_rearm, i32 *out_sum_i, i32 *out_sum_q, u32 *out_p_sum, u32 *out_int_cyc)",
            "int c5_rx_tx_is_clean(void)", "void c5_rf_rx_deinit(void)",
        ),
        example="baremetal/apps/live_sdr_c5_main.c, with host/sdr_bridge.py or web/sdr.html on the PC",
        apps=("live_sdr", "rf_rx", "c5_iq_probe"),
        performance=("live_sdr: 250,000 samples per second with 8 bits each for I and Q, 480,000 with 4 or 1,920,000 with 1. No frame lost in 20 streams of one session",),
        quirks=(
            "The PLL tunes 2096 to 2826 and 4730 to 6364 MHz. Tuning is not receiving: outside signals were confirmed at 17 frequencies from 2120 to 2600.55 MHz "
            "and at 5220 and 5745 MHz. Elsewhere none was shown in the setups that were tried.",
            "RAM images only: a reset ends the reception, and the board's own firmware is back.",
            "Under Apache-2.0 only. Its register sequence was worked out by analysing Espressif's libphy.a, which is under Apache-2.0. The library is not linked and not needed.",
            "Receive only: it refuses the transmitter's power, clock and analog blocks. That is a check inside the chip, not a measurement of its spectrum.",
            "Check the return value of c5_rfpll_tune_rx(), and tune 30 kHz or more beside a signal. Then set the gain. For the highest one, the programs here call "
            "c5_rx_set_lna_vga(band_5g, freq_mhz, 1, band_5g ? 487u : 63u, 0x7Fu).",
            "At 2.4 GHz, humps about every 20 kHz around the middle come and go. They are no radio signal. Their source has not been isolated.",
        ),
    ),
    CapabilitySpec(
        id="sdr-decimator",
        name="Decimation filter for I/Q samples: from 8 or 16 million per second to 100,000 to 500,000",
        status="ready_to_call",
        doc_ref="docs/TOOLKIT_GUIDE.md#10-software-radio-dspsdr_decimh-appsdr_dsp_bench",
        keywords="sdr decimate downsample resample cic halfband baseband iq radio filter simd pie rtl_tcp harmonic",
        drivers=("sdr", "dsp", "pie", "simd"),
        chips={"s3": "L4 with vector code", "c3": "L4", "c5": "L4", "c6": "L2"},
        header="baremetal/dsp/sdr_decim.h",
        sources=("baremetal/dsp/sdr_decim.c", "baremetal/dsp/sdr_decim_s3.S", "baremetal/dsp/harmonic_sdr.h"),
        signatures=(
            "int ebm_sdr_decim_init(ebm_sdr_decim_t *d, u32 fs_in, u32 fs_out, u32 fmt, u32 gain)",
            "u32 ebm_pie_sdr_decim(ebm_sdr_decim_t *d, const u8 *in, u32 n, i16 *out)",
        ),
        example="baremetal/apps/sdr_dsp_bench_main.c",
        apps=("sdr_dsp_bench",),
        performance=(
            "Highest rate without a loss, with computed samples and USB: 400,000 per second on the S3, 250,000 on the C5, 100,000 on the C3 and only from 8 million",
            "S3, from 16 million to 250,000 samples per second: 4.7 cycles per input sample with vector code, 13.9 in plain C",
        ),
        quirks=(
            "No receiver feeds it yet: c5-radio has filters of its own.",
            "On the S3 call ebm_pie_dsp_enable() first. The input is fast if it is aligned to 16 bytes and a multiple of 16 samples.",
            "out needs room for n * fs_out / fs_in + EBM_SDR_BURST samples, I and Q each.",
            "harmonic_sdr.h only plans reception through harmonics of a mixer. On the C5 nothing from outside came in through one.",
        ),
    ),
    CapabilitySpec(
        id="rf-sense",
        name="Motion and breathing in one changing signal, such as the output of a radar module",
        status="ready_to_call",
        doc_ref="docs/TOOLKIT_GUIDE.md#11-motion-and-breathing-dsprf_senseh-apprf_sense",
        keywords="motion presence breathing respiration occupancy radar csi human detect activity",
        drivers=("rf_sense", "radar", "csi"),
        chips={
            "s3": "L4, with computed signals", "c3": "L4, with computed signals", "esp32": "L4, with computed signals",
            "c5": "L4, with computed signals", "c6": "L2",
        },
        header="baremetal/dsp/rf_sense.h",
        sources=(
            "baremetal/dsp/rf_sense.c", "baremetal/dsp/fft_q15.c", "baremetal/dsp/fft_pie_s3.S", "baremetal/dsp/pie_kernels_c99.c",
            "baremetal/dsp/pie_kernels_s3.S",
        ),
        signatures=(
            "int rf_sense_init(rf_sense_t *s, u32 kind, u32 n_sub, u32 rate_hz)",
            "int rf_sense_push_scalar(rf_sense_t *s, i32 value, u32 dt_us)", "int rf_sense_push_csi_i8(rf_sense_t *s, const i8 *iq, u32 dt_us)",
            "u32 rf_sense_line(const rf_sense_t *s, const char *source, char *out)",
        ),
        example="baremetal/apps/rf_sense_main.c",
        apps=("rf_sense",),
        performance=("A frame of 64 subcarriers takes 97 us on the S3, 144 us on the C5, 240 us on the classic ESP32, 270 to 279 us on the C3, on average",),
        quirks=(
            "Nobody has tried it in a real room. Not for medical or safety use.",
            "It receives nothing itself: feed it an ADC reading or an RSSI. These images have no Wi-Fi. For a radar with I and Q there is rf_sense_push_iq(), L2.",
            "Nothing may move in the first 3 s. A breathing rate needs 38 s without motion.",
        ),
    ),
    CapabilitySpec(
        id="adc",
        name="Read an analog pin with the ADC, in millivolts: a knob, a joystick, a sensor or a battery. Or samples without a gap",
        status="ready_to_call",
        doc_ref=_ADC_PWM,
        keywords="adc analog analogue read knob potentiometer pot joystick slider sensor voltage volts millivolts light microphone measure sample sampling continuous "
        "oscilloscope scope",
        drivers=("adc", "sar_adc", "analog"),
        chips={"s3": "L3", "c3": "L3", "esp32": "L3, single readings only"},
        header="baremetal/drivers/ebm_adc.h",
        sources=("baremetal/drivers/ebm_adc.c",),
        signatures=(
            "int ebm_adc_open(u32 pin, u32 range)", "i32 ebm_adc_read(u32 pin)", "i32 ebm_adc_read_mv(u32 pin, u32 times)", "i32 ebm_adc_to_mv(u32 pin, u32 reading)",
            "u32 ebm_adc_start(ebm_adc_stream_t *s, u32 pin, u32 range, u32 hz, u32 samples)", "i32 ebm_adc_next(ebm_adc_stream_t *s, i16 *out)",
            "void ebm_adc_stop(ebm_adc_stream_t *s)",
        ),
        example="The comments in the header, and bench/firmware/adc_pwm_main.c, which calls all of it. For a first look without a program of your own, run esp_adc or esp_scope",
        performance=(
            "One reading takes 7.3 us on the S3, 23.7 us on the C3 and 8.9 us on the classic ESP32",
            "Without a gap on S3 and C3: 83,333 samples per second for 10 s and none missing, also beside I2S sound and a display",
        ),
        quirks=(
            "Only these pins: GPIO1 to 10 on the S3, GPIO0 to 4 on the C3, GPIO32 to 39 on the classic ESP32.",
            "Never more than 3.3 V on a pin. The widest range is 3. By Espressif's data sheets, it is good up to 2,900 mV on the S3, 2,500 on the C3 and 2,450 on the classic ESP32.",
            "Nobody has compared the millivolts with a voltmeter yet. They come from the chip's own factory data, as in ESP-IDF.",
            "Without a gap: one pin at a time, not on the classic ESP32, and at most 83,333 samples per second (EBM_ADC_MAX_HZ). It takes GDMA channel 2. "
            "Your program may be two blocks late at most, otherwise ebm_adc_next() returns -1 and the stream has ended.",
            "Open your pins again after ebm_rng_hw_sample() and ebm_dual_spec_capture(), which also use the converter and then switch it off.",
            "Do not add sar_adc_dma.c or the ADC code of live_scope_main.c and mcp_rpc_main.c: these reset the whole GDMA, which also stops a display or I2S sound.",
        ),
    ),
    CapabilitySpec(
        id="pwm",
        name="PWM: dim a light, move a servo, or set the speed of a motor behind a driver chip",
        status="ready_to_call",
        doc_ref=_ADC_PWM,
        keywords="pwm ledc dim dimmer dimming brightness servo motor fan duty frequency robot buzzer esc pulse",
        drivers=("pwm", "ledc", "servo", "motor"),
        chips={"s3": "L3", "c3": "L3", "esp32": "L3"},
        header="baremetal/drivers/ebm_pwm.h",
        sources=("baremetal/drivers/ebm_pwm.c",),
        signatures=(
            "u32 ebm_pwm_start(u32 channel, u32 pin, u32 hz)", "void ebm_pwm_duty(u32 channel, u32 duty)", "void ebm_pwm_pulse(u32 channel, u32 us)",
            "void ebm_pwm_stop(u32 channel)",
        ),
        example="The comments in the header, and bench/firmware/adc_pwm_main.c, which calls all of it. To try a pin without a program of your own, run esp_pwm",
        performance=(
            "Seen at the pin on S3, C3 and classic ESP32: 10 Hz to 10 MHz, servo pulses at 50 Hz, and all channels at once with four frequencies",
        ),
        quirks=(
            "Eight channels, six on the C3, with at most four different frequencies at the same time. From 10 Hz to 10 MHz.",
            "At most 8,192 steps. Above 4,882 Hz they get fewer: at 20,000 Hz there are 1,024, and 2,048 on the classic ESP32.",
            "Classic ESP32: a change keeps its channel busy for up to two periods, and the next one waits for that. So change a servo at most 25 times per second.",
            "A pin gives 3.3 V and a few milliamperes. Servos and motors need their own supply, and motors a driver chip.",
            "The chip has checked this at its own pins. Nobody has connected a light, a servo or a motor yet.",
            "The chip looks at some pins when it starts: the header names them. The flash, USB and the serial port of the PC are refused.",
        ),
    ),
    # ---- Only inside a demo or a self-test ----
    CapabilitySpec(
        id="h-bridge",
        name="Switch the transistors of an H-bridge: two outputs that are never on at the same time",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="mcpwm h-bridge hbridge half-bridge dead time deadtime complementary brushless bldc inverter motor transistors mosfet",
        drivers=("mcpwm", "h_bridge"),
        chips={"s3": "Self-test L4"},
        sources=("baremetal/drivers/mcpwm_hw.h", "baremetal/drivers/mcpwm_hw.c"),
        example="The self-test in baremetal/drivers/mcpwm_hw.c",
        apps=("dsp_rmt",),
        missing="Functions to call. mcpwm_hw.h only offers its self-test. If a driver chip switches the transistors, pwm is enough.",
        performance=("Looped back inside the chip: 20 kHz with 1.0 us dead time and no overlap",),
    ),
    CapabilitySpec(
        id="spi-display",
        name="Ordinary SPI and QSPI displays: ST7789, ILI9341, ST77922",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="spi qspi display screen lcd tft panel st7789 ili9341 st77922 es3c35p drive",
        drivers=("display", "spi", "lcd", "tft", "screen"),
        chips={"s3": "L2, none connected yet", "c3": "L2, none connected yet"},
        header="baremetal/drivers/qspi_display.h",
        sources=("baremetal/drivers/qspi_display.c", "baremetal/drivers/spi_display.c"),
        signatures=(
            "void ebm_panel_preset_st7789(ebm_panel_t *p, u32 cs, u32 sck, u32 mosi, i32 dc, i32 rst)",
            "void ebm_panel_preset_ili9341(ebm_panel_t *p, u32 cs, u32 sck, u32 mosi, i32 dc, i32 rst)",
            "int ebm_panel_init(const ebm_panel_t *p)",
        ),
        example="templates/gfx_display/main.c, with SPI_DISPLAY set to 1 and your pins",
        missing="A first try. The settings are there to call, but nobody has connected one yet. Expect to adjust offsets and colours.",
        quirks=(_SPI_DMA, "The driver can only send, so it cannot ask a display what it is."),
    ),
    CapabilitySpec(
        id="rmt-led-ir",
        name="LED strips (WS2812B) and infrared (NEC) with RMT",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="rmt ws2812 ws2812b neopixel led strip rgb addressable infrared ir nec remote pulse",
        drivers=("rmt", "ws2812", "neopixel", "ir"),
        chips={"s3": "Self-test L4, looped back inside the chip", "c3": "Self-test L4, looped back inside the chip"},
        header="baremetal/drivers/rmt_hw.h",
        sources=("baremetal/drivers/rmt_hw.c",),
        signatures=(
            "u32 ebm_rmt_ws2812_encode(u32 rgb24, u32 t0h, u32 t0l, u32 t1h, u32 t1l, u32 *out_syms, u32 max_syms)",
            "u32 ebm_rmt_nec_encode(u32 payload, u32 *out_syms, u32 max_syms)",
        ),
        example="baremetal/apps/dsp_rmt_s3_main.c and baremetal/apps/rmt_c3_main.c",
        apps=("dsp_rmt", "toolkit_stress"),
        missing="Sending alone. ebm_rmt_loopback_xfer() also receives on the same pin, and its 47 pulses are enough for one LED only.",
    ),
    CapabilitySpec(
        id="pulse-counter",
        name="Rotary encoders and pulse counting with PCNT",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="pcnt encoder rotary quadrature pulse counter count frequency tachometer rpm flow odometer glitch",
        drivers=("pcnt", "encoder", "counter"),
        chips={"s3": "Self-test L4, looped back inside the chip", "esp32": "Self-test L4, looped back inside the chip"},
        header="baremetal/drivers/pcnt_hw.h",
        sources=("baremetal/drivers/pcnt_hw.c", "baremetal/sci/freq_cnt.c"),
        example="baremetal/apps/accel_suite_main.c",
        apps=("accel_suite",),
        missing="Everything but the self-test ebm_pcnt_run_suite(). Its register code is a start.",
        performance=("4x quadrature counts 400, 0, -400 and 0. The 5 us filter removes 100 of 100 short pulses. That says nothing about cables or encoders",),
    ),
    CapabilitySpec(
        id="spi-uart",
        name="SPI chips such as SD cards, and a second serial port, such as for MIDI or GPS",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="spi sd card sdcard microsd flash chip sensor uart serial1 rs485 midi gps modem full duplex",
        drivers=("spi", "uart", "sd"),
        chips={"s3": "Self-test L4, looped back inside the chip", "c3": "Self-test L4, looped back inside the chip"},
        header="baremetal/drivers/spi_uart_loop.h",
        sources=("baremetal/drivers/spi_uart_loop.c",),
        example="baremetal/apps/sec_bus_main.c",
        apps=("sec_bus",),
        missing="Everything but the self-tests ebm_spi_loop_run_suite() and ebm_uart_loop_run_suite(), and a file system. The display driver can only send.",
        performance=("Self-tests: SPI at 10, 20 and 40 MHz in both directions, UART1 at up to 2 Mbps",),
        quirks=(_SPI_DMA,),
    ),
    CapabilitySpec(
        id="can-bus",
        name="CAN bus with TWAI",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="canbus twai automotive obd vehicle car j1939 transceiver frame message",
        drivers=("twai", "can", "canbus"),
        chips={"s3": "Self-test L4, without a transceiver", "c3": "Self-test L4, without a transceiver"},
        header="baremetal/drivers/twai_hw.h",
        sources=("baremetal/drivers/twai_hw.c",),
        example="baremetal/apps/sec_bus_main.c",
        apps=("sec_bus", "toolkit_stress"),
        missing="Everything but the self-test ebm_twai_run_suite(), in which the chip receives its own frames at 500 kbps and 1 Mbps.",
    ),
    CapabilitySpec(
        id="timer-callback",
        name="A timer or a pin that calls your function (interrupts)",
        status="demo_only",
        doc_ref="baremetal/IRQ.md",
        keywords="interrupt irq isr timer callback periodic tick alarm attachinterrupt handler event exti",
        drivers=("timer", "irq", "interrupt"),
        chips={"s3": "L4, counting only", "c3": "L4, counting only", "esp32": "L4, counting only", "c6": "L2, counting only", "p4": "L2, counting only"},
        header="baremetal/core/ebm.h",
        sources=("baremetal/core/irq.c", "baremetal/core/vectors.S"),
        signatures=("void irq_start(u32)", "u32 irq_count(void)", "void irq_stop(void)"),
        example="irq_start(1000), then watch irq_count() in your main loop: it counts milliseconds",
        apps=("instrument", "starter", "accel_suite"),
        missing="A way to name your function: the handler is written in assembly and only counts. There are no pin interrupts.",
        quirks=("Timer TG0/T0 also makes the sound of dac-audio and the 40 MHz clock of timestamp-clock: use only one of them.",),
    ),
    CapabilitySpec(
        id="i2c-chips",
        name="OLED, weather, current and motion sensors, sound, battery and clock chips on I2C: found, but not used",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="ssd1306 oled bme280 temperature humidity pressure ina219 current mpu6050 imu accelerometer gyro qmi8658 es8311 codec speaker axp2101 pcf85063 rtc clock sensor",
        drivers=("ssd1306", "bme280", "ina219", "mpu6050", "qmi8658", "es8311", "axp2101", "pcf85063", "imu", "oled", "i2c"),
        chips={
            "s3": "L4 in the build before the current one: the chips of the Waveshare board answer",
            "c3": "L4, with an empty bus", "esp32": "L4, with an empty bus",
        },
        header="baremetal/drivers/i2c_devices.h",
        sources=("baremetal/drivers/i2c_devices.c", "baremetal/drivers/i2c_master.c"),
        signatures=("void ebm_i2c_probe_inventory(ebm_i2c_inventory_t *inv)", "ebm_i2c_err_t ebm_ina219_read_bus_mv(u8 addr7, u16 *bus_mv)"),
        example="baremetal/apps/game_demo_s3_main.c reads the IDs of the chips on the Waveshare board",
        apps=("gfx_amoled18", "gfx_bench", "audio_i2c", "dac_audio"),
        missing="Drawing, measuring and the set-up of the chips. Write it on top of i2c-master. No SSD1306, BME280, INA219 or MPU6050 has been connected yet.",
        quirks=("The Waveshare board's own speaker stays silent until something sets up its ES8311.",),
    ),
    CapabilitySpec(
        id="quad-psram",
        name="The 2 MiB of quad PSRAM in an ESP32-S3R2",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="psram spiram external memory quad ram s3r2 heltec",
        drivers=("psram", "quad"),
        chips={"s3": "Self-test L4, on one Heltec V4.3"},
        header="baremetal/drivers/quad_psram.h",
        sources=("baremetal/drivers/quad_psram.c",),
        example="baremetal/apps/sx1262_rx_main.c",
        apps=("sx1262_rx",),
        missing="Everything but the self-test ebm_quad_psram_test(), which overwrites all of it and takes it away again.",
        performance=("Full pattern test without a bad word: 3.97 MB/s write and 3.66 MB/s read",),
    ),
    CapabilitySpec(
        id="capture-40mhz",
        name="Record eight pins at 40 MHz by DMA, as a logic analyzer does",
        status="demo_only",
        doc_ref="docs/BENCH_RESULTS.md#zero-programmed-discard-40-mhz-x-8-xip--hybrid-sram-opi-psram-gdma-edma40_zero_discard-l3--l4",
        keywords="logic analyzer analyser parallel capture 40mhz lcd_cam gdma edma digital signals sample fast",
        drivers=("lcd_cam", "gdma", "logic", "edma"),
        chips={"s3": "Demo L4, with signals from inside the chip"},
        sources=("baremetal/apps/edma40_zero_discard_main.c", "baremetal/sci/zero_discard_audit.c", "baremetal/sci/edma40.c", "baremetal/sci/la_rle.c"),
        example="baremetal/apps/edma40_zero_discard_main.c. web/logic.html shows recordings",
        apps=("edma40_zero_discard", "sci_instrument"),
        missing="Functions to call. So far it records the chip's own test signals, and no external pin has been tested.",
        performance=("Internal RAM into PSRAM at 39.9883 to 39.9998 MB/s: in 82 of 82 captures every pulse after the first edge of each lane was right",),
        quirks=(
            "Overwrites all 8 MiB of octal PSRAM. See opi-psram for the handoff at the end.",
            "Nothing is thrown away at the start (disc=0). That does not align the first sample with a trigger.",
        ),
    ),
    CapabilitySpec(
        id="core-interrupts",
        name="Interrupts and atomic counters between the two cores",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="ipc inter-processor interrupt atomic compare swap cas mutex lock semaphore dual core smp s32c1i",
        drivers=("smp_ipc", "ipc", "multicore"),
        chips={"s3": "Self-test L4", "esp32": "Self-test L4"},
        header="baremetal/drivers/smp_ipc.h",
        sources=("baremetal/drivers/smp_ipc.c", "baremetal/drivers/smp_ipc_asm.S"),
        example="baremetal/apps/accel_suite_main.c",
        apps=("accel_suite",),
        missing="Everything but the self-test ebm_smp_run_suite(). The queues of dual-core are ready and need no interrupts.",
        performance=("To the other core and back: median 0.467 to 0.475 us on the S3, 0.894 us on the classic ESP32",),
        quirks=("Classic ESP32: it copies a routine to 0x40098000, right above the room for EBM_SRAM0.",),
    ),
    CapabilitySpec(
        id="rtc-memory",
        name="Data that survives a reset, in RTC memory",
        status="demo_only",
        doc_ref=_DEMO,
        keywords="rtc fast memory persist persistent keep survive reset reboot warm retain boot counter",
        drivers=("rtc",),
        chips={"s3": "Self-test L4, across a software reset", "c3": "Self-test L4, across a software reset"},
        header="baremetal/drivers/rtc_persist.h",
        sources=("baremetal/drivers/rtc_persist.c", "baremetal/drivers/ebm_telemetry.c"),
        signatures=("void ebm_rtc_persist_seal(ebm_rtc_persist_t *rec)", "int ebm_rtc_persist_verify(const ebm_rtc_persist_t *rec)"),
        example="baremetal/apps/sec_bus_main.c",
        apps=("sec_bus",),
        missing="Everything but the checksum and the self-test ebm_rtc_run_suite(). It is lost without power, so it does not replace saving to flash.",
    ),
    # ---- Not there at all ----
    CapabilitySpec(
        id="flash-storage",
        name="Saving to flash: settings, high scores, files",
        status="not_implemented",
        doc_ref=_ABSENT,
        keywords="save store write storage persist persistent nvs eeprom preferences littlefs spiffs fat filesystem flash score highscore",
        drivers=("flash", "storage", "nvs", "filesystem", "eeprom"),
        missing="Nothing in here writes to flash, and there are no files. Send the data to the PC (capture-stream, ebm1-frames), or take ESP-IDF or Arduino. "
        "rtc-memory survives a reset, but not a power cut, and is only a self-test.",
    ),
    CapabilitySpec(
        id="sleep",
        name="Sleep and saving power",
        status="not_implemented",
        doc_ref=_ABSENT,
        keywords="sleep sleeping deep light deepsleep power lowpower saving consumption current wakeup wake ulp battery life standby",
        drivers=("sleep", "power", "ulp", "pm"),
        missing="The CPU always runs at full speed, and there is no sleep of any kind. For a device that has to last on a battery, take ESP-IDF or Arduino.",
    ),
    CapabilitySpec(
        id="battery-gauge",
        name="Battery level and charging",
        status="not_implemented",
        doc_ref="docs/DEVELOPER_CAPABILITIES.md#what-you-can-build-on-today",
        keywords="battery batteries gauge level charge charger charging lipo axp2101 pmu portable handheld percent fuel",
        drivers=("battery", "pmu", "charger"),
        missing="Nothing tells you how full a battery is. Of the AXP2101 on the Waveshare board only the ID has been read. The C5 bring-up reads a raw value "
        "on a XIAO ESP32-C5 (c5_xiao_bat_probe()), not volts. With a divider on an analog pin, adc gives its voltage.",
    ),
    CapabilitySpec(
        id="wireless-stacks",
        name="Wi-Fi, Bluetooth and other radio stacks",
        status="not_implemented",
        doc_ref=_ABSENT,
        keywords="wifi wi-fi bluetooth ble esp-now espnow zigbee thread matter network internet http mqtt tcp web server ota wireless transmit",
        drivers=("radio", "wifi", "bluetooth", "ble", "zigbee", "espnow"),
        missing="There is no stack, and nothing in here transmits. Take ESP-IDF or Arduino for those, as examples/csi_streamer and examples/rx_beacon_timer do. "
        "c5-radio and sx1262-rx only receive.",
    ),
    CapabilitySpec(
        id="usb-devices",
        name="USB gamepad, keyboard, MIDI, sound or drive",
        status="not_implemented",
        doc_ref=_ABSENT,
        keywords="usb hid gamepad controller keyboard mouse midi uac msc mass storage tinyusb class device cdc",
        drivers=("usb", "hid", "midi", "tinyusb", "msc", "uac"),
        missing="No standard USB device. usb-otg-bulk only has a vendor interface for captures, and USB Serial/JTAG is always a serial port.",
    ),
    CapabilitySpec(
        id="audio-input-effects",
        name="Sound input, effects, recorded sounds, more than four voices",
        status="not_implemented",
        doc_ref=_ABSENT,
        keywords="microphone mic record voice pdm i2s input effect reverb delay echo distortion wav mp3 sample player",
        drivers=("audio", "sound", "microphone", "mic", "pdm", "effects"),
        missing="Sound only goes out, from four computed voices. An effect of your own can work on the samples of ebm_synth_render_i16() before you play them.",
    ),
    CapabilitySpec(
        id="asset-tools",
        name="Pictures and sounds from files: PNG or WAV to a C array, or read from flash",
        status="not_implemented",
        doc_ref=_ABSENT,
        keywords="png bmp jpeg gif wav asset convert converter image2c bitmap spritesheet resource embed load",
        drivers=("png", "jpeg", "assets"),
        missing="Nothing turns a PNG or WAV file into a C array, and no function reads them from flash. Keep them small: they share the memory of your program.",
    ),
    CapabilitySpec(
        id="c-library",
        name="C library, float and operating system: printf, malloc, memcpy, tasks",
        status="not_implemented",
        doc_ref="docs/DEVELOPER_CAPABILITIES.md#limits-of-every-program",
        keywords="libc newlib libgcc stdlib stdio printf sprintf malloc free heap memcpy memset strlen math sin sqrt float double rtos freertos task thread undefined reference link error",
        drivers=("libc", "rtos", "freertos"),
        missing="No standard library, no libgcc and no RTOS. So no printf, malloc or memcpy, and these do not link: 64-bit division, dividing a float, any double, "
        "on the C3 any float, and on some chips copying or clearing a large struct. Use text(), number(), integers and loops.",
    ),
)

CHIP_PROFILES: dict[str, ChipProfile] = {
    "s3": ChipProfile(
        name="ESP32-S3",
        cpu="Xtensa LX7, two cores, 240 MHz, 128-bit vector unit (PIE)",
        memory="RAM: 64 KiB for code, 128 KiB for data and stacks. Flash image: code and constants 24 KiB together, 56 KiB with XIP_OFF=0xe000",
        tested_on="Seeed XIAO ESP32-S3, Heltec WiFi LoRa 32 V4.3",
        quirks=(
            "Call ebm_pie_dsp_enable() once on each core before vector code, and align its buffers to 16 bytes.",
            "Octal PSRAM: call ebm_opi_safe_handoff() before you stop, or other firmware can fail until the power has been off. An S3R2 has 2 MiB of another kind.",
            "The ADC gives wrong samples without an error above 83,333 per second, and needs adc_start_value() first. ebm_adc.h takes care of both.",
            _DMA_MAP,
            "Timer TG0/T0 is in irq_start() and in timestamp-clock: use only one of them.",
            "USB is on GPIO19 and GPIO20. usb-otg-bulk takes the serial port away while it runs.",
            "After a wrong address the chip stands still without a message, until you reset it.",
        ),
        doc_ref="docs/DEVELOPER_CAPABILITIES.md#limits-of-every-program",
    ),
    "c3": ChipProfile(
        name="ESP32-C3",
        cpu="RISC-V, one core, 160 MHz",
        memory="RAM: 64 KiB for code, 64 KiB for data and stack. Flash image: code and constants 24 KiB together, 56 KiB with XIP_OFF=0xe000",
        tested_on="An ESP32-C3 board",
        quirks=(
            "No float at all: any use of it does not link.",
            "The ADC gives wrong samples without an error above 83,333 per second, and needs adc_start_value() first. ebm_adc.h takes care of both.",
            _DMA_MAP,
            "Timer TG0/T0 is in irq_start() and in timestamp-clock: use only one of them.",
            "USB is on GPIO18 and GPIO19.",
        ),
        doc_ref="docs/DEVELOPER_CAPABILITIES.md#limits-of-every-program",
    ),
    "esp32": ChipProfile(
        name="ESP32",
        cpu="Classic ESP32: Xtensa LX6, two cores, 160 MHz here",
        memory="RAM: 64 KiB for code and 96 KiB more with EBM_SRAM0, 104 KiB for data and stacks. Flash image: code and constants 20 KiB together, 52 KiB with XIP_OFF=0xe000",
        tested_on="Two boards, one of them an ESP-WROOM-32",
        quirks=(
            "Two cores that fetch code from one SRAM bank keep waiting for each other. In four jobs limited by that, they were 1.04x to 1.50x as fast as one core, "
            "and 1.98x to 2.00x with EBM_SRAM0: see sram0-code-bank.",
            "Pins such as GPIO26 and GPIO33 ignore the pull-up of gpio_hal.h, because theirs is in RTC_IO.",
            "irq_start() and the sound of dac-audio need the same timer, TG0/T0: use only one of them.",
            "The console is a serial port at 115,200 baud, at most 11,520 bytes per second. There is no USB inside the chip.",
            "After a wrong address the chip stands still without a message, until you reset it.",
        ),
        doc_ref="docs/TOOLKIT_GUIDE.md#8-two-cores-at-full-speed-on-the-classic-esp32-ebm_sram0-appsplit_bank",
    ),
    "c5": ChipProfile(
        name="ESP32-C5",
        cpu="RISC-V (RV32IMAC), one core, 240 MHz",
        memory="RAM: 64 KiB for code, 128 KiB for data and stack. Flash image: code and constants 24 KiB together, 48 KiB with XIP_OFF=0xe000",
        tested_on="One Seeed XIAO ESP32-C5",
        quirks=(
            "A USB reset while flash is being read can stop the chip from starting anything from flash, with any firmware. To get it back: "
            "esptool --chip esp32c5 --port PORT --no-stub --after watchdog-reset read-mac. Images from here prevent it: they clear bit 1 of 0x60096174.",
            "The radio only runs from RAM and only receives. Where it tunes is not where reception was shown: see c5-radio.",
            "Pins, I2C, ADC and battery are only checked by its bring-up (baremetal/c5/periph.c). There are no drivers for them.",
        ),
        doc_ref="bench/README.md#when-an-esp32-c5-stops-starting-from-flash",
    ),
    "c6": ChipProfile(
        name="ESP32-C6",
        cpu="RISC-V (RV32IMAC), one core here, 160 MHz",
        memory="RAM: 64 KiB for code, 128 KiB for data and stack. Flash image: code and constants 24 KiB together, 56 KiB with XIP_OFF=0xe000",
        tested_on="None yet, it only builds",
        quirks=(
            "Nothing here has run on an ESP32-C6. Treat all of it as untested.",
            "Only starter, mcp_rpc, sdr_dsp_bench, rf_sense and rx_timing build for it. Its own functions are in baremetal/c6/ebm_c6.h.",
        ),
        doc_ref="docs/BENCH_RESULTS.md#evidence-by-chip-and-mode",
    ),
    "p4": ChipProfile(
        name="ESP32-P4",
        cpu="RISC-V (RV32IMAFC), one core here, 360 MHz",
        memory="RAM: 64 KiB for code, 128 KiB for data and stack. Flash image: code and constants 16 KiB together, 48 KiB with XIP_OFF=0xe000",
        tested_on="None yet, it only builds",
        quirks=(
            "Nothing here has run on an ESP32-P4. Treat all of it as untested.",
            "Only starter and mcp_rpc build for it, and scripts/new_app.sh has no template. Its own functions are in baremetal/p4/ebm_p4.h.",
        ),
        doc_ref="docs/BENCH_RESULTS.md#evidence-by-chip-and-mode",
    ),
}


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


# ---------------- Search for Reusable C Parts and Chip Profiles ----------------

# So many cards come with everything, and a question in words gets no more than that. Together with the largest chip card, all schemas
# and two guides, four still fit into one answer.
FULL_CARDS = 4

# Words that do not tell one part from another.
_FILLER = frozenset(
    "about all also am an and any are as at be best build but by can chip classic code component components could device do does driver drivers each esp "
    "esp32 every existing find for from function functions get give has have help how if in into is it its library make me more my need no not "
    "of on one only or other our out over own part parts please project same should so some something template templates than that the their "
    "them then there these they this to too tool tools guide guides up use used using want was we what when where which while will with without "
    "would you your".split()
)
# One chip in words. Only "ESP32" can be any of them, and a classic game is no chip.
_CHIP_WORD_RE = re.compile(
    r"\b(?:esp32[- ]?)?(s3|c3|c5|c6|p4)\b|\besp32[- ]?([chps]\d\d?)\b"
    r"|\bclassic[- ](?:esp32|chip)\b|\besp32[- (]*classic\b|\b(?:esp32[- ]?)?(?:lx6|d0wd|wroom|wrover)\b", re.IGNORECASE
)


def _stems(text: str) -> list[str]:
    """The words that matter, without their endings: 'filtering' and 'filters' both find 'filter'. CAN is a bus, can is not."""
    stems = []
    for word in _tokenize(re.sub(r"\bCAN\b|\bcan(?=[ -]?(?:bus|frame|message|transceiver))", "twai", text)):
        stem = word
        for ending in ("ing", "ly", "ed", "s", "e"):
            if stem.endswith(ending) and len(stem) > len(ending) + 3 and not stem.endswith("ss"):
                stem = stem[: -len(ending)]
        if len(word) > 1 and not {word, stem} & _FILLER:
            stems.append(stem)
    return stems


def _driver_names(c: CapabilitySpec) -> set[str]:
    """Its id, its tags and its headers. A part without a header goes by the files that it is in."""
    return {c.id, *c.drivers, *(Path(p).stem for p in (c.header, *c.sources) if p.endswith(".h") or (p and not c.header))}


def _parts_by_name(wanted: str) -> set[str]:
    """The parts with exactly this name. If there are none, those whose name contains it, and then those whose name it begins with."""
    wanted = wanted.replace("-", "_")
    for fits in (lambda name: name == wanted, lambda name: wanted in name, wanted.startswith):
        ids = {c.id for c in CAPABILITIES if any(fits(name.replace("-", "_")) for name in _driver_names(c))}
        if ids:
            return ids
    return set()


def _capability_doc(c: CapabilitySpec) -> list[str]:
    functions = re.findall(r"(\w+)\(", " ".join(c.signatures))
    title, tags = f"{c.id} {c.name} ", " ".join((c.keywords, *c.drivers)) + " "
    prose = re.sub(r"\S+/\S+", " ", " ".join((c.missing, *c.performance, *c.quirks)))  # without the words in its paths
    return _stems(title * 3 + tags * 3 + " ".join((*c.apps, *sorted(_driver_names(c)), *functions, prose)))


def _chip_doc(p: ChipProfile) -> list[str]:
    return _stems("quirks traps limits offset flash ram memory boot pins board usb reset recover stuck " * 3 + " ".join((p.cpu, p.memory, *p.quirks)))


_PART_INDEX = _BM25Index([_capability_doc(c) for c in CAPABILITIES] + [_chip_doc(p) for p in CHIP_PROFILES.values()])


def _new_app_command(c: CapabilitySpec, chip: str) -> str:
    """One command that makes a program with this part in it and builds it for RAM."""
    template = c.template if chip in TEMPLATE_CHIPS[c.template] else "starter"
    if chip not in TEMPLATE_CHIPS[template]:
        return ""
    command = f"bash scripts/new_app.sh ../my-app --chip {chip} --template {template} && make -C ../my-app"
    # The Makefile of every other template names its files already, and the core is always linked.
    files = [Path(p) for p in (c.header, *c.sources) if p and not p.startswith("baremetal/core/")]
    if template != "starter" or not files:
        return command
    link = [str(p.relative_to("baremetal")) if p.parts[0] == "baremetal" else f"../{p}" for p in files if p.suffix in (".c", ".S")]
    if chip == "c5":  # its core has this one
        link = [p for p in link if p != "drivers/ebm_telemetry.c"]
    folders = {"drivers", *(p.parts[1] for p in files if p.parts[0] == "baremetal"), *({chip} & {"c5", "c6"})}
    include = " ".join(f"-I{f}" for f in sorted(folders))
    if any(p.parts[0] == "usb" for p in files):
        include += " -I../usb/include -DEBM_BAREMETAL"
    return command + (f' EXTRA_SRC="{" ".join(link)}"' if link else "") + f' EXTRA_INC="{include}"'


def _capability_card(c: CapabilitySpec, chips: list[str], full: bool) -> dict[str, Any]:
    here = [chip for chip in chips if chip in c.chips]
    card: dict[str, Any] = {"id": c.id, "name": c.name, "status": c.status}
    if c.chips:
        card["chips"] = {chip: c.chips[chip] for chip in (here if here and not full else c.chips)}
        if chips and not here:
            card["not_on"] = list(chips)
    if c.header:
        card["header"] = c.header
    if not full:
        return card
    how = [_new_app_command(c, (here or list(c.chips))[0])] if c.status == "ready_to_call" else []
    fields = {
        "missing": c.missing,
        "sources": list(c.sources),
        "signatures": list(c.signatures),
        "template_or_example": [line for line in (*how, c.example) if line],
        "measured_performance": list(c.performance),
        "conflicts_and_quirks": list(c.quirks),
        "doc_ref": c.doc_ref,
    }
    return {**card, **{key: value for key, value in fields.items() if value}}


def _chip_card(chip: str) -> dict[str, Any]:
    """What holds for every program on a chip, with the traps of the boards in boards/ and the runs in docs/PROVENANCE.md as they are now."""
    p = CHIP_PROFILES[chip]
    levels = [image["level"] for image in load_firmware_catalog_data(_REPO_ROOT)[0] if image["chip"] == chip]
    boards = {}
    for path in sorted((_REPO_ROOT / "boards").glob("*.json")):
        board = json.loads(path.read_text(encoding="utf-8"))
        if f"CHIP={chip} " in board["build"]:
            boards[f"boards/{path.name}"] = board["traps"]
    return {
        "chip": chip,
        "name": p.name,
        "cpu": p.cpu,
        "flash_offset": FLASH_OFFSETS[chip],
        "memory": p.memory,
        "images_that_ran_on_a_board": f"{sum(level > 'L2' for level in levels)} of {len(levels)}",
        "tested_on": p.tested_on,
        "new_program": _new_app_command(CAPABILITIES[0], chip)
        or f"make -C baremetal CHIP={chip} APP=starter MAIN=/path/to/main.c OUT=/path/to/build",
        "quirks": list(p.quirks),
        **({"board_traps": boards} if boards else {}),
        "not_on_this_chip": [c.id for c in CAPABILITIES if c.chips and chip not in c.chips],
        "doc_ref": p.doc_ref,
    }


def _search_parts(raw_query: str, prefixes: dict[str, list[str]], category: str, detail: str | None) -> dict[str, Any]:
    """The reusable C parts, demos and known gaps that fit a query, and the profile of a chip that it asks about."""
    text = " ".join(piece for piece in raw_query.split() if not _PREFIX_RE.match(piece))
    named = list(dict.fromkeys((m.group(1) or m.group(2) or "esp32").lower() for m in _CHIP_WORD_RE.finditer(text)))
    terms = _stems(_CHIP_WORD_RE.sub(" ", text))
    chips = [chip for chip in prefixes["chip"] if chip] or named
    filters = [v for v in prefixes["driver"] + prefixes["app"] if v]
    if category == "all" and not (terms or chips or filters):
        return {"hint": "find('all', category='capability') lists the reusable C parts, the demos and the known gaps."}

    hits: list[tuple[float, CapabilitySpec]] = []
    named_so = [_parts_by_name(v) for v in prefixes["driver"] if v]
    for idx, c in enumerate(CAPABILITIES):
        if any(c.id not in ids for ids in named_so):
            continue
        if any(v not in c.apps for v in prefixes["app"] if v):
            continue
        score = _PART_INDEX.score(idx, terms) if terms else 1.0
        if filters:  # they have picked it already, and what goes by that name comes first
            score += 1.0 + sum(v in c.id for v in prefixes["driver"])
        if chips and not set(chips) & set(c.chips):
            if not terms and not filters and not c.chips:
                continue  # what is missing is missing on every chip
            if c.chips:
                score /= 2.0  # shown with a note if it fits much better than what the chip has
        if score > 0.0:
            hits.append((score, c))
    if prefixes["chip"] or not terms:  # only what the chip has. If it has nothing like that, what other chips have
        hits = [hit for hit in hits if not chips or not hit[1].chips or set(chips) & set(hit[1].chips)] or (hits if terms or filters else [])
    compared = len(chips) > 1 and not terms and not filters
    if compared:  # their profiles say what each of them lacks
        hits = []
    hits.sort(key=lambda hit: -hit[0])

    asked = {} if filters else {
        chip: _PART_INDEX.score(idx, terms) for idx, chip in enumerate(CHIP_PROFILES, start=len(CAPABILITIES)) if chip in chips
    }
    best = max([score for score, _ in hits[:1]] + list(asked.values()), default=0.0)
    more: list[str] = []
    if terms and not filters:
        hits = [hit for hit in hits if hit[0] >= best / 2.5]
        hits, more = hits[:FULL_CARDS], [c.id for _, c in hits[FULL_CARDS:]]
    profiles = [_chip_card(chip) for chip, score in asked.items() if not terms or score >= best / 2.0 or prefixes["chip"] == [chip]]

    full = detail != "summary" and len(hits) <= FULL_CARDS
    found: dict[str, Any] = {"chips": profiles} if profiles else {}
    found["capabilities"] = [_capability_card(c, chips, full) for _, c in hits]
    if more:
        found["more_capabilities"] = more
    if any(c.chips for _, c in hits):
        found["level_scale"] = LEVEL_SCALE
    strange = ", ".join(chip for chip in chips if chip not in CHIP_PROFILES)
    if strange:
        found["hint"] = f"No program or driver here is for {strange}. There are some for {', '.join(CHIP_PROFILES)}, and c6 and p4 have never run on a board."
    elif compared:
        found["hint"] = "find('all', category='capability') lists every part with its evidence on each chip."
    elif more or (hits and not full):
        found["hint"] = "find('driver:<id>') opens one of these capabilities: C functions, sources, build command, measurements and limits."
    return found


def search_catalog(
    query: str,
    category: str = "all",
    detail: str | None = None,
) -> dict[str, Any]:
    """Search gated tools, compact workflow guides and reusable C parts using BM25 + typed prefixes."""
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

    # Score gated tools (unless pure guide query or category=='guide' or 'capability').
    scored_tools: list[tuple[float, ToolSpec]] = []
    want_tools = category not in ("guide", "capability") and not (guide_only_request and not any(prefixes[k] for k in ("verb", "chip", "app", "driver")) and not free_tokens)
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
        if category == "capability":
            scored_guides = []
        elif not guide_only_request and category != "guide":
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
    # A tool name, a verb or another category asks for tools, and guide: asks for guides.
    if category in ("all", "capability") and not (exact_tool or prefixes["verb"] or guide_only_request):
        result.update(_search_parts(raw_query, prefixes, category, detail))

    if prefixes["app"]:
        hint = "Call run('firmware_catalog', {'app': ...}) for exact SHA-256 hashes and L2-L5 levels."
        result["hint"] = f"{hint} {result['hint']}" if "hint" in result else hint
    elif category == "capability" and not (result.get("capabilities") or result.get("chips")):
        result.setdefault("hint", "Nothing in this project fits. find('all', category='capability') lists every part, demo and known gap.")
    elif not tools_out and not guides_out and not result.get("capabilities"):
        result["did_you_mean"] = suggest_tools(raw_query)
        result.setdefault("hint", "Try find('all'), find('guide:all'), or prefixes verb:/chip:/app:/driver:/guide:.")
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
