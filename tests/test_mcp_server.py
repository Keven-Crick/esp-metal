# SPDX-License-Identifier: MIT OR Apache-2.0
"""Offline tests for pure-stdlib gated host/mcp_server.py, host/mcp_catalog.py, and host/mcp_captures.py."""

from __future__ import annotations

import base64
import contextlib
import fcntl
import hashlib
import io
import json
import os
import re
import select
import struct
import subprocess
import sys
import tempfile
import termios
import threading
import time
import tty
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "host"))

import ebm_stream  # noqa: E402
import mcp_captures  # noqa: E402
import mcp_catalog  # noqa: E402
import mcp_server  # noqa: E402


def _make_ebm1(samples: list[int], *, corrupt_bit: bool = False, chunk_size: int = 512) -> bytes:
    n = len(samples)
    parts: list[bytes] = []
    seq = 0
    for off in range(0, n, chunk_size):
        seg = samples[off : off + chunk_size]
        parts.append(ebm_stream.frame(seq, len(seg), struct.pack(f"<{len(seg)}h", *seg)))
        seq += 1
    parts.append(ebm_stream.frame(seq, 0, ebm_stream.CLOSE.pack(n, seq, 0, 1), flags=1))
    raw = bytearray(b"".join(parts))
    if corrupt_bit:
        raw[40] ^= 0x01
    return bytes(raw)


def _make_rom_v2_image(
    *,
    chip_id: int = 9,
    mode: str = "flash",
    magic: int = 0xE9,
    corrupt_xor: bool = False,
    corrupt_sha: bool = False,
) -> bytes:
    """Build a valid synthetic ESP ROM v2 image matching baremetal/tools/image.py layout."""
    iram_addr, dram_addr = {
        0: (0x400A4000, 0x3FFB4000),
        5: (0x40380000, 0x3FC90000),
        9: (0x40380000, 0x3FCA0000),
        13: (0x40800000, 0x40810000),
        18: (0x4FF40000, 0x4FF50000),
        23: (0x40800000, 0x40810000),
    }.get(chip_id, (0x40380000, 0x3FCA0000))
    entry = iram_addr + 0x100
    iram = b"\x00\x00\x00\x00" * 128
    dram = b"\xAA\x55\xAA\x55" * 16
    img = bytearray(struct.pack("<4BIB3xHBHH4xB", magic, 2, 2, 0x30, entry, 0xEE, chip_id, 0, 0, 0xFFFF, 1))
    xor = 0xEF
    for addr, chunk in ((iram_addr, iram), (dram_addr, dram)):
        img += struct.pack("<II", addr, len(chunk))
        for b in chunk:
            xor ^= b
        img += chunk
    if corrupt_xor:
        xor ^= 0xFF
    img += bytes((-1 - len(img)) % 16) + bytes([xor])
    digest = bytearray(hashlib.sha256(img).digest())
    if corrupt_sha:
        digest[0] ^= 0x01
    img += bytes(digest)
    if mode == "flash":
        # Match baremetal/tools/image.py: 0xFF padding up to XIP_OFF followed by XIP payload.
        img += b"\xFF" * 256 + b"\x13\x00\x00\x00" * 64
    return bytes(img)


class MockHardwareTransport:
    def __init__(self, *, chip: str = "esp32s3", corrupt_ebm1: bool = False, samples: list[int] | None = None):
        self.chip = chip
        self.cpu_mhz = 240 if chip == "esp32s3" else 160
        self.corrupt_ebm1 = corrupt_ebm1
        self._samples = samples
        self.seen: list[dict] = []

    def sync(self) -> None:
        pass

    def rpc(self, payload: dict) -> dict:
        self.seen.append(payload)
        op = payload["op"]
        rid = payload["id"]
        if op == "whoami":
            return {"id": rid, "ok": True, "who1": {"schema_version": 1, "chip": self.chip}, "tsens_raw": 62}
        if op == "temp":
            return {"id": rid, "ok": True, "tsens_raw": 62, "thermal_ok": True}
        if op == "gpio":
            if payload["pin"] in (18, 19):
                return {"id": rid, "ok": False, "err": "protected_pin", "pin": payload["pin"]}
            return {
                "id": rid,
                "ok": True,
                "pin": payload["pin"],
                "mode": payload["mode"],
                "val": payload.get("val", 0),
                "readback": payload.get("val", 0),
            }
        if op == "pwm":
            if payload["freq_hz"] == 50:
                return {"id": rid, "ok": False, "err": "bad_range", "pin": payload["pin"]}
            return {
                "id": rid,
                "ok": True,
                "pin": payload["pin"],
                "freq_hz": payload["freq_hz"],
                "actual_hz": payload["freq_hz"],
                "duty_pct": payload["duty_pct"],
                "edges_2ms": 20 if payload["freq_hz"] == 10000 else 0,
            }
        if op == "adc":
            return {"id": rid, "ok": True, "ch": payload["ch"], "n": payload.get("n", 64), "min": 10, "max": 4090}
        if op == "i2c_scan":
            return {"id": rid, "ok": True, "sda": payload["sda"], "scl": payload["scl"], "nack_cnt": 112, "timeout_cnt": 0}
        if op == "scope":
            n = payload.get("n", 256)
            rate = payload.get("rate_hz", 50000)
            if self._samples is not None:
                samps = list(self._samples[:n])
            else:
                # 50% duty square wave with period 32 samples + one 1-sample glitch at idx 70.
                samps = [3900 if ((i % 32) < 16) else 100 for i in range(n)]
                if n > 72:
                    samps[70] = 100
            raw = _make_ebm1(samps, corrupt_bit=self.corrupt_ebm1)
            timer_hz = 2_500_000
            timer_div = max(30, timer_hz // rate)
            return {
                "id": rid,
                "ok": True,
                "ch": payload.get("ch", 0),
                "n": len(samps),
                "valid": len(samps),
                "rate_hz": rate,
                "timer_hz": timer_hz,
                "timer_div": timer_div,
                "cyc": int((240_000_000 if self.chip == "esp32s3" else 160_000_000) * len(samps) * timer_div / timer_hz),
                "dma": self.chip != "esp32",
                "min": min(samps),
                "max": max(samps),
                "ebm1_bytes": len(raw),
                "ebm1_b64": base64.b64encode(raw).decode("ascii"),
            }
        return {"id": rid, "ok": True, "op": op}


def _assert_no_anyof_oneof(obj: object, path: str = "") -> None:
    if isinstance(obj, dict):
        for forbidden in ("anyOf", "oneOf"):
            assert forbidden not in obj, f"forbidden {forbidden} at {path}"
        for k, v in obj.items():
            _assert_no_anyof_oneof(v, f"{path}.{k}")
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            _assert_no_anyof_oneof(v, f"{path}[{i}]")


def test_initialize_and_static_tools_list() -> None:
    opened = []

    def fail_if_opened(*_a, **_kw):
        opened.append(True)
        raise AssertionError("initialize/tools/list MUST NOT open serial ports")

    with tempfile.TemporaryDirectory() as tmp:
        cap_dir = Path(tmp) / "caps"
        t0 = time.perf_counter()
        srv = mcp_server.EspMcpServer(
            default_port="/dev/serial/by-id/usb-Espressif_mock-if00",
            capture_store=mcp_captures.CaptureStore(root=cap_dir),
            transport_factory=fail_if_opened,
        )
        r_init = srv.handle({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}})
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        assert elapsed_ms < 100.0, f"initialize too slow: {elapsed_ms:.2f} ms"
        assert r_init["result"]["protocolVersion"] == mcp_server.PROTOCOL_VERSION
        assert 80 <= len(r_init["result"]["instructions"]) <= 400
        assert srv.handle({"jsonrpc": "2.0", "method": "notifications/initialized"}) is None
        assert not opened, "serial opened during initialize"
        assert not cap_dir.exists(), "capture dir created eagerly before first write"

        r_list = srv.handle({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
        tools = r_list["result"]["tools"]
        assert [t["name"] for t in tools] == ["find", "run", "board_status"]

        # Every agent pays for this list at every start, so what find() can answer must not show up here: about 403 tokens.
        raw_list = json.dumps(r_list, separators=(",", ":"))
        assert len(raw_list) // 4 <= 450, f"tools/list tokens too large: ~{len(raw_list) // 4}"

        for t in tools:
            sc = t["inputSchema"]
            assert sc["type"] == "object" and sc["additionalProperties"] is False
            _assert_no_anyof_oneof(sc, t["name"])

        # Verify all 17 gated schemas also strictly obey flat object + additionalProperties=false + zero anyOf/oneOf.
        for spec in mcp_catalog.GATED_TOOLS:
            sc = spec.input_schema
            assert sc["type"] == "object" and sc["additionalProperties"] is False
            _assert_no_anyof_oneof(sc, spec.name)

        # Calling find/run must NEVER mutate tools/list.
        srv.handle({"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "find", "arguments": {"query": "scope"}}})
        r_list_after = srv.handle({"jsonrpc": "2.0", "id": 4, "method": "tools/list"})
        assert r_list_after["result"]["tools"] == tools
        assert not opened


def test_find_discovery_and_guides() -> None:
    srv = mcp_server.EspMcpServer()

    def call_find(**kwargs):
        r = srv.handle({"jsonrpc": "2.0", "id": 10, "method": "tools/call", "params": {"name": "find", "arguments": kwargs}})
        assert r["result"]["isError"] is False, r
        return r["result"]["structuredContent"]

    # Keyword search returns tools + schemas + guide in 1 round-trip.
    res_scope = call_find(query="scope")
    names = [t["name"] for t in res_scope["tools"]]
    assert "esp_scope" in names
    assert any(g["id"] == "scope-capture" for g in res_scope["guides"])

    # Typed prefix verb:
    res_verb = call_find(query="verb:export")
    assert [t["name"] for t in res_verb["tools"]] == ["capture_export_vcd"]
    assert "inputSchema" in res_verb["tools"][0]
    assert any(g["id"] == "logic-vcd" for g in res_verb["guides"])

    # Combined chip: + driver:
    res_pie = call_find(query="chip:esp32s3 driver:pie")
    assert call_find(query="chip:esp32s3 driver:pie", category="firmware")["tool_count"] >= 1
    assert any(g["id"] == "pie-simd" for g in res_pie["guides"])

    # Typed app: prefix surfaces firmware tools + dual-core guide.
    res_app = call_find(query="app:split_bank")
    assert any(g["id"] == "dual-core-sram0" for g in res_app["guides"])
    assert "firmware_catalog" in res_app.get("hint", "")

    # Exact alias lookup for esp_whoami -> esp_identify with full schema.
    res_alias = call_find(query="esp_whoami")
    assert res_alias["tools"][0]["name"] == "esp_identify"
    assert "inputSchema" in res_alias["tools"][0]

    # Detail summary omits schemas to conserve tokens.
    res_sum = call_find(query="all", detail="summary")
    assert res_sum["tool_count"] == len(mcp_catalog.GATED_TOOLS)
    assert all("inputSchema" not in t for t in res_sum["tools"])

    # guide:all returns all 8 guides, each <= 250 words.
    res_guides = call_find(query="guide:all")
    want_guides = {
        "quickstart", "wiring-safety", "scope-capture", "logic-vcd",
        "dual-core-sram0", "pie-simd", "rf-safety", "serial-coexistence",
    }
    got_guides = {g["id"] for g in res_guides["guides"]}
    assert got_guides == want_guides, f"missing guides: {want_guides - got_guides}"
    for g in res_guides["guides"]:
        assert "body" in g
        wc = len(g["body"].split())
        assert wc <= 250, f"guide {g['id']} exceeded 250 words ({wc})"

    # Specific guide search
    res_rf = call_find(query="guide:rf-safety")
    assert res_rf["guides"][0]["id"] == "rf-safety"
    assert "heltec_park" in res_rf["guides"][0]["body"]


def _find(query: str, *, below: int = 15_000, **kwargs) -> dict:
    """Ask as a client does. An answer that is too large for one message would come back as a file."""
    params = {"name": "find", "arguments": {"query": query, **kwargs}}
    result = mcp_server.EspMcpServer().handle({"jsonrpc": "2.0", "id": 11, "method": "tools/call", "params": params})["result"]
    assert result["isError"] is False and "truncated" not in result["structuredContent"], result
    size = len(result["content"][0]["text"])
    assert size < below, (query, size)  # clients cut long answers off at about 20,000, and then the agent asks again
    return result["structuredContent"]


def test_find_reusable_parts_for_real_questions() -> None:
    def parts(query: str, **kwargs) -> dict[str, dict]:
        return {c["id"]: c for c in _find(query, **kwargs)["capabilities"]}

    # From a sensor to the PC. Each card is enough to call its part, with its catch, and the hint says how to go on.
    for query in (
        "continuous sensor data esp32 s3 filtering send to computer",
        "I need to continuously process sensor data on an ESP32-S3, perform filtering and send the results to a computer. "
        "What existing components should I use?",
    ):
        answer = _find(query, below=3_500)
        got = {c["id"]: c for c in answer["capabilities"]}
        assert got.keys() == {"adc", "pie-dsp", "capture-stream"} and all(c["self_contained"] and "status" not in c for c in got.values()), got
        assert (got["adc"]["inc"], got["adc"]["src"]) == ("ebm_adc.h", "drivers/ebm_adc.c") and "i32 ebm_adc_read_mv(u32 pin, u32 times)" in got["adc"]["api"]
        assert "ebm_pie_fir_q15(" in str(got["pie-dsp"]["api"]) and "63 bytes" in got["capture-stream"]["quirk"]
        assert answer["compose"]["ok"] and "usb-otg-bulk" in answer["more_capabilities"]
        assert "No .c file to read" in answer["hint"] and "'project_dir'" in answer["hint"]
        assert set(re.search(r"new_app.sh \S+ --chip s3 --template starter --drivers ([\w,-]+);", answer["hint"])[1].split(",")) == got.keys()
        # The numbers that decide whether a part is fast enough are in the short card, too.
        assert "83,333" in got["adc"]["measured"] and "FIR 11 with 64 taps" in got["pie-dsp"]["measured"] and "455,000" in got["capture-stream"]["measured"]

    # An agent pays for each answer, so the usual questions get short ones, in which tools are only names.
    for query in (
        "S3 ADC", "ADC + PWM + FIR + USB", "chip:s3 driver:adc driver:pwm", "adc continuous dma stream", "driver:i2c", "usb", "chip:s3",
        "sample an adc pin at 50 kHz, FIR filter it, stream frames over USB and make PWM, esp32s3", "play a tone while drawing on a screen",
        "read a sensor over i2c and show it on a display", "lora radio and display on s3", "encrypt adc samples and send them to the pc",
    ):
        answer = _find(query, below=3_500)
        assert len(answer["tools"]) <= 3 and all(set(t) == {"name"} for t in answer["tools"]), query
    assert parts("ADC + PWM + FIR + USB").keys() == {"adc", "pwm", "pie-dsp", "capture-stream"}
    assert "RAM images only" in parts("driver:otg")["usb-otg-bulk"]["quirk"]

    # Everything that is known about a part comes with detail="full".
    got = parts("dual core contention classic esp32", detail="full")
    assert "void ebm_adc_stop(ebm_adc_stream_t *s)" in parts("driver:adc", detail="full")["adc"]["api"]
    bank = got["sram0-code-bank"]
    assert "EBM_SRAM0" in bank["api"][0] and "--chip esp32 --template dualcore_sram0" in bank["template"]
    assert "1.98x to 2.00x" in bank["measured"][0] and "1.04x to 1.50x" in bank["measured"][0]
    assert got["dual-core"]["header"].endswith("/cpu1_rt.h") and "ebm_spsc.h" in got["dual-core"]["inc"] and got["dual-core"]["claims"] == ["CPU1"]

    answer = _find("esp32 c5 radio 2.4 ghz quirks flash offset")
    (chip,), radio = answer["chips"], answer["capabilities"][0]
    assert chip["chip"] == "c5" and chip["flash_offset"] == "0x2000" and "--after watchdog-reset" in str(chip["quirks"])
    assert radio["id"] == "c5-radio" and radio["inc"] == "rf_rx.h"
    for fact in ("tunes 2096 to 2826 and 4730 to 6364 MHz", "confirmed at 17 frequencies from 2120 to 2600.55 MHz", "Apache-2.0", "libphy.a", "RAM images only"):
        assert fact in radio["quirk"], fact

    # One receiver for three chips. Each needs other files, and a card never has those of another chip.
    for chip in ("s3", "c6", "c5"):
        (radio,) = _find(f"chip:{chip} driver:radio")["capabilities"]
        assert (radio["id"], radio["inc"]) == ("radio", "ebm_radio.h") and re.findall(r"(\w\d)_radio_backend\.c", radio["src"]) == [chip], radio
        for fact in ("RAM images only", "Tuning is not receiving", "Apache-2.0", "libphy.a"):
            assert fact in radio["quirk"], fact
    assert "chip:s3, chip:c6, chip:c5" in parts("driver:radio")["radio"]["src"]

    # What is missing is said to be missing, and nothing else is offered instead.
    got = parts("save high score to flash or deep sleep battery handheld")
    assert {i: c["status"] for i, c in got.items()} == dict.fromkeys(("flash-storage", "sleep", "battery-gauge"), "not_implemented")

    for query, first in (
        ("usb 63 bytes", "capture-stream"), ("read adc knob", "adc"), ("move a servo", "pwm"), ("drive qspi display", "spi-display"), ("st7789", "spi-display"),
        ("connect to wifi and publish mqtt", "wireless-stacks"), ("undefined reference to memcpy", "c-library"), ("send CAN frames", "can-bus"),
        ("sdr receiver esp32-c6 raw iq", "radio"), ("capture iq samples into psram at 16 MS/s esp32-s3", "radio"), ("lora receiver", "sx1262-rx"),
        ("driver:simd fir", "pie-dsp"), ("driver:capture_stream", "capture-stream"), ("app:split_bank", "dual-core"), ("driver:gpio chip:s3", "gpio"),
    ):
        assert next(iter(parts(query))) == first, (query, list(parts(query)))

    # A chip by itself: its limits, the traps of its boards, and what there is for it. Another chip's part is marked.
    answer = _find("chip:s3")
    assert "heltec_park" in str(answer["chips"][0]["board_traps"]) and "c5-radio" in answer["chips"][0]["not_on_this_chip"]
    assert all("s3" in c["chips"] for c in answer["capabilities"]) and "driver:<id>" in answer["hint"]
    assert parts("chip:c5 driver:i2c-master")["i2c-master"]["not_on"] == ["c5"]
    assert not parts("chip:h2") and "for h2" in _find("chip:h2")["hint"]
    assert [c["images_that_ran_on_a_board"].split()[0] for c in _find("esp32-c6 or esp32-p4")["chips"]] == ["1", "0"]

    # Even with everything in it, an answer fits into one message, and it names the parts that did not get in.
    assert [c["chip"] for c in _find("chip:s3 chip:c5", detail="full")["chips"]] == ["s3", "c5"]
    assert "i2s-audio" in _find("chip:s3 stream audio from an i2s microphone to the pc", detail="full")["more_capabilities"]

    # category leaves the rest out, in both directions. A tool's name and the verbs ask for tools.
    listed = _find("all", category="capability")
    assert [c["id"] for c in listed["capabilities"]] == [c.id for c in mcp_catalog.CAPABILITIES] and not listed["tools"] and not listed["guides"]
    for query, kwargs in (("scope", {"category": "rpc"}), ("guide:all", {}), ("esp_scope", {}), ("verb:export", {})):
        assert "capabilities" not in _find(query, **kwargs), query


def test_a_card_only_names_what_the_chip_has() -> None:
    """A function that a header has for one chip of a card but not for another has to be in lacks. The preprocessor knows, so a changed header shows up here."""
    flags = {"s3": "S3", "c3": "C3", "esp32": "LX6", "c5": "C5", "c6": "C6", "p4": "P4"}
    folders = [f"-I{ROOT / folder}" for folder in ("baremetal/core", "baremetal/drivers", "baremetal/dsp", "baremetal/gfx", "baremetal/audio", "baremetal/radio", "usb/include")]
    for c in mcp_catalog.CAPABILITIES:
        names = {m[1] for s in (*c.signatures, *c.more_signatures) if (m := re.search(r"(\w+)\(", s))}
        has = {}
        for chip in c.chips if c.header and names else ():
            argv = ["cc", "-E", "-dD", *folders, f"-I{ROOT / 'baremetal' / chip}", "-DEBM_HOST", f"-D{flags[chip]}", "-DCPU_MHZ=240", "-DXTAL_MHZ=40", "-DHF=0", str(ROOT / c.header)]
            text = subprocess.run(argv, capture_output=True, text=True, check=True).stdout
            has[chip] = {name for name in names if re.search(rf"\b{name}\s*\(", text)}
        for chip in has:
            assert set.union(*has.values()) - has[chip] == set(c.lacks.get(chip, ())), (c.id, chip)

    for detail in ({}, {"detail": "full"}):
        with_stream = {chip: "ebm_adc_start(" in str(_find(f"chip:{chip} driver:adc", **detail)["capabilities"][0]["api"]) for chip in ("s3", "c3", "esp32")}
        assert with_stream == {"s3": True, "c3": True, "esp32": False}, with_stream


def test_several_drivers_in_one_program() -> None:
    def compose(chip: str, drivers: str, template: str = "starter") -> dict:
        """As scripts call it, from any folder."""
        command = [sys.executable, "-B", str(ROOT / "host/mcp_catalog.py"), "compose", "--chip", chip, "--drivers", drivers, "--template", template, "--json"]
        run = subprocess.run(command, capture_output=True, text=True, cwd="/", timeout=30)
        answer = json.loads(run.stdout)
        assert list(answer) == ["ok", "chip", "drivers", "includes", "extra_src", "extra_inc", "conflicts", "warnings", "errors"] and not run.stderr
        assert run.returncode == (0 if answer["ok"] else 2) and answer["ok"] == (not answer["conflicts"] and not answer["errors"])
        assert answer["ok"] or not (answer["includes"] or answer["extra_src"] or answer["extra_inc"])
        return answer

    # Two drivers are both in the answer, with one set of lines for the Makefile. The chip still counts.
    answer = _find("chip:s3 driver:adc driver:pwm", category="capability")
    lines = {"ok": True, "chip": "s3", "includes": ["ebm_adc.h", "ebm_pwm.h"], "extra_src": "drivers/ebm_adc.c drivers/ebm_pwm.c", "extra_inc": "-Idrivers"}
    assert [c["id"] for c in answer["capabilities"]] == ["adc", "pwm"]
    assert answer["compose"] == {**lines, "complete": True, "resolved": ["adc", "pwm"], "unresolved": []}
    assert compose("esp32s3", "adc, pwm,ADC") == {**lines, "drivers": ["adc", "pwm"], "conflicts": [], "warnings": [], "errors": []}
    answer = _find("chip:c5 driver:adc driver:radio")
    assert [c["id"] for c in answer["capabilities"]] == ["radio"] and "adc is not for c5" in str(answer["compose"]["warnings"])

    # find() also helps with a part of what somebody wants. Then it names what is missing, so that nobody takes "ok" for all of it. Words beside
    # a name change nothing about that.
    for query, resolved, unresolved in (
        ("chip:s3 driver:adc driver:pwmm", ["adc"], ["pwmm"]),  # a typo
        ("chip:s3 driver:adc driver:twai", ["adc"], ["twai"]),  # only a demo
        ("chip:c5 driver:adc driver:radio", ["radio"], ["adc"]),  # not on this chip
        ("chip:s3 driver:adc driver:psram", ["opi-psram", "adc"], ["psram"]),  # can mean two parts
        ("chip:s3 driver:pwmm", ["pwm"], ["pwmm"]),
        ("chip:s3 driver:rmt driver:pcnt", [], ["rmt", "pcnt"]),
        ("stream audio from an i2s microphone to the pc", ["ebm1-frames"], ["audio-input-effects"]),
        ("chip:s3 pwm driver:pwmm", ["pwm"], ["pwmm"]),
        ("chip:s3 driver:xyz read a knob", ["adc"], ["xyz"]),
        ("chip:s3 driver:twai read a car", [], ["twai"]),
        ("chip:s3 driver:adc driver:pwm log to flash", ["adc", "pwm"], ["flash-storage"]),  # a word that is the name of a part
        ("chip:s3 driver:adc on a display", ["screen-strips", "display-co5300", "adc"], ["display"]),
        ("chip:s3 adc and dac", ["adc"], ["dac-audio"]),  # the S3 has none
    ):
        answer = _find(query)
        fields = {key: answer["compose"][key] for key in ("ok", "complete", "resolved", "unresolved")}
        assert fields == {"ok": bool(resolved), "complete": False, "resolved": resolved, "unresolved": unresolved}, (query, fields)
        assert answer["hint"].startswith(f"Incomplete, not resolved: {', '.join(unresolved)}. ") and answer["compose"]["warnings"], answer

    for query, resolved in (
        ("chip:s3 driver:adc pwm", ["adc", "pwm"]),
        ("chip:s3 driver:adc driver:psram octal", ["opi-psram", "adc"]),  # words can tell which one a name means
        ("chip:s3 driver:adc read a battery", ["adc"]),  # the ADC does that, although there is no battery gauge
        ("chip:s3 driver:adc play a tone on the second core", ["adc"]),
    ):
        answer = _find(query)
        assert answer["compose"]["complete"] and answer["compose"]["resolved"] == resolved, (query, answer)
    assert "synth" in answer["more_capabilities"] and "Your words also fit " in str(answer["compose"]["warnings"]), answer
    for name in {name for part in mcp_catalog.CAPABILITIES for name in (part.id, *part.drivers)}:
        answer = mcp_catalog.search_catalog(f"chip:s3 driver:{name} with a knob")["compose"]
        assert name in answer["unresolved"] or mcp_catalog._parts_by_name(name) & {*answer["resolved"]}, (name, answer)
        assert answer["complete"] == (not answer["unresolved"]), (name, answer)

    # A question in words has four cards at most. If it needs more parts, it names them, and the question that gets all of them.
    answer = _find("adc pwm i2c display sound fft crypto")["compose"]
    everything = _find(re.search(r"find\('([^']+)'\)", " ".join(answer["warnings"]))[1])["compose"]
    assert len(answer["resolved"]) == 4 and not answer["complete"] and {"adc", "i2s-audio"} <= set(answer["unresolved"]), answer
    assert everything["ok"] and everything["complete"] and set(everything["resolved"]) == {*answer["resolved"], *answer["unresolved"]}, everything

    # Exclusive hardware is a conflict, however somebody asks.
    timer = [{"resource": "TG0_T0", "drivers": ["dac-audio", "timestamp-clock"]}]
    for query in ("driver:dac driver:rx-timing", "chip:esp32 driver:dac driver:rx-timing"):
        answer = _find(query)["compose"]
        assert answer["ok"] is False and answer["conflicts"] == timer and "extra_src" not in answer, answer
    answer = compose("esp32", "dac,rx-timing")
    assert answer["conflicts"] == timer and "timestamp-clock is not for esp32" in answer["errors"][0]
    assert [c["resource"] for c in compose("s3", "usb-otg-bulk,ebm1-frames")["conflicts"]] == ["USB_SERIAL"]
    answer = _find("chip:s3 driver:display-co5300 driver:sx1262-rx")["compose"]  # nothing is missing, but they cannot go together
    assert answer["complete"] and not answer["ok"] and answer["conflicts"] and "extra_src" not in answer

    # SPI, a second serial port, interrupts and timing go together, and the last one brings its flag for the compiler.
    for chip, drivers in (("s3", "spi,uart,irq,probe,adc,pwm,i2c"), ("c3", "spi,uart,irq,probe,adc,pwm,i2c"), ("esp32", "uart,irq,probe,adc,pwm,i2c")):
        answer = compose(chip, drivers)
        assert answer["ok"] and not answer["warnings"] and answer["extra_inc"] == "-Idrivers -DEBM_PROBE" and "ebm_probe.h" in answer["includes"], answer
    for chip, drivers, hardware in (("esp32", "irq,dac", ["TG0_T0", "CPU0_IRQ"]), ("s3", "irq,rx-timing", ["TG0_T0"]), ("s3", "spi,display-co5300", ["GPSPI2"])):
        assert [c["resource"] for c in compose(chip, drivers)["conflicts"]] == hardware, drivers

    # Of two alternatives a program needs only one, so they are no conflict, and a name that fits both has to be made clear.
    for query in ("driver:psram", "psram", "timer", "chip:s3 driver:psram driver:adc"):
        answer = _find(query)
        assert len(answer["capabilities"]) > 1 and answer["compose"]["ok"] and answer["compose"]["extra_src"], answer
    assert "psram can be opi-psram, quad-psram" in str(answer["compose"]["warnings"]) and "No part is called foo." in str(_find("driver:foo driver:bar")["compose"])
    assert "adc is not in mcp_rpc." in str(_find("app:mcp_rpc driver:adc")["compose"])

    # If there are several of it, such as DMA channels, PWM channels or pins, that is only a warning.
    answer = compose("s3", "display-co5300,sx1262-rx")
    assert [c["resource"] for c in answer["conflicts"]] == ["GPSPI2"] and "GDMA_CH0 is used by display-co5300, sx1262-rx" in str(answer["warnings"])
    answer = _find("chip:s3 driver:pwm driver:capture-40mhz")["compose"]
    assert answer["ok"] and "LEDC is used by" in str(answer["warnings"]) and "capture-40mhz is demo_only" in str(answer["warnings"])
    assert "GPIO33 to 37" in str(compose("s3", "pwm,opi-psram")["warnings"])

    # Parts that go through the same driver share it. One that takes the place of another's file leaves that out.
    answer = compose("s3", "touch,i2c-master,display-co5300,screen-strips")
    assert answer["ok"] and not answer["warnings"] and answer["extra_src"].split().count("drivers/i2c_master.c") == 1
    answer = compose("s3", "capture-stream,usb-otg-bulk")
    assert answer["ok"] and "usb_packets.c" not in answer["extra_src"] and "RAM image" in str(answer["warnings"]) and "-DEBM_BAREMETAL" in answer["extra_inc"]

    # A template has drivers of its own.
    assert compose("s3", "sx1262-rx")["ok"] and compose("s3", "sx1262-rx", "gfx_display")["conflicts"][0]["resource"] == "GPSPI2"
    answer = compose("s3", "adc", "game_2d")
    assert answer["ok"] and answer["extra_src"] == "drivers/ebm_adc.c" and "display-co5300 takes GPIO4 to 7" in str(answer["warnings"])
    assert "usb_packets.c" in compose("s3", "usb-otg-bulk", "pie_stream")["errors"][0]

    for chip, drivers, template, why in (
        ("s3", "adc,pvm", "starter", "Similar: pm, pwm"), ("s3", "display", "starter", "Name one of them"), ("s3", "rmt-led-ir", "starter", "demo_only"),
        ("s3", ",", "starter", "at least one"), ("s9", "adc", "starter", "No chip"), ("c3", "adc", "game_2d", "No template"),
    ):
        assert why in str(compose(chip, drivers, template)["errors"]), (chip, drivers, template)

    # Every part that is ready names files that are there, on each of its chips.
    for c in mcp_catalog.CAPABILITIES:
        for chip in c.chips if c.status == "ready_to_call" else ():
            answer = mcp_catalog.compose_by_name(chip, [c.id])
            assert answer["ok"] and all((ROOT / "baremetal" / file).is_file() for file in answer["extra_src"].split()), (chip, answer)


def test_commands_from_any_folder() -> None:
    """The commands of a hint have to work as they are, wherever the server was started, and both have to mean the same folder."""
    repo, here = mcp_catalog._REPO_ROOT, os.getcwd()
    clone = "git clone https://github.com/Keven-Crick/esp-metal ~/esp-metal; bash ~/esp-metal"
    with tempfile.TemporaryDirectory() as tmp:
        mine, spaces, installed = (Path(os.path.realpath(tmp)) / name for name in ("robot", "my robot", "installed"))
        for folder in (mine, spaces, installed):  # the last one is the server from uvx, which comes without scripts
            folder.mkdir()
        try:
            for server, started_in, writable, esp_metal, app in (
                (repo, repo, True, "bash .", "../my-app"),
                (repo, repo, False, "bash .", "~/my-app"),  # a checkout in / or /opt
                (repo, mine, True, f"bash {repo}", f"{mine}/my-app"),
                (installed, mine, True, clone, f"{mine}/my-app"),
                (installed, mine, False, clone, "~/my-app"),  # many programs start their servers in /
                (installed, spaces, True, clone, "~/my-app"),  # make cannot work there
                (installed, repo, True, "bash .", "../my-app"),
            ):
                mcp_catalog._REPO_ROOT = server
                os.chdir(started_in)
                with mock.patch("os.access", return_value=writable):
                    hint = mcp_catalog.search_catalog("chip:s3 driver:adc driver:pwm")["hint"]
                script = f"{esp_metal}/scripts/new_app.sh".replace(" ./", " ")
                want = f"{script} {app} --chip s3 --template starter --drivers adc,pwm; run('firmware_build', {{'project_dir': '{app}', 'target': 'ram'}})."
                assert hint == f"No .c file to read. {want}", (hint, want)
            assert mcp_catalog.new_app_command("p4").startswith("make -C baremetal ")
            mcp_catalog._REPO_ROOT = repo
            os.chdir(mine)
            assert mcp_catalog.new_app_command("p4").startswith(f"make -C {repo}/baremetal ")
        finally:
            mcp_catalog._REPO_ROOT = repo
            os.chdir(here)


def test_build_of_your_own_project() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        app, calls, says = Path(os.path.realpath(tmp)) / "my-app", [], []
        (app / "build").mkdir(parents=True)

        def image(chip: str, mode: str, data: bytes) -> None:
            path = app / f"build/ebm_{chip}_starter_{mode}"
            path.with_suffix(".bin").write_bytes(data)
            path.with_suffix(".json").write_text(json.dumps({"chip": chip, "mode": mode, "sha256": hashlib.sha256(data).hexdigest(), "rom_calls": 0}))

        def fake_make(argv, **_kwargs):
            calls.append(argv)
            if says:
                return subprocess.CompletedProcess(argv, 2, stdout="", stderr=says[0])
            image("c3", argv[-1].removeprefix("TARGET="), b"the new image")
            return subprocess.CompletedProcess(argv, 0, stdout="", stderr="")

        server = mcp_server.EspMcpServer(subprocess_runner=fake_make)

        def build(**arguments) -> dict:
            params = {"name": "run", "arguments": {"name": "firmware_build", "arguments": arguments}}
            return server.handle({"jsonrpc": "2.0", "id": 41, "method": "tools/call", "params": params})["result"]["structuredContent"]

        # make only runs in a project of this kit, whose Makefile decides about everything but the target.
        (app / "Makefile").write_text("all:\n\ttrue\n")
        for arguments, field in (
            ({"project_dir": str(app)}, "project_dir"), ({"project_dir": str(app / "nothing")}, "project_dir"), ({"project_dir": str(ROOT / "baremetal")}, "project_dir"),
            ({"project_dir": "../my app; rm -rf /"}, "project_dir"), ({"project_dir": "templates/starter", "chip": "s3"}, "chip"), ({"app": "starter"}, "chip"),
        ):
            answer = build(target="ram", **arguments)
            assert answer["code"] == "invalid_arguments" and answer["field"] == field and not calls, answer

        # An older image for another chip is there, too. The answer is about the one that was built now.
        (app / "Makefile").write_text("EBM_ROOT ?= /path/to/esp-metal\nall:\n\ttrue\n")
        image("s3", "ram", b"an old image")
        answer, binary = build(project_dir=str(app), target="ram"), app / "build/ebm_c3_starter_ram.bin"
        assert calls == [["make", "-C", str(app), "TARGET=ram"]]
        load = answer.pop("next")
        assert answer == {
            "ok": True, "binary_path": str(binary), "bytes": 13, "sha256": hashlib.sha256(b"the new image").hexdigest(), "chip": "c3", "target": "ram", "rom_calls": 0,
        }
        assert load["name"] == "firmware_load_ram" and load["arguments"]["bin_path"] == str(binary) and load["arguments"]["chip"] == "esp32c3"
        assert build(project_dir=str(app), target="flash")["binary_path"].endswith("_flash.bin")

        # A relative path starts where the server was started, like every other path that an agent gives.
        here = os.getcwd()
        try:
            os.chdir(tmp)
            assert build(project_dir="my-app", target="ram")["binary_path"] == str(binary)
        finally:
            os.chdir(here)

        # The lines that help are the compiler's.
        says.append(f"make[1]: Entering directory\n{app}/main.c:7:5: error: implicit declaration of function 'foo'\ncc1: all warnings being treated as errors\n")
        answer = build(project_dir=str(app), target="ram")
        assert answer["ok"] is False and answer["detail"] == f"{app}/main.c:7:5: error: implicit declaration of function 'foo'"


def test_run_strict_validation_and_self_healing_errors() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        tx = MockHardwareTransport(chip="esp32s3")
        srv = mcp_server.EspMcpServer(tx, capture_store=mcp_captures.CaptureStore(root=Path(tmp) / "caps"))

        def run_tool(name: str, arguments: dict | None = None):
            params = {"name": "run", "arguments": {"name": name, "arguments": arguments if arguments is not None else {}}}
            return srv.handle({"jsonrpc": "2.0", "id": 20, "method": "tools/call", "params": params})

        # Unknown tool -> structured unknown_tool + top-3 did_you_mean.
        r_unk = run_tool("esp_scop", {})
        assert r_unk["result"]["isError"] is True
        sc = r_unk["result"]["structuredContent"]
        assert sc["code"] == "unknown_tool"
        assert "esp_scope" in sc["did_you_mean"] and 1 <= len(sc["did_you_mean"]) <= 3

        # Missing required argument -> invalid_arguments with field + accepted_fields + valid_shape.
        r_miss = run_tool("esp_gpio", {"pin": 5})
        sc = r_miss["result"]["structuredContent"]
        assert sc["code"] == "invalid_arguments" and sc["field"] == "mode"
        assert "mode" in sc["accepted_fields"]
        assert sc["valid_shape"]["name"] == "esp_gpio"
        assert sc["valid_shape"]["arguments"]["pin"] == 5

        # No fuzzy coercion: string "5" and bool True must both be rejected for integer pin.
        for bad_pin in ("5", True, 5.0):
            r_bad = run_tool("esp_gpio", {"pin": bad_pin, "mode": "in"})
            sc = r_bad["result"]["structuredContent"]
            assert sc["code"] == "invalid_arguments" and sc["field"] == "pin", (bad_pin, sc)

        # Injection guard: op/id rejected before reaching transport.
        before = len(tx.seen)
        r_inj = run_tool("esp_temp", {"op": "gpio", "id": 999, "pin": 5, "mode": "out", "val": 1})
        sc = r_inj["result"]["structuredContent"]
        assert sc["code"] == "invalid_arguments" and sc["field"] in ("id", "op")
        assert len(tx.seen) == before

        # Espressif 83,333 Hz scope ceiling enforced across all chips.
        r_fast = run_tool("esp_scope", {"ch": 0, "rate_hz": 100000, "n": 64})
        sc = r_fast["result"]["structuredContent"]
        assert r_fast["result"]["isError"] is True
        assert sc["code"] == "invalid_arguments" and sc["field"] == "rate_hz"
        assert sc["valid_shape"]["arguments"]["rate_hz"] == 83333
        assert len(tx.seen) == before

        # Allowed rate returns requested rate_hz and exact board actual_rate_hz (timer_hz / timer_div).
        r_ok = run_tool("esp_scope", {"ch": 0, "rate_hz": 48000, "n": 4096})
        sc = r_ok["result"]["structuredContent"]
        assert r_ok["result"]["isError"] is False
        assert sc["rate_hz"] == 48000 and sc["requested_rate_hz"] == 48000
        assert sc["actual_rate_hz"] == 48076.923
        assert sc["ebm1_frames"] == 8 and sc["ebm1_bytes"] == 8469
        assert "ebm1_b64" not in sc and "samples" not in sc

        # 83,333 Hz cap also applies on classic ESP32.
        tx_lx6 = MockHardwareTransport(chip="esp32")
        srv_lx6 = mcp_server.EspMcpServer(tx_lx6, capture_store=mcp_captures.CaptureStore(root=Path(tmp) / "caps2"))
        r_lx6_bad = srv_lx6.handle({
            "jsonrpc": "2.0", "id": 21, "method": "tools/call",
            "params": {"name": "run", "arguments": {"name": "esp_scope", "arguments": {"ch": 5, "rate_hz": 100000, "n": 64}}},
        })
        assert r_lx6_bad["result"]["isError"] is True
        assert r_lx6_bad["result"]["structuredContent"]["code"] == "invalid_arguments"
        r_lx6_ok = srv_lx6.handle({
            "jsonrpc": "2.0", "id": 22, "method": "tools/call",
            "params": {"name": "run", "arguments": {"name": "esp_scope", "arguments": {"ch": 5, "rate_hz": 83333, "n": 4096}}},
        })
        assert r_lx6_ok["result"]["isError"] is False
        assert r_lx6_ok["result"]["structuredContent"]["actual_rate_hz"] == 83333.333

        # Fallback divider math clamps at timer_div=30 (83,333.33 Hz), never 25 (100 kHz).
        assert mcp_server._compute_actual_scope_rate("esp32s3", 100000) == 83333.33
        assert mcp_server._compute_actual_scope_rate("esp32c6", 100000) == 83333.33
        assert mcp_server._compute_actual_scope_rate("esp32c3", 83333) == 83333.33

        # Unknown JSON-RPC method still returns -32601.
        assert srv.handle({"jsonrpc": "2.0", "id": 22, "method": "bogus"})["error"]["code"] == -32601


def test_capture_store_vcd_lru_and_spill() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        cap_root = Path(tmp) / "captures"
        store = mcp_captures.CaptureStore(root=cap_root, max_captures=3, max_bytes=256 * 1024 * 1024)
        tx = MockHardwareTransport(chip="esp32s3")
        srv = mcp_server.EspMcpServer(tx, capture_store=store)

        def call(name: str, args: dict):
            r = srv.handle({"jsonrpc": "2.0", "id": 30, "method": "tools/call", "params": {"name": "run", "arguments": {"name": name, "arguments": args}}})
            return r["result"]["isError"], r["result"]["structuredContent"]

        # 1. Capture via esp_scope -> handle + summary + slice + verify + VCD.
        is_err, sc = call("esp_scope", {"ch": 0, "rate_hz": 50000, "n": 256})
        assert not is_err and sc["ebm1_verified"] is True
        cid = sc["capture_id"]
        assert "ebm1_b64" not in sc and "samples" not in sc

        is_err, lst = call("capture_list", {})
        assert not is_err and lst["count"] == 1 and lst["captures"][0]["capture_id"] == cid

        is_err, summ = call("capture_summary", {"capture_id": cid})
        assert not is_err and summ["verified"] is True
        s = summ["summary"]
        assert s["samples"] == 256 and s["vpp_codes"] == 3800
        assert s["edge_count"] >= 14
        assert 1400.0 <= s["est_freq_hz"] <= 1700.0  # 50 kHz / 32 samples = 1562.5 Hz
        assert s["glitches"]["count"] >= 1 and 70 in s["glitches"]["indices"]

        # Exact slice vs downsampled min/max envelope.
        is_err, sl_exact = call("capture_slice", {"capture_id": cid, "start_sample": 10, "count": 20, "max_points": 50})
        assert not is_err and sl_exact["mode"] == "exact" and len(sl_exact["samples"]) == 20

        is_err, sl_env = call("capture_slice", {"capture_id": cid, "start_sample": 0, "count": 256, "max_points": 32})
        assert not is_err and sl_env["mode"] == "minmax_envelope" and len(sl_env["envelope"]) == 32
        # Verify the glitch at index 70 (low=100 inside a high half-cycle) is preserved in the min/max envelope.
        assert any(lo == 100 and hi == 3900 for _idx, lo, hi in sl_env["envelope"])

        # Strict verify pass.
        is_err, ver_ok = call("capture_verify", {"capture_id": cid})
        assert not is_err and ver_ok["verified"] is True and ver_ok["drops"] == 0 and ver_ok["crc32c"] == "pass"

        # IEEE 1364 VCD export.
        vcd_path = Path(tmp) / "out.vcd"
        is_err, vcd_res = call("capture_export_vcd", {"capture_id": cid, "out_path": str(vcd_path)})
        assert not is_err and vcd_path.is_file()
        vcd_text = vcd_path.read_text(encoding="utf-8")
        assert "$timescale 1 ns $end" in vcd_text
        assert "$scope module esp32_scope $end" in vcd_text
        assert "$var wire 1 ! dig $end" in vcd_text
        assert '$var wire 12 " adc [11:0] $end' in vcd_text
        assert "$dumpvars" in vcd_text and "#0" in vcd_text
        assert "#320000" in vcd_text and "#5120000" in vcd_text
        assert vcd_res["step_ns"] == 20000

        # 2. LRU eviction: save 2 more (total 3), touch cid #1, save #4 -> cid #2 evicted, cid #1 kept!
        _, sc2 = call("esp_scope", {"ch": 0, "rate_hz": 50000, "n": 64})
        _, sc3 = call("esp_scope", {"ch": 0, "rate_hz": 50000, "n": 64})
        cid2, cid3 = sc2["capture_id"], sc3["capture_id"]
        # Touch cid #1 so cid2 becomes the LRU victim.
        call("capture_summary", {"capture_id": cid})
        _, sc4 = call("esp_scope", {"ch": 0, "rate_hz": 50000, "n": 64})
        cid4 = sc4["capture_id"]

        _, lst2 = call("capture_list", {})
        present = {c["capture_id"] for c in lst2["captures"]}
        assert present == {cid, cid3, cid4}, present
        assert not (cap_root / f"{cid2}.ebm1").exists()

        # 3. 1-bit disk corruption fails closed on capture_verify.
        ebm_file = cap_root / f"{cid4}.ebm1"
        mut = bytearray(ebm_file.read_bytes())
        mut[36] ^= 0x01
        ebm_file.write_bytes(bytes(mut))
        is_err, ver_bad = call("capture_verify", {"capture_id": cid4})
        assert is_err and ver_bad["verified"] is False and "CRC-32C" in ver_bad["message"]

        # 4. >24 KiB output auto-spill test (at real 24 KiB threshold!).
        big_payload = {"ok": True, "blob": "X" * 30000}
        bounded = store.bound_output(big_payload, mcp_captures.DEFAULT_OUTPUT_LIMIT_BYTES)
        raw_bounded = json.dumps(bounded, separators=(",", ":"), ensure_ascii=True).encode("utf-8")
        assert len(raw_bounded) <= mcp_captures.DEFAULT_OUTPUT_LIMIT_BYTES
        assert bounded["truncated"] is True and bounded["full_bytes"] > mcp_captures.DEFAULT_OUTPUT_LIMIT_BYTES
        spill_file = Path(bounded["file_path"])
        assert spill_file.is_file()
        assert json.loads(spill_file.read_text(encoding="utf-8")) == big_payload


def test_firmware_catalog_build_and_flash_safety_gates() -> None:
    lock_port, mcp_server._lock_port = mcp_server._lock_port, lambda _port: None  # these ports do not exist
    try:
        _firmware_catalog_build_and_flash_safety_gates()
    finally:
        mcp_server._lock_port = lock_port


def _firmware_catalog_build_and_flash_safety_gates() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        calls: list[list[str]] = []

        def fake_runner(argv, **_kwargs):
            calls.append(list(argv))
            # Simulate esptool read-flash writing identical 1 MiB files.
            if "read-flash" in argv:
                dest = Path(argv[-1])
                dest.write_bytes(b"\xE9" + b"\xAB" * (1048576 - 1))
                return subprocess.CompletedProcess(argv, 0, stdout="MAC: aa:bb:cc:dd:ee:ff\n", stderr="")
            return subprocess.CompletedProcess(argv, 0, stdout="MAC: aa:bb:cc:dd:ee:ff\n", stderr="")

        srv = mcp_server.EspMcpServer(
            capture_store=mcp_captures.CaptureStore(root=Path(tmp) / "caps"),
            subprocess_runner=fake_runner,
        )

        def call(name: str, args: dict):
            r = srv.handle({"jsonrpc": "2.0", "id": 40, "method": "tools/call", "params": {"name": "run", "arguments": {"name": name, "arguments": args}}})
            return r["result"]["isError"], r["result"]["structuredContent"]

        # Firmware catalog reads every image in the current hash list.
        current = (ROOT / "docs/PROVENANCE.md").read_text().split("\n## Current image SHA-256 hashes\n")[1].split("\n## ")[0]
        listed = len(re.findall(r"^[0-9a-f]{64}  ebm_", current, re.M))
        is_err, cat = call("firmware_catalog", {})
        assert not is_err and listed and cat["total_images_in_repo"] == cat["matched"] == listed == sum(len(t) for apps in cat["levels"].values() for t in apps.values())
        is_err, cat_c5 = call("firmware_catalog", {"chip": "c5"})
        listed_c5 = len(re.findall(r"^[0-9a-f]{64}  ebm_c5_", current, re.M))
        assert not is_err and listed_c5 and cat_c5["matched"] == listed_c5 and all(i["flash_offset"] in ("0x2000", None) for i in cat_c5["images"])

        # The ESP32-P4 and otg_stream can be built, whether the hash list has them yet or not.
        for chip, apps in (("p4", {"starter", "mcp_rpc"}), ("s3", {"otg_stream"})):
            is_err, cat = call("firmware_catalog", {"chip": chip})
            known = {i["app"] for i in cat["images"]} | {a.split()[1] for a in cat["buildable_without_listed_hash"]}
            assert not is_err and apps <= known, cat
            calls.clear()
            for app in apps:
                call("firmware_build", {"chip": chip, "app": app, "target": "ram", "out_dir": str(Path(tmp) / "build")})
            assert [c[0] for c in calls] == ["make"] * len(apps), calls
        calls.clear()
        for chip, app in mcp_server.RAM_ONLY:
            is_err, res = call("firmware_build", {"chip": chip, "app": app, "target": "flash"})
            assert is_err and res["field"] == "target" and res["message"].startswith(app + " only runs from RAM") and not calls, res

        # firmware_build rejects unsupported chip/app pair and unsafe out_dir.
        is_err, bad_pair = call("firmware_build", {"chip": "c5", "app": "mcp_rpc", "target": "ram"})
        assert is_err and bad_pair["code"] == "invalid_arguments"
        is_err, bad_out = call("firmware_build", {"chip": "s3", "app": "mcp_rpc", "target": "ram", "out_dir": "x;rm -rf /"})
        assert is_err and bad_out["code"] == "invalid_arguments" and bad_out["field"] == "out_dir"

        port = "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_AA:BB:CC:DD:EE:FF-if00"
        good_sha = "a" * 64
        flash_bin = Path(tmp) / "ebm_s3_mcp_rpc_flash.bin"
        ram_bin = Path(tmp) / "ebm_s3_mcp_rpc_ram.bin"
        heltec_stock = Path(tmp) / "heltec_v43_stock_backup.bin"
        heltec_park = Path(tmp) / "ebm_s3_heltec_park_flash.bin"
        flash_bin.write_bytes(_make_rom_v2_image(chip_id=9, mode="flash"))
        ram_bin.write_bytes(_make_rom_v2_image(chip_id=9, mode="ram"))
        heltec_stock.write_bytes(_make_rom_v2_image(chip_id=9, mode="flash"))
        # Real heltec_park has XIP_TEXT_LEN=0 (pure SRAM image that boots from flash).
        heltec_park.write_bytes(_make_rom_v2_image(chip_id=9, mode="ram"))

        bad_magic_bin = Path(tmp) / "not_an_esp_image.bin"
        bad_magic_bin.write_bytes(b"\x7fELF" + b"\x00" * 512)
        short_bin = Path(tmp) / "too_short.bin"
        short_bin.write_bytes(b"\xE9\x02\x02")
        wrong_chip_c3_bin = Path(tmp) / "c3_image_renamed.bin"
        wrong_chip_c3_bin.write_bytes(_make_rom_v2_image(chip_id=5, mode="flash"))
        wrong_chip_c6_bin = Path(tmp) / "c6_image_renamed.bin"
        wrong_chip_c6_bin.write_bytes(_make_rom_v2_image(chip_id=13, mode="flash"))
        bad_xor_bin = Path(tmp) / "bad_xor.bin"
        bad_xor_bin.write_bytes(_make_rom_v2_image(chip_id=9, mode="flash", corrupt_xor=True))
        bad_sha_bin = Path(tmp) / "bad_sha.bin"
        bad_sha_bin.write_bytes(_make_rom_v2_image(chip_id=9, mode="flash", corrupt_sha=True))
        renamed_ram_bin = Path(tmp) / "totally_not_ram_app.bin"
        renamed_ram_bin.write_bytes(_make_rom_v2_image(chip_id=9, mode="ram"))
        renamed_flash_bin = Path(tmp) / "custom_s3_app.bin"
        renamed_flash_bin.write_bytes(_make_rom_v2_image(chip_id=9, mode="flash"))
        full_backup_bin = Path(tmp) / "full_flash_restore.bin"
        full_backup_bin.write_bytes(b"\xFF" * 0x1000 + b"\xE9" + b"\xAB" * (1048576 - 0x1001))

        # firmware_flash safety_gate refusals:
        # 1. confirm_flash=False
        is_err, res = call("firmware_flash", {"port": port, "bin_path": str(flash_bin), "chip": "esp32s3", "backup_sha256": good_sha, "confirm_flash": False})
        assert is_err and res["code"] == "safety_gate"
        # 2. bad backup_sha256
        is_err, res = call("firmware_flash", {"port": port, "bin_path": str(flash_bin), "chip": "esp32s3", "backup_sha256": "not-a-sha", "confirm_flash": True})
        assert is_err and res["code"] == "safety_gate"
        # 3. RAM image refused (by filename)
        is_err, res = call("firmware_flash", {"port": port, "bin_path": str(ram_bin), "chip": "esp32s3", "backup_sha256": good_sha, "confirm_flash": True})
        assert is_err and res["code"] == "safety_gate"
        # 4. Bare ttyACM0 refused
        is_err, res = call("firmware_flash", {"port": "/dev/ttyACM0", "bin_path": str(flash_bin), "chip": "esp32s3", "backup_sha256": good_sha, "confirm_flash": True})
        assert is_err and res["code"] == "safety_gate"
        # 5. Wrong boot offset on classic ESP32 refused
        is_err, res = call("firmware_flash", {"port": port, "bin_path": str(flash_bin), "chip": "esp32", "backup_sha256": good_sha, "confirm_flash": True, "offset": "0x0"})
        assert is_err and res["code"] == "safety_gate"
        # 6. Heltec stock auto-TX refused
        is_err, res = call("firmware_flash", {"port": port, "bin_path": str(heltec_stock), "chip": "esp32s3", "backup_sha256": good_sha, "confirm_flash": True})
        assert is_err and res["code"] == "safety_gate" and "heltec_park" in res["hint"]
        # 6b. ESP ROM v2 bad magic, truncated header, mismatched chip_id, corrupt checksum/SHA, and renamed RAM image refused
        for bad_img, target_chip, want_sub in (
            (bad_magic_bin, "esp32s3", "magic"),
            (short_bin, "esp32s3", "too short"),
            (wrong_chip_c3_bin, "esp32s3", "chip_id"),
            (wrong_chip_c6_bin, "esp32c5", "chip_id"),
            (bad_xor_bin, "esp32s3", "checksum"),
            (bad_sha_bin, "esp32s3", "SHA-256"),
            (renamed_ram_bin, "esp32s3", "RAM-only"),
        ):
            is_err, res = call(
                "firmware_flash",
                {"port": port, "bin_path": str(bad_img), "chip": target_chip, "backup_sha256": good_sha, "confirm_flash": True},
            )
            assert is_err and res["code"] == "safety_gate" and want_sub in res["precondition"], (bad_img.name, res)
        assert len(calls) == 0, "safety_gate refusals must never invoke esptool"

        # 7. Heltec park image, valid renamed XIP flash image, and >=1 MiB full-flash restore from 0x0 all pass.
        is_err, res = call("firmware_flash", {"port": port, "bin_path": str(heltec_park), "chip": "esp32s3", "backup_sha256": good_sha, "confirm_flash": True})
        assert not is_err and res["verified_flash"] is True
        assert any("write-flash" in c for c in calls) and any("verify-flash" in c for c in calls)

        calls.clear()
        is_err, res = call("firmware_flash", {"port": port, "bin_path": str(renamed_flash_bin), "chip": "esp32s3", "backup_sha256": good_sha, "confirm_flash": True})
        assert not is_err and res["verified_flash"] is True
        assert any("write-flash" in c for c in calls) and any("verify-flash" in c for c in calls)

        calls.clear()
        is_err, res = call("firmware_flash", {"port": port, "bin_path": str(full_backup_bin), "chip": "esp32", "backup_sha256": good_sha, "confirm_flash": True, "offset": "0x0"})
        assert not is_err and res["verified_flash"] is True
        assert any("write-flash" in c for c in calls) and any("verify-flash" in c for c in calls)

        # 8. firmware_load_ram refuses flash image (by name or XIP layout), bad magic, and wrong chip_id,
        # and runs --no-stub load-ram for a valid RAM image.
        calls.clear()
        for bad_ram in (flash_bin, renamed_flash_bin, bad_magic_bin, wrong_chip_c3_bin):
            is_err, res = call("firmware_load_ram", {"port": port, "bin_path": str(bad_ram), "chip": "esp32s3"})
            assert is_err and res["code"] == "safety_gate", (bad_ram.name, res)
        assert len(calls) == 0, "invalid RAM images must never invoke esptool"
        is_err, res = call("firmware_load_ram", {"port": port, "bin_path": str(ram_bin), "chip": "esp32s3"})
        assert not is_err and res["flash_writes"] == 0

        # otg_stream takes the serial port away: say so after loading it, and never write it to flash, whatever its name is.
        assert "port_goes_away" not in res and "serial.Serial(" in res["port_is_free"]
        otg_ram, otg_renamed = Path(tmp) / "ebm_s3_otg_stream_ram.bin", Path(tmp) / "first.bin"
        otg_ram.write_bytes(_make_rom_v2_image(chip_id=9, mode="ram"))
        otg_renamed.write_bytes(_make_rom_v2_image(chip_id=9, mode="flash") + b"otg_failed")
        is_err, res = call("firmware_load_ram", {"port": port, "bin_path": str(otg_ram), "chip": "esp32s3"})
        assert not is_err and "not an error" in res["port_goes_away"] and "port_is_free" not in res, res
        calls.clear()
        for image in (otg_ram, otg_renamed):
            is_err, res = call("firmware_flash", {"port": port, "bin_path": str(image), "chip": "esp32s3", "backup_sha256": good_sha, "confirm_flash": True})
            assert is_err and res["code"] == "safety_gate" and "only runs from RAM" in res["precondition"] and not calls, res

        # The ESP32-P4 boots from 0x2000.
        p4_bin = Path(tmp) / "ebm_p4_starter_flash.bin"
        p4_bin.write_bytes(_make_rom_v2_image(chip_id=18, mode="flash"))
        is_err, res = call("firmware_flash", {"port": port, "bin_path": str(p4_bin), "chip": "esp32p4", "backup_sha256": good_sha, "confirm_flash": True})
        assert not is_err and res["offset"] == "0x2000", res

        # 9. firmware_backup_flash performs 2x cmp=0 readback and writes .sha256 sidecar.
        bak_path = Path(tmp) / "board_stock.bin"
        is_err, res = call("firmware_backup_flash", {"port": port, "chip": "esp32s3", "out_path": str(bak_path)})
        assert not is_err and res["verified_2x_cmp_zero"] is True and len(res["sha256"]) == 64
        assert bak_path.is_file() and Path(res["sha256_file"]).is_file()

        # 10. CRITICAL: Pre-verify MAC via sysfs + read-only esptool read-mac BEFORE write-flash / load-ram.
        mac_calls: list[list[str]] = []
        mac_mode = {"reply": "11:22:33:44:55:66", "rc": 0}

        def mac_runner(argv, **_kwargs):
            mac_calls.append(list(argv))
            if "read-mac" in argv:
                return subprocess.CompletedProcess(
                    argv,
                    mac_mode["rc"],
                    stdout=f"MAC: {mac_mode['reply']}\n" if mac_mode["rc"] == 0 else "",
                    stderr="connect failed\n" if mac_mode["rc"] != 0 else "",
                )
            return subprocess.CompletedProcess(argv, 0, stdout=f"MAC: {mac_mode['reply']}\n", stderr="")

        srv_mac = mcp_server.EspMcpServer(
            capture_store=mcp_captures.CaptureStore(root=Path(tmp) / "caps_mac"),
            subprocess_runner=mac_runner,
        )

        def call_mac(name: str, args: dict):
            r = srv_mac.handle({"jsonrpc": "2.0", "id": 41, "method": "tools/call", "params": {"name": "run", "arguments": {"name": name, "arguments": args}}})
            return r["result"]["isError"], r["result"]["structuredContent"]

        # 10a. firmware_flash MAC mismatch on read-mac -> safety_gate; write-flash MUST NEVER be invoked!
        mac_calls.clear()
        is_err, res = call_mac(
            "firmware_flash",
            {
                "port": port,
                "bin_path": str(flash_bin),
                "chip": "esp32s3",
                "backup_sha256": good_sha,
                "confirm_flash": True,
                "mac": "aa:bb:cc:dd:ee:ff",
            },
        )
        assert is_err and res["code"] == "safety_gate" and "mismatch" in res["precondition"], res
        assert len(mac_calls) == 1 and "read-mac" in mac_calls[0] and "--after" in mac_calls[0] and "no-reset" in mac_calls[0]
        assert not any("write-flash" in c for c in mac_calls), f"write-flash invoked on MAC mismatch: {mac_calls}"
        assert not any("verify-flash" in c for c in mac_calls)

        # 10b. firmware_flash when read-mac fails -> hardware_error; write-flash MUST NEVER be invoked!
        mac_calls.clear()
        mac_mode["rc"] = 2
        is_err, res = call_mac(
            "firmware_flash",
            {
                "port": port,
                "bin_path": str(flash_bin),
                "chip": "esp32s3",
                "backup_sha256": good_sha,
                "confirm_flash": True,
                "mac": "aa:bb:cc:dd:ee:ff",
            },
        )
        assert is_err and res["code"] == "hardware_error", res
        assert len(mac_calls) == 1 and "read-mac" in mac_calls[0]
        assert not any("write-flash" in c for c in mac_calls)

        # 10c. firmware_load_ram MAC mismatch on read-mac -> safety_gate; load-ram MUST NEVER be invoked!
        mac_calls.clear()
        mac_mode["rc"] = 0
        mac_mode["reply"] = "11:22:33:44:55:66"
        is_err, res = call_mac(
            "firmware_load_ram",
            {"port": port, "bin_path": str(ram_bin), "chip": "esp32s3", "mac": "aa:bb:cc:dd:ee:ff"},
        )
        assert is_err and res["code"] == "safety_gate" and "mismatch" in res["precondition"], res
        assert len(mac_calls) == 1 and "read-mac" in mac_calls[0]
        assert not any("load-ram" in c for c in mac_calls), f"load-ram invoked on MAC mismatch: {mac_calls}"

        # 10d. Sysfs USB serial MAC mismatch aborts BEFORE even spawning esptool read-mac.
        orig_read_sysfs = mcp_server._read_sysfs_usb
        try:
            mcp_server._read_sysfs_usb = lambda _rp: {"vid": "303a", "pid": "1001", "serial": "11:22:33:44:55:66"}
            mac_calls.clear()
            is_err, res = call_mac(
                "firmware_flash",
                {
                    "port": port,
                    "bin_path": str(flash_bin),
                    "chip": "esp32s3",
                    "backup_sha256": good_sha,
                    "confirm_flash": True,
                    "mac": "aa:bb:cc:dd:ee:ff",
                },
            )
            assert is_err and res["code"] == "safety_gate" and "USB serial MAC" in res["precondition"], res
            assert len(mac_calls) == 0, f"sysfs MAC mismatch must not spawn esptool: {mac_calls}"

            is_err, res = call_mac(
                "firmware_load_ram",
                {"port": port, "bin_path": str(ram_bin), "chip": "esp32s3", "mac": "aa:bb:cc:dd:ee:ff"},
            )
            assert is_err and res["code"] == "safety_gate" and "USB serial MAC" in res["precondition"], res
            assert len(mac_calls) == 0, f"sysfs MAC mismatch must not spawn esptool: {mac_calls}"

            # 10e. Matching sysfs + read-mac succeeds and runs read-mac BEFORE write-flash / load-ram.
            mcp_server._read_sysfs_usb = lambda _rp: {"vid": "303a", "pid": "1001", "serial": "AA:BB:CC:DD:EE:FF"}
            mac_mode["reply"] = "aa:bb:cc:dd:ee:ff"
            mac_calls.clear()
            is_err, res = call_mac(
                "firmware_flash",
                {
                    "port": port,
                    "bin_path": str(flash_bin),
                    "chip": "esp32s3",
                    "backup_sha256": good_sha,
                    "confirm_flash": True,
                    "mac": "aa:bb:cc:dd:ee:ff",
                },
            )
            assert not is_err and res["verified_flash"] is True and res["mac"] == "aa:bb:cc:dd:ee:ff"
            assert "read-mac" in mac_calls[0] and "write-flash" in mac_calls[1] and "verify-flash" in mac_calls[2]

            mac_calls.clear()
            is_err, res = call_mac(
                "firmware_load_ram",
                {"port": port, "bin_path": str(ram_bin), "chip": "esp32s3", "mac": "aa:bb:cc:dd:ee:ff"},
            )
            assert not is_err and res["flash_writes"] == 0 and res["mac"] == "aa:bb:cc:dd:ee:ff"
            assert "read-mac" in mac_calls[0] and "load-ram" in mac_calls[1]
        finally:
            mcp_server._read_sysfs_usb = orig_read_sysfs


def test_flock_and_tiocexcl_contention_and_board_status() -> None:
    """Holding flock on a pty returns structured device_busy without hanging, and close restores VMIN=1."""
    master, slave = os.openpty()
    pty_path = os.ttyname(slave)
    try:
        tty.setraw(slave)
        # Simulate sibling hardware MCP holding flock on the serial port.
        holder_fd = os.open(pty_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(holder_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)

            srv = mcp_server.EspMcpServer()
            # Read-only board_status detects locked state without opening the tty.
            r_st = srv.handle({
                "jsonrpc": "2.0", "id": 50, "method": "tools/call",
                "params": {"name": "board_status", "arguments": {"port": pty_path}},
            })
            st = r_st["result"]["structuredContent"]["port_info"]
            assert st["lock_state"] == "locked", st

            # Attempting RPC fails closed immediately with code='device_busy'.
            t0 = time.perf_counter()
            r_busy = srv.handle({
                "jsonrpc": "2.0", "id": 51, "method": "tools/call",
                "params": {"name": "run", "arguments": {"name": "esp_temp", "arguments": {"port": pty_path}}},
            })
            elapsed = time.perf_counter() - t0
            assert elapsed < 0.5, f"flock contention hung for {elapsed:.2f}s"
            assert r_busy["result"]["isError"] is True
            sc = r_busy["result"]["structuredContent"]
            assert sc["code"] == "device_busy", sc
            assert "Another program is using it" in sc["message"]
        finally:
            fcntl.flock(holder_fd, fcntl.LOCK_UN)
            os.close(holder_fd)

        # The same if a program has it open without a lock. What it has sent and the board has not read yet is still there afterwards.
        with subprocess.Popen(["sleep", "60"], stdin=slave) as other:
            os.write(slave, b"x" * 9000)
            sc = srv.handle({
                "jsonrpc": "2.0", "id": 52, "method": "tools/call",
                "params": {"name": "run", "arguments": {"name": "esp_temp", "arguments": {"port": pty_path}}},
            })["result"]["structuredContent"]
            other.kill()
        assert sc["code"] == "device_busy" and sc["holder"]["pid"] == other.pid, sc
        left = 0
        while select.select([master], [], [], 0.2)[0]:
            left += len(os.read(master, 65536))
        assert left == 9000, left

        # Once released, PosixSerialTransport acquires flock + TIOCEXCL, blocks a second opener,
        # and restores VMIN=1 on close.
        tx1 = mcp_server.PosixSerialTransport(pty_path, timeout_s=1.0)
        try:
            busy_caught = False
            try:
                mcp_server.PosixSerialTransport(pty_path, timeout_s=1.0)
            except mcp_server.DeviceBusyError:
                busy_caught = True
            assert busy_caught, "second PosixSerialTransport must fail closed with DeviceBusyError"
        finally:
            tx1.close()

        # Verify VMIN=1 restored on close (Chrome/Web Serial compatibility).
        attrs = termios.tcgetattr(slave)
        assert attrs[6][termios.VMIN] == 1, f"expected VMIN=1 after close, got {attrs[6][termios.VMIN]}"
    finally:
        os.close(slave)
        os.close(master)


def test_board_status_on_macos_and_windows() -> None:
    """On a Mac, it lists the USB serial ports and nothing else in /dev, opens none, and calls none free, because it cannot know that.
    On Windows, it does not pretend that no board is connected."""
    opened: list[str] = []
    sys.addaudithook(lambda event, args: opened.append(str(args[0])) if event == "open" else None)
    usb = ["cu.SLAB_USBtoUART", "cu.usbmodem101", "cu.usbserial-0001", "cu.wchusbserial110"]
    with tempfile.TemporaryDirectory() as dev, mock.patch.object(mcp_server, "_PROC_LOCKS", Path(dev) / "no-proc"):
        for name in (*usb, "cu.Bluetooth-Incoming-Port", "cu.debug-console", "cu.wlan-debug", "tty.usbmodem101"):
            (Path(dev) / name).touch()
        opened.clear()
        srv = mcp_server.EspMcpServer(dev_root=Path(dev))

        def board_status(**arguments) -> dict:
            r = srv.handle({"jsonrpc": "2.0", "id": 53, "method": "tools/call", "params": {"name": "board_status", "arguments": arguments}})
            return r["result"]["structuredContent"]

        st, one = board_status(), board_status(port=f"{dev}/cu.usbmodem101")
        assert [p["port"] for p in st["ports"]] == [f"{dev}/{name}" for name in usb] and st["count"] == 4, st
        assert {p["lock_state"] for p in (*st["ports"], one["port_info"])} == {"unknown"}, (st, one)
        assert "lock_state is unknown" in st["note"] and one["note"] == st["note"], (st, one)
        assert not [path for path in opened if path.startswith(dev)], opened
        with mock.patch.object(sys, "platform", "win32"):
            assert "WSL2" in board_status()["note"]

    for port, accepted in (("/dev/cu.usbmodem101", True), ("/dev/tty.usbmodem101", False), ("/dev/cu.", False), ("/dev/cu.x/../ttyUSB0", False)):
        assert (mcp_server._validate_port_path(port) is None) == accepted, port


# Stand-ins for pyserial and esptool, which need not be installed here. This esptool opens and locks its port as the real one
# does, leaves VMIN=0, and closes and opens the port again, as the real one does when it loses the connection.
FAKE_MODULES = {
    "serial/__init__.py": "",
    "serial/tools/__init__.py": "",
    "serial/tools/list_ports.py": "def comports(): return []\n",
    "serial/tools/list_ports_linux.py": "def comports(): return []\n",
    "serial/tools/list_ports_common.py": "class ListPortInfo:\n    def __init__(self, device): self.device = device\n",
    "esptool.py": """
import fcntl, os, sys, termios, time
__version__ = "fake"

def connect():
    fd = os.open(sys.argv[2], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    attrs = termios.tcgetattr(fd)
    attrs[3], attrs[6][termios.VMIN] = 0, 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd

def _main():
    os.close(connect())
    time.sleep(0.05)
    connect()
    print("MAC: aa:bb:cc:dd:ee:ff", flush=True)
    if os.environ.get("FAKE_ESPTOOL") == "hang":
        time.sleep(60)
    sys.exit(2 if os.environ.get("FAKE_ESPTOOL") == "fail" else 0)
""",
}


def _gets_in(path: str, other_fd: int) -> list[str]:
    """What another program can do with the port right now: open it, or lock it through a descriptor it already has."""
    done = []
    try:
        os.close(os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK))
        done.append("open")
    except OSError:
        pass
    try:
        fcntl.flock(other_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.flock(other_fd, fcntl.LOCK_UN)
        done.append("flock")
    except OSError:
        pass
    return done


def test_port_stays_locked_for_a_whole_firmware_call() -> None:
    free = ["open", "flock"]
    shut = ["open"] if os.geteuid() == 0 else []  # TIOCEXCL does not stop root
    master, slave = os.openpty()
    port = os.ttyname(slave)
    runs: list[str] = []
    seen: list[list[str]] = []

    def runner(argv, **kwargs):
        """Run the real wrapper while another program keeps trying, from just before the run to just after it."""
        runs.append(next(a for a in argv if a in ("read-mac", "load-ram", "read-flash", "write-flash", "verify-flash")))
        done = threading.Event()

        def intrude():
            while not done.is_set():
                seen.append(_gets_in(port, slave))

        seen.append(_gets_in(port, slave))
        thread = threading.Thread(target=intrude)
        thread.start()
        try:
            return subprocess.run(argv, **{**kwargs, "timeout": 1 if os.environ["FAKE_ESPTOOL"] == "hang" else 30})
        finally:
            done.set()
            thread.join()
            seen.append(_gets_in(port, slave))

    old_env = {k: os.environ.get(k) for k in ("PYTHONPATH", "FAKE_ESPTOOL")}
    validate, mcp_server._validate_port_path = mcp_server._validate_port_path, lambda *_a, **_kw: None  # allow a pty
    with tempfile.TemporaryDirectory() as tmp:
        try:
            for name, text in FAKE_MODULES.items():
                path = Path(tmp) / "modules" / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text)
            os.environ["PYTHONPATH"] = str(Path(tmp) / "modules")
            ram, flash = Path(tmp) / "app_ram.bin", Path(tmp) / "app.bin"
            ram.write_bytes(_make_rom_v2_image(mode="ram"))
            flash.write_bytes(_make_rom_v2_image(mode="flash"))
            srv = mcp_server.EspMcpServer(capture_store=mcp_captures.CaptureStore(root=Path(tmp) / "caps"), subprocess_runner=runner)

            def call(name: str, mode: str = "ok", **args) -> dict:
                os.environ["FAKE_ESPTOOL"] = mode
                runs.clear()
                seen.clear()
                args = {"port": port, "chip": "esp32s3", "mac": "aa:bb:cc:dd:ee:ff", **args}
                return srv.handle({"jsonrpc": "2.0", "id": 70, "method": "tools/call",
                                   "params": {"name": name, "arguments": args}})["result"]["structuredContent"]

            load = {"name": "firmware_load_ram", "bin_path": str(ram)}
            write = {"name": "firmware_flash", "bin_path": str(flash), "backup_sha256": "a" * 64, "confirm_flash": True}
            backup = {"name": "firmware_backup_flash", "out_path": str(Path(tmp) / "backup.bin")}

            # Somebody else has locked the port, or has it open without a lock: esptool does not start.
            holder = os.open(port, os.O_RDWR | os.O_NOCTTY)
            fcntl.flock(holder, fcntl.LOCK_EX)
            for tool in (load, write, backup):
                assert call(**tool)["code"] == "device_busy" and not runs, (tool, runs)
            os.close(holder)
            with subprocess.Popen(["sleep", "60"], stdin=slave) as reader:
                res = call(**load)
                assert res["code"] == "device_busy" and res["holder"]["pid"] == reader.pid and not runs, res
                reader.kill()
            assert _gets_in(port, slave) == free

            # Nobody gets in during a call or between its esptool runs. Afterwards the port is free, with VMIN=1.
            for tool, mode, code, want_runs in (
                (load, "ok", None, ["read-mac", "load-ram"]),
                (write, "ok", None, ["read-mac", "write-flash", "verify-flash"]),
                (backup, "ok", "hardware_error", ["read-mac", "read-flash", "read-flash"]),  # the stand-in reads nothing
                (write, "fail", "hardware_error", ["read-mac"]),
                (write, "hang", "timeout", ["read-mac"]),
            ):
                res = call(mode=mode, **tool)
                assert res.get("code") == code and res["ok"] is (code is None), res
                assert runs == want_runs, runs
                assert len(seen) > 2 * len(runs) and all(s == shut for s in seen), (tool, mode, [s for s in seen if s != shut])
                assert _gets_in(port, slave) == free, (tool, mode)
                assert termios.tcgetattr(slave)[6][termios.VMIN] == 1, (tool, mode)

            # The board leaves USB and comes back as a new device: the server and the wrapper each lock the new one.
            link = Path(tmp) / "port"
            for use in ("server", "wrapper"):
                old_master, old_slave = os.openpty()
                link.unlink(missing_ok=True)
                link.symlink_to(os.ttyname(old_slave))
                lock = mcp_server._PortLock(str(link))
                locked = lock.fd()
                os.close(old_slave)
                os.close(old_master)
                link.unlink()
                link.symlink_to(port)
                if use == "server":
                    with lock:
                        lock.fd()
                        assert _gets_in(port, slave) == shut
                else:
                    os.environ["FAKE_ESPTOOL"] = "hang"
                    argv = [sys.executable, "-B", str(ROOT / "bench/one_port_esptool.py"), "--port", str(link), "--fd", str(locked), "--", "read-mac"]
                    with subprocess.Popen(argv, pass_fds=(locked,), stdout=subprocess.PIPE, text=True) as proc:
                        assert any(line.startswith("MAC") for line in proc.stdout)
                        assert _gets_in(port, slave) == shut
                        proc.kill()
                    fcntl.ioctl(slave, termios.TIOCNXCL)  # a real port forgets this when its last user is gone
                    with lock:
                        pass
                assert _gets_in(port, slave) == free and termios.tcgetattr(slave)[6][termios.VMIN] == 1, use

            # bench uses the wrapper without --fd.
            os.environ["FAKE_ESPTOOL"] = "ok"
            argv = [sys.executable, "-B", str(ROOT / "bench/one_port_esptool.py"), "--port", port, "--vid", "303a", "--pid", "1001", "--", "read-mac"]
            assert "MAC: aa" in subprocess.run(argv, capture_output=True, text=True, check=True).stdout

            # bench/run_image.py with a port instead of a board file only loads, and the next program gets the port.
            with mock.patch.object(sys, "path", [str(Path(tmp) / "modules"), str(ROOT / "bench"), *sys.path]):
                import run_image

                for words, code, says in (
                    ([str(ram)], 0, "port_is_free"), ([str(flash)], 1, "refused to RAM-load"), ([str(ram), "--flash", "0x0"], 2, "only with a board file"),
                ):
                    said = io.StringIO()
                    with mock.patch.object(sys, "argv", ["run_image.py", port, *words]), contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
                        try:
                            ended = run_image.main()
                        except SystemExit as stop:
                            ended = stop.code
                    assert ended == code and says in said.getvalue() and _gets_in(port, slave) == free, (words, ended, said.getvalue())
                holder = os.open(port, os.O_RDWR | os.O_NOCTTY)
                fcntl.flock(holder, fcntl.LOCK_EX)
                with mock.patch.object(sys, "argv", ["run_image.py", port, str(ram)]), contextlib.redirect_stdout(io.StringIO()) as said:
                    assert run_image.main() == 1 and "device_busy" in said.getvalue()
                os.close(holder)
        finally:
            mcp_server._validate_port_path = validate
            for key, value in old_env.items():
                os.environ.pop(key, None)
                if value is not None:
                    os.environ[key] = value
            os.close(slave)
            os.close(master)


def test_stdio_subprocess_stdout_purity() -> None:
    """Internal print() and raw os.write(1, ...) must never corrupt stdio JSON-RPC frames."""
    script = f"""
import os, sys
sys.path.insert(0, {str(ROOT / 'host')!r})
import mcp_server

class NoisyTransport:
    chip = "esp32c3"
    def sync(self):
        print("NOISY PYTHON PRINT\\nSECOND LINE")
        os.write(1, b"NOISY RAW FD1 OUTPUT\\n")
    def rpc(self, payload):
        print("NOISY RPC PRINT", payload["op"])
        return {{"id": payload["id"], "ok": True, "tsens_raw": 61, "thermal_ok": True}}

mcp_server.serve_stdio(mcp_server.EspMcpServer(NoisyTransport()))
"""
    proc = subprocess.Popen(
        [sys.executable, "-B", "-c", script],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    reqs = [
        {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}},
        {"jsonrpc": "2.0", "id": 2, "method": "tools/list"},
        {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "find", "arguments": {"query": "temp"}}},
        {"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "run", "arguments": {"name": "esp_temp", "arguments": {}}}},
    ]
    out, err = proc.communicate("\n".join(json.dumps(r) for r in reqs) + "\n", timeout=10)
    assert proc.returncode == 0, err

    lines = [ln for ln in out.splitlines() if ln.strip()]
    assert len(lines) == 4, f"expected 4 clean JSON-RPC lines, got {len(lines)}: {out!r}"
    parsed = [json.loads(ln) for ln in lines]
    assert [p["id"] for p in parsed] == [1, 2, 3, 4]
    assert [t["name"] for t in parsed[1]["result"]["tools"]] == ["find", "run", "board_status"]
    assert parsed[3]["result"]["structuredContent"]["tsens_raw"] == 61
    # Confirm noisy output landed on stderr, never stdout.
    assert "NOISY PYTHON PRINT" in err and "NOISY RAW FD1 OUTPUT" in err
    assert "NOISY" not in out

    # Also verify direct CLI launch of host/mcp_server.py without --port (zero-arg MCP client config).
    cli_proc = subprocess.Popen(
        [sys.executable, "-B", str(ROOT / "host" / "mcp_server.py")],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    cli_reqs = [
        {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}},
        {"jsonrpc": "2.0", "id": 2, "method": "tools/list"},
        {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "board_status", "arguments": {}}},
    ]
    cli_out, cli_err = cli_proc.communicate("\n".join(json.dumps(r) for r in cli_reqs) + "\n", timeout=10)
    assert cli_proc.returncode == 0, cli_err
    cli_lines = [json.loads(ln) for ln in cli_out.splitlines() if ln.strip()]
    assert [m["id"] for m in cli_lines] == [1, 2, 3]
    assert cli_lines[2]["result"]["structuredContent"]["read_only"] is True


def test_first_call_after_opening() -> None:
    """A CP2102 repeats the end of the previous session until the board answers, which damages that first answer."""
    board, port = os.openpty()
    tty.setraw(port)
    old = b'{"id":1,"ok":true,"tsens_raw":99}\n{"id":1,"ok":tr'

    def play_board():
        os.write(board, old * 3)
        for damage in (old, b"", b""):
            request = json.loads(os.read(board, 4096))
            os.write(board, damage + json.dumps({"id": request["id"], "ok": True, "chip": "esp32", "tsens_raw": 62}).encode() + b"\n")

    threading.Thread(target=play_board, daemon=True).start()
    transport = mcp_server.PosixSerialTransport(os.ttyname(port), timeout_s=5)
    try:
        reply = mcp_server.EspMcpServer(transport).handle(
            {"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {"name": "esp_temp"}}
        )
        assert reply["result"]["structuredContent"]["tsens_raw"] == 62, reply
        assert transport.chip == "esp32"
    finally:
        transport.close()
        os.close(port)
        os.close(board)


def test_rpc_check_direct_compatibility_and_crc_fail_closed() -> None:
    """Keep bench/rpc_check.py direct tools/call compatibility and fail-closed EBM1 CRC-32C."""
    with tempfile.TemporaryDirectory() as tmp:
        srv = mcp_server.EspMcpServer(
            MockHardwareTransport(chip="esp32c3"),
            capture_store=mcp_captures.CaptureStore(root=Path(tmp) / "caps"),
        )

        # Direct tools/call for all 7 rpc_check.py tool names.
        for name, args in (
            ("esp_whoami", {}),
            ("esp_temp", {}),
            ("esp_gpio", {"pin": 5, "mode": "out", "val": 1}),
            ("esp_pwm", {"pin": 6, "freq_hz": 10000, "duty_pct": 50}),
            ("esp_adc", {"ch": 0, "n": 64, "pull": "down"}),
            ("esp_i2c_scan", {"sda": 6, "scl": 7, "hz": 400000}),
            ("esp_scope", {"ch": 0, "rate_hz": 48000, "n": 4096, "stim": 1}),
        ):
            r = srv.handle({"jsonrpc": "2.0", "id": 60, "method": "tools/call", "params": {"name": name, "arguments": args}})
            assert r["result"]["isError"] is False, (name, r)
            sc = r["result"]["structuredContent"]
            assert sc["ok"] is True and isinstance(sc["rtt_ms"], float)
            if name == "esp_scope":
                # Verify bench/rpc_check.py 4096-sample compat: samples + timer_hz/timer_div + actual_rate_hz <= 24 KiB.
                assert sc["valid"] == 4096 and sc["ebm1_verified"] is True and sc["ebm1_frames"] == 8
                assert sc["ebm1_bytes"] == 8469 and sc["actual_rate_hz"] == 48076.923
                assert len(sc["samples"]) == 4096 and "ebm1_b64" not in sc
                assert len(r["result"]["content"][0]["text"].encode("utf-8")) <= mcp_captures.DEFAULT_OUTPUT_LIMIT_BYTES

        # Protected pin refusal.
        r_prot = srv.handle({
            "jsonrpc": "2.0", "id": 61, "method": "tools/call",
            "params": {"name": "esp_gpio", "arguments": {"pin": 18, "mode": "out", "val": 1}},
        })
        assert r_prot["result"]["isError"] is True
        assert r_prot["result"]["structuredContent"]["err"] == "protected_pin"

        # PWM freq_hz=50 reaches firmware bad_range as rpc_check.py expects.
        r_pwm = srv.handle({
            "jsonrpc": "2.0", "id": 62, "method": "tools/call",
            "params": {"name": "esp_pwm", "arguments": {"pin": 6, "freq_hz": 50, "duty_pct": 50}},
        })
        assert r_pwm["result"]["isError"] is True
        assert r_pwm["result"]["structuredContent"]["err"] == "bad_range"

        # 1-bit EBM1 CRC-32C corruption: handle() returns structured hardware_error (no raw traceback),
        # while verify_ebm1_bytes() still raises ValueError for direct callers (e.g. test_web_slip_ebm1.mjs).
        bad_srv = mcp_server.EspMcpServer(
            MockHardwareTransport(chip="esp32c3", corrupt_ebm1=True),
            capture_store=mcp_captures.CaptureStore(root=Path(tmp) / "caps_bad"),
        )
        r_bad = bad_srv.handle({
            "jsonrpc": "2.0", "id": 63, "method": "tools/call",
            "params": {"name": "esp_scope", "arguments": {"ch": 0, "n": 64}},
        })
        assert r_bad["result"]["isError"] is True
        sc_bad = r_bad["result"]["structuredContent"]
        assert sc_bad["code"] == "hardware_error" and sc_bad["ebm1_verified"] is False
        assert "CRC-32C" in sc_bad["message"]

        bad_raw = _make_ebm1([100 + i for i in range(64)], corrupt_bit=True)
        raised = False
        try:
            mcp_server.verify_ebm1_bytes(bad_raw)
        except ValueError as exc:
            assert "CRC-32C" in str(exc)
            raised = True
        assert raised


def main() -> None:
    os.chdir(ROOT)  # as an agent in a checkout: elsewhere, the commands in the answers are longer
    test_initialize_and_static_tools_list()
    test_find_discovery_and_guides()
    test_find_reusable_parts_for_real_questions()
    test_a_card_only_names_what_the_chip_has()
    test_several_drivers_in_one_program()
    test_commands_from_any_folder()
    test_build_of_your_own_project()
    test_run_strict_validation_and_self_healing_errors()
    test_capture_store_vcd_lru_and_spill()
    test_firmware_catalog_build_and_flash_safety_gates()
    test_flock_and_tiocexcl_contention_and_board_status()
    test_board_status_on_macos_and_windows()
    test_port_stays_locked_for_a_whole_firmware_call()
    test_stdio_subprocess_stdout_purity()
    test_first_call_after_opening()
    test_rpc_check_direct_compatibility_and_crc_fail_closed()
    print("test_mcp_server: ALL PASS (gated 3-tool MCP + find/run + part catalog + capture LRU/VCD/spill + flock/TIOCEXCL + stdout purity + safety_gate)")


if __name__ == "__main__":
    main()
