#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Run an mcp_rpc image on a board and talk to it through host/mcp_server.py, as an agent would.

  rpc_check.py BOARD.json IMAGE.bin --server host/mcp_server.py --out DIR --name NAME                      from RAM
  rpc_check.py BOARD.json IMAGE.bin --server ... --out DIR --name NAME --flash 0x0 --boots 2       from flash

Calls each of the seven tools and checks what it answers, also for pins and values that the firmware has to refuse. The
scope's data carries a CRC-32C, which the server checks. The pins in PINS are driven, so nothing may be connected to them.
First each of them has to follow the chip's weak pull-up and pull-down. If one does not, the tool stops and drives nothing.
The ADC reads its input with the chip's own pull resistors. They also make the scope's test signal: pulses of 25 samples and
a single one of 75. On ESP32-S3 and C3 the CPU's clock times them. So if every pulse has the right length, the ADC runs at
the rate that the scope reports, and no sample is missing or doubled. Flash is checked or restored as in run_image.py.
"""
import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

from board import KEEP, Board, Refused, say, sha256, utc

# Pin to set and read, pin for PWM, pins that must be refused, ADC channel, pins for the I2C scan
PINS = {"esp32s3": (5, 6, (19, 20, 30), 0, (5, 6)), "esp32c3": (10, 10, (18, 19, 12), 4, (6, 7)), "esp32": (26, 27, (6, 1, 3, 11, 34), 5, (21, 22))}
LOW, HIGH = range(0, 100), range(3500, 4096)  # ADC readings of an open pin, pulled down and up
TIMED = 20  # short calls at the end, for the round trip time
CPU_HZ = {"esp32s3": 240e6, "esp32c3": 160e6, "esp32": 160e6}


def calls(chip):
    """Tool, arguments, and what has to be in the answer: exact values or a range. The answer must be ok unless it says otherwise."""
    pin, pwm, refused, ch, (sda, scl) = PINS[chip]
    protected, scope = {"ok": False, "err": "protected_pin"}, {"ch": ch, "rate_hz": 50000, "n": 256}
    long = {"valid": 4096, "ebm1_frames": 8, "ebm1_bytes": 8469, "min": LOW, "max": HIGH, "odd_pulses": [[2000, 75]], "late": range(-2, 3)}
    return [
        ("esp_whoami", {}, {}),
        ("esp_temp", {}, {"thermal_ok": True}),
        *(("esp_gpio", {"pin": p, "mode": mode}, {"readback": level}) for p in dict.fromkeys((pin, pwm)) for mode, level in (("pullup", 1), ("pulldown", 0))),
        ("esp_gpio", {"pin": pin, "mode": "out", "val": 1}, {"readback": 1}),
        ("esp_gpio", {"pin": pin, "mode": "out", "val": 0}, {"readback": 0}),
        ("esp_gpio", {"pin": pin, "mode": "in"}, {}),
        *(("esp_gpio", {"pin": p, "mode": "out", "val": 1}, protected) for p in refused),
        ("esp_pwm", {"pin": pwm, "freq_hz": 10000, "duty_pct": 50}, {"edges_2ms": range(19, 22)}),
        ("esp_pwm", {"pin": pwm, "freq_hz": 0, "duty_pct": 0}, {"edges_2ms": 0}),
        ("esp_pwm", {"pin": refused[0], "freq_hz": 10000, "duty_pct": 50}, protected),
        ("esp_pwm", {"pin": pwm, "freq_hz": 50, "duty_pct": 50}, {"ok": False, "err": "bad_range"}),
        ("esp_adc", {"ch": ch, "n": 64, "pull": "down"}, {"max": LOW}),
        ("esp_adc", {"ch": ch, "n": 64, "pull": "up"}, {"min": HIGH}),
        ("esp_i2c_scan", {"sda": sda, "scl": scl, "hz": 400000}, {"nack_cnt": 112, "timeout_cnt": 0}),
        ("esp_scope", {**scope, "stim": 1}, {"valid": 256, "ebm1_verified": True, "min": LOW, "max": HIGH}),
        ("esp_scope", {**scope, "stim": 0}, {"valid": 256, "ebm1_verified": True}),
        *(("esp_scope", {"ch": ch, "rate_hz": rate, "n": 4096, "stim": 1}, long) for rate in (10000, 48000, 50000, 83333)),
        ("esp_scope", {"ch": ch, "rate_hz": 50000, "n": 4096, "stim": 0}, {"valid": 4096, "ebm1_frames": 8, "late": range(-2, 3)}),
    ] + [("esp_temp", {}, {}), ("esp_whoami", {}, {})] * (TIMED // 2)


def measure(reply, cpu_hz):
    """Add what the samples of a scope capture show: pulses that are not 25 samples long, as [first sample, length], and how many
    sample periods later it ended than its rate says."""
    edges = [i for i, (a, b) in enumerate(zip(reply["samples"], reply["samples"][1:]), 1) if (a < 2048) != (b < 2048)]
    reply["odd_pulses"] = [[a, b - a] for a, b in zip(edges, edges[1:]) if b - a != 25]
    reply["late"] = round(reply["cyc"] / cpu_hz * reply["timer_hz"] / reply["timer_div"] - reply["n"], 2)


def wrong(reply, want):
    """The parts of a tool's answer that are not as they should be."""
    def right(value, w):
        return isinstance(value, (int, float)) and w.start <= value < w.stop if isinstance(w, range) else value == w
    return {k: reply.get(k) for k, w in {"ok": True, **want}.items() if not right(reply.get(k), w)}


def session(board, server, path):
    """One server process, all calls over its standard input. Returns what failed, and the last round trips in ms, as seen here
    and by the server."""
    proc = subprocess.Popen([board.python, "-B", str(server), "--port", board.port, "--timeout", "4"], stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    failed, here, inside, scopes, plan = [], [], [], [], calls(board.chip)
    try:
        with open(path, "w") as log:
            def ask(n, method, params):
                start = time.monotonic()
                proc.stdin.write(json.dumps({"jsonrpc": "2.0", "id": n, "method": method, "params": params}) + "\n")
                proc.stdin.flush()
                line = proc.stdout.readline()
                log.write(line)
                return json.loads(line or "{}"), (time.monotonic() - start) * 1000
            ask(0, "initialize", {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "bench", "version": "1"}})
            for n, (name, args, want) in enumerate(plan, 1):
                got, ms = ask(n, "tools/call", {"name": name, "arguments": args})
                try:
                    reply = json.loads(got["result"]["content"][0]["text"])
                except (KeyError, IndexError, ValueError):
                    reply = {}
                if name == "esp_scope" and reply.get("samples") and reply.get("timer_div"):
                    measure(reply, CPU_HZ[board.chip])
                    scopes.append({k: v for k, v in reply.items() if k not in ("samples", "ebm1_b64")})
                bad = wrong(reply, want)
                if bad or got.get("id") != n:
                    failed.append({"call": n, "tool": name, "arguments": args, "wrong": bad, "answer": str(got)[:300]})
                    if args.get("mode") in ("pullup", "pulldown"):
                        break  # something is connected to this pin, so nothing gets driven
                if n > len(plan) - TIMED:
                    here.append(round(ms, 3))
                    inside.append(reply.get("rtt_ms"))
    finally:
        proc.stdin.close()
        try:
            proc.wait(5)
        except subprocess.TimeoutExpired:
            proc.kill()
    return {"at": utc(), "calls": n, "failed": failed, "client_ms": here, "usb_ms": inside, "scopes": scopes, "sha256": sha256(path)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board")
    ap.add_argument("image")
    ap.add_argument("--server", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--name", required=True)
    ap.add_argument("--flash", metavar="OFFSET")
    ap.add_argument("--boots", type=int, default=2)
    args = ap.parse_args()
    os.umask(0o077)
    out = Path(args.out)
    board = Board(args.board, out)
    result = {"board": board.name, "mac": board.mac, "image": Path(args.image).name, "image_sha256": sha256(args.image), "server_sha256": sha256(args.server),
              "ran_from": "flash" if args.flash else "RAM", "started": utc(), "runs": []}
    try:
        with board.locked():
            try:
                if args.flash:
                    board.esptool(f"{args.name}.write", "write_flash", *KEEP, args.flash, args.image)
                    for n in range(1, args.boots + 1):
                        result["core_voltage"] = board.power_up_voltage()
                        board.esptool(f"{args.name}.boot{n}", "read_mac", after="hard_reset", timeout=60)
                        time.sleep(1)
                        result["runs"].append(session(board, args.server, out / f"{args.name}.boot{n}.jsonl"))
                else:
                    result["core_voltage"] = board.power_up_voltage()
                    board.esptool(f"{args.name}.load", "load_ram", args.image, stub=False, timeout=120)
                    time.sleep(1)
                    result["runs"].append(session(board, args.server, out / f"{args.name}.ram.jsonl"))
                    board.check()
                    result["flash_after"] = "unchanged, by the chip's own checksum of the whole flash"
            finally:
                if args.flash:
                    result["restore"] = board.restore()
                else:
                    board.restart()
        result["ok"] = bool(result["runs"]) and not any(r["failed"] for r in result["runs"]) and result.get("restore", {}).get("restored", True)
    except (Refused, RuntimeError, OSError) as err:
        result.update(ok=False, error=str(err))
    result["finished"] = utc()
    (out / f"{args.name}.json").write_text(json.dumps(result, indent=2) + "\n")
    say(result)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
