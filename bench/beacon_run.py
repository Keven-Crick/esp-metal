#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Record ESP32-C5 receive power against time on a list of channels, next to a Wi-Fi card's own beacon log.

  beacon_run.py BOARD.json IMAGE.bin --out DIR --sweeps N --wifi IFACE
  beacon_run.py BOARD.json IMAGE.bin --out DIR --sweeps N --channels 2511:0 2601:0     other sources, no Wi-Fi scan

The image runs from RAM, so flash is never written. Before and after every sweep the host's Wi-Fi card does
a passive scan (it listens, it sends nothing) and reports each access point's channel and beacon clock.
Network names are not kept, and other people's access points are stored only as a short hash with a salt
that is not kept.
"""
import argparse
import hashlib
import json
import os
import re
import secrets
import struct
import subprocess
import sys
import time
from pathlib import Path

import serial

from board import Board, Refused, say, sha256, utc

# (MHz, band path). Occupied channels come from the host card's scan; the rest are controls with no Wi-Fi.
CHANNELS = [(2200, 0), (2412, 0), (2437, 0), (2462, 0), (4950, 1), (5180, 1), (5220, 1), (5745, 1),
            (5900, 1), (6135, 1), (6300, 1)]
SCAN = ["2412", "2437", "2462", "5180", "5220", "5745", "6135"]
SALT = secrets.token_bytes(16)


def boottime():
    return time.clock_gettime(time.CLOCK_BOOTTIME)


def raw_minus_boottime():
    """The host corrects its clock by running it a little fast or slow. Its raw oscillator is not touched."""
    best = None
    for _ in range(20):
        a, raw, b = boottime(), time.clock_gettime(time.CLOCK_MONOTONIC_RAW), boottime()
        if best is None or b - a < best[0]:
            best = (b - a, raw - (a + b) / 2)
    return best[1]


def host_clock():
    """What chrony knows about the raw oscillator, if the host uses it: its error in ppm and how sure that is."""
    try:
        text = subprocess.run(["chronyc", "-n", "tracking"], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired):
        return {}
    return {k.strip(): v.strip() for k, v in (line.split(":", 1) for line in text.splitlines() if ":" in line)
            if k.strip() in ("Frequency", "Skew", "System time", "Leap status")}


def passive_scan(iface):
    """One listen-only scan. For each access point: channel, beacon interval, and its clock at a known host time."""
    run = subprocess.run(["sudo", "-n", "iw", "dev", iface, "scan", "freq", *SCAN, "flush", "passive"],
                         capture_output=True, text=True, timeout=60)
    if run.returncode:
        return {"error": run.stderr.strip()[-200:]}
    found = []
    for block in re.split(r"^(?=BSS )", run.stdout, flags=re.M):
        mac = re.match(r"BSS ([0-9a-f:]{17})", block)
        if not mac:
            continue
        grab = lambda pattern: (re.search(pattern, block) or [None, None])[1]
        seen, tsf = grab(r"last seen: ([\d.]+)s \[boottime\]"), grab(r"TSF: (\d+) usec")
        if seen and tsf:
            found.append({"ap": hashlib.sha256(SALT + mac.group(1).encode()).hexdigest()[:10],
                          "mhz": float(grab(r"freq: ([\d.]+)")), "interval_tu": int(grab(r"beacon interval: (\d+)")),
                          "signal_dbm": float(grab(r"signal: (-?[\d.]+)")), "tsf_us": int(tsf), "at_boottime_s": float(seen)})
    return {"access_points": found}


class Link:
    """Text lines and CRC-checked data packets from the running image."""

    def __init__(self, port):
        self.port, self.buf = port, bytearray()

    def _fill(self, need, timeout=5):
        end = time.monotonic() + timeout
        while len(self.buf) < need:
            self.buf += self.port.read(max(1, min(65536, self.port.in_waiting or 1)))
            if time.monotonic() > end:
                raise RuntimeError(f"timed out; last bytes {bytes(self.buf[-80:])!r}")

    def line(self, timeout=5):
        end = time.monotonic() + timeout
        while b"\n" not in self.buf:
            self._fill(len(self.buf) + 1, max(0.05, end - time.monotonic()))
        text, _, rest = bytes(self.buf).partition(b"\n")
        self.buf = bytearray(rest)
        return text.decode("latin1").strip()

    def until(self, prefix, timeout=8):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            text = self.line(timeout)
            if text.startswith(prefix):
                return text
        raise RuntimeError(f"no {prefix!r}")

    def send(self, data):
        self.port.write(data)
        self.port.flush()

    def packets(self, count):
        data = bytearray()
        for seq in range(count + 1):
            self._fill(28)
            head = bytes(self.buf[:28])
            size, crc = struct.unpack_from("<II", head, 20)
            if head[:4] != b"EBM1" or struct.unpack_from("<I", head, 8)[0] != seq:
                raise RuntimeError(f"bad packet {seq}: {head!r}")
            self._fill(28 + size)
            body = bytes(self.buf[28:28 + size])
            del self.buf[:28 + size]
            if crc32c(head[:24] + body) != crc:
                raise RuntimeError(f"packet {seq} failed its checksum")
            if seq < count:
                data += body
            self.send(b"\x06")
        return bytes(data)


TABLE = []
for n in range(256):
    for _ in range(8):
        n = (n >> 1) ^ (0x82F63B78 if n & 1 else 0)
    TABLE.append(n)


def crc32c(data):
    c = 0xFFFFFFFF
    for byte in data:
        c = (c >> 8) ^ TABLE[(c ^ byte) & 0xFF]
    return c ^ 0xFFFFFFFF


def ping(link, count=8):
    """Pair the chip's cycle counter with host time. The quickest reply bounds the error to half its round trip."""
    best = None
    for _ in range(count):
        sent = boottime()
        link.send(b"P")
        cycles = int(link.until("PONG=").split("=")[1], 16)
        trip = boottime() - sent
        if best is None or trip < best["trip_s"]:
            best = {"cycles": cycles, "boottime_s": sent + trip / 2, "trip_s": trip}
    return {**best, "raw_minus_boottime_s": raw_minus_boottime()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board")
    ap.add_argument("image")
    ap.add_argument("--out", required=True)
    ap.add_argument("--sweeps", type=int, default=3)
    ap.add_argument("--gap-s", type=int, default=20)
    ap.add_argument("--wifi", help="interface for the listen-only scans")
    ap.add_argument("--channels", nargs="+", metavar="MHZ:BAND", help="instead of the Wi-Fi list; band 0 is the 2.4 GHz path, 1 the 5 GHz path")
    args = ap.parse_args()
    channels = [tuple(map(int, c.split(":"))) for c in args.channels or []] or CHANNELS
    scan = (lambda: passive_scan(args.wifi)) if args.wifi else dict
    os.umask(0o077)
    out = Path(args.out)
    board = Board(args.board, out)
    meta = {"started": utc(), "board": board.name, "image_sha256": sha256(args.image),
            "flash_written": False, "channels": channels, "utc_minus_boottime_s": time.time() - boottime(),
            "host_clock": [host_clock()], "sweeps": []}
    try:
        with board.locked():
            board.esptool("load", "load_ram", args.image, stub=False, timeout=90)
            board.wait_idle()
            with serial.Serial(None, 115200, timeout=0.02, write_timeout=2, exclusive=True) as port:
                port.port = board.port
                port.open()
                port.rts = False
                port.dtr = False
                link = Link(port)
                time.sleep(0.3)
                link.send(b"G")
                meta["hello"] = [link.until("WHO1 "), link.until("tsens"), link.until("rf_init")]
                if not meta["hello"][2].endswith("=00000001"):
                    raise RuntimeError("receiver did not start: " + meta["hello"][2])
                for n in range(args.sweeps):
                    sweep = {"scan_before": scan(), "records": []}
                    for mhz, band in channels:
                        link.send(f"F{mhz:04d}{band}".encode())
                        tuned = link.until("TUNED")
                        before = ping(link)
                        link.send(b"R")
                        rec = link.until("REC ", timeout=10)
                        chunks = int(link.until("EBM1_STREAM ").split()[1])
                        data = link.packets(chunks)
                        name = f"s{n}_{mhz}.u16"
                        (out / name).write_bytes(data)
                        sweep["records"].append({"mhz": mhz, "file": name, "tuned": tuned, "rec": rec,
                                                 "clock_before": before, "clock_after": ping(link)})
                    sweep["scan_after"] = scan()
                    meta["sweeps"].append(sweep)
                    say("sweep", n, "access points heard by the host card",
                        len(sweep["scan_after"].get("access_points", [])), sweep["scan_after"].get("error", ""))
                    for _ in range(args.gap_s // 5 if n + 1 < args.sweeps else 0):
                        time.sleep(5)
                        ping(link, 1)  # the image stops by itself after 15 s without a command
                link.send(b"Q")
                meta["tx_touched"] = link.until("tx_touched=")
                link.until("DONE=")
            board.restart()
        meta["ok"] = meta["tx_touched"].endswith("=00000000")
    except (Refused, RuntimeError, serial.SerialException) as err:
        meta.update(ok=False, error=str(err))
        say("STOPPED", err)
    finally:
        meta["host_clock"].append(host_clock())
        meta["finished"] = utc()
        (out / "beacon_run.json").write_text(json.dumps(meta, indent=1) + "\n")
    say("finished", "ok" if meta["ok"] else "NOT ok", meta.get("tx_touched", ""))
    return 0 if meta["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
