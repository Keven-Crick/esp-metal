#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Record many short pieces of I/Q from an ESP32-C5, to find out which harmonics its mixer has and what they bring in.

  c5_scout.py BOARD.json IMAGE.bin --out DIR [--only comb2 comb5 tv lte] [--dry-run]

IMAGE is ebm_c5_c5_iq_probe_ram.bin. It runs from RAM. Nothing is transmitted, and flash is not written.

  comb2, comb5  Beside a multiple of the board's own 48 MHz crystal, on the 2.4 and the 5 GHz path. Tuned to M * 48 MHz + offset, a response
                through the harmonic h moves the crystal's line number h * M to -h * offset. So every harmonic has a place of its own, and only
                shows up if h * M is a whole number. No antenna is needed. This is the board's own signal, so it says nothing about reception.
  tv            Where the pilot tones of US digital TV (channels 14 to 36) would come in through 1/4, 1/5, 1/6 and 2/9.
  lte           10 s each on cell channels, some directly and some through 1/3.

Every piece is DIR/NAME.ebm1, with everything the board said in DIR/scout.json. It stops at once if the board reports a transmit setting.
"""
import argparse
import json
import os
import sys
import time
from fractions import Fraction
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import c5_iq_harness as h  # noqa: E402

CPU_HZ = 240_000_000
LOCKS = ((2096, 2826), (4730, 6364))  # MHz, where the PLL locked in every run so far, for each path
OFFSET_KHZ = 47  # no fraction of it falls on another one, or on a spur of the PLL


def slow(name, mhz, khz, band, seconds, **more):
    """16 bits each, 125,000 per second, each the mean of 256 values of the ADC."""
    return {"name": name, "mhz": mhz, "khz": khz, "band": band, "rate": 125000, "command": f"S08008{round(seconds * 125000 / 256):07d}0", **more}


def fast(name, mhz, khz, band, seconds, **more):
    """4 bits each, 480,000 per second: 32 samples for each LTE symbol."""
    return {"name": name, "mhz": mhz, "khz": khz, "band": band, "rate": 480000, "command": f"X050500{round(seconds * 480000 / 1024):07d}", **more}


def split(hz):
    """A frequency as whole MHz and the kHz that remain, as the tuning command wants it."""
    khz = round(hz / 1000)
    mhz = (khz + 500) // 1000
    return mhz, khz - 1000 * mhz


def plan(only):
    out = []
    if "comb2" in only:
        out += [slow(f"comb2_{m}", 48 * m, OFFSET_KHZ, 0, 8, line=m) for m in range(44, 59)]
        out += [slow(f"comb2_{m}_low", 48 * m, -31, 0, 8, line=m) for m in (45, 46, 48, 50, 52, 54, 56, 57)]
    if "comb5" in only:
        out += [slow(f"comb5_{m}", 48 * m, OFFSET_KHZ, 1, 5, line=m) for m in range(99, 133)]
    if "tv" in only:
        for ratio in (Fraction(1, 4), Fraction(1, 5), Fraction(1, 6), Fraction(2, 9)):
            for channel in range(14, 37):
                pilot = (470 + 6 * (channel - 14)) * 1e6 + 309441
                mhz, khz = split((pilot - 15000) / ratio)
                if LOCKS[0][0] <= mhz <= LOCKS[0][1]:
                    out.append(slow(f"tv{channel}_{ratio.numerator}of{ratio.denominator}", mhz, khz, 0, 4, pilot=pilot, ratio=str(ratio)))
    if "lte" in only:
        out += [fast(f"lte_{mhz}{'_5' if khz else ''}", mhz, khz, 0, 10, ratio="1") for mhz, khz in ((2120, 0), (2135, 0), (2148, 0), (2172, 500), (2355, 0), (2200, 0))]
        out += [fast(f"lte_{rf / 1000:g}_1of3", *split(3000.0 * rf), 0, 10, ratio="1/3") for rf in (731500, 739000, 751000, 763000)]
    return out


def transmits(line):
    kv = h.parse_kv(line)
    return int(kv.get("tx", "0")) != 0


def record(link, port, folder, item, say):
    for attempt in range(3):
        link.send(h.format_tune_cmd(item["mhz"], item["khz"], item["band"]))
        item["tuned"], _ = link.until("TUNED ", timeout=10.0)
        if transmits(item["tuned"]):
            raise RuntimeError("the board reports a transmit setting: " + item["tuned"])
        if " lock=1 " in item["tuned"]:
            break
    else:
        say(item["name"], "does not lock")
        return
    time.sleep(0.3)
    item["started"] = time.time()
    link.send(item["command"].encode())
    if item["command"][0] == "X":
        item["scale"], _ = link.until("IQ4 ", timeout=10.0)
    link.until("EBM1_BEGIN ", timeout=10.0)
    chunk, link.buf = bytes(link.buf), bytearray()
    tail, last = b"", time.monotonic()
    with open(folder / (item["name"] + ".ebm1"), "wb") as raw:
        while not (b"STREAM t0=" in tail and tail.endswith(b"\n")):
            if chunk:
                last = time.monotonic()
                raw.write(chunk)
                tail = (tail + chunk)[-2000:]
            elif time.monotonic() - last > 5:
                raise RuntimeError("nothing has arrived for 5 s")
            chunk = port.read(max(1, min(65536, port.in_waiting)))
    item["stream"] = tail[tail.rindex(b"STREAM t0="):].decode("latin1").strip()
    if transmits(item["stream"]):
        raise RuntimeError("the board reports a transmit setting: " + item["stream"])
    kv = h.parse_kv(item["stream"])
    say(item["name"], h.parse_kv(item["tuned"])["sdm"], f"lost {kv['dropped']} late {kv['late']} clipped {kv['clipped']} {int(kv['temp_c_x100']) / 100:.0f} C")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board", nargs="?")
    ap.add_argument("image", nargs="?")
    ap.add_argument("--out")
    ap.add_argument("--only", nargs="+", default=["comb2", "comb5", "tv", "lte"], choices=["comb2", "comb5", "tv", "lte"])
    ap.add_argument("--dry-run", action="store_true", help="only list the pieces")
    args = ap.parse_args()
    items = plan(args.only)
    if args.dry_run:
        for item in items:
            print(item["name"], h.format_tune_cmd(item["mhz"], item["khz"], item["band"]).decode(), item["command"])
        print(len(items), "pieces, about", round(sum(int(i["command"][-8:-1] if i["command"][0] == "S" else i["command"][-7:]) * (256 / 125000 if i["command"][0] == "S" else 1024 / 480000) + 0.8 for i in items) / 60, 1), "minutes")
        return 0
    if not (args.board and args.image and args.out):
        ap.error("provide BOARD.json IMAGE.bin --out DIR")
    import serial
    from board import Board, Refused, say, sha256, utc
    os.umask(0o077)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    board = Board(args.board, out)
    report = {"started": utc(), "board": board.name, "image_sha256": sha256(args.image), "flash_written": False, "ok": False, "pieces": items}
    try:
        with board.locked():
            try:
                board.esptool("load", "load_ram", args.image, stub=False, timeout=90)
                board.wait_idle()
                with serial.Serial(None, 115200, timeout=0.05, write_timeout=2, exclusive=True) as port:
                    port.port = board.port
                    port.open()
                    port.rts = False
                    port.dtr = False
                    link = h.ProbeLink(port)
                    time.sleep(0.3)
                    link.send(b"G")
                    _, report["boot"] = link.until("modem_clk1_init=", timeout=10.0)
                    if "rf_init=00000001" not in report["boot"]:
                        raise RuntimeError("rf_init failed: " + repr(report["boot"]))
                    for item in items:
                        record(link, port, out, item, say)
                    link.send(b"Q")
                    _, report["end"] = link.until("DONE=", timeout=10.0)
                    report["ok"] = "tx_touched=00000000" in report["end"]
            finally:
                board.restart()
    except (Refused, RuntimeError, OSError) as err:
        report["error"] = str(err)[-400:]
        say("STOPPED", report["error"])
    finally:
        report["finished"] = utc()
        (out / "scout.json").write_text(json.dumps(report, indent=1) + "\n")
    print("C5_SCOUT_" + ("PASS" if report["ok"] else "FAIL"), sum("stream" in i for i in items), "of", len(items), "pieces")
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
