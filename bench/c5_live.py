#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Does the live receiver of the ESP32-C5 work on a real board? Takes about two minutes.

  c5_live.py BOARD.json IMAGE.bin --out DIR
  c5_live.py --simulated PROGRAM --out DIR     the same with a simulated board: PROGRAM is the built baremetal/tests/test_live_sdr.c

IMAGE is ebm_c5_live_sdr_ram.bin. It runs from RAM. Nothing is transmitted, and flash is not written.

1. Every format for some seconds: did all frames arrive, and was every look at the converter on time?
2. sdr_bridge.py check beside harmonics of the board's own 48 MHz crystal: are they found, and named as what they are?
3. The same lines through rtl_tcp: a program tunes in both bands, and each line has to be where it belongs.

The lines are the board's own, so this shows that the receiver works, not that it hears anything outside. DIR/NAME.ebm has four seconds of each
format, and DIR/live.json what the board said. Keep the recordings to yourself: cells and access points near you can be in them, and those tell where
you are.
"""
import argparse
import json
import math
import os
import pty
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tty
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1] / "host")]
import sdr_bridge  # noqa: E402

CRYSTAL = sdr_bridge.CRYSTAL
FORMATS = ((2437000000, 250000), (2783970000, 250000), (2783970000, 200000), (2783970000, 480000), (2783970000, 400000), (2120000000, 1920000),
           (5279970000, 250000))
TUNINGS = ((58, -70000, 250000), (58, 45000, 250000), (58, 90000, 400000), (45, -33000, 200000), (110, -40000, 250000), (110, 61000, 250000))
SHIFT = 3000000000  # for 5 GHz, because the commands of rtl_tcp end at 4.29 GHz
FRAME = 2016


def strongest(data, rate):
    """The place of the strongest line in these unsigned bytes, in Hz."""
    x = [complex(i - 127.5, q - 127.5) for i, q in zip(data[::2], data[1::2])]
    n = 1 << (len(x).bit_length() - 1)
    power = [abs(v) for v in sdr_bridge.fft([v * math.sin(math.pi * k / n) ** 2 for k, v in enumerate(x[:n])])]
    k = max(range(n), key=power.__getitem__)
    return (k - n if k >= n // 2 else k) * rate / n


def tuned(source, hz, rate):
    return source.said.startswith("TUNED") and source.tuned["rf_mhz"] == f"{hz / 1e6:.6f}" and source.tuned["rate"] == str(rate)


def formats(source, out, seconds, say, wrong):
    result = []
    for hz, rate in FORMATS:
        source.said = ""
        source.command(2, rate)
        source.tune(hz)
        source.wait(lambda: tuned(source, hz, rate))
        time.sleep(0.2)
        frames, missing, damaged, begin = source.frames, source.missing, source.scanner.damaged, time.monotonic()
        with open(out / f"{hz // 1000}_{rate}.ebm", "xb") as f:
            source.record = f
            time.sleep(min(4.0, seconds))
            source.record = None
            time.sleep(max(0.3, seconds - 4.0))  # by then the last frame is written
        took = time.monotonic() - begin
        frames, missing, damaged = source.frames - frames, source.missing - missing, source.scanner.damaged - damaged
        say(f"{hz / 1e6:.3f} MHz, {rate} per second: {frames * FRAME / took / 1000:.0f} KB/s, {missing} frames missing, {damaged} damaged")
        result.append({"hz": hz, "rate": rate, "seconds": round(took, 2), "frames": frames, "missing": missing, "damaged": damaged})
        if missing or damaged:
            wrong.append(f"{rate} per second: frames missing or damaged")
    return result


def checks(source, say, wrong):
    result = []
    for m in sorted({m for m, _, _ in TUNINGS}):
        with tempfile.TemporaryDirectory() as folder:
            found = sdr_bridge.check(source, m * CRYSTAL - 30000, 37000, 2, folder)
        for f, level, what in found:
            say(f"  {f / 1e6:14.6f} MHz {level:7.1f} dB  {what}")
        result.append({"near_hz": m * CRYSTAL, "found": found})
        if not any(abs(f - m * CRYSTAL) < 300 and what.startswith("the chip's own crystal") for f, _, what in found):
            wrong.append(f"the check did not find {m} x 48 MHz")
    return result


def through_rtl_tcp(source, address, say, wrong):
    result = []
    with socket.create_connection(address, timeout=20) as program, program.makefile("rb") as f:
        if f.read(12)[:4] != b"RTL0":
            raise RuntimeError("no rtl_tcp header")
        for m, off, rate in TUNINGS:
            hz = m * CRYSTAL + off
            source.shift, source.said = (SHIFT if hz >> 32 else 0), ""
            program.sendall(struct.pack(">BIBI", 2, rate, 1, hz - source.shift))
            give_up = time.monotonic() + 10
            while not tuned(source, hz, rate):
                f.read(2048)
                if time.monotonic() > give_up:
                    raise RuntimeError(f"not tuned to {hz} Hz")
            for _ in range(20):  # samples from before can still be on their way, more of them if this PC is busy
                at = strongest(f.read(1 << 17), rate)
                right = abs(at + off) < 300
                if right:
                    break
            say(f"  tuned to {hz / 1e6:.6f} MHz: the line is at {at:+.0f} Hz and belongs at {-off:+d} Hz" + ("" if right else "  WRONG"))
            result.append({"hz": hz, "rate": rate, "line_at": round(at, 1), "belongs_at": -off})
            if not right:
                wrong.append(f"the line at {m} x 48 MHz is in the wrong place")
    return result


def run(port, out, seconds, say):
    """All three parts. Returns what came out and what was wrong with it."""
    lines, wrong = [], []
    started = time.monotonic()

    def log(text):
        lines.append(text)
        say(f"{time.monotonic() - started:7.2f} {text}")

    source = sdr_bridge.Board(port, 250000, FORMATS[0][0], log=log)
    report = {}
    with socket.create_server(("127.0.0.1", 0)) as listener:
        server = threading.Thread(target=sdr_bridge.serve, args=(source, listener, log))
        try:
            source.wait(lambda: source.live and source.frames)
            report["formats"] = formats(source, out, seconds, log, wrong)
            report["check"] = checks(source, log, wrong)
            server.start()
            report["rtl_tcp"] = through_rtl_tcp(source, listener.getsockname(), log, wrong)
            source.command(4, 496)  # ends the last stream, so that the board reports on it too
            time.sleep(0.5)
        except (RuntimeError, ValueError, OSError) as error:
            wrong.append(str(error))
        finally:
            source.close()
            if server.ident:
                server.join()
    said = [text.removeprefix("  board: ") for text in lines if text.startswith("  board: ")]
    streams = [text for text in said if text.startswith("ENDED")]
    if not streams or any(" lost=0 " not in text or " late=0 " not in text for text in streams):
        wrong.append("the board lost frames or was late with a look")
    if any(" tx=0" not in text for text in said if text.startswith(("TUNED", "ENDED"))):
        wrong.append("A SETTING OF THE TRANSMITTER WAS ON")
    return {**report, "board": said, "wrong": wrong}


def simulated(program, out, seconds, say):
    board, line = pty.openpty()
    tty.setraw(line)
    process = subprocess.Popen([program, "--board"], stdin=board, stdout=board)
    try:
        return run(os.ttyname(line), out, seconds, say)
    finally:
        process.kill()
        process.wait()


def real(spec, image, out, seconds, say):
    from board import Board, sha256
    board = Board(spec, out)
    with board.locked():
        try:
            board.esptool("load", "load_ram", image, stub=False, timeout=90)
            board.wait_idle()
            time.sleep(0.3)
            return {"name": board.name, "image_sha256": sha256(image), "flash_written": False, **run(board.port, out, seconds, say)}
        finally:
            board.restart()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("board", nargs="?")
    parser.add_argument("image", nargs="?")
    parser.add_argument("--simulated", metavar="PROGRAM")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--seconds", type=float, default=8, help="for each format")
    args = parser.parse_args()
    if bool(args.simulated) == bool(args.image):
        parser.error("either BOARD.json and IMAGE.bin or --simulated PROGRAM")
    os.umask(0o077)
    args.out.mkdir(parents=True, exist_ok=True)

    def say(text):
        print(text, flush=True)

    started = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    try:
        report = simulated(args.simulated, args.out, args.seconds, say) if args.simulated else real(args.board, args.image, args.out, args.seconds, say)
    except (RuntimeError, OSError) as error:  # also when the board is not the right one, or somebody else is using it
        report = {"wrong": [str(error)[-400:]]}
    (args.out / "live.json").write_text(json.dumps({"started": started, **report}, indent=1) + "\n")
    for text in report["wrong"]:
        say("WRONG: " + text)
    say("C5_LIVE_" + ("FAIL" if report["wrong"] else "PASS"))
    return 1 if report["wrong"] else 0


if __name__ == "__main__":
    sys.exit(main())
