#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Record power-on boots while a person unplugs and replugs boards, in any order and at any time.

  power_watch.py --out DIR --need 2 --minutes 60 BOARD.json,POWER_REPORT.bin,OFFSET ...

Every board runs on its own and may be plugged in later. Its whole flash is first checked against what will be
put back. Then it gets the power report image and two resets as a control, and is READY. From there the tool only
listens. A start counts as power-on, once per absence from USB, when all of this holds:
  - the board was off USB for at least 2 seconds, and by its own uptime the image started after it had left. A shorter
    drop can come from a neighbour on the same hub. A return shorter than that is a plug still going in, so the
    absence goes on
  - on S3, C3 and C5: RTC memory was lost (kept=0) and the reset cause is 01. The control shows that a USB
    reset keeps that memory and gives another cause
The classic ESP32 is reset through its enable pin, which powers the whole chip down. That gives the same cause
and loses the same memory, so there only the USB disconnect shows that the power was gone.
A board that comes back and says nothing for 8 seconds is listed under silent_boots. It never counts, and a run with
one is not ok. On S3, C3 and C5 the tool then reads what the image left in RTC memory, which a USB reset does not wipe:
whether it started, how long it ran, and whether its reports were stuck. The only silent board that is not listed is one
whose image has been running since before it left: its power was never off.
A board that has enough power-on starts gets its resting flash back, compared in full.
"""
import argparse
import contextlib
import json
import os
import re
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import serial

from board import KEEP, Board, Refused, say, sha256, utc

LINE = re.compile(rb"POWER flash=(\d) reset=([0-9a-f]{2}) kept=(\d) boots=(\d+) up_ms=(\d+)\n")
HEAD = 0x10000
MARK, MAGIC, SILENT_S = 0x50001000, 0x5AFEC0DE, 8
KEEP_BYTES = 0xF40  # saved from a silent board: the story comes first, and an image may have left more behind it
STORY = ("magic", "not_boots", "boots", "reset", "up_ms", "sent", "dropped", "usb_state", "usb_frame")


class Watched:
    def __init__(self, arg, out):
        spec, image, offset = arg.split(",")
        self.board, self.image, self.offset = Board(spec, out), Path(image), int(offset, 0)
        if self.offset + self.image.stat().st_size > HEAD:
            raise Refused(f"{self.image.name} does not fit in the first {HEAD} bytes")
        if self.board.silent:
            raise Refused(f"{self.board.name}: use silent_image.py --power, which never replaces its silent image")
        self.by_enable_pin = self.board.chip == "esp32"
        self.dirty, self.control, self.restore, self.error, self.events = False, None, None, None, []
        self.power_ons, self.silent_boots = [], []  # heard over USB, and not heard
        self.left_at = self.back_at = self.counted = None  # the last absence from USB, and the last one that was counted
        self.raw = open(Path(out) / f"{self.board.name}.watch.log", "w")

    def note(self, what, **more):
        event = {"at": utc(), "what": what, **more}
        self.events.append(event)
        self.raw.write(json.dumps(event) + "\n")
        self.raw.flush()
        say(self.board.name, what, more or "")

    def parse(self, match):
        flash, reset, kept, boots, up = match.groups()
        return {"flash": int(flash), "reset": reset.decode(), "kept": int(kept), "boots": int(boots), "up_ms": int(up)}

    def open(self):
        port = serial.Serial(None, 115200, timeout=0.2, exclusive=True)
        port.port = self.board.port
        port.open()
        port.rts = False
        port.dtr = False
        return port

    def session(self, need, stop, end):
        try:
            while not os.path.exists(self.board.port):
                if stop.wait(0.2) or time.monotonic() > end:
                    return self.note("was never plugged in")
            self.board.wait_idle()
            with self.board.locked():
                try:
                    self.board.check()
                    self.note("flash checked")
                    self.run_control()
                    self.note("READY")
                    self.listen(need, stop, end)
                finally:
                    if self.dirty:
                        self.restore = self.board.restore(HEAD)
                        self.note("restore", **self.restore)
        except (Refused, RuntimeError, OSError, subprocess.SubprocessError) as err:
            self.error = str(err)
            self.note("STOPPED", error=self.error[-300:])

    def run_control(self):
        """Two resets with the power on. The second must find the marker words that the first one left."""
        self.dirty = True
        self.board.esptool("write", "write_flash", *KEEP, hex(self.offset), self.image)
        with self.open() as port:
            for _ in range(2):
                port.reset_input_buffer()
                port.rts = True
                time.sleep(0.05)
                port.rts = False
                buf, end = b"", time.monotonic() + 6
                while time.monotonic() < end and not LINE.search(buf):
                    buf += port.read(256)
                found = LINE.search(buf)
                self.control = self.parse(found) if found else None
        self.note("control", report=self.control)
        if not self.control or not self.control["flash"] or not (self.control["kept"] or self.by_enable_pin):
            raise RuntimeError(f"{self.board.name}: control failed: {self.control}")

    def listen(self, need, stop, end):
        here, run, port, buf, asked, barred = True, None, None, b"", False, False
        while len(self.power_ons) < need and time.monotonic() < end and not stop.is_set():
            present = os.path.exists(self.board.port)
            if present != here:
                here, run, asked, barred = present, None, False, False
                self.moved(here, time.time())
                if port:
                    with contextlib.suppress(OSError):
                        port.close()
                    port, buf = None, b""
            if not here:
                time.sleep(0.05)
                continue
            try:
                if port is None:
                    self.board.check_usb()
                    port = self.open()
                buf = (buf + port.read(256))[-2000:]
            except (Refused, OSError) as err:  # usually unplugged just now, and the next round sees it
                port = None
                if self.back_at and not barred and time.time() - self.back_at > SILENT_S:
                    barred = True  # a port that cannot be read must not pass for a silent board
                    self.note("is back, but its port cannot be read", error=str(err)[-200:])
                time.sleep(0.1)
                continue
            for found in LINE.finditer(buf):
                run = self.judge(self.parse(found), time.time(), run)
            buf = buf[buf.rfind(b"\n") + 1:]
            if self.back_at and not (run or asked) and time.time() - self.back_at > SILENT_S:
                asked, buf = True, b""
                port.close()
                port = None
                self.ask_memory()
        if port:
            with contextlib.suppress(OSError):
                port.close()

    def moved(self, here, now):
        if here:
            self.back_at = now
        elif not self.back_at or now - self.back_at >= 2:
            self.left_at = now
        self.note("back on USB" if here else "left USB")

    def ask_memory(self):
        """The board is back but says nothing. Read the story its image left behind, restart the image, and list the boot.

        started_by_itself is None if the memory cannot tell: it could not be read, or this is a classic ESP32, where a
        reset wipes it.
        """
        asked_at, off_s, started, never_off, story = time.time(), self.back_at - self.left_at, None, False, {}
        if not self.by_enable_pin:
            dump = self.board.logdir / f"{self.board.name}.memory.bin"
            try:
                self.board.esptool("memory", "dump_mem", hex(MARK), hex(KEEP_BYTES), dump, stub=False, timeout=60)
                story = dict(zip(STORY, struct.unpack_from(f"<{len(STORY)}I", dump.read_bytes())))
                self.board.restart()
            except (Refused, RuntimeError, OSError) as err:  # unplugged again, or deaf
                story["error"] = str(err)[-200:]
            if "magic" in story:
                marked = story["magic"] == MAGIC and story["not_boots"] == ~story["boots"] & 0xFFFFFFFF
                started = marked and story["boots"] == 1 and story["reset"] == 1
                never_off = marked and asked_at - story["up_ms"] / 1000 < self.left_at - 1
                story.update({k: hex(story[k]) for k in STORY if k.startswith(("magic", "not", "usb"))})
        found = {"started_by_itself": started, "never_off": never_off, "off_usb_s": round(off_s, 1), "back_for_s": round(asked_at - self.back_at, 1), **story}
        self.note("silent since it came back", **found)
        if off_s >= 2 and not never_off and self.counted != self.left_at:
            self.counted = self.left_at
            self.silent_boots.append({"image": self.image.name, **found})

    def judge(self, report, now, run):
        """Add one report to the run it belongs to, and count that run once if it began with the power coming on.

        A report may be read late but never early, so the earliest start that any report gives is the best one.
        """
        began = now - report["up_ms"] / 1000
        if run and run["boots"] == report["boots"] and run["up_ms"] <= report["up_ms"]:
            run.update(up_ms=report["up_ms"], began=min(run["began"], began))
        else:
            run = {**report, "began": began}
            self.note("image running", report=report)
        lost_power = self.by_enable_pin or (report["kept"] == 0 and report["reset"] == "01")
        off_s = self.back_at - self.left_at if self.back_at else 0
        plugged_in = off_s >= 2 and self.left_at - 1 <= run["began"] < self.back_at + 3
        if plugged_in and self.counted != self.left_at and report["flash"] == 1 and lost_power:
            self.counted = self.left_at
            times = {"off_usb_s": round(off_s, 1), "started_before_usb_s": round(self.back_at - run["began"], 2)}
            self.power_ons.append({"image": self.image.name, **report, **times})
            self.note("power-on boot", number=len(self.power_ons), **times)
        return run


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("boards", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--need", type=int, default=2)
    ap.add_argument("--minutes", type=float, default=60)
    args = ap.parse_args()
    os.umask(0o077)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    started, stop, end = utc(), threading.Event(), time.monotonic() + args.minutes * 60
    signal.signal(signal.SIGTERM, lambda *_: stop.set())  # every board still gets its flash back
    watched = [Watched(arg, out) for arg in args.boards]
    threads = [threading.Thread(target=w.session, args=(args.need, stop, end)) for w in watched]
    for t in threads:
        t.start()
    for t in threads:
        while t.is_alive():
            t.join(0.5)
    boards = {w.board.name: {"mac": w.board.mac, "image": w.image.name, "image_sha256": sha256(w.image), "control": w.control,
                             "power_on_boots": w.power_ons, "silent_boots": w.silent_boots, "restore": w.restore, "error": w.error, "events": w.events} for w in watched}
    restored = all(not w.dirty or (w.restore or {}).get("restored") for w in watched)
    ok = restored and all(len(w.power_ons) >= args.need and not w.silent_boots for w in watched)
    (out / "power_watch.json").write_text(json.dumps({"started": started, "finished": utc(), "need": args.need, "ok": ok,
                                                      "all_restored": restored, "boards": boards}, indent=2) + "\n")
    say("finished:", {n: f"{len(b['power_on_boots'])} power-on boots heard, {len(b['silent_boots'])} silent" for n, b in boards.items()},
        "all restored" if restored else "NOT ALL RESTORED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
