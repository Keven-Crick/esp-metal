#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check the silent image of a board whose stock firmware transmits by itself.

  silent_image.py BOARD.json --out DIR            run it from RAM; flash is not written
  silent_image.py BOARD.json --out DIR --flashed  it is already in flash: reset the board and check that it starts
  silent_image.py BOARD.json --out DIR --power 2  the same after real power loss: somebody unplugs the board twice

The image answers every byte from the host with fresh readings of its pins. It is left running, which is how the
board should rest. restore.py puts it into flash.

The power test leaves a mark in RTC memory and shows that a USB reset does not remove it. When the board comes back
on USB, two things must hold: without any reset from the host it is running the image with its pins as they should be,
and the mark is gone. If the mark is gone but the image is not right, that start has failed, and later good ones do not
make up for it. Flash is never written, so the board cannot fall back to its stock firmware at any point.
"""
import argparse
import contextlib
import json
import os
import re
import sys
import time
from pathlib import Path

import serial

from board import Board, Refused, say, utc

EXPECT = "PARKED heltec-v4.3: front end off, SX1262 in reset, ok=1"
MARK, MAGIC = 0x50001000, 0x5AFEC0DE


def ask(board, reset, times=5):
    """Return what the image printed when it started, and its answers to a few single characters."""
    board.wait_idle()
    with serial.Serial(None, 115200, timeout=0.3, write_timeout=2, exclusive=True) as port:
        port.port = board.port
        port.open()
        port.rts = False
        port.dtr = False
        if reset:
            port.rts = True
            time.sleep(0.05)
            port.rts = False
            time.sleep(0.5)
        boot = port.read(1000).decode("latin1").strip()
        answers = []
        for _ in range(times):
            port.write(b"?")
            port.flush()
            answers.append(port.read_until(b"\n").decode("latin1").strip())
    return {"at": utc(), "printed_at_start": boot, "answers": answers, "ok": answers == [EXPECT] * times}


def read_mark(board, tag):
    text = board.esptool(tag, "read_mem", hex(MARK), stub=False, timeout=60)
    return int(re.search(r"= (0x[0-9a-f]{8})", text).group(1), 16)


def arm(board):
    """Leave the mark, reset the board, prove that the mark is still there, and start the image from flash."""
    board.esptool("mark", "write_mem", hex(MARK), hex(MAGIC), stub=False, timeout=60)
    board.restart()
    if read_mark(board, "mark_after_reset") != MAGIC:
        raise RuntimeError("the mark did not outlive a USB reset, so it cannot show a power loss")
    board.restart()


def power_losses(board, need, minutes):
    end, cycles = time.monotonic() + minutes * 60, []

    def wait(present):
        while os.path.exists(board.port) != present:
            if time.monotonic() > end:
                raise TimeoutError("nobody unplugged the board in time")
            time.sleep(0.05)
        return utc()

    def steady(action, *args):
        """Do one step, again if the board drops off USB meanwhile: plugging another board into the same hub can do that."""
        for tries_left in (4, 3, 2, 1, 0):
            wait(True)
            try:
                return action(board, *args)
            except (Refused, RuntimeError, OSError):
                if not tries_left:
                    raise
                time.sleep(1)

    try:
        while sum(c["ok"] for c in cycles) < need:
            steady(arm)  # a power loss only counts if the mark was there before it
            say(board.name, "READY")
            cycle = {"left_usb": wait(False), "back_on_usb": wait(True)}
            say(board.name, "left USB and came back", cycle)
            cycle.update(steady(ask, False))
            lost, right = steady(read_mark, "mark_after_power") != MAGIC, cycle["ok"]
            cycle.update(mark_lost=lost, ok=lost and right, failed=lost and not right)
            cycles.append(cycle)
            say(board.name, "power-on boot" if cycle["ok"] else "FAILED power-on boot" if cycle["failed"] else "the power was never off", cycle)
    except TimeoutError as err:
        say(board.name, err)
    finally:
        with contextlib.suppress(TimeoutError):  # not plugged in: it starts the image by itself when it is
            steady(Board.restart)  # reading the mark left it in the ROM loader
    return cycles


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board")
    ap.add_argument("--out", required=True)
    how = ap.add_mutually_exclusive_group()
    how.add_argument("--flashed", action="store_true")
    how.add_argument("--power", type=int, metavar="TIMES")
    ap.add_argument("--minutes", type=float, default=60)
    args = ap.parse_args()
    os.umask(0o077)
    board = Board(args.board, args.out)
    name = "power" if args.power else "flash" if args.flashed else "ram"
    result = {"board": board.name, "mac": board.mac, "image_sha256": board.silent_sha256, "started": utc(), "test": name, "flash_written": False}
    try:
        board.resting_flash()  # the image file is the recorded one
        with board.locked():
            if args.power:
                result["cycles"] = power_losses(board, args.power, args.minutes)
                result["ok"] = sum(c["ok"] for c in result["cycles"]) >= args.power and not any(c["failed"] for c in result["cycles"])
            else:
                if args.flashed:
                    board.restart()  # stops here unless the image is in flash
                else:
                    board.esptool("silent_load", "load_ram", board.silent, stub=False, timeout=60)
                result.update(ask(board, reset=args.flashed))
    except (Refused, RuntimeError, OSError) as err:
        result.update(ok=False, error=str(err))
    result["finished"] = utc()
    (Path(args.out) / f"{board.name}.silent_{name}.json").write_text(json.dumps(result, indent=2) + "\n")
    say(result)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
