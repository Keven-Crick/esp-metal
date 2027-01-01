#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Run one image on a board and record every byte it prints.

  run_image.py BOARD.json IMAGE.bin --out DIR --name NAME                        from RAM, flash is not written
  run_image.py BOARD.json IMAGE.bin --out DIR --name NAME --flash 0x1000 --boots 2   from flash, then restore it
  run_image.py PORT IMAGE.bin && python3 my_check.py PORT                        only load it, for a program of your own

With a port in place of the board file, the image goes into RAM and keeps running. Nobody else gets the port meanwhile.
Afterwards it is free, and your program can open it as usual. It only has to leave DTR and RTS alone: they can reset the
board. With a CP2102 USB chip, it should wait 0.3 s and then call reset_input_buffer(): see README.md in this folder.

With a board file, the port stays open from before the image starts, so its first lines are not lost. A run ends at the
line DONE or DONE=..., at the text given with --until for images that never end, or at --timeout. After a run from RAM the
chip checksums its whole flash, which has to be the same as before. At the end the board restarts from its own flash.
Programs such as firmware/adc_pwm_main.c judge themselves in a line ok=. If it says 0, the run has failed.

An ESP32-S3 or ESP32-C3 starts every run at the core voltage it has after power-up, not at the one its own firmware
left behind.

Add --go for images that wait for the host: G starts them, and each data packet has to be confirmed. The instrument image
also waits after its REG, CAP and BENCH lines: --go lines.
--stream is for capture_stream: G starts it too, but nothing is confirmed. Only what follows the G is kept, with the time
of every read next to it in a .times file, as baremetal/tests/capture_report.py expects it.
--hold 0x84 locks these pins first (one bit per GPIO, S3 only), as some stock firmware leaves them.
"""
import argparse
import json
import os
import re
import select
import sys
import time
from pathlib import Path

try:
    import serial
except ModuleNotFoundError:
    sys.exit(f"{sys.executable} has no pyserial. Use a Python that has it. This says how to get it: python3 {Path(__file__).resolve().parents[1] / 'scripts' / 'doctor.py'}")

from board import KEEP, Board, Refused, say, sha256, utc

DONE = re.compile(rb"DONE(=[0-9a-f]+)?\r?\n\Z")  # always the last output; it can follow a binary packet without a line break
VERDICT = re.compile(rb"(?m)^ok=([0-9a-f]+)\r?$")
WAITS = re.compile(rb"EBM1\x01")  # the board waits for a confirmation after each of these
WAITS_LINES = re.compile(rb"EBM1\x01|(?:REG sys|CAP active|BENCH scalar)=[^\n]*\n")  # a line can follow a packet without a line break
S3_PAD_HOLD = "0x600080d8"


def receive(port, data, seconds):
    """Add what has arrived. False once the board has left USB. pyserial's own read() would then drop the last bytes."""
    if not select.select([port.fileno()], [], [], seconds)[0]:
        return True
    try:
        new = os.read(port.fileno(), 65536)
    except OSError:
        return False
    data += new
    return bool(new)


def record(port, path, timeout_s, waits, end_mark):
    data, end, seen, there = bytearray(), time.monotonic() + timeout_s, 0, True
    try:
        if waits:
            time.sleep(0.5)
            port.write(b"G")
        while there and time.monotonic() < end and not end_mark.search(data[-200:]):
            there = receive(port, data, 0.05)
            while there and waits and (found := waits.search(data, seen)):
                seen = found.end()
                port.write(b"\x06")
    finally:
        path.write_bytes(data)  # also if the board is gone: its last line shows how far it came
    verdict = VERDICT.findall(data)
    return {"at": utc(), "bytes": len(data), "done": bool(end_mark.search(data)), "passed": bool(int(verdict[-1], 16)) if verdict else None,
            "left_usb": not there, "sha256": sha256(path)}


def record_stream(port, path, timeout_s):
    """Everything from the G to DONE, read as soon as it arrives, with a line per read: clock in ns, bytes so far."""
    data, times, end, there = bytearray(), [], time.monotonic() + timeout_s, True
    time.sleep(0.5)
    port.reset_input_buffer()
    times.append(f"{time.monotonic_ns()} 0")
    port.write(b"G")
    while there and time.monotonic() < end and not DONE.search(data[-200:]):
        before = len(data)
        there = receive(port, data, 0.2)
        if len(data) > before:
            times.append(f"{time.monotonic_ns()} {len(data)}")
    path.write_bytes(data)
    path.with_suffix(".times").write_text("\n".join(times) + "\n")
    return {"at": utc(), "bytes": len(data), "done": bool(DONE.search(data)), "left_usb": not there, "sha256": sha256(path)}


def only_load(port, image):
    """Without a board file. The loader of the MCP server compares port, image and chip, locks the port and lets go of it again."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
    from mcp_catalog import ESPTOOL_CHIPS, ROM_CHIP_IDS
    from mcp_server import EspMcpServer

    head = Path(image).read_bytes()[:14] if Path(image).is_file() else b""
    chip = next((name for name in ESPTOOL_CHIPS if ROM_CHIP_IDS[name] == int.from_bytes(head[12:], "little")), "esp32")
    result = EspMcpServer()._exec_firmware("firmware_load_ram", {"port": port, "bin_path": image, "chip": chip})
    print(json.dumps(result, indent=2))
    return 0 if result["ok"] else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board", metavar="BOARD.json or PORT")
    ap.add_argument("image")
    ap.add_argument("--out")
    ap.add_argument("--name")
    ap.add_argument("--flash", metavar="OFFSET")
    ap.add_argument("--boots", type=int, default=2)
    ap.add_argument("--timeout", type=float, default=60)
    ap.add_argument("--go", nargs="?", const="packets", choices=["packets", "lines"])
    ap.add_argument("--stream", action="store_true")
    ap.add_argument("--until", metavar="REGEX")
    ap.add_argument("--hold", metavar="BITS")
    args = ap.parse_args()
    if not args.board.endswith(".json"):
        if options := [f"--{name}" for name, value in vars(args).items() if name not in ("board", "image") and value != ap.get_default(name)]:
            ap.error(f"{', '.join(options)}: only with a board file. With a port, the image is only loaded into RAM")
        return only_load(args.board, args.image)
    if not (args.out and args.name):
        ap.error("with a board file, --out and --name are needed")
    os.umask(0o077)
    out = Path(args.out)
    board, end_mark = Board(args.board, out), re.compile(args.until.encode()) if args.until else DONE
    take = (lambda port, path: record_stream(port, path, args.timeout)) if args.stream else (lambda port, path: record(port, path, args.timeout, {None: None, "packets": WAITS, "lines": WAITS_LINES}[args.go], end_mark))
    result = {"board": board.name, "mac": board.mac, "image": Path(args.image).name, "image_sha256": sha256(args.image),
              "ran_from": "flash" if args.flash else "RAM", "pins_locked_first": args.hold, "started": utc(), "load": os.getloadavg(), "runs": []}
    try:
        if args.flash and int(args.flash, 0) + os.path.getsize(args.image) > 0x10000:
            raise Refused("the image does not fit in the part of flash that is restored first")
        if args.hold and board.chip != "esp32s3":
            raise Refused("--hold is only written for the ESP32-S3")
        lock_pins = (lambda n: board.esptool(f"{args.name}.hold{n}", "write_mem", S3_PAD_HOLD, args.hold, stub=False)) if args.hold else lambda n: None
        with board.locked():
            try:
                # Not exclusive: esptool opens the same port for the load while this handle keeps it alive.
                with serial.Serial(None, 115200, timeout=0.05, exclusive=False) as port:
                    port.port = board.port
                    port.open()
                    port.rts = False  # in this order the board is not reset
                    port.dtr = False
                    if args.flash:
                        board.esptool(f"{args.name}.write", "write_flash", *KEEP, args.flash, args.image)
                        for n in range(1, args.boots + 1):
                            lock_pins(n)  # a USB reset keeps the locks, and the voltage
                            result["core_voltage"] = board.power_up_voltage()
                            port.reset_input_buffer()
                            port.rts = True
                            time.sleep(0.1)
                            port.rts = False
                            result["runs"].append(take(port, out / f"{args.name}.boot{n}.raw"))
                    else:
                        lock_pins(0)
                        result["core_voltage"] = board.power_up_voltage()
                        text = board.esptool(f"{args.name}.load", "load_ram", args.image, stub=False, timeout=120)
                        result["runs"].append(take(port, out / f"{args.name}.ram.raw"))
                        result["chip"] = re.findall(r"(?m)^Chip (?:is|type:)\s*(.*)$", text)
                if not args.flash:
                    board.check()
                    result["flash_after"] = "unchanged, by the chip's own checksum of the whole flash"
            finally:
                if args.flash:
                    result["restore"] = board.restore()
                else:
                    board.restart()
        result["ok"] = bool(result["runs"]) and all(r["done"] and r.get("passed") is not False for r in result["runs"]) and result.get("restore", {}).get("restored", True)
    except (Refused, RuntimeError, serial.SerialException) as err:
        result.update(ok=False, error=str(err))
    result["finished"] = utc()
    (out / f"{args.name}.json").write_text(json.dumps(result, indent=2) + "\n")
    say(result)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
