#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check custody of one board. Never writes to its flash.

  custody.py BOARD.json --out DIR                    compare the flash now with what it should hold between tests
  custody.py BOARD.json --out DIR --new-backup FILE  no backup yet: read twice, keep it only if both agree
"""
import argparse
import json
import os
import re
import sys
from pathlib import Path

from board import Board, Refused, say, utc


def facts(text):
    """The identity lines esptool prints for flash_id."""
    keep = re.compile(r"^(Chip is|Chip type:|Features:|Crystal is|Crystal frequency:|(?:BASE )?MAC:|Manufacturer:|"
                      r"Device:|Detected flash size:|Flash type set in eFuse:|one-port )\s*(.*)$", re.M)
    return [f"{k} {v}".strip() for k, v in keep.findall(text)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board")
    ap.add_argument("--out", required=True)
    ap.add_argument("--new-backup")
    args = ap.parse_args()
    os.umask(0o077)
    out = Path(args.out)
    board = Board(args.board, out)
    receipt = {"board": board.name, "mac": board.mac, "port": board.port, "started": utc(), "flash_written": False}
    dumps = [out / f"{board.name}.read{n}.bin" for n in (1, 2)]
    try:
        if not args.new_backup:
            rest = board.resting_flash()
        elif Path(args.new_backup).exists():
            raise Refused(f"{args.new_backup} already exists")
        with board.locked():
            receipt["tty"] = board.tty
            text = board.esptool("identity", "flash_id")
            receipt["identity"] = facts(text)
            size = re.search(r"Detected flash size:\s*(\d+)MB", text)
            if not size or int(size.group(1)) << 20 != board.flash_bytes:
                raise Refused(f"{board.name}: detected flash {size and size.group(0)}, expected {board.flash_bytes} bytes")
            say(board.name, "identity ok", board.tty)
            if args.new_backup:
                first = board.read_flash("read1", dumps[0])
                say(board.name, "read 1", first)
                second = board.read_flash("read2", dumps[1])
                say(board.name, "read 2", second)
                same = first == second and dumps[0].read_bytes() == dumps[1].read_bytes()
                receipt.update(read_sha256=[first, second], reads_identical=same)
                if same:
                    os.replace(dumps[0], args.new_backup)
                    os.chmod(args.new_backup, 0o400)
                    receipt["new_backup"] = args.new_backup
                receipt["ok"] = same
                if not board.silent:  # otherwise its own firmware transmits, so it stays in the loader
                    board.restart()
            else:
                now = board.read_flash("read1", dumps[0])
                same = dumps[0].read_bytes() == rest
                kind = "silent image over stock" if board.silent else "stock"
                say(board.name, "read", now, "is" if same else "is NOT", kind)
                receipt.update(read_sha256=[now], expected=kind, backup=board.backup, backup_sha256=board.backup_sha256, ok=same)
                board.restart()
    except (Refused, RuntimeError) as err:
        receipt.update(ok=False, error=str(err))
        say("STOPPED", err)
    finally:
        for dump in dumps:
            dump.unlink(missing_ok=True)
        receipt["finished"] = utc()
        (out / f"{board.name}.custody.json").write_text(json.dumps(receipt, indent=2) + "\n")
    say(board.name, "custody", "ok" if receipt["ok"] else "NOT ok")
    return 0 if receipt["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
