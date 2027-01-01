#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Put a board's resting flash back and compare all of it: restore.py BOARD.json --out DIR"""
import argparse
import json
import os
import sys
from pathlib import Path

from board import Board, Refused, say, utc


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("board")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    os.umask(0o077)
    board = Board(args.board, args.out)
    receipt = {"board": board.name, "mac": board.mac, "started": utc()}
    try:
        with board.locked():
            receipt.update(board.restore())
    except (Refused, RuntimeError) as err:
        receipt.update(restored=False, error=str(err))
    receipt["finished"] = utc()
    (Path(args.out) / f"{board.name}.restore.json").write_text(json.dumps(receipt, indent=2) + "\n")
    say(receipt)
    return 0 if receipt["restored"] else 1


if __name__ == "__main__":
    sys.exit(main())
