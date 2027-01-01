#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check and sum up what bench/firmware/usb_packet_size_main.c has sent.

  run_image.py BOARD.json IMAGE.bin --out DIR --name NAME --stream --timeout 180
  usb_packet_size.py DIR/NAME.ram.raw

Stops at the first wrong or missing byte. A KB is 1,000 bytes. "PC" is the rate by the clock of the PC, from NAME.ram.times.
Of many short runs it compares each of 64 bytes with its neighbour of 63, once for all pairs and once for those in which the PC took
more than 12.5 packets per millisecond in both. They are picked by this rate alone. What else was using the connection is not recorded.
"""
import bisect
import re
import sys
from pathlib import Path
from statistics import mean, median, stdev

WAYS = ("64 bytes", "63 bytes", "64 bytes and WR_DONE")


def block():
    x, out = 0x2f6e2b15, bytearray()
    for _ in range(64 * 63):
        x ^= x << 13 & 0xffffffff
        x ^= x >> 17
        x ^= x << 5 & 0xffffffff
        out.append(x & 255)
    return bytes(out)


def values(line):
    return {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", line.decode())}


def runs(raw, times):
    clock, count, one, at = [t for t, _ in times], [n for _, n in times], block(), 0
    while (found := re.compile(rb"RUN [^\n]*\n").search(raw, at)) is not None:
        run, first = values(found.group()), found.end()
        end = first + run["bytes"]
        if raw[first:end] != one * (run["bytes"] // len(one)):
            sys.exit(f"round {run['round']}, way {run['way']}: the data are wrong")
        behind = re.compile(rb"\nEND [^\n]*\n").match(raw, end)
        if not behind:
            sys.exit(f"round {run['round']}, way {run['way']}: no line behind the data")
        run |= values(behind.group())
        a, b, hz = bisect.bisect_right(count, first), bisect.bisect_left(count, end), run["mhz"] * 1e6
        packets = run["bytes"] // run["size"]
        run |= {"kb": run["bytes"] / run["all"] * hz / 1e3, "kb_pc": (min(count[b], end) - count[a]) / (clock[b] - clock[a]) * 1e6,
                "load_us": run["load"] / packets / run["mhz"], "wait_us": run["wait"] / packets / run["mhz"], "packets": packets}
        yield run
        at = behind.end()


def pairs(found):
    rounds = [sorted((r for r in found if r["round"] == n and r["way"] < 2), key=lambda r: r["way"]) for n in range(found[-1]["round"] + 1)]
    rate = [[r["kb"] / r["size"] for r in pair] for pair in rounds]  # packets per ms
    for name, some in (("all pairs", rate), ("more than 12.5 packets per ms in both", [p for p in rate if min(p) > 12.5])):
        if len(some) < 3:
            print(f"{name}: {len(some)} pairs, too few")
            continue
        ratio = [b / a for a, b in some]
        error = stdev(ratio) / len(ratio) ** 0.5
        print(f"{name}: {len(some)} pairs. Packets per ms: {median(a for a, _ in some):.2f} with 64 bytes, {median(b for _, b in some):.2f} with 63. "
              f"63 compared with 64: packets {mean(ratio):.4f} +- {error:.4f}, bytes {mean(ratio) * 63 / 64:.4f} +- {error * 63 / 64:.4f}, median {median(ratio) * 63 / 64:.4f}")


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = Path(sys.argv[1])
    raw = path.read_bytes()
    times = [tuple(map(int, line.split())) for line in path.with_suffix(".times").read_text().splitlines()]
    found = list(runs(raw, times))
    plan = values((re.search(rb"PLAN [^\n]*", raw) or [b"rounds=3 ways=3"])[0])
    if len(found) != plan["rounds"] * plan["ways"] or not re.search(rb"\nok=1\r?\nDONE=", raw):
        sys.exit(f"{len(found)} runs instead of {plan['rounds']} x {plan['ways']}, or no ok=1 at the end")
    print(f"{path.name}: {len(found)} runs of {found[0]['bytes']:,} bytes, every byte right. CPU at {found[0]['mhz']} MHz")
    if len(found) > 9:
        return pairs(found)
    print("round  way                    KB/s   PC   load us: mean  min   max    wait us: mean    max   over 200 us")
    for r in found:
        print(f"{r['round']:5d}  {WAYS[r['way']]:20s} {r['kb']:6.1f} {r['kb_pc']:6.1f}   {r['load_us']:10.2f} {r['load_min'] / r['mhz']:5.2f} {r['load_max'] / r['mhz']:6.2f}   "
              f"{r['wait_us']:10.2f} {r['wait_max'] / r['mhz']:8.1f}   {r['late']:6d} of {r['packets']}")
    by = [[r for r in found if r["way"] == w] for w in range(3)]
    for w, some in enumerate(by):
        rate = [r["kb"] for r in some]
        print(f"{WAYS[w]:20s} {mean(rate):6.1f} KB/s ({min(rate):.1f} to {max(rate):.1f}), loaded in {mean(r['load_us'] for r in some):.2f} us")
    print(f"63 bytes are {mean(r['kb'] for r in by[1]) / mean(r['kb'] for r in by[0]):.3f} times as fast as 64")


if __name__ == "__main__":
    main()
