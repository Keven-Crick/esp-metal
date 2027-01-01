# SPDX-License-Identifier: MIT OR Apache-2.0
"""Run live captures on a board with APP=live_scope and check every sample that arrives.

usage: live_report.py PORT [--div 30 50] [--seconds 10] [--pause 5] [--quiet] [--save DIR]

These are samples of a pin, sent while the ADC measures them, so the ADC sets the rate. How much USB can carry is a
different question: capture_report.py answers it with samples that APP=capture_stream sends from memory.

--div is the time from sample to sample in units of 0.4 us: 30 is 83,333 samples per second and the shortest, 50 is
50,000. With several values, everything is done at each of these rates.

Nothing has to be connected. The board moves its own pin, GPIO1, with the weak pulls inside the chip, 12 times in 5
blocks of 512 samples. A block that was lost without notice, repeated or counted wrongly would move every later swing.

An ADC that is asked too often sends every value twice, and the number of samples still looks right. But then all swings
begin on odd sample numbers, or all on even ones. They are 213 1/3 samples apart, so real samples give both.

--quiet leaves the pin alone. Then neither of the two can be checked.

The captures:
  running    for --seconds. The PC reads all the time, and nothing may be missing.
  PC pauses  the PC stops reading for some seconds, so that blocks have to be lost. CPU0 counts them when the ring is
             full, CPU1 from the numbers of the blocks it gets, and the PC from the frame numbers that never arrive.
  CPU0 late  CPU0 is held up until the DMA overflows. The capture has to end there, marked as incomplete.
  raw        uncompressed
"""
import argparse
import io
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host"))
import ebm_stream
from mcp_server import PosixSerialTransport

N, SWING = 512, 512 * 5 / 12
DMA_ERRORS = 0x3DC
ENDED = {1: "by S", 2: "at the block limit", 3: "PC stopped reading", 4: "ADC or DMA error", 5: "CPU1 did not start"}


class Board:
    def __init__(self, port):
        self.io, self.said = PosixSerialTransport(port), ""
        self.io._write_all(b"S")  # in case an earlier capture still runs
        while self.io._read_some(0.5):
            pass
        self.first = self.ask()

    def ask(self):
        self.io._write_all(b"?")
        text, end = b"", time.monotonic() + 10
        while b"READY\n" not in text:
            if time.monotonic() > end:
                raise SystemExit(f"no answer. Is live_scope running? Received: {text[-200:]!r}")
            text += self.io._read_some(0.2)
        self.said += text.decode(errors="replace") + "\n"
        return {k.decode(): int(v, 16) for k, v in re.findall(rb"(?m)^(\w+)=([0-9a-f]{8})\r?$", text)}

    def settings(self, div, signal):
        now = self.ask()
        self.io._write_all(b"I%02d" % div + b"T" * (now["test_signal"] != signal))
        now = self.ask()
        if (now["timer_div"], now["test_signal"]) != (div, signal):
            raise SystemExit(f"the board did not take the settings: {now}")

    def capture(self, letter, seconds, pause=0.0, late=False):
        """Returns everything up to the close record, and when each frame was complete."""
        data, times, at = bytearray(), [], 0
        self.io._write_all(letter)
        start = heard = time.monotonic()
        half, end = start + seconds / 2, start + seconds
        while True:
            now = time.monotonic()
            if now > half and (pause or late):
                if late:
                    self.io._write_all(b"L")
                time.sleep(pause)
                end, pause, late = end + pause, 0, False
            elif now > end:
                self.io._write_all(b"S")
                end = float("inf")
            if part := self.io._read_some(0.05):
                data += part
                heard = time.monotonic()
            elif time.monotonic() > heard + 15:
                raise SystemExit(f"nothing more came after {len(data)} bytes and {len(times)} frames")
            while len(data) >= at + 28:
                after = at + 28 + int.from_bytes(data[at + 20:at + 24], "little")
                if len(data) < after:
                    break
                times.append(heard)
                if data[at + 5] & 1:
                    return bytes(data), times
                at = after


def in_step(swings, rate):
    """How many swings fit one rhythm? The board is never early with one, only up to about 40 us late."""
    late = 60e-6 * rate
    at = sorted(s % SWING for s in swings)
    at += [p + SWING for p in at]
    best = j = 0
    for i in range(len(swings)):
        while j < i + len(swings) and at[j] <= at[i] + late:
            j += 1
        best = max(best, j - i)
    return best


def examine(data, times, rate, signal):
    """Decode a capture and count for ourselves what is missing."""
    at = expected = missing = between = pairs = 0
    numbers, swings, low, high, level, last = [], [], 4096, -1, None, None
    while True:
        magic, version, flags, codec, zero, seq, n, size, crc = ebm_stream.HEADER.unpack(data[at:at + 28])
        body = data[at + 28:at + 28 + size]
        if (magic, version, zero) != (b"EBM1", 1, 0) or ebm_stream.crc32c(data[at:at + 24] + body) != crc:
            raise SystemExit(f"damaged frame at byte {at}")
        at += 28 + size
        if seq != expected:
            missing += seq - expected
            level = last = None
        expected = seq + 1
        if flags & 1:
            break
        x = ebm_stream.unpack(body, n, codec, flags)
        numbers.append(seq)
        low, high = min(low, *x), max(high, *x)
        middle = (low + high) // 2
        for i, v in enumerate(x if signal else ()):
            if (v > middle) != level:
                if level is not None:
                    swings.append(seq * N + i)
                    if last is not None:
                        between += swings[-1] - last
                        pairs += 1
                    last = swings[-1]
                level = v > middle
    produced, emitted, dropped, ok = ebm_stream.CLOSE.unpack(body)
    try:
        ebm_stream.verify(io.BytesIO(data))
        decoder = "accepted"
    except ValueError as why:
        decoder = str(why)
    # A frame can arrive late but not early, so the most punctual ones near both ends show the rate.
    tenth, first, end = max(1, len(numbers) // 10), 0, len(numbers) - 1
    if len(numbers) > 1:
        delay = [t - k * N / rate for t, k in zip(times, numbers)]
        first = min(range(tenth), key=delay.__getitem__)
        end = min(range(len(delay) - tenth, len(delay)), key=delay.__getitem__)
    seconds, all_seconds = times[end] - times[first], times[-1] - times[0]
    return dict(
        numbers=numbers, missing=missing, close=dropped, ok=ok, decoder=decoder, size=len(data), low=low, high=high,
        totals=(produced, emitted) == (seq * N, len(numbers)), swings=len(swings), in_step=in_step(swings, rate),
        even=sum(s % 2 == 0 for s in swings), by_cpu=between / pairs / SWING * rate if pairs else 0,
        rate=(numbers[end] - numbers[first]) * N / seconds if seconds else 0,
        bytes_per_s=len(data) / all_seconds if all_seconds else 0)


def problems(name, r, b, rate, signal):
    lost = {b["ring_full"], b["dropped"], r["close"], r["missing"]}
    good = name in ("running", "raw")
    checks = [
        (len(lost) == 1, f"the counts of lost blocks differ: {lost}"),
        (r["totals"] and b["blocks"] == len(r["numbers"]) + r["missing"], "the totals do not add up"),
        # In a short capture, a busy PC can make more of a difference than this.
        (name != "running" or abs(r["rate"] / rate - 1) < 0.002, f"{r['rate']:,.0f} per second by the PC's clock"),
        (r["ok"] == b["complete"] == good == (r["decoder"] == "accepted"),
         f"marked complete: {r['ok']}, host/ebm_stream.py: {r['decoder']}"),
        (b["ended"] == (4 if name == "CPU0 late" else 1), f"ended: {ENDED.get(b['ended'], b['ended'])}"),
        (bool(b["dma_flags"] & DMA_ERRORS) == (name == "CPU0 late"), f"DMA flags {b['dma_flags']:#x}"),
        (bool(r["missing"]) == (name == "PC pauses"), f"{r['missing']} blocks lost"),
    ]
    if signal:
        checks += [
            # The chip pulls an open pin all the way down and up. If less arrives, the ADC does not measure the pin.
            (r["low"] < 100 and r["high"] > 3500,
             f"the test signal goes from {r['low']} to {r['high']}, not from 0 to 4095"),
            (abs(r["by_cpu"] / rate - 1) < 0.001, f"{r['by_cpu']:,.0f} samples per second by the CPU's clock"),
            (r["in_step"] == r["swings"] > 0, f"{r['swings'] - r['in_step']} of {r['swings']} swings out of step"),
            # Real samples give about a third or more on either side.
            (r["swings"] * 0.1 <= r["even"] <= r["swings"] * 0.9,
             f"the ADC sent every value twice, so only {rate / 2:,.0f} per second are real"),
        ]
    return [f"{name}: {what}" for fine, what in checks if not fine]


ROWS = (
    ("Samples per second, by the PC's clock", lambda r, b: f"{r['rate']:,.0f}"),
    ("The same by the CPU's clock, from the test signal", lambda r, b: f"{r['by_cpu']:,.0f}" if r["by_cpu"] else "-"),
    ("Checked bytes per second on the PC", lambda r, b: f"{r['bytes_per_s']:,.0f}"),
    ("Bytes per sample", lambda r, b: f"{r['size'] / max(1, len(r['numbers']) * N):.2f}"),
    ("Blocks of 512 samples measured", lambda r, b: f"{b['blocks']:,}"),
    ("Frames that arrived", lambda r, b: f"{len(r['numbers']):,}"),
    ("Lost because the ring was full, counted by CPU0", lambda r, b: f"{b['ring_full']:,}"),
    ("Lost, counted by CPU1 and in the close record", lambda r, b: f"{r['close']:,}"),
    ("Missing frame numbers, counted by the PC", lambda r, b: f"{r['missing']:,}"),
    ("DMA overflow", lambda r, b: f"yes ({b['dma_flags']:#x})" if b["dma_flags"] & DMA_ERRORS else "no"),
    ("Least free space in the ring, blocks of 64", lambda r, b: b["fewest_unused"]),
    ("Swings of the test signal in step", lambda r, b: f"{r['in_step']:,} of {r['swings']:,}" if r["by_cpu"] else "-"),
    ("Swings on even sample numbers", lambda r, b: f"{r['even']:,} of {r['swings']:,}" if r["by_cpu"] else "-"),
    ("Lowest and highest reading", lambda r, b: f"{r['low']}, {r['high']}"),
    ("Ended", lambda r, b: ENDED.get(b["ended"], b["ended"])),
    ("host/ebm_stream.py", lambda r, b: r["decoder"]),
)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--div", type=int, nargs="+", default=[30], choices=range(30, 100), metavar="N")
    ap.add_argument("--seconds", type=float, default=10, help="for the first capture. The others take at most 10.")
    ap.add_argument("--pause", type=float, default=5, help="less than 10, or the board gives up")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--save", type=Path, metavar="DIR")
    args = ap.parse_args()
    short, signal = min(args.seconds, 10), int(not args.quiet)
    plan = (("running", b"G", args.seconds, {}), ("PC pauses", b"G", short, dict(pause=args.pause)),
            ("CPU0 late", b"G", min(short, 4), dict(late=True)), ("raw", b"R", short, {}))

    board, taken = Board(args.port), []
    timer_hz = board.first["timer_hz"]
    for div in args.div:
        board.settings(div, signal)
        for name, letter, seconds, how in plan:
            taken.append((div, name, *board.capture(letter, seconds, **how), board.ask()))
            print(f"{timer_hz / div:,.0f} per second, {name}: {len(taken[-1][3]) - 1:,} frames", file=sys.stderr)
    board.settings(board.first["timer_div"], board.first["test_signal"])
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)
        (args.save / "answers.txt").write_text(board.said)
        for div, name, data, _, _ in taken:
            (args.save / f"{div}_{name.replace(' ', '_')}.ebm1").write_bytes(data)

    print(f"Live from GPIO1 through the ADC, not from memory. Start value of the ADC: {board.first['adc_start']}")
    results = []
    for div in args.div:
        rate = timer_hz / div
        seen = [(name, examine(data, times, rate, signal), b) for d, name, data, times, b in taken if d == div]
        print(f"\nSet to {rate:,.1f} samples per second (--div {div})\n")
        print("| | " + " | ".join(name for name, _, _ in seen) + " |\n|---|" + "---:|" * len(seen))
        for title, value in ROWS:
            print(f"| {title} | " + " | ".join(str(value(r, b)) for _, r, b in seen) + " |")
        wrong = [p for name, r, b in seen for p in problems(name, r, b, rate, signal)]
        print("\n" + "".join(p + "\n" for p in wrong), end="")
        result = "LIVE_SCOPE_FAIL" if wrong else "LIVE_SCOPE_PASS"
        unseen = "" if signal else ". Without the test signal, values sent twice go unnoticed"
        results.append(f"{result} --div {div}: set to {rate:,.1f} per second{unseen}")
    print("\n" * (len(results) > 1) + "\n".join(results))
    return any("FAIL" in r for r in results)


if __name__ == "__main__":
    sys.exit(main())
