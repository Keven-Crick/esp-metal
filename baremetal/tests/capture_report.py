# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check recorded runs of APP=capture_stream and print their timing tables.

usage: capture_report.py RUN.raw [RUN.raw ...]

A run is everything the board sent from the letter G to the DONE line. Every capture in it must decode with
host/ebm_stream.py to the exact samples and match the bytes of the original send path. The capture with a frame
left out on purpose must be rejected, and so must copies with a frame removed, a bit flipped or the end cut off.
Anything else stops with an error. If NAME.times lies next to NAME.raw (one line per read: host clock in
nanoseconds, bytes so far), the time on the host is reported as well.
"""
import bisect
import io
import itertools
import re
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host"))
import ebm_stream

MHZ = 240
REPS = 16
PATHS = ["Original: `put()`, bitwise CRC", "Buffered USB writes only", "Table CRC-32C only", "Both",
         "Both and the new encoder: `ebm_capture_send`"]
NAMES = ["ADC step", "smooth I/Q", "square wave", "rail to rail", "live ADC, 41 ms"]
CODEC = ["raw", "compressed"]
MARK = re.compile(rb"\nEBM1 path=(\d) codec=(\d) stream=(\d) frames=(\d+) samples=(\d+) (\w+)\n")
QUARTER = [0, 25, 49, 71, 90, 106, 117, 125, 127]


def wave(a):
    i = a & 15
    v = QUARTER[16 - i if i > 8 else i]
    return -v if a & 16 else v


SYNTHETIC = {1: tuple(120 * wave((i >> 1) + 8 * (i & 1)) for i in range(512)),
             2: tuple(12000 if i >> 5 & 1 else -12000 for i in range(512)),
             3: tuple(32767 if i & 1 else -32768 for i in range(512))}


def stream_end(raw, at):
    while True:
        head = raw[at:at + 28]
        if head[:4] != b"EBM1":
            raise ValueError(f"no frame at byte {at}")
        at += 28 + int.from_bytes(head[20:24], "little")
        if head[5] & 1:
            return at


def decode(blob):
    blocks, start = [], time.perf_counter()
    ebm_stream.verify(io.BytesIO(blob), lambda _, v: blocks.append(v))
    return blocks, 1000 * (time.perf_counter() - start)


def rejected(blob):
    try:
        ebm_stream.verify(io.BytesIO(blob))
    except ValueError as why:
        return str(why)
    raise ValueError("a damaged capture was accepted")


class Run:
    def __init__(self, path):
        self.raw = Path(path).read_bytes()
        times = Path(path).with_suffix(".times")
        reads = [tuple(map(int, x.split())) for x in times.read_text().splitlines()] if times.exists() else []
        self.at, self.clock = [n for _, n in reads], [t for t, _ in reads]
        self.captures, text, pos = [], b"", 0
        while m := MARK.search(self.raw, pos):
            text += self.raw[pos:m.start()] + b"\ncapture=00000000\n"
            pos = stream_end(self.raw, m.end())
            self.captures.append((*map(int, m.groups()[:5]), m[6].decode(), m.end(), pos))
        text += self.raw[pos:]
        found = [(k.decode(), int(v, 16)) for k, v in re.findall(rb"(?m)^(\w+)=([0-9a-f]{8})\r?$", text)]
        self.field, self.cycles, self.single = dict(found), [], []
        for k, v in found:
            if k == "capture":
                self.single.append([])
            elif k == "cycles":
                self.cycles.append(v)
            elif k == "single":
                self.single[-1].append(v / MHZ)

    def check(self):
        want = {"streams_differ": 0, "random_differ": 0, "adc_step_bad": 0, "adc_long_bad": 0}
        got = {k: self.field.get(k) for k in want}
        if got != want or "DONE" not in self.field or len(self.captures) != len(self.cycles):
            raise ValueError(f"incomplete or failed run: {got}, {len(self.captures)} captures, "
                             f"{len(self.cycles)} times")
        self.rows, sent, adc, self.lost = [], {}, {}, None
        for capture, cycles, single in zip(self.captures, self.cycles, self.single):
            path, codec, stream, frames, n, kind, a, b = capture
            blob = self.raw[a:b]
            if kind == "lose":
                self.lost = rejected(blob)
                continue
            blocks, took = decode(blob)
            if not cycles or len(blocks) != frames or blob != sent.setdefault((codec, stream, frames, n), blob):
                raise ValueError(f"path {path} codec {codec} stream {stream}: not the bytes of the original path")
            values = tuple(itertools.chain.from_iterable(blocks))
            for k in range(frames * n // 512):
                part = values[512 * k:512 * (k + 1)]
                source = k % 8 if stream == 5 else 4 + k % 4 if stream == 4 else stream
                if part != SYNTHETIC.get(source, adc.setdefault(source, part)):
                    raise ValueError(f"path {path} codec {codec} stream {stream} block {k}: wrong samples")
            host = None
            if self.at:
                first, last = (self.clock[bisect.bisect_left(self.at, n)] for n in (a + 1, b))
                host = (last - first) / 1e6
            self.rows.append(dict(path=path, codec=codec, stream=stream, kind=kind, n=n, samples=n * frames,
                                  bytes=len(blob), ms=cycles / MHZ / 1000, host=host, verify=took, single=single))
            # One frame missing, one bit wrong, the end missing: each has to be noticed.
            second = 28 + int.from_bytes(blob[20:24], "little")
            third = second + 28 + int.from_bytes(blob[second + 20:second + 24], "little")
            if kind == "single":
                flipped = bytes([blob[40] ^ 1])
                for bad in (blob[:second] + blob[third:], blob[:40] + flipped + blob[41:], blob[:-53]):
                    rejected(bad)
        if not (self.lost or "").startswith("sequence"):
            raise ValueError(f"lost frame: {self.lost}")

    def pick(self, **want):
        return [r for r in self.rows if all(r[k] == v for k, v in want.items())]


def span(values, digits):
    low, high = f"{min(values):.{digits}f}", f"{max(values):.{digits}f}"
    return low if low == high else f"{low}-{high}"


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    runs = [Run(p) for p in sys.argv[1:]]
    for path, run in zip(sys.argv[1:], runs):
        run.check()
        print(f"{path}: {len(run.rows)} captures with {sum(r['samples'] for r in run.rows)} samples exact, lost frame "
              f"reported as \"{run.lost}\", temperature reading {run.field['tsens_start']} to {run.field['tsens_end']}")
    rows = [r for run in runs for r in run.rows]
    paths = sorted({r["path"] for r in rows})

    def pick(**want):
        return [r for run in runs for r in run.pick(**want)]

    def rate(r):
        return r["samples"] / r["ms"]

    seconds = [r["ms"] / 1000 for r in pick(kind="sustained", stream=5)]
    print(f"\nSustained, thousand samples per second ({pick(kind='sustained', stream=5)[0]['samples']} samples per "
          f"capture, {span(seconds, 1)} s), and time to deliver a single 512-sample frame, ms\n")
    print("| Send path | Raw | Compressed | One raw frame: median, worst | One compressed frame: median, worst |")
    print("|---|---:|---:|---:|---:|")
    for p in paths:
        cells = [span([rate(r) for r in pick(path=p, codec=c, stream=5, kind="sustained")], 0) for c in (0, 1)]
        for c in (0, 1):
            single = [v / 1000 for r in pick(path=p, codec=c, kind="single") for v in r["single"]]
            cells.append(f"{statistics.median(single):.2f}, {max(single):.2f}")
        print(f"| {PATHS[p]} | " + " | ".join(cells) + " |")

    print("\nThousand samples per second by kind of data, 32,768 samples per capture\n")
    print("| Samples | Codec | Bytes per sample | Before | After | Gain |\n|---|---|---:|---:|---:|---:|")
    for stream, name in enumerate(NAMES):
        for codec in (0, 1):
            before, after = ([rate(r) for r in pick(path=p, codec=codec, stream=stream, n=512)] for p in (0, 4))
            size = [r["bytes"] / r["samples"] for r in pick(path=4, codec=codec, stream=stream, n=512)]
            print(f"| {name} | {CODEC[codec]} | {span(size, 2)} | {span(before, 0)} | {span(after, 0)} | "
                  f"{statistics.mean(after) / statistics.mean(before):.1f}x |")

    for r in pick(kind="long"):
        print(f"\nLong capture, {CODEC[r['codec']]}: {r['samples']} samples in {r['ms'] / 1000:.2f} s, {rate(r):.0f} "
              "thousand per second", end="")
    print("\n\nLive ADC, thousand samples per second with frames of 512 -> 1,024 samples: " + ", ".join(
        f"{name} " + " -> ".join(span([rate(r) for r in pick(path=4, codec=c, stream=4, n=n)], 0) for n in (512, 1024))
        for c, name in enumerate(CODEC)))

    def stage(name):
        return [run.field[name] / REPS / MHZ / 1000 for run in runs]

    def minus(a, *b):
        return [x - sum(y) for x, *y in zip(stage(a), *map(stage, b))]

    whole = [[[sum(r["ms"] / 64 for r in run.pick(path=p, codec=c, n=512) if r["stream"] < 4) for run in runs]
              for p in (0, 4)] for c in (1, 0)]
    crc = [[stage(f"{age}_crc_{c}") for age in ("old", "new")] for c in ("rice", "raw")]
    cpu = [[[e + c for e, c in zip(stage(f"{age}_encode"), crc[0][i])] for i, age in enumerate(("old", "new"))], crc[1]]
    usb = [[[w - x for w, x in zip(whole[i][j], cpu[i][j])] for j in (0, 1)] for i in (0, 1)]
    table = [("Prediction", stage("old_predict"), stage("new_predict")),
             ("Choosing k", stage("old_choose"), minus("new_choose", "new_predict")),
             ("Bit writing", minus("old_encode", "old_predict", "old_choose"), minus("new_encode", "new_choose"))]
    print("\nMilliseconds for 2,048 samples, one frame of each of the first four kinds\n")
    print("| Stage | Compressed, before | After | Raw, before | After |\n|---|---:|---:|---:|---:|")
    for name, old, new in table:
        print(f"| {name} | {span(old, 3)} | {span(new, 3)} | - | - |")
    waiting = "USB: loading packets, waiting for the PC"
    for name, v, digits in (("CRC-32C", crc, 3), (waiting, usb, 2), ("Total", whole, 2)):
        print(f"| {name} | " + " | ".join(span(x, digits) for pair in v for x in pair) + " |")
    print(f"\nEncoder, cycles per sample: {span([1000 * MHZ * v / 2048 for v in stage('old_encode')], 1)} -> "
          f"{span([1000 * MHZ * v / 2048 for v in stage('new_encode')], 1)}")
    print(f"Loading one packet, microseconds: 60 bytes {span([1000 * v for v in stage('old_load')], 2)} -> "
          f"63 bytes {span([1000 * v for v in stage('new_load')], 2)}")
    for p in paths:
        wire = [r["bytes"] / r["ms"] for r in pick(path=p, stream=5, kind="sustained")]
        print(f"USB rate, path {p}: {span(wire, 0)} kB/s")
    long = [r for r in rows if r["stream"] == 5 and r["kind"] == "sustained"]
    if all(r["host"] for r in long):
        print("Host clock over board clock, sustained captures: " + span([r["host"] / r["ms"] for r in long], 3))
    for c in (0, 1):
        print(f"ebm_stream.py on this machine, {CODEC[c]}: "
              + span([r["samples"] / r["verify"] for r in long if r["codec"] == c], 0) + " thousand samples/s")


if __name__ == "__main__":
    main()
