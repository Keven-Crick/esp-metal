# SPDX-License-Identifier: MIT OR Apache-2.0
"""Verify one finite EBM1 capture. Callback results are provisional until return."""

import argparse, io, struct, time
from pathlib import Path

HEADER = struct.Struct("<4sBBBBQIII")
CLOSE = struct.Struct("<QQQB")


def entry(c):
    for _ in range(8):
        c = (c >> 1) ^ (0x82F63B78 if c & 1 else 0)
    return c


TABLE = tuple(map(entry, range(256)))


def crc32c(data):
    c = 0xFFFFFFFF
    for b in data:
        c = TABLE[(b ^ c) & 255] ^ (c >> 8)
    return c ^ 0xFFFFFFFF


def unpack(p, n, c, flags):
    lanes = 2 if flags & 4 else 1
    if flags & ~6 or not 0 < n <= 65536 or n % lanes:
        raise ValueError("shape")
    if c not in (0, 1, 2, 3):
        raise ValueError("codec")
    if flags & 2:
        raise ValueError("clipped")
    if c == 0:
        if len(p) != 2 * n:
            raise ValueError("raw length")
        return struct.unpack(f"<{n}h", p)
    if c == 2:
        if lanes != 2 or len(p) * 2 != n:
            raise ValueError("packed shape")
        return tuple(((v ^ 8) - 8) for b in p for v in (b & 15, b >> 4))
    if c == 3:  # only the signs, the first sample in the lowest bits
        if lanes != 2 or len(p) * 8 != n:
            raise ValueError("sign shape")
        return tuple(1 - 2 * (b >> k & 1) for b in p for k in range(8))
    bit = 0

    def read(w):
        nonlocal bit
        if bit + w > len(p) * 8:
            raise ValueError("short rice")
        start = bit // 8
        shift = bit % 8
        bit += w
        return (int.from_bytes(p[start : (bit + 7) // 8], "little") >> shift) & (
            (1 << w) - 1
        )

    x = []
    for i in range(n):
        if not i % 32:
            k = read(5)
            if k > 16:
                raise ValueError("rice k")
        q = 0
        while not read(1):
            q += 1
            if q > 131070 >> k:
                raise ValueError("quotient")
        u = (q << k) | read(k)
        v = ((u >> 1) ^ -(u & 1)) + (x[-lanes] if i >= lanes else 0)
        if not -32768 <= v <= 32767:
            raise ValueError("range")
        x.append(v)
    if (bit + 7) // 8 != len(p) or read((-bit) % 8):
        raise ValueError("padding")
    return tuple(x)


def exact(f, n):
    b = bytearray()
    while len(b) < n:
        part = f.read(n - len(b))
        if not part:
            raise ValueError("truncated or missing close")
        b.extend(part)
    return bytes(b)


def verify(f, on_frame=None):
    frames = samples = wire = 0
    while True:
        h = exact(f, 28)
        magic, v, flags, c, res, seq, n, size, crc = HEADER.unpack(h)
        if magic != b"EBM1" or v != 1 or res:
            raise ValueError("header")
        if not 0 < size <= 262144:
            raise ValueError("length")
        p = exact(f, size)
        wire += 28 + size
        if crc32c(h[:24] + p) != crc:
            raise ValueError("crc")
        if flags & 1:
            if flags != 1 or n or c or size != 25:
                raise ValueError("close shape")
            produced, emitted, dropped, ok = CLOSE.unpack(p)
            if ok != 1:
                raise ValueError("unfinished")
            if (
                dropped
                or seq != emitted + dropped
                or emitted != frames
                or samples != produced
            ):
                raise ValueError("conservation")
            if f.read(1):
                raise ValueError("trailing")
            return frames, samples, wire
        if seq != frames:
            raise ValueError(f"sequence expected {frames} got {seq}")
        values = unpack(p, n, c, flags)
        if on_frame:
            on_frame(seq, values)
        frames += 1
        samples += n


def frame(seq, n, p, codec=0, flags=0):
    h = HEADER.pack(b"EBM1", 1, flags, codec, 0, seq, n, len(p), 0)[:24]
    return h + struct.pack("<I", crc32c(h + p)) + p


def synthetic(count=128):
    p = struct.pack("<1024h", *range(1024))
    return b"".join(frame(i, 1024, p) for i in range(count)) + frame(
        count, 0, CLOSE.pack(count * 1024, count, 0, 1), flags=1
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", nargs="?", type=Path)
    args = parser.parse_args()
    with args.capture.open("rb") if args.capture else io.BytesIO(synthetic()) as stream:
        start = time.perf_counter()
        frames, n, wire = verify(stream)
        elapsed = time.perf_counter() - start
        print(
            f"{frames} frames, {n} components, host verify {8e-6 * wire / elapsed:.3f} Mbps, {n / elapsed:.0f} components/s"
        )
