# SPDX-License-Identifier: MIT OR Apache-2.0
import io, sys, hashlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host"))
from ebm_stream import verify, crc32c, frame, CLOSE, synthetic

assert crc32c(b"123456789") == 0xE3069283
wire = Path("vectors.ebm").read_bytes()
decoded = []
assert verify(io.BytesIO(wire), lambda i, x: decoded.append(x)) == (
    14,
    14362,
    len(wire),
)
assert decoded[::2] == decoded[1::2]
assert verify(io.BytesIO(synthetic(3)))[:2] == (3, 3072)


def close(samples=3, frames=3, drops=0, ok=1):
    return frame(frames + drops, 0, CLOSE.pack(samples, frames, drops, ok), flags=1)


a, b, c = [frame(i, 1, b"\0\0") for i in range(3)]
data = a + b + c
good = data + close()
assert verify(io.BytesIO(good)) == (3, 3, 143)


def flip(i):
    return good[:i] + bytes([good[i] ^ 1]) + good[i + 1 :]


bad = {
    "crc": (flip(24), "crc"),
    "payload": (flip(28), "crc"),
    "middle": (a + c + close(), "sequence"),
    "tail": (a + b + close(), "conservation"),
    "unfinished": (data + close(ok=0), "unfinished"),
    "producer": (data + close(4), "conservation"),
    "dropped": (data + close(drops=1), "conservation"),
    "magic": (flip(0), "header"),
    "version": (flip(4), "header"),
    "reserved": (flip(7), "header"),
    "duplicate": (a + good, "sequence"),
    "no close": (data, "truncated"),
    "short close": (good[:-1], "truncated"),
    "suffix": (good + b"x", "trailing"),
    "bad close": (data + frame(3, 0, b"x", flags=1), "close shape"),
}
for label, p, codec, flags, reason in [
    ("short", b"\0", 1, 0, "short rice"),
    ("k", b"\x1f", 1, 0, "rice k"),
    ("pad", b"\xa0", 1, 0, "padding"),
    ("codec", b"ab", 7, 0, "codec"),
    ("flags", b"ab", 0, 8, "shape"),
    ("raw", b"a", 0, 0, "raw length"),
    ("odd", b"ab", 0, 4, "shape"),
    ("pack", b"a", 2, 0, "packed shape"),
]:
    bad[label] = (frame(0, 1, p, codec, flags) + close(1, 1), reason)
bad["clipped"] = (frame(0, 2, b"\x78", 2, 6) + close(2, 1), "clipped")
h = hashlib.sha256(wire)
for label, (blob, why) in bad.items():
    try:
        verify(io.BytesIO(blob))
    except ValueError as e:
        assert str(e).startswith(why), (label, e)
        h.update(blob)
        h.update(f"{label}:{e}".encode())
        print(label, str(e))
    else:
        raise AssertionError(label)
print("negative_controls", len(bad), h.hexdigest())
