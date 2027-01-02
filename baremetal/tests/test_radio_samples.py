# SPDX-License-Identifier: MIT OR Apache-2.0
"""bench/radio_samples.py and bench/lte_mib.py against signals made here: a Bluetooth advertising packet, a Wi-Fi beacon at 1 Mbit/s and an LTE cell, each in noise and a little
beside its frequency, and streams with a sample missing."""
import struct
import sys
import zlib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench"))
import lte_mib as lte  # noqa: E402
import radio_samples as rs  # noqa: E402

rng = np.random.default_rng(3)


def noisy(x, rms, lead=800):
    x = np.concatenate([np.zeros(lead), x, np.zeros(lead)])
    return x + rms * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))


def bits_of(data):
    return [b >> k & 1 for b in data for k in range(8)]


# ---- Bluetooth: GFSK, 1 Mbit/s, 250 kHz up for a 1 ----
def bluetooth(mhz, damaged=False):
    body = bytes([0x42, 20]) + bytes(range(1, 21))
    bits = bits_of(body)
    bits += rs.crc24(bits)
    if damaged:
        bits[60] ^= 1
    air = [0, 1] * 4 + list(rs.ACCESS) + rs.whiten(bits, rs.CHANNEL[mhz]) + [0, 1]
    f = np.repeat(np.array(air) * 2.0 - 1, 16)
    g = np.exp(-0.5 * (np.arange(-24, 25) / 16 / 0.265) ** 2)
    f = np.convolve(f, g / g.sum(), "same") * 250e3 + 30e3
    x = 60 * np.exp(2j * np.pi * np.cumsum(f) / 16e6)
    return {"x": noisy(x * np.exp(-2j * np.pi * 4e6 / 16e6 * np.arange(len(x))), 6), "rate_hz": 16e6, "tuned_hz": mhz * 1e6, "center_hz": mhz * 1e6 + 4e6}


for mhz in rs.CHANNEL:
    assert rs.bluetooth(bluetooth(mhz))[:2] == ("ADV_NONCONN_IND", 20) and rs.bluetooth(bluetooth(mhz))[3]
    assert not rs.bluetooth(bluetooth(mhz, damaged=True))[3]
assert rs.bluetooth({"x": noisy(np.zeros(4000), 20), "rate_hz": 16e6, "tuned_hz": 2402e6, "center_hz": 2406e6}) is None


# ---- Wi-Fi: Barker code, differential phase ----
def beacon(damaged=False):
    frame = struct.pack("<BBH6s6s6sH", 0x80, 0, 0, b"\xff" * 6, b"\x02abcde", b"\x02abcde", 0) + struct.pack("<QHH", 123456789, 100, 1) + bytes(range(90))
    frame += struct.pack("<I", zlib.crc32(frame))
    head = bits_of(bytes([10, 0]) + struct.pack("<H", 8 * len(frame)))
    plain = [1] * 128 + list(rs.START) + head + rs.crc16(head) + bits_of(frame)
    if damaged:
        plain[300] ^= 1
    state, air = [1, 1, 0, 1, 1, 0, 0], []
    for b in plain:
        b ^= state[3] ^ state[6]
        state = [b] + state[:6]
        air.append(b)
    phase = np.cumsum(air) % 2 * 2.0 - 1
    chips = (phase[:, None] * rs.BARKER).ravel()
    x = np.repeat(chips, 16)[::11]  # 11 chips in 16 samples
    t = np.arange(len(x)) / 16e6
    return {"x": noisy(3 * x * np.exp(2j * np.pi * 60e3 * t), 1.2), "rate_hz": 16e6}


got = rs.wifi(beacon())
assert got["ok"] and got["kind"] == "beacon" and got["clock_us"] == 123456789 and got["interval"] == 100 and got["bytes"] == 130
assert not rs.wifi(beacon(damaged=True))["ok"]
assert rs.wifi({"x": noisy(np.zeros(40000), 1), "rate_hz": 16e6}) is None

# ---- A stream: whole, and with one sample missing in the middle ----
for rate in (250e3, 500e3):
    t = np.arange(int(2 * rate)) / rate
    x = 0.85 * np.exp(2j * np.pi * (50e3 - 130) * t) + 1.04 * (rng.standard_normal(len(t)) + 1j * rng.standard_normal(len(t)))
    d = {"x": x, "rate_hz": rate, "center_hz": 2239.95e6}
    jump, one = rs.turning(d)
    assert jump < one / 2 and abs(one - 360 * 50e3 / rate) < 1e-6
    d["x"] = np.delete(x, len(x) // 2 + 77)
    jump, one = rs.turning(d)
    assert one * 0.7 < jump < one * 1.3

# ---- Two blocks with a hole between them, as from an ESP32-C5. Then the same hole, counted wrong by one sample ----
for rate, bits in ((250e3, 8), (480e3, 4), (1.92e6, 1)):
    size, hole = int(0.1 * rate), 1234
    t = (np.arange(2 * size + hole) + 777) / rate
    x = 0.85 * np.exp(2j * np.pi * (50e3 - 0.4) * t) + 1.04 * (rng.standard_normal(len(t)) + 1j * rng.standard_normal(len(t)))
    if bits == 1:
        x = np.sign(x.real) + 1j * np.sign(x.imag)
    for wrong in (0, 1, -1):
        common = {"rate_hz": rate, "center_hz": 2783.95e6, "crystal_mhz": 48, "tick_mhz": 240}
        a, b = ({**common, "x": x[at:at + size], "first": int(first * 240e6 / rate) % 2 ** 32} for at, first in ((0, 4e9 * rate / 240e6), (size + hole, 4e9 * rate / 240e6 + size + hole + wrong)))
        off, one = rs.across(a, b)
        assert abs(off + wrong * one) < 3, (rate, wrong, off, one)

# ---- An LTE cell, recorded with 4 bits by a board whose crystal is 6 ppm too fast and whose receiver adds a constant part of its own: bursts of 30 ms with pauses between
# them, 10 dB below the noise, and a stream that only has the middle 500 kHz ----
from scipy.signal import resample_poly  # noqa: E402


def frame(number, ports, high, n):
    """Frame n of the cell, 19,200 samples: the middle 72 subcarriers with everything that a receiver needs to find it, and random data elsewhere."""
    qpsk = lambda shape: (rng.choice([-1, 1], shape) + 1j * rng.choice([-1, 1], shape)) / np.sqrt(2)  # noqa: E731
    grid = np.zeros((ports, 20, 7, 128), complex)
    grid[:, :, :, lte.MIDDLE] = qpsk((ports, 20, 7, 72)) / np.sqrt(ports)
    block = [1, 0, 0, 0, 1, 0] + [(high + n // 4) >> 7 - k & 1 for k in range(8)] + [0] * 10
    coded = np.array(lte.encode(block + [a ^ b for a, b in zip(lte.crc16(block), lte.MASK[ports])]))[lte.PLACES]
    air = 1 - 2 * (np.tile(coded, 16) ^ lte.gold(number, 1920))[480 * (n % 4):480 * (n % 4) + 480]
    d, done = ((air[0::2] + 1j * air[1::2]) / np.sqrt(2)), 0
    for l in range(4):
        k = lte.MIDDLE[np.flatnonzero((np.arange(72) % 3 != number % 3) | (l > 1))]
        grid[:, 1, l, lte.MIDDLE] = 0
        for a, b in zip(range(0, len(k), 2), range(done, done + len(k), 2)):
            first, second = (0, 1) if ports == 2 else ((0, 2), (1, 3))[b // 2 % 2]
            grid[first, 1, l, k[a]], grid[first, 1, l, k[a + 1]] = d[b] / np.sqrt(2), d[b + 1] / np.sqrt(2)
            grid[second, 1, l, k[a]], grid[second, 1, l, k[a + 1]] = -np.conj(d[b + 1]) / np.sqrt(2), np.conj(d[b]) / np.sqrt(2)
        done += len(k)
    for half in (0, 1):
        grid[:, 10 * half, 5:7, lte.MIDDLE] = 0
        grid[0, 10 * half, 6, lte.USED], grid[0, 10 * half, 5, lte.USED] = lte.pss(number % 3), lte.sss(number // 3, number % 3, half)
    cell = lte.Cell(None, number, 0, lte.HALF)
    for port in range(ports):
        for slot in range(20):
            for l in (0, 4) if port < 2 else (1,):
                k, v = cell.pilot(slot, l, port)
                grid[:, slot, l, lte.MIDDLE[k]] = 0
                grid[port, slot, l, lte.MIDDLE[k]] = v
    way = np.array([1, 0.8j, -0.9, 0.7 - 0.5j])[:ports, None] * np.exp(-2j * np.pi * lte.BINS * np.array([1.0, 1.4, 0.7, 1.2])[:ports, None] / 128)  # another path from each antenna
    x = np.fft.ifft((grid * way[:, None, None]).sum(0)) * np.sqrt(128)
    return np.concatenate([np.concatenate([s[-(10 if l == 0 else 9):], s]) for slot in x for l, s in enumerate(slot)])


for number, ports, rate, bursts, frames, noise in ((106, 4, 16e6 / 3, 12, 3, 3.2), (422, 2, 16e6 / 3, 1, 3, 1.0), (284, 4, 500e3, 1, 100, 2.2), (None, 2, 16e6 / 3, 1, 3, 1.0)):
    pieces, first, ppm, hz = [], None, 6.0, 2147.5e6
    size = 19200 * frames
    for k in range(bursts):
        start = 5000 + 600000 * k  # in samples of 1.92 MS/s, by the clock of the cell
        n, at = divmod(start, 19200)
        x = np.concatenate([frame(number, ports, 250, n + j) for j in range(frames + 1)])[at:] if number is not None else np.zeros(size, complex)
        x = np.interp(np.arange(size) / (1 + ppm * 1e-6), np.arange(len(x)), x)  # this crystal also makes the samples come faster
        x = x * np.exp(-2j * np.pi * ppm * 1e-6 * hz * (start + np.arange(size)) / 1.92e6) + noise * np.sqrt(0.5) * (rng.standard_normal(size) + 1j * rng.standard_normal(size))
        x = resample_poly(x, 25, 9 if rate > 5e6 else 96)
        x *= 1.5 / np.sqrt((np.abs(x) ** 2).mean() / 2)
        x += 1.5 * np.exp(1j * k)
        pieces.append((start / 1.92e6 * (1 + ppm * 1e-6), np.clip(np.floor(x.real), -8, 7) + 0.5 + 1j * (np.clip(np.floor(x.imag), -8, 7) + 0.5)))
        first = n if first is None else first
    got = lte.read(pieces, rate, hz)
    if number is None:
        assert "mib" not in got, got
        continue
    assert got["cell"] == number and got["antennas"] == ports and got["bandwidth_mhz"] == 15 and abs(got["ppm"] - ppm) < 0.1, got
    seconds = pieces[0][0] + got["frame_at_s"]
    assert (got["frame_number"] - 1000 - round(seconds * 100)) % 1024 == 0, (got, seconds)

print("radio_samples: all checks passed")
