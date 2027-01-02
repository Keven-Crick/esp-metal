# SPDX-License-Identifier: MIT OR Apache-2.0
"""bench/radio_samples.py and bench/lte_mib.py against signals made here: a Bluetooth advertising packet, a Wi-Fi beacon at 1 Mbit/s and an LTE cell, each in noise and a little
beside its frequency, and streams with a sample missing. Then whole runs, which must not give away which cell and which access points were on the air. All cell numbers, addresses
and names in here are made up."""
import hashlib
import json
import re
import struct
import subprocess
import sys
import tempfile
import types
import zlib
from pathlib import Path

import numpy as np

BENCH = Path(__file__).resolve().parents[2] / "bench"
sys.path.insert(0, str(BENCH))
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
def beacon(damaged=False, address=b"\x02abcde", clock_us=123456789, name=b"made up"):
    frame = struct.pack("<BBH6s6s6sH", 0x80, 0, 0, b"\xff" * 6, address, address, 0) + struct.pack("<QHH", clock_us, 100, 1) + bytes([0, len(name)]) + name + bytes(range(88 - len(name)))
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


PPM, HZ = 6.0, 2147.5e6


def near_cell(number, ports, rate, bursts, frames, noise):
    """[(when it began in s, samples)] from a board near this cell. None: there is no cell."""
    pieces, size = [], 19200 * frames
    for k in range(bursts):
        start = 5000 + 600000 * k  # in samples of 1.92 MS/s, by the clock of the cell
        n, at = divmod(start, 19200)
        x = np.concatenate([frame(number, ports, 250, n + j) for j in range(frames + 1)])[at:] if number is not None else np.zeros(size, complex)
        x = np.interp(np.arange(size) / (1 + PPM * 1e-6), np.arange(len(x)), x)  # this crystal also makes the samples come faster
        x = x * np.exp(-2j * np.pi * PPM * 1e-6 * HZ * (start + np.arange(size)) / 1.92e6) + noise * np.sqrt(0.5) * (rng.standard_normal(size) + 1j * rng.standard_normal(size))
        x = resample_poly(x, 25, 9 if rate > 5e6 else 96)
        x *= 1.5 / np.sqrt((np.abs(x) ** 2).mean() / 2)
        x += 1.5 * np.exp(1j * k)
        pieces.append((start / 1.92e6 * (1 + PPM * 1e-6), np.clip(np.floor(x.real), -8, 7) + 0.5 + 1j * (np.clip(np.floor(x.imag), -8, 7) + 0.5)))
    return pieces


for number, ports, rate, bursts, frames, noise in ((373, 4, 16e6 / 3, 12, 3, 3.2), (443, 2, 16e6 / 3, 1, 3, 1.0), (447, 4, 500e3, 1, 100, 2.2), (None, 2, 16e6 / 3, 1, 3, 1.0)):
    pieces = near_cell(number, ports, rate, bursts, frames, noise)
    found, got = lte.read(pieces, rate, HZ)
    if number is None:
        assert "mib" not in got, got
        continue
    assert found == number and got["antennas"] == ports and got["bandwidth_mhz"] == 15 and abs(got["ppm"] - PPM) < 0.1, (found, got)
    seconds = pieces[0][0] + got["frame_at_s"]
    assert (got["frame_number"] - 1000 - round(seconds * 100)) % 1024 == 0, (got, seconds)

# ---- Whole runs: what ends up on stdout or in a file must not say which cell and which access points these are ----
CELL, ACCESS_POINTS, NAMES = 443, (b"\x02\x5e\x10\xc4\x7a\x93", b"\x02\x5e\x10\x3b\xe9\xd6"), (b"Made Up Cafe", b"made-up-home")
SENDER = bytes(range(1, 7))  # of the Bluetooth packet


def short(data):
    return hashlib.sha256(data).hexdigest()[:6]


def gives_away(text):
    """All in this text that leads to a place: numbers, the second half of addresses in either order, names, and hashes of each, which anybody can look up."""
    plain = lambda s: re.sub("[^0-9a-z]", "", s.lower())  # noqa: E731
    signs = [short(str(CELL).encode()), *(plain(n.decode()) for n in NAMES), *(short(n) for n in NAMES)]
    for a in (*ACCESS_POINTS, SENDER):
        signs += [a[3:].hex(), a[2::-1].hex(), short(a), short(a.hex(":").encode())]
    return re.findall(rf"(?<![\d.]){CELL}(?!\.?\d)", text) + [s for s in signs if s in plain(text)]


def sent(name, d, khz, first):
    """A recording as a board sends it, with 4 bits: a line of text, then frames."""
    i, q = (np.clip(np.floor(v), -8, 7).astype(int) & 15 for v in (d["x"].real, d["x"].imag))
    data = (i | q << 4).astype(np.uint8).tobytes()
    out = [f"DATA {name} rate={int(d['rate_hz'])} bits=4 bytes={len(data)} khz={khz} if_hz={d.get('if_hz', 0)} mirrored=0 gain=40 antenna=1 first={first}\r\n".encode()]
    for k in range(0, len(data), 2240):
        part = data[k:k + 2240]
        head = struct.pack("<6I", 0x314D4245, 0x00020401, k // 2240, 0, 2 * len(part), len(part))
        out += [head, struct.pack("<I", rs.crc32c(head + part)), part]
    return b"".join(out)


def call(tool, *options):
    did = subprocess.run([sys.executable, "-B", BENCH / tool, *options], capture_output=True, text=True)
    assert did.returncode == 0, (tool, did.stdout, did.stderr)
    return did


(_, x), = near_cell(CELL, 2, 16e6 / 3, 1, 3, 1.0)
packet = bluetooth(2402)
raw = sent("take", {"x": x, "rate_hz": 16e6 / 3}, 2147500, 7000) + sent("packet", {"x": packet["x"] / 10, "rate_hz": 16e6, "if_hz": -4000000}, 2402000, 900000)
for k in range(4):  # one after the other, and each access point again after 102.4 ms
    raw += sent("beacon", beacon(address=ACCESS_POINTS[k % 2], clock_us=5000000 * (k % 2) + 102400 * (k // 2), name=NAMES[k % 2]), 2437000, 2000000 + 400000 * (k % 2) + 1638400 * (k // 2))

with tempfile.TemporaryDirectory() as folder:
    run, seen = Path(folder) / "RUN.raw", []
    run.write_bytes(raw)
    for more in ([], ["--local-ids"]):
        out = Path(folder) / f"saved{len(more)}"
        report = call("radio_samples.py", run, "--save", out, *more)
        cell = call("lte_mib.py", *out.glob("*_take_*"), "--rate", "5333333.33", "--freq", str(HZ), *more)
        seen.append(("\n".join([report.stdout, cell.stdout, (out / "index.json").read_text(), *sorted(f.name for f in out.iterdir())]), report.stderr, cell.stderr))
(shown, *errors), (shown_too, legend, number) = seen
assert not gives_away("\n".join([shown, *errors])), (gives_away("\n".join([shown, *errors])), shown, errors)
for text in (". LTE 1, 15 MHz wide, 2 antennas", "1 with the right checksum from 1 senders", "4 of them beacons, from 2 access points", " AP 1: 2 beacons", " AP 2: 2 beacons", '"mib": '):
    assert text in shown, (text, shown)  # everything was decoded
assert shown_too == shown  # --local-ids changes nothing but stderr
assert f"LTE 1 is cell {CELL} at 2147.5 MHz\nAP 1 is {short(ACCESS_POINTS[0])}\nAP 2 is {short(ACCESS_POINTS[1])}\n" in legend and len(gives_away(legend)) == 3, legend
assert f"This is cell {CELL}\n" in number, number

# ---- The access points that a PC hears beside a run of bench/beacon_run.py ----
sys.modules.setdefault("serial", types.ModuleType("serial"))  # only a board needs it
import beacon_run  # noqa: E402

heard = "".join(f"BSS {a.hex(':')}(on wlan0)\n\tlast seen: 5321.480s [boottime]\n\tTSF: 5000000 usec (0d, 00:00:05)\n\tfreq: 2437\n\tbeacon interval: 100 TUs\n\tsignal: -41.00 dBm\n\tSSID: {n.decode()}\n"
                for a, n in zip(ACCESS_POINTS, NAMES))
beacon_run.subprocess = types.SimpleNamespace(run=lambda *_, **__: types.SimpleNamespace(returncode=0, stdout=heard))
kept = json.dumps(beacon_run.passive_scan("wlan0"))
assert len(gives_away(heard)) == 4 and kept.count('"ap"') == 2 and not gives_away(kept), kept

print("radio_samples: all checks passed")
