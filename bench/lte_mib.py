#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Finds an LTE cell in recordings and reads what it broadcasts about itself: the Master Information Block.

  lte_mib.py RECORDING.cf32 --rate 5333333.33 --freq 2120e6        complex64, tuned to the cell's carrier, 10 ms or longer. radio_samples.py --save makes such files

Several short recordings count as one long one if it is known when each began. Then a cell far below the noise can still be read: everything that repeats is added up, and the
frame number, the only thing in the block that changes, is tried out.

Written from the 3GPP standards TS 36.211 (signals), 36.212 (coding) and 36.331 (contents). It reads nothing but this block, which is meant for everybody. "chance" is how likely
noise would have given any result at all: 16 bits of checksum and 4 that are always 0 have to be right, and with more than one block also the 8 bits of the frame number.

The number of the cell is not in the result, because public maps say where each one stands. --local-ids shows it on stderr. Keep that to yourself, and the recording too: anybody
can read the number from it."""
import argparse
import json
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy import fft
from scipy.ndimage import uniform_filter1d
from scipy.signal import resample_poly

FS = 1.92e6       # 128 points for each symbol
HALF = 9600       # 5 ms
ROOTS = (25, 29, 34)
USED = np.r_[-31:0, 1:32]
MIDDLE = np.r_[-36:0, 1:37]  # the 6 resource blocks that every cell has
BINS = np.fft.fftfreq(128) * 128
BANDWIDTH = (1.4, 3, 5, 10, 15, 20)
UP_DOWN = {5333333: (9, 25), 16000000: (3, 25), 8000000: (6, 25), 1920000: (1, 1), 500000: (96, 25)}
BLOCK = 4096      # for fast transforms


def pss(part):
    n = np.arange(62)
    k = n + (n >= 31)
    return np.exp(-1j * np.pi * ROOTS[part] * k * (k + 1) / 63)


@lru_cache(8192)
def gold(start, length):
    n = length + 1600
    a, b = np.zeros(n + 31, int), np.zeros(n + 31, int)
    a[0] = 1
    b[:31] = [start >> k & 1 for k in range(31)]
    for k in range(n):
        a[k + 31] = a[k + 3] ^ a[k]
        b[k + 31] = b[k + 3] ^ b[k + 2] ^ b[k + 1] ^ b[k]
    return a[1600:n] ^ b[1600:n]


def shift_register(taps):
    x = [0, 0, 0, 0, 1]
    for k in range(26):
        x.append(sum(x[k + t] for t in taps) % 2)
    return 1 - 2 * np.array(x)


S, C, Z = shift_register((0, 2)), shift_register((0, 3)), shift_register((0, 1, 2, 4))


def sss(group, part, second):
    """second: of the two in a frame."""
    q = group // 30
    q = (group + q * (q + 1) // 2) // 30
    m = group + q * (q + 1) // 2
    m0 = m % 31
    m1 = (m0 + m // 31 + 1) % 31
    n = np.arange(31)
    c0, c1 = C[(n + part) % 31], C[(n + part + 3) % 31]
    a, b = (m1, m0) if second else (m0, m1)
    d = np.empty(62)
    d[0::2] = S[(n + a) % 31] * c0
    d[1::2] = S[(n + b) % 31] * c1 * Z[(n + a % 8) % 31]
    return d


class Air:
    """One or more recordings on one clock. Times count in samples of 1.92 MS/s by the clock of the board, from the start of the first recording."""

    def __init__(self, pieces, rate):
        up, down = UP_DOWN[round(rate)]
        self.start, self.x = [], []
        for seconds, x in sorted(pieces, key=lambda p: p[0]):
            x = np.asarray(x, np.complex64)
            n = int(rate * 1e-3)  # a receiver's own constant part, which wanders a little. It lies in the middle, where a cell sends nothing
            x = x - (uniform_filter1d(x.real, n) + 1j * uniform_filter1d(x.imag, n))
            self.start.append((seconds - min(p[0] for p in pieces)) * FS)
            self.x.append(resample_poly(x, up, down).astype(np.complex64) if down > 1 else x)
        size = np.sqrt(np.mean([np.mean(np.abs(x) ** 2) for x in self.x]))
        self.x = [x / size for x in self.x]

    def turn(self, hz):
        self.x = [(x * np.exp(-2j * np.pi * hz / FS * (start + np.arange(len(x))))).astype(np.complex64) for start, x in zip(self.start, self.x)]

    def symbol(self, t, early=3):
        """Subcarriers of the symbol whose useful part begins at this time, or None. It is taken a little early, because the guard interval is there for that."""
        k = int(np.searchsorted(self.start, t, "right")) - 1
        if k < 0:
            return None
        at = t - self.start[k]
        first = int(round(at)) - early
        if first < 0 or first + 128 > len(self.x[k]):
            return None
        return np.fft.fft(self.x[k][first:first + 128]) * np.exp(2j * np.pi * BINS * (at - first) / 128) / np.sqrt(128)

    def every(self, period, at, width):
        """Each k for which a part of this width, that repeats with this period, is in a recording."""
        for start, x in zip(self.start, self.x):
            yield from range(int(np.ceil((start - at) / period)), int((start + len(x) - at - width) // period) + 1)


def find(air, rf_hz):
    """The strongest synchronisation signal of each of the three kinds, the best one first: (times the median, kind, offset in Hz, time in the 5 ms). Frequency and clock of the
    board come from one crystal, so where the frequency is off, the 5 ms are as well. 1 kHz makes them drift by about a sample in a second. So each half second is added up by
    itself, and then these sums are moved against each other."""
    spectra = []
    for x in air.x:
        n = -(-(len(x) - 127) // (BLOCK - 127))
        parts = np.lib.stride_tricks.sliding_window_view(np.r_[x, np.zeros(n * (BLOCK - 127) + 127 - len(x), x.dtype)], BLOCK)[::BLOCK - 127]
        total = np.cumsum(np.r_[0, np.abs(x) ** 2])
        spectra.append((fft.fft(parts, axis=1), total[128:] - total[:-128]))
    found = []
    for part in range(3):
        bins = np.zeros(128, complex)
        bins[USED] = pss(part)
        p = np.fft.ifft(bins)
        p /= np.sqrt((np.abs(p) ** 2).sum())
        best = (0.0,)
        for offset in np.arange(-30e3, 30.1e3, 2.5e3):
            shape = fft.fft(np.conj(p * np.exp(2j * np.pi * offset / FS * np.arange(128)))[::-1].astype(np.complex64), BLOCK)
            period, sums = HALF * (1 - offset / rf_hz), {}
            for start, (spectrum, power) in zip(air.start, spectra):
                c = np.abs(fft.ifft(spectrum * shape, axis=1)[:, 127:].ravel()[:len(power)]) ** 2 / power
                for k in range(int(start // period), int((start + len(c)) // period) + 1):
                    low = int(round(k * period - start))
                    a, b = max(low, 0), min(low + HALF, len(c))
                    if b > a:
                        total, count = sums.setdefault(k // 100, np.zeros((2, HALF)))
                        total[a - low:b - low] += c[a:b]
                        count[a - low:b - low] += 1
            for more in np.arange(-1250, 1250, 250.0) if len(sums) > 1 else (0.0,):
                total, count = sum(np.roll(v, round((100 * k + 50) * HALF * more / rf_hz), 1) for k, v in sums.items())
                s = total / np.maximum(count, 1)
                at = int(s.argmax())
                if s[at] / np.median(s) > best[0]:
                    best = float(s[at] / np.median(s)), part, float(offset + more), at
        found.append(best)
    return sorted(found, reverse=True)


def cell_number(air, part, at, period):
    """From the second synchronisation signal, one symbol before the first. Returns (number, is an odd one the first of its frame?, score of the best, of the next)."""
    score = np.zeros((168, 2))
    table = np.array([[sss(g, part, h) for h in (0, 1)] for g in range(168)])
    for k in air.every(period, at - 140, 270):
        first, second = air.symbol(k * period + at), air.symbol(k * period + at - 137)
        if first is None or second is None:
            continue
        h = np.convolve(first[USED] * np.conj(pss(part)), np.ones(15) / 15, "same")
        v = second[USED] * np.conj(h)
        for half in (0, 1):
            score[:, half] += (table[:, (half + k) % 2] * v).sum(1).real
    flat = score.ravel() / score.std()
    order = np.argsort(-flat)
    group, half = divmod(int(order[0]), 2)
    return 3 * group + part, bool(half), float(flat[order[0]]), float(flat[order[1]])


class Cell:
    def __init__(self, air, number, frame_at, period):
        self.air, self.number, self.frame_at, self.slot = air, number, frame_at, period / 10  # when a frame begins, and how long a slot is
        self.pilots, self.seen = {}, {}

    def symbol(self, s, l):
        """The middle 72 subcarriers of symbol l in slot s, counted from the first frame on."""
        if (s, l) not in self.seen:
            v = self.air.symbol(self.frame_at + self.slot * (s + (10 + 137 * l) / 960))
            self.seen[s, l] = None if v is None else v[MIDDLE]
        return self.seen[s, l]

    def pilot(self, slot, l, port):
        """Where in them the reference signals of this port are, and what they are."""
        v = {(0, 0): 0, (0, 4): 3, (1, 0): 3, (1, 4): 0}.get((port, l), 3 * (slot % 2) + (3 if port == 3 else 0)) % 6
        k = 6 * np.arange(12) + (v + self.number) % 6
        key = slot, l
        if key not in self.pilots:
            c = gold(1024 * (7 * (slot + 1) + l + 1) * (2 * self.number + 1) + 2 * self.number + 1, 440)
            self.pilots[key] = ((1 - 2 * c[0::2]) + 1j * (1 - 2 * c[1::2])) / np.sqrt(2)
        return k, self.pilots[key][104:116]

    def offset(self):
        """What is left of the frequency error, from how the reference signals turn within 0.5 ms. That leaves multiples of 2 kHz open. How they turn inside of a slot decides."""
        h = {}
        for s in self.air.every(self.slot, self.frame_at, 960):
            for l in (0, 4):
                v, (k, r) = self.symbol(s, l), self.pilot(s % 20, l, 0)
                if v is not None:
                    h[s, l] = v[k] * np.conj(r)
        turn = sum((h[s + 1, l] * np.conj(h[s, l])).sum() for s, l in h if (s + 1, l) in h)
        inside = sum((h[s, 4] * np.conj(h[s, 0])).sum() for s, l in h if l == 0 and (s, 4) in h)
        delay = np.angle(sum((v[1:] * np.conj(v[:-1])).sum() for v in h.values())) / 6  # from one subcarrier to the next
        apart = self.pilot(0, 4, 0)[0][0] - self.pilot(0, 0, 0)[0][0]
        left = np.angle(turn) / 2 / np.pi / 0.5e-3
        return float(max((left + 2000 * n for n in (-1, 0, 1)), key=lambda f: (inside * np.exp(-1j * (2 * np.pi * f * 548 / FS + delay * apart))).real))

    def channel(self, slot, port, reach):
        """Of one port for the middle 72 subcarriers, averaged over this many slots on both sides."""
        total, count = np.zeros(72, complex), np.zeros(72)
        for s in range(slot - reach, slot + reach + 1):
            for l in (0, 4) if port < 2 else (1,):
                v = self.symbol(s, l)
                if v is not None:
                    k, r = self.pilot(s % 20, l, port)
                    total[k] += v[k] * np.conj(r)
                    count[k] += 1
        k = np.flatnonzero(count)
        h = total[k] / count[k]
        delay = np.angle((h[1:] * np.conj(h[:-1])).sum()) / (k[1] - k[0])
        near = np.exp(-0.5 * ((np.arange(72)[:, None] - k) / 9.0) ** 2)
        return (near @ (h * np.exp(-1j * delay * k))) / near.sum(1) * np.exp(1j * delay * np.arange(72))

    def broadcast(self, frame, ports, reach):
        """480 soft bits of one frame, still scrambled, or None. Positive: 0."""
        slot = 20 * frame + 1
        v = [self.symbol(slot, l) for l in range(4)]
        if any(a is None for a in v):
            return None
        keep = [np.flatnonzero((np.arange(72) % 3 != self.number % 3) | (l > 1)) for l in range(4)]  # as if there were four antennas, always
        y, at = np.concatenate([a[k] for a, k in zip(v, keep)]), np.concatenate(keep)
        h = [self.channel(slot, p, reach)[at] for p in range(ports)]
        if ports == 1:
            d = y * np.conj(h[0])
        else:
            d = np.empty(240, complex)
            for a, b, first in ((h[0], h[1], 0),) if ports == 2 else ((h[0], h[2], 0), (h[1], h[3], 2)):
                k = np.arange(first, 240, 2 if ports == 2 else 4)
                d[k] = np.conj(a[k]) * y[k] + b[k] * np.conj(y[k + 1])
                d[k + 1] = np.conj(a[k]) * y[k + 1] - b[k] * np.conj(y[k])
        return np.column_stack([d.real, d.imag]).ravel()


ORDER = (1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31, 0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30)
PLACES = np.array([3 * (r * 32 + c - 24) + stream for stream in range(3) for c in ORDER for r in range(2) if r * 32 + c >= 24])  # in the coded bits, for 120 in a row on the air


def coder(state, bit):
    """Constraint length 7, 133 171 165 octal. state: the last 6 bits, the newest highest."""
    w = bit << 6 | state
    return [bin(w & g).count("1") & 1 for g in (0o133, 0o171, 0o165)], w >> 1


def encode(bits):
    """120 coded bits from 40. The coder begins in the state in which it will end."""
    state, out = sum(b << k for k, b in enumerate(bits[-6:])), []
    for b in bits:
        three, state = coder(state, b)
        out += three
    return out


FROM = np.array([[s for s in range(64) for b in (0, 1) if coder(s, b)[1] == n] for n in range(64)]).T  # the two states from which each state can come
SIGN = 1 - 2 * np.array([[coder(s, n >> 5)[0] for n, s in enumerate(row)] for row in FROM], np.float32)


def viterbi(soft):
    """40 bits for each row of 120 soft ones. Going round three times finds the state in which the coder began."""
    soft = soft.reshape(-1, 40, 3).astype(np.float32)
    rows, score, back = np.arange(len(soft)), np.zeros((len(soft), 64), np.float32), []
    for k in range(120):
        a, b = (score[:, f] + soft[:, k % 40] @ g.T for f, g in zip(FROM, SIGN))
        back.append(b > a)
        score = np.maximum(a, b)
    state, bits = score.argmax(1), np.empty((len(soft), 120), int)
    for k in range(119, -1, -1):
        bits[:, k] = state >> 5
        state = FROM[back[k][rows, state].astype(int), state]
    return bits[:, 40:80]


def crc16(bits):
    c = 0
    for b in bits:
        c = (c << 1 ^ (0x1021 if (c >> 15 ^ b) & 1 else 0)) & 0xFFFF
    return [c >> 15 - k & 1 for k in range(16)]


def number_bits(high):
    return [0] * 6 + [high >> 7 - k & 1 for k in range(8)] + [0] * 10


MASK = {1: [0] * 16, 2: [1] * 16, 4: [0, 1] * 8}
FLIPS = 1.0 - 2 * np.array([encode(number_bits(d) + crc16(number_bits(d))) for d in range(256)])  # what a change in the frame number does to the 120 coded bits


def decode(soft, number, ports):
    """soft: {frame: 480 soft bits}. Returns (24 bits, number of the first frame, tries) or (None, None, tries)."""
    scramble, tries = 1 - 2 * gold(number, 1920), 0
    for phase in range(4):  # which of the four frames that share one block the first one is
        blocks = {}
        for f, b in soft.items():
            m, q = divmod(f + phase, 4)
            np.add.at(blocks.setdefault(m, np.zeros(120)), np.tile(PLACES, 4), b * scramble[480 * q:480 * q + 480])
        m = np.array(sorted(blocks))
        sums = np.array([blocks[k] for k in m])
        high = np.arange(256) if len(m) > 1 else np.zeros(1, int)
        bits = viterbi(np.array([(sums * FLIPS[(h + m - m[0]) % 256 ^ h]).sum(0) for h in high]))
        tries += len(high)
        for h, b in zip(high, bits):
            own = int(sum(v << 7 - k for k, v in enumerate(b[6:14])))
            if (len(m) > 1 and own != h) or b[20:24].any() or b[0] * 4 + b[1] * 2 + b[2] > 5:
                continue
            if [a ^ c for a, c in zip(crc16(b[:24].tolist()), MASK[ports])] == b[24:].tolist():
                return b[:24].tolist(), (own * 4 + min(soft) + phase - 4 * int(m[0])) % 1024, tries
    return None, None, tries


def read(pieces, rate, rf_hz):
    """pieces: [(when it began in s, samples)], all with one tuning. Returns the number of the cell, and as a dict everything else that was found. "mib" is only in it if the checksum
    is right. The number stays outside, so that nobody writes it down together with the rest by mistake."""
    air = Air(pieces, rate)
    first, tries = None, 0
    for times, part, offset, at in find(air, rf_hz):
        out = {"times_median": round(times, 1), "offset_hz": offset}
        air.turn(offset)
        period = HALF * (1 - offset / rf_hz)
        number, second, score, next_ = cell_number(air, part, at, period)
        out.update(cell_score=round(score, 1), next_score=round(next_, 1))
        for _ in range(3):
            cell = Cell(air, number, at - 832 - (HALF if second else 0), period)
            left = cell.offset()
            air.turn(left)
            offset += left
            period = HALF * (1 - offset / rf_hz)
        cell = Cell(air, number, cell.frame_at, period)
        out.update(offset_hz=round(offset, 1), ppm=round(-offset / rf_hz * 1e6, 3))
        for ports in (4, 2, 1):
            for reach in (12, 3):
                soft = {f: b for f in air.every(20 * cell.slot, cell.frame_at + cell.slot, 4.3 * cell.slot / 7) if (b := cell.broadcast(f, ports, reach)) is not None}
                if not soft:
                    continue
                bits, frame, more = decode(soft, number, ports)
                tries += more
                if bits:
                    out.update(mib="".join(map(str, bits)), bandwidth_mhz=BANDWIDTH[bits[0] * 4 + bits[1] * 2 + bits[2]], antennas=ports, frame_number=frame, frames_used=len(soft), tries=tries,
                               chance=float(f"{tries / 2 ** (28 if more > 4 else 20):.0e}"), frame_at_s=round(float(cell.frame_at + 20 * cell.slot * min(soft)) / FS, 6))
                    return number, out
        air.turn(-offset)
        first = first or (number, out)
    first[1]["tries"] = tries
    return first


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("recording", type=Path)
    p.add_argument("--rate", type=float, required=True)
    p.add_argument("--freq", type=float, required=True, help="where it was tuned to, in Hz")
    p.add_argument("--local-ids", action="store_true", help="also show the number of the cell, on stderr")
    a = p.parse_args()
    number, got = read([(0.0, np.fromfile(a.recording, np.complex64))], a.rate, a.freq)
    print(json.dumps(got))
    if a.local_ids:
        print(f"This is cell {number}" + ("" if "mib" in got else ", if there is one at all"), file=sys.stderr)
    return 0 if "mib" in got else 1


if __name__ == "__main__":
    sys.exit(main())
