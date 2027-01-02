#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Takes apart what bench/firmware/radio_samples_main.c has sent from an ESP32-S3 or ESP32-C6, or radio_c5_main.c from an ESP32-C5.

  radio_samples.py RUN.raw              a report
  radio_samples.py RUN.raw --check      no report on signals from outside. Exit code 1 if a frame is broken, a rate is wrong or a stream has a gap
  radio_samples.py RUN.raw --save DIR   also every recording as complex64, the right way round, with its properties in index.json
  radio_samples.py RUN.raw --local-ids  also says on stderr which cell and which access point each name in the report stands for

How it knows that a rate is right and no sample is missing: PLL and samples of the board come from the same crystal, of 40 MHz or 48 on the ESP32-C5, and a harmonic of that crystal is in the
recordings. So that line has to be exactly where the tuning puts it, and has to turn by the same angle from each sample to the next. If a stream comes in blocks with holes
between them, as on the ESP32-C5, it also has to go on after a hole as if it had turned all the time.

Only what devices send to everybody is decoded: Bluetooth advertising, the beacons of Wi-Fi access points and the first block that LTE cells broadcast. Addresses and network names
are not shown. Cells and access points are only called LTE 1 or AP 1, because public maps say where each one stands. --local-ids shows the number of each cell, and the first six
digits of the SHA-256 of each access point's address. That is for you alone, and so are RUN.raw and the files from --save: everything that was on the air is still in them."""
import argparse
import hashlib
import json
import os
import re
import struct
import sys
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

import lte_mib


def harmonic_hz(d):
    """Where the nearest harmonic of the crystal lies in a recording."""
    crystal = d.get("crystal_mhz", 40) * 1e6
    return round(d["center_hz"] / crystal) * crystal - d["center_hz"]


def crc_table(poly):
    table = []
    for b in range(256):
        for _ in range(8):
            b = b >> 1 ^ (poly if b & 1 else 0)
        table.append(b)
    return table


CRC32C = crc_table(0x82F63B78)


def crc32c(data):
    c = 0xFFFFFFFF
    for b in data:
        c = CRC32C[(c ^ b) & 255] ^ c >> 8
    return c ^ 0xFFFFFFFF


def recordings(raw):
    """Every DATA line with its samples, the right way round. center_hz is the radio frequency that is at 0 Hz in them."""
    out = []
    for m in re.finditer(rb"DATA (\w+)((?: \w+=-?\d+)+)\r?\n", raw):
        d = {k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", m[2].decode())}
        d["name"], at, got, numbers, faults = m[1].decode(), m.end(), [], [], 0
        size = 0
        while size < d["bytes"]:
            head = raw[at:at + 28]
            if len(head) < 28 or head[:4] != b"EBM1":
                faults += 1
                break
            number, length, crc = struct.unpack_from("<I", head, 8)[0], *struct.unpack_from("<II", head, 20)
            payload = raw[at + 28:at + 28 + length]
            faults += len(payload) != length or crc32c(head[:24] + payload) != crc
            got.append(payload)
            numbers.append(number)
            at += 28 + length
            size += length
        b = np.frombuffer(b"".join(got), np.uint8)
        if d["bits"] == 8:
            v = b.astype(np.float32) - 127.5
            x = v[0::2][:len(v) // 2] + 1j * v[1::2]
        elif d["bits"] == 1:
            v = 1 - 2 * np.unpackbits(b, bitorder="little").astype(np.float32)
            x = v[0::2] + 1j * v[1::2]
        else:
            cut = 0.5 if d["rate"] > 2000000 else 0.0  # a burst cuts the rest off, a stream rounds
            x = (((b & 15) ^ 8).astype(np.float32) - 8 + cut) + 1j * (((b >> 4) ^ 8).astype(np.float32) - 8 + cut)
        tuned = d["khz"] * 1e3
        d.update(faults=faults + sum(b - a != 1 for a, b in zip(numbers, numbers[1:])), tuned_hz=tuned,
                 center_hz=tuned + d["if_hz"] if d["mirrored"] else tuned - d["if_hz"], rate_hz=16e6 / 3 if d["rate"] == 5333333 else float(d["rate"]),
                 x=np.conj(x) if d["mirrored"] else x, after=at)
        out.append(d)
    return out


def spectrum(x, n=1024):
    w = np.hanning(n)
    k = max(1, 2 * len(x) // n - 1)
    s = sum(np.abs(np.fft.fftshift(np.fft.fft(w * x[i * n // 2:i * n // 2 + n]))) ** 2 for i in range(k))
    return s / k / (w ** 2).sum()


def line_offset(d):
    """How far the crystal's line is from where it should be, in bins, and how many dB above its surroundings."""
    n = min(len(d["x"]), 65536)
    f = harmonic_hz(d)
    s = np.abs(np.fft.fft(d["x"][:n] * np.hanning(n))) ** 2
    at = f / d["rate_hz"] * n
    near = s[(np.arange(-200, 201) + round(at)) % n]
    return int(near.argmax()) - 200 + round(at) - at, 10 * np.log10(near.max() / np.median(near))


def turning(d, block_s=4e-3):
    """The phase of the line, averaged over blocks of 4 ms. Returns its largest step in degrees, without the steady part, and what one missing sample would be. The steps of
    the PLL put the line up to 300 Hz beside the round value, so its real place is looked up first."""
    f = harmonic_hz(d)
    t = np.arange(len(d["x"])) / d["rate_hz"]
    x = d["x"] * np.exp(-2j * np.pi * f * t)
    part = x[:min(len(x), 1 << 18)]
    size = 1 << 20
    s = np.abs(np.fft.fft(part, size))
    near = int(400 * size / d["rate_hz"])
    off = int(np.argmax(np.r_[s[-near:], s[:near]])) - near
    x = x * np.exp(-2j * np.pi * off * d["rate_hz"] / size * t)
    n = int(d["rate_hz"] * block_s)
    phase = np.unwrap(np.angle(x[:len(x) // n * n].reshape(-1, n).mean(1)))
    step = phase[2:] - phase[:-2]  # over two blocks, so that a jump inside of one counts in full
    return np.degrees(np.abs(step - np.median(step)).max()), 360 * abs(f) / d["rate_hz"]


def across(a, b):
    """How far the phase of the line in block b is from where block a leads to, in degrees, and how far it would be if the hole between them had one sample more or less."""
    f, rate = harmonic_hz(a), a["rate_hz"]
    later = (b["first"] - a["first"]) % (1 << 32) * rate / (b["tick_mhz"] * 1e6)  # in samples
    n = int(rate * 2e-3)
    t, phase = [], []
    for d, start in ((a, 0.0), (b, later)):
        at = start + np.arange(len(d["x"]) // n * n)
        x = (d["x"][:len(at)] * np.exp(-2j * np.pi * f / rate * at)).reshape(-1, n).mean(1)
        t.append(at.reshape(-1, n).mean(1))
        phase.append(np.unwrap(np.angle(x)))
    slope = sum(((u - u.mean()) * (p - p.mean())).sum() for u, p in zip(t, phase)) / sum(((u - u.mean()) ** 2).sum() for u in t)
    jump = phase[1].mean() - phase[0].mean() - slope * (t[1].mean() - t[0].mean())
    return np.degrees(np.angle(np.exp(1j * jump))), 360 * abs(f) / rate


# ---- Bluetooth Low Energy, by the Core Specification, volume 6, part B ----

CHANNEL = {2402: 37, 2426: 38, 2480: 39}
ACCESS = np.array([0x8E89BED6 >> k & 1 for k in range(32)])
KINDS = ("ADV_IND", "ADV_DIRECT_IND", "ADV_NONCONN_IND", "SCAN_REQ", "SCAN_RSP", "CONNECT_IND", "ADV_SCAN_IND", "ADV_EXT_IND")


def crc24(bits):
    c = 0x555555
    for b in bits:
        c = c << 1 ^ (0x00065B if (c >> 23 ^ b) & 1 else 0)
        c &= 0xFFFFFF
    return [c >> 23 - k & 1 for k in range(24)]


def whiten(bits, channel):
    s = [1] + [channel >> 5 - k & 1 for k in range(6)]
    out = []
    for b in bits:
        out.append(b ^ s[6])
        s = [s[6], s[0], s[1], s[2], s[3] ^ s[6], s[4], s[5]]
    return out


def bluetooth(d):
    """(kind, length, name for the sender, CRC right) of the first advertising packet in this recording, or None."""
    channel_hz = min(CHANNEL, key=lambda m: abs(m * 1e6 - d["tuned_hz"])) * 1e6
    each = round(d["rate_hz"] / 1e6)
    x = d["x"] * np.exp(-2j * np.pi * (channel_hz - d["center_hz"]) / d["rate_hz"] * np.arange(len(d["x"])))
    n = np.arange(-2 * each, 2 * each + 1)
    h = np.sinc(n * 1.3 / each) * np.hamming(len(n))
    x = np.convolve(x, h / h.sum(), "same")
    turn = np.angle(x[1:] * np.conj(x[:-1]))
    f = np.convolve(turn, np.ones(each), "valid")
    best = None
    for shift in range(each):
        v = f[shift::each]
        if len(v) < 80:
            continue
        views = np.lib.stride_tricks.sliding_window_view(v, 32)
        middle = (views.max(1) + views.min(1)) / 2
        right = ((views > middle[:, None]) == ACCESS).sum(1)
        k = int(right.argmax())
        if right[k] >= 30 and (best is None or (right[k], -abs(shift - each // 2)) > best[0]):
            best = (right[k], -abs(shift - each // 2)), shift, k, middle[k]
    if best is None:
        return None
    seen = None
    for shift in sorted(range(each), key=lambda s: min((s - best[1]) % each, (best[1] - s) % each)):
        start = best[1] + best[2] * each
        start += (shift - best[1] + each // 2) % each - each // 2
        v = f[max(start, 0)::each][32:]
        bits = whiten([int(a > best[3]) for a in v], CHANNEL[round(channel_hz / 1e6)])
        if len(bits) < 16:
            continue
        size = sum(bits[8 + k] << k for k in range(8))
        end = 16 + 8 * size
        if len(bits) < end + 24:
            continue
        kind = sum(bits[k] << k for k in range(4))
        ok = crc24(bits[:end]) == bits[end:end + 24]
        who = hashlib.sha256(bytes(sum(bits[16 + 8 * n + k] << k for k in range(8)) for n in range(6))).hexdigest()[:6]
        if ok:
            return (KINDS[kind] if kind < len(KINDS) else str(kind)), size, who, True
        seen = seen or ((KINDS[kind] if kind < len(KINDS) else str(kind)), size, who, False)
    return seen


# ---- Wi-Fi at 1 Mbit/s, by IEEE 802.11, clause 15: each bit is a code of 11 chips, and the phase from one to the next carries it ----

BARKER = np.array([1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1])
START = np.array([0xF3A0 >> k & 1 for k in range(16)])


def crc16(bits):
    c = 0xFFFF
    for b in bits:
        c = (c << 1 ^ (0x1021 if (c >> 15 ^ b) & 1 else 0)) & 0xFFFF
    return [(c ^ 0xFFFF) >> 15 - k & 1 for k in range(16)]


def number(bits):
    return sum(int(b) << k for k, b in enumerate(bits))


def wifi(d):
    """What a frame at 1 Mbit/s says: dict, or None if there is none. ok: its checksum of 32 bits is right."""
    from scipy.signal import resample_poly
    x = resample_poly(d["x"], 11, 8)  # 22 MS/s, two for each chip
    c = np.convolve(x, np.repeat(BARKER, 2)[::-1], "valid")
    c = c[:len(c) // 22 * 22].reshape(-1, 22)
    best = None
    for phase in np.argsort(-(np.abs(c) ** 2).sum(0))[:3]:
        v = c[:, phase]
        step = v[1:] * np.conj(v[:-1])
        step = step * np.exp(-0.5j * np.angle((step ** 2).sum()))
        for flip in (0, 1):
            b = (step.real < 0).astype(int) ^ flip
            plain = b.copy()
            plain[7:] ^= b[3:-4] ^ b[:-7]
            for at in np.flatnonzero((np.lib.stride_tricks.sliding_window_view(plain, 16) == START).all(1)) + 16:
                head = plain[at:at + 48]
                if len(head) < 48 or crc16(head[:32]) != list(head[32:]):
                    continue
                size = number(head[16:32]) // 8
                body = plain[at + 48:at + 48 + 8 * size]
                frame = bytes(number(body[k:k + 8]) for k in range(0, len(body) // 8 * 8, 8))
                got = {"rate": number(head[:8]) / 10, "bytes": size, "ok": False, "at": (int(at) + 48) / 1e6}
                if head[:8].tolist() == [0, 1, 0, 1, 0, 0, 0, 0] and len(frame) == size and size > 28:
                    got["ok"] = zlib.crc32(frame[:-4]) == struct.unpack("<I", frame[-4:])[0]
                    got["kind"] = "beacon" if frame[0] == 0x80 else f"{frame[0]:02x}"
                    got["who"] = hashlib.sha256(frame[16:22]).hexdigest()[:6]
                    if frame[0] == 0x80:
                        got["clock_us"], got["interval"] = struct.unpack_from("<QH", frame, 24)
                if best is None or got["ok"]:
                    best = got
                if got["ok"]:
                    return best
    return best


def carriers(found):
    """The sweep as one spectrum: MHz and dB above the quiet parts, without the shape of the receiver's filter."""
    all_ = np.array([spectrum(d["x"], 256) for d in found])
    shape = np.median(all_, 0)
    f = (np.arange(256) - 128) / 256 * 16
    out = {}
    for d, s in zip(found, all_):
        for mhz in range(-5, 5):
            part = (f >= mhz) & (f < mhz + 1) & (np.abs(f) > 0.2)
            out[round(d["center_hz"] / 1e6) + mhz] = 10 * np.log10(np.median(s[part] / shape[part]))
    return out


def network(here):
    """The recordings of one mobile network frequency: the number of the cell, and what else lte_mib finds in them."""
    d, ticks = here[0], here[0].get("tick_mhz", 16) * 1e6
    return lte_mib.read([((h["first"] - d["first"]) % (1 << 32) / ticks, h["x"]) for h in here], d["rate_hz"], d["center_hz"])


def running_name(given, kind, who):
    """LTE 1, AP 1 and so on, in the order in which they turn up. given: {who: name} of all so far. A hash would hide nothing here. There are only 504 numbers for a cell, and all
    addresses on the public maps are hashed in no time."""
    return given.setdefault(who, f"{kind} {sum(name.startswith(kind) for name in given.values()) + 1}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run", type=Path)
    p.add_argument("--check", action="store_true")
    p.add_argument("--save", type=Path)
    p.add_argument("--local-ids", action="store_true")
    a = p.parse_args()
    raw = a.run.read_bytes()
    got = recordings(raw)
    wrong = [] if got else ["no recordings"]
    for d in got:
        if d["faults"] or len(d["x"]) != d["bytes"] * 4 / d["bits"]:
            wrong.append(f"{d['name']} at {d['tuned_hz'] / 1e6} MHz: {d['faults']} broken or missing frames")
    print(f"{len(got)} recordings, {sum(d['bytes'] for d in got)} bytes, {len(wrong)} damaged")
    for d in got:
        if d["name"] == "burst":
            off, above = line_offset(d)
            print(f"BURST  {d['rate']:>8} S/s: the line is {off:+.2f} bins from its place and {above:.0f} dB above its surroundings")
            if abs(off) > 1 or above < 15:
                wrong.append(f"burst with {d['rate']} S/s: no line in its place")
        if d["name"] in ("stream", "long"):
            jump, one = turning(d)
            print(f"{d['name'].upper():<6} {d['rate']:>8} S/s, {len(d['x']) / d['rate']:.2f} s: the phase of the line jumps by {jump:.1f} degrees at most. One missing sample would be {one:.0f}")
            if jump > one / 2:
                wrong.append(f"{d['name']} with {d['rate']} S/s: the line jumps")
    for a_, b_ in zip(got, got[1:]):
        if b_["name"] == "stream" and b_.get("lost"):
            jump, one = across(a_, b_)
            print(f"HOLE   {b_['rate']:>8} S/s, {b_['lost']} samples: after it, the phase of the line is {jump:+.1f} degrees from where it should be. One sample more or less would be {one:.0f}")
            if abs(jump) > one / 2:
                wrong.append(f"stream with {b_['rate']} S/s: a hole has another length")
    given = {}
    if not a.check:
        sweep = [d for d in got if d["name"] == "sweep"]
        if len(sweep) > 4:
            db = carriers(sweep)
            loud = [m for m in sorted(db) if db[m] > 3]
            print("SWEEP  MHz that are more than 3 dB louder than the rest: " + (", ".join(f"{m}:{db[m]:.0f}" for m in loud) or "none"))
        takes = {}
        for d in got:
            if d["name"] == "take":
                takes.setdefault((d["tuned_hz"], d["antenna"], d["gain"], d["rate_hz"]), []).append(d)
        with ProcessPoolExecutor(min(4, os.cpu_count() or 1)) as pool:  # up to a minute each
            for here, (number_, cell) in zip(takes.values(), pool.map(network, takes.values())):
                d, said = here[0], "No cell that can be read"
                if "mib" in cell:
                    name = running_name(given, "LTE", f"cell {number_} at {d['center_hz'] / 1e6:.1f} MHz")
                    said = f"{name}, {cell['bandwidth_mhz']} MHz wide, {cell['antennas']} antennas, crystal {cell['ppm']:+.2f} ppm, frame {cell['frame_number']}, checksum right"
                print(f"TAKE   {d['tuned_hz'] / 1e6:8.1f} MHz, antenna {d['antenna']}, gain {d['gain']}, {len(here)} x {len(d['x']) / d['rate_hz'] * 1e3:.0f} ms, "
                      f"rms {np.sqrt(np.mean([(np.abs(h['x']) ** 2).mean() for h in here]) / 2):.2f}: LTE pattern {cell['times_median']:.1f} times the median. {said}", flush=True)
        packets = [(d, bluetooth(d)) for d in got if d["name"] == "packet"]
        for mhz in sorted({d["tuned_hz"] for d, _ in packets}):
            here = [b for d, b in packets if d["tuned_hz"] == mhz]
            good = [b for b in here if b and b[3]]
            kinds = {k: sum(b[0] == k for b in good) for k in sorted({b[0] for b in good})}
            print(f"PACKET {mhz / 1e6:.0f} MHz: {len(here)} short signals, {sum(b is not None for b in here)} Bluetooth packets, {len(good)} with the right checksum from {len({b[2] for b in good})} senders {kinds or ''}")
        beacons = [(d, wifi(d)) for d in got if d["name"] == "beacon"]
        for mhz in sorted({d["tuned_hz"] for d, _ in beacons}):
            here = [(d, b) for d, b in beacons if d["tuned_hz"] == mhz]
            good = [(d, b) for d, b in here if b and b["ok"]]
            print(f"BEACON {mhz / 1e6:.0f} MHz: {len(here)} long signals, {sum(b is not None for _, b in here)} with a Wi-Fi head, {len(good)} with the right checksum, "
                  f"{sum(b.get('kind') == 'beacon' for _, b in good)} of them beacons, from {len({b['who'] for _, b in good})} access points")
            for who in dict.fromkeys(b["who"] for _, b in good if "clock_us" in b):  # the clock that each beacon carries, against the board's
                t = [(d["first"] / d.get("tick_mhz", 16) + b["at"] * 1e6, b["clock_us"], b["interval"]) for d, b in good if b["who"] == who and "clock_us" in b]
                if len(t) > 1:
                    off = [(q[1] - p[1]) - (q[0] - p[0]) % (2 ** 32 / 16) for p, q in zip(t, t[1:])]
                    print(f"         {running_name(given, 'AP', who)}: {len(t)} beacons, {t[0][2]} x 1.024 ms apart by their own word. Between them, its clock and the board's differ by {', '.join(f'{o:+.1f}' for o in off)} us")
    if a.save:
        a.save.mkdir(parents=True, exist_ok=True)
        index = []
        for k, d in enumerate(got):
            name = f"{k:03d}_{d['name']}_{d['tuned_hz'] / 1e6:.1f}MHz_{d['rate']}_ant{d['antenna']}.cf32"
            d["x"].astype(np.complex64).tofile(a.save / name)
            index.append({"file": name, **{key: v for key, v in d.items() if key not in ("x", "after")}})
        (a.save / "index.json").write_text(json.dumps(index, indent=1) + "\n")
    for w in wrong:
        print("WRONG  " + w)
    for who, name in given.items() if a.local_ids else ():
        print(f"{name} is {who}", file=sys.stderr)
    return 1 if wrong else 0


if __name__ == "__main__":
    sys.exit(main())
