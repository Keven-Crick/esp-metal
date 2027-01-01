#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Stream I/Q samples from an ESP32-C5 for minutes, and check from the signal itself that none is missing.

  c5_iq_long.py BOARD.json IMAGE.bin --out DIR [--minutes 10]   record, next to the board
  c5_iq_long.py --check DIR...                                  check recordings, on any PC

The board sends 125,000 samples per second with 16 bits each for I and Q. With --fast 600:6 it sends 4 bits each, one sample every
600 CPU cycles (400,000 per second), each the mean of 2^6 values of the ADC. Several of these are recorded one after the other,
each in its own folder.

The receiver sits a little beside a harmonic of the board's own 48 MHz crystal, and the same crystal clocks the samples. So the
tone moves on by exactly the same angle from sample to sample, a fraction of a turn that follows from the tuning word. If a
sample were missing or came twice, the phase would be off by about 57 degrees from there on, whatever the chip's own counters
and the frame numbers say. The check removes and doubles one sample in a copy, to show that it would notice.
While the chip warms up, the phase also drifts by itself, but slowly. Only a sudden change counts.

This is the board's own signal, so it shows nothing about reception from outside. Nothing is transmitted, flash is not written.
"""
import argparse
import json
import math
import os
import sys
import time
from fractions import Fraction
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import c5_iq_harness as h  # noqa: E402

FRAME = 1052  # bytes per frame
PAIRS = {0: 256, 2: 1024}  # samples per frame, for 16 and for 4 bits
CPU_HZ = 240_000_000
CLOSE_BYTES = 28 + 25
MHZ, BAND_5G = 5280, 1  # the 110th harmonic


def stream(link, port, folder, info, minutes, say):
    """One recording: everything that arrives goes to a file, with the time of arrival next to it."""
    folder.mkdir(parents=True, exist_ok=True)
    codec, cycles = info["codec"], info["cycles_per_sample"]
    m, pairs, rate = info["window"].bit_length() - 1, PAIRS[codec], CPU_HZ / cycles
    frames = math.ceil(minutes * 60 * rate / pairs)
    link.send(h.format_tune_cmd(MHZ, round(0.16e-3 * rate), BAND_5G))  # so that the tone turns by 57 degrees per sample
    info["tuned"], _ = link.until("TUNED ", timeout=10.0)
    time.sleep(3)  # the chip warms up after tuning, and that turns the phase by up to 600 degrees per second
    say(f"recording {frames * pairs} samples at {rate:,.0f} per second, window {info['window']}, about {frames * pairs / rate / 60:.1f} minutes")
    link.send((f"X{m:02d}{cycles:04d}{frames:07d}" if codec else f"S{m:02d}{cycles * 1_000_000 // CPU_HZ:03d}{frames:07d}0").encode())
    if codec:
        info["scale"], _ = link.until("IQ4 ", timeout=10.0)
    link.until("EBM1_BEGIN ", timeout=10.0)
    chunk, link.buf = bytes(link.buf), bytearray()
    n, tail, last, noted = 0, b"", time.monotonic(), 0.0
    try:
        with open(folder / "stream.ebm1", "wb") as raw, open(folder / "stream.times", "w") as times:
            while not (b"STREAM t0=" in tail and tail.endswith(b"\n")):
                if chunk:
                    last = time.monotonic()
                    n += len(chunk)
                    raw.write(chunk)
                    if last - noted > 0.01:  # data comes in thousands of small reads per second
                        times.write(f"{time.monotonic_ns()} {n}\n")
                        noted = last
                    tail = (tail + chunk)[-2000:]
                elif time.monotonic() - last > 5:
                    raise RuntimeError(f"nothing has arrived for 5 s, after {n} bytes")
                chunk = port.read(max(1, min(65536, port.in_waiting)))
        info["stream"] = tail[tail.rindex(b"STREAM t0="):].decode("latin1").strip()
        say(info["stream"])
    finally:
        (folder / "recording.json").write_text(json.dumps(info, indent=1) + "\n")


def record(args):
    import serial
    from board import Board, Refused, say, sha256, utc
    os.umask(0o077)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    board = Board(args.board, out)
    base = {"board": board.name, "image_sha256": sha256(args.image), "flash_written": False}
    runs = [(out / f"{CPU_HZ // c}-{1 << m}", 2, c, m) for c, m in args.fast] or [(out, 0, args.grid_us * CPU_HZ // 1_000_000, args.m)]
    try:
        with board.locked():
            try:
                board.esptool("load", "load_ram", args.image, stub=False, timeout=90)
                board.wait_idle()
                with serial.Serial(None, 115200, timeout=0.05, write_timeout=2, exclusive=True) as port:
                    port.port = board.port
                    port.open()
                    port.rts = False
                    port.dtr = False
                    link = h.ProbeLink(port)
                    time.sleep(0.3)
                    link.send(b"G")
                    _, lines = link.until("modem_clk1_init=", timeout=10.0)
                    if "rf_init=00000001" not in lines:
                        raise RuntimeError("rf_init failed: " + repr(lines))
                    for folder, codec, cycles, m in runs:
                        stream(link, port, folder, {**base, "started": utc(), "window": 1 << m, "cycles_per_sample": cycles, "codec": codec, "load": os.getloadavg()}, args.minutes, say)
                    link.send(b"Q")
                    _, lines = link.until("DONE=", timeout=10.0)
                    say(" ".join(lines))
            finally:
                board.restart()
    except (Refused, RuntimeError, OSError) as err:
        say("STOPPED", str(err)[-400:])
        return 1
    return 0


def crc32c(rows):
    """CRC-32C of every row at once."""
    table = np.arange(256, dtype=np.uint32)
    for _ in range(8):
        table = (table >> 1) ^ (np.uint32(0x82F63B78) * (table & 1))
    crc = np.full(len(rows), 0xFFFFFFFF, dtype=np.uint32)
    for column in np.ascontiguousarray(rows.T):
        crc = table[(crc ^ column) & 255] ^ (crc >> 8)
    return ~crc


def angle_per_sample(tuned, cycles):
    """How far the tone moves on from one sample to the next, in turns, as an exact fraction."""
    kv = h.parse_kv(tuned)
    # The chip does not use the lowest bit of the tuning word: with odd words the tone lies one step lower.
    word = (int(kv["sdm"], 16) & ~1) + (1 << 24)
    lo = Fraction(48_000_000 * word, 1 << 18) * (Fraction(3, 4) if kv["b"] == "1" else Fraction(1, 3))
    return (lo - int(kv["f_mhz"]) * 1_000_000) * cycles / CPU_HZ


def tone(samples, turn, rows=None):
    """Strength and phase of the tone in every row of samples, against a tone that never slips. Both directions are tried.
    rows: the number of every row, if some are missing."""
    rows = np.arange(len(samples)) if rows is None else rows
    index = rows[:, None].astype(np.int64) * samples.shape[1] + np.arange(samples.shape[1])
    circle = np.exp(2j * np.pi * np.arange(turn.denominator) / turn.denominator).astype(np.complex64)
    ref = circle[(index * turn.numerator) % turn.denominator]
    flat = samples - samples.mean(axis=1, keepdims=True)
    return (flat * ref).mean(axis=1), (flat * ref.conj()).mean(axis=1)


def slips(c, turn, span=8):
    """Places where the phase changes for good by more than half of what one sample makes."""
    total = np.concatenate([[0], np.cumsum(c)])
    before, after = total[span:-span] - total[:-2 * span], total[2 * span:] - total[span:-span]
    step = np.angle(after * before.conj())  # between frame i + span - 1 and i + span
    bad = np.flatnonzero(np.abs(step) > math.pi * abs(float(turn)))
    groups = np.split(bad, np.flatnonzero(np.diff(bad) > span) + 1) if len(bad) else []
    return [int(g[np.argmax(np.abs(step[g]))]) + span for g in groups], np.degrees(np.abs(step).max())


def check(folder):
    p = Path(folder)
    info = json.loads((p / "recording.json").read_text())
    data = np.memmap(p / "stream.ebm1", dtype=np.uint8, mode="r")
    kv = h.parse_kv(info["stream"])
    emitted, late = int(kv["emitted"]), int(kv["late"])
    end, codec, cycles = emitted * FRAME, info["codec"], info["cycles_per_sample"]
    pairs = PAIRS[codec]
    line = bytes(data[end + CLOSE_BYTES:])
    if not line.startswith(b"STREAM t0="):
        raise SystemExit(f"{emitted} frames do not end where the recording ends")
    _, _, flags, _, _, close_seq, _, _, _ = h.HEADER.unpack(bytes(data[end:end + 28]))
    produced, sent, dropped, ok = h.CLOSE.unpack(bytes(data[end + 28:end + CLOSE_BYTES]))
    turn = angle_per_sample(info["tuned"], cycles)
    expected_head = np.frombuffer(h.HEADER.pack(b"EBM1", 1, 4, codec, 0, 0, 2 * pairs, 1024, 0)[:24], np.uint8)
    wrong, strange, clipped, gaps, up, down, expected = 0, 0, 0, 0, [], [], 0
    keep = None
    for a in range(0, emitted, 4096):
        f = np.array(data[a * FRAME:min(a + 4096, emitted) * FRAME]).reshape(-1, FRAME)
        wrong += int((crc32c(np.concatenate([f[:, :24], f[:, 28:]], axis=1)) != f[:, 24:28].copy().view("<u4")[:, 0]).sum())
        head = f[:, :24].copy()
        seq = head[:, 8:12].copy().view("<u4")[:, 0].astype(np.int64)
        clipped += int((head[:, 5] == 6).sum())
        head[:, 5] &= ~np.uint8(2)
        head[:, 8:12] = 0
        strange += int((head != expected_head).any(axis=1).sum())
        gaps += int((np.diff(np.concatenate([[expected - 1], seq])) != 1).sum())
        expected = int(seq[-1]) + 1
        if codec:
            step = 2.0 ** int(h.parse_kv(info["scale"])["shift"]) / 16
            b = f[:, 28:]
            z = (((b & 15) ^ 8).astype(np.float32) - 8 + 1j * (((b >> 4) ^ 8).astype(np.float32) - 8)) * np.float32(step)
        else:
            v = f[:, 28:].copy().view("<i2").astype(np.float32) / 16
            z = v[:, 0::2] + 1j * v[:, 1::2]
        if keep is None:
            keep = z
        x, y = tone(z, turn, seq)  # with the frame numbers, so a lost frame alone is no slip
        up.append(x)
        down.append(y)
    up, down = np.concatenate(up), np.concatenate(down)
    mirrored = np.abs(down).mean() > np.abs(up).mean()
    c = down if mirrored else up
    found, largest = slips(c, turn)
    phase = np.degrees(np.unwrap(np.angle(np.add.reduceat(c, np.arange(0, len(c), 64)))))
    noise = float(np.degrees(np.std(np.angle(c[1:] * c[:-1].conj()))) / math.sqrt(2))
    # Would it notice? One sample less, one sample more, in the middle of the first frames.
    flat, middle = keep[:2048].ravel(), min(len(keep), 2048) // 2 * pairs + 100
    controls = {}
    for name, changed in (("one sample removed", np.delete(flat, middle)), ("one sample doubled", np.insert(flat, middle, flat[middle])), ("unchanged", flat)):
        rows = changed[:len(changed) // pairs * pairs].reshape(-1, pairs)
        controls[name] = [f - middle // pairs for f in slips(tone(rows, turn)[int(mirrored)], turn)[0]]
    controls_ok = not controls["unchanged"] and all(len(controls[k]) == 1 and abs(controls[k][0]) <= 1 for k in list(controls)[:2])
    t = np.loadtxt(p / "stream.times", dtype=np.int64)
    t = t[t[:, 1] <= end]
    clock = (t[:, 0] - t[0, 0]) / 1e9
    rate = float(np.polyfit(clock, t[:, 1] / FRAME * pairs, 1)[0])
    asked = CPU_HZ / cycles
    result = {
        "samples": emitted * pairs, "minutes": round(emitted * pairs / asked / 60, 2), "bits_for_i_and_q": 4 if codec else 16, "window": info["window"], "asked_per_second": round(asked, 1),
        "by_the_pcs_clock": round(rate, 3), "difference_ppm": round((rate / asked - 1) * 1e6, 2),
        "wrong_checksums": wrong, "strange_headers": strange, "frames_with_clipped_samples": clipped, "gaps_in_the_frame_numbers": gaps, "frames_lost": int(dropped), "late_samples": late,
        "late_max_us": round(int(kv["late_max"]) / 240, 2), "close_record": bool(flags == 1 and ok == 1 and sent == emitted and close_seq == emitted + dropped and produced == (emitted + dropped) * 2 * pairs),
        "transmitted": int(kv["tx"]), "hottest_c": int(kv["temp_c_x100"]) / 100,
        "tone_turns_per_sample": str(turn), "degrees_per_sample": round(float(turn) * 360, 3), "mirrored": bool(mirrored),
        "tone_strength": round(float(np.abs(c).mean()), 3), "phase_noise_per_frame_deg": round(noise, 2),
        "largest_step_deg": round(float(largest), 2), "phase_from_start_to_end_deg": round(float(phase[-1] - phase[0]), 2),
        "phase_span_deg": round(float(np.ptp(phase)), 2), "slips": found[:20], "controls": controls, "controls_ok": bool(controls_ok)}
    result["pass"] = bool(not (wrong or strange or clipped or gaps or dropped or late or found or result["transmitted"]) and result["close_record"] and controls_ok)
    (p / "check.json").write_text(json.dumps(result, indent=1) + "\n")
    np.savez_compressed(p / "phase.npz", tone=c.astype(np.complex64), turns=str(turn))
    for k, v in result.items():
        print(f"{k:28s} {v}")
    print("C5_IQ_LONG_" + ("PASS" if result["pass"] else "FAIL"), folder)
    return 0 if result["pass"] else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board", nargs="?")
    ap.add_argument("image", nargs="?")
    ap.add_argument("--out")
    ap.add_argument("--minutes", type=float, default=10)
    ap.add_argument("--m", type=int, default=8, help="every sample is the mean of 2^M values of the 80 MHz ADC")
    ap.add_argument("--grid-us", type=int, default=8, help="time from sample to sample, for 16 bits")
    ap.add_argument("--fast", nargs="+", default=[], metavar="CYCLES:M", type=lambda s: tuple(map(int, s.split(":"))))
    ap.add_argument("--check", nargs="+", metavar="DIR")
    args = ap.parse_args()
    if args.check:
        results = [check(folder) for folder in args.check]
        return max(results)
    if not (args.board and args.image and args.out):
        ap.error("provide BOARD.json IMAGE.bin --out DIR, or --check DIR")
    return record(args)


if __name__ == "__main__":
    sys.exit(main())
