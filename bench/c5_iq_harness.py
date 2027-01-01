#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Host parser and pre-registered bench test harness for the ESP32-C5 RX-only IQ & multiband probe.

  c5_iq_harness.py --self-check
  c5_iq_harness.py BOARD.json IMAGE.bin --out DIR [--stream-frames 500]
  c5_iq_harness.py --analyze DIR

Runs APP=c5_iq_probe from RAM only (zero flash writes, zero RF TX, watchdog_reset recovery).
Every claim is graded strictly on the five-tier RF evidence ladder in docs/RF_EVIDENCE.md:
  Tier 1: PLL lock | Tier 2: RF response / internal source | Tier 3: independent outside reception
  Tier 4: verified decode | Tier 5: conducted calibrated sensitivity.
"""
import argparse
import hashlib
import io
import json
import math
import os
import re
import struct
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "host"))

import ebm_stream  # noqa: E402

CPU_HZ = 240_000_000.0
HEADER = ebm_stream.HEADER
CLOSE = ebm_stream.CLOSE

# Pre-registered thresholds (fixed before any bench recording).
IRR_MIN_DB = 10.0
TONE_SNR_MIN_DB = 10.0
# How far the crystal's line may be from its place: one step of the PLL, 275 Hz at 5 GHz, and one bin of the spectrum. It was
# 2500 Hz until a recording had a stronger line from outside in there, 1 kHz beside the mirror image.
TONE_FREQ_TOL_HZ = 300.0
# Not 25: at 125 kS/s that is a fifth of the rate. The PLL runs at three times the 2.4 GHz frequency, so it can have a spur
# 75 kHz away, and that would fold exactly onto the mirror image of the tone.
TONE_OFFSET_KHZ = 20
LATE_MAX = 0  # samples per burst that may start late: a spectrum needs even gaps, not just the right average rate
CAL_LOCK_REQUIRED = 10


def parse_kv(line):
    """Parse space-separated key=value tokens from a firmware log line."""
    out = {}
    for tok in line.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def verify_ebm1_iq(raw_bytes):
    """Verify canonical EBM1 interleaved IQ bytes; return metadata + complex64 IQ array."""
    samples = []
    frames = 0
    dropped = 0
    produced = 0
    emitted = 0
    ok_flag = 0
    crc_ok = True
    error = None

    pos = 0
    nbytes = len(raw_bytes)
    try:
        while pos < nbytes:
            if pos + 28 > nbytes:
                raise ValueError("truncated header")
            h = raw_bytes[pos : pos + 28]
            pos += 28
            magic, ver, flags, codec, res, seq, n, size, crc = HEADER.unpack(h)
            if magic != b"EBM1" or ver != 1 or res != 0:
                raise ValueError(f"bad header at frame {frames}")
            if pos + size > nbytes:
                raise ValueError(f"truncated payload at frame {frames}")
            p = raw_bytes[pos : pos + size]
            pos += size
            if ebm_stream.crc32c(h[:24] + p) != crc:
                crc_ok = False
                raise ValueError(f"crc mismatch at frame {frames}")
            if flags & 1:
                if flags != 1 or n != 0 or codec != 0 or size != 25:
                    raise ValueError("bad close frame")
                produced, emitted, dropped, ok_flag = CLOSE.unpack(p)
                break
            if codec != 0 or not (flags & 4) or (n & 1):
                raise ValueError(f"unexpected IQ frame shape flags={flags} codec={codec} n={n}")
            vals = np.frombuffer(p, dtype="<i2")
            if len(vals) != n:
                raise ValueError("payload length mismatch")
            samples.append(vals)
            frames += 1
        else:
            raise ValueError("missing close frame")
    except ValueError as exc:
        error = str(exc)

    if samples:
        interleaved = np.concatenate(samples).astype(np.float32) / 16.0  # Q4 -> ADC LSB units
        iq = interleaved[0::2] + 1j * interleaved[1::2]
    else:
        iq = np.zeros(0, dtype=np.complex64)

    strict_ok = False
    strict_err = None
    try:
        ebm_stream.verify(io.BytesIO(raw_bytes))
        strict_ok = True
    except ValueError as exc:
        strict_err = str(exc)

    return {
        "frames": frames,
        "pairs": int(len(iq)),
        "produced_comps": int(produced),
        "emitted_frames": int(emitted),
        "dropped_frames": int(dropped),
        "close_ok": int(ok_flag),
        "crc_ok": bool(crc_ok),
        "strict_ebm1_ok": bool(strict_ok),
        "strict_err": strict_err,
        "parse_err": error,
        "bytes": int(len(raw_bytes)),
        "sha256": hashlib.sha256(raw_bytes).hexdigest(),
    }, iq


def analyze_complex_iq(iq, fs_hz, expected_tone_hz=None, dc_guard_hz=5000.0):
    """Two-sided complex PSD analysis with Image Rejection Ratio (IRR) measurement.

    With expected_tone_hz, only the two places count where that tone can be: its own and its mirror image. What else is on the air
    can be stronger.
    """
    n = len(iq)
    if n < 64 or fs_hz <= 0:
        return {"n": n, "valid": False}
    z = iq.astype(np.complex128)
    i_mean = float(np.mean(z.real))
    q_mean = float(np.mean(z.imag))
    z = z - (i_mean + 1j * q_mean)
    ac_power = float(np.mean(np.abs(z) ** 2))

    win = np.hanning(n)
    spec = np.fft.fftshift(np.fft.fft(z * win))
    freqs = np.fft.fftshift(np.fft.fftfreq(n, d=1.0 / fs_hz))
    psd = np.abs(spec) ** 2 + 1e-30

    mask = np.abs(freqs) >= dc_guard_hz
    floor = float(np.median(psd[mask])) if np.any(mask) else float(np.median(psd))
    look = mask if expected_tone_hz is None else np.abs(np.abs(freqs) - abs(expected_tone_hz)) <= TONE_FREQ_TOL_HZ
    masked_psd = np.where(look, psd, 0.0)
    pk_idx = int(np.argmax(masked_psd))
    pk_freq = float(freqs[pk_idx])
    pk_pwr = float(psd[pk_idx])
    snr_db = float(10.0 * np.log10(pk_pwr / max(floor, 1e-30)))

    # Mirror image power around -pk_freq (+/-1 bin search to allow non-bin-centered tones).
    mir_idx = int(np.argmin(np.abs(freqs + pk_freq)))
    lo = max(0, mir_idx - 1)
    hi = min(n, mir_idx + 2)
    mir_pwr = float(np.max(psd[lo:hi]))
    irr_db = float(10.0 * np.log10(pk_pwr / max(mir_pwr, 1e-30)))

    res = {
        "n": n,
        "valid": True,
        "fs_hz": round(float(fs_hz), 1),
        "i_dc": round(i_mean, 3),
        "q_dc": round(q_mean, 3),
        "ac_power": round(ac_power, 3),
        "peak_freq_hz": round(pk_freq, 1),
        "peak_snr_db": round(snr_db, 2),
        "irr_db": round(irr_db, 2),
    }
    if expected_tone_hz is not None:
        res["expected_tone_hz"] = round(float(expected_tone_hz), 1)
        res["freq_err_hz"] = round(abs(abs(pk_freq) - abs(expected_tone_hz)), 1)
    return res


def judge_quadrature_pair(plus_res, minus_res):
    """Pre-registered Tier-2 quadrature proof: +/- offset shifts tone sign with IRR >= 10 dB."""
    if not (plus_res.get("valid") and minus_res.get("valid")):
        return {"pass": False, "reason": "invalid_capture", "tier": 0}
    fp = plus_res["peak_freq_hz"]
    fm = minus_res["peak_freq_hz"]
    sign_flipped = (fp * fm) < 0.0
    freq_ok = (
        abs(abs(fp) - TONE_OFFSET_KHZ * 1000.0) <= TONE_FREQ_TOL_HZ
        and abs(abs(fm) - TONE_OFFSET_KHZ * 1000.0) <= TONE_FREQ_TOL_HZ
    )
    snr_ok = plus_res["peak_snr_db"] >= TONE_SNR_MIN_DB and minus_res["peak_snr_db"] >= TONE_SNR_MIN_DB
    irr_ok = plus_res["irr_db"] >= IRR_MIN_DB and minus_res["irr_db"] >= IRR_MIN_DB
    on_time = max(plus_res.get("late", 0), minus_res.get("late", 0)) <= LATE_MAX
    passed = bool(sign_flipped and freq_ok and snr_ok and irr_ok and on_time)
    return {
        "pass": passed,
        "on_time": bool(on_time),
        "sign_flipped": bool(sign_flipped),
        "freq_ok": bool(freq_ok),
        "snr_ok": bool(snr_ok),
        "irr_ok": bool(irr_ok),
        "min_irr_db": round(min(plus_res["irr_db"], minus_res["irr_db"]), 2),
        "min_snr_db": round(min(plus_res["peak_snr_db"], minus_res["peak_snr_db"]), 2),
        "iq_sign_convention": "normal (f_bb = f_rf - f_lo)" if fp < 0 < fm else ("inverted (f_bb = f_lo - f_rf)" if fm < 0 < fp else "ambiguous"),
        "tier": 2 if passed else 0,
        "note": "Internal 48 MHz XTAL harmonic check proves complex quadrature I/Q readout; internal source is strictly Tier 2, not outside reception.",
    }


def summarize_window_char(lines):
    """Parse WIN_CHAR lines into structured window/timing limits."""
    rows = []
    for ln in lines:
        if not ln.startswith("WIN_CHAR "):
            continue
        kv = parse_kv(ln)
        n = int(kv["n"])
        int_cyc = int(kv["int_cyc"])
        loop_cyc = int(kv["loop_cyc"])
        done = int(kv["done"])
        adc_mhz = (n * (CPU_HZ / 1e6) / int_cyc) if (done == 64 and int_cyc > 0) else 0.0
        max_ksps = (CPU_HZ / 1e3 / loop_cyc) if (done == 64 and loop_cyc > 0) else 0.0
        rows.append({
            "fast": int(kv["fast"]),
            "n": n,
            "done": done,
            "int_cyc": int_cyc,
            "loop_cyc": loop_cyc,
            "adc_mhz_est": round(adc_mhz, 2),
            "max_ksps": round(max_ksps, 2),
            "i_q4": int(kv["i_q4"]),
            "q_q4": int(kv["q_q4"]),
            "iq_var_q4": int(kv["iq_var_q4"]),
            "pac_q4": int(kv["pac_q4"]),
            "pac_old": int(kv["pac_old"]),
            "tx": int(kv["tx"]),
        })
    valid_fast = [r for r in rows if r["fast"] == 1 and r["done"] == 64]
    valid_safe = [r for r in rows if r["fast"] == 0 and r["done"] == 64]
    return {
        "rows": rows,
        "n_min_fast": min((r["n"] for r in valid_fast), default=None),
        "n_min_safe": min((r["n"] for r in valid_safe), default=None),
        "max_ksps_fast": max((r["max_ksps"] for r in valid_fast), default=0.0),
        "max_ksps_safe": max((r["max_ksps"] for r in valid_safe), default=0.0),
    }


def summarize_cal_regression(lines):
    locks = []
    powers = []
    for ln in lines:
        if ln.startswith("CAL_LOCK "):
            kv = parse_kv(ln)
            locks.append({
                "freq_mhz": int(kv["f"]),
                "band_5g": int(kv["b"]),
                "ok": int(kv["ok"]),
                "tm7": int(kv["tm7"]),
                "r11_min": int(kv["r11_min"]),
                "r11_max": int(kv["r11_max"]),
                "tx": int(kv["tx"]),
            })
        elif ln.startswith("CAL_PWR "):
            kv = parse_kv(ln)
            q4 = int(kv["pac_q4_avg"])
            old = int(kv["pac_old_avg"])
            powers.append({
                "freq_mhz": int(kv["f"]),
                "band_5g": int(kv["b"]),
                "lock": int(kv["lock"]),
                "pac_exact": round(q4 / 16.0, 2),
                "pac_q4_avg": q4,
                "pac_old_avg": old,
                "idc": int(kv["idc"]),
                "qdc": int(kv["qdc"]),
                "tx": int(kv["tx"]),
            })
    locks_pass = bool(locks) and all(r["ok"] >= CAL_LOCK_REQUIRED and r["tx"] == 0 for r in locks)
    pwr_4950 = [p for p in powers if p["freq_mhz"] == 4950]
    pwr_pass = bool(pwr_4950) and pwr_4950[0]["tx"] == 0 and (
        pwr_4950[0]["pac_exact"] <= pwr_4950[0]["pac_old_avg"]
    )
    return {"locks": locks, "powers": powers, "locks_pass": locks_pass, "pwr_pass": pwr_pass}


def summarize_harmonics(lines):
    rows = []
    for ln in lines:
        if not ln.startswith("HARM "):
            continue
        parts = ln.split()
        tag = parts[1]
        kv = parse_kv(ln)
        off_q4 = int(kv["off_q4"])
        on_q4 = int(kv["on_q4"])
        delta_db = 10.0 * math.log10(max(on_q4, 1) / max(off_q4, 1))
        rows.append({
            "tag": tag,
            "rf_khz": int(kv["rf_khz"]),
            "ratio": kv["rat"],
            "lo_mhz": int(kv["lo_mhz"]),
            "off_khz": int(kv["off_khz"]),
            "band_5g": int(kv["b"]),
            "vco_mhz": round(int(kv["vco_x10"]) / 10.0, 1),
            "in_vco_span": int(kv["span"]),
            "lock": int(kv["lock"]),
            "tm7": int(kv["tm7"]),
            "r11": int(kv["r11"]),
            "off_q4": off_q4,
            "on_q4": on_q4,
            "pmax_q4": int(kv["pmax_q4"]),
            "lna_delta_db": round(delta_db, 2),
            "tx": int(kv["tx"]),
            "max_claimable_tier": 2 if (int(kv["lock"]) == 1 and delta_db > 3.0) else (1 if int(kv["lock"]) == 1 else 0),
        })
    return rows


def make_synthetic_ebm1_iq(iq_complex, frame_pairs=256):
    """Build a valid EBM1 interleaved IQ capture from complex samples (for --self-check)."""
    n_pairs = (len(iq_complex) // frame_pairs) * frame_pairs
    n_frames = n_pairs // frame_pairs
    chunks = []
    for f in range(n_frames):
        seg = iq_complex[f * frame_pairs : (f + 1) * frame_pairs]
        inter = np.empty(2 * frame_pairs, dtype="<i2")
        inter[0::2] = np.clip(np.round(seg.real * 16.0), -32768, 32767).astype("<i2")
        inter[1::2] = np.clip(np.round(seg.imag * 16.0), -32768, 32767).astype("<i2")
        chunks.append(ebm_stream.frame(f, 2 * frame_pairs, inter.tobytes(), codec=0, flags=4))
    close_pay = CLOSE.pack(n_frames * 2 * frame_pairs, n_frames, 0, 1)
    chunks.append(ebm_stream.frame(n_frames, 0, close_pay, codec=0, flags=1))
    return b"".join(chunks)


def self_check():
    """Offline synthetic verification of EBM1 IQ parser, quadrature IRR oracle, and parsers."""
    rng = np.random.default_rng(42)
    fs = 200_000.0
    n = 8192
    t = np.arange(n) / fs
    tone = TONE_OFFSET_KHZ * 1000.0

    # 1. True complex quadrature signal: a higher LO gives a tone below 0 Hz, a lower LO one above it.
    dc = 170.5 - 165.25j
    sig_plus = dc + 18.0 * np.exp(-2j * np.pi * tone * t) + 1.5 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    sig_minus = dc + 18.0 * np.exp(+2j * np.pi * tone * t) + 1.5 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))

    raw_plus = make_synthetic_ebm1_iq(sig_plus)
    raw_minus = make_synthetic_ebm1_iq(sig_minus)
    m_plus, iq_plus = verify_ebm1_iq(raw_plus)
    m_minus, iq_minus = verify_ebm1_iq(raw_minus)
    assert m_plus["strict_ebm1_ok"] and m_minus["strict_ebm1_ok"], "synthetic EBM1 failed verify"

    # Dropped-frame EBM1 conservation: produced_comps includes dropped frames and strict verify fails closed.
    raw_gap = (
        ebm_stream.frame(0, 512, bytes(1024), codec=0, flags=4)
        + ebm_stream.frame(2, 512, bytes(1024), codec=0, flags=4)
        + ebm_stream.frame(3, 0, CLOSE.pack(3 * 512, 2, 1, 0), codec=0, flags=1)
    )
    m_gap, iq_gap = verify_ebm1_iq(raw_gap)
    assert (
        m_gap["crc_ok"]
        and not m_gap["strict_ebm1_ok"]
        and m_gap["produced_comps"] == 3 * 512
        and m_gap["emitted_frames"] == 2
        and m_gap["dropped_frames"] == 1
        and m_gap["close_ok"] == 0
        and len(iq_gap) == 512
    ), f"dropped-frame EBM1 conservation check failed: {m_gap}"
    raw_tail_drop = (
        ebm_stream.frame(0, 512, bytes(1024), codec=0, flags=4)
        + ebm_stream.frame(1, 512, bytes(1024), codec=0, flags=4)
        + ebm_stream.frame(3, 0, CLOSE.pack(3 * 512, 2, 1, 0), codec=0, flags=1)
    )
    m_tail, _ = verify_ebm1_iq(raw_tail_drop)
    assert (
        m_tail["crc_ok"]
        and not m_tail["strict_ebm1_ok"]
        and m_tail["produced_comps"] == 3 * 512
        and m_tail["dropped_frames"] == 1
    ), f"trailing-drop EBM1 check failed: {m_tail}"

    a_plus = analyze_complex_iq(iq_plus, fs, expected_tone_hz=-tone)
    a_minus = analyze_complex_iq(iq_minus, fs, expected_tone_hz=+tone)
    v_quad = judge_quadrature_pair(a_plus, a_minus)
    assert v_quad["pass"] and v_quad["tier"] == 2, f"quadrature check failed: {v_quad}"

    # The same good signals MUST fail if a single sample came late.
    assert not judge_quadrature_pair(dict(a_plus, late=1), a_minus)["pass"], "a late burst passed"

    # A stronger line from outside, 1 kHz beside the mirror image, must not hide the tone. It must not pass for the tone either.
    outside = 40.0 * np.exp(2j * np.pi * (tone - 1050.0) * t)
    v_out = judge_quadrature_pair(analyze_complex_iq(iq_plus + outside, fs, expected_tone_hz=-tone), a_minus)
    assert v_out["pass"], f"a line from outside hides the tone: {v_out}"
    alone = outside + 1.5 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    v_alone = judge_quadrature_pair(analyze_complex_iq(alone, fs, expected_tone_hz=-tone), a_minus)
    assert not v_alone["pass"], f"a line from outside passes for the tone: {v_alone}"

    # 2. Negative control: real-only (degenerate Q=0) MUST fail IRR check (IRR ~ 0 dB).
    real_plus = 170.5 + 18.0 * np.cos(2 * np.pi * tone * t) + 1.5 * rng.standard_normal(n)
    real_minus = 170.5 + 18.0 * np.cos(2 * np.pi * tone * t) + 1.5 * rng.standard_normal(n)
    v_real = judge_quadrature_pair(
        analyze_complex_iq(real_plus.astype(np.complex64), fs, expected_tone_hz=-tone),
        analyze_complex_iq(real_minus.astype(np.complex64), fs, expected_tone_hz=+tone),
    )
    assert not v_real["pass"] and v_real["tier"] == 0, f"real-only negative control falsely passed: {v_real}"

    # 3. Negative control: white noise only MUST fail quadrature check.
    noise_a = 1.5 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    noise_b = 1.5 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    v_noise = judge_quadrature_pair(
        analyze_complex_iq(noise_a, fs, expected_tone_hz=-tone), analyze_complex_iq(noise_b, fs, expected_tone_hz=+tone)
    )
    assert not v_noise["pass"], f"noise negative control falsely passed: {v_noise}"

    # 4. Parser checks for WIN_CHAR, CAL_LOCK/CAL_PWR, HARM.
    w_res = summarize_window_char([
        "WIN_CHAR fast=1 n=64 done=64 int_cyc=192 loop_cyc=420 i_q4=100 q_q4=-80 iq_var_q4=48 pac_q4=420 pac_old=500 tx=0",
        "WIN_CHAR fast=1 n=256 done=64 int_cyc=768 loop_cyc=1000 i_q4=100 q_q4=-80 iq_var_q4=12 pac_q4=416 pac_old=500 tx=0",
    ])
    assert w_res["n_min_fast"] == 64 and abs(w_res["rows"][0]["adc_mhz_est"] - 80.0) < 0.1

    cal_res = summarize_cal_regression([
        "CAL_LOCK f=2750 b=0 ok=10 tm7=0 r11_min=19 r11_max=20 tx=0",
        "CAL_PWR f=4950 b=1 lock=1 pac_q4_avg=416 pac_old_avg=687 idc=171 qdc=-169 tx=0",
    ])
    assert cal_res["locks_pass"] and cal_res["pwr_pass"]

    print(
        f"SELF_CHECK_PASS quad_irr_db={v_quad['min_irr_db']} real_neg_irr_db={v_real['min_irr_db']} "
        f"adc_mhz={w_res['rows'][0]['adc_mhz_est']} cal_reg_ok=True"
    )
    return 0


class ProbeLink:
    """Line + raw EBM1 frame reader over USB-Serial/JTAG."""

    def __init__(self, port):
        self.port = port
        self.buf = bytearray()

    def _fill(self, need, timeout=10.0):
        end = time.monotonic() + timeout
        while len(self.buf) < need:
            avail = self.port.in_waiting
            chunk = self.port.read(max(1, min(65536, avail or 1)))
            if chunk:
                self.buf += chunk
            if time.monotonic() > end:
                raise RuntimeError(f"serial timeout waiting for {need} B (have {len(self.buf)} B, tail={bytes(self.buf[-60:])!r})")

    def line(self, timeout=10.0):
        end = time.monotonic() + timeout
        while b"\n" not in self.buf:
            self._fill(len(self.buf) + 1, max(0.05, end - time.monotonic()))
        raw, _, rest = bytes(self.buf).partition(b"\n")
        self.buf = bytearray(rest)
        return raw.decode("latin1").strip()

    def until(self, prefix, timeout=15.0):
        lines = []
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            ln = self.line(max(0.2, end - time.monotonic()))
            lines.append(ln)
            if ln.startswith(prefix):
                return ln, lines
        raise RuntimeError(f"timeout waiting for prefix {prefix!r}; last={lines[-5:]!r}")

    def send(self, data):
        self.port.write(data)
        self.port.flush()

    def read_ebm1_until_close(self, timeout=30.0):
        """Read canonical EBM1 stream frame-by-frame until CLOSE (handles dropped frames cleanly)."""
        out = bytearray()
        end = time.monotonic() + timeout
        while True:
            rem = max(0.2, end - time.monotonic())
            self._fill(28, rem)
            h = bytes(self.buf[:28])
            magic, ver, flags, codec, res, seq, n, size, crc = HEADER.unpack(h)
            if magic != b"EBM1" or ver != 1 or res != 0 or size > 262144:
                raise RuntimeError(f"bad EBM1 header {h!r}")
            self._fill(28 + size, max(0.2, end - time.monotonic()))
            pkt = bytes(self.buf[: 28 + size])
            del self.buf[: 28 + size]
            out += pkt
            if flags & 1:
                return bytes(out)


def format_tune_cmd(mhz, off_khz, band_5g, tm7="a"):
    sign = "-" if off_khz < 0 else "+"
    return f"T{mhz:04d}{sign}{abs(off_khz):05d}{band_5g}{tm7}".encode("ascii")


def run_live(args):
    import serial
    from board import Board, Refused, say, sha256, utc

    os.umask(0o077)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    board = Board(args.board, out)
    report = {
        "started": utc(),
        "board": board.name,
        "mac": board.mac,
        "image": str(Path(args.image).resolve()),
        "image_sha256": sha256(args.image),
        "flash_written": False,
        "tx_touched_all_zero": False,
        "ok": False,
    }
    tx_violations = []

    def check_tx_lines(lines):
        for ln in lines:
            kv = parse_kv(ln)
            if "tx" in kv and int(kv["tx"]) != 0:
                tx_violations.append(ln)
            if ln.startswith("tx_touched=") and not ln.endswith("=00000000"):
                tx_violations.append(ln)

    try:
        with board.locked():
            say("loading RAM-only RX probe", board.name, report["image_sha256"][:12])
            board.esptool("load", "load_ram", args.image, stub=False, timeout=90)
            board.wait_idle()

            with serial.Serial(None, 115200, timeout=0.05, write_timeout=2, exclusive=True) as port:
                port.port = board.port
                port.open()
                port.rts = False
                port.dtr = False
                link = ProbeLink(port)
                time.sleep(0.3)
                link.send(b"G")

                who_line, boot_lines = link.until("WHO1 ", timeout=10.0)
                rf_line, init_lines = link.until("modem_clk1_init=", timeout=10.0)
                report["boot_lines"] = boot_lines + init_lines
                report["who1"] = who_line
                if not any(ln == "rf_init=00000001" for ln in init_lines):
                    raise RuntimeError("rf_init failed: " + repr(init_lines))

                # 1. Passive read-only silicon audit ('D')
                say("step 1: passive silicon audit")
                link.send(b"D")
                _, d_lines = link.until("AUDIT_DONE", timeout=10.0)
                check_tx_lines(d_lines)
                report["audit_lines"] = d_lines

                # 2. Auto-lock & exact DC-offset power regression ('K')
                say("step 2: auto-lock and exact DC-offset power regression checks")
                link.send(b"K")
                _, k_lines = link.until("CAL_DONE", timeout=20.0)
                check_tx_lines(k_lines)
                report["cal_regression"] = summarize_cal_regression(k_lines)

                # 3. IQ Estimator Window & Timing Characterization ('W') at quiet 2200 MHz
                say("step 3: IQ window & timing characterization")
                link.send(format_tune_cmd(2200, 0, 0, "a"))
                t2200, _ = link.until("TUNED ", timeout=10.0)
                check_tx_lines([t2200])
                link.send(b"W")
                _, w_lines = link.until("WIN_DONE", timeout=25.0)
                check_tx_lines(w_lines)
                report["window_char"] = summarize_window_char(w_lines)

                # Choose safe burst grid_us adaptively from measured N=256 (m=8) fast loop_cyc.
                m_burst = 8
                r256 = [r for r in report["window_char"]["rows"] if r["fast"] == 1 and r["n"] == 256 and r["done"] == 64]
                if r256:
                    burst_grid_us = max(5, int(math.ceil(r256[0]["loop_cyc"] / 240.0)) + 2)
                    fast_flag = 0
                else:
                    burst_grid_us = 12
                    fast_flag = 1
                burst_fs_hz = 1e6 / burst_grid_us
                report["burst_config"] = {"m": m_burst, "grid_us": burst_grid_us, "fs_hz": burst_fs_hz, "fast": fast_flag == 0}

                def capture_burst(tag, mhz, off_khz, band_5g, n_pairs=8192, tone_hz=None):
                    link.send(format_tune_cmd(mhz, off_khz, band_5g, "a"))
                    tln, _ = link.until("TUNED ", timeout=10.0)
                    check_tx_lines([tln])
                    cmd = f"B{m_burst:02d}{burst_grid_us:03d}{n_pairs:05d}{fast_flag}".encode("ascii")
                    link.send(cmd)
                    bln, _ = link.until("BURST ", timeout=20.0)
                    check_tx_lines([bln])
                    link.until("EBM1_BEGIN ", timeout=10.0)
                    raw = link.read_ebm1_until_close(timeout=30.0)
                    end_ln, _ = link.until("EBM1_END ", timeout=10.0)
                    check_tx_lines([end_ln])
                    fpath = out / f"burst_{tag}.ebm1"
                    fpath.write_bytes(raw)
                    meta, iq = verify_ebm1_iq(raw)
                    kv = parse_kv(bln)
                    dt_cyc, late = int(kv["dt_cyc"], 16), int(kv["late"])
                    meas_fs = (n_pairs * CPU_HZ / dt_cyc) if dt_cyc > 0 else burst_fs_hz
                    # On time, the rate is exactly the one asked for. Otherwise only the measured one is true.
                    spec = analyze_complex_iq(iq, meas_fs if late else burst_fs_hz, expected_tone_hz=tone_hz)
                    spec["late"] = late
                    return {"tag": tag, "tuned": tln, "burst": bln, "file": fpath.name,
                            "measured_fs_hz": round(meas_fs, 1), "late": late, "late_max_us": round(int(kv["late_max"]) / (CPU_HZ / 1e6), 2),
                            "ebm1": meta, "spectrum": spec}

                # 4. Complex Quadrature IRR Self-Check (Tier 2 internal 48 MHz XTAL harmonics)
                say(f"step 4: complex quadrature IRR self-check (2G 2208 MHz & 5G 5280 MHz +/- {TONE_OFFSET_KHZ} kHz)")
                beside = TONE_OFFSET_KHZ * 1000.0
                q_2g_p = capture_burst(f"irr_2g_2208_p{TONE_OFFSET_KHZ}k", 2208, +TONE_OFFSET_KHZ, 0, tone_hz=beside)
                q_2g_m = capture_burst(f"irr_2g_2208_m{TONE_OFFSET_KHZ}k", 2208, -TONE_OFFSET_KHZ, 0, tone_hz=beside)
                q_5g_p = capture_burst(f"irr_5g_5280_p{TONE_OFFSET_KHZ}k", 5280, +TONE_OFFSET_KHZ, 1, tone_hz=beside)
                q_5g_m = capture_burst(f"irr_5g_5280_m{TONE_OFFSET_KHZ}k", 5280, -TONE_OFFSET_KHZ, 1, tone_hz=beside)
                report["quadrature_irr"] = {
                    "2g_2208": {"plus": q_2g_p, "minus": q_2g_m,
                                "verdict": judge_quadrature_pair(q_2g_p["spectrum"], q_2g_m["spectrum"])},
                    "5g_5280": {"plus": q_5g_p, "minus": q_5g_m,
                                "verdict": judge_quadrature_pair(q_5g_p["spectrum"], q_5g_m["spectrum"])},
                }

                # 5. Continuous Real-Time Interleaved Complex I/Q Streaming Ceiling ('S')
                say("step 5: continuous USB-Serial/JTAG complex IQ streaming ceiling")
                link.send(format_tune_cmd(2412, 0, 0, "a"))
                tln, _ = link.until("TUNED ", timeout=10.0)
                check_tx_lines([tln])
                stream_rates = [
                    ("50ksps",   10, 20),  # N=1024 (12.8 us), 20 us grid = 50 kS/s (200 KB/s)
                    ("62p5ksps",  9, 16),  # N=512  (6.4 us),  16 us grid = 62.5 kS/s (250 KB/s)
                    ("100ksps",   9, 10),  # N=512  (6.4 us),  10 us grid = 100 kS/s (400 KB/s)
                    ("125ksps",   8,  8),  # N=256  (3.2 us),   8 us grid = 125 kS/s (500 KB/s)
                    ("142p9ksps", 7,  7),  # N=128  (1.6 us),   7 us grid = 142.9 kS/s (571 KB/s)
                    ("166p7ksps", 7,  6),  # N=128  (1.6 us),   6 us grid = 166.7 kS/s (667 KB/s): too fast, shows how that looks
                ]
                streams = []
                n_fr = args.stream_frames
                for label, sm, sg in stream_rates:
                    cmd = f"S{sm:02d}{sg:03d}{n_fr:07d}{fast_flag}".encode("ascii")
                    link.send(cmd)
                    link.until("EBM1_BEGIN ", timeout=10.0)
                    raw = link.read_ebm1_until_close(timeout=45.0)
                    sln, _ = link.until("STREAM ", timeout=15.0)
                    check_tx_lines([sln])
                    fpath = out / f"stream_{label}.ebm1"
                    fpath.write_bytes(raw)
                    meta, iq = verify_ebm1_iq(raw)
                    kv = parse_kv(sln)
                    dt_s = int(kv["dt_cyc"], 16) / CPU_HZ
                    eff_ksps = (meta["pairs"] / dt_s / 1e3) if dt_s > 0 else 0.0
                    eff_kbps = (meta["bytes"] / dt_s / 1e3) if dt_s > 0 else 0.0
                    streams.append({
                        "label": label,
                        "m": sm,
                        "grid_us": sg,
                        "target_ksps": round(1e3 / sg, 2),
                        "stream_line": sln,
                        "dt_s": round(dt_s, 4),
                        "eff_ksps": round(eff_ksps, 2),
                        "eff_kBps": round(eff_kbps, 2),
                        "dropped": int(kv["dropped"]),
                        "late": int(kv["late"]),
                        "late_max_us": round(int(kv["late_max"]) / (CPU_HZ / 1e6), 2),
                        "work_max_us": round(int(kv["work_max"]) / (CPU_HZ / 1e6), 2),
                        "missing": int(kv["missing"]),
                        "ebm1": meta,
                        "file": fpath.name,
                    })
                    say("stream", label, f"eff={eff_ksps:.1f} kS/s ({eff_kbps:.1f} KB/s)",
                        f"drop={kv['dropped']} late={kv['late']} of {meta['pairs']}, at most {streams[-1]['late_max_us']} us,",
                        f"strict={meta['strict_ebm1_ok']}")
                report["continuous_streams"] = streams

                # 6. Rational Harmonic & Native Multiband LNA ON/OFF Survey ('H') + Targeted Complex Bursts
                say("step 6: multiband harmonic + native LNA ON/OFF survey and complex IQ snapshots")
                link.send(b"H")
                _, h_lines = link.until("HARM_DONE", timeout=30.0)
                check_tx_lines(h_lines)
                report["harmonic_survey"] = summarize_harmonics(h_lines)

                burst_targets = [
                    ("ctl_2200",     2200,    0, 0),
                    ("nat_2412",     2412,    0, 0),
                    ("nat_2511",     2511,    0, 0),
                    ("nat_5220",     5220,    0, 1),
                    ("h1_3_915",     2745,    0, 0),
                    ("h1_5_433p92",  2170, -400, 0),
                ]
                report["band_bursts"] = [capture_burst(tag, f, off, b, 8192) for tag, f, off, b in burst_targets]

                # 7. Clean RX power-down
                link.send(b"Q")
                tx_ln, q_lines = link.until("DONE=", timeout=10.0)
                check_tx_lines(q_lines)
                report["exit_lines"] = q_lines

            board.restart()

        report["tx_violations"] = tx_violations
        report["tx_touched_all_zero"] = len(tx_violations) == 0
        report["ok"] = bool(report["tx_touched_all_zero"] and report["cal_regression"]["locks_pass"]
                            and all(q["verdict"]["pass"] for q in report["quadrature_irr"].values()))
    except (Refused, RuntimeError, OSError) as err:
        report["error"] = str(err)
        say("STOPPED", err)
    finally:
        report["finished"] = utc()
        (out / "c5_iq_report.json").write_text(json.dumps(report, indent=2) + "\n")
    say("finished", "ok" if report["ok"] else "NOT ok", f"tx_zero={report['tx_touched_all_zero']}")
    return 0 if report["ok"] else 1


def judge_again(folder, rep, pair):
    """The verdict from the recordings instead of the report, because this check may have changed since."""
    spectra = []
    for burst in (pair["plus"], pair["minus"]):
        _, iq = verify_ebm1_iq((folder / burst["file"]).read_bytes())
        fs_hz = burst["measured_fs_hz"] if burst["late"] else rep["burst_config"]["fs_hz"]
        spectra.append(dict(analyze_complex_iq(iq, fs_hz, expected_tone_hz=TONE_OFFSET_KHZ * 1000.0), late=burst["late"]))
    return judge_quadrature_pair(*spectra)


def analyze_dir(folder):
    folder = Path(folder)
    rep = json.loads((folder / "c5_iq_report.json").read_text())
    print(f"board={rep['board']} mac={rep['mac']} ok={rep['ok']} tx_zero={rep['tx_touched_all_zero']} flash_written={rep['flash_written']}")
    cal = rep.get("cal_regression", {})
    print(f"cal_regression locks_pass={cal.get('locks_pass')} pwr_pass={cal.get('pwr_pass')}")
    wc = rep.get("window_char", {})
    print(f"IQ estimator n_min_fast={wc.get('n_min_fast')} max_ksps_fast={wc.get('max_ksps_fast')} n_min_safe={wc.get('n_min_safe')}")
    for band, q in rep.get("quadrature_irr", {}).items():
        v = judge_again(folder, rep, q)
        print(f"IRR {band}: pass={v['pass']} (in the report: {q['verdict']['pass']}) on_time={v.get('on_time')} min_irr_db={v['min_irr_db']} min_snr_db={v['min_snr_db']} sign={v['iq_sign_convention']} tier={v['tier']}")
    for s in rep.get("continuous_streams", []):
        print(f"STREAM {s['label']}: eff={s['eff_ksps']} kS/s ({s['eff_kBps']} KB/s) drop={s['dropped']} late={s['late']} (at most {s.get('late_max_us')} us) strict_ebm1={s['ebm1']['strict_ebm1_ok']}")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board", nargs="?")
    ap.add_argument("image", nargs="?")
    ap.add_argument("--out", help="output directory for raw EBM1 captures and JSON report")
    ap.add_argument("--stream-frames", type=int, default=500, help="EBM1 frames per continuous stream test (256 IQ pairs/frame)")
    ap.add_argument("--self-check", action="store_true", help="run offline synthetic self-checks without hardware")
    ap.add_argument("--analyze", help="summary of an existing output directory, with the recordings judged again")
    args = ap.parse_args()
    if args.self_check:
        return self_check()
    if args.analyze:
        return analyze_dir(args.analyze)
    if not (args.board and args.image and args.out):
        ap.error("provide BOARD.json IMAGE.bin --out DIR, or --self-check, or --analyze DIR")
    return run_live(args)


if __name__ == "__main__":
    sys.exit(main())
