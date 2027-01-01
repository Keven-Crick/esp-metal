#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Does the ESP32-C5 receive cell towers? Looks for their rhythm in power recordings from beacon_run.py --channels.

  tower_find.py DIR [--cells CELLS.json]   judge every channel
  tower_find.py --self-check               planted towers must be found; noise and a gadget with its own crystal must not

5G cells repeat their sync blocks every 20 ms and LTE cells their frame every 10 ms, both locked to GPS. All recordings
of a channel are laid over each other at 20 ms, so a weak signal adds up while noise averages out.

Nothing is fitted to the recording. The chip's clock error is measured first, against the host's raw oscillator, whose
own error chrony knows to about 1 ppm. A channel counts as received only if all three tests pass:

  rhythm  Within +-1.5 ppm of that clock error, the recordings of about five minutes add up to a stronger 20 ms cycle than
          in any of 500 tries in which each recording is shifted by a random time. The shifts keep everything that repeats
          inside a recording and only break the timing between them, which a tower keeps and noise does not.
  clock   Searched freely over +-15 ppm, the cycle is strongest at the same place, within 0.2 ppm. A gadget nearby that
          also repeats every 10 or 20 ms runs on its own crystal and shows up somewhere else.
  agree   At least three channels pass the first two tests, and this one is within 0.2 ppm of their median. All towers
          follow GPS, so all have to show the same error of the chip's clock.

--cells names what a second receiver heard on a 5G channel: the spacing of its sync blocks in microseconds. The report
then says how much power the C5 has at that spacing, and how many of the other orders of the same gaps do as well.
"""
import argparse
import itertools
import json
import sys
from pathlib import Path

import numpy as np

GRID_S, CPU_HZ, COUNT = 64e-6, 240e6, 32000
PERIOD, HARMONICS = 20e-3, 156
READING_S, BLOCK_S = 51.2e-6, 142.7e-6  # one power reading; one 5G sync block of 4 symbols at 30 kHz
NEAR_PPM, SAME_PPM, WIDE_PPM, STEP_PPM = 1.5, 0.2, 15.0, 0.05
SHUFFLES, CHANNELS = 500, 3


def unpack(raw):
    v = np.frombuffer(raw, dtype="<u2")[:COUNT].astype(np.int64)
    power = (v & 0xFFF).astype(float) * 2.0 ** (v >> 12)
    power[v == 0xFFFF] = np.nan
    return power


def flatten(power):
    """Power relative to the recording's own median, with strong bursts cut off so that Wi-Fi cannot dominate."""
    x = power / np.nanmedian(power)
    low, high = np.nanpercentile(x, [16, 50])
    x = np.clip(np.nan_to_num(x, nan=1.0), 0, 1 + 4 * (high - low))
    total = np.cumsum(np.pad(x, (1563, 1562), mode="reflect"))
    return x - (total[3125:] - total[:-3125]) / 3125  # without its drift over 0.2 s


def unwrap(cycles, host_s):
    """The 32-bit cycle counter wraps every 18 s; the host clock says how often. Returns seconds on the chip's clock."""
    out = [float(cycles[0])]
    for k in range(1, len(cycles)):
        want = out[-1] + (host_s[k] - host_s[k - 1]) * CPU_HZ
        out.append(cycles[k] + 2 ** 32 * round((want - cycles[k]) / 2 ** 32))
    return (np.array(out) - out[0]) / CPU_HZ


def clock_error(meta):
    """How fast the chip's clock runs in ppm, and how sure that is."""
    pings = [r[k] for s in meta["sweeps"] for r in s["records"] for k in ("clock_before", "clock_after")]
    host = np.array([p["boottime_s"] for p in pings])
    raw = host + np.array([p["raw_minus_boottime_s"] for p in pings])
    chip = unwrap([p["cycles"] for p in pings], host)
    fit, cov = np.polyfit(raw - raw[0], chip, 1, cov=True)
    known = [h for h in meta["host_clock"] if "Frequency" in h]
    raw_ppm = [float(h["Frequency"].split()[0]) * (-1 if "slow" in h["Frequency"] else 1) for h in known]
    skew = max(float(h["Skew"].split()[0]) for h in known)
    return (fit[0] - 1) * 1e6 + float(np.mean(raw_ppm)), float(np.hypot(np.sqrt(cov[0, 0]) * 1e6, skew))


def channel(meta, mhz, folder):
    """All recordings of one channel as (start on the chip's clock in seconds, relative power)."""
    recs = [r for s in meta["sweeps"] for r in s["records"] if r["mhz"] == mhz]
    t0 = [int(dict(p.split("=") for p in r["rec"].split()[1:])["t0"], 16) for r in recs]
    host = [r["clock_before"]["boottime_s"] + ((t - r["clock_before"]["cycles"]) & 0xFFFFFFFF) / CPU_HZ for r, t in zip(recs, t0)]
    return list(zip(unwrap(t0, host), (flatten(unpack((Path(folder) / r["file"]).read_bytes())) for r in recs)))


def folded(records, period, errors_ppm):
    """Spectrum of the averaged cycle for each clock error: rows are errors, columns harmonics, noise has power 1.

    Within one recording of 2 s the clock error is too small to matter, so each is folded once. The error only turns
    the recordings against each other, which is a phase on each harmonic.
    """
    bins = 2 * HARMONICS
    k = np.minimum((np.mod(np.arange(COUNT) * GRID_S, period) / period * bins).astype(int), bins - 1)
    spectra = np.array([np.fft.rfft(np.bincount(k, x, minlength=bins))[1:HARMONICS] for _, x in records])
    starts = np.array([s for s, _ in records])
    first = np.exp(-2j * np.pi * np.mod(starts[None, :] / (period * (1 + np.asarray(errors_ppm)[:, None] * 1e-6)), 1.0))
    turned = np.cumprod(np.broadcast_to(first[:, :, None], (len(errors_ppm), len(starts), HARMONICS - 1)), axis=2)
    return (spectra * turned).sum(axis=1) / np.sqrt(sum(float(np.sum(x * x)) for _, x in records))


def strength(spectrum):
    """How much the averaged cycle differs from a flat line, in units of what noise alone would give."""
    return ((np.abs(spectrum) ** 2).sum(axis=1) - spectrum.shape[1]) / np.sqrt(spectrum.shape[1])


def sync_power(records, error_ppm):
    """The averaged 20 ms cycle, filtered for blocks as long as a sync block, in sigma, in steps of 8 us."""
    h, fine = np.arange(1, HARMONICS), 2500
    box = np.sinc(h * BLOCK_S / PERIOD) * np.sinc(h * READING_S / PERIOD)
    padded = np.zeros(fine // 2 + 1, complex)
    # a reading's time is its start, so its middle is half a reading later
    padded[1:HARMONICS] = folded(records, PERIOD, [error_ppm])[0] * box * np.exp(-1j * np.pi * h * READING_S / PERIOD)
    return np.fft.irfft(padded, fine) * fine / np.sqrt(2 * np.sum(box ** 2))


def compare(wave, cells):
    """Mean power at the second receiver's spacing, at the best common shift, next to every other order of the same gaps."""
    times = np.arange(len(wave)) * PERIOD * 1e6 / len(wave)

    def fit(gaps):
        at = np.concatenate([[0.0], np.cumsum(gaps)])
        total = sum(np.interp(times + a, times, wave, period=PERIOD * 1e6) for a in at) / len(at)
        return float(total.max()), float(times[int(total.argmax())])
    gaps = np.diff(sorted(cells))
    here, shift = fit(gaps)
    orders = [fit(g)[0] for g in itertools.permutations(gaps)]  # the true order is one of them
    return {"sigma": round(here, 1), "first_cell_at_us": round(shift, 1), "orders": len(orders), "as_good": sum(o >= here - 1e-9 for o in orders)}


def judge(records, clock_ppm, rng):
    near = np.arange(-NEAR_PPM, NEAR_PPM + STEP_PPM / 2, STEP_PPM) + clock_ppm
    here = strength(folded(records, PERIOD, near))
    shuffled = [float(strength(folded([(s + rng.uniform(0, PERIOD), x) for s, x in records], PERIOD, near)).max()) for _ in range(SHUFFLES)]
    wide = np.arange(-WIDE_PPM, WIDE_PPM + STEP_PPM / 2, STEP_PPM)
    best, found = float(wide[int(strength(folded(records, PERIOD, wide)).argmax())]), float(near[int(here.argmax())])
    return {"strength": round(float(here.max()), 1), "shuffled_best": round(max(shuffled), 1), "clock_ppm": round(found, 2), "free_clock_ppm": round(best, 2),
            "rhythm": bool(here.max() > max(shuffled)), "clock": abs(best - found) <= SAME_PPM}


def agree(channels):
    """All towers follow GPS, so all of them must show the same error of the chip's clock."""
    passing = [r["clock_ppm"] for r in channels.values() if r["rhythm"] and r["clock"]]
    middle = float(np.median(passing)) if passing else None
    for r in channels.values():
        r["agree"] = len(passing) >= CHANNELS and abs(r["clock_ppm"] - middle) <= SAME_PPM
        r["received"] = r["rhythm"] and r["clock"] and r["agree"]
    return middle


def simulated(rng, cells, level, ppm, recordings=10, spread=0.06):
    out = []
    for n in range(recordings):
        t = n * 27.3 + np.arange(COUNT) * GRID_S
        x = 1 + spread * rng.standard_normal(COUNT)
        for offset in cells:  # each reading averages READING_S, so a block fades in and out over that time
            into = np.mod(t - offset * 1e-6 + READING_S, PERIOD * (1 + ppm * 1e-6))
            x += level * np.clip(np.minimum(into, BLOCK_S + READING_S - into) / READING_S, 0, 1)
        out.append((n * 27.3, flatten(x)))
    return out


def bursts(rng, recordings=10):
    """Strong 10 ms structure inside every recording, as LTE has, but without any fixed timing between recordings."""
    out = []
    for n in range(recordings):
        t = np.arange(COUNT) * GRID_S + rng.uniform(0, PERIOD)
        out.append((n * 27.3, flatten(1 + 0.06 * rng.standard_normal(COUNT) + 0.05 * (np.mod(t, 0.01) < 0.001))))
    return out


def self_check():
    rng, cells, good = np.random.default_rng(7), [3000.0, 3235.0, 3697.0, 3974.0], True
    made = {"tower 1, 2 % of the noise": simulated(rng, cells, 0.02, 7.3), "tower 2": simulated(rng, [900.0, 8000.0], 0.03, 7.3), "tower 3": simulated(rng, [100.0, 10100.0], 0.03, 7.3),
            "noise only": simulated(rng, [], 0, 0), "gadget, 4 ppm off": simulated(rng, cells, 0.02, 11.3), "gadget, 1 ppm off": simulated(rng, cells, 0.02, 8.3),
            "no timing between recordings": bursts(rng)}
    results = {name: judge(records, 8.2, rng) for name, records in made.items()}  # the clock estimate is 0.9 ppm off, as it was
    agree(results)
    for name, r in results.items():
        good &= r["received"] == name.startswith("tower")
        print("ok  " if r["received"] == name.startswith("tower") else "BAD ", name, r)
    wave = sync_power(simulated(rng, [3000.0, 3046.0, 3235.0, 3252.0, 3697.0, 3974.0], 0.05, 7.3), 7.3)
    right, other = compare(wave, [0.0, 46.0, 235.0, 252.0, 697.0, 974.0]), compare(wave, [0.0, 140.0, 390.0, 520.0, 610.0, 974.0])
    good &= right["as_good"] <= 6 and other["as_good"] > 6
    print("the same cells:", right, "| other cells:", other)
    return 0 if good else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", nargs="?")
    ap.add_argument("--cells", help='for example {"2511": [0, 47, 235, 487, 697, 974]}')
    ap.add_argument("--self-check", action="store_true")
    args = ap.parse_args()
    if args.self_check:
        return self_check()
    folder, rng = Path(args.folder), np.random.default_rng(1)
    meta = json.loads((folder / "beacon_run.json").read_text())
    cells = {int(k): v for k, v in json.loads(Path(args.cells).read_text()).items()} if args.cells else {}
    clock, sure = clock_error(meta)
    print(f"the chip's clock runs {clock:+.2f} ppm fast (+-{sure:.2f})")
    out = {"clock_ppm": round(clock, 2), "clock_uncertainty_ppm": round(sure, 2), "channels": {}}
    waves = {}
    for mhz in sorted({r["mhz"] for s in meta["sweeps"] for r in s["records"]}):
        records = channel(meta, mhz, folder)
        out["channels"][mhz] = {"recordings": len(records), **judge(records, clock, rng)}
        if mhz in cells:
            waves[mhz] = sync_power(records, out["channels"][mhz]["clock_ppm"])
    out["towers_clock_ppm"] = agree(out["channels"])
    for mhz, r in out["channels"].items():
        print(f"{mhz} MHz  strength {r['strength']:8.1f}, shuffled up to {r['shuffled_best']:7.1f}, clock {r['clock_ppm']:+6.2f} ppm, freely {r['free_clock_ppm']:+6.2f}  "
              + ("RECEIVED" if r["received"] else "not shown"), flush=True)
        if mhz in waves:
            r["cells"] = compare(waves[mhz], cells[mhz])
            print("          at the second receiver's spacing:", r["cells"], flush=True)
    (folder / "tower_find.json").write_text(json.dumps(out, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
