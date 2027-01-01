#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Look for Wi-Fi beacons in the power recordings from beacon_run.py.

  beacon_find.py DIR            report every recording
  beacon_find.py --self-check   planted beacon must be found, plain traffic must not

The rule was fixed before any recording was made. A recording counts as beacons only if, folded at 102.4 ms,
some phase is busy in at least 15 of its 20 periods AND that beats every one of ten wrong periods by 5.
Traffic without that period cannot do this, however strong it is.

The second test asks a sharper question, and works on crowded channels too. The host's Wi-Fi card, a separate
receiver, reports each access point's beacon clock, which says when the next beacon must come. Is there a
burst right there in more periods than at almost any other moment of the 102.4 ms cycle? chance is the share
of all moments that do at least as well. Several recordings are combined with Fisher's method, and an access
point counts as received only if the combined chance is below 1 in 1000.
"""
import json
import sys
from pathlib import Path

import numpy as np

GRID_S, PERIOD, PERIODS = 64e-6, 1600, 20
WRONG = [1450, 1477, 1511, 1543, 1571, 1629, 1657, 1693, 1723, 1747]
WIDTH = 4            # a beacon at 6 Mb/s lasts several 64 us readings
NEED, MARGIN = 15, 5
CPU_HZ = 240e6
NEAR = 8             # +-0.5 ms around the predicted beacon time
RUN = {2: 12, 5: 4}  # unbroken busy readings that make a burst: 0.77 ms at 2.4 GHz (slow beacons), 0.26 ms at 5 GHz


def unpack(raw):
    v = np.frombuffer(raw, dtype="<u2")[:PERIOD * PERIODS].astype(np.int64)
    power = (v & 0xFFF).astype(float) * 2.0 ** (v >> 12)
    power[v == 0xFFFF] = np.nan
    return power


def fold(busy, period):
    """Most periods, out of all that fit, in which the same phase was busy. Returns (count, phase, periods)."""
    rows = len(busy) // period
    grid = busy[:rows * period].reshape(rows, period)
    wide = np.zeros_like(grid)
    for k in range(WIDTH):
        wide |= np.roll(grid, -k, axis=1)
    count = wide.sum(axis=0)
    phase = int(count.argmax())
    return int(count[phase]), phase, rows


def judge(power):
    noise = np.nanmedian(power)
    busy = np.nan_to_num(power) > 2.0 * noise  # 3 dB above the median
    hits, phase, rows = fold(busy, PERIOD)
    # Longer wrong periods fit fewer times, so compare the busy fraction scaled to 20 periods.
    wrong = max(round(c * PERIODS / r) for c, _, r in (fold(busy, p) for p in WRONG))
    at = power[:rows * PERIOD].reshape(rows, PERIOD)[:, phase:phase + WIDTH]
    level = float(np.nanmedian(np.nanmax(at, axis=1))) if at.size else float("nan")
    return {"hits": hits, "best_wrong_period": wrong, "phase": phase, "busy_pct": round(100 * float(busy.mean()), 2),
            "noise": round(float(noise)), "beacon_over_noise_db": round(10 * np.log10(level / noise), 1),
            "beacons": hits >= NEED and hits - wrong >= MARGIN}


def predicted(sweep, rec):
    """Where in our recording each access point's beacon must start, from the host card's clock. One per AP."""
    fields = dict(p.split("=") for p in rec["rec"].split()[1:])
    before = rec["clock_before"]
    start = before["boottime_s"] + ((int(fields["t0"], 16) - before["cycles"]) & 0xFFFFFFFF) / CPU_HZ
    best = {}
    for scan in ("scan_before", "scan_after"):
        for ap in sweep.get(scan, {}).get("access_points", []):
            if abs(ap["mhz"] - rec["mhz"]) <= 1 and ap["interval_tu"] == 100:
                age = abs(ap["at_boottime_s"] - start)  # the nearer scan has less clock drift
                if ap["ap"] not in best or age < best[ap["ap"]][0]:
                    beacon = ap["at_boottime_s"] - (ap["tsf_us"] * 1e-6) % (PERIOD * GRID_S)
                    phase = ((beacon - start) / GRID_S) % PERIOD
                    best[ap["ap"]] = (age, int(round(phase)) % PERIOD, ap["signal_dbm"])
    return {ap: (phase, dbm) for ap, (_, phase, dbm) in best.items()}


def bursts(power, run):
    """For every phase: in how many periods does an unbroken burst start within +-NEAR of it?"""
    quiet = np.nanpercentile(power, 20)
    busy = np.nan_to_num(power) > 2.0 * quiet
    total = np.concatenate([[0], np.cumsum(busy)])
    starts = np.zeros(len(busy), bool)
    starts[:len(busy) - run + 1] = (total[run:] - total[:-run]) == run
    grid = starts[:PERIODS * PERIOD].reshape(PERIODS, PERIOD)
    near = np.zeros_like(grid)
    for k in range(-NEAR, NEAR + 1):
        near |= np.roll(grid, k, axis=1)
    return near.sum(axis=0)


def at_predicted(power, mhz, phase):
    count = bursts(power, RUN[2 if mhz < 3000 else 5])
    return int(count[phase]), float((count >= count[phase]).mean())


def fisher(chances):
    """Combined chance of independent results, by Fisher's method."""
    x = -sum(np.log(max(c, 1 / PERIOD)) for c in chances)
    term, total = 1.0, 1.0
    for k in range(1, len(chances)):
        term *= x / k
        total += term
    return float(np.exp(-x) * total)


def self_check():
    rng = np.random.default_rng(1)
    noise = lambda: rng.gamma(40, 10, PERIOD * PERIODS)
    planted = noise()
    for p in range(PERIODS):
        planted[p * PERIOD + 700:p * PERIOD + 708] += 3000
    traffic = noise()
    for start in rng.integers(0, PERIOD * PERIODS - 40, 400):  # as busy as a loaded network, no period
        traffic[start:start + rng.integers(3, 30)] += 20000
    results = {"planted beacon": judge(planted), "noise only": judge(noise()), "heavy traffic": judge(traffic)}
    for name, r in results.items():
        print(f"{name:15} {r}")
    good = results["planted beacon"]["beacons"] and abs(results["planted beacon"]["phase"] - 700) <= WIDTH
    right, wrong = at_predicted(planted, 5745, 702)[1], at_predicted(planted, 5745, 1100)[1]
    print(f"chance at the right time {right:.4f}, at a wrong time {wrong:.4f}")
    return 0 if (good and right < 0.02 and wrong > 0.5 and not results["noise only"]["beacons"]
                 and not results["heavy traffic"]["beacons"]) else 1


def main():
    if sys.argv[1:] == ["--self-check"]:
        return self_check()
    folder = Path(sys.argv[1])
    meta = json.loads((folder / "beacon_run.json").read_text())
    rows, seen = [], {}
    for n, sweep in enumerate(meta["sweeps"]):
        for rec in sweep["records"]:
            power = unpack((folder / rec["file"]).read_bytes())
            got, lock = judge(power), " lock=1 " in rec["tuned"]
            rows.append({"sweep": n, "mhz": rec["mhz"], "pll_lock": lock, **got})
            print(f"sweep {n} {rec['mhz']} MHz lock={int(lock)} hits={got['hits']:2}/20 wrong={got['best_wrong_period']:2} "
                  f"busy={got['busy_pct']:5.1f}% {'BEACONS' if got['beacons'] else '-'}")
            for ap, (phase, dbm) in predicted(sweep, rec).items():
                count, chance = at_predicted(power, rec["mhz"], phase)
                seen.setdefault((rec["mhz"], ap), []).append((count, chance, dbm))
    print("\nburst exactly when the host's Wi-Fi card says the access point's beacon must come:")
    aps = []
    for (mhz, ap), found in sorted(seen.items()):
        combined = fisher([c for _, c, _ in found])
        aps.append({"mhz": mhz, "ap": ap, "host_dbm": [d for _, _, d in found], "periods_hit": [k for k, _, _ in found],
                    "chance_each": [round(c, 5) for _, c, _ in found], "chance_combined": combined, "received": combined < 1e-3})
        print(f"  {mhz} MHz ap {ap} host {np.mean(aps[-1]['host_dbm']):.0f} dBm  periods {aps[-1]['periods_hit']}  "
              f"chance {combined:.2g}  {'RECEIVED' if combined < 1e-3 else 'not shown'}")
    (folder / "beacon_find.json").write_text(json.dumps({"recordings": rows, "access_points": aps}, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
