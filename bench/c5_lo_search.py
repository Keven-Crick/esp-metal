#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Can the mixer of an ESP32-C5 get another fraction of its PLL? Tries settings of the PLL and of its two clock blocks on the board, and listens.

  c5_lo_search.py BOARD.json IMAGE.bin --out DIR [--stages watchdog multiples clocks pll values pairs pllvalues] [--after DIR ...]
  c5_lo_search.py BOARD.json IMAGE.bin --out DIR --plan PLAN.json
  c5_lo_search.py --analyze DIR [DIR ...]
  c5_lo_search.py --self-check

IMAGE: make -C baremetal CHIP=c5 TARGET=ram APP=rf_rx MAIN=../bench/firmware/lo_search_c5_main.c. It is receive-only and runs from RAM.

How it can tell: the PLL runs 141 kHz beside 144 times 48 MHz, and 48 MHz is the chip's own crystal, whose harmonics come in everywhere. A mixer that gets r times
the PLL frequency shows one of them at r times 141 kHz: at 47 kHz on the 2.4 GHz path (a third), at 105.75 kHz on the 5 GHz path (3/4). A divider by 6 would
show it at 23.5 kHz. 144 can be divided by 2, 3, 4, 6, 8, 9, 12, 16, 18 and 24, so none of these can hide.

For each step the chip tunes afresh, changes one or two registers, listens for 66 ms and puts them back. A step only counts if the registers held the new values
right before and right after listening. The stages:
  watchdog   hang on purpose, to see that the chip's own watchdog brings it back
  multiples  the untouched receiver at each multiple of 48 MHz from 132 to 176: which fractions of the PLL does its mixer answer to by itself?
  clocks     each bit of the path's clock block, once while it runs and once with a fresh start of the block. The block of the other path is off and can't be written
  pll        each bit of the PLL's own block, except for the tuning word, in the same two ways
  values     each value of each register in the path's clock block, with a fresh start
  pairs      each two bits of it in different registers, with a fresh start
  pllvalues  each value of each register of the PLL's own block. Only if asked for: it takes half an hour, longer than all the others together

A new line is then looked at again, with the PLL elsewhere. The line of a real fraction r moves by r times what the PLL moves, and it is there whenever r times
the multiple of 48 MHz is a whole number. A spur of the PLL moves too, but it is there whenever the path's own line is, or at least has an equally strong twin on the
other side of that line. Lines from outside wander while the crystals get warmer, so each step is compared with the untouched looks right before and after it. For
lines that are too weak for one recording, all those with a certain bit changed are added up, and compared with those where it is not.

It stops for good, and the watchdog resets the chip, if anything of the transmitter is on, an answer does not come, a register does not go back, or the chip gets
warmer than 60 C. If a setting leaves the receiver deaf, the program starts afresh and goes on without it. DIR gets a folder for each start. --after DIR goes on
where an earlier run has ended, and never again changes the bits that stopped it.

With --plan it only records. PLAN is a list of steps such as {"path": 0, "multiple": 135, "beside": 770, "changes": [[99, 14, 128]], "restart": 0, "times": 8}: on the
2.4 GHz path, 770 steps of 183 Hz beside 135 times 48 MHz, with 0x80 in register 0x0E of block 0x63, eight times. Whatever else a step has is kept for the evaluation.
"""
import argparse
import contextlib
import itertools
import json
import os
import sys
import time
from collections import defaultdict
from fractions import Fraction
from functools import lru_cache
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "host")]
import c5_iq_harness as h  # noqa: E402
import ebm_stream  # noqa: E402

RATE = 500e3
WORD_HZ = 12e6 / 65536  # what one step of the tuning word moves the PLL
HOME, BESIDE, ELSEWHERE = 144, 770, -508  # the multiple of 48 MHz, and how many steps beside it: 141 kHz above, 93 kHz below
PLL, CLOCK5, CLOCK2 = 0x63, 0x65, 0x68
REGISTERS = {CLOCK2: 16, CLOCK5: 16, PLL: 32}  # to look at. Not all of them exist
TUNING_WORD = {(PLL, r) for r in (2, 3, 4, 5)}
PATHS = ((Fraction(1, 3), CLOCK2, 1), (Fraction(3, 4), CLOCK5, -1))  # what the mixer gets, the path's own clock block, the side where it shows a line above
STAGES = ("watchdog", "multiples", "clocks", "pll", "values", "pairs", "pllvalues")
MULTIPLES = range(132, 177)  # where the PLL locks
LINE, OVER = 30.0, 10.0  # a new line: so many times the median, which noise alone reaches once in 1e9, and so many times what is usual there
NOISE = 1 / np.log(2)  # the mean of noise whose median is 1
WANDER = 400.0  # Hz that a line from outside can move between two looks
RESTART = 2500.0  # Hz. Every 200 samples the chip starts its hardware sum again, and that makes lines at the multiples
HOTTEST = 60.0
PATIENCE = 12.0  # seconds until the watchdog has reset the chip


class Stop(RuntimeError):
    """The search ends here."""


class Deaf(Stop):
    """A setting has left the receiver deaf. A new start helps."""


# ---------- What to try ----------

def make(path, stage, changes=(), restart=0, multiple=HOME, beside=BESIDE, **more):
    return {"path": path, "stage": stage, "changes": [list(c) for c in changes], "restart": restart, "multiple": multiple, "beside": beside, **more}


def key(step):
    return json.dumps([step["stage"] == "again", *(step[k] for k in ("path", "changes", "restart", "multiple", "beside"))])


def flips(step, registers):
    """The bits that a step changes. registers[path][block, register]: what is in there after tuning."""
    return frozenset((b, r, 1 << k) for b, r, v in step["changes"] for k in range(8) if (v ^ registers[step["path"]][b, r]) >> k & 1)


def plan(registers, masks, stages):
    """All steps. registers, masks[path][block, register]: what is in there after tuning that path, and which bits can be written then."""
    steps = []
    for path, (_, own, _) in enumerate(PATHS):
        now, mask = registers[path], masks[path]
        bits = [(b, r, 1 << k) for b, r in sorted(set(mask) - TUNING_WORD, key=lambda x: (x[0] != own, x)) for k in range(8) if mask[b, r] >> k & 1]
        flip = lambda *some: [(b, r, now[b, r] ^ bit) for b, r, bit in some]  # noqa: E731
        single = lambda stage, those: [make(path, stage, flip(x), restart) for restart in (0, 1) for x in those]  # noqa: E731

        def values(stage, block):
            return [make(path, stage, [(b, r, v)], 1) for (b, r), m in sorted(mask.items()) if b == block and (b, r) not in TUNING_WORD for v in range(256)
                    if not (v ^ now[b, r]) & ~m and bin(v ^ now[b, r]).count("1") > 1]

        every = {
            "clocks": lambda: single("clocks", [x for x in bits if x[0] != PLL]),
            "pll": lambda: single("pll", [x for x in bits if x[0] == PLL]),
            "values": lambda: values("values", own),
            "pllvalues": lambda: values("pllvalues", PLL),
            "pairs": lambda: [make(path, "pairs", flip(x, y), 1) for x, y in itertools.combinations([x for x in bits if x[0] == own], 2) if x[1] != y[1]],
        }
        steps += [s for stage in STAGES if stage in stages and stage in every for s in every[stage]()]
    return steps


def twice(block, now, mask):
    """Is the upper half of a block the lower one again? It is if the chip looks at fewer bits of a register's number."""
    half = REGISTERS[block] // 2
    return any(mask[block, r] for r in range(half)) and all(
        mask[block, r] == mask[block, r + half] and not (now[block, r] ^ now[block, r + half]) & mask[block, r] for r in range(half))


def tune_command(step, oscillator):
    megahertz = round((step["multiple"] * 48e6 + step["beside"] * WORD_HZ) * PATHS[step["path"]][0] / 1e6)
    return f"T{step['path']}{megahertz:04d}{(step['multiple'] * 4 << 16) + step['beside'] - (1 << 24):08x}{oscillator}"


def elsewhere(step, ratio):
    """The same setting with the PLL at other places: here again, 234 kHz lower, and at up to two other multiples of 48 MHz, where a line of that fraction of the PLL
    and a spur of it can't both be there or both be missing. real, spur: which of them has to be there."""
    path, more = step["path"], dict(changes=step["changes"], restart=step["restart"])
    out = [make(path, "again", **more, real=True, spur=True), make(path, "again", **more, beside=ELSEWHERE, real=True, spur=True)]
    if ratio:
        for real in (True, False):
            k = next((k for k in sorted(range(132, 177), key=lambda k: abs(k - HOME)) if (k % ratio.denominator == 0) == real != (k % PATHS[path][0].denominator == 0)), None)
            if k:
                out.append(make(path, "again", **more, multiple=k, real=real, spur=not real))
    return out


# ---------- What came in ----------

@lru_cache(maxsize=4)
def axis(n):
    return np.hanning(n), np.fft.fftfreq(n, 1 / RATE)


@lru_cache(maxsize=4)
def restarts(n):
    """The bins at each multiple of RESTART, and those next to them."""
    k = np.round(np.arange(-RATE / 2, RATE / 2, RESTART) * n / RATE).astype(int)
    return np.array([k - 1, k, k + 1]) % n


def db(x):
    return round(10 * float(np.log10(max(x, 1e-9))), 1)


def spectrum(samples, step):
    """Power in each bin, divided by the median. And that median in dB, so how loud the noise is. With a path switched off there is so little noise that the restarts of
    the hardware sum show. Then the bins with their lines are divided by what most of these have."""
    z = np.frombuffer(samples, np.uint8).astype(np.float32).reshape(-1, 2) - 128
    z = z[:, 0] + 1j * z[:, 1]
    p = np.abs(np.fft.fft((z - z.mean()) * axis(len(z))[0])) ** 2
    noise = max(float(np.median(p)), 1e-9)
    p, k = p / noise, restarts(len(p))
    usual = float(np.median(p[k].max(axis=0)))
    if usual > 4:  # noise alone has 1.9
        p[k] /= usual
    return p, db(noise) + 6.02 * int(h.parse_kv(step["answer"]).get("shift", 0))


def widest(p, bins):
    return np.max([np.roll(p, k) for k in range(-bins, bins + 1)], axis=0)


def level(p, hz):
    """The strongest within 3 bins of that frequency."""
    k = round(hz * len(p) / RATE)
    return float(p[np.arange(k - 3, k + 4) % len(p)].max())


def peaks(p, most):
    """[(Hz, size)] of the strongest places that are not 0."""
    p, out = p.copy(), []
    while len(out) < most and p.max() > 0:
        k = int(p.argmax())
        out.append((float(axis(len(p))[1][k]), float(p[k])))
        p[np.arange(k - 6, k + 7) % len(p)] = 0
    return out


def own_line(step):
    ratio, _, side = PATHS[step["path"]]
    return side * float(ratio) * step["beside"] * WORD_HZ


def paired(step, p, hz):
    """Is there an equally strong line on the other side of the path's own line? Then both are sidebands of the PLL."""
    twin = 2 * own_line(step) - hz
    return abs(twin) < RATE / 2 - 1000 and level(p, twin) > LINE / 2 and 1 / 4 < level(p, twin) / level(p, hz) < 4


def gone(step, p):
    return level(p, own_line(step)) < LINE / 2


def fraction(hz, n):
    """The simplest fraction of 141 kHz at that place, up to 48ths, or None."""
    part = abs(hz) / (BESIDE * WORD_HZ)
    return next((Fraction(p, q) for q in range(1, 49) for p in [round(part * q)] if p and abs(p / q - part) * BESIDE * WORD_HZ <= 1.5 * RATE / n), None)


def place(step):
    return step["path"], step["multiple"], step["beside"]


class Hearing:
    """Takes the recordings in the order in which they were made. A line is new if it is neither in the mean of the untouched looks at this place of the PLL, nor near
    a line of the look right before or right after."""

    def __init__(self, judged=None):
        self.sum, self.mean, self.own, self.noise, self.near, self.open, self.found = {}, {}, {}, {}, {}, [], ([], [])
        self.judged = judged  # gets each step once it has been compared: step, spectrum, noise, new lines, and where usual ones are

    def look(self, step, p, noise):
        """The untouched receiver. Returns False, and does not count it, if the crystal's own line is missing where it has to be."""
        at, own = place(step), level(p, own_line(step))
        if step["multiple"] == HOME and own < max(LINE, np.median(self.own.get(at, [0])) / 10):
            return False
        self.own.setdefault(at, []).append(own)
        self.noise.setdefault(at, []).append(noise)
        self.sum[at] = self.sum.get(at, 0) + p
        self.mean[at] = widest(self.sum[at] / len(self.own[at]), 3)
        near = widest(np.where(p > LINE / 2, p, 0), round(WANDER * len(p) / RATE))
        self.compare(at, near)
        self.near[at] = near
        return True

    def step(self, step, p, noise):
        self.open.append((step, p, noise))

    def compare(self, at, after):
        rest = []
        for step, p, noise in self.open:
            if place(step) != at:
                rest.append((step, p, noise))
                continue
            usual = np.maximum(self.near[at], after)
            lines = peaks(np.where((p > LINE) & (p > OVER * self.mean[at]) & (p > OVER * usual) & (np.abs(axis(len(p))[1]) > 2000) & (np.abs(axis(len(p))[1]) < RATE / 2 - 100), p, 0), 8)
            if lines:
                self.found[step["path"]].append((step, lines, gone(step, p)))
            if self.judged:
                self.judged(step, p, noise, lines, usual > 0)
        self.open = rest

    def close(self):
        """There are no more looks."""
        for at in {place(step) for step, _, _ in self.open}:
            self.compare(at, self.near[at])


def groups(found, n):
    """Steps with the same new line belong together, those without the path's own line first: a mixer that gets something else loses it. Then the strongest.
    Groups with simple fractions come first. found: [(step, new lines, whether the own line is gone)]."""
    out = []
    for step, lines, _ in sorted(found, key=lambda x: (not x[2], -x[1][0][1])):
        for hz, _ in lines[:2]:
            group = next((g for g in out if abs(abs(g["hz"]) - abs(hz)) <= 3 * RATE / n and g["path"] == step["path"]), None)
            if group is None:
                out.append(group := {"hz": hz, "path": step["path"], "ratio": fraction(hz, n), "steps": []})
            group["steps"].append((step, hz))
    return sorted(out, key=lambda g: (g["ratio"].denominator if g["ratio"] else 99, -len(g["steps"])))


# ---------- Earlier runs ----------

def facts_of(run):
    return json.loads((run / "facts.json").read_text())


def registers_of(run):
    """What was in there after tuning: [path][block, register]."""
    return [{(int(k[:2], 16), int(k[3:], 16)): int(v, 16) for k, v in x.items()} for x in facts_of(run)["after_tuning"]]


def steps_of(run):
    """The steps that count, with their place in samples.u8, those that do not, because the receiver may have been deaf already, and those that must not come again."""
    good, doubt, bad, path = [], [], [], run / "steps.jsonl"
    for step in map(json.loads, path.read_text().splitlines() if path.exists() else ()):
        if "deaf_after" in step:
            last = [good[k] for k in step["deaf_after"]]
            if len(last) == 1:
                bad.append(last[0][0])
            else:
                doubt, good = [s for s, _ in last], [x for x in good if x not in last]
        elif step.get("lost"):
            bad.append(step)
        else:
            good.append((step, len(good)))
    return good, doubt, bad


def spectra(runs):
    """(step, spectrum, noise in dB) of all steps that count, in the order in which they were made."""
    for run in runs:
        good, size = steps_of(run)[0], facts_of(run)["thousands"] * 2048
        data = np.memmap(run / "samples.u8", np.uint8, "r") if good else None
        for step, k in good:
            yield (step, *spectrum(data[k * size:(k + 1) * size], step))


class Past:
    """What earlier runs have left behind. To read that can take a minute, and the chip's watchdog waits for 10 seconds. So it has to be done before the start."""

    def __init__(self, runs=()):
        self.hearing, self.done, self.doubt, self.bad = Hearing(), set(), set(), []
        for run in runs:
            _, doubt, bad = steps_of(run)
            self.doubt |= {key(s) for s in doubt}
            self.bad += [flips(s, registers_of(run)) for s in bad if s["changes"]] + [frozenset([tuple(bit)]) for bit in facts_of(run)["stopped_at"]]
        for step, p, noise in spectra(runs):
            if not step["changes"]:
                self.hearing.look(step, p, noise)
                continue
            self.done.add(key(step))
            if step["stage"] != "again":
                self.hearing.step(step, p, noise)

    def allows(self, step, registers):
        return key(step) not in self.done and not any(bits <= flips(step, registers) for bits in self.bad)


# ---------- The board ----------

class Chip:
    """The program on the board. Each answer is checked before the next command."""

    def __init__(self, link, thousands):
        self.link, self.thousands, self.at, self.frames, self.warm = link, thousands, None, None, 0.0

    def hear(self, answer, timeout=4.0):
        """The line that begins with answer, and all lines up to it."""
        lines, end = [], time.monotonic() + timeout
        while not (lines and lines[-1].startswith(answer)):
            try:
                lines.append(self.link.line(end - time.monotonic()))
            except (RuntimeError, OSError) as err:
                raise Stop(f"no {answer.strip()} from the board, last {lines[-2:]}: {str(err)[-200:]}") from None
            if lines[-1].startswith(("TRANSMIT_SETTING", "TEMP_STOP", "REFUSED")) or h.parse_kv(lines[-1]).get("tx", "0") != "0":
                raise Stop("the board says " + lines[-1])
        return lines[-1], lines

    def send(self, command):
        try:
            self.link.send(command.encode())
        except OSError as err:
            raise Stop(f"the board does not take {command[:3]}: {str(err)[-200:]}") from None

    def ask(self, command, answer):
        self.send(command)
        return self.hear(answer)[0]

    def start(self):
        self.send("G")
        if not self.hear("rf_init=", 10.0)[0].endswith("1"):
            raise Stop("the receiver did not start")

    def registers(self):
        self.send("D")
        _, lines = self.hear("DUMPED")
        return {(int(t[1], 16), r): int(v, 16) for t in map(str.split, lines) if t[:1] == ["REGS"] for r, v in enumerate(t[2:])}

    def takes(self, b, r, bit):
        """Can this bit be written? Yes if it follows and goes back five times in a row, no if it does not move. None if it changes by itself, as a status does."""
        seen = set()
        for _ in range(5):
            kv = h.parse_kv(self.ask(f"W{b:02x}{r:02x}{bit:02x}", "WRITABLE "))
            seen.add((bool(int(kv["mask"], 16) & bit), bool((int(kv["back"], 16) ^ int(kv["was"], 16)) & bit)))
            if seen == {(False, False)}:
                return False
        return True if seen == {(True, False)} else None

    def tune(self, step):
        """Returns False if the PLL does not lock there."""
        if place(step) != self.at:
            self.at = None
            for oscillator in (2, 2) if step["multiple"] != HOME else (0, 1):  # at home it is always the same one
                if " lock=1 " in self.ask(tune_command(step, oscillator), "TUNED "):
                    self.at = place(step)
                    break
        return self.at is not None

    def begin(self, step):
        if not self.tune(step):
            raise Stop(f"the PLL does not lock at {place(step)}")
        self.send(f"P{step['restart']}{self.thousands:02d}{len(step['changes'])}" + "".join(f"{b:02x}{r:02x}{v:02x}" for b, r, v in step["changes"]))

    def end(self, step, mask):
        """The frames as they came. step gets the board's line about it, and whether the new values were in force right before and right after listening."""
        step["answer"] = line = self.hear("STEP ")[0]
        size = self.thousands * 2076
        try:
            self.link._fill(size, 4.0)
        except (RuntimeError, OSError) as err:
            raise Stop(f"samples are missing: {str(err)[-200:]}") from None
        raw = bytes(self.link.buf[:size])
        del self.link.buf[:size]
        self.hear("SENT")
        self.warm = max(self.warm, int(h.parse_kv(line)["temp_c_x100"]) / 100)
        if self.warm > HOTTEST:
            raise Stop(f"{self.warm:.0f} C")
        step["in_force"] = True
        for (b, r, v), text in zip(step["changes"], line.split(" b=")[1:]):
            kv = h.parse_kv("b=" + text)
            was, got, kept, back = (int(kv[k], 16) for k in ("was", "got", "kept", "back"))
            if (back ^ was) & mask[b, r]:
                raise Stop("a register did not go back: " + line)
            step["in_force"] &= not (got ^ v | kept ^ v) & mask[b, r]
        return raw

    def samples(self, raw):
        out = []
        for k in range(0, len(raw), 2076):
            magic, version, _, _, _, seq, n, size, crc = ebm_stream.HEADER.unpack_from(raw, k)
            body = raw[k + 28:k + 2076]
            if (magic, version, n, size) != (b"EBM1", 1, 1024, 2048) or self.frames not in (None, seq) or ebm_stream.crc32c(raw[k:k + 24] + body) != crc:
                raise Stop(f"a damaged or missing frame at {seq}")
            self.frames = seq + 1
            out.append(body)
        return b"".join(out)

    def quit(self):
        self.ask("Q", "tx_touched=00000000")
        self.hear("DONE=")


def search(link, out, say, stages, past=None, thousands=32, minutes=75.0):
    """Everything from G to Q. out gets facts.json, steps.jsonl and samples.u8."""
    chip, past, masks, registers, began = Chip(link, thousands), past or Past(), ({}, {}), [], time.monotonic()
    facts, waiting, count, since, misses = {"thousands": thousands, "stopped_at": [], "unsteady": [], "twice": []}, None, 0, [], 0
    hearing = past.hearing

    def finish():
        """Judge what came last, while the chip listens to the next."""
        nonlocal waiting, count, since, misses
        if waiting is None:
            return
        (step, raw), waiting = waiting, None
        try:
            data = chip.samples(raw)
        except Stop:
            log.write(json.dumps(dict(step, lost=True)) + "\n")
            raise
        p, noise = spectrum(data, step)
        if not step["changes"]:
            if not hearing.look(step, p, noise):
                misses += 1  # one look can fail because of a burst from outside
            elif step["multiple"] == HOME:
                since, misses = [], 0
            if misses == 3:
                if since:
                    log.write(json.dumps({"deaf_after": since}) + "\n")
                raise (Deaf if since else Stop)(f"the crystal's own line is at {db(level(p, own_line(step)))} dB instead of {db(np.median(hearing.own.get(place(step), [0])))} dB, "
                                                f"{len(since)} steps after it was last there")
        elif step["stage"] != "again":
            since.append(count)
            hearing.step(step, p, noise)
        keep.write(data)
        log.write(json.dumps(step) + "\n")
        count += 1

    def do(step):
        nonlocal waiting
        try:
            chip.begin(step)
        except Stop:
            if waiting:  # then it was the step before, although its answer had still come
                log.write(json.dumps(dict(waiting[0], lost=True)) + "\n")
            raise
        finish()
        try:
            waiting = step, chip.end(step, masks[step["path"]])
        except Stop:
            log.write(json.dumps(dict(step, lost=True)) + "\n")
            raise

    def look(path, times, **where):
        for _ in range(times):
            do(make(path, "usual", **where))

    def settings():
        """What is in the registers after tuning each path."""
        out = []
        for path in (0, 1):
            if not chip.tune(make(path, "usual")):
                raise Stop(f"the PLL does not lock at home on path {path}")
            out.append(chip.registers())
        return out

    def differ(before, now, path, b, r):
        return before[path][b, r] ^ now[path][b, r]

    chip.start()
    settings()  # once before it counts, because each path also leaves something for the other
    several = [settings() for _ in range(4)]
    registers += several[0]
    with open(out / "steps.jsonl", "w") as log, open(out / "samples.u8", "wb") as keep:
        try:
            for path, b, r, bit in ((path, b, r, 1 << k) for path in (0, 1) for b in REGISTERS for r in range(REGISTERS[b]) for k in range(8)):
                masks[path].setdefault((b, r), 0)
                if frozenset([(b, r, bit)]) in past.bad:
                    continue
                facts["stopped_at"] = [(b, r, bit)]
                chip.tune(make(path, "usual"))  # does something only when the path changes
                takes = None if any(differ(several[0], x, path, b, r) & bit for x in several) else chip.takes(b, r, bit)
                masks[path][b, r] |= bit if takes else 0
                if takes is None:
                    facts["unsteady"].append(f"{path}/{b:02x}:{r:02x}={bit:02x}")
            facts["stopped_at"] = []
            first, second = settings(), settings()  # a value that the chip finds by itself can be another one once, but not twice
            changed = sorted({f"{b:02x}:{r:02x}" for path in (0, 1) for (b, r), m in masks[path].items() if differ(registers, first, path, b, r) & differ(registers, second, path, b, r) & m})
            if changed:
                raise Stop(f"these registers did not go back after each of their bits had been tried: {', '.join(changed)}")
            for path, b in ((path, b) for path in (0, 1) for b in REGISTERS):
                if twice(b, registers[path], masks[path]):
                    facts["twice"].append(f"{path}/{b:02x}")
                    masks[path].update({(b, r): 0 for r in range(REGISTERS[b] // 2, REGISTERS[b])})
        finally:
            steps = [s for s in plan(registers, masks, stages) if past.allows(s, registers)]
            facts.update(writable=[{f"{b:02x}:{r:02x}": f"{m:02x}" for (b, r), m in x.items()} for x in masks], steps=len(steps),
                         after_tuning=[{f"{b:02x}:{r:02x}": f"{v:02x}" for (b, r), v in x.items()} for x in registers])
            (out / "facts.json").write_text(json.dumps(facts, indent=1) + "\n")
        for path, (_, own, _) in enumerate(PATHS):
            say(f"path {path}: {sum(bin(m).count('1') for (b, _), m in masks[path].items() if b == own)} bits of its clock block {own:02x} can be written, "
                f"{sum(bin(m).count('1') for (b, _), m in masks[path].items() if b == PLL)} of the PLL")
        looks = 16 * len(MULTIPLES) if "multiples" in stages else 0
        say(f"{len(facts['unsteady'])} bits change by themselves and are left out. {len(steps)} steps, about {(len(steps) * 1.04 + looks) * (0.0175 + thousands * 0.0055) / 60:.0f} minutes")
        for path in (0, 1):
            those = [s for s in steps if s["path"] == path]
            for k in MULTIPLES if "multiples" in stages else ():
                if len(hearing.own.get((path, k, BESIDE), ())) < 8 and chip.tune(make(path, "usual", multiple=k)):
                    look(path, 8, multiple=k)
            look(path, 8)
            for k, step in enumerate(those):
                if misses or k % 32 == 31:
                    look(path, 1)
                if k % 500 == 499:
                    say(f"path {path}: {k + 1} of {len(those)} steps, {len(hearing.found[path])} with a new line, {chip.warm:.0f} C, {(time.monotonic() - began) / 60:.0f} minutes")
                if time.monotonic() - began > 60 * minutes:
                    raise Stop(f"{minutes:.0f} minutes are over")
                do(step)
                if key(step) in past.doubt:
                    look(path, 3)
            look(path, 4)
            finish()
            again = [t for g in groups(hearing.found[path], thousands * 1024)[:40] for s, _ in g["steps"][:6] for t in elsewhere(s, g["ratio"]) if past.allows(t, registers)]
            for where, some in itertools.groupby(sorted({key(t): t for t in again}.values(), key=place), key=place):
                look(path, 4, multiple=where[1], beside=where[2])
                for t in some:
                    do(t)
            look(path, 3)
            finish()
    chip.quit()
    return {"steps": count, "warmest_c": chip.warm, "minutes": round((time.monotonic() - began) / 60, 1)}


def record(link, out, say, plan, thousands=32):
    """No search, only the steps of a plan in their order. out gets the same files."""
    chip, count, waiting = Chip(link, thousands), 0, None
    steps = [make(**{"stage": "plan", **{k: v for k, v in step.items() if k != "times"}}) for step in plan for _ in range(step.get("times", 1))]
    (out / "facts.json").write_text(json.dumps({"thousands": thousands, "plan": plan, "steps": len(steps), "stopped_at": [], "writable": [{}, {}], "after_tuning": [{}, {}]}, indent=1) + "\n")
    say(f"{len(steps)} steps, about {len(steps) * (0.0175 + thousands * 0.0055) / 60:.0f} minutes")
    chip.start()
    with open(out / "steps.jsonl", "w") as log, open(out / "samples.u8", "wb") as keep:
        for step in steps + [None]:
            if step:
                if not chip.tune(step):
                    say(f"the PLL does not lock at {place(step)}")
                    continue
                chip.begin(step)
            if waiting:  # while the chip listens to the next
                keep.write(chip.samples(waiting[1]))
                log.write(json.dumps(waiting[0]) + "\n")
                count += 1
            waiting = step and (step, chip.end(step, defaultdict(lambda: 255)))
    chip.quit()
    return {"steps": count, "warmest_c": chip.warm}


def rounds(start, out, say, stages, runs=(), **more):
    """search() until it is through, with a new start whenever a setting has left the receiver deaf. start() loads the program and gives the link to it. runs: the
    folders of earlier ones."""
    runs, ends = list(runs), []
    for number in range(1, 41):
        run, past = out / str(number), Past(runs)
        run.mkdir(parents=True)
        with start() as link:
            try:
                return ends + [search(link, run, say, stages, past, **more)]
            except Deaf as deaf:
                ends.append({"deaf": str(deaf)})
                say("starting again:", str(deaf))
                Chip(link, 0).quit()  # after what it is still doing
        runs.append(run)
    raise Stop("too many settings leave the receiver deaf")


# ---------- The result, from the recordings ----------

def weak_lines(stacks, own_db):
    """Lines in the mean of all recordings with a bit changed that are not in the mean of the others. stacks[path, block, register, bit]: [sum, count] of both."""
    out, least = {}, {}
    for (path, b, r, bit), ((with_sum, many), (without_sum, others)) in stacks.items():
        if min(many, others) < 32:
            continue
        a, c = with_sum / many, without_sum / others
        noise = 8 * NOISE * np.sqrt(1 / many + 1 / others)  # 8 standard deviations: noise alone gets there in 1 of 1000 searches
        least[path] = max(least.get(path, -99), db(noise) - own_db[path])
        for hz, size in peaks(np.where((a > NOISE + noise) & (a > c + noise) & (a > 1.5 * widest(c, 1)) & (np.abs(axis(len(a))[1]) > 2000), a, 0), 4):
            f = fraction(hz, len(a))
            line = out.setdefault((path, round(hz)), {"path": path, "khz": round(hz / 1e3, 3), "ratio": str(f) if f else None, "bits": {}})
            line["bits"][f"{b:02x}:{r:02x}.{bit}"] = round(db(size - NOISE) - own_db[path], 1)
    return sorted(out.values(), key=lambda x: (x["path"], -max(x["bits"].values()))), least


def answers(means, path):
    """Which fractions of the PLL does a mixer answer to, besides its own? means[multiple]: the mean of the spectra at that multiple of 48 MHz, and of how many.

    A real answer has its line only where that fraction of the multiple is a whole number, or half or a quarter of one, because the chip has weaker lines at 24 and
    12 MHz as well. How strong it is depends on that harmonic of the crystal. Spurs of the PLL are sidebands of the path's own line: a pair, equally far from it on both
    sides and equally strong, and always weaker than it by as much. Most are there wherever the own line is, but some only at multiples of 4. So three things tell them
    apart: whether there is such a pair, others, the multiples without such a harmonic where a spur would stand out, and how different the line is from the own one."""
    ratio, _, side = PATHS[path]

    def line(k, r, turned):
        """dB over the noise, or None."""
        (m, looks), hz = means[k], (-1 if turned else 1) * side * float(r) * BESIDE * WORD_HZ
        here = np.arange(-200, 201) + round(hz * len(m) / RATE)
        over = level(m, hz) / np.median(m[here[np.abs(np.arange(-200, 201)) > 8] % len(m)]) - 1
        return db(over * NOISE) if over > 9 / np.sqrt(looks) else None

    own = {k: x for k in means if (ratio * k).denominator == 1 for x in [line(k, ratio, False)] if x is not None}
    out = []
    for r, turned in itertools.product(sorted({Fraction(k, q) for q in (12, 9, 10) for k in range(1, 21)}), (False, True)):
        if float(r) * BESIDE * WORD_HZ > 0.48 * RATE or (r, turned) == (ratio, False):
            continue
        whole = {k: line(k, r, turned) for k in means if (r * k).denominator == 1}
        there = {k: x for k, x in whole.items() if x is not None}
        against = [there[k] - own[k] for k in there if k in own]
        if not against:
            continue
        visible = [k for k in own if (r * k).denominator != 1 and own[k] + np.median(against) > db(9 / np.sqrt(means[k][1]) * NOISE) + 3]
        out.append({"ratio": str(r), "turned": turned, "there": len(there), "of": len(whole), "others": sum(line(k, r, turned) is not None for k in visible), "of_others": len(visible),
                    "db": round(float(np.median(list(there.values()))), 1), "against_own_db": [round(min(against), 1), round(max(against), 1)], "at": there})
    lines = {(-1 if x["turned"] else 1) * Fraction(x["ratio"]): x for x in out}
    for r, x in lines.items():
        twin = lines.get(2 * ratio - r, {"at": {}})
        both = [(x["at"][k] - own[k], twin["at"][k] - own[k]) for k in x["at"] if k in twin["at"] and k in own]
        x["sidebands"] = len(both) >= 3 and bool(np.ptp(both, axis=0).max() < 4 and abs(np.diff(np.mean(both, axis=0))[0]) < 4)
    return out


def tell_answers(path, what, found, say):
    for x in found:
        say(f"path {path} {what}: {x['ratio']} of the PLL{', turned round' if x['turned'] else ''}: a line at {x['there']} of {x['of']} multiples where it can be, {x['db']} dB over the noise, "
            f"{x['against_own_db'][0]} to {x['against_own_db'][1]} dB against the own line. "
            + ("There is one as strong on the other side of the own line: SIDEBANDS OF THE PLL" if x["sidebands"] else f"At {x['others']} of {x['of_others']} others where a spur would stand out"))


def survey(runs, say=print):
    """For recordings by plan: what the mixers answer to with each setting."""
    sums = {}
    for s, p, _ in spectra(runs):
        if s["beside"] == BESIDE and s["in_force"]:
            one = sums.setdefault((s["path"], setting(s["changes"]) or "untouched", s["restart"]), {}).setdefault(s["multiple"], [0, 0])
            one[0], one[1] = one[0] + p, one[1] + 1
    result = []
    for (path, what, restart), some in sums.items():
        found = answers({k: (m / c, c) for k, (m, c) in some.items()}, path)
        tell_answers(path, what + (", fresh start" if restart else ""), found, say)
        result.append({"path": path, "setting": what, "fresh_start": restart, "multiples": len(some), "answers": found})
    return {"runs": [str(run) for run in runs], "survey": result}


def setting(changes):
    return " ".join(f"{b:02x}:{r:02x}={v:02x}" for b, r, v in changes)


def analyze(runs, say=print):
    runs = [run for run in runs if (run / "facts.json").exists() and steps_of(run)[0]]
    if not runs:
        say("nothing recorded")
        return {}
    now, n = registers_of(runs[-1]), facts_of(runs[-1])["thousands"] * 1024
    again, counts, silent, stacks = {}, {}, [], {}

    def judged(s, p, noise, lines, usual):
        path, at, own, no_line = s["path"], place(s), level(p, own_line(s)), gone(s, p)
        c = counts.setdefault((path, s["stage"]), {"steps": 0, "not in force": 0, "own line gone": 0, "own line 10 dB weaker": 0, "new line": 0})
        c["steps"] += 1
        if not s["in_force"]:
            c["not in force"] += 1
            return
        louder = noise - float(np.median(hearing.noise[at]))
        c["own line gone"] += no_line
        c["own line 10 dB weaker"] += bool(not no_line and own < np.median(hearing.own[at]) / 10)
        c["new line"] += bool(lines)
        if no_line and (s["stage"] in ("clocks", "pll") or louder > -6):
            silent.append({"path": path, "fresh_start": s["restart"], "setting": setting(s["changes"]), "noise_db": round(louder, 1)})
        b, r, v = s["changes"][0]
        if s["restart"] and s["stage"] in ("clocks", "values") and b == PATHS[path][1]:
            changed, p = v ^ now[path][b, r], np.where(usual, NOISE, np.minimum(p, LINE))  # so that no single recording can stand out
            for bit in range(8):
                part = stacks.setdefault((path, b, r, bit), [[0, 0], [0, 0]])[0 if changed >> bit & 1 else 1]
                part[0], part[1] = part[0] + p, part[1] + 1

    hearing = Hearing(judged)
    for s, p, noise in spectra(runs):
        if not s["changes"]:
            hearing.look(s, p, noise)
        elif s["stage"] == "again":
            again[key(s)] = p.astype(np.float32)
        else:
            hearing.step(s, p, noise)
    hearing.close()
    home = [(path, HOME, BESIDE) for path in (0, 1)]
    own_db = [db(np.median(hearing.own[at])) if at in hearing.own else 0.0 for at in home]
    weak, least = weak_lines(stacks, own_db)
    result = {"runs": [str(run) for run in runs], "own_line_db": {f"{PATHS[at[0]][0]} of {at[1]} x 48 MHz {at[2] * WORD_HZ / 1e3:+.0f} kHz": db(np.median(v)) for at, v in hearing.own.items()},
              "counts": [{"path": path, "stage": stage, **c} for (path, stage), c in counts.items()], "settings_without_own_line": silent,
              "weakest_line_in_one_recording_db": [round(db(LINE) - x, 1) for x in own_db], "weakest_line_in_the_sum_db": least, "weak_lines": weak,
              "untouched_mixers": [answers({at[1]: (m / len(hearing.own[at]), len(hearing.own[at])) for at, m in hearing.sum.items() if at[0] == path and at[2] == BESIDE}, path) for path in (0, 1)],
              "lines": []}
    for g in groups([x for some in hearing.found for x in some if x[0]["in_force"]], n):
        kinds = {}
        for s, hz in g["steps"]:
            tests = elsewhere(s, g["ratio"])
            looks = [(again.get(key(t)), hearing.mean.get(place(t)), hz * t["beside"] / BESIDE) for t in tests]
            if any(p is None or u is None for p, u, _ in looks):
                continue
            there = [level(p, at) > max(LINE / 2, 3 * level(u, at)) for p, u, at in looks]
            kind = ("not again" if not there[0] else "fixed" if not there[1] and level(looks[1][0], hz) > LINE / 2 else "does not follow the PLL" if not there[1] else
                    "pair of spurs of the PLL" if all(paired(t, p, at) for t, (p, _, at), yes in zip(tests, looks, there) if yes) else
                    "could also be a spur of the PLL" if len(tests) == 2 else "FRACTION OF THE PLL" if there == [t["real"] for t in tests] else
                    "spur of the PLL" if there == [t["spur"] for t in tests] else "unclear")
            kinds.setdefault(kind, []).append(s)
        result["lines"].append({"khz": round(g["hz"] / 1e3, 3), "path": g["path"], "ratio": str(g["ratio"]) if g["ratio"] else None, "steps": len(g["steps"]),
                                "looked_at_again": {kind: [s["changes"] for s in v] for kind, v in kinds.items()}})
    result["fractions"] = [x for x in result["lines"] if "FRACTION OF THE PLL" in x["looked_at_again"]]

    say("the crystal's own line, in dB over the noise: " + ", ".join(f"{k}: {v}" for k, v in result["own_line_db"].items()))
    say(f"weakest line that one recording shows, against the own line: {result['weakest_line_in_one_recording_db']} dB. The sums: {least} dB")
    for c in result["counts"]:
        say(", ".join(f"{k} {v}" for k, v in c.items()))
    for path, found in enumerate(result["untouched_mixers"]):
        tell_answers(path, "untouched", found, say)
    alive = [x for x in silent if x["noise_db"] > -6]
    say(f"{len(silent)} settings without the own line, {len(alive)} of them with the receiver still on: " + ", ".join(f"{x['setting']} (path {x['path']}, {x['noise_db']:+.0f} dB)" for x in alive[:40]))
    for x in result["lines"][:60]:
        say(f"path {x['path']}: {x['steps']} steps with a new line at {x['khz']} kHz" + (f" = {x['ratio']} of the PLL" if x["ratio"] else "") + ". Again: "
            + ("; ".join(f"{kind}: " + ", ".join(map(setting, some)) for kind, some in x["looked_at_again"].items()) or "not looked"))
    for x in weak[:40]:
        say(f"path {x['path']}: a weak line at {x['khz']} kHz" + (f" = {x['ratio']} of the PLL" if x["ratio"] else "") + f" with {x['bits']}")
    say(f"C5_LO_SEARCH fractions={len(result['fractions'])} weak_lines={len(weak)}")
    return result


# ---------- Without a board ----------

class Pretend:
    """Answers like the program on the board. Its mixer gets what mixer(registers, path, pll) says: [(fraction of the PLL, size)]. With a negative size it comes in turned
    round. As on the chip, the clock block of the other path is off. And on path 0 there is a line from outside that wanders."""

    def __init__(self, mixer, masks, trouble=None):
        self.mixer, self.masks, self.trouble, self.buf, self.lines, self.frames, self.count, self.path = mixer, masks, trouble, bytearray(), [], 0, 0, 0
        self.rng = np.random.default_rng(1)
        self.registers = {(b, r): 0x5A for b in REGISTERS for r in range(REGISTERS[b])}

    def on(self, at):
        return at[0] in (PLL, PATHS[self.path][1])

    def read(self, at):
        """Register 10 of the PLL is a status. Half of it is different each time."""
        return self.registers[at] ^ (int(self.rng.integers(16)) if at == (PLL, 10) else 0) if self.on(at) else 0

    def line(self, timeout=0):
        if not self.lines:
            raise RuntimeError("serial timeout")
        return self.lines.pop(0)

    def _fill(self, need, timeout=0):
        if len(self.buf) < need:
            raise RuntimeError("serial timeout")

    def send(self, data):
        c, now = data.decode(), self.registers
        if c[0] == "G":
            self.lines += ["rf_init=00000001"]
        elif c[0] == "T":
            self.path, self.pll = int(c[1]), (int(c[6:14], 16) + (1 << 24)) * WORD_HZ
            self.lines += ["TUNED lock=1 tx=0"]
        elif c[0] == "D":
            self.lines += [f"REGS {b:02x} " + " ".join(f"{self.read((b, r)):02x}" for r in range(REGISTERS[b])) for b in REGISTERS] + ["DUMPED"]
        elif c[0] == "W":
            at, bit = (int(c[1:3], 16), int(c[3:5], 16)), int(c[5:7], 16)
            what, was, then = self.trouble(at) if self.trouble else "", self.read(at), self.read(at)
            if what == "stuck" and bit == 1 and self.on(at):  # trying this bit changes another one
                now[at] ^= 0x20
            if not (what == "silent" and bit == 1):
                takes = self.masks.get(at, 0) if self.on(at) else 0
                self.lines += [f"WRITABLE {c[1:3]}:{c[3:5]} was={was:02x} mask={(takes | was ^ then) & bit:02x} back={self.read(at):02x} tx=0"]
        elif c[0] == "P":
            self.count += 1
            what = self.trouble(self.count) if self.trouble else ""
            if what == "gone":
                raise OSError("device disconnected")
            changes = [tuple(bytes.fromhex(c[k:k + 6])) for k in range(5, len(c), 6)]
            n, then = int(c[2:4]) * 1024, {**now, **{(b, r): v for b, r, v in changes if what != "forgets"}}
            t, z = np.arange(n) / RATE, self.rng.normal(0, 8, n) + 1j * self.rng.normal(0, 8, n)
            if self.path == 0:
                z += 7 * np.exp(2j * np.pi * (9000 + 1000 * np.sin(self.count / 60)) * t)
            some = self.mixer(then, self.path, self.pll)
            if not some:  # a path that is off: the noise goes, the restarts of the hardware sum show
                z = z / 8
                z[::round(RATE / RESTART)] += 30
            for ratio, size in some + ([(1 / 3 + 5e-6, 9)] if what == "burst" else []):
                beside = ratio * self.pll - round(ratio * self.pll / 48e6) * 48e6
                if abs(beside) < RATE / 2:
                    z += abs(size) * np.exp(2j * np.pi * (1 if size > 0 else -1) * PATHS[self.path][2] * beside * t)
            z = np.clip(np.round(np.stack([z.real, z.imag], 1) + 128), 0, 255).astype(np.uint8).tobytes()
            told = "".join(f" b={b:02x}:{r:02x} was={now[b, r]:02x} set={v:02x} got={then[b, r]:02x} kept={then[b, r]:02x} back={(v if what == 'stuck' else now[b, r]):02x}" for b, r, v in changes)
            if what == "silent":
                return
            self.lines += [f"STEP lock=1 shift=0 temp_c_x100={7000 if what == 'hot' else 3000} tx={int(what == 'tx')}{told}", "SENT"]
            for k in range(0, len(z), 2048):
                head = ebm_stream.HEADER.pack(b"EBM1", 1, 0, 0, 0, self.frames, 1024, 2048, 0)[:24]
                self.buf += head + ebm_stream.crc32c(head + z[k:k + 2048]).to_bytes(4, "little") + z[k:k + 2048]
                self.frames += 1
        else:
            self.lines += ["tx_touched=00000000", "DONE=00000060"]


def self_check():
    import tempfile
    start = [Pretend(None, None).registers] * 2
    masks, quiet = {(CLOCK2, 1): 0x03, (CLOCK2, 7): 0x0C, (CLOCK5, 2): 0xFF, (CLOCK5, 4): 0x31, (PLL, 19): 0x0C}, lambda *x: None

    def every(masks, stages):
        """The bits of all steps that there have to be."""
        return [flips(s, start) for s in plan(start, [{at: m for at, m in masks.items() if at[0] in (PLL, own)} for _, own, _ in PATHS], stages)]

    def mixer(now, path, pll):
        """0x68:7 = 0x56 divides by 6. Two bits of 0x65:4 together divide by 2. Without bit 1 of 0x68:1 there is nothing. Bit 2 of 0x63:19 makes spurs at half the
        distance, and without bit 3 they are there at multiples of 4. Bit 3 of 0x65:2 lets 5/12 through, far below the noise of one recording. And path 1 always gets
        a quarter as well, turned round."""
        if path == 0 and not now[CLOCK2, 1] & 2:
            return []
        ratio = Fraction(1, 6) if path == 0 and now[CLOCK2, 7] & 0x0C == 4 else Fraction(1, 2) if path == 1 and now[CLOCK5, 4] & 0x31 == 0x21 else PATHS[path][0]
        multiple = round(pll / 48e6)
        half = [(float(ratio) + s * (pll - multiple * 48e6) / 2 / pll, 4) for s in (-1, 1)] if now[PLL, 19] & 4 or not (now[PLL, 19] & 8 or multiple % 4) else []
        return [(float(ratio), 6)] + half + ([(1 / 4, -3)] if path == 1 else []) + ([(5 / 12, 0.25)] if path == 1 and not now[CLOCK5, 2] & 8 else [])

    def run(out, stages, runs=(), masks=masks, trouble=None):
        links = []
        try:
            return rounds(lambda: contextlib.nullcontext(links.append(Pretend(mixer, masks, trouble)) or links[-1]), out, quiet, stages, runs, thousands=8), links
        except Stop as stop:
            return stop, links

    def tried(folder):
        """The bits of every step that counts."""
        return [flips(s, start) for n in sorted(folder.iterdir()) for s, _ in steps_of(n)[0] if s["changes"]]

    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder)
        burst = 8 * len(MULTIPLES) + 8 + 2 * 4 + 2  # a bit of the PLL on path 0 that does nothing
        run(out / "all", STAGES, trouble=lambda k: "burst" if k == burst else "")
        got = json.loads(json.dumps(analyze([out / "all" / "1"], quiet)))
        kinds = {(x["path"], x["ratio"]): list(x["looked_at_again"]) for x in got["lines"]}
        right = {(x["path"], x["ratio"]): x["looked_at_again"]["FRACTION OF THE PLL"] for x in got["fractions"]}
        assert right == {(0, "1/6"): [[[CLOCK2, 7, 0x56]]], (1, "1/2"): [[[CLOCK5, 4, 0x6B]]]}, (right, got)
        assert kinds[0, "5/6"] == kinds[1, "5/4"] == ["pair of spurs of the PLL"] and ["not again"] in kinds.values(), kinds
        assert not any("fixed" in x for x in kinds.values()), "the restarts of the hardware sum are no new lines"
        assert not [x for x in got["lines"] if x["path"] == 0 and 7.5 < x["khz"] < 10.5], "the line that wanders is no new one"
        assert [(x["path"], x["ratio"], list(x["bits"])) for x in got["weak_lines"]] == [(1, "5/12", ["65:02.3"])], got["weak_lines"]
        assert [[(x["ratio"], x["turned"], x["there"], x["of"], x["others"], x["sidebands"]) for x in some] for some in got["untouched_mixers"]] == [[], [("1/4", True, 12, 12, 0, False)]], got["untouched_mixers"]
        assert sorted(map(sorted, every(masks, STAGES))) == sorted(sorted(flips(s, start)) for s, _ in steps_of(out / "all" / "1")[0] if s["changes"] and s["stage"] != "again")
        # by plan: bit 2 of 0x63:19 makes spurs, which are there at odd multiples of 3 as well. The divider by 6 is not
        (out / "plan").mkdir()
        wanted = [dict(path=0, multiple=k, beside=BESIDE, changes=c, restart=0, times=2) for c in ([[PLL, 19, 0x5E]], [[CLOCK2, 7, 0x56]]) for k in range(132, 177, 3)]
        made = record(Pretend(mixer, masks), out / "plan", quiet, wanted, thousands=8)
        spur, divider = (x["answers"] for x in survey([out / "plan"], quiet)["survey"])
        assert made["steps"] == 60 and [(x["ratio"], x["others"] == x["of_others"] > 5, x["sidebands"]) for x in spur] == [("1/6", True, True), ("5/6", True, True)] and divider == [], (made, spur, divider)
        # a setting that is no longer there while the chip listens does not count
        run(out / "forgets", ["clocks"], trouble=lambda k: "forgets")
        assert all(c["steps"] == c["not in force"] > 0 for c in analyze([out / "forgets" / "1"], quiet)["counts"])
        for what, words in (("tx", "the board says"), ("silent", "no STEP"), ("hot", "70 C"), ("stuck", "did not go back")):
            stop, links = run(out / what, ["clocks"], trouble=lambda k: what if k == 12 else "")
            assert isinstance(stop, Stop) and words in str(stop) and len(links) == 1 and links[0].count == 12, (what, stop)
        # a status that changes by itself does not stop it, and is not tried
        unsteady = facts_of(out / "all" / "1")["unsteady"]
        assert unsteady and all(x[1:].startswith("/63:0a=") for x in unsteady) and not any((b, r) == (PLL, 10) for bits in tried(out / "all") for b, r, _ in bits), unsteady
        stop, _ = run(out / "changed", ["clocks"], trouble=lambda k: "stuck" if k == (CLOCK5, 4) else "")
        assert "did not go back after each of their bits" in str(stop) and "65:04" in str(stop), stop
        # if already the first step stops it, there is a result all the same
        run(out / "first", ["clocks"], trouble=lambda k: "silent" if k == 9 else "")
        assert analyze([out / "first" / "1"], quiet)["lines"] == [] and len(steps_of(out / "first" / "1")[2]) == 1
        # if the chip does not even take the next command, it was the step before
        stop, links = run(out / "gone", ["clocks"], trouble=lambda k: "gone" if k == 12 else "")
        assert "does not take P" in str(stop) and links[0].count == 12 and steps_of(out / "gone" / "1")[2][0]["changes"] == steps_of(out / "forgets" / "1")[0][10][0]["changes"], stop
        # what has stopped it never comes again, neither alone nor together with something else
        bad = flips(steps_of(out / "silent" / "1")[2][0], start)
        run(out / "after", STAGES[2:], [out / "silent" / "1"])
        assert len(bad) == 1 and len(tried(out / "after")) > 250 and not any(bad <= x for x in tried(out / "after")), bad
        stop, _ = run(out / "bit", ["clocks"], trouble=lambda k: "silent" if k == (CLOCK5, 4) else "")
        assert "no WRITABLE" in str(stop) and facts_of(out / "bit" / "1")["stopped_at"] == [[CLOCK5, 4, 1]], stop
        run(out / "bit2", ["clocks"], [out / "bit" / "1"])
        assert {(CLOCK5, 4, 16)} in tried(out / "bit2") and {(CLOCK5, 4, 1)} not in tried(out / "bit2")
        # a block that shows its registers twice
        run(out / "twice", ["clocks"], masks={**masks, **{(b, r + 8): m for (b, r), m in masks.items() if b == CLOCK2}})
        assert sorted(map(sorted, tried(out / "twice"))) == sorted(map(sorted, every(masks, ["clocks"])))

        class Fragile(Pretend):
            """One bit leaves it deaf until the next start. And now and then a burst from outside covers everything for a moment."""

            def send(self, data):
                if data[:1] == b"P" and b"65045b" in data:
                    self.mixer = lambda *x: []
                here, self.mixer = self.mixer, self.mixer if self.count % 9 else lambda *x: []
                super().send(data)
                self.mixer = here

        ends = rounds(lambda: contextlib.nullcontext(Fragile(mixer, masks)), out / "deaf", quiet, ["clocks"], thousands=8)
        assert len(ends) == 3 and [x for x in every(masks, ["clocks"]) if x not in tried(out / "deaf")] == [] and tried(out / "deaf").count({(CLOCK5, 4, 1)}) == 1, ends
    print("C5_LO_SEARCH_SELF_CHECK_PASS")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board", nargs="?")
    ap.add_argument("image", nargs="?")
    ap.add_argument("--out")
    ap.add_argument("--stages", nargs="+", default=STAGES[:-1], choices=STAGES)
    ap.add_argument("--plan")
    ap.add_argument("--after", nargs="+", default=[])
    ap.add_argument("--analyze", nargs="+")
    ap.add_argument("--self-check", action="store_true")
    args = ap.parse_args()

    def judge(runs, say=print):
        return (survey if "plan" in facts_of(runs[-1]) else analyze)(runs, say) if runs else {}

    def runs_in(folders):
        runs = [run for folder in folders for run in sorted((x for x in Path(folder).iterdir() if (x / "facts.json").exists()), key=lambda x: int(x.name))]
        for run in runs:
            if not isinstance(facts_of(run)["writable"], list):
                ap.error(f"{run} was recorded before the chip said whether a setting was in force. It can't be used")
        return runs

    if args.self_check:
        return self_check()
    if args.analyze:
        (Path(args.analyze[-1]) / "result.json").write_text(json.dumps(judge(runs_in(args.analyze)), indent=1) + "\n")
        return 0
    if not (args.board and args.image and args.out):
        ap.error("provide BOARD.json IMAGE.bin --out DIR")
    import serial
    from board import Board, Refused, say, sha256, utc
    os.umask(0o077)
    out, before, plan = Path(args.out), runs_in(args.after), json.loads(Path(args.plan).read_text()) if args.plan else None
    out.mkdir(parents=True, exist_ok=False)
    board, fresh = Board(args.board, out), True
    report = {"started": utc(), "board": board.name, "image_sha256": sha256(args.image), "flash_written": False, "stages": ["plan"] if plan else list(args.stages), "ended": False}

    @contextlib.contextmanager
    def start():
        nonlocal fresh
        if not fresh:
            board.restart()
        fresh = False
        board.esptool("load", "load_ram", args.image, stub=False, timeout=90)
        board.wait_idle()
        with serial.Serial(None, 115200, timeout=0.05, write_timeout=2, exclusive=True) as port:
            port.port = board.port
            port.open()  # Linux switches RTS and DTR on
            port.rts = False  # has to be the first to go: RTS without DTR resets the chip
            port.dtr = False
            time.sleep(0.3)
            yield h.ProbeLink(port)

    def hang():
        """Seconds until the watchdog has reset a chip that hangs."""
        nonlocal fresh
        with start() as link:
            chip, node, text = Chip(link, 32), board.node(), b""
            chip.start()
            chip.ask("H", "HANGING")
            began = time.monotonic()
            while b"rst:" not in text and board.node() == node:  # it either says so or leaves USB for a moment
                if time.monotonic() - began > 2 * PATIENCE:
                    raise Stop("the watchdog does not reset a chip that hangs")
                try:
                    text = (text + link.port.read(4096))[-4096:]
                except OSError:
                    break
            seconds = round(time.monotonic() - began, 1)
        if seconds < PATIENCE / 2:
            raise Stop(f"the hanging chip was gone after {seconds} s. That was not its watchdog, which waits for 10")
        board.wait_idle(old_node=None if b"rst:" in text else node)
        fresh = True
        return seconds

    try:
        with board.locked():
            try:
                if "watchdog" in args.stages:
                    report["watchdog_reset_after_s"] = hang()
                    say("the watchdog has reset the hanging chip after", report["watchdog_reset_after_s"], "s")
                if plan:
                    (out / "1").mkdir()
                    with start() as link:
                        report["runs"] = [record(link, out / "1", say, plan)]
                elif set(args.stages) - {"watchdog"}:
                    report["runs"] = rounds(start, out, say, args.stages, before)
                report["ended"] = True
            finally:
                if not report["ended"]:
                    say("waiting for the watchdog")
                    time.sleep(PATIENCE)
                    board.wait_idle()
                board.restart()
    except (Stop, Refused, RuntimeError, OSError) as err:
        report["error"] = str(err)[-600:]
        say("STOPPED", report["error"])
    finally:
        report["finished"] = utc()
        (out / "run.json").write_text(json.dumps(report, indent=1) + "\n")
    if set(args.stages) - {"watchdog"}:
        (out / "result.json").write_text(json.dumps(judge(before + runs_in([out]), say), indent=1) + "\n")
    print("C5_LO_SEARCH_" + ("DONE" if report["ended"] else "STOPPED"))
    return 0 if report["ended"] else 1


if __name__ == "__main__":
    sys.exit(main())
