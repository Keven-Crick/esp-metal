#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Load the images of this benchmark into an ESP32-S3, record what they send, and check every sample. README.md says how to build them.

  verify.py PORT IMAGE.bin ...          all tests of each image, 60 s each
  verify.py PORT IMAGE.bin ... --quick  the same with 5 s each
  verify.py --check RECORDING.bin ...   check recordings again that --save has kept
  verify.py --self-test                 does this program notice errors? Needs no board

The images only go into RAM, and the flash stays as it is. Run this with the Python that has esptool, which brings pyserial along. USB OTG only works with Linux.

Nothing is taken from the programs but what they have sent. The samples, the filter and the checksums are computed here once more, from the words in README.md. A
stream is only right if every checksum is right, no frame is missing, every sample is exactly the expected one, and it took long enough on the clock of this PC."""
import argparse
import bisect
import json
import os
import random
import re
import select
import subprocess
import sys
import time
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
N, SIZE, MAGIC, SAMPLES, REPORT = 1024, 2 * 1024 + 20, b'FL64', 1, 2
HALF = [13, 5, -6, -18, -27, -26, -12, 15, 47, 71, 69, 31, -37, -114, -165, -156, -69, 80, 242, 345, 322, 142, -165, -505, -734, -709, -329, 412, 1411, 2476, 3369, 3879]
TAPS = HALF + HALF[::-1]
ALONE = 2000  # frames that the filter gets without USB
KIND = {'D': 'D', **dict.fromkeys('CVX', 'C'), **dict.fromkeys('UWY', 'U')}  # what the letters have in common: C is filtered, U is not
TESTS = {('esp-metal', 'serial'): 'DCU', ('esp-idf', 'serial'): 'DCVXUWY', ('esp-metal', 'otg'): 'CU', ('esp-idf', 'otg'): 'CU'}


# ---- What has to come out, as README.md says it. Slow, and only here to check the fast way below

def one_input(n):
    if n < 0:
        return 0
    s = (n // 64 + 1) * 0x9E3779B1 % 2**32
    for _ in range(n % 64 + 1):
        s ^= s << 13 & 0xFFFFFFFF
        s ^= s >> 17
        s ^= s << 5 & 0xFFFFFFFF
    return (s >> 16) - (s >> 31 << 16)  # the upper half, as a signed number


def one_result(n):
    return 16384 + sum(h * one_input(n - k) for k, h in enumerate(TAPS)) >> 15


# ---- The same for 30 million samples. Python's integers can have any length, so a single one holds a whole row of numbers, and one operation computes all of them

def row(value, count, width):
    """An integer in which the same number stands count times, each width bytes wide."""
    return int.from_bytes(value.to_bytes(width, 'little') * count, 'little')


def inputs(first, count):
    """The input samples of count frames, as 16-bit numbers. All blocks of 64 samples at the same time: each has 8 bytes for its state, so nothing runs into the next one."""
    blocks = range(first * N // 64 + 1, (first + count) * N // 64 + 1)
    s = int.from_bytes(b''.join((b * 0x9E3779B1 & 0xFFFFFFFF).to_bytes(8, 'little') for b in blocks), 'little')
    low32, low15 = row(0xFFFFFFFF, len(blocks), 8), row(0x7FFF, len(blocks), 8)
    out = bytearray(2 * N * count)
    for k in range(64):
        s ^= s << 13 & low32
        s ^= s >> 17 & low15
        s ^= s << 5 & low32
        state = s.to_bytes(8 * len(blocks), 'little')
        out[2 * k::128], out[2 * k + 1::128] = state[2::8], state[3::8]
    return bytes(out)


PLUS, MINUS = sum(h << 32 * k for k, h in enumerate(TAPS) if h > 0), sum(-h << 32 * k for k, h in enumerate(TAPS) if h < 0)
OFFSET = 2**31 + 16384 - 32768 * sum(TAPS)
assert OFFSET >= 65535 * sum(-h for h in TAPS if h < 0) and OFFSET + 65535 * sum(h for h in TAPS if h > 0) < 2**32


def results(first, count):
    """The same samples behind the filter. The product of two integers is the whole convolution if every sample and every tap has 32 bits for itself and no sum needs more.
    So 32,768 is added to each sample, which makes it positive, and the negative taps have a product of their own. OFFSET takes that back and adds the 16,384."""
    x = (inputs(first - 1, 1)[-126:] if first else bytes(126)) + inputs(first, count)  # with the 63 samples before
    total, wide = len(x) // 2, bytearray(2 * len(x))
    wide[0::4], wide[1::4] = x[0::2], x[1::2]
    x = int.from_bytes(wide, 'little') ^ row(0x8000, total, 4)
    y = (x * PLUS - x * MINUS + row(OFFSET, total + 63, 4) >> 15).to_bytes(4 * (total + 63), 'little')[4 * 63:4 * total]
    out = bytearray(2 * N * count)
    out[0::2], out[1::2] = y[0::4], y[1::4]
    return bytes(out)


# ---- A recording

def frames(data):
    """Position, number and kind of every frame with a right checksum, and how many pieces in between were none."""
    found, broken, at = [], 0, data.find(MAGIC)
    while 0 <= at <= len(data) - SIZE:
        if data[at:at + 4] == MAGIC and zlib.crc32(data[at:at + SIZE - 4]) == int.from_bytes(data[at + SIZE - 4:at + SIZE], 'little'):
            found.append((at, int.from_bytes(data[at + 4:at + 8], 'little'), int.from_bytes(data[at + 8:at + 12], 'little')))
            at += SIZE
        else:
            broken += 1
            at = data.find(MAGIC, at + 1)
    return found, broken


def report_of(data, found):
    """What the program says at the end of a test, as name=value."""
    text = b' '.join(data[at + 16:at + 16 + 2 * N] for at, _, kind in found if kind == REPORT).decode('ascii', 'replace')
    return {k: int(v) if v.isdigit() else v for k, v in (item.split('=', 1) for item in text.split() if '=' in item)}


def check(data, times=None, seconds=0.0, letter=''):
    """times: clock and number of bytes after each read. Without them, there is no rate. letter: what the program was asked for, if that is known."""
    data = bytes(data)
    found, broken = frames(data)
    report, samples = report_of(data, found), [(at, number) for at, number, kind in found if kind == SAMPLES]
    test = KIND.get(letter.upper(), report.get('test'))
    if test == 'D':
        return check_alone(report, broken, found)
    numbers = [number for _, number in samples]
    missing = sum(b != a + 1 for a, b in zip([-1, *numbers], numbers))
    want, one, wrong = (results, one_result, 0) if test == 'C' else (inputs, one_input, 0)
    for i in range(0, len(samples), 256):
        part = samples[i:i + 256]
        first = part[0][1]
        in_order = [number for _, number in part] == list(range(first, first + len(part)))
        expected = want(first, len(part)) if in_order else b''.join(want(number, 1) for _, number in part)
        got = b''.join(data[at + 16:at + 16 + 2 * N] for at, _ in part)
        if got != expected:
            wrong += sum(got[j:j + 2] != expected[j:j + 2] for j in range(0, len(got), 2))
    for _ in range(20 if samples else 0):  # the fast way against the slow one, at places that nobody knows before
        n = random.randrange(len(samples) * N)
        if int.from_bytes(want(n // N, 1)[n % N * 2:][:2], 'little', signed=True) != one(n):
            raise RuntimeError(f'the two ways to compute sample {n} differ')
    good = bool(samples) and not (broken or missing or wrong) and (report.get('test'), report.get('frames')) == (test, len(samples)) and found[-1][1:] == (len(samples), REPORT)
    answer = {**report, 'samples': len(samples) * N, 'broken': broken, 'missing': missing, 'wrong': wrong, 'seconds': None}
    if times and samples:  # from the first read with a part of the first frame to the one that completes the last frame
        have = [n for _, n in times]
        (t0, n0), (t1, n1) = times[bisect.bisect_right(have, samples[0][0])], times[bisect.bisect_left(have, samples[-1][0] + SIZE)]
        rate = (n1 - n0) / (t1 - t0) if t1 > t0 else 0.0
        answer |= {'seconds': t1 - t0, 'kb': rate / 1000, 'rate': rate / SIZE * N}
        good &= t1 - t0 >= seconds
    return answer | {'ok': good}


def check_alone(report, broken, found):
    """The filter without USB: the program sends its cycle counts, and the checksum of all results for each way to filter."""
    right, count, ways = zlib.crc32(b''.join(results(k, 250) for k in range(0, ALONE, 250))), ALONE * N, {}
    for name in (key[:-len('_one_core')] for key in report if key.endswith('_one_core')):
        ways[name] = {'one': report[name + '_one_core'] / count, 'both': report[name + '_both_cores'] / count,
                      'exact': report[name + '_crc_one'] == report[name + '_crc_both'] == right}
    return {**report, 'ways': ways, 'ok': bool(ways) and not broken and len(found) == 1 and report['frames'] == ALONE and all(w['exact'] for w in ways.values())}


# ---- The board

def load(port, image):
    """Into RAM, with the loader of this repository. Returns the MAC address of the board."""
    done = subprocess.run([sys.executable, '-B', str(ROOT / 'bench/run_image.py'), port, str(image)], capture_output=True, text=True)
    try:
        answer = json.loads(done.stdout)
    except ValueError:
        answer = {'message': (done.stdout + done.stderr).strip()}
    if not answer.get('ok'):
        sys.exit(f"{image} was not loaded. {answer.get('precondition') or answer.get('message')}\n{answer.get('detail', '')}\n{answer.get('hint', '')}".rstrip())
    return answer['mac'].upper()


class SerialPort:
    def __init__(self, port):
        import serial
        self.port = serial.Serial(port, 115200, timeout=0)
        seen, end = b'', time.monotonic() + 15
        while not re.search(rb'FIR64 [^\n]* ready\n', seen):
            if time.monotonic() > end:
                sys.exit(f'The program does not say that it is ready, but {seen[-200:]!r}')
            seen += self.read(0.2)

    def read(self, seconds):
        fd = self.port.fileno()
        return os.read(fd, 65536) if select.select([fd], [], [], seconds)[0] else b''

    def write(self, data):
        self.port.write(data)

    def close(self):
        self.port.close()


class Otg:
    """The program has taken the USB port for the other controller, and gives it back at the letter Q, or after 75 s. If it hangs, a watchdog resets the chip 5 s later."""

    def __init__(self, mac):
        sys.path.insert(0, str(ROOT / 'host'))
        import otg_capture
        self.otg, self.mac = otg_capture, mac
        found = self.otg.wait_for(self.otg.OTG, mac, 20)
        if not found:
            sys.exit('The USB OTG device of the board did not appear.')
        try:
            self.link = self.otg.Link(found[0][0])
        except SystemExit as refused:  # it says how to get the permission
            sys.exit(f'{refused}\nThe serial port comes back by itself after 80 s.')
        for urb in self.link.urbs:
            self.link.call(self.otg.SUBMIT, urb)

    def read(self, seconds):
        try:
            return self.link.read(seconds)
        except TimeoutError:
            return b''

    def write(self, data):
        self.link.command(data)

    def close(self):
        try:
            self.link.command(b'Q')
        except OSError:
            pass  # it hangs or is gone. Then the watchdog brings the port back, and nothing else may be tried before that
        os.close(self.link.fd)
        if not self.otg.wait_for(self.otg.SERIAL_JTAG, self.mac, 110):
            sys.exit('The serial port has not come back. Unplug the board and plug it in again.')


def record(link, letter):
    """Give the letter, and keep everything until the report has arrived."""
    while link.read(0):
        pass
    data, times, at, done = bytearray(), [], None, False
    link.write(letter.encode())
    start = last = time.monotonic()
    while not done and time.monotonic() - start < 90 and time.monotonic() - last < (40 if letter in 'Dd' else 8):
        try:
            piece = link.read(0.2)
        except OSError as error:
            print(f'The connection to the board has ended: {error}')
            break
        if not piece:
            continue
        last = time.monotonic()
        data += piece
        times.append((last, len(data)))
        if at is None and (found := data.find(MAGIC)) >= 0:
            at = found
        while at is not None and len(data) >= at + SIZE and not done:
            if data[at:at + 4] == MAGIC:
                done = data[at + 8] == REPORT
                at += SIZE
            else:  # something is missing: go on with the next frame. check() counts that
                found = data.find(MAGIC, at + 1)
                at = found if found >= 0 else len(data) - 3
    return data, times


# ---- What a reader wants to know

USB = {'serial': 'esp-metal, USB Serial/JTAG', 'otg': 'esp-metal, USB OTG', 'driver': 'ESP-IDF, its driver, buffer of 33 KB', 'driver_small_buffer': 'ESP-IDF, its driver, buffer of {buffer} bytes',
       'own_interrupt': 'ESP-IDF, interrupt of our own', 'tinyusb': 'ESP-IDF, TinyUSB over USB OTG'}
FILTER = {'esp-metal': 'esp-metal', 'plain': 'esp-dsp, one call', 'woven': 'esp-dsp, 16 filters in turns', None: 'none'}


def way(r):
    used = None if r.get('test') != 'C' else r.get('filter', 'esp-metal')
    return USB.get(r.get('usb'), 'not from a board' if 'test' in r else 'ended without a report').format(**{'buffer': '?', **r}), FILTER[used]


def left(r, core):
    return f"{100 * r[f'k_idle_{core}_core'] / r['k_all']:.0f}%" if r.get('k_all') else '-'


def sentence(r):
    if 'ways' in r:
        return 'ended without a report' if not r['ways'] else ', '.join(f"{FILTER[name]}: {w['one']:.1f} cycles per sample, {w['both']:.1f} on both cores, {'exact' if w['exact'] else 'NOT EXACT'}" for name, w in r['ways'].items())
    usb, used = way(r)
    timing = '' if r['seconds'] is None else f" in {r['seconds']:.1f} s, {r['kb']:,.0f} KB per second"
    return f"{usb}, filter: {used}. {r['samples']:,} samples{timing}. Wrong: {r['wrong']}, missing: {r['missing']}, damaged: {r['broken']}"


def tables(rows):
    alone = [(name, w) for r in rows for name, w in r.get('ways', {}).items()]
    if alone:
        print('\n| Filter, without USB | Cycles per sample, one core | On both cores | Exact |\n|---|---:|---:|---|')
        for name, w in alone:
            print(f"| {FILTER[name]} | {w['one']:.1f} | {w['both']:.1f} | {'yes' if w['exact'] else '**no**'} |")
    streams = [r for r in rows if 'ways' not in r]
    if streams:
        print('\n| Way to USB | Filter | KB per second | Samples per second | Samples compared | Wrong, missing or damaged | Time left, filter core | Time left, USB core |\n'
              '|---|---|---:|---:|---:|---:|---:|---:|')
        for r in streams:
            bad, timed = r['wrong'] + r['missing'] + r['broken'], r['seconds'] is not None
            print(f"| {' | '.join(way(r))} | {format(r['kb'], ',.0f') if timed else '-'} | {format(r['rate'], ',.0f') if timed else '-'} | {r['samples']:,} | {bad if r['ok'] else f'**FAILED**, {bad}'} | {left(r, 'filter')} | {left(r, 'usb')} |")


# ---- Does it notice errors?

def frame(number, kind, body):
    head = MAGIC + b''.join(v.to_bytes(4, 'little') for v in (number, kind, number * 1000))
    return head + body + zlib.crc32(head + body).to_bytes(4, 'little')


def self_test():
    count = 12
    x = [one_input(n) for n in range(count * N)]
    y = [16384 + sum(h * x[n - k] for k, h in enumerate(TAPS) if n >= k) >> 15 for n in range(len(x))]
    assert [one_result(n) for n in (0, 1, 63, 64, 5000)] == [y[n] for n in (0, 1, 63, 64, 5000)]

    def stream(numbers, test):
        body = b''.join(v.to_bytes(2, 'little', signed=True) for v in numbers)
        text = f'FIR64 self-test program=esp-metal usb=serial test={test} frames={count} '.encode().ljust(2 * N)
        return b''.join(frame(k, SAMPLES, body[2 * N * k:2 * N * (k + 1)]) for k in range(count)) + frame(count, REPORT, text)

    def seal(d, k):  # a right checksum for a wrong frame
        d[(k + 1) * SIZE - 4:(k + 1) * SIZE] = zlib.crc32(d[k * SIZE:(k + 1) * SIZE - 4]).to_bytes(4, 'little')
        return d

    def flip(d, at, bit):
        d[at] ^= bit
        return d

    def renumbered(d):
        del d[7 * SIZE:8 * SIZE]
        for k in range(7, count):
            d[k * SIZE + 4:k * SIZE + 8] = k.to_bytes(4, 'little')
            seal(d, k)
        return d

    good = stream(y, 'C')
    ends = [(float(k), (k + 1) * SIZE) for k in range(count)]  # 11 s from the first to the last frame
    assert check(stream(x, 'U'))['ok'] and check(good)['ok'] and check(b'FIR64 ready\n' + good)['ok'] and check(good, ends, 11.0)['ok']
    damage = {
        'a bit has changed on the way': (lambda d: flip(d, 5 * SIZE + 700, 4), 'broken'),
        'a sample is wrong by 1, with a right checksum': (lambda d: seal(flip(d, 5 * SIZE + 700, 1), 5), 'wrong'),
        'the last sample is wrong by 1': (lambda d: seal(flip(d, count * SIZE - 6, 1), count - 1), 'wrong'),
        'a frame is missing': (lambda d: d[:7 * SIZE] + d[8 * SIZE:], 'missing'),
        'a frame is missing, and the numbers hide it': (renumbered, 'wrong'),
        'the first frame is missing': (lambda d: d[SIZE:], 'missing'),
        'the last frame is missing': (lambda d: d[:(count - 1) * SIZE] + d[count * SIZE:], None),
        'a frame came twice': (lambda d: d[:8 * SIZE] + d[7 * SIZE:], 'missing'),
        'two frames have changed places': (lambda d: d[:7 * SIZE] + d[8 * SIZE:9 * SIZE] + d[7 * SIZE:8 * SIZE] + d[9 * SIZE:], 'missing'),
        'a byte is missing': (lambda d: d[:7 * SIZE + 99] + d[7 * SIZE + 100:], 'broken'),
        'there is a byte too many': (lambda d: d[:7 * SIZE + 99] + b'x' + d[7 * SIZE + 99:], 'broken'),
        'the report is missing': (lambda d: d[:-SIZE], None),
        'it was another test': (lambda d: bytearray(stream(x, 'U')), 'wrong'),
        'the filter was off': (lambda d: bytearray(stream(x, 'C')), 'wrong'),
    }
    for what, (change, sign) in damage.items():
        r = check(change(bytearray(good)), letter='C')
        assert not r['ok'] and (sign is None or r[sign]), (what, r)
        print(f'noticed: {what}')
    assert not check(good, ends, 11.1)['ok']
    print('noticed: it was too short')
    right = zlib.crc32(results(0, ALONE))
    for crc in (right, right ^ 1):
        text = f'test=D frames={ALONE} plain_one_core=9 plain_both_cores=5 plain_crc_one={right} plain_crc_both={crc} '.encode().ljust(2 * N)
        assert check(frame(0, REPORT, text))['ok'] == (crc == right)
    print('noticed: the filter without USB gave another result')
    print('SELF_TEST_PASS')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('port', nargs='?', help='/dev/serial/by-id/... on Linux, /dev/cu.usb... on macOS')
    p.add_argument('images', nargs='*', type=Path)
    p.add_argument('--quick', action='store_true')
    p.add_argument('--only', metavar='LETTERS', help='not all tests, but these. README.md has the list')
    p.add_argument('--buffer', type=int, metavar='BYTES', help='size of the small transmit buffer in V and W, 1 to 63. 61 if not given')
    p.add_argument('--save', type=Path, metavar='FOLDER', help='keep the recordings. An image with all its tests makes up to 250 MB')
    p.add_argument('--check', nargs='+', type=Path, metavar='RECORDING')
    p.add_argument('--self-test', action='store_true')
    a = p.parse_args()
    if a.self_test:
        return self_test()
    rows = []
    for path in a.check or ():
        times = path.with_suffix('.times')
        letter = path.stem[-1]
        rows.append(check(path.read_bytes(), [(float(t), int(n)) for t, n in map(str.split, times.read_text().splitlines())] if times.exists() else None, 5.0 if letter.islower() else 60.0, letter))
        print(f"{path.name}: {'ok' if rows[-1]['ok'] else 'FAILED'}. {sentence(rows[-1])}", flush=True)
    if not a.check and not a.images:
        p.error('a port and at least one image are needed')
    if a.buffer is not None and not 1 <= a.buffer <= 63:
        p.error('--buffer: 1 to 63 bytes')

    plan = []
    for image in a.images:
        name = re.search(rb'FIR64 (esp-metal|esp-idf) (serial|otg) ', image.read_bytes())
        if not name:
            p.error(f'{image} is none of the images of this benchmark')
        program, usb = name[1].decode(), name[2].decode()
        letters = ''.join(c for c in TESTS[program, usb] if not a.only or c in a.only.upper())
        plan.append((image, program, usb, letters.lower() if a.quick else letters))
    if plan:
        if not any(letters for *_, letters in plan):
            p.error('--only leaves no test')
        count, minutes = sum(len(t) for *_, t in plan), max(1, round(sum(len(t) * (8 if a.quick else 65) + 15 for *_, t in plan) / 60))
        print(f"{count} test{'s' * (count != 1)}, about {minutes} minute{'s' * (minutes != 1)}", flush=True)
    for image, program, usb, letters in plan:
        # Over OTG, one load is good for one stream: the program has to give the port back after 75 s.
        for turn in ([letters] if usb == 'serial' else letters) if letters else ():
            mac = load(a.port, image)
            link = SerialPort(a.port) if usb == 'serial' else Otg(mac)
            try:
                if a.buffer and usb == 'serial' and program == 'esp-idf':
                    link.write(bytes([128 + a.buffer]))
                for letter in turn:
                    data, times = record(link, letter)
                    if a.save:
                        a.save.mkdir(parents=True, exist_ok=True)
                        path = a.save / f'{program}_{usb}_{letter}.bin'
                        path.write_bytes(data)
                        path.with_suffix('.times').write_text(''.join(f'{t:.6f} {n}\n' for t, n in times))
                    rows.append(check(data, times, 5.0 if a.quick else 60.0, letter))
                    print(f"{letter}: {'ok' if rows[-1]['ok'] else 'FAILED'}. {sentence(rows[-1])}", flush=True)
            finally:
                link.close()
    tables(rows)
    print('\nEverything is right.' if all(r['ok'] for r in rows) else '\nFAILED')
    return 0 if all(r['ok'] for r in rows) else 1


if __name__ == '__main__':
    sys.exit(main())
