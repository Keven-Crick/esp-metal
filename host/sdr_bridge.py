#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""The PC side of the software radio in baremetal/dsp. Needs only Python's standard library.

  sdr_bridge.py serve --port /dev/ttyACM0 [--record NEW.ebm]
      Pass the I/Q stream of a board that runs sdr_dsp_bench on to one program at a time that speaks rtl_tcp, such as
      SDR++, GQRX, dsd-fme or rtl_433. (multimon-ng decodes the audio of one of these.) The program tunes the board. If it
      wants a sample rate that the board doesn't have, samples are repeated.

      With an ESP32-C5 that runs live_sdr, these are real signals. Commands of rtl_tcp end at 4.29 GHz, so for the 5 GHz band
      add --shift 3000000000 and tune to 2220 MHz for 5220 MHz. SDR++ and GQRX can show the right frequency again if you set
      their offset. At 1920000 samples per second, this board sends only the signs of I and Q.

  sdr_bridge.py check --port /dev/ttyACM0 --freq 2437000000
      Which lines around this frequency does an ESP32-C5 with live_sdr really receive? It listens at two PLL frequencies and
      two sample rates. Only real signals stay at their radio frequency: images, spurs and signals from beside the band move.

  sdr_bridge.py serve --file OLD.ebm --rate 250000
      The same with a recording, over and over. It can't be tuned.

  sdr_bridge.py lines FIRST.ebm SECOND.ebm --rate 16000000 --pll 2437000000 2447000000 --k 6
      Tell real signals from images and spurs, given recordings at the two PLL frequencies that ebm_harmonic_plan chose
      (baremetal/dsp/harmonic_sdr.h). Prints a waterfall before and after, and how every line got in.

  sdr_bridge.py report RUN.raw
      Check what the benchmark in sdr_dsp_bench printed and sent.

EBM1 frames with flag 4 hold I and Q as such. Without it, they are taken as pairs of unsigned bytes, as ebm_sdr_u8 writes them.
"""
import argparse
import array
import cmath
import math
import os
import re
import select
import signal
import socket
import statistics
import struct
import sys
import tempfile
import threading
import time
from collections import deque

try:
    import termios
except ImportError:
    termios = None  # no serial port on Windows, but recordings work

import ebm_stream
from mcp_server import _lock_port, _unlock_port

# What the board makes from 16 MS/s, up to what USB has carried. 400000 is 811 KB/s on the wire, and 500000 would be 1014. An
# ESP32-S3 has reached 935 KB/s on one PC and 629 on another (docs/USB_THROUGHPUT.md), which is enough for 250000.
BOARD_RATES = (100000, 200000, 250000, 400000)
WAITING = 7  # frames that the board can still hold for whoever read before us: one less than its SLOTS
QUIET = 25  # times 0.2 s without a byte: the board has stopped
WIDE_RATE = 1920000  # only from live_sdr, and only if a program asks for exactly this, because one bit is not much
CRYSTAL = 48000000  # of an ESP32-C5
TO_UNSIGNED = bytes(v ^ 128 for v in range(256))
FROM_4_BITS = [bytes(128 + 16 * (((v >> k & 15) ^ 8) - 8) for v in range(256)) for k in (0, 4)]
FROM_SIGNS = [bytes(80 if v >> k & 1 else 175 for v in range(256)) for k in range(8)]


class Scanner:
    """Finds the EBM1 frames in a stream that can also contain text, start anywhere and be damaged."""

    def __init__(self):
        self.buffer, self.damaged = bytearray(), 0

    def feed(self, data):
        """Returns (sequence number, flags, codec, count, payload) for every frame, and the bytes in between as bytes."""
        buffer, found, begin = self.buffer, [], 0
        buffer += data
        while True:
            at = buffer.find(b"EBM1\1", begin)
            if at < 0:
                at = len(buffer) - next((k for k in (4, 3, 2, 1) if buffer.endswith(b"EBM1"[:k])), 0)  # the start of a frame?
                at = max(begin, at)
            if at > begin:
                found.append(bytes(buffer[begin:at]))
                begin = at
            if len(buffer) < begin + 28:
                break
            _, _, flags, codec, zero, seq, n, size, crc = ebm_stream.HEADER.unpack_from(buffer, begin)
            sane = not zero and not flags & ~7 and codec < 4 and size <= 1 << 18
            if sane and len(buffer) < begin + 28 + size:
                break
            payload = bytes(buffer[begin + 28:begin + 28 + size])
            if not sane or ebm_stream.crc32c(buffer[begin:begin + 24] + payload) != crc:
                self.damaged += 1
                begin += 4
                continue
            found.append((seq, flags, codec, n, payload))
            begin += 28 + size
        del buffer[:begin]
        return found


def unsigned(flags, payload, codec=0):
    """A payload as rtl_tcp sends it: unsigned bytes I, Q, I, Q ... Of 16-bit values, the upper half remains."""
    if not codec:
        return payload[1::2].translate(TO_UNSIGNED) if flags & 4 else payload
    tables = FROM_4_BITS if codec == 2 else FROM_SIGNS
    data = bytearray(len(tables) * len(payload))
    for k, table in enumerate(tables):
        data[k::len(tables)] = payload.translate(table)
    return bytes(data)


def say(text):
    """A whole line in one piece: the thread that reads from the board says something, too."""
    sys.stdout.write(text + "\n")


def tuning(hz):
    """Command 1. Its 32 bits end at 4.29 GHz, so live_sdr takes the rest from a command 64 in front of it."""
    return (struct.pack(">BI", 64, hz >> 32) if hz >> 32 else b"") + struct.pack(">BI", 1, hz & 0xffffffff)


# ---- Where samples come from ----

class Board:
    """A thread keeps reading, because the board stops when nobody does for 10 s. If it has stopped all the same, because this PC was asleep, it gets a
    new start. What no program takes in time is dropped."""

    def __init__(self, port, rate, hz, record=None, shift=0, way=0, log=say):
        self.rate, self.usual_rate, self.record, self.scanner = rate, rate, record, Scanner()
        self.shift, self.log, self.live, self.said, self.tuned, self.text = shift, log, False, "", None, b""
        self.blocks, self.ready, self.open = deque(maxlen=500), threading.Condition(), True
        self.frames = self.samples = self.missing = 0
        if termios is None:
            raise ValueError("serial ports need Linux or macOS")
        self.fd = _lock_port(port)  # not if another program has it open: both would read and write in between each other
        mode = termios.tcgetattr(self.fd)
        mode[0] = mode[1] = mode[3] = 0
        mode[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # without HUPCL, closing doesn't reset the board
        termios.tcsetattr(self.fd, termios.TCSANOW, mode)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.sent = {2: struct.pack(">BI", 2, rate), 65: struct.pack(">BI", 65, way) if way else b"", 1: tuning(hz + shift), 4: b""}  # the last of each kind
        self._start()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _start(self):
        """If commands follow the G at once, the board streams instead of running its benchmark."""
        os.write(self.fd, b"G" + b"".join(self.sent.values()))

    def _run(self):
        expected, old, quiet = None, WAITING, 0
        while self.open:
            tuned = self.tuned
            try:
                data = os.read(self.fd, 65536) if select.select([self.fd], [], [], 0.2)[0] else None
                quiet = quiet + 1 if data is None else 0
                if quiet and quiet % QUIET == 0 and self.frames and not self.said.startswith("REFUSED"):
                    self.log("  the board has stopped. It does that when nobody reads for 10 s, for example because this PC was asleep. It gets a new start")
                    self.missing += 1  # at least. Nobody knows how many, but a recording must not pass for whole
                    self._start()
            except OSError:
                data = b""
            if data == b"":  # unplugged
                break
            for item in self.scanner.feed(data or b""):
                if isinstance(item, bytes):
                    self._hear(item)
                    if tuned is not self.tuned:  # live_sdr drops what it still had, so everything from here on is new
                        tuned, expected, old = self.tuned, None, 0
                    continue
                if item[1] & 1 or item[2] == 1:
                    continue
                if old:  # the gap that can follow these is what the board lost while nobody was reading
                    old -= 1
                    continue
                seq, flags, codec, n, payload = item
                gap = max(0, seq - expected) if expected is not None else 0  # a lower number: the board has started again
                expected = seq + 1
                if self.record:
                    self.record.write(ebm_stream.frame(self.frames + self.missing + gap, n, payload, codec, flags))
                self.frames, self.samples, self.missing = self.frames + 1, self.samples + n, self.missing + gap
                block = unsigned(flags, payload, codec)
                with self.ready:
                    self.blocks.append(b"\x80" * (min(gap, 250) * len(block)) + block)  # silence keeps the time right
                    self.ready.notify()
        self.open = False
        with self.ready:
            self.ready.notify()

    def _hear(self, data):
        """live_sdr says what it does: TUNED after every change, REFUSED, ENDED. tx=0 in there: the transmitter is still off."""
        *lines, self.text = (self.text + data)[-2000:].split(b"\n")
        for line in (line.decode("latin1") for line in lines):
            if not re.match("(TUNED|REFUSED|ENDED) ", line):
                continue
            self.live, self.said = True, line
            self.log("  board: " + line)
            values = dict(re.findall(r"(\w+)=(\S+)", line))
            if values.get("tx", "0") != "0" or line.startswith("ENDED too hot"):
                self.log("  The board has switched its radio off for good. Its program has to be loaded again")
                self.open = False
            elif line.startswith("TUNED"):
                self.skip()
                self.tuned = values

    def read(self):
        with self.ready:
            while self.open and not self.blocks:
                if not self.ready.wait(0.1) and self.said.startswith("REFUSED"):
                    return b"\x80" * (self.rate // 10 * 2)  # out of reach: silence, so that the program doesn't stop, until it tunes elsewhere
            return self.blocks.popleft() if self.blocks else b""

    def skip(self):
        with self.ready:
            self.blocks.clear()

    def set_rate(self, wanted):
        self.rate = min((rate for rate in BOARD_RATES if rate >= wanted), default=self.usual_rate)
        if self.live and wanted == WIDE_RATE:
            self.rate = wanted
        self.command(2, self.rate)

    def tune(self, hz):
        self.sent[1] = tuning(hz)
        os.write(self.fd, self.sent[1])

    def command(self, number, value):
        self.sent[number] = struct.pack(">BI", number, value)
        os.write(self.fd, self.sent[number])

    def close(self):
        self.open = False
        self.thread.join()
        _unlock_port(self.fd)
        if self.record:
            last = ebm_stream.CLOSE.pack(self.samples, self.frames, self.missing, not self.missing)
            self.record.write(ebm_stream.frame(self.frames + self.missing, 0, last, flags=1))
            self.record.close()

    def wait(self, ready, seconds=5):
        """Until ready() is true."""
        give_up = time.monotonic() + seconds
        while True:
            said = self.said  # before ready(), because a refusal can be all that this waits for
            if ready():
                return
            if not self.open:
                raise ValueError("the board has gone")
            if said.startswith("REFUSED"):
                raise ValueError("the board says: " + said)
            if time.monotonic() > give_up:
                raise ValueError("no samples from the board. Reset it, and check that it runs sdr_dsp_bench or live_sdr")
            time.sleep(0.02)


class Recording:
    shift = 0

    def __init__(self, path, rate):
        self.rate, self.at, self.due, self.missing, self.open, self.scanner = rate, 0, 0.0, 0, True, Scanner()
        self.data = b"".join(unsigned(flags, payload, codec) for _, flags, codec, _, payload in frames_of(path, self.scanner) if codec != 1)
        if not self.data:
            raise ValueError("compressed frames can't be served")

    def read(self):
        size = max(1, self.rate // 50) * 2
        time.sleep(max(0.0, self.due - time.monotonic()))
        self.due = max(self.due, time.monotonic() - 0.1) + size / 2 / self.rate
        block = (self.data[self.at:] + self.data * (size // len(self.data) + 1))[:size]
        self.at = (self.at + size) % len(self.data)
        return block if self.open else b""

    def skip(self):
        pass

    def set_rate(self, wanted):
        pass

    def command(self, number, value):
        pass

    def tune(self, hz):
        pass

    def close(self):
        self.open = False


def frames_of(path, scanner):
    with open(path, "rb") as f:
        frames = [item for item in scanner.feed(f.read()) if not isinstance(item, bytes) and not item[1] & 1]
    if not frames:
        raise ValueError(f"no EBM1 frames in {path}")
    return frames


# ---- rtl_tcp ----

class Resampler:
    """From one rate to another by repeating or leaving out samples, a thousandth of either rate at a time."""

    def __init__(self, have, want):
        have, want = round(have / 1000) or 1, round(want / 1000) or 1
        divisor = math.gcd(have, want)
        self.down, self.up, self.rest = have // divisor, want // divisor, b""

    def __call__(self, data):
        if self.up == self.down:
            return data
        data = self.rest + data
        whole = len(data) // (2 * self.down) * 2
        self.rest = data[whole * self.down:]
        old, new = array.array("H", data[:whole * self.down]), array.array("H", bytes(whole * self.up))
        for k in range(self.up):
            new[k::self.up] = old[k * self.down // self.up::self.down]
        return new.tobytes()


# What makes sense for a sample rate, for the error of the crystal in ppm, and for the place of a gain in the list of 29.
LIMITS = {2: (1000, 10000000), 5: (-1000, 1000), 13: (0, 28)}


class Session:
    """One connected program. The protocol: 12 bytes from us, then I/Q for ever. From the program, commands of 5 bytes."""

    def __init__(self, client, source, log):
        self.client, self.source, self.log, self.hz, self.ppm = client, source, log, None, 0
        self.resampler = Resampler(source.rate, source.rate)

    def run(self):
        # Programs look up the tuner's gains by its type. They all know type 5, with 29 gains from 0 to 49.6 dB.
        self.client.sendall(struct.pack(">4sII", b"RTL0", 5, 29))
        threading.Thread(target=self._obey, daemon=True).start()
        self.source.skip()
        try:
            while block := self.source.read():
                self.client.sendall(self.resampler(block))
        except OSError:
            pass  # it has left

    def _obey(self):
        with self.client.makefile("rb") as f:
            try:
                while len(command := f.read(5)) == 5:
                    self.command(*struct.unpack(">BI", command))
            except (OSError, ValueError):
                pass

    def command(self, number, value):
        if number == 5:
            value -= value >> 31 << 32  # the only one with a sign
        low, high = LIMITS.get(number, (0, 0xffffffff))
        if not low <= value <= high:
            self.log(f"  command {number} ignored, {value} is out of range")
        elif number in (1, 5):  # frequency, or by how many ppm the crystal is too fast
            if number == 1:
                self.hz = value
            else:
                self.ppm = value
            if self.hz is not None:
                hz = self.hz + self.source.shift
                self.log(f"  frequency {hz / 1e6:.6f} MHz" + (f", {self.ppm:+d} ppm" if self.ppm else ""))
                self.source.tune(max(0, round(hz / (1 + self.ppm / 1e6))))
        elif number == 2:
            self.source.set_rate(value)
            self.resampler = Resampler(self.source.rate, value)
            self.log(f"  {value} samples per second" + (f", made from {self.source.rate}" if value != self.source.rate else ""))
        elif number in (4, 13):  # gain in 0.1 dB, or its place in the list of 29. The board has steps of 6 dB
            gain = value if number == 4 else value * 496 // 28
            self.log(f"  gain {gain / 10:.1f} dB")
            self.source.command(4, gain)
        elif number not in (3, 6, 8, 9, 10, 14):  # automatic gain, IF gain, AGC, direct sampling, offset tuning, bias tee
            self.log(f"  unknown command {number}")


def serve(source, listener, log=say):
    """Serve one program after the other, until the source ends."""
    log("rtl_tcp server at %s:%d, %d samples per second" % (*listener.getsockname()[:2], source.rate))
    while source.open:
        listener.settimeout(0.5)
        try:
            client, address = listener.accept()
        except socket.timeout:
            continue
        log("%s:%d connected" % address[:2])
        with client:
            client.settimeout(None)
            Session(client, source, log).run()
        log(f"it left. Frames missing {source.missing}, damaged {source.scanner.damaged}")


# ---- Real signals and images, as in baremetal/dsp/harmonic_sdr.c ----

HARMONICS = tuple(sign * k for sign in (1, -1) for k in (1, 2, 3, 5, 6, 11, 18))  # negative: arrives mirrored


def radio(at, k, pll):
    """The radio frequency that k/6 of the PLL frequency brings to this place in the baseband."""
    return abs(k) * pll / 6 + (at if k > 0 else -at)


def fft(x):
    n = len(x)
    if n == 1:
        return x
    even, odd = fft(x[::2]), [w * v for w, v in zip(turns(n), fft(x[1::2]))]
    return [a + b for a, b in zip(even, odd)] + [a - b for a, b in zip(even, odd)]


def turns(n, known={}):
    if n not in known:
        known[n] = [cmath.exp(-2j * math.pi * k / n) for k in range(n // 2)]
    return known[n]


def blocks_of(path, size):
    """Blocks of complex samples. Frames that are long enough are taken one by one, since there may be time between them."""
    frames = []
    for _, flags, codec, n, payload in frames_of(path, Scanner()):
        full = 128 if not flags & 4 else {2: 8, 3: 1}.get(codec, 32768)
        v = [b - 127.5 for b in payload] if not flags & 4 else ebm_stream.unpack(payload, n, codec, flags)
        frames.append([complex(i, q) / full for i, q in zip(v[::2], v[1::2])])
    if min(map(len, frames)) < size:
        frames = [[v for frame in frames for v in frame]]
    blocks = [frame[k:k + size] for frame in frames for k in range(0, len(frame) - size + 1, size)]
    if not blocks:
        raise ValueError(f"fewer than {size} samples in {path}")
    return blocks


def waterfall(path, rows, bins):
    """Rows of power per bin, each from the lowest to the highest frequency. A full-scale tone has power 1."""
    window = [(1 - math.cos(2 * math.pi * k / bins)) / bins for k in range(bins)]
    blocks, result = blocks_of(path, bins), []
    each = max(1, len(blocks) // rows)
    for row in range(min(rows, len(blocks))):
        power = [0.0] * bins
        for block in blocks[row * each:(row + 1) * each]:
            spectrum = fft([w * v for w, v in zip(window, block)])
            power = [p + abs(v) ** 2 / each for p, v in zip(power, spectrum[bins // 2:] + spectrum[:bins // 2])]
        result.append(power)
    return result


def around(power, b):
    return max(power[max(0, b - 1):b + 2], default=0.0) if 0 <= b < len(power) else 0.0


def draw(rows, columns=100):
    levels = " .:-=+*#%@"
    floor = statistics.median([v for row in rows for v in row if v] or [1])
    for row in rows:
        width = max(1, len(row) // columns)
        cells = [max(row[k:k + width]) / floor for k in range(0, len(row), width)]
        print("|" + "".join(levels[min(9, max(0, round(math.log10(max(c, 1e-9)) * 2.5 - 2)))] for c in cells) + "|")


def lines(first, second, rate, pll, k, rows=12, bins=1024, second_rate=None):
    """Returns the waterfalls before and after, and for every line its place in the baseband, its level in dB and the k it came
    in through: 0 for a spur of the chip, negative if it is mirrored, None if nothing fits."""
    one, two = waterfall(first, rows, bins), waterfall(second, rows, bins)

    def there(b, h):  # where the second recording has this line if it came in through h
        return round(((b - bins // 2) * rate / bins - h * (pll[1] - pll[0]) / 6) / (second_rate or rate) * bins) + bins // 2

    peak = [max(column) for column in zip(*two)]  # a short transmission need not be there all the time
    kept = [[min(v, around(peak, there(b, k))) for b, v in enumerate(row)] for row in one]
    mean, other = ([statistics.fmean(column) for column in zip(*w)] for w in (one, two))
    floor, found = statistics.median(mean), []
    for b, v in enumerate(mean):
        if v < 30 * floor or v < max(mean[max(0, b - 3):b + 4]):
            continue
        fits = {h: min(v, around(other, there(b, h))) / max(v, around(other, there(b, h))) for h in (0, *HARMONICS)}
        best = max(fits, key=fits.get)
        found.append(((b - bins // 2) * rate / bins, 10 * math.log10(v), best if fits[best] > 0.25 else None))
    return one, kept, found


def show_lines(args):
    one, kept, found = lines(args.first, args.second, args.rate, args.pll, args.k)
    side = ", the highest frequency on the left" if args.k < 0 else ""
    print(f"{args.rate / 1e6:g} MHz around {radio(0, args.k, args.pll[0]) / 1e6:.6f} MHz{side}\nFirst recording:")
    draw(one)
    print("What is in both, received as intended:")
    draw(kept)
    for at, level, h in found:
        print(f"{radio(at, args.k, args.pll[0]) / 1e6:14.6f} MHz {level:7.1f} dB  " + (
            "real" if h == args.k else "unknown" if h is None else "spur of the chip" if h == 0 else
            f"{'mirror ' if h < 0 else ''}image of {radio(at, h, args.pll[0]) / 1e6:.6f} MHz, through {abs(h)}/6"))


def check(source, hz, step, seconds, folder, way=(1, 1)):
    """Listen at hz and at hz + step with an ESP32-C5 that runs live_sdr. Returns (frequency in Hz, level in dB, what it is) for each
    line. Signals from far beside the band fold in around multiples of the sample rate and move with the PLL like real ones. So the
    second recording has another rate too. The chip's own crystal still passes, because its harmonics have a fixed frequency like a
    real signal. But the PLL comes from the same crystal, so their places are known exactly."""
    rates = 250000, 240000
    k, los, paths = 6 * way[0] // way[1], [], []
    if 6 * way[0] % way[1] or k not in HARMONICS:
        raise ValueError("this harmonic can't be checked")
    for name, place, source.rate in zip(("first", "second"), (hz, hz + step), rates):
        source.tuned, source.said = None, ""
        source.command(2, source.rate)
        source.tune(place)
        # Both have to be right: if the second command comes late, the board tunes twice.
        source.wait(lambda: source.tuned and source.tuned["rate"] == str(source.rate) and source.tuned["rf_mhz"] == f"{place / 1e6:.6f}")
        los.append(float(source.tuned["lo_mhz"]) * 1e6)
        data = b""
        while len(data) < 2 * source.rate * seconds and (block := source.read()):
            data += block
        paths.append(os.path.join(folder, name + ".ebm"))
        with open(paths[-1], "wb") as f:
            f.write(b"".join(ebm_stream.frame(n, 1024, data[2048 * n:2048 * n + 2048]) for n in range(len(data) // 2048)))
    result, bin_width = [], rates[0] / 1024
    for at, level, h in lines(*paths, rates[0], los, k, second_rate=rates[1])[2]:
        f = radio(at, k, los[0])
        own = abs(f - round(f / CRYSTAL) * CRYSTAL) < 1.5 * bin_width
        hidden = abs(at - k * (los[1] - los[0]) / 6) < 3 * bin_width  # the board removes what is in the middle, with its own constant part
        result.append((f, level, "in the middle of the second recording. Try another --step" if hidden else
                       "spur of the chip" if h == 0 else "unknown" if h is None else
                       f"{'mirror ' if h < 0 else ''}image of {radio(at, h, los[0]) / 1e6:.6f} MHz" if h != k else
                       f"the chip's own crystal, {round(f / CRYSTAL)} x 48 MHz" if own else "real"))
    return result


# ---- Benchmark ----

def report(path):
    """Print the text of a run, and after each stream what has arrived. Returns whether all is well. A chip or a PC that is too
    slow for one of the real-time streams doesn't count against it, as long as the frames say so themselves."""
    scanner, good, done, frames, setting = Scanner(), True, False, [], None  # setting: of the stream that is not closed yet
    with open(path, "rb") as f:
        items = scanner.feed(f.read() + bytes(4))
    for item in items:
        if isinstance(item, bytes):
            for line in item.decode("latin1").strip("\0\n").split("\n"):
                if m := re.match(r"STREAM in=(\d+) out=(\d+) real_time=(\d)", line):
                    good &= not setting
                    setting, frames = [int(v) for v in m.groups()], []
                elif m := re.match(r"SENT samples=(\d+) us=([1-9]\d*)", line):
                    line += f"  {int(m[1]) * 1000 / int(m[2]):.1f} kS/s"
                elif re.match(r"(DECIM|PLAN) .* ok=0|results_ok=00000000", line):
                    good = False
                done |= line.startswith("DONE=")
                print(line)
        elif not item[1] & 1:
            frames.append(item)
        elif not setting:
            raise ValueError("this is not a run of sdr_dsp_bench")
        else:
            samples, sent, lost, ok = ebm_stream.CLOSE.unpack(item[4])
            data = b"".join(frame[4] for frame in frames)
            numbers = [frame[0] for frame in frames]
            right = len(numbers) == sent and item[0] == sent + lost and numbers == sorted(set(numbers)) and ok == (not lost)
            if lost:
                right &= setting[2] == 1
            else:  # the signal repeats after 12800 input samples, so a lost or doubled sample would show
                period = 2 * 12800 * setting[1] // setting[0]
                right &= samples * 2 == len(data) and data[100:-period] == data[100 + period:]
            print(f"  arrived: {sent} frames, {len(data) // 2} samples" + (f", {lost} frames lost" if lost else "") + ("" if right else ". WRONG"))
            good &= right
            setting = None
    good &= done and not setting and not scanner.damaged
    print("All results and samples are right" if good else f"FAILED, {scanner.damaged} damaged frames" + ("" if done else ", no end"))
    return good


def harmonic(text):
    """3/1 and 1/3 mean that the signal arrives through three times or a third of the PLL frequency. m behind it: mirrored."""
    m = re.fullmatch(r"([1-9]\d?)/([1-9]\d?)(m?)", text)
    if not m:
        raise argparse.ArgumentTypeError("such as 1/3, or 3/1m")
    return int(m[1]), int(m[2]), len(m[3])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    p = commands.add_parser("serve")
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument("--port")
    source.add_argument("--file")
    p.add_argument("--rate", type=int, default=250000)
    p.add_argument("--freq", type=int, default=100000000, help="in Hz, until the program tunes")
    p.add_argument("--listen", default="127.0.0.1:1234", metavar="HOST:PORT")
    p.add_argument("--record", metavar="NEW.ebm", help="also save the stream of the board")
    p.add_argument("--shift", type=int, default=0, metavar="HZ", help="live_sdr: add this to every frequency that a program asks for")
    p.add_argument("--harmonic", type=harmonic, default=(1, 1, 0), metavar="N/D", help="live_sdr: receive through N/D of the PLL frequency")
    p = commands.add_parser("check")
    p.add_argument("--port", required=True)
    p.add_argument("--freq", type=int, required=True)
    p.add_argument("--step", type=int, default=31700, metavar="HZ", help="from the first PLL frequency to the second")
    p.add_argument("--seconds", type=float, default=2)
    p.add_argument("--harmonic", type=harmonic, default=(1, 1, 0), metavar="N/D")
    p = commands.add_parser("lines")
    p.add_argument("first")
    p.add_argument("second")
    p.add_argument("--rate", type=int, required=True)
    p.add_argument("--pll", type=int, nargs=2, required=True, metavar="HZ")
    p.add_argument("--k", type=int, choices=HARMONICS, required=True, metavar="K",
                   help="1, 2, 3, 5, 6, 11 or 18, negative if this harmonic arrives mirrored")
    commands.add_parser("report").add_argument("run")
    args = parser.parse_args()
    try:
        if args.command == "report":
            return 0 if report(args.run) else 1
        if args.command == "lines":
            return show_lines(args)
        over, under, mirrored = args.harmonic
        way = 0 if over == under else mirrored << 16 | over << 8 | under
        if args.command == "check":
            source = Board(args.port, 250000, args.freq, way=way)
            try:
                source.wait(lambda: source.live and source.frames)
                with tempfile.TemporaryDirectory() as folder:
                    for f, level, what in check(source, args.freq, args.step, args.seconds, folder, args.harmonic):
                        print(f"{f / 1e6:14.6f} MHz {level:7.1f} dB  {what}")
            finally:
                source.close()
            return 0
        signal.signal(signal.SIGTERM, lambda *_: sys.exit())  # so that a recording gets its end
        host, _, number = args.listen.rpartition(":")
        with socket.create_server((host, int(number))) as listener:
            if args.port:
                source = Board(args.port, args.rate, args.freq, open(args.record, "xb") if args.record else None, args.shift, way)
            else:
                source = Recording(args.file, args.rate)
            try:
                if args.port:
                    source.wait(lambda: source.frames or source.live)  # live_sdr may refuse the first frequency, but answers in any case
                serve(source, listener)
            except KeyboardInterrupt:
                pass
            finally:
                source.close()
    except (OSError, ValueError) as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    sys.exit(main())
