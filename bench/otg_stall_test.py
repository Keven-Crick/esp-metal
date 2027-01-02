#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Does a live recording survive a PC that stops reading? Runs firmware/otg_stall_main.c on an ESP32-S3 and checks every sample. Only Linux.

  otg_stall_test.py BOARD.json IMAGE.bin --out DIR                            a minute, with pauses of 100, 150 and 200 ms
  otg_stall_test.py BOARD.json IMAGE.bin --out DIR --pauses 400 --overrun     one that is too long: the loss has to show
  otg_stall_test.py BOARD.json IMAGE.bin --out DIR --flat-out                 a minute as fast as the PC takes it
  otg_stall_test.py --check RECORDING [--overrun]                             look at a recording again
  otg_stall_test.py --self-test                                               does this program notice errors? Needs no board

The image goes only into RAM. It takes the USB port away from the serial port and gives it back at the end, after 75 s at the latest. If it hangs, a
watchdog resets the chip 5 s later, so nobody has to unplug the board.

A program that only sleeps does not stop the bus: Linux goes on reading into the transfers that are already waiting. So for a pause, this one lets all of
them finish and starts no new one. From the end of the last transfer to the start of the next, no packet can cross the bus. That time is measured, and it
has to be as long as asked for. The board has to see each pause too: its queue grows by what the source makes meanwhile.

Run it with the Python that has esptool. The USB device belongs to root: --own-node gives it to you with sudo while it exists."""
import argparse
import io
import json
import os
import re
import subprocess
import sys
import time
from array import array
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1] / 'host')]
import ebm_stream  # noqa: E402
import otg_capture as otg  # noqa: E402
from board import Board, Refused, sha256, utc  # noqa: E402

FRAME, HEAD, WORDS, STEP = 8064, 28, 2009, 0x9E3779B1  # bytes of a frame and of its header, pairs of samples, and what makes them: see the firmware
FRAME_S = 2 * WORDS / 500e3  # how long the source needs for a frame
RATE = FRAME / FRAME_S  # bytes per second on the bus, headers included
LINK_S = 75  # how long the program keeps the port at most
otg.URBS, otg.URB_BYTES = 16, FRAME  # transfers that wait in the PC: 129 KB


# ---- A recording

def samples(number):
    first = number * WORDS + 1
    return array('I', [x & 0xFFFFFFFF for x in range(first * STEP, (first + WORDS) * STEP, STEP)]).tobytes()


def parse(data):
    """The frames with what is wrong with them, the close record, and the report."""
    at, numbers, bad, gaps = 0, [], [], []
    while len(data) >= at + HEAD:
        magic, version, flags, codec, zero, number, count, size, crc = ebm_stream.HEADER.unpack_from(data, at)
        end = at + HEAD + size
        if magic != b'EBM1' or version != 1 or codec or zero or end > len(data):
            bad.append(f'no frame at byte {at}')
            return numbers, bad, gaps, None, {}
        body = bytes(data[at + HEAD:end])
        if ebm_stream.crc32c(bytes(data[at:at + 24]) + body) != crc:
            bad.append(f'checksum of frame {number}')
        expected = numbers[-1] + 1 if numbers else 0
        if number != expected:
            gaps.append((expected, number))
        at = end
        if flags & 1:
            report = re.fullmatch(rb'REPORT((?: \w+=\d+)+)\n', bytes(data[at:]))
            pairs = [(k, int(v)) for k, v in re.findall(r'(\w+)=(\d+)', report[1].decode())] if report else []
            return numbers, bad, gaps, ebm_stream.CLOSE.unpack(body), fields(pairs)
        if (flags, count, size) != (0, 2 * WORDS, 4 * WORDS) or body != samples(number):
            bad.append(f'samples of frame {number}')
        numbers.append(number)
    bad.append('it has no end')
    return numbers, bad, gaps, None, {}


def fields(pairs):
    """The report as a dictionary. The four numbers of each pause come last, always with the same names."""
    names = ('begin', 'top', 'level', 'end')
    rest = [v for k, v in pairs if k in names]
    return {**{k: v for k, v in pairs if k not in names}, 'pauses': [dict(zip(names, rest[i:i + 4])) for i in range(0, len(rest), 4)]} if pairs else {}


def accepted(data):
    """Does the verifier for all such recordings take it? It knows nothing about this test."""
    end = data.rfind(b'REPORT ')
    try:
        ebm_stream.verify(io.BytesIO(bytes(data[:end])))
        return 'yes'
    except ValueError as error:
        return f'no: {error}'


def check(data, overrun=False, pauses=None):
    """pauses: the ones that the PC made, as record() returns them. Without them, only the recording itself is checked."""
    numbers, bad, gaps, close, report = parse(data)
    lost = sum(b - a for a, b in gaps) + (close[1] + close[2] - numbers[-1] - 1 if close and numbers and close[1] + close[2] > numbers[-1] + 1 and not gaps else 0)
    wrong = list(bad)
    if not report or close is None:
        wrong.append('the report is missing')
    else:
        if (close[1], close[2]) != (report['frames'], report['dropped']) or close[0] != (report['frames'] + report['dropped']) * 2 * WORDS:
            wrong.append('close record and report differ')
        if (len(numbers), lost) != (report['frames'], report['dropped']):
            wrong.append(f"{len(numbers)} frames have arrived and {lost} are missing, but the board says {report['frames']} and {report['dropped']}")
        if report['live'] and report['late_cycles'] >= 4 * report['mhz']:  # the next pair of samples comes after 4 us
            wrong.append('the source did not keep its time')
        if overrun and not (lost and report['high'] == report['queue'] and len(gaps) == 1):
            wrong.append('nothing was lost, or not at once')
        if not overrun and (lost or gaps):
            wrong.append(f'{lost} frames are missing')
    verdict = accepted(data)
    if (verdict == 'yes') == overrun:
        wrong.append(f'the general verifier says {verdict}')
    if pauses is not None and report and not overrun:
        seen = report['pauses']
        if len(seen) != len(pauses):
            wrong.append(f'the board has seen {len(seen)} pauses')
        for p, b in zip(pauses, seen):
            if b['level'] < p['quiet_ms'] / 1000 * RATE:
                wrong.append(f"a pause of {p['quiet_ms']:.0f} ms, but only {b['level']} bytes in the queue")
    return {'ok': not wrong, 'wrong': wrong[:10], 'frames': len(numbers), 'samples': len(numbers) * 2 * WORDS, 'lost_frames': lost, 'gaps': gaps[:10],
            'general_verifier': verdict, 'report': report}


# ---- The PC

class Link(otg.Link):
    def take(self, seconds):
        """The next finished transfer: its number and data. Unlike read(), this does not start it again."""
        end = time.monotonic() + seconds
        while True:
            done = otg.ctypes.c_void_p()
            try:
                self.call(otg.REAP, done)
                break
            except OSError as error:
                if error.errno != otg.errno.EAGAIN:
                    raise
            if time.monotonic() > end:
                raise TimeoutError(f'no data for {seconds} s')
            self.ready.poll(100)
        i = self.index[done.value]
        if self.urbs[i].status:
            raise OSError(-self.urbs[i].status, os.strerror(-self.urbs[i].status))
        return i, otg.ctypes.string_at(self.buffers[i], self.urbs[i].actual_length)

    def start(self, numbers):
        for i in numbers:
            self.call(otg.SUBMIT, self.urbs[i])


def ended(data, at):
    """Where the next frame begins, and whether the report behind the last one is complete."""
    while len(data) >= at + HEAD and data[at:at + 4] == b'EBM1':
        size = int.from_bytes(data[at + 20:at + 24], 'little')
        if len(data) < at + HEAD + size:
            break
        at += HEAD + size
    return at, data[at:at + 7] == b'REPORT ' and data[-1:] == b'\n'


def record(link, live, seconds, lengths):
    """Everything from the first frame to the report. Each pause begins 3 s after the board has got over the last one."""
    data, times, pauses, at, over = bytearray(), [], [], 0, False
    earliest, normal, settled, stop, wanted = None, None, None, False, list(lengths)
    link.start(range(otg.URBS))
    link.command(b'L' if live else b'F')
    while not over:
        i, piece = link.take(3)
        now = time.monotonic()
        data += piece
        times.append((now, len(data)))
        at, over = ended(data, at)
        delay = now - len(data) / RATE  # how late these bytes are, compared with the earliest ones
        earliest = delay if earliest is None else min(earliest, delay)
        late, running = delay - earliest, now - times[0][0]
        if normal is None and running > 4:
            before = sorted(t - n / RATE - earliest for t, n in times)
            normal, settled = before[len(before) * 99 // 100] + 0.002, now
        if pauses and pauses[-1]['caught_up_ms'] is None and late <= normal:
            pauses[-1]['caught_up_ms'], settled = (now - pauses[-1]['to']) * 1000, now
        if running >= seconds and not stop:
            link.command(b'S')
            stop = True
        if not (wanted and live and settled and now > settled + (3 if pauses else 1)) or stop:
            link.start([i])
            continue
        free = [i]
        while len(free) < otg.URBS:  # what Linux has already been asked for still comes
            i, piece = link.take(3)
            free.append(i)
            data += piece
            times.append((time.monotonic(), len(data)))
        begin, length = times[-1][0], wanted.pop(0) / 1000
        time.sleep(max(0.0, length - 0.004))
        while time.monotonic() - begin < length:
            pass
        quiet = time.monotonic()
        link.start(free)
        pauses.append({'asked_ms': length * 1000, 'quiet_ms': (quiet - begin) * 1000, 'at_s': begin - times[0][0], 'to': quiet, 'caught_up_ms': None})
        settled = None
    if wanted and live:
        raise RuntimeError(f'no time was left for {len(wanted)} of the pauses')
    for p in pauses:
        del p['to']
    return bytes(data), times, pauses


def serial_port_back(mac):
    """How long it takes until the serial port has returned, or None. Nothing else may touch the port before its watchdog has acted."""
    start, found = time.monotonic(), otg.wait_for(otg.SERIAL_JTAG, mac, LINK_S + 35)
    if not found and (stale := otg.find(otg.OTG, mac)):
        # The watchdog puts one device in the place of the other without a pause on the bus. A PC that has missed it looks again after a reset.
        fd = os.open(otg.node(stale[0][0]), os.O_RDWR | os.O_CLOEXEC)
        otg.LIBC.ioctl(fd, otg.RESET, None)
        os.close(fd)
        found = otg.wait_for(otg.SERIAL_JTAG, mac, 10)
    return time.monotonic() - start if found else None


def run(args):
    os.umask(0o022)
    board, name = Board(args.board, args.out), args.name or ('flat_out' if args.flat_out else 'overrun' if args.overrun else 'pauses')
    mac = board.usb['serial'].upper()
    result = {'board': board.name, 'image': Path(args.image).name, 'image_sha256': sha256(args.image), 'started': utc(), 'load_before': os.getloadavg()}
    back = 0.0
    try:
        with board.locked():
            try:
                board.power_up_voltage()
                board.esptool(f'{name}.load', 'load_ram', args.image, stub=False, timeout=120)
                found = otg.wait_for(otg.OTG, mac, 20)
                if not found:
                    raise RuntimeError('the USB device of the program did not appear')
                back, link = None, None
                try:
                    if args.own_node:
                        subprocess.run(['sudo', '-n', 'chown', str(os.getuid()), otg.node(found[0][0])], check=True)
                    link = Link(found[0][0])
                    data, times, pauses = record(link, not args.flat_out, args.seconds, args.pauses)
                finally:
                    if link:
                        try:
                            link.command(b'Q')
                        except OSError:
                            pass  # it hangs or is gone: then its watchdog gives the port back
                        os.close(link.fd)
                    back = serial_port_back(mac)
            finally:
                if back is not None:
                    board.wait_idle()
                    board.check()
                    result['flash'] = "unchanged, by the chip's own checksum of all of it"
                    board.restart()
        (args.out / f'{name}.ebm').write_bytes(data)
        (args.out / f'{name}.times').write_text(''.join(f'{t:.6f} {n}\n' for t, n in times))
        result |= check(data, args.overrun, pauses)
        t0, t1 = times[0], times[-1]
        result |= {'pauses': pauses, 'seconds': t1[0] - t0[0], 'kb_per_second': (t1[1] - t0[1]) / (t1[0] - t0[0]) / 1000, 'port_back_s': back}
        if t1[0] - t0[0] < args.seconds:
            result['wrong'].append('too short')
        if back is None or back > 2:
            result['wrong'].append('the serial port was not back within 2 s')
        result['ok'] = not result['wrong']
    except (Refused, RuntimeError, OSError, subprocess.SubprocessError, SystemExit) as error:
        result |= {'ok': False, 'wrong': [f'{type(error).__name__}: {error}'], 'port_back_s': back}
    result |= {'finished': utc(), 'load_after': os.getloadavg()}
    (args.out / f'{name}.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


def show(r):
    b = r.get('report') or {}
    if b:
        print(f"{r['frames']:,} frames, {r['samples']:,} samples: every one {'right' if not r['wrong'] else 'checked'}. Lost: {r['lost_frames']} frames. "
              f"The general verifier takes it: {r['general_verifier']}")
        print(f"Queue: at most {b['high']:,} of {b['queue']:,} bytes. Latest pair of samples: {b['late_cycles'] / b['mhz']:.2f} us after its time. "
              f"Oldest sample when the PC took it: {b['oldest_us'] / 1000:.0f} ms. Transfers that began too late: {b['late_transfers']}")
        print(f"Time left on the core that serves USB: {b['spare_us'] / b['ms'] / 10:.1f}%")
    if 'kb_per_second' in r:
        print(f"{r['kb_per_second']:.1f} KB per second over {r['seconds']:.1f} s. The serial port was back after {r['port_back_s']:.1f} s")
    for p, q in zip(r.get('pauses') or [], b.get('pauses') or []):
        caught = 'never' if p['caught_up_ms'] is None else f"{p['caught_up_ms'] / 1000:.1f} s"
        print(f"Pause of {p['quiet_ms']:.1f} ms, {p['at_s']:.1f} s after the start: {q['level']:,} bytes waited. All caught up after {caught} on the clock of the PC, "
              f"{(q['end'] - q['top']) * FRAME_S:.1f} s on that of the board")
    print('ok' if r['ok'] else f"FAILED: {'; '.join(r['wrong'])}")


# ---- Does it notice errors?

def frame(number, body=None):
    return ebm_stream.frame(number, 2 * WORDS, samples(number) if body is None else body)


def stream(numbers, dropped=0, level=150000, **other):
    total = len(numbers) + dropped
    close = ebm_stream.frame(total, 0, ebm_stream.CLOSE.pack(total * 2 * WORDS, len(numbers), dropped, not dropped), flags=1)
    says = {'live': 1, 'mhz': 240, 'ms': 96, 'frames': len(numbers), 'dropped': dropped, 'late_cycles': 99, 'queue': 346752, 'high': 346752 if dropped else level, 'longest_transfer_ms': 9,
            'oldest_us': 9, 'late_transfers': 0, 'spare_us': 95000, 'pauses': 1, 'begin': 1, 'top': 2, 'level': level, 'end': 5} | other
    return [frame(n) for n in numbers] + [close, b'REPORT' + ''.join(f' {k}={v}' for k, v in says.items()).encode() + b'\n']


def self_test():
    good, pause = stream(range(9)), [{'quiet_ms': 100.0}]
    joined = b''.join(good)
    assert check(joined)['ok'] and check(joined, pauses=pause)['ok'] and not check(joined, overrun=True)['ok']
    gap = stream([0, 1, 2, 6, 7, 8], 3)
    assert check(b''.join(gap), overrun=True)['ok'] and not check(b''.join(gap))['ok']
    wrong = bytearray(samples(4))
    wrong[1234] ^= 1
    damage = {
        'a bit has changed on the way': joined[:20000] + bytes([joined[20000] ^ 4]) + joined[20001:],
        'a sample is wrong by 1, with a right checksum': b''.join(good[:4] + [frame(4, bytes(wrong))] + good[5:]),
        'a frame is missing': b''.join(good[:4] + good[5:]),
        'a frame is missing, and the numbers hide it': b''.join(good[:4] + [frame(n, samples(n + 1)) for n in range(4, 8)] + stream(range(8))[8:]),
        'the last frame is missing': b''.join(good[:8] + good[9:]),
        'a frame came twice': b''.join(good[:5] + good[4:]),
        'two frames have changed places': b''.join(good[:4] + [good[5], good[4]] + good[6:]),
        'a byte is missing': joined[:20000] + joined[20001:],
        'the end is missing': b''.join(good[:9]),
        'the report is missing': b''.join(good[:10]),
        'the board has lost a frame and does not say so': b''.join(good[:4] + good[5:9] + good[9:10] + stream(range(8))[9:]),
        'the source was late': b''.join(stream(range(9), late_cycles=960)),
        'the board has not seen the pause': b''.join(stream(range(9), level=90000)),
    }
    for what, data in damage.items():
        assert not check(data, pauses=pause)['ok'], what
        print(f'noticed: {what}')
    for what, data in {'nothing was lost': joined, 'more is missing than the board says': b''.join(gap[:4] + gap[5:])}.items():
        assert not check(data, overrun=True)['ok'], what
        print(f'noticed in an overrun: {what}')
    print('SELF_TEST_PASS')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('board', nargs='?', metavar='BOARD.json')
    p.add_argument('image', nargs='?')
    p.add_argument('--out', type=Path)
    p.add_argument('--name', help='of the files in DIR. If not given: pauses, overrun or flat_out')
    p.add_argument('--seconds', type=float, default=60)
    p.add_argument('--pauses', type=lambda text: [float(v) for v in text.split(',')], default=[100, 150, 200], metavar='MS,MS,...')
    p.add_argument('--overrun', action='store_true', help='the pause is longer than the queue: the test passes if exactly the frames are missing that the board has counted')
    p.add_argument('--flat-out', action='store_true')
    p.add_argument('--own-node', action='store_true')
    p.add_argument('--check', type=Path, metavar='RECORDING')
    p.add_argument('--self-test', action='store_true')
    args = p.parse_args()
    if args.self_test:
        return self_test()
    if args.check:
        result = check(args.check.read_bytes(), args.overrun)
    elif args.board and args.image and args.out:
        args.out.mkdir(parents=True, exist_ok=True)
        result = run(args)
    else:
        p.error('a board file, an image and --out are needed')
    show(result)
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
