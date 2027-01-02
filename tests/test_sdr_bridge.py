# SPDX-License-Identifier: MIT OR Apache-2.0
"""Checks host/sdr_bridge.py without a board: test_sdr_bridge.py [PROGRAM [LIVE]]

PROGRAM is the built baremetal/tests/test_multiband_sdr.c. It plays a board that runs sdr_dsp_bench, at the other end of a
pseudo-terminal, so everything from the decimator to a connected rtl_tcp program runs as it would with real hardware.
LIVE is the built baremetal/tests/test_live_sdr.c, which plays an ESP32-C5 that runs live_sdr.
"""
import array
import cmath
import contextlib
import io
import math
import os
import pty
import random
import select
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tty
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
import ebm_stream  # noqa: E402
import sdr_bridge  # noqa: E402


def write(path, blocks, flags=0, codec=0):
    """An EBM1 recording of these payloads."""
    counts = [2 * len(b) if codec == 2 else len(b) // 2 for b in blocks]
    data = b"".join(ebm_stream.frame(seq, n, b, codec, flags) for seq, (n, b) in enumerate(zip(counts, blocks)))
    last = ebm_stream.CLOSE.pack(sum(counts), len(blocks), 0, 1)
    path.write_bytes(data + ebm_stream.frame(len(blocks), 0, last, flags=1))


def read_exactly(fd, n):
    return b"".join(os.read(fd, 1) for _ in range(n))


def serial_line():
    """Raw from the start. Otherwise the system echoes what a board says first, and the board takes the G in "Send G to start" for its command."""
    board, line = pty.openpty()
    tty.setraw(line)
    return board, line


def connect(address):
    """With little room for old samples. A simulated board is faster than a real one and would fill megabytes with them."""
    connection = socket.socket()
    connection.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
    connection.settimeout(20)
    connection.connect(address)
    return connection


class Program:
    """What SDR++ and the others do."""

    def __init__(self, listener):
        self.socket = connect(listener.getsockname())
        assert self.read(12) == b"RTL0" + struct.pack(">II", 5, 29)

    def read(self, n):
        data = bytearray()
        while len(data) < n:
            part = self.socket.recv(min(65536, n - len(data)))
            assert part, "the bridge closed the connection"
            data += part
        return bytes(data)

    def send(self, *commands):
        self.socket.sendall(b"".join(struct.pack(">BI", *c) for c in commands))


@contextlib.contextmanager
def bridge(source):
    log = []
    with socket.create_server(("127.0.0.1", 0)) as listener:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)  # see connect()
        server = threading.Thread(target=sdr_bridge.serve, args=(source, listener, log.append))
        server.start()
        try:
            yield listener, log
        finally:
            source.close()
            server.join()


def frequencies(data, rate):
    """Momentary frequency between samples, in Hz."""
    x = [complex(i - 127.5, q - 127.5) for i, q in zip(data[::2], data[1::2])]
    return [cmath.phase(b * a.conjugate()) * rate / 2 / math.pi for a, b in zip(x, x[1:])]


def tone(f, hz, rate):
    return abs(sum(v * cmath.exp(-2j * math.pi * hz * k / rate) for k, v in enumerate(f))) * 2 / len(f)


def test_scanner():
    rng, items, data = random.Random(1), [], b""
    for seq in range(60):
        text = rng.choice([b"", b"\nEBM1 is not a frame\n", b"EBM", b"EBM1\1" + bytes(28) + b"\1"])
        payload = rng.randbytes(2 * rng.randrange(1, 400)) + rng.choice([b"", b"EBM1\1\0\0\0"])
        items.append(payload)
        data += text + ebm_stream.frame(seq, len(payload) // 2, payload)
    for damage in (None, *range(8)):
        hit = bytearray(data)
        if damage is not None:
            hit[rng.randrange(len(hit))] ^= 1 << damage
        scanner, got, at = sdr_bridge.Scanner(), [], 0
        while at < len(hit):
            n = rng.randrange(1, 900)
            got += [item[4] for item in scanner.feed(hit[at:at + n]) if not isinstance(item, bytes)]
            at += n
        got += [item[4] for item in scanner.feed(bytes(1 << 18)) if not isinstance(item, bytes)]
        assert got == items if damage is None else len(got) >= len(items) - 1 and set(got) <= set(items), damage


def test_resampler():
    rng = random.Random(2)
    for have, want in ((250000, 250000), (250000, 1008000), (250000, 2400000), (250000, 2048000), (400000, 240000)):
        x = array.array("H", rng.randbytes(2 * 60000))
        convert, y, at = sdr_bridge.Resampler(have, want), b"", 0
        while at < len(x):
            n = rng.randrange(1, 5000)
            y += convert(x[at:at + n].tobytes())
            at += n
        y = array.array("H", y)
        assert len(y) >= len(x) * want // have - 2000 and all(v == x[k * have // want] for k, v in enumerate(y))


def test_recording(folder):
    """Header, samples, commands and a second program, with a recording of 16-bit I and Q."""
    rng = random.Random(3)
    x = array.array("h", [rng.randrange(-32768, 32768) for _ in range(20000)])
    write(folder / "a.ebm", [x[k:k + 1000].tobytes() for k in range(0, 20000, 1000)], flags=4)
    expected = bytes((v >> 8) + 128 for v in x)
    source = sdr_bridge.Recording(folder / "a.ebm", 200000)
    with bridge(source) as (listener, log):
        program = Program(listener)
        got = program.read(60000)
        assert expected * 3 == got
        program.send((5, -1000000 & 0xffffffff), (13, 4000000000), (2, 0))  # nonsense, which must not end the connection
        program.send((1, 433920000), (3, 1), (4, 207), (5, 12), (99, 7), (2, 1000000))
        for _ in range(100):  # the new rate comes behind what is already on the way
            got = array.array("H", program.read(20000))
            start = next((k for k in range(1, 6) if got[k - 1] != got[k]), 5)
            if all(len(set(got[k:k + 5])) == 1 for k in range(start, len(got) - 5, 5)):
                break
        else:
            raise AssertionError("samples are not repeated")
        assert "  1000000 samples per second, made from 200000" in log
        assert log[2:5] == [f"  command {n} ignored, {v} is out of range" for n, v in ((5, -1000000), (13, 4000000000), (2, 0))], log
        assert log[5:9] == ["  frequency 433.920000 MHz", "  gain 20.7 dB", "  frequency 433.920000 MHz, +12 ppm", "  unknown command 99"], log
        program.socket.close()
        Program(listener).read(1000)
        assert log[-1].endswith("connected") and "it left" in log[-2]


def test_symbols(folder):
    """4-level FSK like DMR and a tone in narrow FM keep their frequencies and their timing on the way to a program."""
    rate, rng = 250000, random.Random(4)
    symbols = [rng.choice((-3, -1, 1, 3)) for _ in range(240)]
    phase, x = 0.0, array.array("h")
    for k in range(25000):
        f = 648 * symbols[k * 4800 // rate] if k < 12500 else 2500 * math.sin(2 * math.pi * 1000 * k / rate)
        phase += 2 * math.pi * (15000 + f) / rate
        x.extend((round(12000 * math.cos(phase)), round(12000 * math.sin(phase))))
    write(folder / "b.ebm", [x[k:k + 1000].tobytes() for k in range(0, 50000, 1000)], flags=4)
    with bridge(sdr_bridge.Recording(folder / "b.ebm", rate)) as (listener, _):
        f = [v - 15000 for v in frequencies(Program(listener).read(50000), rate)]
    for n, symbol in enumerate(symbols):
        middle = f[round((n + 0.25) * rate / 4800):round((n + 0.75) * rate / 4800)]
        assert abs(sum(middle) / len(middle) / 648 - symbol) < 0.2, n
    assert abs(tone(f[12500:24750], 1000, rate) - 2500) < 25


def test_lines(folder):
    """Two recordings at 16 MS/s, 4 bits each for I and Q, of signals through four harmonics, one of them mirrored, and a spur."""
    rate, pll, rng = 16000000, (2437000000, 2447000000), random.Random(5)
    real = {6: (2443.1e6, 1.0), -5: (2437e6 * 5 / 6 + 1.9e6, 1.8), 11: (2447e6 * 11 / 6 - 2.2e6, 1.5), 3: (2437e6 / 2 - 3.3e6, 1.5)}
    for name, tuned in zip("cd", pll):
        parts = [((hz if k > 0 else -hz) - k * tuned / 6, level) for k, (hz, level) in real.items()] + [(-5.1e6, 0.5)]
        parts = [(f, level) for f, level in parts if abs(f) < 7.5e6]
        parts += [(-f, level / 8) for f, level in parts]
        turn = [level + 0j for _, level in parts]
        step = [cmath.exp(2j * math.pi * f / rate) for f, _ in parts]
        data = bytearray()
        for _ in range(24 * 1024):
            v = sum(turn) * 1.0
            turn = [a * b for a, b in zip(turn, step)]
            i, q = (max(-8, min(7, math.floor(c + rng.random()))) for c in (v.real, v.imag))
            data.append(i & 15 | (q & 15) << 4)
        write(folder / f"{name}.ebm", [bytes(data[k:k + 1024]) for k in range(0, len(data), 1024)], flags=4, codec=2)
    for k, place in ((6, 6.1e6), (-5, -1.9e6)):
        one, kept, found = sdr_bridge.lines(folder / "c.ebm", folder / "d.ebm", rate, pll, k)
        names = {round(at / 1e5): h for at, _, h in found}
        assert names[61] == 6 and names[-19] == -5 and names[-51] == 0 and names.get(-33) in (3, None), found
        assert abs(sdr_bridge.radio(place, k, pll[0]) - real[k][0]) < 1
        wanted = round(place / rate * 1024) + 512
        for before, after in zip(one, kept):
            away = [b for b in range(1024) if abs(b - wanted) > 3]
            assert k == -5 or max(before[b] for b in away) > 2 * before[wanted]
            assert max(after[b] for b in away) * 30 < max(after[wanted - 1:wanted + 2])
    with contextlib.redirect_stdout(io.StringIO()) as out:
        sdr_bridge.draw(kept)
    assert all(row.count(" ") > 60 for row in out.getvalue().splitlines())


def test_gap(folder):
    """Frames that get lost on the way become silence, so that later samples keep their time, and spoil the recording."""
    board, line = serial_line()
    source = sdr_bridge.Board(os.ttyname(line), 250000, 100000000, open(folder / "gap.ebm", "xb"))
    assert read_exactly(board, 11) == b"G" + struct.pack(">BIBI", 2, 250000, 1, 100000000)
    for seq in (*range(60, 67), 90, 91, 94, 0, 1):  # seven from before us, and it starts again after 94
        os.write(board, b"text\n" + ebm_stream.frame(seq, 4, bytes([seq] * 8)))
    got = b"".join(source.read() for _ in range(5))
    assert got == b"".join(bytes([v] * 8) for v in (90, 91, 128, 128, 94, 0, 1)) and source.missing == 2
    source.set_rate(300000)
    source.set_rate(500000)  # more than USB can carry
    assert read_exactly(board, 10) == struct.pack(">BIBI", 2, 400000, 2, 250000)
    source.close()
    with open(folder / "gap.ebm", "rb") as f:
        try:
            ebm_stream.verify(f)
        except ValueError as error:
            assert str(error) == "sequence expected 2 got 4"
        else:
            raise AssertionError("a recording with a gap was accepted")


def test_stopped(folder):
    """A board stops when the PC reads nothing for 10 s. Then it gets a new start with all that was set last, and the recording has a gap. It gets none before its first samples, or
    if it has refused a frequency."""
    board, line = serial_line()
    usual, sdr_bridge.QUIET = sdr_bridge.QUIET, 1
    source = sdr_bridge.Board(os.ttyname(line), 250000, 100000000, open(folder / "stopped.ebm", "xb"), log=lambda _: None)
    said = lambda seconds: os.read(board, 100) if select.select([board], [], [], seconds)[0] else b""  # noqa: E731
    try:
        assert said(5) == b"G" + struct.pack(">BIBI", 2, 250000, 1, 100000000) and not said(0.7)
        source.command(4, 60)
        source.tune(99000000)
        assert read_exactly(board, 10) == struct.pack(">BIBI", 4, 60, 1, 99000000)
        for seq in range(8):  # seven from before us
            os.write(board, ebm_stream.frame(seq, 4, bytes([seq] * 8)))
        assert source.read() == bytes([7] * 8)
        assert said(5)[:16] == b"G" + struct.pack(">BIBIBI", 2, 250000, 1, 99000000, 4, 60)  # on a busy PC, more of them can have come
        os.write(board, ebm_stream.frame(8, 4, bytes([8] * 8)) + b"REFUSED lo_mhz=3500.0\n")
        assert source.read() == bytes([8] * 8)
        while not source.said:
            time.sleep(0.01)
        while said(0):  # from before it heard that
            pass
        assert not said(0.7)
    finally:
        source.close()
        sdr_bridge.QUIET = usual
    with open(folder / "stopped.ebm", "rb") as f:
        try:
            ebm_stream.verify(f)
        except ValueError as error:
            assert str(error).startswith("sequence expected 1 got "), error
        else:
            raise AssertionError("a recording with a hole was accepted")


def test_board(program, folder):
    """The board's own program at the other end of the serial line: tuning, rates, gain and the recording."""
    board, line = serial_line()
    process = subprocess.Popen([program, "--board"], stdin=board, stdout=board)
    source = sdr_bridge.Board(os.ttyname(line), 250000, 99900000, open(folder / "new.ebm", "xb"))
    try:
        with bridge(source) as (listener, log):
            client = Program(listener)
            for hz, ppm, rate, asked, gain in ((99970000, 0, 250000, 250000, 60), (100050000, 0, 250000, 1000000, 0),
                                               (100100000, 0, 400000, 400000, 0), (100000000, -200, 200000, 200000, 60)):
                client.send((2, asked), (1, hz), (5, ppm & 0xffffffff), (4, gain))
                hz -= ppm * 100
                for _ in range(100):  # the board follows after a moment
                    data = array.array("H", client.read(asked // 5))[::asked // rate].tobytes()
                    f = frequencies(data, rate)
                    f = f[:len(f) // (rate // 1250) * (rate // 1250)]
                    off = sum(f) / len(f)
                    deviation = tone([v - off for v in f], 1250, rate)
                    clipped = max(data) == 255  # the station nearly has full scale, so 6 dB are too much
                    if abs(off - (100000000 - hz)) < 100 and abs(deviation - 2500) < 75 and clipped == (gain == 60):
                        break
                else:
                    raise AssertionError((hz, rate, gain, off, deviation, clipped))
            assert source.missing == source.scanner.damaged == 0, (source.missing, source.scanner.damaged)
            client.socket.close()
    finally:
        process.kill()
        process.wait()
    with open(folder / "new.ebm", "rb") as f:
        frames, samples, _ = ebm_stream.verify(f)
    assert samples == 994 * frames > 100000
    print(f"  board: {samples} samples through the serial line and TCP, none lost")


def strongest(data, rate):
    """The place of the strongest line, in Hz."""
    x = [complex(i - 127.5, q - 127.5) for i, q in zip(data[::2], data[1::2])]
    n = 1 << (len(x).bit_length() - 1)
    spectrum = [abs(v) for v in sdr_bridge.fft([v * math.sin(math.pi * k / n) ** 2 for k, v in enumerate(x[:n])])]
    k = max(range(n), key=spectrum.__getitem__)
    return (k - n if k >= n // 2 else k) * rate / n


def test_live(program, folder):
    """Both bands, all three formats, a refusal, frequencies beyond 32 bits, and what is real at two PLL frequencies."""
    board, line = serial_line()
    process = subprocess.Popen([program, "--board"], stdin=board, stdout=board)
    said = []
    source = sdr_bridge.Board(os.ttyname(line), 250000, 2437000000, log=said.append)
    try:
        source.wait(lambda: source.live and source.frames)
        quick = source.command
        source.command = lambda *what: (quick(*what), time.sleep(0.05))  # as on a busy PC: the board tunes before the next command comes
        for hz, line_at, what in ((2437000000, 2437.02, "real"), (2447950000, 2448.0, "the chip's own crystal, 51 x 48 MHz")):
            found = sdr_bridge.check(source, hz, 30000, 0.2, folder)
            assert [w for f, _, w in found if abs(f / 1e6 - line_at) < 0.0005] == [what], found
            assert [w for f, _, w in found if abs(f - hz - 41000) < 500] == ["spur of the chip"], found
            assert sum(w == "real" for _, _, w in found) == (what == "real"), found  # nor the station 11 MHz away, which folds in
        found = sdr_bridge.check(source, 2437000000, 20000, 0.2, folder)  # now it is in the middle of the second recording
        assert [w[:13] for f, _, w in found if abs(f / 1e6 - 2437.02) < 0.0005] == ["in the middle"], found
        source.command = quick
        with bridge(source) as (listener, _):
            client = Program(listener)
            with client.socket:
                for hz, shift, rate, place in ((2437000000, 0, 250000, 20000), (2437100000, 0, 400000, -80000), (2436500000, 0, 1920000, 520000),
                                               (2220000000, 3000000000, 250000, 30000)):
                    source.shift = shift
                    client.send((2, rate), (1, hz))
                    for _ in range(200):
                        at = strongest(client.read(32768), rate)
                        if abs(at - place) < 300 and f"rf_mhz={(hz + shift) / 1e6:.6f}" in source.said:
                            break
                    else:
                        raise AssertionError((hz, shift, rate, at, source.said))
                    assert f" bits={ {250000: 8, 400000: 4, 1920000: 1}[rate]} " in source.said and source.said.endswith(" tx=0"), source.said
                assert " path=5g mirrored=0 " in source.said
                source.shift, source.said = 0, ""
                client.send((1, 3500000000))
                try:
                    source.wait(lambda: False)
                except ValueError as error:
                    assert "REFUSED lo_mhz=3500.0" in str(error), error
                assert source.missing == source.scanner.damaged == 0, (source.missing, source.scanner.damaged, said)
        # The bridge as a process of its own, on a board that has said long ago who it is, and at 100 MHz, which is out of its reach
        command = [sys.executable, "-uB", sdr_bridge.__file__, "serve", "--port", os.ttyname(line), "--listen", "127.0.0.1:0"]
        refused = subprocess.run(command, capture_output=True, text=True, timeout=20)  # because this test has the port open as well
        assert refused.returncode == 2 and f"busy. Another program is using it (device open). PID {os.getpid()}" in refused.stderr, refused
        server = subprocess.Popen(command, stdout=subprocess.PIPE, text=True, pass_fds=(line,))
        os.close(line)  # from now on, only the bridge has it
        try:
            port = next(int(text.split(":")[1].split(",")[0]) for text in server.stdout if text.startswith("rtl_tcp server"))
            with connect(("127.0.0.1", port)) as program, program.makefile("rb") as f:
                assert f.read(12)[:4] == b"RTL0" and f.read(100000) == b"\x80" * 100000
                program.sendall(struct.pack(">BI", 1, 2437000000))
                assert any(abs(strongest(f.read(32768), 250000) - 20000) < 300 for _ in range(200))
        finally:
            server.kill()
            server.wait()
            server.stdout.close()
    finally:
        process.kill()
        process.wait()
    assert all(text.endswith(" tx=0") for text in said if "TUNED" in text or "ENDED" in text), said
    print(f"  live_sdr: {sum('TUNED' in text for text in said)} times tuned, every line where it belongs")


def test_report(program, folder):
    """A whole benchmark run is accepted. One isn't if a sample, a frame or the end is missing, or if the board says that it failed."""
    run = subprocess.run([program, "--run"], stdout=subprocess.PIPE, check=True).stdout
    assert run.count(b"\nSTREAM ") == 16
    with contextlib.redirect_stdout(io.StringIO()) as out:
        (folder / "run.raw").write_bytes(run)
        assert sdr_bridge.report(folder / "run.raw"), out.getvalue()
    assert out.getvalue().count("arrived:") == 16 and "WRONG" not in out.getvalue()
    run, end = run[:run.index(b"\nSTREAM in=16000000 out=250000")], b"DONE=00000064\n"
    at, close = run.rindex(b"EBM1\1\0\0"), run.rindex(b"EBM1\1\1\0")
    n, size = struct.unpack_from("<II", run, at + 16)
    seq = struct.unpack_from("<Q", run, at + 8)[0]
    cut = ebm_stream.frame(seq, n, run[at + 30:at + 28 + size] + b"\x80\x80")
    failed = ebm_stream.frame(seq + 1, 0, run[close + 28:close + 52] + b"\0", flags=1)
    for data, good in ((run + end, True), (run, False), (run[:at] + cut + run[at + 28 + size:] + end, False),
                       (run[:at] + run[at + 28 + size:] + end, False), (run[:close] + failed + run[close + 53:] + end, False)):
        (folder / "run.raw").write_bytes(data)
        with contextlib.redirect_stdout(io.StringIO()) as out:
            assert sdr_bridge.report(folder / "run.raw") is good, out.getvalue()


def main():
    with tempfile.TemporaryDirectory() as name:
        folder = Path(name)
        test_scanner()
        test_resampler()
        test_recording(folder)
        test_symbols(folder)
        test_lines(folder)
        test_gap(folder)
        test_stopped(folder)
        if len(sys.argv) > 1:
            test_board(sys.argv[1], folder)
            test_report(sys.argv[1], folder)
        if len(sys.argv) > 2:
            test_live(sys.argv[2], folder)
    print("SDR_BRIDGE_PASS" + ("" if len(sys.argv) > 1 else " (without the board's program)"))


if __name__ == "__main__":
    main()
