# SPDX-License-Identifier: MIT OR Apache-2.0
"""40 MHz B64 cell 11: even a valid EBM1 stream can contain bad pulses."""
from io import BytesIO
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'host'))
from ebm_stream import CLOSE, frame, verify

PACKETS = 2
DEPTH = PACKETS * 2048
WIDTH = (20, 40, 80, 160)
# Lane, first edge, anomalous complete intervals and start of the anomaly.
FAULTS = ((0, 3, (1, 19), 303), (1, 33, (31, 29), 273),
          (2, 47, (60,), 287), (3, 102, (140,), 262))


def fixture(faulty):
    # Recreate only the four timer lanes. No SPI or independent clock claim.
    lanes = []
    for k, first, widths, start in FAULTS:
        w = WIDTH[k]
        pre = (start-first)//w if faulty else 0
        runs = [first] + [w]*pre + (list(widths) if faulty else [])
        levels = (0, 1 << k)
        prefix = b''.join(bytes([levels[i % 2]])*n for i, n in enumerate(runs))
        period = b''.join(bytes([levels[(len(runs)+i) % 2]])*w for i in (0, 1))
        lanes.append((prefix + period*(DEPTH//len(period)+1))[:DEPTH])
    samples = bytes(a | b | c | d for a, b, c, d in zip(*lanes))
    packets = [frame(i, 1024, samples[i*2048:(i+1)*2048]) for i in range(PACKETS)]
    packets.append(frame(PACKETS, 0, CLOSE.pack(DEPTH//2, PACKETS, 0, 1), flags=1))
    return BytesIO(b''.join(packets))


def check_capture(stream):
    data = bytearray()
    def receive(seq, values):
        data.extend(struct.pack('<1024h', *values))
    frames, words, _ = verify(stream, receive)
    if (frames, words, len(data)) != (PACKETS, DEPTH//2, DEPTH):
        raise ValueError('depth')
    errors = []
    for k, width in enumerate(WIDTH):
        mask = 1 << k
        edges = [i for i in range(1, DEPTH) if (data[i-1] ^ data[i]) & mask]
        if abs(len(edges) - DEPTH/width) > 2:
            raise ValueError('aggregate')
        # Only the two record ends can truncate a pulse, never a DMA boundary.
        errors.extend((k, a, b-a) for a, b in zip(edges, edges[1:]) if b-a != width)
    if errors:
        raise ValueError('width', errors)


class Flagship(unittest.TestCase):
    def test_full_buffers(self):
        check_capture(fixture(False))
        with self.assertRaises(ValueError) as caught:
            check_capture(fixture(True))
        self.assertEqual(caught.exception.args, ('width', [
            (0, 303, 1), (0, 304, 19), (1, 273, 31), (1, 304, 29),
            (2, 287, 60), (3, 262, 140)]))


if __name__ == '__main__':
    unittest.main()
