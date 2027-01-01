# SPDX-License-Identifier: MIT OR Apache-2.0
"""Offline EBM1 receive records. No device access."""
import math
import struct
import zlib

__all__ = ['receive', 'record']


_CRC32C = list(range(256))
for _ in range(8):
    _CRC32C = [(v >> 1) ^ (0x82f63b78 if v & 1 else 0) for v in _CRC32C]
_CRC32C = tuple(_CRC32C)


# Advance the base table by one zero byte per slice.
_slices = [_CRC32C]
for _ in range(7):
    _slices.append(tuple(_CRC32C[v & 255] ^ (v >> 8) for v in _slices[-1]))


def _crc(data):
    c = 0xffffffff
    t0, t1, t2, t3, t4, t5, t6, t7 = _slices
    end = len(data) & ~7
    for word, a, b, d, e in struct.iter_unpack('<I4B', memoryview(data)[:end]):
        c ^= word
        c = (t7[c & 255] ^ t6[(c >> 8) & 255] ^ t5[(c >> 16) & 255] ^ t4[c >> 24]
             ^ t3[a] ^ t2[b] ^ t1[d] ^ t0[e])
    for b in data[end:]:
        c = _CRC32C[(c ^ b) & 255] ^ (c >> 8)
    return c ^ 0xffffffff


def receive(op, value):
    if type(op) is not str or op not in ('pll_mhz', 'gain', 'adc', 'usb_iq'):
        raise PermissionError('not a receive event')
    if op in ('pll_mhz', 'gain'):
        lo, hi = (1, 65535) if op == 'pll_mhz' else (0, 255)
        if type(value) is not int or not lo <= value <= hi:
            raise ValueError('invalid telemetry')
        return value
    if type(value) is not bytes or not 28 <= len(value) <= 131100:
        raise ValueError('bad frame')
    prefix, seq, n, size, crc = struct.unpack_from('<8sQIII', value)
    expected = b'EBM1\1' + (b'\0\0\0' if op == 'adc' else b'\4\2\0')
    data = value[28:]
    if prefix != expected or not 1 <= n <= 65536 or size != len(data):
        raise ValueError('unexpected profile')
    if (2*n != size if op == 'adc' else n != 2*size) or _crc(value[:24]+data) != crc:
        raise ValueError('bad size or checksum')
    return seq, struct.unpack(f'<{n}h', data) if op == 'adc' else data


def record(frame, *, pll_mhz, gain, unix_s, cycles160, us, duration160, slot, shift, dci, dcq):
    """Return one Observatory F record from unclipped 16 MS/s packed I,-Q."""
    seq, iq = receive('usb_iq', frame)
    receive('pll_mhz', pll_mhz)
    receive('gain', gain)
    if len(iq) != 16380 or type(unix_s) is not float or not math.isfinite(unix_s):
        raise ValueError('bad snapshot')
    if any(type(i) is not int for i in (cycles160, us, duration160, slot, shift, dci, dcq)):
        raise ValueError('integer metadata required')
    try:
        header = struct.pack('<4sIQQIIHHBBBBhhII', b'FSB1', seq, cycles160, us,
                             duration160, slot, len(iq), pll_mhz, 6, 4, shift, gain,
                             dci, dcq, 0, len(iq))
    except struct.error as exc:
        raise ValueError('metadata out of range') from exc
    body = header + iq
    return struct.pack('<cId', b'F', len(body)+12, unix_s) + body + struct.pack('<I', zlib.crc32(body))
