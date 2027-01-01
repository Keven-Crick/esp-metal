# SPDX-License-Identifier: MIT OR Apache-2.0
import struct
import unittest
import zlib
import ebm_rx_bridge as rx


def packet(profile, n, payload):
    h = struct.pack('<4sB3sQII', b'EBM1', 1, profile, 7, n, len(payload))
    return h + struct.pack('<I', rx._crc(h+payload)) + payload


class Boundary(unittest.TestCase):
    def test_receive(self):
        self.assertEqual(rx._crc(b'123456789'), 0xe3069283)
        self.assertEqual(rx.receive('adc', packet(bytes(3), 1, b'\xff\xff')), (7, (-1,)))
        f = packet(b'\4\2\0', 32760, b'\x1f'*16380)
        r = rx.record(f, pll_mhz=1997, gain=5, unix_s=1., cycles160=160, us=1,
                      duration160=163800, slot=0, shift=1, dci=0, dcq=0)
        self.assertEqual(struct.unpack_from('<cId4sI', r), (b'F', len(r)-5, 1., b'FSB1', 7))
        self.assertEqual(r[65:-4], f[28:])
        self.assertEqual(zlib.crc32(r[13:-4]), int.from_bytes(r[-4:], 'little'))

    def test_deny(self):
        for op in ('tx_enable','tx_tone','tx_frame','raw_tx','tx','TX','write','unknown',
                   'adc\0tx','gain.tx',0,255,None,b'adc',True):
            with self.subTest(op=op), self.assertRaises(PermissionError):
                rx.receive(op, 1)
        good = packet(bytes(3), 1, bytes(2))
        for value in (good[:-1], good+b'x', good[:-1]+b'x', {'tx':1},
                      packet(b'\0\0\1',1,bytes(2)), packet(b'\x80\0\0',1,bytes(2)),
                      packet(b'\0\xff\0',1,bytes(2)), packet(bytes(3),2,bytes(2))):
            with self.subTest(value=value), self.assertRaises(ValueError):
                rx.receive('adc', value)
        with self.assertRaises(ValueError):
            rx.receive('gain', {'tx_enable':1})


if __name__ == '__main__':
    unittest.main()
