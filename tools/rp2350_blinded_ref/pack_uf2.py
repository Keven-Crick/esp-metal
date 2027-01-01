#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Pack an RP2350 RISC-V flash image. Keep the UF2 with the source operator."""
import argparse
import hashlib
from pathlib import Path
import secrets
import struct

BASE = 0x10000000
PREFIX = struct.pack('<8I', 0xffffded3, 0x11010142, 0x344, BASE+40,
                     0x20040000, 0x4ff, 0, 0xab123579)


def header(i, n):
    return struct.pack('<8I', 0x0a324655, 0x9e5d5157, 0x2000, BASE+256*i,
                       256, i, n, 0xe48bff5a)


def unpack(data):
    n, rem = divmod(len(data), 512)
    if rem or not 1 <= n <= 16:
        raise ValueError('UF2 length')
    result = bytearray()
    for i in range(n):
        b = data[i*512:i*512+512]
        if b[:32] != header(i, n) or b[288:] != bytes(220)+struct.pack('<I', 0x0ab16f30):
            raise ValueError('UF2 block')
        result.extend(b[32:288])
    if result[:32] != PREFIX or not any(result[32:40]):
        raise ValueError('image definition or seed')
    return bytes(result)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('binary', type=Path)
    p.add_argument('uf2', type=Path)
    a = p.parse_args()
    raw = a.binary.read_bytes()
    if not 40 < len(raw) <= 4096 or raw[:40] != PREFIX+bytes(8):
        p.error('expected linked image with empty seed slot')
    seed = (secrets.randbelow((1<<64)-1)+1).to_bytes(8,'little')
    image = PREFIX+seed+raw[40:]+b'\xff'*(-len(raw)%256)
    n = len(image)//256
    wire = b''.join(header(i,n)+image[256*i:256*i+256]+bytes(220)+struct.pack('<I',0x0ab16f30)
                    for i in range(n))
    if unpack(wire) != image:
        raise ValueError('UF2 round trip')
    with a.uf2.open('xb') as f:
        f.write(wire)
    with a.uf2.with_suffix('.commit').open('x') as f:
        print(hashlib.sha256(seed).hexdigest(), file=f)
    print(f'RP2350 RV32 family=0xe48bff5a pc=0x10000028 image={len(raw)} UF2 blocks={n} roundtrip=OK')


if __name__ == '__main__':
    main()
