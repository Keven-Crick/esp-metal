#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Verify uniformly sampled GP2..GP6 packed into bits 0..4, earliest byte first."""
import argparse
import math
import hashlib
import json
from pathlib import Path


def expected(seed):
    mask = (1 << 64)-1
    x = int.from_bytes(seed, 'little')
    if len(seed) != 8 or not x:
        raise ValueError('seed length or zero')
    symbols = []
    for k in range(528):
        if k < 16:
            bit = (0xd391 >> (15-k)) & 1
        else:
            x ^= x >> 12
            x ^= (x << 25) & mask
            x ^= x >> 27
            bit = ((x * 0x2545f4914f6cdd1d) & mask) >> 63
        symbols.append(bit | ((bit^1)<<1) | ((k==0)<<2) | ((k<16)<<3))
    return bytes(symbols)


def verify(raw, rate, seed, commitment):
    if hashlib.sha256(seed).hexdigest() != commitment:
        raise ValueError('seed commitment')
    model = expected(seed)
    if not math.isfinite(rate) or rate < 800000 or len(raw) < 2:
        raise ValueError('sample rate or length')
    # Check both clock phases, including partial first and last phases.
    runs = []
    last = 0
    for i, v in enumerate(raw):
        if v > 31:
            raise ValueError('unmapped lane')
        if (v ^ raw[last]) & 16:
            runs.append((last, i, raw[last]))
            last = i
        elif v != raw[last]:
            raise ValueError(f'unstable symbol at sample {i}')
    runs.append((last,len(raw),raw[last]))
    rises = [i for i,(_,_,v) in enumerate(runs) if i and v & 16]
    sync = next((i for i in rises if runs[i][2] & 4),None)
    if sync is None:
        raise ValueError('no rising frame marker')
    full = (len(runs)-sync+1)//1056
    if not full:
        raise ValueError('no complete frame')
    half = rate/200000
    for i,(begin,end,v) in enumerate(runs):
        width = end-begin
        if width > half+1 or (0 < i < len(runs)-1 and width < half-1):
            raise ValueError(f'clock width at {begin}')
        k = ((i-sync+1)//2)%528
        if (v & 15) != model[k]:
            raise ValueError(f'symbol mismatch at {begin}')
    span = runs[rises[-1]][0]-runs[rises[0]][0]
    nominal = (len(rises)-1)*2*half
    if abs(span-nominal) > 1+nominal*0.002:
        raise ValueError('clock rate')
    bits = [runs[i][2]&1 for i in rises if ((i-sync)//2)%528 >= 16]
    return dict(complete_frames=full, payload_rises=len(bits), errors=0,
                clock_hz=round(rate*(len(rises)-1)/span,3),
                capture_sha256=hashlib.sha256(raw).hexdigest())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture',type=Path)
    p.add_argument('commit',type=Path)
    p.add_argument('reveal',type=Path,help='eight LE seed bytes or original UF2 after capture freeze')
    p.add_argument('--sample-hz',type=int,required=True)
    args = p.parse_args()
    try:
        seed = args.reveal.read_bytes()
        if args.reveal.suffix.lower()=='.uf2':
            from pack_uf2 import unpack
            seed = unpack(seed)[32:40]
        print(json.dumps(verify(args.capture.read_bytes(),args.sample_hz,seed,args.commit.read_text().strip())))
    except (ValueError, OSError) as e:
        p.error(str(e))


if __name__ == '__main__':
    main()
