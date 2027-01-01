# SPDX-License-Identifier: MIT OR Apache-2.0
"""Offline ESP32 bench tools."""
import argparse
import io
import json
import sys
from pathlib import Path
import ebm_stream as stream
import whoami


def selftest():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'bridges/observatory_rx_adapter'))
    from ebm_rx_bridge import receive
    board = whoami.loads(json.dumps(whoami.demo()))
    whoami.registry([dict(board='a', port='p', pins=[], ma=120, rx_only=True, descriptor=board)], 500)
    data = stream.synthetic(1)
    frames, n, wire = stream.verify(io.BytesIO(data))
    seq, values = receive('adc', data[:28 + 2*n])
    if (frames, n, wire, seq, values) != (1, 1024, len(data), 0, tuple(range(1024))):
        raise ValueError('receive mismatch')
    print('EBM1 + WHOAMI + RX bridge: OK')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmd = parser.add_subparsers(dest='command', required=True)
    cmd.add_parser('verify').add_argument('capture', type=Path)
    source = cmd.add_parser('whoami').add_mutually_exclusive_group(required=True)
    source.add_argument('--demo', action='store_true')
    source.add_argument('--json', type=Path)
    cmd.add_parser('targets')
    cmd.add_parser('selftest')
    args = parser.parse_args()
    try:
        if args.command == 'verify':
            with args.capture.open('rb') as f:
                print('%d frames, %d components, %d bytes' % stream.verify(f))
        elif args.command == 'whoami':
            if args.demo:
                d = whoami.validate(whoami.demo())
            else:
                with args.json.open('rb') as f:
                    d = whoami.loads(f.read(2049))
            print(json.dumps(d, indent=2))
        elif args.command == 'targets':
            for chip, target in sorted(whoami.TARGETS.items()):
                print(chip, 'C99 libraries ran on the chip (no RF)' if target['silicon_verified'] else 'C99 libraries only cross-compiled')
        else:
            selftest()
    except (ValueError, OSError, EOFError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
