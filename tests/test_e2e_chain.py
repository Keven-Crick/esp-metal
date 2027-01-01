# SPDX-License-Identifier: MIT OR Apache-2.0
import io, struct, subprocess, sys, zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host import ebm_stream as stream
from bridges.observatory_rx_adapter import ebm_rx_bridge as bridge


def reject(blob, reason):
    try:
        stream.verify(io.BytesIO(blob))
    except ValueError as error:
        assert str(error).startswith(reason), error
    else:
        raise AssertionError(reason)


def main(program):
    clean, drop = (subprocess.check_output([program, mode]) for mode in ('clean', 'drop'))
    samples = []
    assert stream.verify(io.BytesIO(clean), lambda i, x: samples.extend(x)) == (18, 32760, len(clean))
    assert samples == [(i+3*j)%16-8 for i in range(18) for j in range(1820)]
    assert stream.CLOSE.unpack(drop[-25:]) == (32760, 17, 1, 0)
    assert stream.crc32c(drop[-53:-29]+drop[-25:]) == struct.unpack('<I', drop[-29:-25])[0]
    reject(drop, 'sequence expected 1 got 2')
    end = 28 + stream.HEADER.unpack_from(clean)[-2]
    reject(stream.frame(1, 1820, clean[28:end], 1, 4)+clean[end:], 'sequence')
    reject(clean[:28]+bytes([clean[28]^1])+clean[29:], 'crc')
    for totals, reason in [((32760,18,0,0), 'unfinished'), ((32759,18,0,1), 'conservation')]:
        reject(clean[:-53]+stream.frame(18, 0, stream.CLOSE.pack(*totals), flags=1), reason)

    # Only after successful close: lossless repack of this 4-bit I,-Q fixture.
    assert min(samples) >= -8 and max(samples) <= 7
    packed = bytes((i & 15) | ((q & 15)<<4) for i,q in zip(samples[::2], samples[1::2]))
    snapshot = stream.frame(0, len(samples), packed, 2, 4)
    record = bridge.record(snapshot, pll_mhz=1830, gain=4, unix_s=1.0, cycles160=0,
                           us=0, duration160=163800, slot=0, shift=0, dci=0, dcq=0)
    assert record[:1] == b'F' and record[13:17] == b'FSB1' and record[65:-4] == packed
    assert stream.unpack(record[65:-4], 32760, 2, 4) == tuple(samples)
    assert zlib.crc32(record[13:-4]) == struct.unpack('<I', record[-4:])[0]
    for op in ('tx', 'tx_tone', 'tx_buffer', 'tx_frame', 'ebm_tx_tone', 'TX', 'write', 'usb_iq\0tx'):
        try:
            bridge.receive(op, snapshot)
        except PermissionError:
            continue
        raise AssertionError(op)
    print('PASS 32760 exact components, 18 frames,', len(clean), 'bytes; drop/gap/CRC/close/count rejected; FSB1 exact; TX denied')


if __name__ == '__main__':
    main(sys.argv[1])
