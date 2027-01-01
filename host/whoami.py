# SPDX-License-Identifier: MIT OR Apache-2.0
"""WHOAMI v1. Transport supplies canonical local resource names, not device IDs."""
import json
import re
from pathlib import Path

TARGETS = {p.stem: json.loads(p.read_bytes()) for p in
           (Path(__file__).resolve().parents[1] / 'targets').glob('*.json')}
LIMITS = {('esp32', '3.1'): 20, ('esp32s3', '0.2'): 40}
FIELDS = set('schema_version chip rev flash_bytes psram_bytes capabilities '
             'rx_only_bridge_compatible max_dma_mhz usb_mode firmware_id sdk_version'.split())


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def unique(pairs):
    obj = dict(pairs)
    require(len(obj) == len(pairs), 'duplicate key')
    return obj


def loads(text):
    require(type(text) in (str, bytes) and len(text) <= 2048, 'descriptor size')
    try:
        return validate(json.loads(text, object_pairs_hook=unique))
    except RecursionError as exc:
        raise ValueError('nesting') from exc


def validate(d):
    require(type(d) is dict and d.keys() == FIELDS, 'fields')
    for key in ('schema_version', 'flash_bytes', 'psram_bytes', 'max_dma_mhz'):
        require(type(d[key]) is int and 0 <= d[key] < 2**32, key)
    require(d['schema_version'] == 1 and d['flash_bytes'], 'version or flash')
    for key in ('rev', 'firmware_id', 'sdk_version'):
        s = d[key]
        require(type(s) is str and len(s) <= (15 if key == 'rev' else 31)
                and re.fullmatch(r'[A-Za-z0-9._+-]+', s), key)
    chip = d['chip']
    require(type(chip) is str and chip in TARGETS, 'target')
    # The S3 also has an OTG port. Firmware names the one it uses.
    require(d['usb_mode'] in (TARGETS[chip]['usb'], 'Serial-JTAG' if chip == 'esp32s3' else None), 'USB mode')
    caps = d['capabilities']
    require(type(caps) is dict and caps.keys() == {'silicon_verified', 'experimental'}, 'groups')
    for items in caps.values():
        require(type(items) is list and all(x in ('dma_loopback', 'rx', 'tx') for x in items)
                and len(set(items)) == len(items), 'capabilities')
    verified, exp = caps['silicon_verified'], caps['experimental']
    limit = LIMITS.get((chip, d['rev']), 0)
    require(not verified or (limit and verified == ['dma_loopback'] and 'dma_loopback' not in exp), 'evidence')
    require(d['max_dma_mhz'] <= (limit if verified else 0), 'DMA clock')
    rx = d['rx_only_bridge_compatible']
    require(type(rx) is bool and (not rx or ('rx' in exp and 'tx' not in exp)), 'RX compatibility')
    return d


def registry(slots, budget_ma):
    """Validate a complete snapshot against one shared supply and wiring plan."""
    require(type(budget_ma) is int and budget_ma > 0, 'budget')
    boards, ports, pins = {}, set(), set()
    for slot in slots:
        require(type(slot) is dict and slot.keys() == set('board port pins ma rx_only descriptor'.split()), 'slot')
        board, port, lines = slot['board'], slot['port'], slot['pins']
        require(type(lines) is list and all(type(x) is str and x and x == x.strip()
                for x in [board, port, *lines]), 'resource names')
        require(board not in boards and port not in ports, 'duplicate board or port')
        require(len(set(lines)) == len(lines) and pins.isdisjoint(lines), 'pin conflict')
        require(type(slot['ma']) is int and 0 < slot['ma'] <= budget_ma, 'power conflict')
        d = validate(slot['descriptor'])
        require(type(slot['rx_only']) is bool and (not slot['rx_only'] or d['rx_only_bridge_compatible']), 'RX-only slot')
        budget_ma -= slot['ma']
        ports.add(port)
        pins.update(lines)
        boards[board] = slot
    return boards


def demo():
    return dict(schema_version=1, chip='esp32s3', rev='0.2', flash_bytes=16777216,
                psram_bytes=0, capabilities=dict(silicon_verified=['dma_loopback'], experimental=['rx']),
                rx_only_bridge_compatible=True, max_dma_mhz=40, usb_mode='Serial-JTAG',
                firmware_id='demo', sdk_version='1.0')
