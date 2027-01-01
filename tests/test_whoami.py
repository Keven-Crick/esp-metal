# SPDX-License-Identifier: MIT OR Apache-2.0
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'host'))
import whoami as w

STUB_C = """
#include <stdio.h>
#include <stdlib.h>
#include "ebm.h"
void text(const char *s) { fputs(s, stdout); }
void number(u32 v) { printf("%u", v); }
void newline(void) { putchar('\\n'); }
void line(const char *k, u32 v) { (void)k; (void)v; }
u32 flash_bytes(void) { return 8388608u; }
u32 temperature(void) { return 90u; }
int irq_test(void) { return 1; }
int multicore_test(void) { return 1; }
void command(u8 c) { (void)c; }
void send_log(void) {}
u32 sof_cycles(void) { return 1u; }
int psram_test(void) { return 1; }
void capture(void) {}
void frames(const u8 *p, u32 n, u32 c) { (void)p; (void)n; (void)c; }
void halt(void) { exit(1); }
"""


class Discovery(unittest.TestCase):
    def test_wire(self):
        self.assertEqual(w.loads(subprocess.check_output([binary])), w.demo())
        for bad in ('{', '[]', '{"x":1,"x":2}', '{}{}'):
            with self.assertRaises(ValueError):
                w.loads(bad)
        for change in [dict(schema_version=True), dict(schema_version=2), dict(chip='other'),
                       dict(chip='esp32c6', max_dma_mhz=0), dict(rev='0.3'),
                       dict(flash_bytes=0), dict(psram_bytes=-1), dict(max_dma_mhz=41),
                       dict(rx_only_bridge_compatible=1), dict(firmware_id='a/b'), dict(extra=0),
                       dict(capabilities=dict(silicon_verified=[], experimental=['tx']), max_dma_mhz=0)]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                w.validate(dict(w.demo(), **change))

    def test_resources(self):
        a = dict(board='a', port='first', pins=['bus.1'], ma=200, rx_only=True, descriptor=w.demo())
        b = dict(a, board='b', port='second', pins=['bus.2'])
        self.assertEqual(set(w.registry([a, b], 400)), {'a', 'b'})
        tx = w.demo()
        tx['capabilities']['experimental'].append('tx')
        tx['rx_only_bridge_compatible'] = False
        w.validate(tx)
        for change in [dict(board='a'), dict(port='first'), dict(pins=['bus.1']), dict(ma=201),
                       dict(ma=-1), dict(pins=['x', 'x']), dict(descriptor=tx)]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                w.registry([a, dict(b, **change)], 400)

    def test_baremetal_instrument_who1(self):
        cc = os.environ.get('CC', 'cc')
        src = ROOT / 'baremetal/apps/instrument_main.c'
        inc = ROOT / 'baremetal/core'
        bench = ROOT / 'host/bench.py'
        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            stub = tdir / 'stub.c'
            stub.write_text(STUB_C)
            for macro, chip, usb in (('S3', 'esp32s3', 'Serial-JTAG'),
                                     ('C3', 'esp32c3', 'Serial-JTAG'),
                                     ('LX6', 'esp32', 'UART')):
                for hf, fw in ((0, 'ebm-ram'), (1, 'ebm-flash')):
                    with self.subTest(chip=chip, hf=hf):
                        exe = tdir / f'who_{chip}_{hf}'
                        subprocess.run([cc, '-std=c99', '-Wall', '-Wextra', '-Werror',
                                        f'-D{macro}', f'-DHF={hf}', f'-I{inc}',
                                        str(src), str(stub), '-o', str(exe)], check=True)
                        lines = [ln for ln in subprocess.check_output([str(exe)], text=True).splitlines()
                                 if ln.startswith('WHO1 ')]
                        self.assertEqual(len(lines), 1)
                        payload = lines[0][5:]
                        parsed = w.loads(payload)
                        self.assertEqual(parsed['chip'], chip)
                        self.assertEqual(parsed['usb_mode'], usb)
                        self.assertEqual(parsed['firmware_id'], fw)
                        jpath = tdir / f'{chip}_{hf}.json'
                        jpath.write_text(payload)
                        cli = subprocess.run([sys.executable, '-B', str(bench), 'whoami', '--json', str(jpath)],
                                             capture_output=True, text=True, check=True)
                        self.assertEqual(json.loads(cli.stdout), parsed)


if __name__ == '__main__':
    binary = sys.argv.pop(1) if len(sys.argv) > 1 else 'build/host/test_whoami'
    unittest.main()
