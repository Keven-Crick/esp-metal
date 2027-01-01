# SPDX-License-Identifier: MIT OR Apache-2.0
import json
import math
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'host'))
import sar_enob_analyze as sar


class Targets(unittest.TestCase):
    def test_matrix(self):
        chips = set('esp32 esp32s3 esp32c6 esp32c5 esp32c3 esp32h2 esp32p4'.split())
        files = list((ROOT/'targets').glob('*.json'))
        self.assertEqual({p.stem for p in files}, chips)
        for path in files:
            with path.open() as f:
                d = json.load(f)
            self.assertEqual(set(d), set('chip cpu board_example sram_kib flash_mib usb adc dma evidence repository silicon_verified'.split()))
            self.assertEqual(d['chip'], path.stem)
            self.assertIn(d['cpu'], ['LX6','LX7','RV32'])
            self.assertIn(d['usb'], ['UART','OTG-FS+JTAG','Serial-JTAG','OTG-HS+FS'])
            self.assertIsInstance(d['board_example'], str)
            self.assertTrue(d['board_example'].strip())
            self.assertIs(type(d['sram_kib']), int)
            self.assertGreater(d['sram_kib'], 0)
            self.assertIsNone(d['flash_mib'])
            for key in ('adc','dma'):
                self.assertIs(d[key], True)
        plan = subprocess.check_output(['bash','scripts/build_matrix.sh','--dry-run'], cwd=ROOT, text=True)
        self.assertEqual({line.split()[0] for line in plan.splitlines()}, chips)
        subprocess.run(['bash','scripts/bench_backup_flash.sh','--dry-run'], cwd=ROOT, check=True)

    def test_sar_enob_flat_peak_and_bounds(self):
        nyq = [2048 + 500 * (-1)**i for i in range(1024)]
        r_nyq = sar.spectrum(nyq, 2000)
        self.assertIsNone(r_nyq['metrics'])
        self.assertIn('Nyquist peak', r_nyq['reject'])
        for fs in (float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                sar.spectrum(nyq, fs)
        # Flat 3-bin plateau (a == b == c => denom == 0) must reject cleanly without ZeroDivisionError.
        n, k = 256, 16
        v = [2048.0 + 400.0 * (math.cos(math.tau*(k-1)*i/n) + 0.5139391824091413*math.cos(math.tau*k*i/n)
                               + 0.9999999999999996*math.cos(math.tau*(k+1)*i/n)) for i in range(n)]
        r_real = sar.spectrum(v, 20000)
        self.assertIn('metrics', r_real)
        orig_fft = sar.fft
        def nonconcave_fft(xw):
            e = n * sum(x*x for x in xw)
            out = [0j] * n
            out[0] = complex(math.sqrt(0.5 * e), 0.0)
            amp = math.sqrt(0.125 * e)
            out[1] = out[n - 1] = complex(amp, 0.0)
            out[2] = out[n - 2] = complex(amp, 0.0)
            return out
        sar.fft = nonconcave_fft
        try:
            r_flat = sar.spectrum(v, 256000)
        finally:
            sar.fft = orig_fft
        self.assertIsNone(r_flat['metrics'])
        self.assertEqual(r_flat['reject'], ['unresolved peak'])


if __name__ == '__main__':
    unittest.main()
