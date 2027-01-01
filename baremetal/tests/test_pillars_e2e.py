# SPDX-License-Identifier: MIT OR Apache-2.0
"""End-to-end host verification for baremetal pillars:
1. Deterministic RGB565 frame SHA-256 verification (matches across 2 fresh runs).
2. Emitted EBM1 v1 stream verified directly by host/ebm_stream.py (0 errors, 256 samples).
3. Canonical WHO1 emitters for all 4 new bare-metal apps verified by host/whoami.py and
   host/bench.py whoami --json (exit 0).
"""
import hashlib
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

BM = Path(__file__).resolve().parents[1]
ROOT = BM.parent
sys.path.insert(0, str(ROOT / "host"))
import ebm_stream
import whoami as w

WHO1_HARNESS_C = r"""
#include <stdio.h>
#include <stdlib.h>
#include "ebm_telemetry.h"
void text(const char *s) { fputs(s, stdout); }
void number(u32 v) { printf("%u", v); }
void newline(void) { putchar('\n'); }
u32 flash_bytes(void) { return 8388608u; }
int main(void) {
    ebm_emit_who1(FW_ID, PSRAM_SZ, RX_EXP);
    return 0;
}
"""


class PillarsE2E(unittest.TestCase):
    def test_frame_sha256_and_ebm1_stream(self):
        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            f1 = tdir / "frame1.rgb565"
            f2 = tdir / "frame2.rgb565"
            e1 = tdir / "stream.ebm1"
            subprocess.run([binary, "--dump-frame", str(f1), "--dump-ebm1", str(e1)], check=True)
            subprocess.run([binary, "--dump-frame", str(f2)], check=True)
            b1 = f1.read_bytes()
            b2 = f2.read_bytes()
            self.assertEqual(len(b1), 128 * 96 * 2)
            self.assertEqual(b1, b2)
            frame_sha = hashlib.sha256(b1).hexdigest()
            self.assertEqual(
                frame_sha,
                "3877ec0d29e485987c6efd1d167ed0b7f69b271781dd922aed1676e2736984cf",
            )
            print(f"E2E_FRAME_SHA256={frame_sha}")

            # Verify emitted EBM1 stream directly via canonical host/ebm_stream.py.
            raw_ebm1 = e1.read_bytes()
            frames_seen = []
            def on_frame(seq, values):
                frames_seen.append((seq, len(values)))
            n_frames, n_samples, n_wire = ebm_stream.verify(
                io.BytesIO(raw_ebm1), on_frame=on_frame
            )
            self.assertEqual(len(frames_seen), 2)
            self.assertEqual(frames_seen[0], (0, 128))
            self.assertEqual(frames_seen[1], (1, 128))
            self.assertEqual((n_frames, n_samples, n_wire), (2, 256, len(raw_ebm1)))

            # Fail-closed negative control: 1-bit flip inside payload must be rejected by CRC-32C.
            corrupt = bytearray(raw_ebm1)
            corrupt[40] ^= 0x01
            with self.assertRaises(ValueError):
                ebm_stream.verify(io.BytesIO(bytes(corrupt)))

    def test_all_new_apps_who1_cli(self):
        cc = os.environ.get("HOST_CC", os.environ.get("CC", "gcc"))
        bench = ROOT / "host/bench.py"
        cases = [
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-gfx-amoled18-flash",      8388608, 0),
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-gfx-amoled18-ram",        8388608, 0),
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-gfx-bench-flash",         8388608, 1),
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-gfx-bench-ram",           8388608, 1),
            ("C3",  "esp32c3", "Serial-JTAG", "ebm-audio-i2c-flash",         0,       1),
            ("C3",  "esp32c3", "Serial-JTAG", "ebm-audio-i2c-ram",           0,       1),
            ("LX6", "esp32",   "UART",        "ebm-dac-audio-flash",         0,       1),
            ("LX6", "esp32",   "UART",        "ebm-dac-audio-ram",           0,       1),
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-s3-dsp-rmt-flash",        8388608, 0),
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-s3-dsp-rmt-ram",          8388608, 0),
            ("C3",  "esp32c3", "Serial-JTAG", "ebm-c3-rmt-flash",            0,       0),
            ("C3",  "esp32c3", "Serial-JTAG", "ebm-c3-rmt-ram",              0,       0),
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-s3-sec-bus-flash",        8388608, 0),
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-s3-sec-bus-ram",          8388608, 0),
            ("C3",  "esp32c3", "Serial-JTAG", "ebm-c3-sec-bus-flash",        0,       0),
            ("C3",  "esp32c3", "Serial-JTAG", "ebm-c3-sec-bus-ram",          0,       0),
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-s3-toolkit-stress-flash", 8388608, 0),
            ("S3",  "esp32s3", "Serial-JTAG", "ebm-s3-toolkit-stress-ram",   8388608, 0),
            ("C3",  "esp32c3", "Serial-JTAG", "ebm-c3-toolkit-stress-flash", 0,       0),
            ("C3",  "esp32c3", "Serial-JTAG", "ebm-c3-toolkit-stress-ram",   0,       0),
            ("C5",  "esp32c5", "Serial-JTAG", "ebm-c5-bringup-flash",        8388608, 0),
            ("C5",  "esp32c5", "Serial-JTAG", "ebm-c5-bringup-ram",          8388608, 0),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            harness = tdir / "harness.c"
            harness.write_text(WHO1_HARNESS_C)

            def build(case):
                macro, chip, usb, fw_id, psram, rx_exp = case
                subprocess.run([
                    cc, "-std=c99", "-Wall", "-Wextra", "-Werror",
                    "-DEBM_HOST", f"-D{macro}", f'-DFW_ID="{fw_id}"',
                    f"-DPSRAM_SZ={psram}u", f"-DRX_EXP={rx_exp}",
                    f"-I{BM / 'drivers'}",
                    str(BM / "drivers/ebm_telemetry.c"), str(harness),
                    "-o", str(tdir / f"who_{fw_id}")
                ], check=True)

            with ThreadPoolExecutor(os.cpu_count()) as pool:
                list(pool.map(build, cases))
            for macro, chip, usb, fw_id, psram, rx_exp in cases:
                with self.subTest(fw_id=fw_id):
                    out = subprocess.check_output([str(tdir / f"who_{fw_id}")], text=True).strip()
                    self.assertTrue(out.startswith("WHO1 "))
                    payload = out[5:]
                    parsed = w.loads(payload)
                    self.assertEqual(parsed["chip"], chip)
                    self.assertEqual(parsed["usb_mode"], usb)
                    self.assertEqual(parsed["firmware_id"], fw_id)
                    self.assertEqual(parsed["sdk_version"], "none")
                    jpath = tdir / f"{fw_id}.json"
                    jpath.write_text(payload)
                    cli = subprocess.run(
                        [sys.executable, "-B", str(bench), "whoami", "--json", str(jpath)],
                        capture_output=True, text=True, check=True
                    )
                    self.assertEqual(json.loads(cli.stdout), parsed)


if __name__ == "__main__":
    binary = sys.argv.pop(1) if len(sys.argv) > 1 else str(BM / "build/host_pillars_asan")
    unittest.main()
