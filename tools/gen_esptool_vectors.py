#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Record the bytes that Espressif's esptool would put on the wire for each real image.

esptool talks to an in-memory object here. No serial device is opened. Only the resulting
hashes and lengths are stored; no esptool code is copied. Needs a Python with esptool 5.

    node tests/images.mjs
    python3 tools/gen_esptool_vectors.py [--check]
"""
import hashlib
import json
import struct
import sys
from pathlib import Path

import esptool
from esptool.bin_image import LoadFirmwareImage
from esptool.targets import ESP32C3ROM, ESP32ROM, ESP32S3ROM

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "tests/esptool_vectors.json"
TARGETS = {"s3": ESP32S3ROM, "c3": ESP32C3ROM, "esp32": ESP32ROM}
BLOCK = 0x400


class FakePort:
    """Accept every write and remember it."""

    timeout = 3

    def __init__(self):
        self.packets = []

    def write(self, data):
        self.packets.append(bytes(data))


def loader(rom):
    esp = rom.__new__(rom)
    esp._port = FakePort()
    esp._trace_enabled = False
    esp.read = lambda: struct.pack("<BBHI4B", 1, esp._port.packets[-1][2], 4, 0, 0, 0, 0, 0)
    return esp


def load_ram(esp, path):
    image = LoadFirmwareImage(esp.CHIP_NAME.lower().replace("-", ""), str(path))
    for seg in image.segments:
        blocks = [seg.data[i:i + BLOCK] for i in range(0, len(seg.data), BLOCK)]
        esp.mem_begin(len(seg.data), len(blocks), BLOCK, seg.addr)
        for seq, block in enumerate(blocks):
            esp.mem_block(block, seq)
    esp.mem_finish(image.entrypoint)


def write_flash(esp, path):
    """The write itself. esptool also reads the flash size before it and an MD5 after it."""
    data = path.read_bytes()
    esp.flash_spi_attach(0)
    assert esp.FLASH_WRITE_SIZE == BLOCK
    count = esp.flash_begin(len(data), esp.BOOTLOADER_FLASH_OFFSET, logging=False)
    for seq in range(count):
        esp.flash_block(data[seq * BLOCK:(seq + 1) * BLOCK].ljust(BLOCK, b"\xff"), seq)


def main():
    vectors = {}
    for chip, rom in TARGETS.items():
        for mode, send in (("ram", load_ram), ("flash", write_flash)):
            path = ROOT / f"build/web/ebm_{chip}_mcp_rpc_{mode}.bin"
            esp = loader(rom)
            send(esp, path)
            wire = b"".join(esp._port.packets)
            vectors[path.name] = {
                "image_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "packets": len(esp._port.packets),
                "wire_bytes": len(wire),
                "wire_sha256": hashlib.sha256(wire).hexdigest(),
                "first_packet": esp._port.packets[0].hex(),
                "last_packet": esp._port.packets[-1].hex(),
            }
    if "--check" in sys.argv[1:]:
        if json.loads(OUT.read_text())["images"] != vectors:
            raise SystemExit("tests/esptool_vectors.json is stale")
        print(f"esptool {esptool.__version__} puts the same bytes on the wire")
    else:
        OUT.write_text(json.dumps({"esptool": esptool.__version__, "block": BLOCK, "images": vectors}, indent=2) + "\n")
        print(OUT.read_text(), end="")


if __name__ == "__main__":
    main()
