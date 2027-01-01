#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""tools/gen_esptool_vectors.py for the ESP32-C5: record what esptool would put on the wire.

Besides the two bring-up images this covers what esptool sends when it has connected over USB
Serial/JTAG (chip id, watchdogs, MAC address) and the address windows it knows for this chip.
Run it again after a change to the images. Gives the same file with esptool 4.12 and 5.7.

    node tests/images.mjs
    python3 tests/gen_esptool_vectors_c5.py [--check]
"""
import hashlib
import json
import struct
import sys
from pathlib import Path

import esptool
from esptool.targets import ESP32C5ROM

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "tests/esptool_vectors_c5.json"
sys.path.insert(0, str(ROOT / "tools"))
from gen_esptool_vectors import BLOCK, load_ram, loader, write_flash  # noqa: E402


def connect(esp):
    plain = esp.read
    info = struct.pack("<I8B2I", 0, *[0] * 8, ESP32C5ROM.IMAGE_CHIP_ID, 2)  # as the ROM of revision 1.0 answers
    esp.read = lambda: struct.pack("<BBHI", 1, 0x14, 24, 0) + info + bytes(4) if esp._port.packets[-1][2] == 0x14 else plain()
    esp.cache = {"security_info": None}
    esp.uses_usb_jtag_serial = lambda: True
    assert esp.get_chip_id() == ESP32C5ROM.IMAGE_CHIP_ID
    esp.disable_watchdogs()
    esp.read_mac()


def main():
    esp = loader(ESP32C5ROM)
    connect(esp)
    window = {name: [hex(lo), hex(hi)] for lo, hi, name in ESP32C5ROM.MEMORY_MAP}
    assert window["IRAM"] == window["DRAM"]
    assert (ESP32C5ROM.IROM_MAP_START, ESP32C5ROM.IROM_MAP_END) == (ESP32C5ROM.DROM_MAP_START, ESP32C5ROM.DROM_MAP_END)
    result = {
        "block": BLOCK,
        "connect": b"".join(esp._port.packets).hex(),
        "ram": window["IRAM"],
        "mapped": [hex(ESP32C5ROM.IROM_MAP_START), hex(ESP32C5ROM.IROM_MAP_END)],
        "images": {},
    }
    for mode, send in (("ram", load_ram), ("flash", write_flash)):
        path = ROOT / f"build/web/ebm_c5_bringup_{mode}.bin"
        esp = loader(ESP32C5ROM)
        send(esp, path)
        wire = b"".join(esp._port.packets)
        result["images"][path.name] = {
            "image_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "packets": len(esp._port.packets),
            "wire_bytes": len(wire),
            "wire_sha256": hashlib.sha256(wire).hexdigest(),
        }
    text = json.dumps(result, indent=2) + "\n"
    if "--check" in sys.argv[1:]:
        if OUT.read_text() != text:
            raise SystemExit("tests/esptool_vectors_c5.json is stale")
        print(f"esptool {esptool.__version__} puts the same bytes on the wire")
    else:
        OUT.write_text(text)
        print(text, end="")


if __name__ == "__main__":
    main()
