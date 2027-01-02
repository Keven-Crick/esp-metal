# SPDX-License-Identifier: MIT OR Apache-2.0
"""Does tools/radio_tx_audit.py find a write to a register of a MAC, in whatever way the code gets there? The listings are made up. They never become a
program, because on a board some of these writes would send something."""
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from radio_tx_audit import audit  # noqa: E402


def listing(*functions):
    """(name, operations) with 4 bytes each, as objdump prints them."""
    out, pc = [], 0x40800000
    for name, operations in functions:
        out.append(f"{pc:08x} <{name}>:")
        for operation in operations:
            out.append(f"{pc:08x}:\t00000013          \t" + operation.replace(" ", "\t", 1))
            pc += 4
        out.append("")
    return "\n".join(out)


def faults(chip, *functions, elf=b""):
    return audit(chip, listing(*functions), elf)[1]


# ESP32-C6. The upper half of an address just below the pages looks like one inside. That is how the front end is reached, and it is right.
FINE = ("front", ["lui a5,0x600a1", "lw a4,-1776(a5) # 600a0910 <x>", "sw a4,-1776(a5) # 600a0910 <x>", "li a0,2", "jal ra,40800020 <wait>", "ret", "nop", "nop"])
WAIT = ("wait", ["li a5,0", "addi a0,a0,-1", "bnez a0,40800024 <wait+0x4>", "ret"])
assert faults("c6", FINE, WAIT) == []

bad = {
    "a store": [("f", ["lui a5,0x600a5", "sw a4,-660(a5)", "ret"])],
    "a store of one byte": [("f", ["lui a5,0x600a5", "sb zero,-657(a5)", "ret"])],
    "an address in two steps": [("f", ["lui a5,0x600a5", "addi a5,a5,-772", "slli a4,a4,0x4", "add a5,a5,a4", "sw a3,0(a5)", "ret"])],
    "an index behind the front end": [("f", ["lui a5,0x600a0", "add a5,a5,a0", "sw a3,0(a5)", "ret"])],
    "only on one of two ways": [("f", ["lui a5,0x600a0", "beqz a0,4080000c <f+0xc>", "lui a5,0x600a5", "sw a3,0(a5)", "ret"])],
    "an address for a function that is called last": [("f", ["lui a0,0x600a1", "j 40800008 <g>"]), ("g", ["sw zero,4(a0)", "ret"])],
    "the same far away": [("f", ["lui a0,0x600a1", "auipc t1,0x0", "jr 8(t1)"]), ("g", ["sw zero,4(a0)", "ret"])],
    "exactly 4 KiB away": [("f", ["lui a0,0x600a1", "auipc ra,0x1", "jalr ra", "ret"]), ("between", ["nop"] * 1020 + ["ret"]), ("g", ["sw zero,4(a0)", "ret"])],
    "with a call, and a copy": [("f", ["lui a5,0x600a1", "mv a0,a5", "jal ra,40800010 <g>", "ret"]), ("g", ["li a1,0", "sw zero,4(a0)", "ret"])],
    "with a call": [("f", ["lui a0,0x600a1", "jal ra,4080000c <g>", "ret"]), ("g", ["li a1,0", "sw zero,4(a0)", "ret"])],
    "an address in memory": [("f", ["lui a5,0x600a1", "sw a5,8(sp)", "ret"])],
}
for name, functions in bad.items():
    assert faults("c6", *functions), name

# ESP32-S3. Its capture unit lies in a page of the Wi-Fi MAC. These two registers may be written there, and nothing else.
assert faults("s3", ("f", ["l32r a9, 40800000 <f> (60033d5c <x>)", "s32i.n a10, a9, 0", "s32i.n a10, a9, 52", "l32i.n a2, a9, 4", "ret.n"])) == []
assert faults("s3", ("f", ["l32r a9, 40800000 <f> (60033d5c <x>)", "s32i.n a10, a9, 4", "ret.n"]))  # only to be read
assert faults("s3", ("f", ["l32r a9, 40800000 <f> (60033cd0 <x>)", "s32i.n a10, a9, 0", "ret.n"]))
assert faults("s3", ("f", ["l32r a9, 40800000 <f> (60033d5c <x>)", "movi.n a8, -12", "add.n a9, a9, a8", "s32i.n a10, a9, 0", "ret.n"]))
assert faults("s3", ("f", ["l32r a9, 40800000 <f> (60033d5c <x>)", "addx4 a9, a2, a9", "s32i.n a10, a9, 0", "ret.n"]))

# A table of addresses in the data, for a store through a pointer
CODE = ("f", ["lw a5,0(a0)", "sw zero,0(a5)", "ret"])
for word, wrong in ((0x600A4CFC, True), (0x600A0910, False)):
    data = struct.pack("<2I", 1, word)
    elf = struct.pack("<28xI10xHH4x", 52, 32, 1) + bytes(4)
    elf = elf[:52] + struct.pack("<8I", 1, 84, 0x40810000, 0x40810000, len(data), len(data), 6, 16) + data
    assert bool(faults("c6", CODE, elf=elf)) == wrong

print("radio_tx_audit: all checks passed")
