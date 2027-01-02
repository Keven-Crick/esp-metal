# SPDX-License-Identifier: MIT OR Apache-2.0
"""Which registers does a finished image write? For programs that use baremetal/radio on an ESP32-S3 or ESP32-C6.

  radio_tx_audit.py build/ebm_s3_starter_ram      the .asm and .elf beside each other, as the Makefile leaves them

A frame can only be sent by writing to the registers of a MAC. So a receiver must not write there, and this reads it off the image itself:

  1. It follows constants through the registers of the CPU to every store. None may end in a page of a MAC, except for the two registers of the
     ESP32-S3's capture unit, which lie in such a page.
  2. A store through a pointer can't be followed like that. But then the address has to come from somewhere. So no constant in the code and no word
     in the data may point into these pages either, again except for the capture unit.

It prints every register that is written, and by which functions. Exit code 0 if both hold, 1 if not.

What it can't see is an address that is computed from others at run time. Places that add something unknown to the address of a register are listed,
and next to the pages of the MACs they are a fault.
"""
import re
import struct
import sys
from pathlib import Path

from rom_calls import LINE, STOPS

PERIPHERALS = range(0x60000000, 0x60100000)
# The pages of the MACs, what may be written there, and what may only be read
RULES = {
    "s3": (range(0x60033000, 0x60036000), {0x60033D5C, 0x60033D90}, {0x60033D60}),
    "c6": (range(0x600A1000, 0x600A6000), set(), set()),
}
MOST = 64  # values that a register is followed with. More count as unknown
STORE = re.compile(r"(s32i|s16i|s8i|s32ri|s32c1i|s32e)(\.n)?$|s[bhw]$")
LOAD = re.compile(r"(l32i|l16ui|l16si|l8ui|l32ai|l32e)(\.n)?$|l[bhw]u?$")
NO_RESULT = re.compile(r"(b(?!ic)|j|loop|ret|memw|[ider]sync|nop|wsr|wur|waiti|call|ss|extw|rf|fence|wfi|mret|ecall|ebreak|csr[csw]i?$)")
CALL = re.compile(r"(call|jal)")
KEPT = {"xtensa": re.compile(r"a1$|a1[2-5]$"), "riscv": re.compile(r"s\d+$|sp$|gp$|tp$|zero$")}  # by a function that is called
ARITHMETIC = {
    "add": lambda a, b: a + b, "addi": lambda a, b: a + b, "addmi": lambda a, b: a + b, "sub": lambda a, b: a - b, "and": lambda a, b: a & b,
    "andi": lambda a, b: a & b, "or": lambda a, b: a | b, "ori": lambda a, b: a | b, "xor": lambda a, b: a ^ b, "xori": lambda a, b: a ^ b,
    "slli": lambda a, b: a << (b & 31), "srli": lambda a, b: a >> (b & 31), "addx2": lambda a, b: 2 * a + b, "addx4": lambda a, b: 4 * a + b,
    "addx8": lambda a, b: 8 * a + b,
}


class Image:
    """The instructions of an image, and which constants each register can hold in front of each of them."""

    def __init__(self, listing):
        self.ins = []  # function, address, operation without .n, operands
        for part in listing.split("\n\n"):
            name = re.match(r"\s*[0-9a-f]+ <(.+)>:", part)
            for pc, op, arg in LINE.findall(part) if name else ():
                if not op.startswith("."):
                    literal = re.search(r"\(([0-9a-f]+) <|\(([0-9a-f]+)\)", arg) if op == "l32r" else None
                    words = re.findall(r"-?0x[0-9a-f]+|-?\d+(?=\()|[^\s,()]+", re.sub(r"<.*?>|#.*", "", arg))
                    if literal:
                        words = [words[0], str(int(literal[1] or literal[2], 16))]
                    self.ins.append((name[1], int(pc, 16), re.sub(r"\.n$", "", op), words))
        if not self.ins:
            raise ValueError("no disassembly")
        self.xtensa = any(op in ("l32r", "s32i") for _, _, op, _ in self.ins)
        self.at = {pc: i for i, (_, pc, *_) in enumerate(self.ins)}
        self._connect()
        self._follow()

    def target(self, i):
        """Where a jump or call goes. RISC-V gets to far functions through auipc and jalr, or jr for the last call of a function."""
        _, _, op, words = self.ins[i]
        if op in ("jalr", "jr") and i and self.ins[i - 1][2] == "auipc":
            pc, high = self.ins[i - 1][1], int(self.ins[i - 1][3][1], 0)
            low = int(words[0], 0) if re.match(r"-?\d", words[0]) else 0  # objdump leaves out an offset of 0
            return self.at.get(pc + (high << 12) + low & 0xFFFFFFFF)
        found = [self.at[int(w, 16)] for w in words if re.fullmatch(r"[0-9a-f]{8}", w) and int(w, 16) in self.at]
        return found[0] if found else None

    def _connect(self):
        """What can run after each instruction, within its function."""
        ins = self.ins
        self.first = {i for i in range(len(ins)) if not i or ins[i][0] != ins[i - 1][0]}
        self.next = []
        for i, (function, _, op, _) in enumerate(ins):
            after = [i + 1] if not STOPS.match(op) and i + 1 < len(ins) and i + 1 not in self.first else []
            to = self.target(i) if (op[0] in "bj" or op.startswith("loop")) and not CALL.match(op) else None
            if to is not None:
                after.append(to)
            elif op in ("jx", "jr"):  # a jump table can lead to everything behind a jump
                after += [k for k in range(1, len(ins)) if ins[k][0] == function and STOPS.match(ins[k - 1][2])]
            self.next.append(after)

    def _follow(self):
        self.states = [{} if i in self.first else None for i in range(len(self.ins))]
        todo = sorted(self.first)
        while todo:
            i = todo.pop()
            new = self.after(i)
            for n in self.next[i]:
                old = self.states[n]
                both = new if old is None else {r: old[r] | new[r] for r in old.keys() & new.keys() if len(old[r] | new[r]) <= MOST}
                if both != old:  # a register that is not in there is unknown
                    self.states[n] = both
                    todo.append(n)

    def value(self, i, word):
        """What an operand can be in front of instruction i. None: unknown."""
        if re.fullmatch(r"-?(0x[0-9a-f]+|\d+)", word):
            return frozenset([int(word, 0) & 0xFFFFFFFF])
        return frozenset([0]) if word == "zero" else (self.states[i] or {}).get(word)

    def result(self, i):
        """What the first operand holds afterwards."""
        _, pc, op, words = self.ins[i]
        if op in ("lui", "auipc"):
            return frozenset([(int(words[1], 0) << 12) + pc * (op == "auipc") & 0xFFFFFFFF])
        if op in ("l32r", "li", "movi", "mv", "mov"):
            return self.value(i, words[1])
        if op in ARITHMETIC and len(words) == 3 or re.match(r"mov(eqz|nez|ltz|gez|f|t)$", op):
            a, b = (self.value(i, w) for w in (words[1:] if op in ARITHMETIC else words[:2]))
            if a is None or b is None:
                return None
            out = frozenset(ARITHMETIC[op](x, y) & 0xFFFFFFFF for x in a for y in b) if op in ARITHMETIC else a | b  # conditional: the old value can stay
            return out if len(out) <= MOST else None
        return None

    def after(self, i):
        _, _, op, words = self.ins[i]
        state = self.states[i]
        if CALL.match(op):
            return {r: v for r, v in state.items() if KEPT["xtensa" if self.xtensa else "riscv"].match(r)}
        if not words or NO_RESULT.match(op) or STORE.match(op):
            return state
        new, v = dict(state), self.result(i)
        new.pop(words[0], None)
        if v is not None:
            new[words[0]] = v
        return new

    def memory(self, i):
        """(register, offset) of a load or store."""
        words = self.ins[i][3]
        return (words[1], int(words[2], 0)) if self.xtensa else (words[2], int(words[1], 0))

    def reads(self, start, register):
        """Does the code from here on use what this register holds now, or is it only left over?"""
        todo, seen = [start], set()
        while todo:
            i = todo.pop()
            if i in seen:
                continue
            seen.add(i)
            _, _, op, words = self.ins[i]
            result = bool(words) and not (NO_RESULT.match(op) or STORE.match(op) or CALL.match(op))
            if register in words[result:]:
                return True
            if CALL.match(op):
                if self.target(i) is None or self.target(i) not in seen and self.reads(self.target(i), register):
                    return True
                continue  # afterwards it holds something else
            if not result or words[0] != register:
                todo += self.next[i]
        return False


def data_words(elf):
    """(address, word) for everything that is loaded."""
    offset, size, count = struct.unpack_from("<I", elf, 28)[0], *struct.unpack_from("<HH", elf, 42)
    for k in range(count):
        kind, start, address, _, length = struct.unpack_from("<5I", elf, offset + k * size)
        for n in range(0, length & ~3 if kind == 1 else 0, 4):
            yield address + n, struct.unpack_from("<I", elf, start + n)[0]


def audit(chip, listing, elf=b""):
    """Returns the lines of the report and the list of faults."""
    pages, may_write, may_read = RULES[chip]
    image = Image(listing)
    known = may_write | may_read
    written, faults, pointers, unknown = {}, set(), {}, set()
    count = 0

    def inside(values, allowed):
        return [v for v in values or () if v in pages and v not in allowed]

    for i, (function, pc, op, words) in enumerate(image.ins):
        here = f"{function} at {pc:08x}"
        if image.states[i] is None:
            continue
        if STORE.match(op) or LOAD.match(op):
            base, offset = image.memory(i)
            addresses = image.value(i, base)
            addresses = addresses and [a + offset & 0xFFFFFFFF for a in addresses]
            if STORE.match(op):
                faults |= {f"{here} writes {a:08x}" for a in inside(addresses, may_write)}
                faults |= {f"{here} keeps the address {a:08x} in memory" for a in inside(image.value(i, words[0]), known)}
                if base != ("a1" if image.xtensa else "sp"):
                    count += 1
                    if addresses is None:
                        pointers[function] = pointers.get(function, 0) + 1
                for a in addresses or ():
                    if a in PERIPHERALS:
                        written.setdefault(a, {}).setdefault(function, set()).add(pc)
            else:
                faults |= {f"{here} reads {a:08x}" for a in inside(addresses, known)}
            continue
        to = image.target(i) if op[0] in "cj" else None
        if CALL.match(op) or to in image.first and image.ins[to][0] != function:  # also a jump, if it is the last call of a function
            for register, values in image.states[i].items():
                for a in inside(values, known):
                    if not KEPT["xtensa" if image.xtensa else "riscv"].match(register) and (to is None or image.reads(to, register)):
                        faults.add(f"{here} passes on the address {a:08x}")
            continue
        if not words or NO_RESULT.match(op):
            continue
        # lui alone is only the upper half of an address, and mv a copy of it. What becomes of them shows above and below.
        if op not in ("lui", "mv"):
            faults |= {f"{here} makes the address {a:08x}" for a in inside(image.result(i), known)}
        if op.startswith("add") and len(words) == 3:
            a, b = image.value(i, words[1]), image.value(i, words[2])
            for v in (a or b or ()) if (a is None) != (b is None) else ():
                if v in PERIPHERALS:
                    unknown.add((function, v))
                if v in range(pages.start - 0x1000, pages.stop):
                    faults.add(f"{here} adds something unknown to {v:08x}")
    # Code of the ESP32-C6 is no data: its constants are in the instructions, and two of them side by side can look like any address.
    code = range(image.ins[0][1], image.ins[-1][1] + 4) if not image.xtensa else ()
    for where, v in data_words(elf) if elf else ():
        if where not in code and v in pages and v not in known:
            faults.add(f"the word at {where:08x} is the address {v:08x}")

    lines = [f"{a:08x}  {', '.join(f'{f} ({len(at)})' for f, at in sorted(who.items()))}" for a, who in sorted(written.items())]
    lines.append(f"{count} stores outside the stack, of them {sum(pointers.values())} through pointers, in: {', '.join(sorted(pointers))}")
    lines.append("something unknown added to the address of a register in: " + (", ".join(f"{f} {v:08x}" for f, v in sorted(unknown)) or "no function"))
    return lines, sorted(faults)


def main():
    prefix = Path(sys.argv[1]) if len(sys.argv) == 2 else sys.exit(__doc__)
    chip = re.match(r"ebm_([a-z0-9]+)_", prefix.name)
    if not chip or chip[1] not in RULES:
        sys.exit(f"{prefix.name}: only for {' and '.join(RULES)}")
    lines, faults = audit(chip[1], Path(f"{prefix}.asm").read_text(), Path(f"{prefix}.elf").read_bytes())
    print("\n".join(lines))
    print("\n".join(f"FAULT {fault}" for fault in faults), end="\n" if faults else "")
    unit = ", except for the two of the capture unit" if RULES[chip[1]][1] else ""
    print(f"{prefix.name}: " + (f"{len(faults)} faults" if faults else f"no register in a page of a MAC is written{unit}"))
    return 1 if faults else 0


if __name__ == "__main__":
    sys.exit(main())
