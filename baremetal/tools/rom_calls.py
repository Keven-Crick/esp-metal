# SPDX-License-Identifier: MIT OR Apache-2.0
"""Find the ways an image can call mask ROM, from its objdump listing."""
import re

# Instruction ROM of every supported chip, plus a page on each side:
# RISC-V code loads the address of a page and then adds or subtracts up to 2 KB.
ROM = (range(0x3ffff000, 0x40071000),)
# ESP32-P4 maps Flash XIP at 0x40000000 and places HP mask ROM at 0x4fc00000..0x4fc20000
# (and LP mask ROM at 0x50100000..0x50104000), with HP L2MEM code in 0x4ff00000..0x4ffc0000.
P4_ROM = (range(0x4fbff000, 0x4fc21000), range(0x500ff000, 0x50105000))
LINE = re.compile(r'^ *([0-9a-f]+):\t[0-9a-f ]+\t(?:c\.)?(\S+)\t?(.*)$', re.M)
REGISTER = re.compile(r'\b(?:[ast]\d\d?|ra|[fgst]p|zero)\b')
CALLS = ('callx', 'jx', 'jalr', 'jr')  # through a register
STOPS = re.compile(r'(j|jx|jr|tail|m?ret|retw|rf(e|i|de|wo|wu|me))(\.n)?$')  # the next instruction does not follow


def rom_calls(listing, code):
    """List the branches that leave the image and the calls through a register that can hold a ROM address.

    Registers are followed along every branch, through jump tables and into called functions.
    Loading a constant from that range is not a call: 1 << 30 is one. Not followed: a pointer read
    from memory or returned by a function."""
    ins = []
    for part in listing.split('\n\n'):
        function = part.strip().split('\n')[0]
        for pc, op, arg in LINE.findall(part):
            ins.append((function, int(pc, 16), op, arg, REGISTER.findall(re.sub(r'<.*?>|#.*', '', arg))))
    if not ins:
        raise ValueError('no disassembly')

    # What can run after each instruction.
    at = {pc: i for i, (_, pc, *_) in enumerate(ins)}
    follow = [[] if STOPS.match(op) else [i + 1] for i, (_, _, op, *_) in enumerate(ins)]
    blocks = [i for i in range(1, len(ins)) if not follow[i - 1]]  # only reached by a jump
    found = set()
    for i, (function, _, op, arg, used) in enumerate(ins):
        target = None
        if op[0] in 'bcj' or op.startswith(('loop', 'tail')):
            target = number(r'\b([0-9a-f]{8})\b', arg)  # objdump adds up a RISC-V far call after the '#'
            if target and not any(lo <= target < hi for lo, hi in code):
                found.add(i)
        if op.startswith(CALLS) and ins[i - 1][2] == 'l32r' and ins[i - 1][4] == used:
            target = number(r'\(([0-9a-f]+)', ins[i - 1][3])  # Xtensa far call
        elif op in ('jx', 'jr') and not target:  # a jump table can lead to any block of the function
            follow[i] += [n for n in blocks if ins[n][0] == function]
        if target in at:
            follow[i].append(at[target])
            if op.startswith('loop'):  # the last instruction of the loop leads back to the first
                follow[at[target] - 1].append(i + 1)

    rom_ranges = P4_ROM if any(0x4ff00000 <= lo < 0x4ffc0000 for lo, _ in code) else ROM
    held = [set() for _ in ins]  # registers that can hold a ROM address when each instruction starts
    todo = set(range(len(ins)))
    while todo:
        i = todo.pop()
        regs = after(held[i], rom_ranges, *ins[i][1:])
        for n in follow[i]:
            if n < len(ins) and not regs <= held[n]:
                held[n] = held[n] | regs
                todo.add(n)
    found |= {i for i, (_, _, op, _, used) in enumerate(ins) if op.startswith(CALLS) and held[i] & set(used)}
    return [f'{ins[i][0]} {ins[i][1]:x} {ins[i][2]} {ins[i][3]}' for i in sorted(found)]


def after(regs, rom_ranges, pc, op, arg, used):
    """Registers that can hold a ROM address once this instruction is done."""
    if op in ('l32r', 'lui', 'auipc'):
        value = number(r'\(([0-9a-f]+)', arg) if op == 'l32r' else number(r'0x([0-9a-f]+)', arg) << 12
        addr = value + pc * (op == 'auipc') & 0xffffffff
        rom = any(addr in span for span in rom_ranges)
    elif re.match('mov(eqz|nez|ltz|gez|f|t)$', op):  # conditional: the old value can stay
        rom = regs & set(used[:2])
    elif re.match('l(?!oop)|mov|mv|add|sub|x?or', op) and arg.startswith(tuple(used[:1])):
        rom = op[0] != 'l' and regs & set(used[1:])
    else:
        return regs
    return regs | {used[0]} if rom else regs - {used[0]}


def number(pattern, text):
    match = re.search(pattern, text)
    return match and int(match[1], 16)
