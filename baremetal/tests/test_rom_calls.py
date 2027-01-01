# SPDX-License-Identifier: MIT OR Apache-2.0
"""Check tools/rom_calls.py: it must report every call marked '!' and nothing else."""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from rom_calls import rom_calls

BASE = 0x40380000
CASES = {  # as objdump prints them; '@name' is the address of 'name:' and x is where a literal is stored
    'branch out of the image': '!call0 4006ff00; ret.n',
    'windowed call': 'l32r a8,x (40000600); !callx4 a8; l32r a9,x (40000600); !callx12 a9; ret.n',
    'copied and completed': 'lui a0,0x40000; ori a1,a0,1536; c.mv fp,a1; !c.jalr fp; ret',
    'built down from the next page': 'lui a0,0x40070; addi a0,a0,-256; !jalr a0; ret',
    'symbol set by the linker': 'auipc ra,0xffc80; !jalr 1536(ra) # 40000600 <rom>; ret',
    'called much later': 'l32r a12,x (40000600);' + 'memw;' * 100 + '!callx0 a12; ret.n',
    'kept across float code': 'l32r a12,x (40000600); rfr a2,f0; !callx0 a12; ret.n',
    'chosen by a branch': 'beqz a2,@own; l32r a9,x (40000600); j @go; own: l32r a9,x (40380000); go: !callx0 a9; ret.n',
    'chosen by a move': 'l32r a8,x (40000600); l32r a9,x (40380000); moveqz a8,a9,a2; !callx0 a8; ret.n',
    'chosen by a float move': 'l32r a8,x (40000600); l32r a9,x (40380000); movt a8,a9,b0; !callx0 a8; ret.n',
    'on the next pass': 'top: !callx0 a9; l32r a9,x (40000600); bnez a2,@top; ret.n',
    'on the next pass, loop': 'loop a2,@end; !callx0 a9; l32r a9,x (40000600); end: ret.n',
    'passed to a function': 'l32r a2,x (40000600); call0 @run; ret.n; run: mov.n a12,a2; !callx0 a12; ret.n',
    'passed on by a tail call': 'l32r a2,x (40000600); l32r a9,x (@run); jx a9; run: !callx0 a2; ret.n',
    'in one case of a switch': 'l32r a12,x (40000600); l32i a9,a9,0; jx a9; movi a3,1; ret.n; !callx0 a12; ret.n',
    # 1 << 30 and other masks are in the same range as ROM.
    'mask, then a pointer from a table': 'l32r a9,x (40000100); or a8,a8,a9; addx4 a9,a9,a2; l32i a9,a9,0; callx0 a9; ret.n',
    'mask, then a callback': 'lui a5,0x40000; or a4,a4,a5; mv a5,s0; jalr a5; ret',
    'mask picks a function': 'l32r a9,x (40000000); and a9,a9,a2; l32r a8,x (40380000); moveqz a8,a10,a9; callx0 a8; ret.n',
    'far call inside the image': 'own: ret; auipc ra,0x0; jalr -4(ra) # @own; ret',
}

for name, program in CASES.items():
    lines = [line.strip() for line in program.split(';')]
    address = {m[1]: f'{BASE + 4 * i:x}' for i, line in enumerate(lines) if (m := re.match(r'(\w+): ', line))}
    listing, expected = f'{BASE:x} <f>:\n', []
    for i, line in enumerate(lines):
        pc = f'{BASE + 4 * i:x}'
        line = re.sub(r'@(\w+)', lambda m: address[m[1]], re.sub(r'^\w+: ', '', line))
        if line[0] == '!':
            expected.append(pc)
        listing += f'{pc}:\t00000000 \t' + line.lstrip('!').replace(' ', '\t', 1) + '\n'
    found = [site.split()[2] for site in rom_calls(listing, [(BASE, BASE + 0x1000)])]
    assert found == expected, f'{name}: expected {expected}, found {found}\n{listing}'
print(f'ROM_CALLS_PASS cases={len(CASES)}')
