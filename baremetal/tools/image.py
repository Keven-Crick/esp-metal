# SPDX-License-Identifier: MIT OR Apache-2.0
"""ESP ROM v2 image; only the SRAM segments are loader records. XIP lives after the digest."""
import json, re, struct, sys
from hashlib import sha256
from pathlib import Path
from rom_calls import rom_calls

SRAM0, SRAM0_SIZE = 0x40080000, 96*1024  # second code bank of the classic ESP32, core/split_bank.h

def calls_out(listing, bank, code):
    """Functions outside the bank that the code in it calls, or whose address it loads: a function that ends
    with a call into another file loads the address and jumps. Pointers kept in data are not followed."""
    found=re.findall(r'^([0-9a-f]+):\t[0-9a-f ]+\t(?:(?:call0|j)\t|l32r\ta\d+, [0-9a-f]+ <[^>]*> \()([0-9a-f]+) <([^>+]+)>', listing, re.M)
    within=lambda x, span: span[0]<=int(x,16)<span[1]
    return sorted({name for at, to, name in found if within(at,bank) and not within(to,bank) and any(within(to,c) for c in code)})

def pack(mode):
    chip, prefix, mhz = sys.argv[1:4]
    xip_off = int(sys.argv[4], 0) if len(sys.argv) > 4 else 0x6000
    xip_text_len = int(sys.argv[5], 0) if len(sys.argv) > 5 else 0x1000
    xip_ro_len = int(sys.argv[6], 0) if len(sys.argv) > 6 else 0x1000
    assert 0x4000 <= xip_off <= 0xe000 and (xip_off & 0xfff) == 0
    assert (xip_text_len & 0xfff) == 0 and (xip_ro_len & 0xfff) == 0
    assert xip_off + xip_text_len + xip_ro_len <= 0x10000
    if sys.flags.optimize or not prefix.endswith('_'+mode):
        raise ValueError('wrong mode or assertions disabled')
    b=Path(prefix+'.elf').read_bytes()
    # chip id, ROM header byte, IRAM, DRAM, DRAM KiB, flash offset, reserved stack, XIP code, XIP constants
    cid, header, i, d, dram, origin, stack, xi, xr = {
        'c3':(5,0x20,0x40380000,0x3fc90000,64,0,8192,0x42000000,0x3c000000),
        'c5':(23,0x30,0x40800000,0x40810000,128,0x2000,8192,0x42000000,0x42000000),
        'c6':(13,0x20,0x40800000,0x40810000,128,0,8192,0x42000000,0x42000000),
        'p4':(18,0x20,0x4ff40000,0x4ff50000,128,0x2000,8192,0x40000000,0x40000000),
        's3':(9,0x30,0x40380000,0x3fca0000,128,0,16384,0x42000000,0x3c000000),
        'esp32':(0,0x20,0x400a4000,0x3ffb4000,104,0x1000,16384,0x400d0000,0x3f400000)}[chip]
    assert b[:7]==b'\x7fELF\1\1\1' and struct.unpack_from('<HH',b,16)==(2,243 if chip in ('c3','c5','c6','p4') else 94)
    entry, ph=struct.unpack_from('<II',b,24)
    step,n=struct.unpack_from('<HH',b,42)
    layout=[(i,65536,5),(d,dram*1024,6)]
    xip=mode=='flash' and xip_text_len>0
    assert step==32 and entry%4==0
    # Segments with contents: the SRAM0 one is empty unless a function is marked EBM_SRAM0.
    loads=[p for p in range(ph,ph+n*step,step) if struct.unpack_from('<I',b,p)[0]==1 and struct.unpack_from('<I',b,p+20)[0]]
    bank2=chip=='esp32' and len(loads)>len(layout)+2*xip
    if bank2: layout.append((SRAM0,SRAM0_SIZE,5))
    ram=len(layout)
    if xip: layout += [(xi+xip_off,xip_text_len,5),(xr+xip_off+xip_text_len,xip_ro_len,4)]
    assert len(loads)==len(layout)
    image=bytearray(struct.pack('<4BIB3xHBHH4xB',0xe9,ram,2,header,entry,0xee,cid,0,0,65535,1))
    xor=0xef; segs=[]
    for idx,(addr,cap,perm) in enumerate(layout):
        typ,off,v,p,s,m,f,_=struct.unpack_from('<8I',b,loads[idx])
        assert (typ,v,p,f)==(1,addr,addr,perm) and 0<s<=m<=cap and s%4==0 and off+s<=len(b)
        chunk=b[off:off+s]
        if idx==0: assert v<=entry<v+s
        if idx<ram:
            image+=struct.pack('<II',addr,s)
            for x in chunk: xor ^= x
        else:
            room=(addr&0xffff)-origin
            if len(image)>room: raise ValueError(f'code and data need {len(image)} bytes but only {room} fit below the mapped flash code: raise XIP_OFF (at most 0xe000)')
            assert s==m
            image+=b'\xff'*(room-len(image))
        segs.append(dict(addr=hex(addr),file=s,memory=m,offset=len(image),sha256=sha256(chunk).hexdigest()))
        image+=chunk
        if idx==ram-1:
            image+=bytes((-1-len(image))%16)+bytes([xor]); image+=sha256(image).digest()
    assert segs[1]['memory']+stack<=dram*1024
    listing=Path(prefix+'.asm').read_text()
    code=[(addr,addr+x['file']) for (addr,_,perm),x in zip(layout,segs) if perm==5]
    calls=rom_calls(listing,code)
    if calls: raise ValueError('these calls or jumps leave the image or can reach ROM:\n'+'\n'.join(calls))
    manifest=dict(chip=chip, mode=mode, mhz=int(mhz), entry=hex(entry),
        write_offset=origin if mode=='flash' else None,
        bytes=len(image),stack=stack,iram=segs[0]['file'],dram=segs[1]['file'],
        bss=segs[1]['memory']-segs[1]['file'],segments=segs,rom_calls=len(calls),
        sha256=sha256(image).hexdigest(),elf_sha256=sha256(b).hexdigest())
    if bank2:
        size=segs[2]['file']; left=calls_out(listing,code[1],code)
        manifest.update(sram0=size,sram0_calls_out=left)
        print(f'SRAM0: {size} of {SRAM0_SIZE} bytes; functions it uses that are not in SRAM0: {", ".join(left) or "none"}')
    Path(prefix+'.bin').write_bytes(image)
    Path(prefix+'.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(prefix,len(image),manifest['sha256'])
