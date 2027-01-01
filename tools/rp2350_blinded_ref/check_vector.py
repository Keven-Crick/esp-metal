# SPDX-License-Identifier: MIT
"""Use the C generator's actual frame words as PIO input. Run after build.sh."""
import hashlib
from pathlib import Path
import subprocess
import sys
from pack_uf2 import unpack
from verify_blinded_capture import verify

uf = Path(sys.argv[1])
seed = unpack(uf.read_bytes())[32:40]
commit = uf.with_suffix('.commit').read_text().strip()
words = subprocess.check_output([sys.argv[2]], input=seed)
if len(words)!=264:
    raise ValueError('native frame size')
raw = bytearray()
for b in words*3:
    for n in (b&15,b>>4):
        raw += bytes([n])*5+bytes([16+n])*5
raw = raw[17:-11]
print('C99 frame to sampled synthetic PIO:',verify(raw,1000000,seed,commit))
bad = raw.copy()
for i in range(983,993):
    bad[i] ^= 3  # change both true and complement through an entire symbol
other = ((int.from_bytes(seed,'little') % ((1<<64)-1))+1).to_bytes(8,'little')
for label,data,key,c in [('corruption',bad,seed,commit),('wrong seed',raw,other,hashlib.sha256(other).hexdigest()),
                         ('wrong commitment',raw,other,commit),('short',raw[:2000],seed,commit)]:
    try:
        verify(data,1000000,key,c)
    except ValueError as e:
        print(label,'rejected:',e)
    else:
        raise RuntimeError(label+' accepted')
try:
    verify(raw,float('nan'),seed,commit)
except ValueError as e:
    print('NaN rate rejected:',e)
else:
    raise RuntimeError('NaN rate accepted')
