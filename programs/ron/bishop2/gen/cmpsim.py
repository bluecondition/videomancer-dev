#!/usr/bin/env python3
"""cmpsim.py RTL.npy [k=v ...] [nmin= nmax= r0= fields=1|2 save=PNG]: the machine model against a GHDL capture (raw
10-bit Y U V, u = Cr).  Renders the model after n = nmin .. nmax engine fields and reports the differing pixels from
row r0 down.  fields=2: an interlaced capture holds two fields, one above the other; each is compared on its own."""
import sys, os
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from PIL import Image
import b2prog, b2model as mdl
rtl = np.load(sys.argv[1]).astype(np.int64)
kw = dict(a.split('=', 1) for a in sys.argv[2:])
nmin = int(kw.pop('nmin', 1)); nmax = int(kw.pop('nmax', 4)); r0 = int(kw.pop('r0', 0)); save = kw.pop('save', None)
nf = int(kw.pop('fields', 1))
ctl = {k: int(v) for k, v in kw.items()}
H, W = rtl.shape[:2]; H //= nf
parts = [rtl[i * H:(i + 1) * H] for i in range(nf)]
m = b2prog.Machine(**ctl)
best = [None] * nf
lit = lambda a: int(np.any(a != (64, 512, 512), axis=-1).sum())
for n in range(1, nmax + 1):
    m.step()
    if n < nmin: continue
    f = m.frame(W, H)
    for i, p in enumerate(parts):
        d = np.any(f[r0:] != p[r0:], axis=-1); nd = int(d.sum())
        rows = np.nonzero(d.any(axis=1))[0]
        if nd == 0 or best[i] is None or nd < best[i][0]: best[i] = (nd, n, f, rows)
for i, (nd, n, f, rows) in enumerate(best):
    print('%s field %d: best n=%d  differing px %d (rows %s..%s)  lit px model %d  RTL %d' % (
        os.path.basename(sys.argv[1]), i, n, nd, (rows[:3] + r0).tolist(), (rows[-2:] + r0).tolist(), lit(f), lit(parts[i])), flush=True)
if save:
    nd, n, f, rows = best[0]
    dv = np.zeros((H, W, 3), np.uint8); dv[np.any(f != parts[0], axis=-1)] = (255, 40, 40)
    Image.fromarray(np.concatenate([mdl.to_rgb(f), mdl.to_rgb(parts[0]), dv], 1)).save(save)
