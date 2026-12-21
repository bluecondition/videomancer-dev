#!/usr/bin/env python3
"""camcheck.py RTL.npy IMG.png frames [k=v ...]: Video mode end to end.  Works the camera sums out of the test picture
the way p_cam does (720p: a sample every 4th pixel of every other row; the first frame is measured before the width and
height are known), feeds them to the model field by field and compares the picture with the GHDL capture."""
import sys, os
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from PIL import Image
import b2prog, b2model as mdl

def sums(y10, xm, ym, sw, srows):
    H, W = y10.shape
    v = (y10 >> 6).astype(np.int64)
    x = np.arange(W)[None, :]; r = np.arange(H)[:, None]
    srow = np.where(x < 2, r, r + 1)                 # the row counter steps two clocks into the line
    take = ((x & xm) == 0) & ((srow & 1 & ym) == 0)
    left = x < (sw >> 1); top = srow < (srows >> 1)
    s = int((v * take).sum())
    sx = int((v * take * np.where(left, 1, -1)).sum()); sy = int((v * take * np.where(top, 1, -1)).sum())
    return sx >> 4, sy >> 4, s >> 4

rtl = np.load(sys.argv[1]).astype(np.int64)
g = np.asarray(Image.open(sys.argv[2]).convert('L')).astype(np.float64)
y10 = np.round(64 + g * 876 / 255).astype(np.int64)
F = int(sys.argv[3])                                 # the captured frame, counted from 1
ctl = {k: int(v) for k, v in (a.split('=') for a in sys.argv[4:])}
H, W = rtl.shape[:2]
first = sums(y10, 3, 1, 0, 0); later = sums(y10, 3, 1, W, H)
print('sums: first frame', first, ' later', later)
m = b2prog.Machine(**ctl)
for n in range(1, F):
    cx, cy, cs = (0, 0, 0) if n == 1 else first if n == 2 else later
    m.c.update(camx=cx, camy=cy, cams=cs); m.step()
f = m.frame(W, H)
d = np.any(f != rtl, axis=-1); rows = np.nonzero(d.any(axis=1))[0]
print('n=%d differing px %d rows %s  G %d Gy %d jaw %d' % (F - 1, int(d.sum()), rows[:4].tolist(), m.reg('G'), m.reg('Gy'), m.reg('jaw')))
dv = np.zeros((H, W, 3), np.uint8); dv[d] = (255, 40, 40)
Image.fromarray(np.concatenate([mdl.to_rgb(f), mdl.to_rgb(rtl), dv], 1)).save(sys.argv[1].replace('.npy', '_cmp.png'))
