#!/usr/bin/env python3
"""view.py OUT.png [k=v ...] [n=fields] [W=1920 H=1080]: run the machine n fields and save its frame (hardware hues)."""
import sys, os
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from PIL import Image
import b2prog, b2model as mdl
def shot(n=40, W=1920, H=1080, stats=None, **ctl):
    m = b2prog.Machine(**ctl)
    for _ in range(n): m.step()
    return m, m.frame(W, H, stats)
if __name__ == '__main__':
    kw = dict(a.split('=') for a in sys.argv[2:]); kw = {k: int(v) for k, v in kw.items()}
    n = kw.pop('n', 40); W = kw.pop('W', 1920); H = kw.pop('H', 1080)
    st = {}
    m, f = shot(n, W, H, st, **kw)
    Image.fromarray(mdl.to_rgb(f)).save(sys.argv[1])
    print('engine clocks a field', m.clocks, ' overflow', m.emu.ovf, ' busiest walk', max(st['walk']), ' most records', max(st['act']))
    print({k: m.reg(k) for k in ('yaw', 'pit', 'sr', 'open', 'bl', 'jaw', 'G', 'Gy', 'flg', 'Sx', 'Sy', 'pcx', 'pcy')})
