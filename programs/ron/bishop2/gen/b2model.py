#!/usr/bin/env python3
"""Bishop II machine model: the hardwired parts, bit for bit in their arithmetic (not clock for clock).

  transform(rf, ports)      every stored vertex (and its mirror image) -> the projected-vertex RAM
  edges(SR, flags)          the finder's records, by first row
  render(...)               the walker / stamper / display path -> a frame of 10-bit Y U V

Register-file layout the transform reads: C_MAT + 4 r + (m0, c, m1, m2) for rows 0 .. 2 (screen x, screen y, depth
factor); the facing row of normal class k at C_MAT + 12 + 4 k; the moved vertex s at C_MOV + s - M0, y [23:12] x [11:0]
in quarter px.
"""
import json, os
import numpy as np
from b2emu import s24, sx
HERE = os.path.dirname(os.path.abspath(__file__))
MESH = json.load(open(os.path.join(HERE, 'mesh.json')))
NV, M0, P0, M1, NE = (MESH[k] for k in ('NV', 'M0', 'P0', 'M1', 'NE'))
BASE, TOPO, MORPH = MESH['base'], MESH['topo'], MESH['morph']
C_MAT, C_MOV = 0, 24                          # register-file map (the assembler allocates these first)
TCLASS = (3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0)   # timing ID -> class
#          1080p   1080i   720p    480i    576i    480p    576p
WX = (3, 3, 2, 2, 2, 2, 2, 3)                 # stroke box, pixels
WY = (3, 2, 2, 1, 1, 2, 2, 3)                 # stroke box, rows
T2 = 74                                       # facing class 3 from 74 << 10


def f_cls(v):
    if v < 0: return 0
    if (v >> 10) >= T2: return 3
    if (v >> 14) != 0: return 2
    return 1


def transform(rf, ports):
    cx = sx(ports.get(5, 0), 14); cy = sx(ports.get(6, 0), 14)
    SR = [0] * 512
    for s in range(NV):
        b = BASE[s]; cls = b >> 30 & 3
        if M0 <= s < M1:
            w = rf[C_MOV + s - M0]; x = sx(w, 12); y = sx(w >> 12, 12)
        else:
            x = sx(b, 10) * 4; y = sx(b >> 10, 10) * 4
        z = sx(b >> 20, 10) * 4
        v = []
        for r in range(4):
            a0 = C_MAT + (4 * r if r < 3 else 12 + 4 * cls)
            m0 = sx(rf[a0], 12); c = s24(rf[a0 + 1]); m1 = sx(rf[a0 + 2], 12); m2 = sx(rf[a0 + 3], 12)
            A = m0 * x; Bv = c + m1 * y + m2 * z
            v.append((s24(Bv + A), s24(Bv - A)))
        for side in (0, 1):
            if side and s < P0: break
            x0 = v[0][side] >> 10; y0 = v[1][side] >> 10; wv = sx(v[2][side] >> 10, 12)
            x1 = sx(x0 + ((sx(x0 >> 2, 12) * wv) >> 11), 14)
            y1 = sx(y0 + ((sx(y0 >> 2, 12) * wv) >> 11), 14)
            xs = sx(x1 + cx, 14); ys = sx(y1 + cy, 14)
            if xs < 0: xs = 0
            if ys < 0: ys = 0
            SR[side * 256 + s] = (xs & 0x1FFF) << 13 | ((ys >> 2) & 0x7FF) << 2 | f_cls(v[3][side])
    return SR


def f_mir(i, side):
    return i ^ 256 if side and (i & 255) >= P0 else i


def edges(SR, flags):
    """flags: bit 0 glass, 1 facets, 2 / 3 / 4 fill of loop 1 / 2 / 3.  Returns {first row: [record, ...]},
    a record = (level, fill, n rows, slope s8.6, x 11.6)"""
    glass = flags & 1; facet = flags >> 1 & 1
    out = {}
    for e in range(NE):
        t = TOPO[e]; a = t & 511; b = t >> 9 & 511; grp = t >> 19 & 3; fid = t >> 21 & 3
        for side in (0, 1):
            if side and not (t >> 18 & 1): break
            va = SR[f_mir(a, side)]; vb = SR[f_mir(b, side)]
            ya = va >> 2 & 0x7FF; yb = vb >> 2 & 0x7FF; fa = va & 3; fb = vb & 3
            g1 = 1 if glass else 2
            if grp == 2:
                l = (glass, g1, 2, 3)[min(fa, fb)]
            else:
                m = fa + fb
                l = 3 if m >= 5 else 2 if m >= 3 else g1 if m == 2 else glass
            if grp == 1 and not facet: l = 0
            f2 = fid
            if side and fid in (1, 2): f2 = fid ^ 3
            fl = (flags >> (1 + f2)) & 1 if f2 else 0
            if not (l or fl): continue
            if ya <= yb: xt, yt, xb, ybb = va >> 13, ya, vb >> 13, yb
            else:        xt, yt, xb, ybb = vb >> 13, yb, va >> 13, ya
            dy = ybb - yt; dx = xb - xt
            adx = min(abs(dx), 1023)
            n = 255 if dy > 255 else 1 if dy == 0 else dy
            sm = (adx * 16 + (n >> 1)) // n
            out.setdefault(yt, []).append((l, 1 if (fl and dy) else 0, n, -sm if dx < 0 else sm, xt << 4))
    return out


def render(recs, cols, cls, W, H, stats=None):
    """cols: the four colours (20 bits: Y 8, U 6, V 6).  Returns H x W x 3 int32 (Y, U, V 10-bit)."""
    wx, wy = WX[cls], WY[cls]; p = wy - 1; phl = (wx - 1) >> 1; phr = wx - 1 - phl
    act = []                                       # [lvl, fl, n, s, x, k, t]
    lev = np.zeros((H, W), np.uint8); fil = np.zeros((H, W), np.uint8)
    for R in range(H):
        clk = 2; nw = 0
        for l, fl, n, s, x in recs.get(R, ()): act.append([l, fl, n, s, x, 0, p])
        nxt = []
        for rec in act:
            l, fl, n, s, x, k, t = rec
            if n:
                if fl and (x >> 6) < W: fil[R, x >> 6] ^= 1
                xh = x + s; n1 = n - 1; k1 = k if k > p else k + 1; t1 = p; head = True
            else:
                xh = x; n1 = 0; k1 = k if k < t else t; t1 = t - 1; head = False
            ks = k1 * s
            if s > 0: lo = (xh - ks) >> 6; hi = (xh - 1) >> 6
            elif s < 0: lo = xh >> 6; hi = (xh - ks - 1) >> 6
            else: lo = hi = xh >> 6
            lo -= phl; hi += phr
            if lo < 0: lo = 0
            if hi > W - 1: hi = W - 1
            words = 0
            if l and lo <= hi:
                seg = lev[R, lo:hi + 1]; np.maximum(seg, l, out=seg); words = (hi >> 3) - (lo >> 3) + 1
            elif fl and head: words = 1
            clk += 5 + words
            if n1 or t1: nxt.append([l, fl, n1, s, xh & 0x1FFFF, k1, t1])
        act = nxt
        if stats is not None:
            stats.setdefault('walk', []).append(clk); stats.setdefault('act', []).append(len(act))
    par = np.bitwise_xor.accumulate(fil, axis=1)
    idx = np.where(lev > 0, lev, np.where(par > 0, 3, 0))
    c = np.array([[(v >> 12 & 255) << 2, (v >> 6 & 63) << 4, (v & 63) << 4] for v in cols], np.int32)
    px = c[idx]                                                    # H x W x 3
    pad = np.empty((H, W + 2, 3), np.int32); pad[:] = (64, 512, 512); pad[:, 1:-1] = px
    f = (pad[:, :-2] + 2 * pad[:, 1:-1] + pad[:, 2:]) >> 2
    y = f[..., 0]; d = np.where(y > 64, y - 64, 0)
    f[..., 0] = y - (d >> 3) - (d >> 4)
    return f


def to_rgb(f):
    """10-bit Y U V (hardware order: u = Cr, v = Cb) -> 8-bit RGB for viewing"""
    y = (f[..., 0].astype(np.float64) - 64) / 876.0; cr = (f[..., 1] - 512) / 896.0; cb = (f[..., 2] - 512) / 896.0
    r = y + 1.402 * cr; g = y - 0.344 * cb - 0.714 * cr; b = y + 1.772 * cb
    return (np.clip(np.stack([r, g, b], -1), 0, 1) * 255 + 0.5).astype(np.uint8)
