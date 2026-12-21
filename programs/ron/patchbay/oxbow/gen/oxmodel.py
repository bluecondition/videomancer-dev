#!/usr/bin/env python3
"""Oxbow drawing model: the course store, the band finder, the walker and the pixel path, bit for bit in their
arithmetic (not clock for clock).

  restep(chain)               a polyline -> head point + exact-80-px integer steps
  store_image(...)            the 1,024 x 16 course store (10 regions of 96 steps, two header sets)
  plane_pairs(store, set, p, cls)  the bank vertex pairs of plane p in the finder's order
  records(store, set, cls, W, H)   all planes, {first row: [record]}, and the per-band search work
  render(recs, cols, R, cls, W, H) the line buffer / parity / priority / ink / colour / output conditioning

Units.  Virtual coordinates are 1920 x 1080 px (1 px = 1 px at 1080p).  Screen x is in 1/64 px, screen y in 1/64
rows until a vertex is rounded to its row.  Scales are Q.11 (2048 = 1).
"""
import json, math, os
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))

TCLASS = (3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0)      # timing ID -> class (Bishop II's table)
# class: name, W, H (rows a field), CSH cell shift (1 = 2-px cells), X0 (virtual px), SX, SY (Q.11 scales),
#        BS band shift (a band is 1 << BS rows), RA (ink on the row after a vertical change: where a row is ~1 px)
#        4-row bands everywhere: the active table holds the live records plus up to two bands of waiting ones, and
#        8-row bands left it 162 / 179 full of 255 at 720p / 1080i with the still (4-row: 128 / 142)
CLS = [("1080p", 1920, 1080, 1, 0, 2048, 2048, 2, 1),
       ("1080i", 1920, 540, 1, 0, 2048, 1024, 2, 0),
       ("720p", 1280, 720, 1, 0, 1365, 1365, 2, 1),
       ("480i", 720, 240, 0, 240, 1024, 455, 2, 0),
       ("576i", 720, 288, 0, 240, 1024, 546, 2, 0),
       ("480p", 720, 480, 0, 240, 1024, 910, 2, 0),
       ("576p", 720, 576, 0, 240, 1024, 1092, 2, 0)]
CSF = lambda s: int(round(s * 1.6))         # offset scale: o (1/64) = d * ((hw * CS) >> 5) >> 7 ~ d * hw * S / 2560
NREG, REG = 10, 96                          # course store regions
HDR = 960                                   # header sets at 960 + 32 * set + 4 * plane
NPL = 8


def sx(v, n):
    v &= (1 << n) - 1
    return v - (1 << n) if v >> (n - 1) else v


# ---------------------------------------------------------------- the chains
def restep(pts, ds=80.0):
    """resample a polyline at exactly ds px of arc, rounded to integer px; returns (x0, y0, [(dx, dy), ...])"""
    p = np.asarray(pts, float)
    seg = np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1])); s = np.concatenate([[0], np.cumsum(seg)])
    n = int(s[-1] // ds)
    t = np.arange(n + 1) * ds
    x = np.rint(np.interp(t, s, p[:, 0])).astype(int); y = np.rint(np.interp(t, s, p[:, 1])).astype(int)
    return int(x[0]), int(y[0]), [(int(a), int(b)) for a, b in zip(np.diff(x), np.diff(y))]


def load_chains():
    return json.load(open(os.path.join(HERE, "chains_r23.json")))["chains"]


def hdr_words(x0, y0, base, n, hw, rank):
    """a plane's header: head x, y (virtual px), region base word, n steps [6:0] | hw [11:7] | rank [14:12]"""
    return [x0 & 0xFFFF, y0 & 0xFFFF, base & 0x3FF, (n & 127) | (hw & 31) << 7 | (rank & 7) << 12]


def store_image(planes, sets=2):
    """planes: 8 entries (x0, y0, region, steps, hw, rank) or None (empty).  Region r holds steps at r * 96."""
    cs = [0] * 1024
    for p, pl in enumerate(planes):
        if pl is None:
            h = hdr_words(0, 0, 0, 0, 0, p)
        else:
            x0, y0, r, steps, hw, rank = pl
            assert len(steps) <= REG and 0 <= r < NREG
            for i, (dx, dy) in enumerate(steps):
                assert -128 <= dx < 128 and -128 <= dy < 128
                cs[r * REG + i] = (dx & 255) << 8 | (dy & 255)
            h = hdr_words(x0, y0, r * REG, len(steps), hw, rank)
        for s in range(sets):
            cs[HDR + 32 * s + 4 * p:HDR + 32 * s + 4 * p + 4] = h
    return cs


def read_plane(cs, st, p):
    h = cs[HDR + 32 * st + 4 * p:HDR + 32 * st + 4 * p + 4]
    x0 = sx(h[0], 16); y0 = sx(h[1], 16); base = h[2] & 0x3FF; n = h[3] & 127; hw = h[3] >> 7 & 31
    rank = h[3] >> 12 & 7
    steps = [(sx(cs[(base + i) & 1023] >> 8, 8), sx(cs[(base + i) & 1023], 8)) for i in range(n)]
    return x0, y0, hw, steps, rank


# ---------------------------------------------------------------- the finder's arithmetic
def plane_pairs(cs, st, p, cls):
    """the bank vertex pairs of plane p in the finder's order Q0, R0, Q1, R1, ...: [((xA, yA), (xB, yB))], x in 1/64 px,
    y in 1/64 rows with the half-row rounding folded in (row = y >> 6).  The point is an exact running sum in 1/2048
    px (P = (x - X0) * SX, y * SY + 1024); a step's product D = (dx * SX, dy * SY); Q = (P + D / 4) / 32,
    R = (P + D / 4 + D / 2) / 32 (floors); o = (-(dy * KX) >> 7, (dx * KY) >> 7), KX = (hw * CS) >> 5;
    the pair is (V + o, V - o)."""
    _, W, H, CSH, X0, SX, SY, BS, RA = CLS[cls]
    x0, y0, hw, steps, _ = read_plane(cs, st, p)
    KX = (hw * CSF(SX)) >> 5; KY = (hw * CSF(SY)) >> 5
    fx = (x0 - X0) * SX; fy = y0 * SY + 1024
    out = []
    for dx, dy in steps:
        Dx, Dy = dx * SX, dy * SY
        ox, oy = -((dy * KX) >> 7), (dx * KY) >> 7
        qx, qy = fx + (Dx >> 2), fy + (Dy >> 2)
        for vx, vy in ((qx, qy), (qx + (Dx >> 1), qy + (Dy >> 1))):
            assert -(1 << 25) <= vx < (1 << 25) and -(1 << 25) <= vy < (1 << 25)
            X, Y = vx >> 5, vy >> 5
            pa, pb = (X + ox, Y + oy), (X - ox, Y - oy)
            for v in (pa, pb): assert -(1 << 19) <= v[0] < (1 << 19) and -(1 << 18) <= v[1] < (1 << 18), v
            out.append((pa, pb))
        fx += Dx; fy += Dy
    return out


def pair_edges(pairs, i):
    """the edges pair i brings: bank A and bank B from pair i - 1 (not for the first), the cap (first and last)"""
    E = []
    if i: E += [(pairs[i - 1][0], pairs[i][0]), (pairs[i - 1][1], pairs[i][1])]
    if i == 0 or i == len(pairs) - 1: E.append((pairs[i][0], pairs[i][1]))
    return E


def edge_rec(U, V, W):
    """an edge -> (first row, n, sign, mag, x) or None.  x signed 13.6, mag 7.6 (clamped), n <= 127"""
    rU, rV = U[1] >> 6, V[1] >> 6
    if rU == rV: return None
    T, B = (U, V) if rU < rV else (V, U)
    rt, rb = min(rU, rV), max(rU, rV)
    if min(T[0], B[0]) >= W * 64: return None               # wholly right of the picture
    if rb <= 0: return None                                  # wholly above it
    n = rb - rt; dX = B[0] - T[0]
    assert n <= 127, ("edge too tall", n)
    if n == 1:
        mag = 0                                              # one row: the slope is never used
    else:
        mag = (min(abs(dX), 16383) + (n >> 1)) // n
        if mag > 4095: mag = 4095
    sg = 1 if dX < 0 else 0
    x = T[0]
    if rt < 0:
        j = -rt; x = x + (-(j * mag) if sg else j * mag); n = rb; rt = 0
    assert -(1 << 18) <= x < (1 << 18), ("x out of range", x)
    return rt, n, sg, mag, x


def records(cs, st, cls, W, H, stats=None):
    """all planes -> {first row: [(rank, n, sg, mag, x)]}.  An edge goes to the band of its first row (the finder
    appends it while searching that band).  stats['band'][b] = [steps read, pairs with an edge there, edges]."""
    BS = CLS[cls][7]
    nb = (H + (1 << BS) - 1) >> BS
    out = {}
    work = [[0, 0, 0] for _ in range(nb)]
    for p in range(NPL):
        x0, y0, hw, steps, rank = read_plane(cs, st, p)
        n = len(steps)
        if n == 0: continue
        for dx, dy in steps: assert -127 <= dx <= 127 and -127 <= dy <= 127
        pairs = plane_pairs(cs, st, p, cls)
        for b in range(nb): work[b][0] += n
        for i in range(len(pairs)):
            hit = set()
            for E in pair_edges(pairs, i):
                r = edge_rec(E[0], E[1], W)
                if r is None or r[0] >= H: continue
                b = r[0] >> BS
                out.setdefault(r[0], []).append((rank,) + r[1:])
                work[b][2] += 1; hit.add(b)
            for b in hit: work[b][1] += 1
    if stats is not None: stats['band'] = work
    return out


# ---------------------------------------------------------------- the walker and the pixel path
def walk(recs, cls, W, H, stats=None):
    """the line buffer contents row by row: H x NC uint8 toggle words"""
    CSH = CLS[cls][3]
    NC = W >> CSH
    tog = np.zeros((H, NC), np.uint8)
    act = []
    for r in range(H):
        for k, n, sg, mag, x in recs.get(r, ()): act.append([k, n, sg, mag, x])
        nxt = []
        for a in act:
            p, n, sg, mag, x = a
            c = 0 if x < 0 else x >> (6 + CSH)
            if c < NC: tog[r, c] ^= 1 << p
            x = x - mag if sg else x + mag
            n -= 1
            if n: nxt.append([p, n, sg, mag, x])
        if stats is not None: stats.setdefault('live', []).append(len(act))
        act = nxt
    return tog


def topmap(tog):
    """parity per bit along the row, then the top: T = 0 ground, 1 + the highest rank inside"""
    par = np.bitwise_xor.accumulate(tog, axis=1)
    T = np.zeros(tog.shape, np.int32)
    for k in range(8):
        T = np.where(((par >> k) & 1).astype(bool), k + 1, T)
    return T


def inkmap(T, ra):
    """ink where the top differs from the cell to the left or from the row above; with ra, also on the row after a
    vertical change.  The row store holds T, or 15 for "a vertical change here" (then T itself is dropped)."""
    H, NC = T.shape
    ink = np.zeros(T.shape, bool)
    ink[:, 1:] |= T[:, 1:] != T[:, :-1]
    S = T[0].copy()
    for r in range(1, H):
        vch = (S != 15) & (T[r] != S)
        ink[r] |= vch | ((S == 15) if ra else False)
        S = np.where(vch, 15, T[r]) if ra else T[r].copy()
    return ink


def compose(T, ink, cols, CSH, W, banks=True):
    """cols: ground, rank 0 .. 7, ink as (Y8, U8, V8) with U = Cr, V = Cb (hardware order).  Returns H x W x 3."""
    lut = np.array(cols, np.int32)                 # index 0 ground, 1 + k rank k, 9 ink
    idx = np.where(ink & banks, 9, T)
    c = lut[idx]                                   # H x NC x 3 (8-bit)
    c = np.repeat(c, 1 << CSH, axis=1)[:, :W]
    px = c * 4                                     # 10 bit
    H = px.shape[0]
    pad = np.empty((H, W + 2, 3), np.int32); pad[:] = (64, 512, 512); pad[:, 1:-1] = px
    f = (pad[:, :-2] + 2 * pad[:, 1:-1] + pad[:, 2:]) >> 2
    y = f[..., 0]; d = np.where(y > 64, y - 64, 0)
    f[..., 0] = y - (d >> 3) - (d >> 4)
    return f


def render(cs, st, cols, cls, W, H, stats=None, banks=True):
    recs = records(cs, st, cls, W, H, stats)
    tog = walk(recs, cls, W, H, stats)
    T = topmap(tog)
    ink = inkmap(T, CLS[cls][8])
    return compose(T, ink, cols, CLS[cls][3], W, banks)


# ---------------------------------------------------------------- colours
def rgb2yuv8(c):
    """(r, g, b) 0..1 -> (Y, U = Cr, V = Cb) as 8-bit codes of the 10-bit value / 4 (Y 64 = black at 16)"""
    r, g, b = c
    y = 0.299 * r + 0.587 * g + 0.114 * b
    Y = 64 + 876 * y; cb = 512 + 896 * (b - y) / 1.772; cr = 512 + 896 * (r - y) / 1.402
    q = lambda v: max(0, min(255, int(round(v / 4))))
    return (q(Y), q(cr), q(cb))


def to_rgb(f):
    """10-bit Y U V (hardware order: u = Cr, v = Cb) -> 8-bit RGB for viewing"""
    y = (f[..., 0].astype(np.float64) - 64) / 876.0; cr = (f[..., 1] - 512) / 896.0; cb = (f[..., 2] - 512) / 896.0
    r = y + 1.402 * cr; g = y - 0.344 * cb - 0.714 * cr; b = y + 1.772 * cb
    return (np.clip(np.stack([r, g, b], -1), 0, 1) * 255 + 0.5).astype(np.uint8)
