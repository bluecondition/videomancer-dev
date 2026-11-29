#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
HILBERT v0.1.0 - build hook.  Writes hilbert_pkg.vhd next to this file (pure python, run by the builder with the
system python3).  The integer model (.tenbit_work/rb_hilbert/imodel.py) imports the same tables.

The machine: a digit-by-digit transducer.  A state is a dihedral transform g (0..7) of the canonical Hilbert square
(entered at its bottom-left corner cell, left at its bottom-right; y up), the Moore top level (8) or the Z (Morton)
square (9).  Per binary level it reads one bit of the cell's x and y and gives the child index k (2 bits of the
curve position d), the next state and the step codes into / out of this child.  A step code is a unit direction
(0 E, 1 N, 2 W, 3 S; the corner-to-corner curves: the step between consecutive children crosses their shared edge)
or a Z step type (4..6, resolved later with the level gap) or 7 (none: k = 0 for 'in', k = 3 for 'out').

Package contents:
  C_HB_TT    64 x 12   transducer: index state(4) x(1) y(1); data next(4) k(2) code_in(3) code_out(3)
  C_HB_TOP   256 x 16  top patterns (levels 1..3 = an 8 x 8 block path, each block a Hilbert square):
                       index pat(1: 0 Meander, 1 Spiral) & 0 & bx(3) by(3) (y up); data K(6) g(3) sin(2) sout(2)
  C_HB_PAT   64 x 10   bottom 4 x 4 block patterns in the canonical frame: index pat(2: 0 serpentine, 1 rings,
                       2 key) cx(2) cy(2); data K(4) prev(2) next(2) first(1) last(1)
  C_HB_SQRT  1024 x 12 rho (Q12 cell units) of rho^2 (Q20): entries 0..511 coarse (rho^2 >> 11), 512..1023 fine
                       (rho^2 < 2^16: 512 + (rho^2 >> 7))
  C_HB_EXP2  256 x 16  round(32768 * 2^(i / 256))
  C_HB_PAL  1024 x 32  palettes {Y, U, V, 0 ink} (hardware convention, U = Cr; luma pre-scaled 16/13): 0..255 Spectrum
                       (full saturated hue circle), 256..511 the same at half level, 512..1023 Duotone (two inks,
                       indigo / vermilion) plain / quarter tint / half tint / dark
  C_HB_CMT   256 x 16  comet profile: {c (8), c^2 (8)}, c = exp(-(255 - x) / 72) (head at x = 255)
  constants: C_HB_GROUND, C_HB_PALE, C_HB_PAPER, C_HB_DARKA, C_HB_DARKB (Y, U, V words)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------------------------------------ dihedral group
G = [(sw, sx, sy) for sw in (0, 1) for sx in (1, -1) for sy in (1, -1)]


def g_apply(gi, v):
    sw, sx, sy = G[gi]
    x, y = v
    if sw:
        x, y = y, x
    return (sx * x, sy * y)


def g_compose(a, b):
    for gi in range(8):
        if all(g_apply(gi, v) == g_apply(a, g_apply(b, v)) for v in ((1, 0), (0, 1))):
            return gi
    raise ValueError


def g_inv(a):
    for gi in range(8):
        if g_compose(a, gi) == 0:
            return gi
    raise ValueError


def g_quad(gi, c):
    v = (2 * c[0] - 1, 2 * c[1] - 1)
    w = g_apply(gi, v)
    return ((w[0] + 1) // 2, (w[1] + 1) // 2)


def g_of(m):
    for gi in range(8):
        if g_apply(gi, (1, 0)) == m[0] and g_apply(gi, (0, 1)) == m[1]:
            return gi
    raise ValueError


ID = 0
TR = G.index((1, 1, 1))
AT = G.index((1, -1, -1))
R90 = g_of(((0, 1), (-1, 0)))
R270 = g_inv(R90)
FY = G.index((0, 1, -1))

PAT = {
    'H': dict(ch=[((0, 0), TR, 'H'), ((0, 1), ID, 'H'), ((1, 1), ID, 'H'), ((1, 0), AT, 'H')], ent=(0, 0), ext=(1, 0)),
    'M': dict(ch=[((0, 0), R90, 'H'), ((0, 1), R90, 'H'), ((1, 1), R270, 'H'), ((1, 0), R270, 'H')],
              ent=(0, 0), ext=(1, 0)),
    'Z': dict(ch=[((0, 1), ID, 'Z'), ((1, 1), ID, 'Z'), ((0, 0), ID, 'Z'), ((1, 0), ID, 'Z')], ent=(0, 1), ext=(1, 0)),
}


def sidx(p, gi):
    if p == 'H':
        return gi
    return 8 if p == 'M' else 9


def state_pg(s):
    if s < 8:
        return ('H', s)
    return ('M', 0) if s == 8 else ('Z', 0)


def corners(p, gi):
    pat = PAT[p]
    return g_quad(gi, pat['ent']), g_quad(gi, pat['ext'])


def step_vec(s, k, m):
    """vector from the last cell of child k-1 to the first cell of child k (children of size 2^m), y up"""
    p, gi = state_pg(s)
    ch = PAT[p]['ch']
    (c0, g0, p0), (c1, g1, p1) = ch[k - 1], ch[k]
    a0, a1 = g_quad(gi, c0), g_quad(gi, c1)
    e1 = corners(p1, g_compose(gi, g1))[0]
    x0 = corners(p0, g_compose(gi, g0))[1]
    S = 2 ** m
    return ((a1[0] - a0[0]) * S + (e1[0] - x0[0]) * (S - 1), (a1[1] - a0[1]) * S + (e1[1] - x0[1]) * (S - 1))


DIR2 = {(1, 0): 0, (0, 1): 1, (-1, 0): 2, (0, -1): 3}
VEC2 = [(1, 0), (0, 1), (-1, 0), (0, -1)]


def tt_table():
    """64 entries: index (s << 2) | (x << 1) | y"""
    out = [0] * 64
    for s in range(16):
        for x in (0, 1):
            for y in (0, 1):
                i = (s << 2) | (x << 1) | y
                if s > 9:
                    out[i] = (s << 8) | (7 << 3) | 7    # unused states hold
                    continue
                p, gi = state_pg(s)
                ch = PAT[p]['ch']
                k = None
                for kk, (cpos, cg, cp) in enumerate(ch):
                    if g_quad(gi, cpos) == (x, y):
                        k = kk
                        nxt = sidx(cp, g_compose(gi, cg))
                if p == 'Z':
                    cin = 3 + k if k != 0 else 7
                    cout = 4 + k if k != 3 else 7
                else:
                    cin = DIR2[step_vec(s, k, 0)] if k != 0 else 7
                    cout = DIR2[step_vec(s, k + 1, 0)] if k != 3 else 7
                out[i] = (nxt << 8) | (k << 6) | (cin << 3) | cout
    return out


# ------------------------------------------------------------------------------------------------ top patterns
def serp_path():
    p = []
    for c in range(8):
        rows = range(7, -1, -1) if c % 2 == 0 else range(8)
        for r in rows:
            p.append((c, r))
    return p


def thicken_cycle(tree_edges, n=4):
    adj = {}

    def link(a, b):
        adj.setdefault(a, set()).add(b)
        adj.setdefault(b, set()).add(a)

    def unlink(a, b):
        adj[a].discard(b)
        adj[b].discard(a)
    for X in range(n):
        for Y in range(n):
            c = [(2 * X, 2 * Y), (2 * X + 1, 2 * Y), (2 * X + 1, 2 * Y + 1), (2 * X, 2 * Y + 1)]
            for i in range(4):
                link(c[i], c[(i + 1) % 4])
    for (A, B) in tree_edges:
        (X0, Y0), (X1, Y1) = sorted([A, B])
        if Y0 == Y1:
            a1, a2 = (2 * X0 + 1, 2 * Y0), (2 * X0 + 1, 2 * Y0 + 1)
            b1, b2 = (2 * X1, 2 * Y0), (2 * X1, 2 * Y0 + 1)
        else:
            a1, a2 = (2 * X0, 2 * Y0 + 1), (2 * X0 + 1, 2 * Y0 + 1)
            b1, b2 = (2 * X0, 2 * Y1), (2 * X0 + 1, 2 * Y1)
        unlink(a1, a2)
        unlink(b1, b2)
        link(a1, b1)
        link(a2, b2)
    start = (0, 2 * n - 1)
    path = [start]
    prev, cur = None, start
    while True:
        nb = sorted(v for v in adj[cur] if v != prev)
        nxt = nb[0]
        if nxt == start:
            break
        path.append(nxt)
        prev, cur = cur, nxt
    assert len(path) == 4 * n * n
    return path


def spiral_cycle():
    sp = [(0, 3), (0, 2), (0, 1), (0, 0), (1, 0), (2, 0), (3, 0), (3, 1), (3, 2), (3, 3), (2, 3), (1, 3), (1, 2),
          (1, 1), (2, 1), (2, 2)]
    cyc = thicken_cycle(list(zip(sp[:-1], sp[1:])))
    if cyc[1] != (0, 6):
        cyc = [cyc[0]] + cyc[1:][::-1]
    return cyc


def block_table(path, cyclic):
    """per y-up block (bx, by): (K, g, sin dir2, sout dir2)"""
    N = 8
    up = [(x, N - 1 - y) for (x, y) in path]
    L = len(up)
    for ent0 in ((0, 0), (1, 0), (0, 1), (1, 1)) if cyclic else ((0, 0),):
        ent = ent0
        out = {}
        ok = True
        for i, (bx, by) in enumerate(up):
            nxt = up[(i + 1) % L] if cyclic else (up[i + 1] if i + 1 < L else (bx + 1, by))
            prv = up[(i - 1) % L] if cyclic else (up[i - 1] if i > 0 else (bx - 1, by))
            dv = (nxt[0] - bx, nxt[1] - by)
            cand = []
            for cx in (0, 1):
                for cy in (0, 1):
                    on = (dv[0] == 1 and cx == 1) or (dv[0] == -1 and cx == 0) or (dv[1] == 1 and cy == 1) or \
                         (dv[1] == -1 and cy == 0)
                    if on and abs(cx - ent[0]) + abs(cy - ent[1]) == 1:
                        cand.append((cx, cy))
            if len(cand) != 1:
                ok = False
                break
            ext = cand[0]
            gs = [gi for gi in range(8) if g_quad(gi, (0, 0)) == ent and g_quad(gi, (1, 0)) == ext]
            out[(bx, by)] = (i, gs[0], DIR2[(prv[0] - bx, prv[1] - by)], DIR2[dv])
            ent = (1 - ext[0], ext[1]) if dv[0] != 0 else (ext[0], 1 - ext[1])
        if ok and (not cyclic or ent == ent0):
            return out
    raise ValueError('no consistent corner assignment')


def tt3_table():
    """32 entries: index (g << 2) | (x << 1) | y -> next g (3) k (2) din (2) dout (2)"""
    out = []
    for g in range(8):
        for x in (0, 1):
            for y in (0, 1):
                e = tt_table()[(g << 2) | (x << 1) | y]
                ns, k, ci, co = e >> 8, (e >> 6) & 3, (e >> 3) & 7, e & 7
                out.append(((ns & 7) << 6) | (k << 4) | ((ci & 3) << 2) | (co & 3))
    return out


def moore_top():
    """the Moore curve's levels 1 .. 3 as an 8 x 8 block path (screen coords, y down)"""
    # walk the order-3 Moore curve with the transducer tables
    cells = {}
    for X in range(8):
        for Y in range(8):
            s = 8
            d = 0
            for j in range(3):
                xb, yb = (X >> (2 - j)) & 1, (Y >> (2 - j)) & 1
                e = tt_table()[(s << 2) | (xb << 1) | yb]
                d = d * 4 + ((e >> 6) & 3)
                s = e >> 8
            cells[d] = (X, 7 - Y)
    return [cells[i] for i in range(64)]


def hilbert_top():
    cells = {}
    for X in range(8):
        for Y in range(8):
            s = 0
            d = 0
            for j in range(3):
                xb, yb = (X >> (2 - j)) & 1, (Y >> (2 - j)) & 1
                e = tt_table()[(s << 2) | (xb << 1) | yb]
                d = d * 4 + ((e >> 6) & 3)
                s = e >> 8
            cells[d] = (X, 7 - Y)
    return [cells[i] for i in range(64)]


TOPS = [block_table(serp_path(), False), block_table(spiral_cycle(), True), block_table(moore_top(), True),
        block_table(hilbert_top(), False)]


def top_table():
    out = [0] * 256
    for p in range(4):
        for bx in range(8):
            for by in range(8):
                K, g, si, so = TOPS[p][(bx, by)]
                out[(p << 6) | (bx << 3) | by] = (K << 10) | (g << 7) | (si << 5) | (so << 3)
    return out


# ------------------------------------------------------------------------------------------------ bottom patterns
SERP4 = [(c, (y if c % 2 == 0 else 3 - y)) for c in range(4) for y in range(4)]
RING4 = [(0, 0), (0, 1), (0, 2), (0, 3), (1, 3), (2, 3), (3, 3), (3, 2), (3, 1), (2, 1), (2, 2), (1, 2), (1, 1),
         (1, 0), (2, 0), (3, 0)]
KEY4 = [(0, 0), (0, 1), (0, 2), (0, 3), (1, 3), (2, 3), (3, 3), (3, 2), (2, 2), (1, 2), (1, 1), (1, 0), (2, 0),
        (2, 1), (3, 1), (3, 0)]
BPATS = [SERP4, RING4, KEY4]


def pat_table():
    out = [0] * 64
    for p, pat in enumerate(BPATS):
        idx = {c: i for i, c in enumerate(pat)}
        for (cx, cy), K in idx.items():
            prv = pat[max(K - 1, 0)]
            nxt = pat[min(K + 1, 15)]
            pd = DIR2.get((prv[0] - cx, prv[1] - cy), 0)
            nd = DIR2.get((nxt[0] - cx, nxt[1] - cy), 0)
            out[(p << 4) | (cx << 2) | cy] = (K << 6) | (pd << 4) | (nd << 2) | ((K == 0) << 1) | (K == 15)
    return out


def canon(gi, lx, ly):
    """canonical (block-frame) 2-bit coordinates of actual local cell (lx, ly) in a block of transform gi"""
    inv = g_inv(gi)
    v = g_apply(inv, (2 * lx - 3, 2 * ly - 3))
    return ((v[0] + 3) // 2, (v[1] + 3) // 2)


def dir_fwd(gi, d):
    """canonical dir2 -> actual dir2 under transform gi"""
    return DIR2[g_apply(gi, VEC2[d])]


def bot_table():
    """512 entries: index (pat << 7) | (g << 4) | (lx << 2) | ly -> K (4) prev dir2 (2) next dir2 (2) first last
    (directions in the actual frame of a block in Hilbert state g)"""
    out = [0] * 512
    for p, pat in enumerate(BPATS):
        idx = {c: i for i, c in enumerate(pat)}
        for g in range(8):
            for lx in range(4):
                for ly in range(4):
                    cx, cy = canon(g, lx, ly)
                    K = idx[(cx, cy)]
                    prv, nxt = pat[max(K - 1, 0)], pat[min(K + 1, 15)]
                    pd = DIR2.get((prv[0] - cx, prv[1] - cy), 0)
                    nd = DIR2.get((nxt[0] - cx, nxt[1] - cy), 0)
                    out[(p << 7) | (g << 4) | (lx << 2) | ly] = (K << 6) | (dir_fwd(g, pd) << 4) | (dir_fwd(g, nd) << 2) | \
                        ((K == 0) << 1) | (K == 15)
    return out


# ------------------------------------------------------------------------------------------------ ROMs
def sqrt_rom():
    out = []
    for i in range(1024):
        if i < 512:
            r2 = (i + 0.5) * 2048.0
        else:
            r2 = (i - 512 + 0.5) * 128.0
        out.append(min(4095, int(round(math.sqrt(r2 / 2 ** 20) * 4096))))
    return out


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


def rgb_to_hw10f(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def prescale(yuv):
    y, u, v = yuv
    y2 = 64 + (y - 64) * 16.0 / 13.0
    return (int(round(min(940, max(64, y2)))), int(round(min(1000, max(24, u)))), int(round(min(1000, max(24, v)))))


def word(yuv):
    y, u, v = yuv
    return (y << 22) | (u << 12) | (v << 2)


def wrgb(rgb):
    return word(prescale(rgb_to_hw10f(rgb)))


def hsv(h, s, v):
    h = (h % 1.0) * 6
    i = int(math.floor(h)) % 6
    f = h - math.floor(h)
    p, q, t = v * (1 - s), v * (1 - s * f), v * (1 - s * (1 - f))
    return [(v, t, p), (q, v, p), (p, v, t), (p, q, v), (t, p, v), (v, p, q)][i]


def spectrum(u):
    c = hsv(u, 0.85, 1.0)
    y = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]
    f = (0.58 / max(y, 0.2)) ** 0.55
    return tuple(min(1.0, x * f) for x in c)


INK_A = (28, 36, 92)
INK_B = (196, 58, 30)
GROUND = (5, 7, 18)
PALE = (204, 209, 219)
PAPER = (226, 219, 202)


def unword(w):
    return (w >> 22) & 1023, (w >> 12) & 1023, (w >> 2) & 1023


def mkword(y, u, v, tag=0):
    return (y << 22) | (u << 12) | (v << 2) | tag


def pal_rom():
    """1024 x 32, the compose stage's palette side precomputed:
    0..255 Spectrum, 256..511 Spectrum at half level (wall corridors);
    512 + (var << 7) + (ink << 6) + x: Duotone ink (bit 0 = ink), var 0 plain, 1 a quarter tint over the paper
    (walls), 2 half tint (cells), 3 the dark ink (half toward black)"""
    spec = []
    for i in range(256):
        c = spectrum((i + 0.5) / 256.0)
        spec.append(wrgb(tuple(255 * x for x in c)))
    half = []
    for w in spec:
        y, u, v = unword(w)
        half.append(mkword(64 + ((y - 64) >> 1), 512 + ((u - 512) >> 1), 512 + ((v - 512) >> 1)))
    P = unword(wrgb(PAPER))
    duo = []
    for var in range(4):
        for ink in range(2):
            c = unword(wrgb(INK_A if ink == 0 else INK_B))
            if var == 0:
                t = c
            elif var == 1:
                t = tuple(P[i] + ((c[i] - P[i]) >> 2) for i in range(3))
            elif var == 2:
                t = tuple((P[i] + c[i]) >> 1 for i in range(3))
            else:
                t = ((64 + c[0]) >> 1, (512 + c[1]) >> 1, (512 + c[2]) >> 1)
            duo += [mkword(t[0], t[1], t[2], ink)] * 64
    return spec + half + duo


def dark_words():
    return [pal_rom()[512 + (3 << 7) + (ink << 6)] for ink in range(2)]


def sincos_rom():
    """256 x 16: entries 0..127 = round(32767 cos(t)), 128..255 = round(32767 sin(t)), t = (i + 0.5) / 128 x 45 deg"""
    out = []
    for f in (math.cos, math.sin):
        for i in range(128):
            out.append(int(round(32767 * f((i + 0.5) / 128.0 * math.pi / 4))))
    return out


def comet_rom():
    out = []
    for x in range(256):
        c = math.exp(-(255 - x) / 72.0)
        c8 = min(255, int(round(255 * c)))
        out.append((c8 << 8) | min(255, int(round(255 * c * c))))
    return out



def vhd_func(name, inw, outw, vals, comment):
    lines = ["    -- %s" % comment,
             "    function %s(i : unsigned(%d downto 0)) return unsigned;" % (name, inw - 1)]
    body = ["    function %s(i : unsigned(%d downto 0)) return unsigned is" % (name, inw - 1),
            "        variable r : unsigned(%d downto 0);" % (outw - 1),
            "    begin",
            "        case to_integer(i) is"]
    for k, v in enumerate(vals):
        body.append('            when %d => r := "%s";' % (k, format(v, '0%db' % outw)))
    body += ['            when others => r := (others => \'0\');', "        end case;", "        return r;", "    end function;"]
    return "\n".join(lines), "\n".join(body)


def canon_func_vals():
    out = []
    for i in range(128):
        g, lx, ly = i >> 4, (i >> 2) & 3, i & 3
        cx, cy = canon(g, lx, ly)
        out.append((cx << 2) | cy)
    return out


def fwd_func_vals():
    return [dir_fwd(i >> 2, i & 3) for i in range(32)]

# ------------------------------------------------------------------------------------------------ VHDL
def vhd_table(name, depth, width, vals):
    lines = ["    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (name.lower(), depth - 1, width - 1),
             "    constant %s : t_%s := (" % (name, name.lower())]
    if width % 4 == 0:
        items = ['x"%0*X"' % (width // 4, v) for v in vals]
    else:
        items = ['"%s"' % format(v, '0%db' % width) for v in vals]
    per = 16 if width % 4 == 0 else 8
    for i in range(0, len(items), per):
        lines.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    funcs = [vhd_func("f_tt3", 5, 9, tt3_table(), "transducer: g(3) x y -> next g(3) k(2) dir in(2) dir out(2)")]
    parts = ["-- Generated by hilbert.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package hilbert_pkg is",
             vhd_table("C_HB_TOP", 256, 16, top_table()),
             vhd_table("C_HB_BOT", 512, 16, bot_table()),
             vhd_table("C_HB_EXP2", 256, 16, exp2_rom()),
             vhd_table("C_HB_PAL", 1024, 32, pal_rom()),
             vhd_table("C_HB_CMT", 256, 16, comet_rom()),
             '    constant C_HB_GROUND : std_logic_vector(31 downto 0) := x"%08X";' % wrgb(GROUND),
             '    constant C_HB_PALE : std_logic_vector(31 downto 0) := x"%08X";' % wrgb(PALE),
             '    constant C_HB_PAPER : std_logic_vector(31 downto 0) := x"%08X";' % wrgb(PAPER),
             '    constant C_HB_DARKA : std_logic_vector(31 downto 0) := x"%08X";' % dark_words()[0],
             '    constant C_HB_DARKB : std_logic_vector(31 downto 0) := x"%08X";' % dark_words()[1]]
    parts += [f[0] for f in funcs]
    parts += ["end package hilbert_pkg;", "", "package body hilbert_pkg is"]
    parts += [f[1] for f in funcs]
    parts += ["end package body hilbert_pkg;", ""]
    with open(os.path.join(HERE, "hilbert_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
