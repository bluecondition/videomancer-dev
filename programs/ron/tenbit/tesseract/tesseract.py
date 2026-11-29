#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
TESSERACT v0.1.0 - build hook.  Writes tesseract_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).  The integer model (.tenbit_work/rb_tesseract/imodel.py) imports the same tables.

Package contents:
  C_TS_SIN   256 x 16   quarter-wave sine, Q1.15 (entry 256 = 32767 implied)
  C_TS_VROM  256 x 32   the eight solids' vertices {x, y, z, w} as signed bytes (127 = 1.0) on the unit 3-sphere
  C_TS_EROM  512 x 16   the edges {parity-class mask (2), a (6), b (6), 00} (vertex indices local to the solid)
  C_TS_PAL   256 x 32   additive line light {dY, U, V, 00}: address {palette, depth (2), code (4), 0}
  mode tables, profile / glow tables, the depth-weight tables, ground colours (constants)
Colours are in the hardware convention (U register = Cr, V register = Cb).
"""
import math
import os
from itertools import product, combinations

HERE = os.path.dirname(os.path.abspath(__file__))
MODES = ['Tesseract', '5-Cell', '16-Cell', '24-Cell', 'Duo 3x8', 'Duo 6x6', 'Torus', 'Nested']
MSCALE = [128, 141, 128, 128, 128, 128, 128, 128]          # per-mode size, Q1.7


# ------------------------------------------------------------------------------------------- solids
def _norm(p):
    n = math.sqrt(sum(c * c for c in p))
    return [c / n for c in p]


def _dist(p, q):
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(p, q)))


def _tesseract(r=1.0):
    v = [[c * 0.5 * r for c in s] for s in product([-1, 1], repeat=4)]
    e = [(i, j) for i, j in combinations(range(16), 2) if sum(1 for a, b in zip(v[i], v[j]) if a != b) == 1]
    return v, e


def _simplex():
    # 5 points of R^5 minus their centroid, expressed in an orthonormal basis of their 4-D span
    pts = [[(1.0 if k == i else 0.0) - 0.2 for k in range(5)] for i in range(5)]
    basis = []
    for p in pts[:4]:
        w = p[:]
        for b in basis:
            d = sum(x * y for x, y in zip(w, b))
            w = [x - d * y for x, y in zip(w, b)]
        basis.append(_norm(w))
    v = [_norm([sum(x * y for x, y in zip(p, b)) for b in basis]) for p in pts]
    return v, list(combinations(range(5), 2))


def _16cell(r=1.0):
    v = []
    for i in range(4):
        for s in (1, -1):
            p = [0.0] * 4; p[i] = s * r; v.append(p)
    e = [(i, j) for i, j in combinations(range(8), 2) if any(abs(a + b) > 1e-9 for a, b in zip(v[i], v[j]))]
    return v, e


def _24cell():
    v = []
    for i, j in combinations(range(4), 2):
        for si, sj in product([-1, 1], repeat=2):
            p = [0.0] * 4; p[i] = si / math.sqrt(2); p[j] = sj / math.sqrt(2); v.append(p)
    e = [(i, j) for i, j in combinations(range(24), 2) if abs(_dist(v[i], v[j]) - 1) < 1e-6]
    return v, e


def _duo(p, q):
    v = []
    for i in range(p):
        for j in range(q):
            a = 2 * math.pi * i / p; b = 2 * math.pi * j / q
            v.append([math.cos(a) / math.sqrt(2), math.sin(a) / math.sqrt(2),
                      math.cos(b) / math.sqrt(2), math.sin(b) / math.sqrt(2)])
    e = []
    for i in range(p):
        for j in range(q):
            k = i * q + j
            e.append((k, ((i + 1) % p) * q + j))
            e.append((k, i * q + (j + 1) % q))
    return v, e


def _nested():
    a, ea = _16cell(1.0)
    b, eb = _tesseract(0.62)
    return a + b, list(ea) + [(i + 8, j + 8) for i, j in eb]


def solid(m):
    return [_tesseract, _simplex, _16cell, _24cell, lambda: _duo(3, 8), lambda: _duo(6, 6),
            lambda: _duo(8, 8), _nested][m]()


def _argmax_abs(p):
    return max(range(4), key=lambda i: abs(p[i]))


def _cycles(nv, e):
    adj = [[] for _ in range(nv)]
    for k, (i, j) in enumerate(e):
        adj[i].append((j, k)); adj[j].append((i, k))
    used = [False] * len(e)
    out = []
    for k0 in range(len(e)):
        if used[k0]:
            continue
        i0, j0 = e[k0]
        cyc = [k0]; used[k0] = True; cur = j0
        while cur != i0:
            for (n, k) in adj[cur]:
                if not used[k]:
                    used[k] = True; cyc.append(k); cur = n; break
            else:
                raise RuntimeError('not an even graph')
        out.append(cyc)
    return out


def masks(m):
    """2-bit parity-class mask per edge: for each bit, the edges with that bit set form an even subgraph (every
    vertex has even degree in it), so the even-odd parity of each bit along a row is seam-free."""
    v, e = solid(m)
    mk = [0] * len(e)
    pair = {(0, 1): 1, (2, 3): 1, (0, 2): 2, (1, 3): 2}
    if m == 0:
        for k, (i, j) in enumerate(e):
            ax = _argmax_abs([a - b for a, b in zip(v[i], v[j])])
            mk[k] = 1 if ax < 2 else 2
    elif m in (4, 5, 6):
        for k in range(len(e)):
            mk[k] = 1 if k % 2 == 0 else 2
    elif m == 2:
        for k, (i, j) in enumerate(e):
            mk[k] = pair.get(tuple(sorted((_argmax_abs(v[i]), _argmax_abs(v[j])))), 3)
    elif m == 7:
        for k, (i, j) in enumerate(e):
            if i < 8:
                mk[k] = pair.get(tuple(sorted((_argmax_abs(v[i]), _argmax_abs(v[j])))), 3)
            else:
                ax = _argmax_abs([a - b for a, b in zip(v[i], v[j])])
                mk[k] = 2 if ax < 2 else 1
    else:
        for c, cyc in enumerate(_cycles(len(v), e)):
            for k in cyc:
                mk[k] = [1, 2, 3][c % 3]
    for b in (1, 2):
        deg = [0] * len(v)
        for k, (i, j) in enumerate(e):
            if mk[k] & b:
                deg[i] += 1; deg[j] += 1
        assert all(d % 2 == 0 for d in deg), (m, b)
    return mk


# ------------------------------------------------------------------------------------------- ROMs
def sin_rom():
    return [int(round(32767 * math.sin(math.pi / 2 * i / 256))) for i in range(256)]


def vertex_rom():
    words = []; vbase = []; nv = []
    for m in range(8):
        v, e = solid(m)
        vbase.append(len(words)); nv.append(len(v))
        for p in v:
            q = [max(-127, min(127, int(round(c * 127)))) & 0xFF for c in p]
            words.append((q[0] << 24) | (q[1] << 16) | (q[2] << 8) | q[3])
    assert len(words) <= 256
    return words + [0] * (256 - len(words)), vbase, nv


def edge_rom():
    words = []; ebase = []; ne = []
    for m in range(8):
        v, e = solid(m)
        mk = masks(m)
        ebase.append(len(words)); ne.append(len(e))
        for (i, j), k in zip(e, mk):
            words.append((k << 14) | (i << 8) | (j << 2))
    assert len(words) <= 512
    return words + [0] * (512 - len(words)), ebase, ne


# per-edge glow-radius weight by the edge's mean W depth (Depth cue): w = 0.45 + 1.1 dm / 7, Q1.7, and 16384 / w
WTAB = [int(round(128 * (0.45 + 1.1 * d / 7))) for d in range(8)]
WINV = [int(round(16384 / w)) for w in WTAB]

# profiles: u = distance in quarter units (16 units = the edge's glow radius), 0..63 -> intensity code 0..15
VEC_RC = 10          # core radius 2.5 units = 0.16 of the glow radius
BLU_RC = 13          # Blueprint: a wider pale rail with a dark centre line


def glow_tab(pal):
    t = []
    for u in range(64):
        x = u / 64.0
        g = 7.0 * (1 - x) ** 2.2 if pal == 0 else 3.0 * max(0.0, 1 - x / 0.45)
        t.append(int(min(7, math.floor(g + 0.5))))
    return t


GLOW = [glow_tab(0), glow_tab(1)]


def core_code(u, pal, sh):
    """Core coverage code: 12 at the nominal edge, 15 inside, down to 8 outside; 0 beyond.  sh = AA class: the
    ramp is 4 >> sh codes per quarter unit (thin strokes get the widest ramp in units)."""
    rc = VEC_RC if pal == 0 else BLU_RC
    d = ((rc - u) * 4) >> sh
    c = 12 + d
    if c < 8:
        return 0
    c = min(c, 15)
    if pal == 1 and u < 4:
        c = min(c, 9)
    return c


def profile(u, pal, sh):
    return max(core_code(u, pal, sh), GLOW[pal][u])


# ------------------------------------------------------------------------------------------- colours
def rgb_to_hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (int(round(64 + y * 876)), int(round(512 + cr * 896)), int(round(512 + cb * 896)))


VEC_HUES = [(40, 70, 235), (0, 180, 240), (215, 235, 200), (255, 125, 30)]     # far .. near (depth 0..3)
BLU_HUES = [(165, 205, 255), (190, 220, 255), (215, 235, 255), (240, 248, 255)]


def palette():
    """{pal, dq, code, 0} -> {dY, U, V, 00}: additive line light (dY = luma above black, U/V = 512 + chroma).
    Luma depends only on the code (the depth dither must not show in luma)."""
    words = [0] * 256
    for pal in (0, 1):
        hues = VEC_HUES if pal == 0 else BLU_HUES
        mid = hues[1] if pal == 0 else hues[2]
        for dq in range(4):
            col = hues[dq]
            for code in range(16):
                gp = min(code, 7) / 7.0
                core = max(0, code - 7) / 8.0
                lc = [c * 0.45 * gp for c in col]
                lc = [a + (c * 0.5 + 127.5 - a) * core for a, c in zip(lc, col)]
                lm = [c * 0.45 * gp for c in mid]
                lm = [a + (c * 0.5 + 127.5 - a) * core for a, c in zip(lm, mid)]
                y = rgb_to_hw10(lm)[0]; _, u, v = rgb_to_hw10(lc)
                dy = max(0, y - 64) if code else 0
                if code == 0:
                    u = v = 512
                w = (dy << 22) | (u << 12) | (v << 2)
                words[(pal << 7) | (dq << 5) | (code << 1)] = w
                words[(pal << 7) | (dq << 5) | (code << 1) | 1] = w
    return words


# v3 line colours per palette: near (depth class 1), far (class 0), flat; drawn luma <= ~768 after 13/16
LINES = {0: [(255, 196, 120), (60, 190, 255), (200, 235, 245)],
         1: [(245, 250, 255), (150, 200, 255), (225, 240, 255)]}


def line_colours(pal):
    out = []
    for c in LINES[pal]:
        y, u, v = rgb_to_hw10(c)
        out += [min(y, 900), u, v]
    return out


def grounds():
    """Per palette: base ground, radial-glow tint (at level 16), camera tint (at 256), three fill tints (deltas)
    for S8 Depth (warm / cool, by parity class) and three for S8 Flat (one hue at three levels)."""
    out = {}
    for pal, base, glow, cam, fills, flats in (
            (0, (2, 3, 8), (6, 14, 34), (150, 175, 200), [(0, 70, 95), (110, 40, 10), (70, 20, 110)],
             [(28, 44, 54), (52, 78, 92), (84, 120, 138)]),
            (1, (14, 34, 125), (10, 28, 60), (110, 150, 235), [(45, 95, 210), (25, 30, 120), (80, 150, 235)],
             [(48, 68, 140), (84, 104, 170), (124, 144, 200)])):
        b = rgb_to_hw10(base)
        g = [rgb_to_hw10([x + y for x, y in zip(base, glow)])[i] - b[i] for i in range(3)]
        c = [rgb_to_hw10([x + y for x, y in zip(base, cam)])[i] - b[i] for i in range(3)]
        f = [[rgb_to_hw10(fc)[i] - b[i] for i in range(3)] for fc in fills]
        ff = [[rgb_to_hw10(fc)[i] - b[i] for i in range(3)] for fc in flats]
        out[pal] = dict(base=b, glow=g, cam=c, fill=f, fillf=ff)
    return out


# ------------------------------------------------------------------------------------------- package
def _arr(name, typ, rng, vals, width):
    s = f'    constant {name} : {typ} := (\n'
    per = 8 if width > 16 else 12
    items = [f'x"{v:0{(width + 3) // 4}X}"' for v in vals]
    rows = [', '.join(items[i:i + per]) for i in range(0, len(items), per)]
    return s + ',\n'.join('        ' + r for r in rows) + ');\n'


def write_pkg():
    sn = sin_rom(); vr, vb, nv = vertex_rom(); er, eb, ne = edge_rom(); pl = palette(); gr = grounds()
    L = ['-- Generated by tesseract.py -- do not edit.',
         'library ieee;', 'use ieee.std_logic_1164.all;', 'use ieee.numeric_std.all;', '',
         'package tesseract_pkg is',
         '    type t_ts_r16 is array (natural range <>) of std_logic_vector(15 downto 0);',
         '    type t_ts_r32 is array (natural range <>) of std_logic_vector(31 downto 0);',
         '    type t_ts_int is array (natural range <>) of integer;']
    s = '\n'.join(L) + '\n'
    s += _arr('C_TS_SIN', 't_ts_r16(0 to 255)', 256, sn, 16)
    s += _arr('C_TS_VROM', 't_ts_r32(0 to 255)', 256, vr, 32)
    s += _arr('C_TS_EROM', 't_ts_r16(0 to 511)', 512, er, 16)
    s += _arr('C_TS_PAL', 't_ts_r32(0 to 255)', 256, pl, 32)
    def ints(name, vals):
        return f'    constant {name} : t_ts_int(0 to {len(vals) - 1}) := ({", ".join(str(x) for x in vals)});\n'
    s += ints('C_TS_VBASE', vb) + ints('C_TS_NV', nv) + ints('C_TS_EBASE', eb) + ints('C_TS_NE', ne)
    s += ints('C_TS_MSCALE', MSCALE) + ints('C_TS_WTAB', WTAB) + ints('C_TS_WINV', WINV)
    s += ints('C_TS_GLOW0', GLOW[0]) + ints('C_TS_GLOW1', GLOW[1])
    for pal in (0, 1):
        g = gr[pal]
        s += ints(f'C_TS_GB{pal}', list(g['base'])) + ints(f'C_TS_GG{pal}', g['glow'])
        s += ints(f'C_TS_GC{pal}', g['cam'])
        s += ints(f'C_TS_GF{pal}', g['fill'][0] + g['fill'][1] + g['fill'][2] + g['fillf'][0] + g['fillf'][1] + g['fillf'][2])
    # ground + fill tint per (palette, S8, cell state): index ((blue * 2 + depth) * 4 + state) * 3 + channel
    gt = []
    for pal in (0, 1):
        g = gr[pal]
        for dep in (0, 1):
            for st in range(4):
                for ch in range(3):
                    t = 0 if st == 0 else (g['fill'] if dep else g['fillf'])[st - 1][ch]
                    gt.append(g['base'][ch] + t)
    s += ints('C_TS_GT', gt)
    s += ints('C_TS_RC', [VEC_RC, BLU_RC])
    s += ints('C_TS_LN0', line_colours(0)) + ints('C_TS_LN1', line_colours(1))
    s += 'end package tesseract_pkg;\n'
    with open(os.path.join(HERE, 'tesseract_pkg.vhd'), 'w') as f:
        f.write(s)


if __name__ == '__main__':
    write_pkg()
