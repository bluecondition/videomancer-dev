#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""ZOETROPE build hook: generates zoetrope_pkg.vhd (the figure run tables, the colour tables and the small ROMs).

The eight printed toys are signed-distance layers (from the concept prototype); the run-table encoder turns them
into the RTL's row words.

Cell coordinates: u along the rotation (0 .. 1), v from the hub outward (0 .. 1).  Each figure(u, v, ph) returns its
layers in paint order as (signed distance, ink key); ph = pose phase 0 .. 1.  Scenery that repeats along the ring
(the ball ring's bunting, the runner's track) is drawn procedurally by the RTL, not stored.

Row table: 16 rows at v = j / 15; per row three slots (s, e) in 1/64 cell plus the slot layers (a 4-bit index into a
16-entry pattern table).  The RTL reads rows j and j + 1 and interpolates each slot's ends, so a slot is a strand of
runs carried from row to row; s > e is an empty placeholder whose (negative) width sets where a cap ends.
"""
import math
import os
import sys

# The builder runs hooks under the OSS CAD Suite python, which has no numpy.  Re-run under an interpreter that has it
# (the image tester's venv); with none available, keep the zoetrope_pkg.vhd that sits beside this file.
try:
    import numpy as np
except ImportError:
    _HERE = os.path.dirname(os.path.realpath(__file__))
    _VENV = os.path.normpath(os.path.join(_HERE, "..", "..", "..", "..", "videomancer-sdk", "tools",
                                          "vhdl-image-tester", ".venv", "bin", "python"))
    if os.path.exists(_VENV) and "ZOETROPE_HOOK_REEXEC" not in os.environ and __name__ == "__main__":
        env = {k: v for k, v in os.environ.items()
               if k not in ("PYTHONHOME", "PYTHONPATH", "PYTHONSTARTUP", "PYTHONNOUSERSITE", "PYTHONEXECUTABLE",
                            "VIRTUAL_ENV")}
        env["ZOETROPE_HOOK_REEXEC"] = "1"
        os.execve(_VENV, [_VENV, os.path.abspath(__file__)], env)
    if __name__ == "__main__" and os.path.exists(os.path.join(_HERE, "zoetrope_pkg.vhd")):
        print("numpy unavailable: keeping the existing zoetrope_pkg.vhd")
        sys.exit(0)
    raise

TAU = 2 * np.pi
ROWS = 16
SLOTS = 3
UB = 64                      # run end units per cell


def sd_seg(u, v, ax, ay, bx, by, t):
    pax, pay = u - ax, v - ay
    bax, bay = bx - ax, by - ay
    h = np.clip((pax * bax + pay * bay) / (bax * bax + bay * bay + 1e-9), 0, 1)
    return np.hypot(pax - bax * h, pay - bay * h) - t


def sd_disc(u, v, cx, cy, r):
    return np.hypot(u - cx, v - cy) - r


def sd_ell(u, v, cx, cy, rx, ry):
    x, y = (u - cx) / rx, (v - cy) / ry
    k = np.hypot(x, y)
    g = np.hypot(x / rx, y / ry) / np.maximum(k, 1e-6)
    return np.where(k < 0.3, -np.minimum(rx, ry) * (1 - k), (k - 1) / np.maximum(g, 1e-6))


def sd_box(u, v, cx, cy, hx, hy, ang=0.0):
    c, s = np.cos(ang), np.sin(ang)
    x = (u - cx) * c + (v - cy) * s
    y = -(u - cx) * s + (v - cy) * c
    qx, qy = np.abs(x) - hx, np.abs(y) - hy
    return np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0)


def sd_star(u, v, cx, cy, r, n, m, rot):
    x, y = u - cx, v - cy
    c, s = np.cos(rot), np.sin(rot)
    x, y = x * c + y * s, -x * s + y * c
    an, en = np.pi / n, np.pi / m
    acx, acy, ecx, ecy = np.cos(an), np.sin(an), np.cos(en), np.sin(en)
    bn = np.mod(np.arctan2(x, y), 2 * an) - an
    ln = np.hypot(x, y)
    px, py = ln * np.cos(bn) - r * acx, ln * np.abs(np.sin(bn)) - r * acy
    k = np.clip(-(px * ecx + py * ecy), 0, r * acy / ecy)
    px, py = px + ecx * k, py + ecy * k
    return np.hypot(px, py) * np.sign(px)


def tri(p):
    return 1 - np.abs(2 * np.mod(p, 1.0) - 1)


# ---------------------------------------------------------------- the eight toys
def fig_runner(u, v, ph):
    t = TAU * ph
    bob = 0.03 * np.abs(np.sin(t))
    hx0, hy0 = 0.45, 0.475 + bob
    sx, sy = hx0 + 0.09, hy0 + 0.245
    limbs = sd_disc(u, v, sx + 0.05, sy + 0.13, 0.09)
    for k in (0, 1):
        tk = t + k * np.pi
        a = np.deg2rad(44) * np.sin(tk)
        b = np.deg2rad(70) * (0.5 - 0.5 * np.cos(tk - 1.0))
        kx, ky = hx0 + 0.2 * np.sin(a), hy0 - 0.2 * np.cos(a)
        fx, fy = kx + 0.21 * np.sin(a - b), ky - 0.21 * np.cos(a - b)
        limbs = np.minimum(limbs, sd_seg(u, v, hx0, hy0, kx, ky, 0.047))
        limbs = np.minimum(limbs, sd_seg(u, v, kx, ky, fx, fy, 0.040))
        limbs = np.minimum(limbs, sd_seg(u, v, fx, fy, fx + 0.065, fy - 0.005, 0.032))
        ua = np.deg2rad(46) * np.sin(tk + np.pi)
        ex, ey = sx + 0.125 * np.sin(ua), sy - 0.125 * np.cos(ua)
        fa = ua + np.deg2rad(78)
        gx, gy = ex + 0.115 * np.sin(fa), ey - 0.115 * np.cos(fa)
        limbs = np.minimum(limbs, sd_seg(u, v, sx, sy, ex, ey, 0.035))
        limbs = np.minimum(limbs, sd_seg(u, v, ex, ey, gx, gy, 0.030))
    torso = sd_seg(u, v, hx0, hy0 + 0.01, sx, sy, 0.066)
    return [(limbs, "k"), (torso, "a")]


def fig_ball(u, v, ph):
    h = 4 * ph * (1 - ph)
    r = 0.19
    sq = np.clip(h / 0.14, 0, 1)
    ry = r * (0.66 + 0.34 * sq)
    rx = r * r / ry
    cy = 0.07 + ry + 0.43 * h
    ball = sd_ell(u, v, 0.5, cy, rx, ry)
    band = np.maximum(ball, np.abs(v - cy) - 0.33 * ry)
    shadow = sd_ell(u, v, 0.5, 0.055, 0.23 * (1 - 0.5 * h), 0.034)
    return [(shadow, "k"), (ball, "a"), (band, "c")]


def fig_bird(u, v, ph):
    t = TAU * ph
    w = np.deg2rad(50) * np.sin(t)
    cy = 0.47 - 0.075 * np.sin(t)
    d = sd_ell(u, v, 0.5, cy, 0.055, 0.095)
    d = np.minimum(d, sd_disc(u, v, 0.5, cy + 0.12, 0.05))
    for sg in (-1, 1):
        ex, ey = 0.5 + sg * 0.2 * np.cos(w), cy + 0.2 * np.sin(w)
        w2 = 0.3 * w - np.deg2rad(10)
        tx, ty = ex + sg * 0.21 * np.cos(w2), ey + 0.21 * np.sin(w2)
        d = np.minimum(d, sd_seg(u, v, 0.5, cy, ex, ey, 0.045))
        d = np.minimum(d, sd_seg(u, v, ex, ey, tx, ty, 0.035))
    cloud = np.minimum(sd_disc(u, v, 0.80, 0.885, 0.05), sd_disc(u, v, 0.87, 0.90, 0.065))
    cloud = np.minimum(cloud, sd_disc(u, v, 0.93, 0.88, 0.045))
    cloud = np.minimum(cloud, sd_box(u, v, 0.865, 0.855, 0.10, 0.025))
    return [(cloud, "e"), (d, "a")]


def fig_moon(u, v, ph):
    R = 0.34
    x, y = u - 0.5, v - 0.5
    disc = np.hypot(x, y) - R
    c = np.cos(TAU * ph)
    edge = np.sqrt(np.maximum(R * R - y * y, 0))
    term = np.where(ph < 0.5, c * edge - x, x + c * edge)
    lit = np.maximum(disc + 0.03, term)
    dots = np.minimum(sd_disc(u, v, 0.10, 0.87, 0.04), sd_disc(u, v, 0.90, 0.13, 0.04))
    return [(dots, "k"), (disc, "d"), (lit, "a")]


def fig_star(u, v, ph):
    g = 0.5 - 0.5 * np.cos(TAU * ph)
    r = 0.2 + 0.2 * g
    d = sd_star(u, v, 0.5, 0.5, r, 5, 2.6, ph * TAU / 5)
    sp = np.minimum(sd_disc(u, v, 0.09, 0.11, 0.04), sd_disc(u, v, 0.91, 0.89, 0.04))
    return [(sp, "c"), (d, "a")]


def fig_pend(u, v, ph):
    al = np.deg2rad(31) * np.sin(TAU * ph)
    px, py = 0.5, 0.9
    bx, by = px + 0.6 * np.sin(al), py - 0.6 * np.cos(al)
    rod = np.minimum(sd_seg(u, v, px, py, bx, by, 0.026), sd_box(u, v, 0.5, 0.91, 0.2, 0.05))
    return [(rod, "k"), (sd_disc(u, v, bx, by, 0.135), "a")]


def fig_wheel(u, v, ph):
    """A dark wheel with a paper-coloured cross of spokes turning a quarter turn a cycle."""
    rot = 0.5 * np.pi * ph
    disc = sd_disc(u, v, 0.5, 0.5, 0.38)
    sp = np.minimum(sd_box(u, v, 0.5, 0.5, 0.30, 0.05, rot), sd_box(u, v, 0.5, 0.5, 0.05, 0.30, rot))
    return [(disc, "k"), (sp, "g")]


def fig_eye(u, v, ph):
    x, y = u - 0.5, v - 0.5
    o = 1 - 0.93 * np.exp(-((np.mod(ph + 0.5, 1.0) - 0.5) / 0.1) ** 2)
    f = np.abs(y) - o * 0.29 * (1 - (x / 0.43) ** 2)
    gx = 0.13 * np.sin(TAU * ph)
    iris = np.maximum(sd_disc(u, v, 0.5 + gx, 0.5, 0.16), f + 0.012)
    pupil = np.maximum(sd_disc(u, v, 0.5 + gx, 0.5, 0.075), f + 0.012)
    return [(f, "w"), (iris, "a"), (pupil, "p")]


TOYS = [fig_runner, fig_ball, fig_bird, fig_moon, fig_star, fig_pend, fig_wheel, fig_eye]
# per figure: the ink key of each stored layer (paint order), and the outline drawn round one layer by dilation
# (layer index, width in 1/1024 cell, ink) or None
LAYER_INKS = [("k", "a", "-"), ("k", "a", "c"), ("e", "a", "-"), ("k", "d", "a"), ("c", "a", "-"), ("k", "a", "-"),
              ("k", "g", "-"), ("w", "a", "p")]
OUTLINE = [None, None, None, None, (1, 36, "k"), None, None, (0, 46, "k")]
CYC = [2, 2, 2, 1, 2, 2, 2, 1]


# ---------------------------------------------------------------- run extraction
NU = 1024
_U = (np.arange(NU) + 0.5) / NU


def layer_masks(F, ph, v):
    """Masks (NU,) per stored layer at height v (outline layers are not stored)."""
    return [(d < 0) for d, key in F(_U, np.full(NU, v), ph)]


def runs_of(m):
    dd = np.diff(np.concatenate([[0], m.astype(np.int8), [0]]))
    st = np.where(dd == 1)[0]
    en = np.where(dd == -1)[0]
    return [(s / NU, e / NU) for s, e in zip(st, en)]


def row_v(j):
    return min(max(j / (ROWS - 1), 0.004), 0.996)


def merge_to(runs, n):
    """Merge the closest same-layer neighbours until at most n runs remain."""
    runs = sorted(runs, key=lambda r: (r[0], r[1]))
    while len(runs) > n:
        best = None
        for L in set(r[0] for r in runs):
            rl = sorted([r for r in runs if r[0] == L], key=lambda r: r[1])
            for a, b in zip(rl, rl[1:]):
                gap = b[1] - a[2]
                if best is None or gap < best[0]:
                    best = (gap, a, b)
        if best is None:        # all different layers: drop the narrowest
            runs.remove(min(runs, key=lambda r: r[2] - r[1]))
            continue
        _, a, b = best
        runs.remove(a); runs.remove(b)
        runs.append((a[0], min(a[1], b[1]), max(a[2], b[2])))
    return runs


def q6(x):
    return int(min(63, max(0, round(x * UB))))


def encode_pose(F, ph, thr=0.45, rev=False):
    """Returns ROWS rows; each row = list of SLOTS (layer, s6, e6) with s6 > e6 for placeholders."""
    rows_runs = []
    for j in range(ROWS):
        ms = layer_masks(F, ph, row_v(j))
        rr = []
        for L, m in enumerate(ms):
            rr += [(L, s, e) for s, e in runs_of(m)]
        rows_runs.append(merge_to(rr, SLOTS))

    def mid_score(L, a, b, v0, v1):
        """fraction of the lerped mid run (a -> b) that lies inside layer L at the mid height"""
        m = layer_masks(F, ph, 0.5 * (v0 + v1))[L]
        s, e = 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2])
        i0, i1 = int(max(0, s) * NU), int(min(1, e) * NU)
        if i1 <= i0:
            return 0.0
        return float(m[i0:i1].mean())

    def vanish(L, s, e, v0, v1):
        """fraction t (0 .. 1) from v0 toward v1 where the run [s, e] of layer L ends"""
        i0, i1 = int(s * NU), max(int(s * NU) + 1, int(e * NU))
        last = 0.0
        for k in range(1, 33):
            t = k / 33.0
            m = layer_masks(F, ph, v0 + (v1 - v0) * t)[L]
            if m[i0:i1].mean() > 0.25:
                last = t
            else:
                break
        return max(last, 0.03)

    def cap(L, s, e, t):
        """placeholder (s6 > e6) so that the run [s, e] lerped toward it vanishes at fraction t (0 .. 1).
        A cap vanishing at t spans the same area as a flat cut at t / 2: aim at the true end."""
        t = min(0.97, 2 * t)
        W = e - s
        wn = W * (1 - t) / max(t, 1e-3)
        c = 0.5 * (s + e)
        a, b = q6(c + 0.5 * wn), q6(c - 0.5 * wn)
        if a <= b:
            a, b = min(63, b + 1), b
        return (L, a, b)

    slots = [None] * SLOTS
    table = []
    for j in range(ROWS):
        cur = rows_runs[j]
        v0, v1 = row_v(j - 1) if j else 0, row_v(j)
        assign = [None] * SLOTS
        used = set()
        if j:
            pairs = []
            for i in range(SLOTS):
                if slots[i] is None:
                    continue
                for ri, r in enumerate(cur):
                    if r[0] != slots[i][0]:
                        continue
                    sc = mid_score(r[0], slots[i], r, v0, v1)
                    if sc > thr:
                        pairs.append((sc, i, ri))
            for sc, i, ri in sorted(pairs, reverse=True):
                if assign[i] is None and ri not in used:
                    assign[i] = ri
                    used.add(ri)
            # a run that merges two strands: the second strand may share it
            for sc, i, ri in sorted(pairs, reverse=True):
                if assign[i] is None:
                    assign[i] = ri
        for ri in range(len(cur)):
            if ri in used:
                continue
            free = [i for i in range(SLOTS) if assign[i] is None and slots[i] is None]
            free2 = [i for i in range(SLOTS) if assign[i] is None]
            if free:
                clean = [i for i in free if j < 2 or table[j - 2][i][1] > table[j - 2][i][2]]
                i = (clean or free)[-1 if rev else 0]
            elif free2:
                i = free2[0]
            else:
                L2, s, e = cur[ri]
                cand = [i for i in range(SLOTS) if cur[assign[i]][0] == L2]
                if cand:
                    i = min(cand, key=lambda i: abs(0.5 * (cur[assign[i]][1] + cur[assign[i]][2]) - 0.5 * (s + e)))
                    La, sa, ea = cur[assign[i]]
                    cur[assign[i]] = (La, min(sa, s), max(ea, e))
                used.add(ri)
                continue
            assign[i] = ri
            used.add(ri)
            if j > 0 and slots[i] is None:
                L2, s, e = cur[ri]
                table[j - 1][i] = cap(L2, s, e, vanish(L2, s, e, v1, v0))
        row = []
        for i in range(SLOTS):
            if assign[i] is not None:
                L, s, e = cur[assign[i]]
                row.append((L, q6(s), max(q6(s), q6(e))))
            elif slots[i] is not None and j > 0:
                L, s, e = slots[i]
                row.append(cap(L, s, e, vanish(L, s, e, v0, v1)))
            else:
                row.append((0, 40, 20))
        table.append(row)
        slots = [cur[assign[i]] if assign[i] is not None else None for i in range(SLOTS)]
    return table


def tab_paint(tab, S):
    """Top-layer index image (S x S, -1 = ground) of an encoded pose under the RTL's lerp rule."""
    yy, xx = np.mgrid[0:S, 0:S]
    u10 = ((xx + 0.5) / S * 1024).astype(np.int64)
    vf = np.minimum(4095, ((1 - (yy + 0.5) / S) * 4096).astype(np.int64)) * (ROWS - 1)
    j, t = vf >> 12, (vf >> 8) & 15
    out = np.full((S, S), -1)
    sdL = [np.full((S, S), 1 << 14) for _ in range(3)]
    T = np.array(tab)                                     # ROWS x SLOTS x 3
    for i in range(SLOTS):
        a, b = T[j, i], T[np.minimum(j + 1, ROWS - 1), i]
        S10 = a[..., 1] * 16 + (b[..., 1] - a[..., 1]) * t
        E10 = a[..., 2] * 16 + (b[..., 2] - a[..., 2]) * t
        L = np.where(a[..., 2] > a[..., 1], a[..., 0], b[..., 0])
        sd = np.maximum(S10 - u10, u10 - E10)
        for l in range(3):
            sdL[l] = np.where(L == l, np.minimum(sdL[l], sd), sdL[l])
    for l in range(3):
        out = np.where(sdL[l] < 0, l, out)
    return out


def sdf_paint(F, ph, S):
    yy, xx = np.mgrid[0:S, 0:S].astype(np.float64)
    u, v = (xx + 0.5) / S, 1 - (yy + 0.5) / S
    out = np.full((S, S), -1)
    for l, (d, key) in enumerate(F(u, v, ph)):
        out = np.where(d < 0, l, out)
    return out


def encode_best(F, ph, S=72):
    ref = sdf_paint(F, ph, S)
    best = None
    for thr in (0.45, 0.3, 0.6, 0.15):
        for rev in (False, True):
            tab = encode_pose(F, ph, thr, rev)
            err = int((tab_paint(tab, S) != ref).sum())
            if best is None or err < best[0]:
                best = (err, tab)
    return best[1]


def build_tables():
    """All 64 poses -> (rows[fig][pose][row] = [(L, s, e)] x 3)."""
    return [[encode_best(F, p / 8.0) for p in range(8)] for F in TOYS]


def patterns(tabs):
    """Collect the slot-layer triples; placeholders take whatever layer keeps the set small."""
    from collections import Counter
    cnt = Counter()
    for f in tabs:
        for p in f:
            for row in p:
                key = tuple(L if s <= e else None for (L, s, e) in row)
                cnt[key] += 1
    fixed = Counter()
    for key, n in cnt.items():
        if None not in key:
            fixed[key] += n
    pats = [k for k, _ in fixed.most_common()]
    for key, n in cnt.most_common():
        if None in key and not any(all(a is None or a == b for a, b in zip(key, P)) for P in pats):
            pats.append(tuple(0 if a is None else a for a in key))
    return pats


# ---------------------------------------------------------------- figure ROM words
LKEY = dict(g=0, k=1, a=2, c=3, d=4, p=5, e=6, w=7)
# per figure: the colour key of each stored layer (0 = ground), the layers that streak, the outline
FIG_KEYS = [[LKEY.get(c, 0) for c in ks] for ks in LAYER_INKS]
FIG_KEYS[0][2] = LKEY["c"]                      # the runner's track (procedural) paints as layer 2
STREAK_MASK = [0b111, 0b110, 0b110, 0b110, 0b110, 0b111, 0b111, 0b111]   # scenery layers do not streak


def pattern_index(pats, row):
    key = tuple(L if s <= e else None for (L, s, e) in row)
    for i, P in enumerate(pats):
        if all(a is None or a == b for a, b in zip(key, P)):
            return i
    raise ValueError(key)


def fig_rom():
    """Two banks (even / odd rows) of 512 words: pattern (39:36) | 3 x (s 6, e 6)."""
    tabs = build_tables()
    pats = patterns(tabs)
    assert len(pats) <= 16, len(pats)
    banks = [[0] * 512, [0] * 512]
    for F in range(8):
        for p in range(8):
            for j in range(ROWS):
                row = tabs[F][p][j]
                w = pattern_index(pats, row) << 36
                for i, (L, s, e) in enumerate(row):
                    w |= ((s & 63) << 6 | (e & 63)) << (12 * (2 - i))
                banks[j & 1][F * 64 + p * 8 + (j >> 1)] = w
    pw = [(P[0] << 4) | (P[1] << 2) | P[2] for P in pats] + [0] * (16 - len(pats))
    return banks, pw, tabs, pats


# ---------------------------------------------------------------- colour
def rgb_to_hw10(r, g, b):
    """rgb 0..1 -> (y10, u10 = Cr, v10 = Cb) BT.601, the hardware register convention."""
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return 64 + y * 876, 512 + cr * 896, 512 + cb * 896


def pal_word(rgb):
    """Y6 (15:10) | U5 (9:5) | V5 (4:0):  Y = 64 + 11 y6,  C = 512 + 28 (c5 - 16)."""
    y, u, v = rgb_to_hw10(*rgb)
    y6 = int(min(63, max(0, round((y - 64) / 11))))
    u5 = int(min(31, max(0, round((u - 512) / 28) + 16)))
    v5 = int(min(31, max(0, round((v - 512) / 28) + 16)))
    return (y6 << 10) | (u5 << 5) | v5


def pal_unpack(w):
    return 64 + 11 * (w >> 10), 512 + 28 * (((w >> 5) & 31) - 16), 512 + 28 * ((w & 31) - 16)


# hues: 0 dark neutrals, 1 light neutrals, 2 / 3 / 4 = the print roles A / B / C, 5 .. 7 = the extra K5 hues;
# shades: 0 main, 1 mid (lighter), 2 light, 3 deep
HUES = [
    [  # cream paper
        [(0.090, 0.078, 0.094), (0.050, 0.046, 0.058), (0.035, 0.030, 0.040), (0.020, 0.030, 0.130)],
        [(0.953, 0.906, 0.780), (0.953, 0.906, 0.780), (0.990, 0.960, 0.900), (0.700, 0.660, 0.560)],
        [(0.855, 0.224, 0.133), (0.940, 0.470, 0.180), (0.970, 0.700, 0.550), (0.450, 0.100, 0.080)],
        [(0.945, 0.690, 0.133), (0.970, 0.800, 0.400), (0.990, 0.900, 0.650), (0.550, 0.380, 0.060)],
        [(0.035, 0.455, 0.490), (0.300, 0.650, 0.620), (0.660, 0.820, 0.690), (0.010, 0.220, 0.250)],
        [(0.160, 0.330, 0.700), (0.400, 0.550, 0.850), (0.700, 0.780, 0.950), (0.060, 0.120, 0.350)],
        [(0.850, 0.300, 0.550), (0.930, 0.550, 0.720), (0.980, 0.780, 0.860), (0.420, 0.080, 0.250)],
        [(0.350, 0.600, 0.200), (0.580, 0.780, 0.420), (0.800, 0.900, 0.650), (0.150, 0.300, 0.080)],
    ],
    [  # night paper: fluorescent inks on dark paper
        [(0.035, 0.030, 0.055), (0.022, 0.020, 0.032), (0.020, 0.015, 0.030), (0.020, 0.030, 0.130)],
        [(0.970, 0.950, 0.920), (0.970, 0.950, 0.920), (0.990, 0.990, 0.990), (0.500, 0.480, 0.520)],
        [(1.000, 0.270, 0.500), (1.000, 0.550, 0.720), (1.000, 0.800, 0.880), (0.360, 0.040, 0.160)],
        [(1.000, 0.860, 0.200), (1.000, 0.930, 0.600), (1.000, 0.970, 0.820), (0.350, 0.280, 0.020)],
        [(0.120, 0.840, 0.930), (0.600, 0.930, 0.900), (0.000, 0.330, 0.390), (0.000, 0.200, 0.250)],
        [(0.450, 0.550, 1.000), (0.680, 0.740, 1.000), (0.850, 0.880, 1.000), (0.050, 0.080, 0.270)],
        [(0.750, 0.450, 1.000), (0.860, 0.700, 1.000), (0.940, 0.880, 1.000), (0.210, 0.070, 0.330)],
        [(0.500, 1.000, 0.400), (0.750, 1.000, 0.650), (0.900, 1.000, 0.850), (0.100, 0.300, 0.050)],
    ],
]
# K5: the hue each print role (A, B, C) takes, eight sets
INKSETS = [(2, 3, 4), (4, 2, 3), (3, 4, 2), (5, 3, 2), (6, 4, 3), (2, 7, 5), (7, 6, 4), (5, 6, 7)]

# zones: 0 .. 7 = ring k mod 8, 8 = rim, 9 = hub, 10 = table.  keys: 0 ground, 1 k, 2 a, 3 c, 4 d, 5 p, 6 e, 7 w,
# 8 / 9 / 10 = window tones 1 / 2 / 3, 11 = keyline, 12 = window tone 0 (ring zones; the table / rim edge elsewhere);
# rim: 1 slot, 2 mark; hub: 1 / 2 / 3 discs, 4 dots, 5 dot 0
KEYS = ["g", "k", "a", "c", "d", "p", "e", "w", "t1", "t2", "t3", "line"]
_C = dict(BLACK=(0, 0), TABLE=(0, 1), SLOT=(0, 2), NAVYDK=(0, 3), CREAM=(1, 0), WHITE=(1, 0),
          A=(2, 0), AMID=(2, 1), ALT=(2, 2), ADK=(2, 3), B=(3, 0), BMID=(3, 1), BLT=(3, 2),
          C=(4, 0), CMID=(4, 1), CLT=(4, 2), CDK=(4, 3), MID=(5, 3), VIO=(6, 3))
RINGS = [
    [  # cream: (ground, k, a, c, d, p, e, w, t1, t2, t3)
        ("BLACK", "CREAM", "A", "B", "CREAM", "BLACK", "B", "CREAM", "A", "B", "CREAM"),
        ("B", "BLACK", "A", "CREAM", "BLACK", "BLACK", "CREAM", "CREAM", "A", "BMID", "CREAM"),
        ("C", "BLACK", "CREAM", "B", "BLACK", "BLACK", "CMID", "CREAM", "CMID", "CLT", "CREAM"),
        ("CREAM", "BLACK", "B", "A", "BLACK", "BLACK", "B", "CREAM", "A", "B", "BLT"),
        ("A", "BLACK", "CREAM", "B", "BLACK", "BLACK", "B", "CREAM", "AMID", "B", "CREAM"),
        ("B", "BLACK", "C", "CREAM", "BLACK", "BLACK", "CREAM", "CREAM", "C", "CMID", "CREAM"),
        ("BLACK", "CREAM", "A", "B", "CREAM", "BLACK", "B", "CREAM", "A", "B", "CREAM"),
        ("CREAM", "BLACK", "C", "A", "BLACK", "BLACK", "B", "CREAM", "C", "CMID", "BLT"),
    ],
    [  # night
        ("BLACK", "WHITE", "A", "C", "WHITE", "BLACK", "C", "WHITE", "A", "B", "WHITE"),
        ("MID", "NAVYDK", "B", "A", "WHITE", "BLACK", "WHITE", "WHITE", "A", "B", "WHITE"),
        ("CDK", "WHITE", "WHITE", "B", "WHITE", "BLACK", "CLT", "WHITE", "C", "CMID", "WHITE"),
        ("VIO", "C", "B", "A", "NAVYDK", "BLACK", "B", "WHITE", "C", "CMID", "WHITE"),
        ("ADK", "BLACK", "B", "A", "WHITE", "BLACK", "B", "WHITE", "A", "B", "WHITE"),
        ("MID", "WHITE", "C", "WHITE", "WHITE", "BLACK", "WHITE", "WHITE", "B", "BLT", "WHITE"),
        ("BLACK", "WHITE", "A", "B", "WHITE", "BLACK", "B", "WHITE", "A", "B", "WHITE"),
        ("VIO", "BLACK", "C", "A", "WHITE", "BLACK", "B", "WHITE", "A", "AMID", "WHITE"),
    ],
]
OTHER = [  # (rim ground, slot, mark, rim edge) (hub ground, disc 1, 2, 3, dots, dot 0) (table) (keyline)
    (("CREAM", "SLOT", "A", "BLACK"), ("CREAM", "A", "BLACK", "CREAM", "BLACK", "A"), "TABLE", "BLACK"),
    (("VIO", "SLOT", "A", "C"), ("MID", "A", "WHITE", "BLACK", "WHITE", "A"), "TABLE", "BLACK"),
]


def id_rom():
    """paper (8) | zone (7:4) | key (3:0) -> hue (4:2) | shade (1:0)."""
    rom = [0] * 512
    for paper in range(2):
        def put(z, k, name):
            h, s = _C[name]
            rom[paper * 256 + z * 16 + k] = (h << 2) | s
        rim, hub, table, line = OTHER[paper]
        for z in range(16):
            for k in range(16):
                put(z, k, line if k == 11 else "BLACK")
        for z, ring in enumerate(RINGS[paper]):
            for k, name in enumerate(ring):
                put(z, k, name if name is not None else ring[0])
            put(z, 12, ring[0] if z % 2 == 0 else "BLACK")   # the picture's darkest tone (light rings: S9 Film)
            for l in range(3):                      # keys 13 .. 15: the figure's layer l (its ink key FIG_KEYS)
                k = FIG_KEYS[z][l]
                put(z, 13 + l, ring[k] if ring[k] is not None else ring[0])
        for k, name in enumerate(rim):
            put(8, k, name)
        put(8, 11, rim[3])
        for k, name in enumerate(hub):
            put(9, k, name)
        put(10, 0, table)
        put(10, 11, rim[3])
    return rom


def pal_rom():
    return [pal_word(HUES[p][h][s]) for p in range(2) for h in range(8) for s in range(4)]


def hue_map(h, kset):
    return INKSETS[kset][h - 2] if 2 <= h <= 4 else h


def pal2_rom():
    """paper (8) | K5 ink set (7:5) | hue (4:2) | shade (1:0) -> the colour word (ink sets folded in)."""
    return [pal_word(HUES[p][hue_map(h, ks)][sh]) for p in range(2) for ks in range(8) for h in range(8)
            for sh in range(4)]


# ---------------------------------------------------------------- small ROMs and per-N constants
NS = [6, 8, 10, 12, 16, 18, 20, 24]
LN2 = math.log(2)
LOGC = [int(round(1024 * math.log2(1 + (i + 0.5) / 64) - (i + 0.5) * 16)) for i in range(64)]
EXP2 = [int(round(1024 * 2 ** (i / 64))) - 1024 for i in range(64)]
SINQ = [int(round(127 * math.sin((i + 0.5) / 64 * math.pi / 2))) for i in range(64)]
SIN3 = [int(round(7 * math.sin((i + 0.5) / 64 * math.pi / 2))) for i in range(64)]   # Q.3 (7 = 7/8)
HWIN = [int(round(1024 * math.sqrt(max(0.0, 0.455 ** 2 - ((j + 0.5) / 32) ** 2)))) for j in range(16)]
K_CORDIC = 1.6467602581210656
LOG_OFF = 8 + math.log2(K_CORDIC)            # log2 of (Q.8 x CORDIC gain)


def per_n(N):
    KN = int(round(N * LN2 / (2 * math.pi) * 4096))
    B = int(round(N * math.log(1 / 0.875) / (2 * math.pi) * 1024))
    return dict(
        N=N, KN=KN,
        INV=int(round(2 ** 20 / N)),
        Q=[8192 // Nk + 1 for Nk in (N - 1, N, N + 1)],
        DL=int(round(2 * math.pi / (N * LN2) * 1024)),          # log2 Q.10 per ring
        CN=int(round(1024 * math.log2(2 * math.pi / N))),
        CPI=int(round(1024 * math.log2(math.pi / N))),
        B=B,
        T1=int(round(KN / 4)), T2=int(round(2.059 * KN / 4)), T3=int(round(3.474 * KN / 4)),
        TD=int(round(0.396 * KN / 4)), RD=int(round(0.075 / (0.76 * 2 * math.pi / N) * 1024)),
    )


PN = [per_n(N) for N in NS]
# per mode (m_xc 0 = 1080, 1 = 720, 2 = SD): log2 of 30 real px in virtual px, + the log offset (Q.10)
CMODE = [int(round(1024 * (LOG_OFF + math.log2(30 * v)))) for v in (1.0, 1.5, 2.0)]
LOGOFF_Q = int(round(1024 * LOG_OFF))
# Polar Out: log2 of the theta step per 16-px sample (Q.20 turns) + log2 Rf (Q.10, with the log offset)
CZ = [int(round(1024 * (24 + math.log2(v) - math.log2(math.pi) + LOG_OFF))) for v in (1.0, 1.5, 2.0)]
for _p in PN:
    _B = _p["B"]
    _p["INV16"] = int(round(65536 / _p["N"]))
    _p["B1"], _p["BQ"], _p["H33"] = _B - 1, _B - 1 - _B // 2, _B // 4 + _B // 16 + _B // 64
    _p["IDL"] = int(round(2 ** 18 / _p["DL"]))
    _p["TK2"] = 16384 + LOGOFF_Q - _p["CPI"]
    # AA unit A (Q.10 cell units per 1/8 px) = 2 ^ ((CA - lg_l) / 1024), CA = CAN(N) + CAS(mode)
    _p["CAN"] = int(round(1024 * (math.log2(128 * _p["N"] / (2 * math.pi)) + LOG_OFF)))
CAS = [0, int(round(1024 * math.log2(1.5))), 1024, 0]
W120 = [120, 80, 45, 120]


# ---------------------------------------------------------------- the field engine (microcode)
# 16-bit, one register file (256 x 16 block RAM: 0 .. 29 constants, 30 .. 39 work registers, 40 .. 63 ports,
# 64 .. 127 tables, 128 .. 191 exp2 mantissas, 224 .. 255 the sector table), a 256 x 16 program ROM.  Instruction:
# op(15:12) a(11:6) b(5:0).  a <- a op b; ports (40 .. 63) are mirrored into fabric registers on write.
# EXP / MULP / SHL leave the product P (a <- P lo); MUL: a <- P hi (P shifted down 16); PLO k: P >>= k, a <- P lo;
# SHR k: P = a >> k, a <- P lo.  MOV / IN / LDX go through the adder (0 + b).
OPS = dict(EXP=0, ADD=1, SUB=2, MOV=3, ADI=4, SHL=5, SHR=6, MUL=7, PLO=8, MULP=9, IN=11, LDX=12,
           SKP=13, JMP=14, WT=15)
INS = dict(K2=0, K4=1, K6=2, P12=3, STROBE=4, OUT=5, NN=6, VS=7)
SKC = dict(Z=0, N=1, NN=2, NZ=3)
CONSTS = [("ZERO", 0), ("C1", 1), ("C15", 15), ("C24", 24), ("CM24", -24), ("C35", 35), ("C48", 48),
          ("C133", 133), ("C255", 255), ("C461", 461), ("C512", 512), ("C1024", 1024), ("C3277", 3277),
          ("C16384", 16384), ("C16383", 16383), ("C17757", 17757), ("C17920", 17920), ("C49152", 49152),
          ("C192", 192), ("C3072", 3072), ("C32", 32), ("CM1", -1), ("C57344", 57344),
          ("C3157", 3157), ("C11272", 11272), ("C54264", 54264), ("C2108", 2108), ("C3557", 3557)]
WORK = ["G2", "G4", "G6", "GP", "ZB", "INV", "T0", "T1", "T2", "T3"]
WORK_INIT = dict(G2=512 * 8, G4=512 * 8, G6=1023 * 8, GP=0)
PORTS = ["KN", "HD1", "HD2", "HD3", "B", "SLO", "SHI", "VACC",
         "T", "LRF", "VH", "DZ", "Z0", "DVL", "SH", "HW0", "S461", "RC", "FREF", "VO", "OSP", "CA", "AOUT", "NVO"]
REG = {}
assert len(CONSTS) <= 30
for _i, (_n, _v) in enumerate(CONSTS):
    REG[_n] = _i
for _i, _n in enumerate(WORK):
    REG[_n] = 30 + _i
for _i, _n in enumerate(PORTS):
    if _n:
        REG[_n] = 40 + _i
# LDX tables: t 0 .. 5 by K1's frame count, t 6 / 7 by the timing class (hi selects the second half)
TABS = dict(INV=(0, 0), CN=(1, 0), TK2=(2, 0), IDL=(3, 0), CAN=(4, 0), KN=(5, 0),
            CZ=(6, 0), CMODE=(6, 1), W120=(7, 0), CAS=(7, 1))

PROGRAM = """
; knob glides (13-bit: g <- 7 g / 8 + knob, 1/8 of the gap per field)
        MOV  T0, G2
        MUL  T0, C57344
        IN   T1, K2
        ADD  T0, T1
        MOV  G2, T0
        MOV  T0, G4
        MUL  T0, C57344
        IN   T1, K4
        ADD  T0, T1
        MOV  G4, T0
        MOV  T0, G6
        MUL  T0, C57344
        IN   T1, K6
        ADD  T0, T1
        MOV  G6, T0
        MOV  T0, GP
        MUL  T0, C57344
        IN   T1, P12
        ADD  T0, T1
        MOV  GP, T0
        LDX  INV, INV
; K4 Speed: +-24 deadband -> the step INV x (1024 + slip) >> 10 (T0)
        MOV  T0, G4
        SHR  T0, 3
        SUB  T0, C512
        MOV  T1, T0
        SUB  T1, C24
        MOV  T2, T0
        ADD  T2, C24
        MOV  T0, ZERO
        SKP  T1, N
        MOV  T0, T1
        SKP  T2, NN
        MOV  T0, T2
        ADD  T0, C1024
        MULP T0, INV
        PLO  T0, 10
        IN   T3, STROBE
        SKP  T3, Z
        JMP  strobe
back:
; the creep (one frame in ~17 s)
        MOV  T0, INV
        SHR  T0, 10
        ADD  T, T0
; the breath: a triangle, +-48 (Q.10 log2)
        ADD  ZB, C35
        MOV  T0, ZB
        MOV  T1, CM1
        SUB  T1, ZB
        SKP  ZB, NN
        MOV  T0, T1
        MUL  T0, C192
        SUB  T0, C48
; log2 Rf = 17757 + 2.1875 K2 + the breath
        MOV  T1, G2
        MUL  T1, C17920
        ADD  T0, T1
        ADD  T0, C17757
        MOV  LRF, T0
; the hub: whole rings below 30 real px = clamp((Lrf + CN - CMODE) / DL, 1, 15) x 1024 (Out: all rings)
        LDX  T1, CN
        ADD  T1, T0
        LDX  T2, CMODE
        SUB  T1, T2
        SKP  T1, NN
        MOV  T1, ZERO
        LDX  T2, IDL
        MULP T1, T2
        PLO  T1, 18
        MOV  T2, T1
        SUB  T2, C15
        SKP  T2, N
        MOV  T1, C15
        SKP  T1, NZ
        MOV  T1, C1
        SHL  T1, 10
        IN   T3, OUT
        SKP  T3, Z
        MOV  T1, C16383
        MOV  VH, T1
; Polar Out: the theta step per sample (Q.16 turns), the strip's first sample less one step, the V step per line
        LDX  T1, CZ
        SUB  T1, LRF
        EXP  T1
        PLO  T1, 14
        MOV  DZ, T1
        LDX  T2, W120
        MULP T1, T2
        PLO  T1, 1
        MOV  T2, ZERO
        SUB  T2, T1
        SUB  T2, DZ
        MOV  Z0, T2
        LDX  T1, TK2
        SUB  T1, LRF
        EXP  T1
        PLO  T1, 10
        IN   T2, VS
        MULP T1, T2
        PLO  T1, 8
        MOV  DVL, T1
; P12 Shutter: the streak length, the comb's half width, the rim slot's leading end
        MOV  T1, GP
        SHR  T1, 3
        MOV  SH, T1
        MUL  T1, C16384
        ADD  T1, C133
        MOV  HW0, T1
        MOV  T1, C461
        SUB  T1, SH
        MOV  S461, T1
; K6 Camera: the iris (3/8 of K6)
        MOV  T1, G6
        MUL  T1, C3072
        MOV  RC, T1
; the AA unit: CA (In), A = N dz / 512 (Out)
        LDX  T1, CAN
        LDX  T2, CAS
        ADD  T1, T2
        MOV  CA, T1
        MOV  T1, DZ
        IN   T2, NN
        MULP T1, T2
        PLO  T1, 9
        MOV  T2, T1
        SUB  T2, C255
        SKP  T2, N
        MOV  T1, C255
        SKP  T1, NZ
        MOV  T1, C1
        MOV  AOUT, T1
; the per-N constants: KN; the disc edge B = 0.0482 KN; the hub discs (V above the hub edge >> 4); the rim slot
        LDX  KN, KN
        MOV  B, KN
        MUL  B, C3157
        MOV  HD1, KN
        MUL  HD1, C1024
        MOV  HD2, KN
        MUL  HD2, C2108
        MOV  HD3, KN
        MUL  HD3, C3557
        MOV  SLO, B
        MUL  SLO, C11272
        ADI  SLO, -1
        MOV  SHI, B
        MUL  SHI, C54264
        ADI  SHI, -1
; S7 Vernier: alternate rings a quarter frame round either way (neighbours half a frame apart), creeping apart
; 1/N frame a strobe
        MOV  VO, INV
        SHR  VO, 2
        ADD  VO, VACC
        MOV  NVO, ZERO
        SUB  NVO, VO
; the reference sector (the newest picture at the top): N (0.75 turn - T) >> 16
        MOV  T1, C49152
        SUB  T1, T
        IN   T2, NN
        MUL  T1, T2
        MOV  FREF, T1
; the sector table: angle T + (f + 1/2) INV (Out: 0), poses from 32 - f INV  (T0 angle, T1 pose, T2 count, T3 step)
        MOV  T3, INV
        MOV  T0, INV
        SHR  T0, 1
        ADD  T0, T
        IN   T2, OUT
        SKP  T2, Z
        JMP  outwt
wtgo:
        MOV  T1, C32
        MOV  T2, C32
loop:
        WT   T0, T1
        ADD  T0, T3
        SUB  T1, INV
        ADI  T2, -1
        SKP  T2, Z
        JMP  loop
        JMP  255
outwt:
        MOV  T3, ZERO
        MOV  T0, ZERO
        JMP  wtgo
; on a strobe: the disc steps (T0), the Osc turns, the Vernier creeps 1/N frame (INV^2 / 65536 of a turn)
strobe:
        ADD  T, T0
        ADD  OSP, C3277
        MOV  T0, INV
        MUL  T0, INV
        ADD  VACC, T0
        JMP  back
"""


def assemble(src=PROGRAM):
    lines = []
    for ln in src.splitlines():
        ln = ln.split(";")[0].strip()
        if ln:
            lines.append(ln)
    labels, code = {}, []
    for ln in lines:
        if ln.endswith(":"):
            labels[ln[:-1]] = len(code)
        else:
            code.append(ln)
    words = []
    for ln in code:
        parts = ln.replace(",", " ").split()
        op, args = parts[0], parts[1:]
        a = b = 0
        if op == "JMP":
            t = labels[args[0]] if args[0] in labels else int(args[0])
            a, b = t >> 6, t & 63
        elif op == "EXP":
            a = REG[args[0]]
        else:
            a = REG[args[0]]
            x = args[1]
            if op in ("SHL", "SHR", "PLO"):
                b = int(x)
            elif op == "ADI":
                b = int(x) & 63
            elif op == "IN":
                b = INS[x]
            elif op == "LDX":
                t, hi = TABS[x]
                b = t * 8 + hi * 4
            elif op == "SKP":
                b = SKC[x]
            else:
                b = REG[x]
        assert a < 64 and b < 64 and not (op not in ("JMP", "SKP", "WT", "EXP") and a == 0), ln
        words.append((OPS[op] << 12) | (a << 6) | b)
    assert len(words) < 255
    return words + [0] * (256 - len(words))


def f_sin3sm(a8):
    """8-bit angle -> sign | 3-bit magnitude of round(7 sin)."""
    i = (a8 & 63) ^ (63 if a8 & 64 else 0)
    return ((a8 >> 7) & 1) << 3 | SIN3[i]


def rf_init():
    rf = [0] * 256
    for i, (n, v) in enumerate(CONSTS):
        rf[i] = v & 0xFFFF
    for n, v in WORK_INIT.items():
        rf[REG[n]] = v
    rf[REG["LRF"]] = 18832
    rf[REG["VH"]] = 6144
    for key, (t, hi) in TABS.items():
        for i in range(8):
            if t < 6:
                v = PN[i][key if key != "INV" else "INV16"]
                rf[64 + t * 8 + i] = v & 0xFFFF
            elif i // 4 == hi:
                v = dict(CZ=CZ + [CZ[0]], CMODE=CMODE + [CMODE[0]], W120=W120, CAS=CAS)[key][i & 3]
                rf[64 + t * 8 + i] = v & 0xFFFF
    for i in range(64):
        rf[128 + i] = 1024 + EXP2[i]
    return rf


def s16(x):
    x &= 0xFFFF
    return x - 65536 if x & 0x8000 else x


def run_engine(rf, ins, cn, mxc, uc=None):
    """One field of the engine (bit-exact with the RTL).  ins: dict of IN values.  Returns the clock count."""
    uc = uc or assemble()
    pc, ptr, P, clk = 0, 0, 0, 0
    while True:
        w = uc[pc]
        op, a, b = w >> 12, (w >> 6) & 63, w & 63
        A, B = rf[a], rf[b]
        r = None
        if op == OPS["JMP"]:
            clk += 4
            t = (a << 6 | b) & 255
            if t == 255:
                return clk
            pc = t
            continue
        if op == OPS["SKP"]:
            clk += 8
            v = s16(A)
            c = [v == 0, v < 0, v >= 0, v != 0][b & 3]
            pc += 2 if c else 1
            continue
        if op == OPS["WT"]:
            clk += 10
            a8 = (A >> 8) & 255
            rf[224 + ptr] = (f_sin3sm((a8 + 64) & 255) << 12) | (f_sin3sm(a8) << 8) | (B & 0xF000) >> 8
            ptr = (ptr + 1) & 31
            pc += 1
            continue
        clk += 9
        if op == OPS["ADD"]:
            r = A + B
        elif op == OPS["SUB"]:
            r = A - B
        elif op == OPS["MOV"]:
            r = B
        elif op == OPS["ADI"]:
            r = A + (b - 64 if b & 32 else b)
        elif op == OPS["SHL"]:
            P = A << (b & 15)
            r = P
            clk += 17
        elif op == OPS["SHR"]:
            P = A >> (b & 31)
            r = P
            clk += (b & 31) + 1
        elif op in (OPS["MUL"], OPS["MULP"], OPS["EXP"]):
            if op == OPS["EXP"]:
                P = rf[128 + ((A >> 4) & 63)] << ((A >> 10) & 15)
                clk += 3
            else:
                P = A * B
            clk += 17
            if op == OPS["MUL"]:
                P >>= 16
                clk += 16
            r = P
        elif op == OPS["PLO"]:
            P >>= b
            r = P
            clk += b + 1
        elif op == OPS["IN"]:
            r = ins[b & 7]
        elif op == OPS["LDX"]:
            t, hi = b >> 3, (b >> 2) & 1
            r = rf[64 + t * 8 + (cn if t < 6 else hi * 4 + mxc)]
        rf[a] = r & 0xFFFF
        pc += 1


# camera tones: thresholds on 6-bit luma (Y10 >> 4) x the nominal pixel count of a 32 x 32 virtual-px cell
TONES = (20, 30, 41)
TID_COUNT = {0: 115, 4: 228, 8: 137, 12: 273, 5: 455, 6: 455, 14: 455, 1: 512, 2: 512, 10: 512}
TH = [[t * TID_COUNT.get(tid, 1024) for tid in range(16)] for t in TONES]


def vhd_table(name, depth, width, vals, typ="unsigned"):
    digits = (width + 3) // 4
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    mask = (1 << width) - 1
    pre = "" if width % 4 == 0 else "%d" % width
    items = ['%sx"%0*X"' % (pre, digits, v & mask) for v in vals]
    for i in range(0, len(items), 12):
        lines.append("        " + ", ".join(items[i:i + 12]) + ("," if i + 12 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def ntab(name, width, key):
    return vhd_table(name, 8, width, [p[key] for p in PN])


def src_hash():
    import hashlib
    with open(os.path.realpath(__file__), "rb") as f:
        return hashlib.sha1(f.read()).hexdigest()[:16]


def pkg_current():
    """the package beside this file was generated from this exact source (the figure encoder takes minutes)"""
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "zoetrope_pkg.vhd")
    try:
        with open(p) as f:
            return f.readline().strip().endswith("src " + src_hash())
    except OSError:
        return False


def main():
    banks, pw, tabs, pats = fig_rom()
    parts = ["-- Generated by zoetrope.py -- DO NOT EDIT.  src " + src_hash(),
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package zoetrope_pkg is",
             vhd_table("C_ZT_FE", 512, 40, banks[0], "std_logic_vector"),
             vhd_table("C_ZT_FO", 512, 40, banks[1], "std_logic_vector"),
             vhd_table("C_ZT_PAT", 16, 6, pw),
             vhd_table("C_ZT_ID", 512, 8, id_rom(), "std_logic_vector"),
             vhd_table("C_ZT_PAL2", 512, 16, pal2_rom(), "std_logic_vector"),
             vhd_table("C_ZT_LOGC", 64, 7, LOGC),
             vhd_table("C_ZT_SIN3", 64, 3, SIN3),
             vhd_table("C_ZT_HW", 16, 9, HWIN),
             vhd_table("C_ZT_N", 8, 5, NS),
             vhd_table("C_ZT_SMASK", 8, 3, STREAK_MASK),
             vhd_table("C_ZT_UC", 256, 16, assemble(), "std_logic_vector"),
             vhd_table("C_ZT_RF", 256, 16, rf_init(), "std_logic_vector"),
             vhd_table("C_ZT_TH1", 16, 17, TH[0]), vhd_table("C_ZT_TH2", 16, 17, TH[1]),
             vhd_table("C_ZT_TH3", 16, 17, TH[2]),
             "end package zoetrope_pkg;", ""]
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "zoetrope_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))
    return len(pats)


if __name__ == "__main__":
    if pkg_current():
        print("zoetrope_pkg.vhd is current (source hash matches)")
    else:
        print("patterns:", main())
