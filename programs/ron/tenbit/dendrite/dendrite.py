#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
DENDRITE v0.1.1 - build hook.  Writes dendrite_pkg.vhd next to this file (pure python: the builder runs it with
the system python3).  The integer model (.tenbit_work/rb_dendrite/imodel.py) imports the same tables.

Package contents:
  f_sq11t / f_sq12t the same over the top 11 / 12 bits (Q1.10 / Q2.10; units 1 and 2)
  f_sq12 / f_sq13   truncated folded squarers (explicit partial-product rows, balanced tree of narrow adds, columns
                    below T_SQ dropped, +2^(T_SQ-1) rounding): a (12 / 13-bit magnitude, Q1.11 / Q2.11) -> a^2 Q.11
  C_DD_PATH         the P12 path: 64 + 1 points of c (re, im) in Q1.11 (13-bit signed each, {re, im} per word)
  C_DD_GND          ground palette ROM 512 x 32 {Y, U, V, 00}: palette bit x 256 + tone (5 bits) x 8 + dark (3 bits)
  C_DD_INK          ink palette ROM 512 x 32 {dY, U, V, 00}: palette bit x 256 + hue (4 bits) x 16 + level (4 bits)
Colours are in the hardware convention (U register = Cr, V register = Cb).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
T_SQ = 9            # lowest kept partial-product column (the result keeps columns 11 and up)
F = 11              # fractional bits of z


def sq_cols(n, T, Fk=F):
    cols = {}
    for i in range(n):
        if 2 * i >= T:
            cols.setdefault(2 * i, []).append(("d", i))
        for j in range(i + 1, n):
            if i + j + 1 >= T:
                cols.setdefault(i + j + 1, []).append(("p", i, j))
    cols.setdefault(T - 1, []).append(("one",))
    cols.setdefault(Fk - 1, []).append(("one",))        # centre the truncation error
    return cols


def sq_tree(n, T, Fk=F):
    """row packing + balanced pairwise tree; returns (rows, adds) describing the exact adder structure:
    rows: list of {col: term}; adds: list of (dst, a, b, lo, hi) over named partial sums."""
    cols = {c: list(b) for c, b in sq_cols(n, T, Fk).items()}
    rows = []
    while any(cols.values()):
        row = {}
        for c in sorted(cols):
            if cols[c]:
                row[c] = cols[c].pop()
        rows.append(row)
    sig = [("r%d" % k, min(r), max(r)) for k, r in enumerate(rows)]
    adds = []
    k = 0
    top = 2 * n
    while len(sig) > 1:
        nxt = []
        for i in range(0, len(sig) - 1, 2):
            (a, alo, ahi), (b, blo, bhi) = sig[i], sig[i + 1]
            lo, hi = min(alo, blo), min(top, max(ahi, bhi) + 1)
            nm = "t%d" % k
            k += 1
            adds.append((nm, a, b, lo, hi))
            nxt.append((nm, lo, hi))
        if len(sig) % 2:
            nxt.append(sig[-1])
        sig = nxt
    return rows, adds, sig[0][0]


def sq_eval(a, n, T=T_SQ, Fk=F):
    """bit-exact integer model of the generated squarer: a (n-bit unsigned) -> bits Fk .. 2n-1 of the tree sum"""
    rows, adds, res = sq_tree(n, T, Fk)
    top = 2 * n
    val = {}
    for k, r in enumerate(rows):
        v = 0
        for c, term in r.items():
            if term[0] == "d":
                bit = (a >> term[1]) & 1
            elif term[0] == "p":
                bit = ((a >> term[1]) & 1) & ((a >> term[2]) & 1)
            else:
                bit = 1
            v |= bit << c
        val["r%d" % k] = v
    for nm, x, y, lo, hi in adds:
        w = hi - lo + 1
        m = (1 << w) - 1
        s = (((val[x] >> lo) & m) + ((val[y] >> lo) & m)) & m
        val[nm] = s << lo
    return (val[res] >> Fk) & ((1 << (2 * n - Fk)) - 1)


def vhd_sq_function(name, n, T=T_SQ, Fk=F):
    rows, adds, res = sq_tree(n, T, Fk)
    top = 2 * n
    L = ["    function %s(a : unsigned(%d downto 0)) return unsigned is" % (name, n - 1)]
    for k in range(len(rows)):
        L.append("        variable r%d : unsigned(%d downto 0) := (others => '0');" % (k, top))
    for nm, _, _, _, _ in adds:
        L.append("        variable %s : unsigned(%d downto 0) := (others => '0');" % (nm, top))
    L.append("    begin")
    for k, r in enumerate(rows):
        for c in sorted(r):
            term = r[c]
            if term[0] == "d":
                e = "a(%d)" % term[1]
            elif term[0] == "p":
                e = "a(%d) and a(%d)" % (term[1], term[2])
            else:
                e = "'1'"
            L.append("        r%d(%d) := %s;" % (k, c, e))
    for nm, x, y, lo, hi in adds:
        w = hi - lo + 1
        L.append("        %s(%d downto %d) := resize(%s(%d downto %d), %d) + resize(%s(%d downto %d), %d);"
                 % (nm, hi, lo, x, hi, lo, w, y, hi, lo, w))
    L.append("        return %s(%d downto %d);" % (res, 2 * n - 1, Fk))
    L.append("    end function;")
    return "\n".join(L)


# ---------------------------------------------------------------------------------------------------------------
# the P12 path (filled in by the design; see notes.md)
# ---------------------------------------------------------------------------------------------------------------
PATH_STOPS = [(0.00, (0.270, 0.000)),     # cauliflower (just outside the cusp: dusty)
              (0.12, (0.290, 0.016)),     # elephant valley
              (0.24, (0.250, 0.530)),     # upper cardioid edge: spirals
              (0.36, (-0.123, 0.745)),    # the rabbit
              (0.50, (-0.390, 0.600)),    # between the bulbs
              (0.62, (-0.745, 0.113)),    # seahorse valley
              (0.74, (-0.750, 0.020)),    # San Marco
              (0.86, (-0.160, 1.040)),    # up the antenna
              (1.00, (0.000, 1.000))]     # the dendrite


def path_points():
    pts = []
    for k in range(65):
        u = k / 64.0
        for (u0, c0), (u1, c1) in zip(PATH_STOPS, PATH_STOPS[1:]):
            if u0 <= u <= u1:
                f = (u - u0) / (u1 - u0)
                pts.append((c0[0] + f * (c1[0] - c0[0]), c0[1] + f * (c1[1] - c0[1])))
                break
    return pts


def q11(v):
    return int(round(v * (1 << F)))


def path_rom():
    out = []
    for re, im in path_points():
        out.append(((q11(re) & 0x1FFF) << 13) | (q11(im) & 0x1FFF))
    return out + [out[-1]] * (128 - len(out))


# ---------------------------------------------------------------------------------------------------------------
# palettes: one ROM, 1024 x 32 {Y, U, V, 00}, read twice per sample (ground, then ink)
#   address = layer (9: 0 ground, 1 ink) x 512 + palette (8: 0 Phosphor, 1 Enamel) x 256 + ...
#   ground: tone (5 bits) x 8 + dark (3 bits);  ink: hue (3 bits) x 32 + level (5 bits)
# ground(tone, dark) = tone colour x DK[dark]; ink is added over the ground (black = Y 64, U = V = 512).
# Luma is pre-scaled 16/13 for the output's 13/16 luma scale (capped at 940).
# ---------------------------------------------------------------------------------------------------------------
DK = [1.0, 0.78, 0.60, 0.45, 0.32, 0.21, 0.12, 0.055]


def _hsv(h, s, v):
    h = (h % 1.0) * 6.0
    i = int(h) % 6
    f = h - int(h)
    p, q, t = v * (1 - s), v * (1 - s * f), v * (1 - s * (1 - f))
    return [(v, t, p), (q, v, p), (p, v, t), (p, q, v), (t, p, v), (v, p, q)][i]


def _mix(a, b, f):
    return tuple(x + (y - x) * f for x, y in zip(a, b))


def _ramp(stops, x):
    """piecewise-linear colour ramp over x in [0, 1) (cyclic)"""
    x = x % 1.0
    n = len(stops)
    p = x * n
    i = int(p) % n
    return _mix(stops[i], stops[(i + 1) % n], p - int(p))


# Phosphor ground tones: luminous, saturated cycle (tone + 16 = the opposite side of the cycle)
PH_G = [_hsv(0.63, 0.85, 0.62), _hsv(0.70, 0.80, 0.62), _hsv(0.78, 0.75, 0.64), _hsv(0.86, 0.75, 0.68),
        _hsv(0.94, 0.70, 0.72), _hsv(0.53, 0.85, 0.62), _hsv(0.48, 0.85, 0.58), _hsv(0.58, 0.80, 0.60)]
# Enamel ground tones: bright flat enamel colours
EN_G = [_hsv(0.01, 0.88, 0.94), _hsv(0.09, 0.90, 0.97), _hsv(0.15, 0.85, 0.96), _hsv(0.40, 0.85, 0.80),
        _hsv(0.50, 0.90, 0.85), _hsv(0.60, 0.88, 0.90), _hsv(0.76, 0.75, 0.88), _hsv(0.88, 0.80, 0.94)]
# Phosphor ink hues (filaments): cyan -> azure -> violet -> magenta -> coral -> amber -> gold -> lime -> mint
PH_I = [_hsv(h / 360.0, 0.85, 1.0) for h in (300, 262, 228, 196, 178, 210, 250, 330)]


def ink_profile(lev):
    """glow profile over the ink level (31 = the filament's centre, 0 = outside): a bright core over the top
    third of the levels, a soft halo below"""
    u = (31.5 - lev) / 32.0 * 3.0          # distance in filament half-widths
    core = max(0.0, 1.0 - (u / 1.25) ** 2) ** 2
    halo = max(0.0, 1.0 - u / 3.0) ** 2
    return max(0.90 * core, 0.38 * halo) if lev > 0 else 0.0


def ground_rgb(pal, tone, dark):
    st = PH_G if pal == 0 else EN_G
    c = _ramp(st, tone / 32.0)
    k = DK[dark]
    return tuple(x * k for x in c)


def ink_rgb(pal, hue, lev):
    if pal == 1:                    # Enamel: a pale veil (the camera's light over the enamel)
        a = 1.05 * ink_profile(lev)  # the same brightness curve as Phosphor's ink, so the camera table suits both
        return (a, a * 0.97, a * 0.92)
    c = _ramp(PH_I, hue / 8.0)
    a = ink_profile(lev)
    wh = max(0.0, (lev - 23) / 8.0) ** 1.5 * 0.6           # white-hot core
    c = _mix(c, (1.0, 1.0, 1.0), wh)
    return tuple(x * a for x in c)


def camlev_table():
    """the camera's luminous fill: l5 (camera luma x K6, 0 .. 31; white reads ~26, a bright sky ~20) -> the ink level
    whose Phosphor brightness follows 0.8 (l5 / 22)^1.5 (a contrast curve: dark fur stays dark, the light reads as
    light; the ink profile is steep, being shaped for filament glows)"""
    out = []
    for l5 in range(32):
        target = 0.8 * min(1.0, l5 / 22.0) ** 1.5
        lev = 0
        if target > 0:
            for lv in range(1, 32):
                if ink_profile(lv) >= target:
                    lev = lv
                    break
            else:
                lev = 31
        out.append(min(lev, 28))
    return out


def rgb_to_hw10f(rgb):
    r, g, b = [min(1.0, max(0.0, c)) for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def prescale(yuv):
    """the output's luma 13/16 (the HDMI-bar conditioning) is folded into the palettes: drawn luma at most 776"""
    y, u, v = yuv
    return (int(round(min(776, max(64, y)))), int(round(u)), int(round(v)))


def word(yuv):
    y, u, v = yuv
    return (y << 22) | (u << 12) | (v << 2)


def pal_rom():
    """the ink's chroma is capped so that ground + ink never leaves 17 .. 1007 (the RTL adds without a clamp)"""
    g = {pal: [prescale(rgb_to_hw10f(ground_rgb(pal, i >> 3, i & 7))) for i in range(256)] for pal in (0, 1)}
    out = []
    for pal in (0, 1):
        out += [word(c) for c in g[pal]]
    for pal in (0, 1):
        gmax = max(max(abs(c[1] - 512), abs(c[2] - 512)) for c in g[pal])
        lim = 495 - gmax
        for i in range(256):
            y, u, v = prescale(rgb_to_hw10f(ink_rgb(pal, i >> 5, i & 31)))
            d = max(abs(u - 512), abs(v - 512))
            if d > lim:
                f = lim / float(d)
                u, v = 512 + int((u - 512) * f), 512 + int((v - 512) * f)
            out.append(word((y, u, v)))
    return out


def gq_table():
    """band fraction from the last live iterate's |z|^2 (q5 = |z|^2 in steps of 1/8, 0 .. 31):
    G = 8 g, g = 1 - log2(log2 q) for q >= 2, else 1 + 2 (2 - q); 0 .. 40 (Q3)"""
    out = []
    for q6 in range(32):
        q = (q6 + 0.5) / 8.0
        g = 1.0 - math.log2(math.log2(q)) if q >= 2.0 else 1.0 + (2.0 - q) * 2.0
        out.append(int(round(min(5.0, max(0.0, g)) * 8)))
    return out


S0Q = 18641          # round(2.4 / 1080 * 2^23): complex units per virtual pixel at 1x, Q.23


def fld_rom():
    """per-field ROM, 256 x 32: [31:17] the view scale s23 = S0Q / 3^(i / 255) (K4 zoom 1x .. 3x), [16:7] the trap
    scale W3 = 889 x 10^(-i / 255) (K5 weight: trap width 0.012 .. 0.12), [5:0] round(31 sin(2 pi i / 256))"""
    out = []
    for i in range(256):
        s23 = int(round(S0Q / 3.0 ** (i / 255.0)))
        w3 = int(round(889.0 * 10.0 ** (-i / 255.0)))
        sn = int(round(31.0 * math.sin(2 * math.pi * i / 256.0))) & 63
        out.append((s23 << 17) | (w3 << 7) | sn)
    return out


def vhd_table(name, typ, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % ((width + 3) // 4, v) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by dendrite.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package dendrite_pkg is",
             "    function f_sq12(a : unsigned(11 downto 0)) return unsigned;",
             "    function f_sq13(a : unsigned(12 downto 0)) return unsigned;",
             "    function f_sq11t(a : unsigned(10 downto 0)) return unsigned;",
             "    function f_sq12t(a : unsigned(11 downto 0)) return unsigned;",
             vhd_table("C_DD_PATH", "std_logic_vector", 128, 32, path_rom()),
             vhd_table("C_DD_GND", "std_logic_vector", 512, 32, pal_rom()[:512]),
             vhd_table("C_DD_INK", "std_logic_vector", 512, 32, pal_rom()[512:]),
             vhd_table("C_DD_GQ", "unsigned", 32, 8, gq_table()),
             vhd_table("C_DD_FLD", "std_logic_vector", 256, 32, fld_rom()),
             vhd_table("C_DD_CAM", "unsigned", 32, 8, camlev_table()),
             "end package dendrite_pkg;", "",
             "package body dendrite_pkg is",
             vhd_sq_function("f_sq12", 12),
             vhd_sq_function("f_sq13", 13),
             vhd_sq_function("f_sq11t", 11, 7, 10),
             vhd_sq_function("f_sq12t", 12, 7, 10),
             "end package body dendrite_pkg;", ""]
    with open(os.path.join(HERE, "dendrite_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
