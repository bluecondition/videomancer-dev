#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
VINYL v0.2.0 - build hook.  Writes vinyl_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  Fitted to the still WIN_20230428_23_30_39 @ 0.5 s (see .heirloom_work/rb_vinyl/notes.md).

The patch, in virtual coordinates (x 0..1919 px, y 0..1079 lines):
  F_A  = G (A 2^(-f y/LA) R(x - xa - S y) - C 2^(-f y/LC)) + c0       the main L-shaped bands
         R(t) = softplus(t; T0)^PW, a log-like horizontal shaper      (fit rms 0.046 cycles)
  strip: x < 52 + max(0, y - 760)/4  ->  F_A = STRIP(y)               the oscillator's sync/hold strip
  F_G  = gG(y) x + flowG,  gG(y) = gG0 2^(-y/LG)                      the vinyl grooves
  F_H  = x/62 + y/75 + flowH                                          the hatch that cuts the teeth
  u    = F_A + aG(y) saw(F_G) + aH(y) w(u0) saw(F_H)                   w: the hatch acts on the blue half only
  colour = PAL[u] x envelope (blue brighter at the top, green brighter at the top-left)

Package contents (also read by imodel.py):
  C_VN_R      2048 x 16   R(1.5 i - 512) in Q3.13
  C_VN_EXP2    256 x 16   round(32768 * 2^(i/256))
  C_VN_PAL     512 x 32   {Y (pre-scaled 16/13, cap 940), U = Cr, V = Cb, tag(2)}: pal * 256 + u8
                          tag 1 = red fringe, 2 = green, 3 = blue (the envelope channel), 0 = none
  C_VN_STRIP    64 x 12   strip phase (Q0.12) by virtual line / 32
  C_KPAL       512 x 16   K5 Palette steps 2..9 (v0.2.0, the shared Heirloom table; kpal_snippet, post13)
Colours in the hardware convention (U register = Cr, V register = Cb).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ fitted model
A, LA, XA, S, PW, T0, C, LC, C0 = 4.332147, 257.2015, 199.0866, -0.3792894, 0.1909984, 149.3648, 10.151921, 304.6840, 0.1991220
LG, HX, HY = 330.0, 62.0, 75.0

# palette knots (u, R, G, B): the still's colours binned by fitted phase
KN = [
    (0.00, 0, 62, 2), (0.10, 0, 52, 2), (0.15, 0, 26, 0), (0.18, 30, 6, 0), (0.205, 210, 4, 0), (0.235, 170, 4, 0),
    (0.265, 30, 5, 4), (0.30, 0, 5, 30), (0.36, 0, 5, 110), (0.44, 0, 4, 160), (0.50, 0, 4, 175), (0.56, 0, 4, 160),
    (0.64, 0, 5, 110), (0.68, 30, 5, 30), (0.705, 170, 4, 0), (0.735, 210, 4, 0), (0.765, 30, 6, 0),
    (0.80, 0, 18, 2), (0.86, 0, 40, 3), (0.92, 0, 55, 3), (1.00, 0, 62, 2)]
# Sepia (the 23_34_43 look of the same patch): pale green / mauve gaps / teal fringe / olive brown
KN_SEPIA = [
    (0.00, 132, 161, 119), (0.10, 128, 150, 112), (0.15, 117, 104, 111), (0.18, 60, 90, 105), (0.205, 12, 78, 101),
    (0.235, 20, 80, 100), (0.265, 66, 85, 102), (0.30, 117, 104, 111), (0.36, 110, 90, 40), (0.44, 113, 83, 3),
    (0.50, 120, 88, 3), (0.56, 113, 83, 3), (0.64, 110, 90, 40), (0.68, 117, 104, 111), (0.705, 20, 80, 100),
    (0.735, 12, 78, 101), (0.765, 60, 90, 105), (0.80, 117, 104, 111), (0.86, 128, 133, 116), (0.92, 130, 150, 115),
    (1.00, 132, 161, 119)]
# the left strip: G at the top fading, a dim red step, red, bright red (u in cycles)
STRIP = [(0, 0.0), (500, 0.08), (515, 0.17), (600, 0.17), (615, 0.2), (760, 0.2), (775, 0.23), (1080, 0.23)]


def interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + t * (ys[i] - ys[i - 1])
    return ys[-1]


def rgb_to_hw10(r, g, b):
    r, g, b = r / 255.0, g / 255.0, b / 255.0
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return round(64 + y * 876), round(512 + cr * 896), round(512 + cb * 896)


def r_table():
    out = []
    for i in range(2048):
        t = 1.5 * i - 512.0
        sp = 0.5 * (t + math.sqrt(t * t + 4 * T0 * T0))
        out.append(min(65535, round(sp ** PW * 8192)))
    return out


def exp2_table():
    return [min(65535, round(32768 * 2 ** (i / 256))) for i in range(256)]


def pal_table():
    out = []
    for pal, kn in ((0, KN), (1, KN_SEPIA)):
        us = [k[0] for k in kn]
        for i in range(256):
            u = (i + 0.5) / 256
            r, g, b = (interp(u, us, [k[j] for k in kn]) for j in (1, 2, 3))
            y, cr, cb = rgb_to_hw10(r, g, b)
            y = min(940, round(64 + (y - 64) * 16 / 13))
            if pal == 1:
                tag = 0
            else:
                m = max(r, g, b)
                tag = 0 if m < 8 else (1 if m == r else (2 if m == g else 3))
            out.append((y, cr, cb, tag))
    return out


def strip_table():
    xs = [p[0] for p in STRIP]; ys = [p[1] for p in STRIP]
    return [round(interp(32 * i + 16, xs, ys) * 4096) & 4095 for i in range(64)]


# --- K5 Palette (Heirloom uniform controls, 2026-12) -------------------------------------------------------------
# Master copy: .heirloom_work/uniformity/palette/kpal_snippet.py.  Paste it into a program's build hook unchanged
# (the program folder stays self-contained) and emit kpal_vhdl(post13) into its package.
#
# K5 has 10 steps (2026-12-14: Ocean and Gold added as steps 9 and 10): 0 Photo, 1 the program's own second
# palette, 2..9 recolour the finished picture from eight of the Kinetic set's shared palettes
# (.kinetic_work/tools/kpalette.py).  Each palette gives two ramps sorted by luma: ground -> A -> accent and
# ground -> B -> accent; the ramp whose middle colour is the warmer (higher Cr) serves pixels whose U register
# (= Cr on the hardware) is >= 512, the other the rest, so areas that differ only in hue stay apart.
# Address = slot (3 bits) & warm (1) & band (5); slot = step mod 8 (steps 2..7 in slots 2..7, steps 8 and 9 in
# the slots 0 and 1 that Photo and the own palette never read); band = 1.25 (Y - 64) / 32, the lightest colour
# from band 27.  Word = Y / 16 (6 bits) & U / 32 (5) & V / 32 (5): neutral chroma 512 = 16 x 32 exactly.
# post13: the program scales luma 13/16 toward black after this point (store the palette's luma as is); else
# store it pre-scaled so the colours come out the same.
KPAL = [  # label, ground, A, B, accent (sRGB) -- in knob order, steps 2..9
    ("Vega",   "#0B1E5B", "#1BB5E8", "#D81E8C", "#F5D90A"),
    ("Ultra",  "#0D0221", "#7B2CBF", "#E0AAFF", "#3CF2C0"),
    ("Moss",   "#0F2A1D", "#7FB069", "#E6F0A3", "#F18F01"),
    ("Mint",   "#F7F3E9", "#2EC4B6", "#FF6B6B", "#1D3557"),
    ("Terra",  "#2B1A12", "#C8553D", "#F2D0A4", "#588B8B"),
    ("Ember",  "#1A0A00", "#FF4500", "#FFB347", "#8C1C13"),
    ("Ocean",  "#03045E", "#0096C7", "#90E0EF", "#F4F1DE"),
    ("Gold",   "#0A0A0A", "#D4A017", "#F6E7B0", "#7A5C00"),
]
KPAL_TOP = 27


def kpal_hw10(h):
    """sRGB hex -> (y, u = Cr, v = Cb) 10-bit, BT.601, Y = 64 + 876 y (the hardware convention)."""
    h = h.lstrip("#")
    r, g, b = [int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return (64 + y * 876, 512 + (r - y) / 1.402 * 896, 512 + (b - y) / 1.772 * 896)


def kpal_ramp(i, post13):
    """64 words of palette i: warm (1 bit) & band (5 bits)."""
    words = [0] * 64
    g, a, b, acc = [kpal_hw10(x) for x in KPAL[i][1:]]
    if a[1] < b[1]:
        a, b = b, a
    for warm, mid in ((1, a), (0, b)):
        st = sorted([g, mid, acc], key=lambda c: c[0])
        for band in range(32):
            t = 2.0 * min(1.0, band / float(KPAL_TOP))
            k = 0 if t < 1.0 else 1
            f = t - k
            y, cu, cv = [st[k][j] + (st[k + 1][j] - st[k][j]) * f for j in range(3)]
            if not post13:
                y = 64 + (y - 64) * 13.0 / 16.0
            qy = max(0, min(63, int(round(y / 16.0))))
            qu = max(0, min(31, int(round(cu / 32.0))))
            qv = max(0, min(31, int(round(cv / 32.0))))
            words[(warm << 5) | band] = (qy << 10) | (qu << 5) | qv
    return words


def kpal_words(post13):
    """512 words: palette i (step i + 2) in slot (i + 2) mod 8."""
    words = [0] * 512
    for i in range(len(KPAL)):
        s = (i + 2) % 8
        words[s << 6:(s + 1) << 6] = kpal_ramp(i, post13)
    return words


def kpal_vhdl(post13):
    """VHDL lines for the package: type t_kpal and constant C_KPAL (512 x 16)."""
    w = kpal_words(post13)
    lines = ['    -- K5 Palette steps 3..10 (%s): slot (step mod 8) & warm & band -> Y/16, U/32, V/32'
             % ', '.join(p[0] for p in KPAL),
             '    type t_kpal is array (0 to 511) of std_logic_vector(15 downto 0);',
             '    constant C_KPAL : t_kpal := (']
    for r in range(0, 512, 12):
        row = ', '.join('x"%04X"' % v for v in w[r:r + 12])
        lines.append('        ' + row + (',' if r + 12 < 512 else ''))
    lines.append('    );')
    return lines
# --- end K5 Palette ------------------------------------------------------------------------------------------------


def write_pkg(path):
    R = r_table(); E = exp2_table(); P = pal_table(); ST = strip_table()
    L = []
    L.append('-- Generated by vinyl.py (do not edit).  Copyright (C) 2026 czartroniks, GPL-3.0-only')
    L.append('library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n')
    L.append('package vinyl_pkg is')
    L.append('    type t_vn_r is array (0 to 2047) of unsigned(15 downto 0);')
    L.append('    type t_vn_e is array (0 to 255) of unsigned(15 downto 0);')
    L.append('    type t_vn_p is array (0 to 511) of std_logic_vector(31 downto 0);')
    L.append('    type t_vn_s is array (0 to 63) of unsigned(11 downto 0);')

    def arr(name, typ, vals, fmt):
        L.append(f'    constant {name} : {typ} := (')
        rows = [', '.join(fmt(v) for v in vals[i:i + 8]) for i in range(0, len(vals), 8)]
        L.append(',\n'.join('        ' + r for r in rows))
        L.append('    );')
    arr('C_VN_R', 't_vn_r', R, lambda v: f'to_unsigned({v}, 16)')
    arr('C_VN_EXP2', 't_vn_e', E, lambda v: f'to_unsigned({v}, 16)')
    arr('C_VN_PAL', 't_vn_p', P, lambda v: 'x"%08x"' % ((v[0] << 22) | (v[1] << 12) | (v[2] << 2) | v[3]))
    arr('C_VN_STRIP', 't_vn_s', ST, lambda v: f'to_unsigned({v}, 12)')
    L.extend(kpal_vhdl(True))   # post13: the output stage scales luma 13/16 after the palette stage
    L.append('end package vinyl_pkg;')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


if __name__ == '__main__':
    write_pkg(os.path.join(HERE, 'vinyl_pkg.vhd'))
