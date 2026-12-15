#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
MARMALADE - build hook (pure Python; the builder runs it with the system python3).

Generates marmalade_pkg.vhd from tables measured on the photo (WIN_20230307_23_36_05):

  C_ZT   1024 x 4   the Osc source: the photo's sample-and-hold pattern as colourizer
                    zones, 16 rows (one cycle of the vertical master) x 64 cells
                    (address row * 64 + cell).  Columns 0..49 are measured (cell -3 .. 46
                    of the 40.24 px grid, outer rows re-aligned by the 90 px shift),
                    50..63 mirror 49..36.
  C_ANC  128 x 30   palette anchors {mode(2), tint(2), stage(3)} -> Y10 & U10 & V10.
                    modes: 0 = magenta stage palette, 1 = dark stage palette,
                    2 = warm flat keys, 3 = cool flat keys (K5 step 1).  tint 0..2 are the
                    photo's three orange-mix levels, tint 3 = full orange.  Luma is
                    pre-compensated for the shell's 13/16 output scale (capped at 940;
                    saturated capped colours get their chroma re-solved).  U = Cr,
                    V = Cb (hardware convention).
  C_SLW  1024 x 9   signed slew kernel {s(4), d(6)} (v0.6: K5 is bipolar about the photo):
                    s 8..15: round(255 (1 - a)^d), a = 2^(-0.4 s) (as v0.5, the photo at s 8);
                    s 7 / 6: a = 0.2 / 0.4; s 5: hard (255 at d 0, then 0);
                    s 4 .. 0: ringing, 255 r^d cos(pi d / P) tapered to 0 by d 63 (overshoot
                    through the zones beyond the target and back: rainbow fringes).
  C_SIN  256 x 9    signed sine, +-255.
  C_EXP  256 x 10   round(512 * 2^(i/256)): the per-row cell-clock exp2 mantissa (K1 Cells).
  C_KPAL 512 x 16   the K5 Palette's shared steps (v0.7.0, uniform Heirloom controls; the K5 snippet below).

Zone order (the colourizer's level order, fitted to the edge slivers):
  0 M0 magenta  1 M1 pink  2 M2 red  3 Of orange key  4 D2 dark orange
  5 D1 brown    6 D0 dark  7 Af amber key  8 Yf yellow key
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

ZT = [
    "8333377700333333311000666666111778844442770033355555533300772444",
    "3333666000333333121000066663333778825557778821555555551288777555",
    "2553555100333333555100000668888778866666777330015555100337776666",
    "8665444200333333555100007776660770077776660228815555188220666777",
    "8335577700333333331100007777411776664444200773355555533770024444",
    "3335560000333333331100007777333776665555100001155555511000015555",
    "2555555100333333555100007778888770066666660110015555100110666666",
    "8665542200333333331100008888600771667777700338855555588330077777",
    "8335777700333333311100008888211770064444600883325555233880064444",
    "3335560000333333351100008888333771665555600001155555511000065555",
    "2555555100333333321000068888888770066666001100515555150011006666",
    "8666642200333333311000664444600771177777117788815555188877117777",
    "1666777700333333521000024445551771144445212233555555553322125444",
    "8666660000333333311000664444333771155551111115555555555111111555",
    "1666551100333333121000064448888771166661210000615555160000121666",
    "8666642200333333311000664444600771177777117788815555188877117777",
]

# measured family colours (RGB), stages k0..k4
FAM = {
    'M0': [(64, 65, 47), (130, 123, 117), (244, 224, 234), (11, 233, 244), (255, 22, 253)],
    'M1': [(168, 75, 49), (174, 107, 78), (254, 160, 140), (132, 163, 145), (255, 45, 147)],
    'M2': [(237, 97, 18), (201, 100, 64), (255, 144, 69), (222, 145, 72), (255, 83, 76)],
    'D0': [(244, 225, 234), (27, 220, 234), (255, 240, 0), (34, 39, 19), (78, 63, 47)],
    'D1': [(244, 175, 161), (93, 182, 165), (255, 179, 0), (108, 53, 15), (132, 70, 34)],
    'D2': [(255, 143, 69), (222, 146, 70), (255, 154, 2), (229, 87, 8), (237, 95, 15)],
    'Yf': [(255, 240, 0)] * 5,
    'Af': [(255, 178, 0)] * 5,
    'Of': [(255, 153, 18), (255, 153, 18), (255, 136, 3), (255, 136, 3), (255, 136, 3)],
}
ORANGE = (255, 104, 12)                       # tint 3: the full orange the keyer mixes in
COOL = [[(30, 200, 235)] * 5, [(60, 120, 230)] * 5, [(70, 60, 200)] * 5, [(90, 40, 170)] * 5]

def anchors_rgb():
    """A[mode][tint][k] -> RGB"""
    A = [[None] * 4 for _ in range(4)]
    A[0] = [FAM['M0'], FAM['M1'], FAM['M2'], [ORANGE] * 5]
    A[1] = [FAM['D0'], FAM['D1'], FAM['D2'], [ORANGE] * 5]
    A[2] = [FAM['Yf'], FAM['Af'], FAM['Of'], [ORANGE] * 5]
    A[3] = COOL
    return A

def rgb_to_ycc(r, g, b):
    r, g, b = r / 255.0, g / 255.0, b / 255.0
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return y, (b - y) / 1.772, (r - y) / 1.402

def precomp(rgb):
    """10-bit (Y, U=Cr, V=Cb) with the luma pre-compensated for the 13/16 output scale."""
    y, cb, cr = rgb_to_ycc(*rgb)
    ys = y * 16 / 13
    if ys > 1.0:
        if math.hypot(cb, cr) > 0.15:
            # re-solve chroma at the displayed (capped) luma: least squares in RGB
            yc = 13 / 16
            t = [c / 255.0 - yc for c in rgb]
            # RGB - yc = [1.402 Cr, -.344136 Cb - .714136 Cr, 1.772 Cb]
            a11 = 0.344136 ** 2 + 1.772 ** 2; a12 = 0.344136 * 0.714136; a22 = 1.402 ** 2 + 0.714136 ** 2
            b1 = -0.344136 * t[1] + 1.772 * t[2]; b2 = 1.402 * t[0] - 0.714136 * t[1]
            det = a11 * a22 - a12 * a12
            cb = (b1 * a22 - a12 * b2) / det
            cr = (a11 * b2 - a12 * b1) / det
        ys = 1.0
    cb = max(-0.5, min(0.5, cb)); cr = max(-0.5, min(0.5, cr))
    Y = int(round(64 + ys * 876)); U = int(round(512 + cr * 896)); V = int(round(512 + cb * 896))
    return max(64, min(940, Y)), max(64, min(960, U)), max(64, min(960, V))

def anc_table():
    A = anchors_rgb()
    out = []
    for m in range(4):
        for t in range(4):
            for k in range(8):
                out.append(precomp(A[m][t][min(k, 4)]))
    return out

RING = {0: (0.955, 16), 1: (0.94, 14), 2: (0.92, 12), 3: (0.89, 10), 4: (0.85, 8)}

def slw_table():
    out = []
    for s in range(16):
        for d in range(64):
            if s in RING:
                r, P = RING[s]
                tap = 1.0 if d < 40 else 0.5 * (1 + math.cos(math.pi * (d - 40) / 23))
                v = int(round(255 * r ** d * math.cos(math.pi * d / P) * tap))
                out.append(max(-255, min(255, v)) if d < 63 else 0)
                continue
            a = {5: 1.0, 6: 0.4, 7: 0.2}.get(s, 2.0 ** (-0.4 * s))
            out.append(int(round(255 * (1 - a) ** d)) if a < 1 else (255 if d == 0 else 0))
    return out

def exp_table():
    return [int(round(512 * 2.0 ** (i / 256.0))) for i in range(256)]

def sin_table():
    return [int(round(255 * math.sin(2 * math.pi * i / 256))) for i in range(256)]

def zt_table():
    return [int(ZT[r][c]) for r in range(16) for c in range(64)]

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


def slv(v, w):
    return '"' + format(v & ((1 << w) - 1), '0%db' % w) + '"'

def emit(name, typ, vals, w, per=8):
    lines = ['    constant %s : %s := (' % (name, typ)]
    for i in range(0, len(vals), per):
        chunk = ', '.join(slv(v, w) for v in vals[i:i + per])
        lines.append('        ' + chunk + (',' if i + per < len(vals) else ''))
    lines.append('    );')
    return '\n'.join(lines)

def main():
    anc = [(y << 20) | (u << 10) | v for (y, u, v) in anc_table()]
    txt = [
        '-- Generated by marmalade.py -- do not edit.',
        'library ieee;', 'use ieee.std_logic_1164.all;', '',
        'package marmalade_pkg is',
        '    type t_zt is array (0 to 1023) of std_logic_vector(3 downto 0);',
        '    type t_anc is array (0 to 127) of std_logic_vector(29 downto 0);',
        '    type t_slw is array (0 to 1023) of std_logic_vector(8 downto 0);',
        '    type t_exp is array (0 to 255) of std_logic_vector(9 downto 0);',
        '    type t_sin is array (0 to 255) of std_logic_vector(8 downto 0);',
        emit('C_ZT', 't_zt', zt_table(), 4, 16),
        emit('C_ANC', 't_anc', anc, 30, 4),
        emit('C_SLW', 't_slw', slw_table(), 9, 16),
        emit('C_EXP', 't_exp', exp_table(), 10, 16),
        emit('C_SIN', 't_sin', sin_table(), 9, 16),
        '\n'.join(kpal_vhdl(True)),   # the shell scales luma 13/16 after the palette stage
        'end package marmalade_pkg;', '',
    ]
    with open(os.path.join(HERE, 'marmalade_pkg.vhd'), 'w') as f:
        f.write('\n'.join(txt))

if __name__ == '__main__':
    main()
