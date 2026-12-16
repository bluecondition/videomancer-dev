#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CUPOLA v0.3.0 - build hook.  Writes cupola_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).

Fitted to the clip WIN_20230907_00_18_59 at 5.5 s (see .heirloom_work/rb_cupola/notes.md).  The still is an RGB
patch: each colour channel carries one layer.
  R  ovals    P_R( u1^2 + vR(y) )                        u1 = fold of the 325 px "pillar" oscillator
  G  cupola   Gbg(y) + GX( u2 + 0.545 |y - 515| ) + GF( y - 838 + 0.137 D2 )     u2 = fold of the 940 px oscillator
  B  domes    min( key(y - 17 - 0.109 D2), key(127 - y + 0.469 D2), fade(u2) ) + BA(t3) + BX(Fd) gate(y) + Bbg(y)
  (D2 = u2^2 / 256, scaled by the Dome knob), then a horizontal high-boost per channel and an RGB -> YCrCb matrix.

Package contents (all tables also read by imodel.py):
  C_CU_LT   512 x 32 {vR 12 signed (512 = 1.0), Gbg 8, Bbg 6 (x4), gate 6 (/64)}: index = line * 512 / 1080
  C_CU_PR   512 x 8  R profile: address a <-> FR = 8 a - 1280
  C_CU_GX   512 x 16 {Gx 8 signed, Bx 8}: address = Fd / 2 (Fd: 512 = 1.0 = the cusp)
  C_CU_GF   512 x 16 {Gf 8 signed, Ba 8}: address = t3 + 128 (t3 in lines)
  C_CU_MR / MG / MB  256 x 32 {Y 10, Cr 11 signed, Cb 11 signed}: each channel's share of the BT.601 matrix
  C_KPAL    512 x 16  K5 Palette steps 2..9 (v0.3.0, the shared Heirloom snippet below, pasted unchanged)
Colours are in the hardware convention (U register = Cr, V register = Cb).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# fitted R layer (.heirloom_work/rb_cupola/vfit.py: per-row Viterbi fit of v with h = u1^2, profile by binning)
VR = [
    -724, -724, -724, -724, -724, -724, -724, -724, -724, -727, -730, -735, -737, -742, -745, -745, -748, -748, -748, -748, -750, -750, -750, -750,
    -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750,
    -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750,
    -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750,
    -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750,
    -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750,
    -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750,
    -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750,
    -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750,
    -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -750, -748, -748,
    -748, -748, -748, -748, -745, -745, -745, -742, -742, -742, -740, -737, -737, -735, -735, -735, -732, -732, -732, -730, -730, -730, -727, -724,
    -722, -719, -719, -717, -717, -714, -714, -712, -712, -712, -709, -709, -707, -704, -701, -699, -699, -699, -696, -694, -691, -689, -686, -325,
    -325, -323, -320, -320, -317, -315, -312, -310, -305, -302, -302, -300, -300, -294, -289, -287, -284, -282, -276, -274, -271, -269, -264, -259,
    90, 95, 100, 108, 110, 113, 420, 422, 425, 428, 428, 428, 428, 428, 430, 435, 438, 443, 445, 448, 448, 453, 453, 453,
    453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453, 453,
    453, 453, 451, 445, 438, 430, 428, 428, 425, 420, 108, 95, 87, -266, -274, -287, -294, -302, -302, -307, -315, -320, -325, -325,
    -330, -335, -340, -343, -348, -351, -356, -361, -361, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374,
    -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -374, -369, -361, -361, -356, -348, -348,
    -343, -338, -335, -328, -325, -325, -320, -315, -305, -302, -302, -297, -289, -282, -279, -274, 87, 95, 105, 420, 425, 428, 428, 430,
    438, 445, 451, 453, 456, 456, 456, 458, 458, 458, 458, 458, 458, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461,
    461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461, 461,
    461, 461, 461, 461, 461, 461, 461, 461,
]
PR = [
    245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245,
    245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245,
    245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 245, 248, 248, 250, 252,
    253, 253, 253, 253, 252, 251, 250, 245, 241, 232, 225, 223, 222, 221, 215, 213, 210, 207, 209, 210, 209, 210, 211, 214,
    216, 218, 222, 221, 229, 234, 239, 241, 243, 246, 249, 250, 252, 251, 253, 253, 253, 250, 244, 247, 246, 246, 247, 245,
    244, 245, 240, 238, 237, 232, 229, 225, 219, 213, 208, 188, 185, 176, 173, 172, 171, 172, 173, 175, 176, 177, 178, 180,
    185, 189, 189, 196, 205, 207, 215, 220, 227, 231, 236, 240, 242, 245, 246, 247, 247, 246, 245, 243, 238, 236, 231, 225,
    221, 215, 211, 207, 202, 191, 181, 172, 166, 165, 153, 146, 145, 142, 141, 141, 138, 135, 132, 125, 121, 117, 110, 104,
    103, 104, 109, 114, 121, 131, 144, 158, 170, 178, 192, 205, 213, 216, 223, 226, 224, 218, 209, 203, 188, 138, 105, 99,
    79, 50, 39, 38, 36, 34, 34, 33, 33, 33, 34, 33, 38, 39, 40, 46, 44, 53, 49, 63, 60, 67, 74, 83,
    88, 96, 102, 105, 113, 119, 111, 107, 103, 107, 99, 80, 81, 70, 57, 58, 45, 41, 33, 29, 27, 25, 26, 23,
    23, 23, 24, 24, 24, 24, 23, 25, 25, 24, 26, 26, 25, 25, 23, 21, 20, 25, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26, 26,
    26, 26, 26, 26, 26, 26, 26, 26,
]


def pl(x, pts):
    if x <= pts[0][0]:
        return pts[0][1]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return pts[-1][1]


GBG = [(0, .5), (14, .97), (30, .95), (40, .72), (60, .51), (100, .42), (140, .37), (220, .22), (300, .16), (420, .16),
       (520, .04), (600, .14), (640, .24), (660, .30), (700, .36), (740, .35), (760, .42), (780, .5), (800, .6),
       (830, .75), (860, .9), (1080, .9)]
GX = [(0, 0), (0.92, 0), (0.97, .38), (1.0, .45), (1.04, .30), (1.08, -.05), (1.29, -.05), (1.33, .42), (1.44, .45),
      (1.48, -.05), (1.6, -.1), (2.0, -.1)]
GF = [(-128, 0), (-120, 0), (-60, .15), (-30, .25), (-15, .65), (0, .7), (20, .6), (105, .6), (122, .05), (150, .05),
      (175, .5), (383, .5)]


def sat(v, lo, hi):
    return max(lo, min(hi, v))


def tables():
    lt = []
    for i in range(512):
        y = (i + 0.5) * 1080 / 512
        vr = VR[i] & 0xFFF
        gbg = sat(int(round(pl(y, GBG) * 255)), 0, 255)
        bbg = 32 if y < 14 else 0                         # the top strip's blue (x4 = 128)
        gate = sat(int(round(min(1.0, max(0.0, (300 - y) / 120)) * min(1.0, max(0.0, (y - 30) / 20)) * 63)), 0, 63)
        lt.append((vr << 20) | (gbg << 12) | (bbg << 6) | gate)
    gx = []
    for a in range(512):
        F = a * 2 / 512.0
        g = sat(int(round(pl(F, GX) * 255)), -128, 127)
        sd = 470 * (1 - F)
        b = 0.5 * 0.8 * (math.exp(-((sd + 150) / 14) ** 2) + math.exp(-((sd + 60) / 12) ** 2))
        gx.append(((g & 0xFF) << 8) | sat(int(round(b * 255)), 0, 255))
    gf = []
    for a in range(512):
        t = a - 128
        g = sat(int(round(pl(t, GF) * 255)), -128, 127)
        b = 0.95 * (math.exp(-((t - 6) / 9) ** 2) + math.exp(-((t - 56) / 9) ** 2))
        gf.append(((g & 0xFF) << 8) | sat(int(round(b * 255)), 0, 255))
    mats = []
    for ch in range(3):
        m = []
        for v in range(256):
            rgb = [0.0, 0.0, 0.0]; rgb[ch] = v / 255.0
            y = 0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2]
            cb = (rgb[2] - y) / 1.772; cr = (rgb[0] - y) / 1.402
            Y = int(round(y * 876)); CR = int(round(cr * 896)); CB = int(round(cb * 896))
            m.append((Y << 22) | ((CR & 0x7FF) << 11) | (CB & 0x7FF))
        mats.append(m)
    return dict(lt=lt, pr=list(PR), gx=gx, gf=gf, mr=mats[0], mg=mats[1], mb=mats[2])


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


def vhdl_array(name, typ, vals, width, hexw):
    s = ['    constant %s : %s := (' % (name, typ)]
    for i in range(0, len(vals), 8):
        chunk = ', '.join('x"%0*X"' % (hexw, v & ((1 << width) - 1)) for v in vals[i:i + 8])
        s.append('        ' + chunk + (',' if i + 8 < len(vals) else ''))
    s.append('    );')
    return '\n'.join(s)


def main():
    T = tables()
    out = ['-- generated by cupola.py: do not edit', 'library ieee;', 'use ieee.std_logic_1164.all;', '',
           'package cupola_pkg is',
           '    type t_rom512x32 is array (0 to 511) of std_logic_vector(31 downto 0);',
           '    type t_rom512x16 is array (0 to 511) of std_logic_vector(15 downto 0);',
           '    type t_rom512x8 is array (0 to 511) of std_logic_vector(7 downto 0);',
           '    type t_rom256x32 is array (0 to 255) of std_logic_vector(31 downto 0);',
           vhdl_array('C_CU_LT', 't_rom512x32', T['lt'], 32, 8),
           vhdl_array('C_CU_PR', 't_rom512x8', T['pr'], 8, 2),
           vhdl_array('C_CU_GX', 't_rom512x16', T['gx'], 16, 4),
           vhdl_array('C_CU_GF', 't_rom512x16', T['gf'], 16, 4),
           vhdl_array('C_CU_MR', 't_rom256x32', T['mr'], 32, 8),
           vhdl_array('C_CU_MG', 't_rom256x32', T['mg'], 32, 8),
           vhdl_array('C_CU_MB', 't_rom256x32', T['mb'], 32, 8),
           '\n'.join(kpal_vhdl(True)),   # the shell scales luma 13/16 after the palette stage
           'end package cupola_pkg;', '']
    with open(os.path.join(HERE, 'cupola_pkg.vhd'), 'w') as f:
        f.write('\n'.join(out))


if __name__ == '__main__':
    main()
