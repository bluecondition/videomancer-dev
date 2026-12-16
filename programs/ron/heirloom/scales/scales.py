#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
SCALES v0.2.0 - build hook.  Writes scales_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).

Fitted to the still WIN_20230712_00_46_37 @ 2.5 s (see .heirloom_work/rb_scales/notes.md):

  phase  = f(y) (x + 194.8) + 0.455 + bend   a sawtooth VCO hard-synced 194.8 px before the picture, its
           f(y) = (1/177) (1 - B d^2)      frequency bent by a V parabola (d = (y - 494.8) / 540,
                                           B = 0.272 above / 0.206 below)
  key    = cyan where saw > k, k = Kc - Dk tri(lobes) - A sin(wave) + 0.263 x/1000 +- 0.093 (alternate scales)
  colour = ROWS[P][saw] (6 rows, dithered between neighbours), P = 82 + 106 |sin(pi (y - 533) / 510)| - 43 x/1000 + ...
           (P / 200 * 5 = the row), the rows are the still's medians re-phased on the measured lines

Package contents (also read by .heirloom_work/rb_scales/imodel.py):
  C_SC_LUT  1024 x 32 {Y, U, V, 00}: pal * 512 + row * 64 + saw (rows 0 .. 5 olive .. pink; 6, 7 = 5)
  C_SC_KEY  128 x 32  key fill: pal * 64 + level (cyan ramp; Reef = the complementary hue)
  C_SC_EXP2 256 x 16  round(32768 * 2^(i / 256))
  C_SC_SIN  256 x 16  round(32767 * sin(2 pi i / 256)), two's complement
  C_KPAL    512 x 16  the K5 Palette's eight shared steps (v0.2.0; the kpal_snippet below, post13)
Colours are in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 for the shell's
13/16 output scale, capped at 940.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROWS = [
    [(101, 25, 44), (102, 45, 45), (108, 65, 40), (111, 76, 34), (111, 80, 31), (109, 80, 30), (108, 79, 32), (107, 78, 34), (107, 78, 34), (108, 78, 35), (111, 78, 36), (115, 79, 38), (121, 81, 41), (124, 84, 42), (125, 86, 41), (124, 88, 38), (120, 88, 34), (115, 89, 28), (112, 90, 22), (109, 92, 17), (108, 94, 12), (108, 96, 7), (108, 98, 4), (110, 100, 2), (112, 102, 2), (115, 104, 1), (119, 106, 0), (123, 108, 0), (127, 110, 2), (130, 112, 4), (131, 111, 5), (132, 108, 6), (137, 105, 8), (144, 106, 8), (150, 107, 8), (156, 104, 8), (162, 97, 10), (168, 87, 13), (173, 77, 16), (177, 68, 18), (181, 61, 20), (186, 56, 20), (190, 51, 21), (194, 47, 21), (197, 40, 20), (198, 34, 19), (198, 30, 18), (195, 28, 19), (191, 29, 21), (189, 32, 24), (188, 36, 26), (187, 41, 30), (186, 46, 35), (184, 50, 40), (182, 52, 46), (181, 54, 50), (182, 54, 52), (184, 52, 51), (186, 44, 44), (184, 33, 35), (175, 24, 26), (158, 17, 25), (136, 15, 32), (113, 15, 40)],
    [(107, 24, 36), (111, 48, 43), (121, 69, 47), (127, 79, 49), (128, 82, 52), (126, 81, 54), (123, 80, 57), (120, 78, 60), (117, 78, 62), (115, 78, 62), (113, 77, 62), (112, 77, 62), (112, 77, 62), (112, 78, 62), (113, 80, 60), (113, 81, 58), (114, 83, 56), (116, 85, 52), (119, 88, 48), (122, 90, 45), (122, 92, 40), (122, 94, 35), (122, 96, 30), (122, 98, 23), (123, 100, 17), (123, 104, 11), (124, 107, 6), (126, 109, 4), (128, 111, 3), (130, 112, 2), (132, 112, 0), (132, 112, 0), (132, 109, 0), (134, 107, 0), (136, 106, 0), (136, 107, 0), (136, 108, 0), (137, 109, 0), (139, 110, 2), (142, 110, 5), (144, 108, 8), (146, 102, 12), (150, 95, 14), (156, 88, 16), (161, 83, 18), (166, 77, 21), (170, 72, 24), (173, 66, 26), (176, 61, 26), (180, 56, 26), (183, 53, 25), (185, 51, 25), (186, 49, 26), (187, 48, 28), (186, 47, 29), (185, 48, 30), (185, 46, 32), (185, 43, 32), (185, 36, 30), (184, 27, 24), (178, 20, 18), (166, 15, 16), (146, 12, 20), (122, 14, 28)],
    [(110, 29, 24), (120, 54, 38), (137, 78, 48), (146, 94, 55), (150, 100, 62), (151, 102, 67), (152, 102, 72), (152, 100, 76), (152, 99, 80), (152, 99, 83), (152, 99, 84), (152, 99, 85), (152, 99, 85), (152, 100, 84), (152, 100, 82), (152, 102, 78), (152, 103, 73), (152, 105, 70), (150, 106, 66), (149, 106, 64), (149, 107, 60), (149, 109, 57), (149, 110, 54), (150, 112, 50), (150, 114, 47), (151, 116, 44), (151, 117, 39), (151, 119, 35), (150, 120, 30), (149, 121, 26), (149, 123, 22), (149, 126, 17), (149, 126, 12), (149, 126, 7), (149, 124, 3), (149, 123, 1), (149, 123, 1), (150, 124, 1), (149, 125, 2), (148, 125, 3), (149, 125, 3), (149, 125, 2), (149, 123, 2), (149, 119, 2), (150, 112, 2), (151, 104, 3), (154, 96, 4), (156, 88, 6), (156, 81, 7), (156, 73, 9), (155, 66, 11), (154, 60, 14), (155, 56, 16), (155, 52, 17), (155, 52, 19), (155, 52, 21), (156, 53, 24), (156, 52, 26), (157, 48, 26), (158, 42, 23), (157, 34, 19), (152, 28, 14), (140, 22, 12), (121, 20, 14)],
    [(106, 34, 29), (132, 62, 49), (161, 92, 70), (175, 109, 84), (180, 116, 94), (182, 118, 101), (183, 117, 107), (183, 115, 112), (184, 114, 116), (184, 113, 118), (184, 112, 120), (184, 111, 121), (184, 111, 121), (184, 111, 120), (183, 111, 119), (183, 111, 118), (183, 112, 116), (183, 113, 114), (183, 114, 112), (183, 115, 110), (183, 116, 107), (183, 117, 104), (183, 118, 100), (182, 119, 97), (182, 120, 93), (182, 122, 89), (182, 123, 85), (181, 124, 81), (180, 126, 78), (179, 127, 74), (178, 128, 71), (177, 129, 67), (177, 129, 64), (177, 130, 62), (176, 131, 58), (176, 133, 54), (176, 134, 51), (176, 136, 48), (174, 137, 45), (173, 138, 42), (172, 138, 40), (172, 139, 37), (170, 139, 34), (170, 139, 32), (168, 139, 30), (165, 138, 27), (163, 137, 25), (160, 134, 22), (156, 128, 21), (153, 118, 21), (150, 108, 22), (148, 100, 23), (146, 92, 25), (144, 83, 26), (141, 74, 28), (137, 68, 29), (132, 65, 31), (129, 63, 32), (126, 60, 33), (123, 54, 34), (121, 48, 32), (119, 40, 28), (113, 32, 22), (104, 26, 20)],
    [(98, 39, 39), (132, 64, 64), (170, 94, 93), (190, 112, 113), (198, 121, 125), (201, 123, 134), (202, 123, 140), (203, 122, 144), (203, 120, 146), (203, 119, 148), (203, 118, 150), (203, 117, 151), (203, 117, 151), (203, 117, 150), (203, 117, 150), (202, 118, 148), (202, 118, 147), (202, 119, 146), (202, 119, 144), (202, 120, 142), (201, 121, 140), (201, 122, 137), (200, 124, 135), (200, 125, 132), (200, 126, 129), (200, 128, 126), (200, 129, 123), (200, 130, 119), (199, 132, 115), (199, 133, 111), (198, 134, 107), (198, 136, 103), (198, 137, 100), (197, 138, 96), (197, 139, 92), (196, 140, 89), (196, 141, 85), (195, 141, 82), (195, 140, 80), (195, 139, 78), (195, 139, 76), (194, 139, 74), (192, 139, 72), (190, 139, 69), (187, 138, 66), (183, 137, 62), (180, 136, 59), (180, 135, 57), (179, 136, 55), (176, 137, 53), (170, 134, 52), (165, 127, 50), (161, 122, 50), (157, 118, 50), (151, 112, 48), (144, 106, 46), (136, 99, 43), (127, 92, 42), (119, 85, 42), (113, 78, 43), (108, 71, 42), (103, 62, 38), (97, 49, 33), (91, 36, 30)],
    [(108, 52, 39), (137, 69, 59), (171, 96, 87), (188, 114, 107), (196, 122, 122), (198, 124, 132), (199, 123, 140), (199, 121, 144), (200, 119, 147), (200, 118, 150), (200, 116, 154), (200, 116, 156), (200, 115, 156), (200, 115, 156), (201, 115, 156), (201, 115, 156), (200, 115, 155), (200, 115, 154), (200, 116, 153), (200, 118, 151), (200, 118, 149), (200, 119, 148), (199, 120, 146), (199, 121, 144), (199, 122, 142), (199, 123, 140), (199, 123, 137), (199, 123, 134), (198, 124, 131), (198, 125, 128), (197, 126, 126), (197, 127, 123), (198, 128, 119), (198, 130, 116), (197, 132, 113), (197, 134, 110), (197, 135, 107), (197, 136, 104), (197, 138, 101), (196, 140, 97), (196, 142, 94), (196, 143, 91), (196, 143, 88), (195, 143, 84), (194, 142, 81), (194, 142, 78), (194, 142, 76), (195, 144, 73), (195, 145, 70), (194, 146, 66), (194, 147, 62), (193, 148, 58), (186, 146, 55), (175, 138, 52), (165, 128, 50), (160, 121, 47), (154, 116, 44), (146, 109, 42), (138, 102, 41), (131, 95, 41), (124, 86, 40), (117, 75, 39), (111, 64, 36), (104, 54, 34)]]

KEY = dict(l0=95.0, l1=180.0, lmax=235.0, r=25.0)    # cyan fill: G = B = l0 + l1 d (d = saw - k), R = r
REEF_ANG, REEF_SAT = math.pi, 1.0                     # Reef: the complementary hue (CbCr plane rotated 180 deg)


def ycc(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return y, (b - y) / 1.772, (r - y) / 1.402


def rot(rgb, ang, sat):
    y, cb, cr = ycc(rgb)
    c, s = math.cos(ang), math.sin(ang)
    return y, (cb * c - cr * s) * sat, (cb * s + cr * c) * sat


def hw10(y, cb, cr):
    """Y' 0..1, Cb, Cr -> hardware (Y pre-scaled 16/13, capped 940; U = Cr, V = Cb)"""
    yy = 64 + y * 876
    yy = 64 + (yy - 64) * 16.0 / 13.0
    yy = max(64, min(940, int(round(yy))))
    u = max(4, min(1020, int(round(512 + cr * 896))))
    v = max(4, min(1020, int(round(512 + cb * 896))))
    return yy, u, v


def word(t):
    y, u, v = t
    return (y << 22) | (u << 12) | (v << 2)


def colour(rgb, pal):
    if pal == 0:
        return hw10(*ycc(rgb))
    return hw10(*rot(rgb, REEF_ANG, REEF_SAT))


def key_rgb(i):
    d = i / 64.0
    lv = max(0.0, min(KEY['lmax'], KEY['l0'] + KEY['l1'] * d))
    return (KEY['r'], lv, lv)


def lut_words():
    out = []
    for pal in range(2):
        for i in range(8):
            r = ROWS[min(i, 5)]
            for s in range(64):
                out.append(word(colour(r[s], pal)))
    return out


def tables():
    lut = lut_words()
    key = [word(colour(key_rgb(i), pal)) for pal in range(2) for i in range(64)]
    exp2 = [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]
    sin = [int(round(32767 * math.sin(2 * math.pi * i / 256.0))) & 0xFFFF for i in range(256)]
    return lut, key, exp2, sin


def vhd_array(name, typ, vals, width):
    digits = (width + 3) // 4
    body = ',\n'.join('        ' + ', '.join('x"%0*X"' % (digits, v) for v in vals[i:i + 8]) for i in range(0, len(vals), 8))
    return '    constant %s : %s := (\n%s);\n' % (name, typ, body)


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


def main():
    lut, key, exp2, sin = tables()
    s = ['-- Generated by scales.py (Scales v0.2.0): do not edit; edit scales.py and rebuild.',
         'library ieee;', 'use ieee.std_logic_1164.all;', 'use ieee.numeric_std.all;', '',
         'package scales_pkg is',
         '    type t_sc_w32_1k is array (0 to 1023) of std_logic_vector(31 downto 0);',
         '    type t_sc_w32_128 is array (0 to 127) of std_logic_vector(31 downto 0);',
         '    type t_sc_u16_256 is array (0 to 255) of unsigned(15 downto 0);',
         '    type t_sc_s16_256 is array (0 to 255) of signed(15 downto 0);']
    s.append(vhd_array('C_SC_LUT', 't_sc_w32_1k', lut, 32))
    s.append(vhd_array('C_SC_KEY', 't_sc_w32_128', key, 32))
    s.append(vhd_array('C_SC_EXP2', 't_sc_u16_256', exp2, 16).replace('x"', 'x"'))
    s.append(vhd_array('C_SC_SIN', 't_sc_s16_256', sin, 16))
    s.append('\n'.join(kpal_vhdl(True)))   # v0.2.0 K5 Palette; the shell scales luma 13/16 after the palette stage
    s.append('end package scales_pkg;')
    txt = '\n'.join(s) + '\n'
    # unsigned / signed constants from hex: wrap the literals for the numeric_std types
    txt = txt.replace('t_sc_u16_256 := (', 't_sc_u16_256 := (').replace('t_sc_s16_256 := (', 't_sc_s16_256 := (')
    with open(os.path.join(HERE, 'scales_pkg.vhd'), 'w') as f:
        f.write(txt)


if __name__ == '__main__':
    main()
