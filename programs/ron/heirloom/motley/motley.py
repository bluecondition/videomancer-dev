#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
MOTLEY v0.3.0 - build hook.  Writes motley_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  Fitted to the photo WIN_20220510_23_20_26 (see .heirloom_work/rb_motley/notes.md):

  u      = gL|x - 973| (left, gL = 0.984) / gR|x - 973| (right, 1.016) + 0.422 y     [|x - 973| floored at 10.5]
  g      = u + 0.00053 max(0, 710 - u)^2                    the channel oscillator's slow inner knee
  theta  = (g - 127.9) / 237.8                              channel phase (1 = one channel)
  type   = 2 * (u > 698) + parity(theta)                    A / B inside, C / D outside
  rows   = psi = -0.5796 + 2 y / 463.8 (one-way from the field-top reset, then a triangle r);
           magenta family where r > 0.386 + 4.78e-5 |x - 973|; shade = distance past the threshold, 1 at mid-row
  colour = RAMP[family][type][shade]                        eight ramps measured from the photo (m_ramps.py)

Package contents (all tables are also read by imodel.py):
  C_MT_RAMP  512 x 32  {Y10, 00 C6, H8, 000000}: index = family * 256 + type * 64 + shade (0 .. 2 in 1/32 steps)
                       polar colour: Y pre-scaled 16/13 (the shell's 13/16 output scale), capped at 940;
                       C = chroma radius / 8 (6 bits); H = hue angle (256 per turn, 0 = +Cb, 64 = +Cr)
  C_MT_KNEE  1024 x 16 the knee term in Q4 px by m = 710 - u (px): 0.00053 m^2, continued linearly past m = 710
  C_MT_CS    256 x 16  {cos, sin} of the hue angle, 8-bit signed (+-32): Cb = (C cos + 2) >> 2
  C_MT_RCP   256 x 16  1 / Tc in Q8 by k3 >> 2 (Tc = k3 / 1023), capped at 4096 (16)
  C_MT_EXP2  256 x 16  round(32768 * 2^(i/256))
  C_KPAL     512 x 16  K5 Palette steps 2..9 (v0.3.0, uniform Heirloom controls): the shared palettes, keyed on the
                       finished picture's tone band and warm / cool (the K5 Palette snippet below)
Colours are in the hardware convention (U register = Cr, V register = Cb).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

XC, S0, KA, U1, WCH, OFF, ZONE, TIP = 973.0, 0.422, 0.00053, 710, 237.8, 127.9, 698, 10.5
P0, TC0, PSI0, BOW0 = 463.8, 0.3861, -0.5796, 4.779e-5

RAMP_RGB = [   # [family 0 green, 1 magenta][type A B C D][64 shades, 0 .. 2 in 1/32 steps (bin centres)] (r, g, b)
  [
    [  # green A
      (28, 12, 7), (30, 12, 7), (32, 11, 7), (33, 11, 7), (34, 10, 7), (36, 10, 7), (39, 10, 7), (42, 10, 7),
      (44, 10, 7), (47, 10, 7), (49, 10, 6), (52, 10, 6), (55, 10, 6), (58, 10, 6), (61, 10, 6), (65, 10, 7),
      (68, 9, 8), (72, 9, 9), (74, 9, 10), (77, 9, 10), (79, 9, 11), (82, 9, 12), (86, 8, 13), (89, 8, 14),
      (92, 8, 15), (95, 8, 16), (98, 7, 18), (101, 7, 19), (104, 7, 20), (108, 7, 21), (111, 7, 22), (114, 7, 24),
      (117, 7, 25), (120, 7, 27), (123, 7, 28), (126, 6, 30), (129, 6, 32), (132, 6, 33), (135, 6, 34), (138, 6, 35),
      (142, 6, 37), (145, 6, 39), (149, 5, 41), (152, 5, 43), (155, 5, 44), (158, 4, 46), (161, 4, 48), (164, 4, 50),
      (168, 3, 51), (171, 3, 53), (174, 3, 54), (177, 3, 56), (180, 3, 58), (184, 3, 59), (188, 2, 60), (192, 2, 61),
      (195, 2, 63), (197, 2, 65), (199, 2, 67), (202, 2, 69), (203, 2, 71), (205, 2, 72), (207, 2, 73), (208, 2, 75),
    ],
    [  # green B
      (18, 173, 6), (19, 176, 5), (20, 179, 4), (20, 183, 2), (19, 187, 1), (21, 190, 0), (24, 192, 0), (27, 194, 0),
      (29, 196, 0), (32, 197, 0), (34, 198, 0), (37, 199, 0), (41, 199, 0), (45, 200, 0), (48, 200, 0), (51, 200, 1),
      (54, 200, 1), (57, 200, 2), (60, 200, 3), (62, 200, 4), (65, 200, 5), (68, 200, 6), (71, 200, 8), (74, 200, 9),
      (78, 200, 11), (81, 200, 12), (85, 200, 13), (88, 200, 14), (91, 200, 15), (93, 201, 16), (96, 201, 17), (100, 202, 19),
      (104, 202, 22), (108, 203, 24), (111, 203, 25), (113, 203, 26), (116, 203, 28), (120, 203, 29), (123, 203, 31), (127, 203, 32),
      (131, 203, 34), (134, 203, 35), (138, 203, 36), (141, 203, 37), (144, 203, 38), (146, 203, 39), (149, 203, 40), (153, 203, 43),
      (156, 203, 45), (160, 203, 48), (163, 203, 49), (167, 202, 50), (171, 202, 52), (174, 202, 53), (176, 202, 54), (179, 202, 55),
      (181, 202, 57), (183, 203, 59), (185, 204, 61), (187, 204, 64), (189, 204, 65), (191, 205, 67), (193, 205, 69), (195, 205, 72),
    ],
    [  # green C
      (115, 185, 172), (113, 187, 171), (111, 188, 170), (110, 189, 170), (108, 191, 170), (106, 192, 169), (103, 194, 167), (100, 195, 166),
      (97, 196, 164), (94, 196, 163), (90, 197, 161), (87, 197, 160), (83, 197, 158), (79, 198, 156), (76, 198, 155), (73, 198, 153),
      (69, 198, 151), (66, 198, 149), (63, 198, 148), (60, 198, 146), (57, 198, 144), (54, 198, 143), (51, 198, 141), (48, 198, 139),
      (44, 198, 137), (40, 198, 135), (37, 198, 133), (34, 198, 131), (34, 198, 131), (34, 199, 131), (34, 199, 131), (31, 200, 130),
      (29, 200, 130), (26, 201, 129), (23, 201, 128), (20, 201, 126), (17, 201, 124), (14, 201, 123), (12, 201, 121), (10, 201, 119),
      (8, 201, 117), (6, 201, 115), (4, 202, 113), (2, 202, 111), (1, 202, 110), (1, 202, 108), (0, 202, 106), (0, 202, 104),
      (0, 202, 103), (0, 202, 101), (0, 202, 99), (0, 203, 97), (0, 203, 96), (0, 203, 93), (0, 203, 91), (0, 203, 89),
      (0, 203, 87), (0, 203, 85), (0, 203, 83), (0, 203, 80), (0, 203, 78), (0, 204, 75), (0, 204, 73), (0, 204, 72),
    ],
    [  # green D
      (125, 4, 175), (123, 4, 174), (121, 4, 173), (120, 4, 173), (119, 4, 172), (117, 4, 171), (115, 4, 170), (112, 4, 169),
      (109, 4, 167), (105, 4, 165), (102, 5, 163), (98, 5, 162), (95, 5, 160), (92, 6, 158), (89, 6, 157), (86, 6, 155),
      (83, 6, 153), (80, 6, 151), (77, 6, 150), (74, 7, 148), (71, 7, 146), (68, 7, 145), (66, 7, 144), (63, 7, 143),
      (60, 7, 141), (57, 7, 139), (54, 8, 137), (52, 8, 136), (51, 8, 136), (51, 8, 136), (50, 8, 136), (49, 8, 135),
      (47, 8, 134), (46, 8, 133), (44, 8, 132), (41, 9, 130), (39, 9, 128), (36, 9, 127), (34, 9, 126), (32, 9, 125),
      (30, 9, 124), (27, 9, 123), (24, 9, 122), (21, 9, 120), (20, 9, 118), (18, 9, 116), (16, 9, 114), (15, 9, 113),
      (15, 10, 113), (14, 10, 112), (13, 10, 110), (13, 9, 107), (12, 9, 105), (12, 9, 103), (11, 10, 101), (10, 10, 99),
      (10, 10, 97), (10, 10, 95), (9, 10, 93), (9, 10, 91), (9, 10, 89), (10, 10, 87), (10, 10, 85), (10, 10, 83),
    ],
  ],
  [
    [  # magenta A
      (141, 166, 184), (145, 163, 185), (148, 159, 186), (151, 157, 188), (154, 154, 190), (157, 151, 191), (161, 147, 192), (164, 144, 193),
      (169, 140, 194), (174, 134, 195), (179, 130, 196), (184, 125, 196), (188, 120, 196), (192, 116, 197), (195, 112, 197), (197, 108, 197),
      (200, 103, 198), (202, 99, 198), (203, 95, 198), (203, 90, 197), (204, 85, 197), (204, 81, 197), (205, 77, 197), (206, 72, 197),
      (206, 68, 197), (206, 63, 197), (206, 59, 198), (206, 55, 198), (206, 50, 198), (206, 45, 199), (206, 40, 199), (207, 36, 199),
      (207, 31, 199), (207, 26, 199), (207, 22, 200), (207, 17, 200), (208, 13, 200), (208, 8, 200), (208, 4, 201), (208, 0, 201),
      (208, 0, 201), (208, 0, 201), (209, 0, 201), (209, 0, 202), (209, 0, 202), (209, 0, 202), (209, 0, 202), (210, 0, 203),
      (210, 0, 203), (210, 0, 203), (210, 0, 203), (210, 0, 203), (211, 0, 204), (211, 0, 204), (211, 0, 204), (211, 0, 204),
      (211, 0, 205), (211, 0, 205), (212, 0, 205), (212, 0, 205), (212, 0, 205), (212, 0, 206), (212, 0, 206), (213, 0, 206),
    ],
    [  # magenta B
      (151, 0, 190), (154, 1, 191), (158, 3, 192), (161, 5, 193), (164, 7, 195), (168, 9, 195), (172, 12, 196), (176, 15, 197),
      (180, 19, 197), (185, 22, 197), (189, 26, 198), (193, 29, 198), (196, 33, 198), (198, 37, 198), (201, 41, 198), (202, 46, 198),
      (204, 51, 198), (205, 56, 198), (205, 60, 198), (206, 64, 197), (206, 69, 197), (206, 73, 197), (205, 77, 197), (205, 82, 197),
      (205, 86, 197), (204, 91, 197), (203, 96, 197), (203, 100, 197), (203, 105, 197), (203, 109, 196), (203, 114, 196), (202, 118, 196),
      (202, 123, 196), (202, 127, 196), (201, 132, 196), (201, 136, 196), (201, 141, 196), (200, 145, 196), (200, 150, 196), (199, 154, 195),
      (199, 159, 195), (199, 163, 195), (198, 168, 195), (198, 172, 195), (198, 177, 195), (197, 181, 195), (197, 186, 195), (197, 190, 195),
      (196, 195, 195), (196, 199, 195), (196, 204, 194), (195, 208, 194), (195, 213, 194), (195, 217, 194), (194, 222, 194), (194, 222, 194),
      (194, 222, 194), (193, 222, 194), (193, 222, 194), (193, 222, 194), (192, 222, 193), (192, 222, 193), (192, 222, 193), (191, 222, 193),
    ],
    [  # magenta C
      (20, 11, 9), (19, 12, 9), (17, 13, 9), (15, 13, 8), (14, 13, 8), (12, 14, 8), (11, 16, 8), (10, 17, 8),
      (9, 20, 8), (8, 23, 8), (7, 26, 7), (7, 29, 7), (7, 33, 7), (6, 37, 7), (6, 40, 7), (5, 45, 7),
      (5, 49, 6), (4, 54, 6), (4, 58, 6), (3, 62, 5), (3, 67, 5), (3, 70, 5), (2, 74, 4), (1, 77, 4),
      (1, 81, 4), (1, 86, 4), (1, 91, 4), (1, 95, 4), (1, 100, 4), (0, 105, 3), (0, 109, 3), (0, 113, 3),
      (0, 117, 3), (0, 122, 3), (0, 126, 2), (0, 130, 2), (0, 135, 2), (0, 139, 2), (0, 143, 2), (0, 147, 1),
      (0, 152, 1), (0, 156, 1), (0, 160, 1), (0, 165, 1), (0, 169, 0), (0, 173, 0), (0, 178, 0), (0, 182, 0),
      (0, 186, 0), (0, 191, 0), (0, 195, 0), (0, 199, 0), (0, 204, 0), (0, 208, 0), (0, 212, 0), (0, 216, 0),
      (0, 221, 0), (0, 222, 0), (0, 222, 0), (0, 222, 0), (0, 222, 0), (0, 222, 0), (0, 222, 0), (0, 222, 0),
    ],
    [  # magenta D
      (8, 163, 3), (7, 161, 3), (6, 159, 2), (4, 159, 2), (2, 159, 1), (1, 157, 1), (0, 153, 1), (0, 150, 1),
      (0, 146, 1), (0, 140, 1), (0, 136, 1), (0, 131, 1), (0, 127, 1), (0, 123, 2), (0, 119, 2), (0, 115, 2),
      (0, 111, 3), (0, 107, 3), (0, 103, 3), (1, 98, 4), (1, 93, 4), (1, 88, 4), (2, 84, 4), (2, 79, 4),
      (2, 75, 4), (2, 71, 4), (3, 68, 5), (3, 64, 5), (3, 60, 5), (4, 56, 5), (4, 51, 5), (4, 47, 5),
      (5, 43, 5), (5, 39, 5), (5, 35, 6), (6, 31, 6), (6, 27, 6), (6, 23, 6), (7, 19, 6), (7, 15, 6),
      (7, 11, 6), (7, 7, 6), (8, 3, 7), (8, 0, 7), (8, 0, 7), (9, 0, 7), (9, 0, 7), (9, 0, 7),
      (10, 0, 7), (10, 0, 7), (10, 0, 8), (11, 0, 8), (11, 0, 8), (11, 0, 8), (12, 0, 8), (12, 0, 8),
      (12, 0, 8), (12, 0, 8), (13, 0, 9), (13, 0, 9), (13, 0, 9), (14, 0, 9), (14, 0, 9), (14, 0, 9),
    ],
  ],
]


def rgb_to_ycc(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return y, (b - y) / 1.772, (r - y) / 1.402


def ramp_word(rgb):
    y, cb, cr = rgb_to_ycc(rgb)
    y10 = 64 + y * 876
    yp = min(940, int(round(64 + (y10 - 64) * 16.0 / 13.0)))
    cb10, cr10 = cb * 896, cr * 896
    rad = math.hypot(cb10, cr10)
    c6 = min(63, int(round(rad / 8)))
    h8 = int(round(math.atan2(cr10, cb10) * 128 / math.pi)) & 255
    return (yp << 22) | (c6 << 14) | (h8 << 6)


def ramp_rom():
    out = []
    for fam in (0, 1):
        for ty in range(4):
            for i in range(64):
                out.append(ramp_word(RAMP_RGB[fam][ty][i]))
    return out


def knee_rom():
    out = []
    slope = 2 * KA * U1
    for m in range(1024):
        if m <= U1:
            k = KA * m * m
        else:
            k = KA * U1 * U1 + slope * (m - U1)
        out.append(int(round(k * 16)))
    return out


def cs_rom():
    out = []
    for i in range(256):
        a = 2 * math.pi * i / 256
        c = int(round(32 * math.cos(a))) & 255
        s = int(round(32 * math.sin(a))) & 255
        out.append((c << 8) | s)
    return out


def rcp_rom():
    return [min(4096, int(round(256 * 1023.0 / (4 * i + 1.5)))) for i in range(256)]


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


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


def vhd_table(name, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of std_logic_vector(%d downto 0);" % ("t_" + name.lower(), depth - 1, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % (width // 4, v) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by motley.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package motley_pkg is",
             vhd_table("C_MT_RAMP", 512, 32, ramp_rom()),
             vhd_table("C_MT_KNEE", 1024, 16, knee_rom()),
             vhd_table("C_MT_CS", 256, 16, cs_rom()),
             vhd_table("C_MT_RCP", 256, 16, rcp_rom()),
             vhd_table("C_MT_EXP2", 256, 16, exp2_rom())]
    parts.extend(kpal_vhdl(True))   # the output stage scales luma 13/16 after the palette stage
    parts += ["end package motley_pkg;", ""]
    with open(os.path.join(HERE, "motley_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
