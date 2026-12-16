#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
PEBBLE v0.2.0 - build hook.  Writes pebble_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).

Fitted to the still WIN_20230731_01_19_22 at 0.5 s (see .heirloom_work/rb_pebble/notes.md):

  u     = frac((x - Xc) g(y) + phi0)        a horizontal ramp from a point left of the screen (Xc = -193 px)
          g(y) = a + b cos(2 pi (y - yv) / 1750)   multiplied by DC + a vertical cosine (a = 0.0026148 /px,
                                                   b / a = 0.144, yv = 558 scrolling down ~75 lines/s)
  rows  = a vertical square wave, 63.75 lines, B rows where frac((y - 38) / 63.75) < 1/2
  fire  = FIRE_A / FIRE_B (the photo's colouriser per row type, measured as medians over u, 256 bins)
  key   = |u - 0.5215| < 0.1345 on A rows, |u - 0.58| < 0.025 on B rows: a window onto the blue layer
  blue  = a two-copy mirrored figure layer (axes x = 525 + 960 k): COOL inside |x - axis| < side + 90,
          GREEN outside, indexed by a chevron field
  veil  = the figure keyed in from the top, its bottom a crown of rounded tongues (period 115 px) with a
          yellow outline

Package contents (all tables also read by imodel.py):
  C_PB_EXP2   256 x 16   round(32768 * 2^(i/256))
  C_PB_COS    1024 x 16  round(32767 cos(2 pi i / 1024)), signed
  C_PB_FIRE   512 x 32   {Y, U, V, 00}: index = rowB * 256 + u8
  C_PB_BLUE   256 x 32   {Y, U, V, 00}: index = outer * 128 + p7 (COOL / GREEN cycles, linear blends)
  C_PB_CROWN  256 x 8    round(255 (2 f - 1)^2), f = (i + 1/2) / 256: the crown tongue depth profile
  C_KPAL      512 x 16   the K5 Palette's eight shared steps (v0.2.0; the kpal_snippet below, post13)
Colours are in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 for the shell's
13/16 output scale, capped at 940 (drawn whites ~777).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

COOL = [(10, 75, 225), (19, 19, 252), (83, 6, 248), (161, 5, 239), (241, 0, 241),
        (242, 7, 136), (244, 8, 21), (127, 28, 88)]
GREEN = [(3, 249, 0), (190, 205, 5), (6, 205, 21), (11, 134, 15), (4, 149, 196),
         (32, 38, 246), (4, 149, 196), (6, 205, 21)]
YELLOW = (245, 230, 30)

FIRE_A = [
    (254, 7, 0), (254, 7, 0), (254, 7, 0), (254, 7, 0), (254, 7, 0), (254, 7, 0), (254, 7, 0), (254, 7, 0),
    (254, 7, 0), (254, 7, 0), (254, 7, 0), (254, 7, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0),
    (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0),
    (255, 9, 0), (255, 9, 0), (255, 9, 0), (255, 9, 0), (255, 10, 0), (255, 10, 0), (255, 11, 0), (255, 11, 0),
    (255, 11, 0), (255, 11, 0), (255, 12, 0), (255, 12, 0), (255, 13, 0), (255, 13, 0), (255, 14, 0), (255, 14, 0),
    (255, 16, 0), (255, 16, 0), (255, 18, 0), (255, 18, 0), (255, 20, 0), (255, 20, 0), (255, 22, 0), (255, 23, 0),
    (255, 24, 0), (255, 26, 0), (255, 27, 0), (255, 29, 0), (255, 31, 0), (255, 34, 0), (255, 36, 0), (255, 40, 0),
    (255, 42, 0), (255, 46, 0), (255, 48, 0), (255, 52, 0), (255, 54, 0), (255, 58, 0), (255, 61, 0), (255, 65, 0),
    (255, 69, 0), (255, 73, 0), (255, 76, 0), (255, 80, 0), (255, 84, 0), (255, 88, 0), (255, 91, 0), (255, 95, 0),
    (255, 100, 0), (255, 104, 0), (255, 108, 0), (255, 112, 0), (255, 116, 0), (255, 120, 0), (255, 123, 0), (255, 127, 0),
    (255, 132, 0), (255, 136, 0), (255, 141, 0), (255, 145, 0), (255, 149, 0), (255, 153, 0), (255, 158, 0), (255, 162, 0),
    (255, 165, 0), (255, 168, 0), (255, 166, 0), (255, 171, 0), (255, 175, 0), (255, 179, 0), (255, 183, 0), (255, 187, 0),
    (255, 191, 0), (255, 195, 0), (255, 199, 0), (255, 203, 0), (255, 207, 0), (255, 212, 0), (255, 216, 0), (255, 220, 0),
    (255, 224, 0), (255, 228, 0), (255, 232, 0), (255, 236, 0), (255, 240, 0), (255, 244, 0), (255, 248, 0), (255, 253, 0),
    (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0),
    (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0),
    (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0),
    (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 255, 0), (255, 253, 0), (255, 249, 0), (255, 245, 0),
    (255, 242, 0), (255, 238, 0), (255, 234, 0), (255, 230, 0), (255, 226, 0), (255, 222, 0), (255, 218, 0), (255, 214, 0),
    (255, 210, 0), (255, 206, 0), (255, 202, 0), (255, 199, 0), (255, 195, 0), (255, 191, 0), (255, 187, 0), (255, 183, 0),
    (255, 179, 0), (255, 175, 0), (255, 171, 0), (255, 167, 0), (255, 163, 0), (255, 160, 0), (255, 156, 0), (255, 152, 0),
    (255, 148, 0), (255, 144, 0), (255, 140, 0), (255, 136, 0), (255, 132, 0), (255, 128, 0), (254, 132, 0), (255, 132, 0),
    (255, 131, 0), (255, 130, 0), (255, 127, 0), (255, 125, 0), (255, 122, 0), (255, 120, 0), (255, 116, 0), (255, 113, 0),
    (255, 109, 0), (255, 105, 0), (255, 101, 0), (255, 97, 0), (255, 93, 0), (255, 89, 0), (255, 84, 0), (255, 80, 0),
    (255, 76, 0), (255, 72, 0), (255, 68, 0), (255, 64, 0), (255, 61, 0), (255, 57, 0), (255, 54, 0), (255, 50, 0),
    (255, 47, 0), (255, 44, 0), (255, 40, 0), (255, 38, 0), (255, 34, 0), (255, 32, 0), (255, 29, 0), (255, 28, 0),
    (255, 26, 0), (255, 25, 0), (255, 24, 0), (255, 22, 0), (255, 22, 0), (255, 20, 0), (255, 20, 0), (255, 18, 0),
    (255, 18, 0), (255, 16, 0), (255, 16, 0), (255, 15, 0), (255, 14, 0), (255, 14, 0), (255, 13, 0), (255, 13, 0),
    (255, 12, 0), (255, 12, 0), (255, 11, 0), (255, 11, 0), (255, 11, 0), (255, 11, 0), (255, 10, 0), (255, 10, 0),
    (255, 9, 0), (255, 9, 0), (255, 9, 0), (255, 9, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0),
    (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0),
    (255, 8, 0), (255, 8, 0), (255, 7, 0), (255, 7, 0), (254, 7, 0), (254, 7, 0), (254, 7, 0), (254, 7, 0),
]
FIRE_B = [
    (254, 7, 0), (254, 7, 0), (252, 7, 0), (249, 7, 0), (242, 7, 0), (231, 7, 0), (216, 7, 0), (199, 7, 0),
    (182, 8, 0), (164, 8, 0), (148, 9, 0), (132, 9, 0), (116, 10, 0), (102, 10, 0), (89, 11, 0), (77, 11, 0),
    (67, 11, 0), (58, 11, 1), (51, 12, 3), (44, 12, 6), (38, 12, 10), (33, 12, 14), (28, 12, 17), (24, 12, 21),
    (21, 13, 24), (18, 13, 27), (18, 13, 30), (16, 13, 32), (15, 14, 35), (13, 14, 37), (12, 14, 39), (10, 14, 40),
    (9, 15, 42), (8, 15, 43), (7, 16, 44), (6, 16, 46), (6, 18, 46), (5, 18, 47), (4, 20, 48), (4, 20, 48),
    (3, 22, 49), (3, 22, 49), (2, 24, 50), (2, 25, 50), (1, 26, 51), (1, 28, 51), (0, 30, 51), (0, 32, 51),
    (0, 33, 51), (0, 35, 51), (0, 38, 52), (0, 40, 52), (0, 42, 51), (0, 44, 51), (0, 48, 51), (0, 50, 51),
    (0, 53, 51), (0, 56, 51), (0, 58, 51), (0, 62, 51), (0, 64, 51), (0, 68, 51), (0, 71, 51), (0, 75, 51),
    (0, 78, 51), (0, 82, 51), (0, 86, 51), (0, 90, 51), (0, 93, 51), (0, 97, 51), (0, 102, 50), (0, 106, 50),
    (0, 109, 50), (0, 113, 50), (0, 117, 49), (0, 121, 49), (0, 125, 49), (0, 129, 49), (0, 134, 48), (0, 138, 48),
    (0, 142, 47), (0, 146, 47), (0, 150, 46), (0, 154, 46), (0, 158, 45), (0, 162, 45), (0, 167, 45), (0, 171, 44),
    (0, 174, 44), (0, 178, 43), (0, 182, 43), (0, 186, 43), (0, 189, 42), (0, 193, 42), (0, 196, 41), (0, 200, 41),
    (0, 203, 40), (0, 207, 40), (0, 210, 40), (0, 214, 40), (0, 216, 39), (0, 220, 39), (0, 222, 38), (0, 226, 38),
    (0, 228, 37), (0, 232, 37), (0, 234, 36), (0, 237, 36), (0, 240, 36), (0, 242, 36), (0, 244, 35), (0, 246, 35),
    (0, 247, 34), (0, 249, 34), (0, 251, 34), (0, 252, 34), (0, 254, 33), (0, 254, 33), (0, 254, 32), (0, 254, 32),
    (0, 254, 31), (0, 254, 31), (0, 253, 30), (0, 253, 29), (0, 252, 28), (6, 251, 23), (16, 250, 14), (36, 248, 8),
    (65, 247, 2), (94, 246, 0), (125, 244, 0), (154, 244, 0), (182, 243, 0), (204, 243, 0), (218, 242, 0), (228, 242, 0),
    (230, 241, 0), (233, 241, 0), (234, 240, 0), (235, 240, 0), (237, 236, 0), (237, 233, 0), (238, 231, 0), (239, 229, 0),
    (239, 227, 0), (240, 224, 0), (241, 222, 0), (242, 220, 0), (242, 217, 0), (243, 215, 0), (244, 213, 0), (244, 210, 0),
    (245, 208, 0), (246, 206, 0), (246, 204, 0), (247, 201, 0), (248, 199, 0), (248, 197, 0), (249, 194, 0), (250, 192, 0),
    (250, 190, 0), (250, 188, 0), (251, 187, 0), (252, 187, 0), (252, 186, 0), (253, 185, 0), (254, 184, 0), (254, 182, 0),
    (255, 179, 0), (255, 176, 0), (255, 173, 0), (255, 169, 0), (255, 166, 0), (255, 162, 0), (255, 158, 0), (255, 154, 0),
    (255, 149, 0), (255, 145, 0), (255, 140, 0), (255, 136, 0), (255, 131, 0), (255, 127, 0), (255, 122, 0), (255, 118, 0),
    (255, 113, 0), (255, 109, 0), (255, 104, 0), (255, 100, 0), (255, 95, 0), (255, 91, 0), (255, 86, 0), (255, 82, 0),
    (255, 78, 0), (255, 74, 0), (255, 70, 0), (255, 66, 0), (255, 62, 0), (255, 58, 0), (255, 55, 0), (255, 52, 0),
    (255, 48, 0), (255, 46, 0), (255, 42, 0), (255, 40, 0), (255, 36, 0), (255, 34, 0), (255, 31, 0), (255, 29, 0),
    (255, 27, 0), (255, 26, 0), (255, 24, 0), (255, 23, 0), (255, 22, 0), (255, 20, 0), (255, 20, 0), (255, 18, 0),
    (255, 18, 0), (255, 17, 0), (255, 16, 0), (255, 16, 0), (255, 14, 0), (255, 14, 0), (255, 13, 0), (255, 13, 0),
    (255, 12, 0), (255, 12, 0), (255, 11, 0), (255, 11, 0), (255, 11, 0), (255, 11, 0), (255, 10, 0), (255, 10, 0),
    (255, 10, 0), (255, 10, 0), (255, 9, 0), (255, 9, 0), (255, 9, 0), (255, 9, 0), (255, 8, 0), (255, 8, 0),
    (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0),
    (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 8, 0), (255, 7, 0), (255, 7, 0), (254, 7, 0), (254, 7, 0),
]


def hw10(rgb):
    """rgb 0..255 -> (Y, U = Cr, V = Cb) 10-bit hardware convention, Y pre-scaled 16/13 (cap 940)."""
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    yy = 64 + y * 876
    yy = 64 + (yy - 64) * 16.0 / 13.0
    yy = int(round(min(940.0, yy)))
    u = int(round(min(1008.0, max(16.0, 512 + cr * 896))))
    v = int(round(min(1008.0, max(16.0, 512 + cb * 896))))
    return yy, u, v

def word(c):
    y, u, v = hw10(c)
    return (y << 22) | (u << 12) | (v << 2)

def cyc(pal, s):
    n = len(pal)
    f = (s % 1.0) * n
    i = int(math.floor(f))
    t = f - i
    a, b = pal[i % n], pal[(i + 1) % n]
    return tuple(a[k] * (1 - t) + b[k] * t for k in range(3))

def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]

def cos_rom():
    return [int(round(32767 * math.cos(2 * math.pi * i / 1024.0))) for i in range(1024)]

def fire_rom():
    return [word(c) for c in FIRE_A] + [word(c) for c in FIRE_B]

def blue_rom():
    out = []
    for pal in (COOL, GREEN):
        for i in range(128):
            out.append(word(cyc(pal, (i + 0.5) / 128.0)))
    return out

def crown_rom():
    return [int(round(255 * (2 * (i + 0.5) / 256.0 - 1) ** 2)) for i in range(256)]

def vhd_table(name, typ, depth, width, vals, signed=False):
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = []
    for v in vals:
        if signed:
            items.append('to_signed(%d, %d)' % (v, width))
        elif width % 4 == 0:
            items.append('x"%0*X"' % (width // 4, v))
        else:
            items.append('to_unsigned(%d, %d)' % (v, width))
    per = 8 if signed else 16
    for i in range(0, len(items), per):
        lines.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)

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
    yy, yu, yv = hw10(YELLOW)
    parts = ["-- Generated by pebble.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package pebble_pkg is",
             "    constant C_PB_YEL_Y : integer := %d;" % yy,
             "    constant C_PB_YEL_U : integer := %d;" % yu,
             "    constant C_PB_YEL_V : integer := %d;" % yv,
             vhd_table("C_PB_EXP2", "unsigned", 256, 16, exp2_rom()),
             vhd_table("C_PB_COS", "signed", 1024, 16, cos_rom(), signed=True),
             vhd_table("C_PB_FIRE", "std_logic_vector", 512, 32, fire_rom()),
             vhd_table("C_PB_BLUE", "std_logic_vector", 256, 32, blue_rom()),
             vhd_table("C_PB_CROWN", "unsigned", 256, 8, crown_rom()),
             "\n".join(kpal_vhdl(True)),   # v0.2.0 K5 Palette; the shell scales luma 13/16 after the palette stage
             "end package pebble_pkg;", ""]
    with open(os.path.join(HERE, "pebble_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))

if __name__ == "__main__":
    main()
