#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CARPET v0.1.0 - build hook.  Writes carpet_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).

From the clip WIN_20230722_01_18_41 at 5.5 s (see .heirloom_work/rb_carpet/notes.md):
  P1 = s1 g du + g kA (258 - yy) above / g kB (yy - 258) below          tall diamonds (H tri + asymmetric V tri)
  P2 = k2x g dl + g k2b w (below the ridge row 253) / g (Ft - qa dr - qb dr^2) above      flat lenses
  F  = min(P1, P2) (the non-additive mix), t = F - gap/2 (phase units, 4096 per ring cycle)
  q  = frac(t + flow) / (1 - gap):  lenses: A[q] for q < 1 else black (periodic);  diamonds: A[q], a dark line,
       a second copy B = A[q - 1 - dl], then black; black in the core (t < 0) and beyond ND cycles.
  A  = one coloured part of the photo's ring cycle (measured down the lens column): red, yellow, dark, WHITE, dark,
       red/orange, a thin black, red, dark, WHITE, dark, yellow/orange, red.

Package contents:
  C_CP_EXP2  256 x 16   round(32768 * 2^(i/256))
  C_CP_KINV  256 x 8    K = 1 / (1 - gap / 256) in Q8 as a 6-bit mantissa and shift: {e - 3 (2 bits), m (6 bits)},
                        K ~ m << e (e = 3 .. 5); the pixel path forms q = (frac * m) << e
  C_CP_PAL   512 x 32   {Y, U, V, 00}: index = pal * 256 + q (the coloured part A); pal 0 Ember (the photo), 1 Ice
  C_CP_BASE    4 x 32   {Y, U, V, 00}: index = pal * 2 + (0 black, 1 dark line)
  C_KPAL     512 x 16   K5 Palette steps 2..9 (v0.2.0, the Heirloom uniform controls): the shared kpal block
Colours in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 for the shell's 13/16
output scale, capped at 940 (drawn whites ~777).
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# one coloured part (fraction, rgb), re-proportioned from the photo's lens-column profile
SEQ = [(0.03, (190, 40, 12)), (0.06, (243, 168, 10)), (0.035, (110, 36, 30)), (0.17, (240, 232, 230)),
       (0.035, (120, 50, 45)), (0.07, (252, 60, 4)), (0.07, (252, 14, 3)), (0.03, (40, 6, 2)),
       (0.07, (250, 18, 2)), (0.06, (252, 70, 4)), (0.035, (120, 40, 30)), (0.17, (240, 232, 230)),
       (0.035, (110, 50, 40)), (0.06, (246, 140, 8)), (0.05, (220, 40, 8))]
BLACK = (12, 8, 9)
DARK = (70, 14, 10)

def ice(rgb):
    r, g, b = rgb
    return (min(255, int(b * 0.55)), min(255, int(g * 0.9 + 20)), min(255, int(r * 1.0 + 30)))

def rgb_to_hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return int(round(64 + y * 876)), int(round(512 + cr * 896)), int(round(512 + cb * 896))

def prescale(yuv):
    y, u, v = yuv
    y = 64 + (y - 64) * 16.0 / 13.0
    return (min(940, max(64, int(round(y)))), min(1023, max(0, u)), min(1023, max(0, v)))

def word(yuv):
    y, u, v = yuv
    return (y << 22) | (u << 12) | (v << 2)

def part(n):
    tot = sum(f for f, c in SEQ)
    edges = [0.0]
    for f, c in SEQ:
        edges.append(edges[-1] + f / tot)
    out = []
    for i in range(n):
        s = (i + 0.5) / n
        j = 0
        while j < len(SEQ) - 1 and s >= edges[j + 1]:
            j += 1
        out.append(SEQ[j][1])
    return out

def pal_rom():
    a = part(256)
    out = [word(prescale(rgb_to_hw10(c))) for c in a]
    out += [word(prescale(rgb_to_hw10(ice(c)))) for c in a]
    return out

def base_rom():
    return [word(prescale(rgb_to_hw10(c))) for c in (BLACK, DARK, ice(BLACK), ice(DARK))]

def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]

def kinv_rom():
    out = []
    for i in range(256):
        k = 65536.0 / (256 - min(i, 224))
        for e in (3, 4, 5):
            m = int(round(k / 2 ** e))
            if m <= 63:
                break
        out.append(((e - 3) << 6) | min(63, m))
    return out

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


def vhd_table(name, typ, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % ((width + 3) // 4, v) if width % 4 == 0 else 'to_unsigned(%d, %d)' % (v, width) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)

def main():
    parts = ["-- Generated by carpet.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package carpet_pkg is",
             vhd_table("C_CP_EXP2", "unsigned", 256, 16, exp2_rom()),
             vhd_table("C_CP_KINV", "unsigned", 256, 8, kinv_rom()),
             vhd_table("C_CP_PAL", "std_logic_vector", 512, 32, pal_rom()),
             vhd_table("C_CP_BASE", "std_logic_vector", 4, 32, base_rom()),
             "\n".join(kpal_vhdl(True)),
             "end package carpet_pkg;", ""]
    with open(os.path.join(HERE, "carpet_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))

if __name__ == "__main__":
    main()
