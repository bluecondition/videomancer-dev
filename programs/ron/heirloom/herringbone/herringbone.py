#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
HERRINGBONE v0.2.0 - build hook.  Writes herringbone_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).  v0.2.0 (2026-12-15): + C_KPAL, the K5 Palette table (the uniform-controls snippet below).

Fitted to the still WIN_20231119_00_47_47 at 0.5 s (see .heirloom_work/rb_herringbone/notes.md):

  band VCO   theta(y) = theta(0) + sum f,  f = fmax 2^(-D (1 + cos(2 pi (y - yc) / P)) / 2)
             fmax 0.0103 cycles/line, D 2.72 octaves, P 1118 lines; the slow modulator rolls (yc moves up
             94 lines/s); band A (lavender / blue) where frac(theta) < 1/2, band B (cyan / navy) otherwise
  stripes    phase = (x - d(x) + 178) / p(y) + C,  p(y) = 169.2 + 0.0689 y - 4.6 T(theta)
             T = the band VCO's triangle (+1 at the start of a band A, -1 at its end); d(x) = the left-edge
             squeeze (34 px at x = 0 .. 0 by x = 420)
  edges      square wave (light where frac(phase) < 1/2) through two asymmetric one-pole stages
             (rise 1/8 then 1/4, fall 1/8 then 1/2 per virtual px)
  colour     a 1-D colouriser over v = stripe (0..2) + band A (1): navy, blue, cyan, lavender

Package contents (also read by imodel.py):
  C_HB_EXP2  256 x 16   round(32768 * 2^(i/256))
  C_HB_COS   512 x 10   round(1023 * (1 + cos(2 pi i / 512)) / 2)          the band modulator, m = 0..1
  C_HB_PAL   512 x 32   {Y, U, V, 00}: index = pal * 256 + i, v = min(i, 192) / 64 (0..3)
  C_HB_K0/K1 the off-avid colour (each palette's v = 0 entry)
  C_KPAL     512 x 16   K5 Palette steps 2..9 (slot = step mod 8 & warm & band -> Y/16, U/32, V/32)
Colours are in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 for the shell's
13/16 output scale, capped at 940 (drawn whites ~777).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# colouriser knots at v = 0, 1/3, 2/3, ... 3 (photo RGB, measured on the still's polyline)
PAL_RGB = [
    # Blue (the photo): navy .. blue .. cyan .. lavender
    [(5, 14, 89), (4, 40, 125), (7, 75, 169), (20, 115, 214), (53, 150, 238), (100, 190, 240),
     (146, 215, 237), (178, 210, 238), (208, 212, 235), (232, 212, 232)],
    # Ember: maroon .. red .. amber .. cream
    [(40, 6, 22), (70, 10, 26), (110, 16, 26), (170, 34, 22), (205, 66, 22), (232, 110, 30),
     (246, 160, 48), (250, 194, 104), (250, 220, 160), (250, 236, 206)],
]


def rgb_to_hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def prescale(yuv):
    y, u, v = yuv
    y2 = 64 + (y - 64) * 16.0 / 13.0
    y2 = int(round(min(940, max(64, y2))))
    return (y2, min(1000, max(24, int(round(u)))), min(1000, max(24, int(round(v)))))


def word(yuv):
    y, u, v = prescale(yuv)
    return (y << 22) | (u << 12) | (v << 2)


def interp_rgb(knots, v):
    v = max(0.0, min(3.0, v))
    t = v * 3.0
    i = min(8, int(t))
    f = t - i
    a, b = knots[i], knots[i + 1]
    return tuple(a[c] + f * (b[c] - a[c]) for c in range(3))


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


def cos_rom():
    return [int(round(1023 * (1 + math.cos(2 * math.pi * i / 512)) / 2)) for i in range(512)]


def pal_rom():
    out = []
    for p in range(2):
        for i in range(256):
            v = min(i, 192) / 64.0
            out.append(word(rgb_to_hw10(interp_rgb(PAL_RGB[p], v))))
    return out


def vhd_table(name, typ, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = []
    for v in vals:
        items.append('x"%0*X"' % ((width + 3) // 4, v) if width % 4 == 0 else 'to_unsigned(%d, %d)' % (v, width))
    per = 16 if width % 4 == 0 else 8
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
    parts = ["-- Generated by herringbone.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package herringbone_pkg is",
             vhd_table("C_HB_EXP2", "unsigned", 256, 16, exp2_rom()),
             vhd_table("C_HB_COS", "unsigned", 512, 10, cos_rom()),
             vhd_table("C_HB_PAL", "std_logic_vector", 512, 32, pal_rom()),
             '    constant C_HB_K0 : std_logic_vector(31 downto 0) := x"%08X";' % pal_rom()[0],
             '    constant C_HB_K1 : std_logic_vector(31 downto 0) := x"%08X";' % pal_rom()[256]]
    parts.extend(kpal_vhdl(True))   # the shell scales luma 13/16 after the palette stage
    parts.extend(["end package herringbone_pkg;", ""])
    with open(os.path.join(HERE, "herringbone_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
