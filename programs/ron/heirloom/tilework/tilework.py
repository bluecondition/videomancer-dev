#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
TILEWORK v0.3.0 - build hook.  Writes tilework_pkg.vhd next to this file (pure python: the builder runs it with
the system python3).

Fitted to the still WIN_20230318_12_24_18 at 4.0 s (see .heirloom_work/rb_tilework/notes.md):

  V      = a triangle through a 3-bit quantizer: v = o + fold(r), r = (y - y_s) / step, fold period 16.1 levels
           (amplitude 8.05: trough 1.0, peak 9.05, clipped at level 7); step 108.75 lines, reset y_s = step - 32;
           above the reset the wave holds the previous field's last value
  H      = a square wave, phi = (x + 97) (1 - 0.024 y / 1080) / 711.1 - 0.184 half-periods, reset per line
  colour = a hue-wheel colouriser: wheel position W = L xor 1 in the side columns, 7 - W in the centre column;
           at every column edge the wheel sweeps the LONG way round (5 or 7 steps), the half turn first, a dwell
           at the complement colour, then the rest (FR_A, FR_B over a 32 virtual px edge)

Package contents (all tables also read by imodel.py):
  C_TW_EXP2  256 x 16   round(32768 * 2^(i/256))
  C_TW_PAL   256 x 32   {Y, U, V, 00} hue wheel: index = 32 * W + fraction (RGB-linear between the 8 wheel colours)
  C_TW_FR    64 x 8     fringe wheel offset (32nds of a step): index = (|D| = 7) * 32 + t, t = 0..31 across the edge
  C_KPAL     512 x 16   K5 Palette steps 2..9 (v0.3.0, the shared Heirloom table: the K5 Palette snippet below)
Colours are in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 for the shell's
13/16 output scale, capped at 940 (drawn whites ~777).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# colouriser wheel in wheel order (band means measured on the still): blue, magenta, pink, orange, yellow, lime,
# green, cyan.  Side columns show W = L xor 1, so L = 1..7 reads blue, orange, pink, lime, yellow, cyan, green.
WHEEL = [(23, 15, 255), (215, 5, 255), (255, 5, 151), (255, 74, 0),
         (255, 228, 0), (74, 255, 0), (4, 238, 103), (7, 201, 190)]
FR_A, FR_B = 0.30, 0.80


def rgb_to_hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return (int(round(64 + y * 876)), int(round(512 + cr * 896)), int(round(512 + cb * 896)))


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


def wheel_rgb(w):
    i = int(math.floor(w)) % 8
    f = w - math.floor(w)
    a, b = WHEEL[i], WHEEL[(i + 1) % 8]
    return tuple(a[k] * (1 - f) + b[k] * f for k in range(3))


def pal_entry(i):
    y, u, v = rgb_to_hw10(wheel_rgb(i / 32.0))
    y = min(940, int(round((y - 64) * 16 / 13.0 + 64)))
    return y, u, v


def pal_rom():
    out = []
    for i in range(256):
        y, u, v = pal_entry(i)
        out.append((y << 22) | (u << 12) | (v << 2))
    return out


def fr_off(mag, t):
    """wheel offset (32nds of a step) after t/32 of a column edge, for a sweep of |D| = mag steps"""
    tt = t / 32.0
    s1 = min(1.0, tt / FR_A)
    s2 = min(1.0, max(0.0, (tt - FR_B) / (1 - FR_B)))
    return int(round(32 * (4 * s1 + (mag - 4) * s2)))


def fr_rom():
    return [fr_off(5, t) for t in range(32)] + [fr_off(7, t) for t in range(32)]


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
    items = [('x"%0*X"' % ((width + 3) // 4, v)) if width % 4 == 0 else 'to_unsigned(%d, %d)' % (v, width)
             for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by tilework.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package tilework_pkg is",
             vhd_table("C_TW_EXP2", "unsigned", 256, 16, exp2_rom()),
             vhd_table("C_TW_PAL", "std_logic_vector", 256, 32, pal_rom()),
             vhd_table("C_TW_FR", "unsigned", 64, 8, fr_rom())]
    parts += kpal_vhdl(True)   # the shell scales luma 13/16 after the K5 palette stage
    parts += ["end package tilework_pkg;", ""]
    with open(os.path.join(HERE, "tilework_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
