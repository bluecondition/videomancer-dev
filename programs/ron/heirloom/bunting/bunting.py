#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
BUNTING v0.7.0 - build hook.  Writes bunting_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  Until v0.6.3 Bunting had no hook (every constant inline in bunting.vhd); v0.7.0 (2026-12-15,
uniform Heirloom controls) adds this one for the K5 Palette table only.

Package contents:
  C_BPAL  512 x 16  the eight shared K5 Palette steps (2..9) in Bunting's own colour roles, keyed on the pixel
                    path's colour code rather than on output luma.  Index = slot (3 bits, step mod 8, as C_KPAL)
                    & sel (6 bits):
                      sel 0..31   the grey glyph ink (the camera / Osc tone), band = 1.25 (Y - 64) / 32 of the
                                  grey's own luma: a duotone from the palette's dark to its light (the lightest
                                  from band 27, as the snippet's ramps)
                      sel 32..37  the flat codes W Y C R B K:
                                    W white ground  -> light = the lighter of ground / accent
                                    Y yellow        -> A (the warmer middle colour)
                                    C cyan          -> B (the cooler middle colour)
                                    R red ink       -> A half-way to dark
                                    B blue ink      -> B half-way to dark
                                    K black ink     -> dark  = the darker of ground / accent
                      sel 38..63  unused, black (Y 64, U = V = 512)
                    Word = Y / 16 (6 bits) & U / 32 (5) & V / 32 (5), the C_KPAL word format; luma stored as is
                    (post13: the shell scales luma 13/16 after the palette stage, as for every other Heirloom
                    program's shared steps).
Why not the yolk block (a recolour of the finished picture by luma band and U >= 512): Bunting's three grounds are
all light (white Y 940 / U 511, cyan 785 / 76, yellow 865 / 644), so white and cyan always land on the cool ramp's
top band (the same colour) and yellow on the warm top, which is that same colour whenever ground or accent is the
lightest of the palette: the bow-ties would vanish.  The roles above keep all six codes apart in every palette.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))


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


def bpal_word(c):
    """(y, u, v) 10-bit -> the C_KPAL word (Y / 16, U / 32, V / 32), luma as is (post13)."""
    qy = max(0, min(63, int(round(c[0] / 16.0))))
    qu = max(0, min(31, int(round(c[1] / 32.0))))
    qv = max(0, min(31, int(round(c[2] / 32.0))))
    return (qy << 10) | (qu << 5) | qv


BLACK = (64.0, 512.0, 512.0)


def bpal_colours(i):
    """Shared palette i (K5 step i + 2) in Bunting's roles: (dark, light, W, Y, C, R, B, K)."""
    g, a, b, acc = [kpal_hw10(x) for x in KPAL[i][1:]]
    if a[1] < b[1]:
        a, b = b, a
    dark, light = (g, acc) if g[0] <= acc[0] else (acc, g)

    def mix(p, q):
        return tuple((p[j] + q[j]) / 2.0 for j in range(3))
    return dark, light, [light, a, b, mix(a, dark), mix(b, dark), dark]


def bpal_words():
    """512 words: slot (i + 2) mod 8 holds palette i; sel 0..31 the grey duotone, 32..37 the codes W Y C R B K."""
    words = [bpal_word(BLACK)] * 512
    for i in range(len(KPAL)):
        s = (i + 2) % 8
        dark, light, codes = bpal_colours(i)
        for band in range(32):
            t = min(1.0, band / float(KPAL_TOP))
            words[(s << 6) | band] = bpal_word(tuple(dark[j] + (light[j] - dark[j]) * t for j in range(3)))
        for k, c in enumerate(codes):
            words[(s << 6) | 32 | k] = bpal_word(c)
    return words


def main():
    w = bpal_words()
    L = ['-- Generated by bunting.py -- do not edit.',
         'library ieee;',
         'use ieee.std_logic_1164.all;',
         '',
         'package bunting_pkg is',
         '    -- K5 Palette steps 3..10 (%s) in Bunting\'s colour roles: slot (step mod 8) & sel -> Y/16, U/32, V/32;'
         % ', '.join(p[0] for p in KPAL),
         '    -- sel 0..31 the grey ink duotone (dark -> light by band), 32..37 the codes W Y C R B K',
         '    type t_bpal is array (0 to 511) of std_logic_vector(15 downto 0);',
         '    constant C_BPAL : t_bpal := (']
    for r in range(0, 512, 12):
        row = ', '.join('x"%04X"' % v for v in w[r:r + 12])
        L.append('        ' + row + (',' if r + 12 < 512 else ''))
    L.append('    );')
    L.append('end package bunting_pkg;')
    with open(os.path.join(HERE, 'bunting_pkg.vhd'), 'w') as f:
        f.write('\n'.join(L) + '\n')


if __name__ == '__main__':
    main()
