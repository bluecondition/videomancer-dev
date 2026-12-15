#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
STAIRCASE v0.3.0 - build hook.  Writes staircase_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).  The tables are also imported by the integer model (.heirloom_work/rb_staircase/imodel.py).
v0.3.0 (2026-12-15, uniform Heirloom controls): C_SC_PAL holds the ten K5 Palette steps (128 x 30, in block RAM):
Photo, Pink Teal, then 8-colour versions of the eight shared palettes (KPAL from the K5 snippet below, see kpal8);
C_SC_LUTQ is no longer emitted (Rise is the S10 switch, Q 6 / 14 in the VHDL; LUT_Q stays for the model).

Fitted to the still WIN_20230318_14_13_38 at 0.5 s (see .heirloom_work/rb_staircase/notes.md):
  cells  37.55 virtual px x 30.14 virtual lines (51.1 x 35.8 per frame), cell (cx, cy) of the screen centre
         = (25.81, 18.585)
  bricks a cyan / grey checker of bricks 4 cells x 1 row: cyan when floor((cx - 23) / 4) and cy have equal parity
  glyphs a 10 x 10 cell glyph (GLYPH below) on a lattice: group m starts at cell row 17 + 8 m, its glyph's left
         column is 11 - 8 m (mod 32): chains climbing 8 cells right per 8 rows, 32 cells apart
  codes  C cyan, g grey, M magenta, Y yellow, W white, S silver, K black, D dark grey (in that order: the camera
         walks a brick's code along it)

Package contents:
  C_SC_EXP    256 x 16  round(32768 * 2^(i/256))
  C_SC_GLYPH  256 x 5   {opaque, x-cell, code(3)}: index = row * 16 + col (rows 0..9, cols 0..9 used)
  C_SC_PAL    128 x 30  {Y, U, V}: index = K5 step * 8 + code; U = Cr, V = Cb (hardware convention); steps 0 / 1
                        (the photo's palettes) luma pre-scaled 16/13 for the shell's 13/16 output scale, capped at
                        940 (drawn whites ~776); steps 2..9 luma as the snippet stores it with post13 (unscaled);
                        steps 10..15 (never selected) repeat Photo
  C_SC_LUTL / LUTT  16-entry knob tables (brick cells, mosaic new-run threshold)
  C_SC_MOS    16 x 3    mosaic code weights (the alt clip's shares)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))

EXP = [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]
CODES = 'CgMYWSKD'
GLYPH_ROWS = [
    '.......CYW',
    '......DSC.',
    '.....CKCYW',
    '....DCKC..',
    '...gKCKCYW',
    '..MgKCKC..',
    '.gYgKCKCYW',
    'MWgYCKCKW.',
    '...gKCKS..',
    '..YWCKS...',
]
GLYPH_ARR = [0] * 256
for r, row in enumerate(GLYPH_ROWS):
    for c, ch in enumerate(row):
        if ch == '.':
            continue
        x = 1 if (r == 7 and c >= 4) or r >= 8 else 0     # the X / rail-foot cells
        GLYPH_ARR[r * 16 + c] = 16 | (x << 3) | CODES.index(ch)

def prescale(y):
    return min(940, int(round(64 + (y - 64) * 16 / 13.0)))

# output-referred (Y, U=Cr, V=Cb), hardware convention
PAL_OUT = [
    # the still: cyan, grey, magenta, yellow (luma-capped), white (cream, capped), silver, black, dark grey
    [(683, 83, 637), (483, 525, 496), (449, 871, 794), (776, 587, 70), (776, 520, 476), (708, 521, 489),
     (166, 522, 498), (262, 523, 497)],
    # the alt clip's mosaic: teal, pink, purple, yellow, green, spring green, blue, orange
    [(548, 172, 609), (398, 906, 617), (397, 803, 820), (776, 619, 105), (651, 271, 176), (584, 152, 422),
     (221, 453, 925), (480, 842, 283)],
]
PAL = [[(prescale(y), u, v) for (y, u, v) in p] for p in PAL_OUT]

LUT_Q = [5, 5, 6, 6, 7, 7, 8, 8, 9, 10, 11, 12, 13, 14, 16, 20]   # model only since v0.3.0 (Rise: Q 6 / 14)
LUT_L = [1, 1, 2, 2, 3, 3, 4, 4, 5, 6, 7, 8, 10, 12, 14, 16]
LUT_T = [min(256, 512 // (l + 1)) for l in LUT_L]
MOS = [1, 1, 1, 1, 0, 0, 0, 0, 4, 4, 6, 6, 7, 3, 5, 2]
FX0C = int(round((25.81 + 128) * 2 ** 20))
FY0C = int(round((18.585 + 64) * 2 ** 20))
OXS = {2: 102, 3: 153, 4: 204}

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

def kpal8(i):
    """8-colour version of shared palette i (KPAL[i], K5 step i + 2) for the staircase codes C g M Y W S K D.
    The two middle colours carry the brick checker (C = the cooler, g = the warmer, as cyan / grey and teal / pink
    do in the photo's palettes), the ground draws the rails (K), the accent the tread tips (M); the four
    supporting codes are each middle colour half-way to the accent (treads Y = warm, W = cool) and half-way to
    the ground (caps D = warm, feet S = cool).  Luma stored as is (post13: the shell scales it 13/16 after the
    palette, as for the shared steps of the other Heirloom programs)."""
    g, a, b, acc = [kpal_hw10(x) for x in KPAL[i][1:]]
    if a[1] < b[1]:
        a, b = b, a

    def mix(p, q):
        return tuple((p[j] + q[j]) / 2.0 for j in range(3))
    cols = [b, a, acc, mix(a, acc), mix(b, acc), mix(g, b), g, mix(g, a)]
    return [tuple(max(0, min(1023, int(round(c)))) for c in col) for col in cols]


# K5 Palette: 16 x 8 colours (steps 0..9 used; 10..15 repeat Photo)
PAL_K5 = PAL + [kpal8(i) for i in range(len(KPAL))]
PAL_K5 = PAL_K5 + [PAL[0]] * (16 - len(PAL_K5))

def vec(v, w):
    return '"' + format(v, '0%db' % w) + '"'

def main():
    L = []
    L.append('-- Generated by staircase.py -- do not edit.')
    L.append('library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n')
    L.append('package staircase_pkg is')
    L.append('    type t_sc_exp is array (0 to 255) of unsigned(15 downto 0);')
    L.append('    type t_sc_glyph is array (0 to 255) of std_logic_vector(4 downto 0);')
    L.append('    type t_sc_pal is array (0 to 127) of std_logic_vector(29 downto 0);')
    L.append('    type t_sc_lut is array (0 to 15) of unsigned(4 downto 0);')
    L.append('    type t_sc_lut9 is array (0 to 15) of unsigned(8 downto 0);')
    L.append('    type t_sc_mos is array (0 to 15) of unsigned(2 downto 0);')
    L.append('    constant C_SC_FX0C : integer := %d;' % FX0C)
    L.append('    constant C_SC_FY0C : integer := %d;' % FY0C)
    L.append('    constant C_SC_EXP : t_sc_exp := (')
    L.append(',\n'.join('        to_unsigned(%d, 16)' % v for v in EXP) + ');')
    L.append('    constant C_SC_GLYPH : t_sc_glyph := (')
    L.append(',\n'.join('        %s' % vec(v, 5) for v in GLYPH_ARR) + ');')
    L.append('    constant C_SC_PAL : t_sc_pal := (')
    rows = []
    for p in PAL_K5:
        for (y, u, v) in p:
            rows.append('        %s' % vec((y << 20) | (u << 10) | v, 30))
    L.append(',\n'.join(rows) + ');')
    for name, t in (('C_SC_LUTL', LUT_L),):
        L.append('    constant %s : t_sc_lut := (%s);' % (name, ', '.join('to_unsigned(%d, 5)' % v for v in t)))
    L.append('    constant C_SC_LUTT : t_sc_lut9 := (%s);' % ', '.join('to_unsigned(%d, 9)' % v for v in LUT_T))
    L.append('    constant C_SC_MOS : t_sc_mos := (%s);' % ', '.join('to_unsigned(%d, 3)' % v for v in MOS))
    L.append('end package staircase_pkg;')
    with open(os.path.join(HERE, 'staircase_pkg.vhd'), 'w') as f:
        f.write('\n'.join(L) + '\n')

if __name__ == '__main__':
    main()
