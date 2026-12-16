#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
QUILL v0.2.0 - build hook.  Writes quill_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).

Fitted to the still WIN_20230910_00_11_50 @ 7.0 s (see .heirloom_work/rb_quill/notes.md):

  phi    = (x + 130) k(y)                  a VCO hard-synced 130 px before the picture (the HD back porch)
  k(y)   = k0 2^(g E(a)),  a = |y - spine|  exponential FM by a parabola in the distance from the spine,
           E = 2.29e-6 (a - 220)^2 + 0.0011 max(0, 190 - a)   plus a cusp at the spine
  B      = body key: a * gb  <  HB[frac(phi)]     (three plumes per period of different reach)
  G, R   = barbs: windows round six line phases, dotted by a second oscillator psi = 0.042 d (n + line phase);
           the spine band and the far field add a texture key on frac(d / 44 + 0.45 WV(phi) + 0.45 noise)

Package contents (also read by .heirloom_work/rb_quill/imodel.py):
  C_QL_ROM  256 x 32 by macro phase (frac(phi) * 256):
            [31:22] HB  body reach, lines from the spine
            [21:14] e   signed distance to the nearest barb line, 1/1024 period (+-127 = far)
            [13:11] li  that line's index (0..5)
            [10:4]  wv  band wiggle 0.45 * (1 - cos 6 pi f) / 2, Q8 of a cycle
  C_QL_PAL  128 x 32 {Y, U, V, 00}: K5 step * 8 + code (code = R G B key bits); step 0 Photo (Ice, the still),
            1 Flame (the old S9 Ember), 2..9 the shared K5 palettes as 8-colour sets by role (kpal8),
            10..15 (never selected) repeat Photo; block RAM (2 EBR)
  C_QL_EXP2 256 x 16 round(32768 * 2^(i / 256))
  C_QL_SIN  1024 x 16 round(32767 * sin(2 pi i / 1024)), two's complement
Colours are in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 for the shell's
13/16 output scale, capped at 940.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
# body reach by macro phase (256 bins): the row where the still's blue ends, lines below the spine (y 45),
# plume peaks stretched x1.9 above 480 (the thin blue continuations)
HB = [260, 246, 232, 228, 225, 223, 221, 220, 220, 220, 220, 221, 222, 224, 227, 229, 232, 237, 242, 247, 256, 266,
      283, 299, 317, 339, 360, 376, 391, 404, 412, 418, 424, 429, 434, 439, 443, 446, 450, 453, 458, 473, 514, 567,
      621, 670, 689, 685, 657, 625, 567, 488, 439, 400, 356, 324, 308, 292, 276, 264, 254, 246, 240, 236, 232, 229,
      226, 225, 224, 224, 225, 225, 225, 225, 225, 223, 222, 221, 219, 218, 217, 216, 216, 215, 215, 216, 218, 221,
      224, 226, 229, 231, 233, 235, 238, 240, 242, 244, 245, 246, 246, 247, 248, 248, 247, 247, 246, 245, 244, 244,
      246, 247, 249, 251, 254, 256, 259, 263, 268, 277, 287, 298, 309, 320, 330, 339, 353, 368, 382, 394, 407, 414,
      419, 425, 429, 433, 437, 441, 445, 449, 454, 459, 486, 530, 577, 653, 732, 766, 784, 794, 759, 707, 659, 624,
      561, 505, 469, 431, 388, 363, 334, 304, 289, 278, 266, 257, 251, 246, 242, 241, 241, 242, 245, 247, 250, 252,
      255, 257, 259, 261, 263, 269, 276, 286, 296, 307, 315, 322, 329, 338, 346, 357, 370, 382, 393, 403, 411, 417,
      423, 428, 433, 437, 441, 444, 448, 453, 467, 496, 541, 582, 623, 684, 718, 735, 751, 762, 735, 721, 717, 702,
      688, 675, 662, 650, 648, 646, 645, 646, 648, 661, 675, 688, 702, 642, 569, 495, 448, 407, 412, 417, 424, 467,
      538, 607, 677, 744, 716, 686, 656, 556, 464, 420, 372, 322, 299, 279]
GL = [40, 139, 148, 206, 220, 234]      # barb line phases (1/256 period)
# the still's core colours (RGB) by key code R G B; EMB = the alternative palette (K5 step 1 Flame; S9 'Ember' before v0.2.0)
ICE = [(0, 0, 1), (0, 0, 246), (0, 250, 0), (0, 238, 249), (231, 0, 0), (243, 0, 255), (225, 223, 0), (225, 221, 254)]
EMB = [(0, 0, 1), (235, 50, 0), (0, 200, 200), (250, 220, 0), (40, 40, 240), (255, 120, 200), (150, 60, 255),
       (240, 240, 240)]


def rom_words():
    out = []
    for i in range(256):
        best = None
        for j, g in enumerate(GL):
            e = (i - g + 128) % 256 - 128          # 1/256 period
            if best is None or abs(e) < abs(best[0]):
                best = (e, j)
        e4 = max(-127, min(127, best[0] * 4))      # 1/1024 period
        wv = int(round(0.45 * (0.5 - 0.5 * math.cos(2 * math.pi * 3 * i / 256.0)) * 256))
        out.append((min(1023, HB[i]) << 22) | ((e4 & 0xFF) << 14) | (best[1] << 11) | (wv << 4))
    return out


def ycc(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return y, (b - y) / 1.772, (r - y) / 1.402


def hw10(rgb):
    """rgb -> hardware (Y pre-scaled 16/13, capped 940; U = Cr, V = Cb)"""
    y, cb, cr = ycc(rgb)
    yy = 64 + y * 876
    yy = 64 + (yy - 64) * 16.0 / 13.0
    yy = max(64, min(940, int(round(yy))))
    u = max(4, min(1020, int(round(512 + cr * 896))))
    v = max(4, min(1020, int(round(512 + cb * 896))))
    return yy, u, v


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
    """8-colour version of shared palette i (KPAL[i], K5 step i + 2) for the key codes R G B, by role: the
    ground under no key (black), A the quill body (B, the still's blue), the accent the barb dashes on the body
    (G + B, cyan) and the fringe beside the dashes off it (R, red), B the dashes off the body (G: the far-field
    lines, green) and the fringe beside the dashes on it (R + B, magenta), so every colour differs from its
    neighbours on and off the body; the rare R + G overlaps (yellow, white) take B half-way to the accent.  Luma
    stored as is (post13: the shell scales it 13/16 after the palette, as for the other programs' shared steps)."""
    g, a, b, acc = [kpal_hw10(x) for x in KPAL[i][1:]]

    def mix(p, q):
        return tuple((p[j] + q[j]) / 2.0 for j in range(3))
    cols = [g, a, b, acc, acc, b, mix(b, acc), mix(b, acc)]
    return [tuple(max(0, min(1023, int(round(c)))) for c in col) for col in cols]


def pal_words():
    """K5 step * 8 + code: Photo (Ice), Flame, the eight shared sets, then Photo again up to 16 steps."""
    sets = [[hw10(c) for c in ICE], [hw10(c) for c in EMB]] + [kpal8(i) for i in range(len(KPAL))]
    sets += [sets[0]] * (16 - len(sets))
    out = []
    for st in sets:
        for y, u, v in st:
            out.append((y << 22) | (u << 12) | (v << 2))
    return out


def tables():
    rom = rom_words()
    pal = pal_words()
    exp2 = [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]
    sin = [int(round(32767 * math.sin(2 * math.pi * i / 1024.0))) & 0xFFFF for i in range(1024)]
    return rom, pal, exp2, sin


def vhd_array(name, typ, vals, width):
    digits = (width + 3) // 4
    body = ',\n'.join('        ' + ', '.join('x"%0*X"' % (digits, v) for v in vals[i:i + 8]) for i in range(0, len(vals), 8))
    return '    constant %s : %s := (\n%s);\n' % (name, typ, body)


def main():
    rom, pal, exp2, sin = tables()
    s = ['-- Generated by quill.py (Quill v0.2.0): do not edit; edit quill.py and rebuild.',
         'library ieee;', 'use ieee.std_logic_1164.all;', 'use ieee.numeric_std.all;', '',
         'package quill_pkg is',
         '    type t_ql_w32_256 is array (0 to 255) of std_logic_vector(31 downto 0);',
         '    type t_ql_w32_128 is array (0 to 127) of std_logic_vector(31 downto 0);',
         '    type t_ql_u16_256 is array (0 to 255) of unsigned(15 downto 0);',
         '    type t_ql_s16_1k is array (0 to 1023) of signed(15 downto 0);']
    s.append(vhd_array('C_QL_ROM', 't_ql_w32_256', rom, 32))
    s.append(vhd_array('C_QL_PAL', 't_ql_w32_128', pal, 32))
    s.append(vhd_array('C_QL_EXP2', 't_ql_u16_256', exp2, 16))
    s.append(vhd_array('C_QL_SIN', 't_ql_s16_1k', sin, 16))
    s.append('end package quill_pkg;')
    with open(os.path.join(HERE, 'quill_pkg.vhd'), 'w') as f:
        f.write('\n'.join(s) + '\n')


if __name__ == '__main__':
    main()
