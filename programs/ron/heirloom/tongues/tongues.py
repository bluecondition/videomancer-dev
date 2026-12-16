#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
TONGUES v0.2.0 - build hook.  Writes tongues_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).

Fitted to the clip still WIN_20230127_01_48_55 at 25.5 s (see .heirloom_work/rb_tongues/notes.md):

  cos    = cos(2 pi (vy - yc_k - psi_k xl) / P)        a vertical cosine, P = 530 virtual lines (2.04 cycles per
                                                        frame), its phase stepped per column (yc_k) and tilted
                                                        within a column (psi_k); vy in virtual 1080 lines
  column = 8 columns across the width (k = 0..7), xl = the position inside the column (0..1)
  window = [C - w, C + w] on the cosine; C = C0_k + s_k xl (the level rises along each column: the 8x saw),
           w = w_k + wr_k xl + wv (|vy - 530| - 260) / 530 (the key opens from left to right)
  G      = min(8 (cos - (C - w)), khi ((C + w) - cos)) clipped 0..1   a window key, sharp low edge, soft high edge
  R      = clip(a_k + b_k cos(2 pi (vy - 530) / P), floor_k, 255)      the red flame hump, per column
  colour = (R, G, 0) in RGB ("Fire"); "Ice" draws R as indigo and G as cyan

Package contents (also read by imodel.py):
  C_TG_COS   1024 x 12  round(2047 cos(2 pi i / 1024)), signed
  C_TG_EXP2  256 x 16   round(32768 * 2^(i/256))
  per-column tables (8 entries): C_TG_YC (virtual lines, the still's tilt removed), C_TG_YCF (= YC + PSI, the
  column END phase, loaded under Flip), C_TG_SGN (tilt sign), C_TG_PSI (lines per column), C_TG_C0 / C_TG_S /
  C_TG_W / C_TG_WR (Q11), C_TG_WE (= W + WR, the END width), C_TG_A / C_TG_B / C_TG_FL (8-bit R)
  The RTL computes the red per line for columns 0, 1, 2 and 4 only: column 3 shares column 2's red and column 7
  column 6's, and columns 5..7 have no cosine term (asserted below).
C_KPAL     512 x 16  the K5 Palette shared steps (v0.2.0, the kpal_snippet block below, post13)
Colours are composed per pixel from (R, G, B) by a fixed RGB -> YUV matrix in the hardware convention (U = Cr,
V = Cb), luma pre-scaled 16/13 for the shell's 13/16 output scale and capped at 940.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

P_LINES = 530.0            # vertical period at the still (virtual lines); cycles per frame = 1080 / 530 = 2.04
TILT0 = 25.0               # the still sits at +1 of the tilt LFO: left columns -25 lines, right +25
# per column: yc, psi, C0, s, w, wr, khi shift (13/32 or 13/64), gmax(1 or 13/16), a, b, floor
COLS = [
    # yc   psi    C0     s     w    wr   khi   gm   a    b   fl
    (503,   0, -0.17, 0.825, 0.09, 0.05, 5, 1,  64,   8, 64),
    (502,   0,  0.18, 0.525, 0.10, 0.05, 5, 1, 104,  16,  0),
    (541, -28, -1.00, 1.200, 0.11, 0.14, 5, 0, 308, 222, 64),
    (492,  46,  1.00, 0.000, 0.25, 0.14, 6, 0, 308, 222, 64),
    (537,   0,  0.24, 0.100, 0.51, 0.14, 5, 1, 112,  24,  0),
    (533,   0,  0.04, 0.100, 0.67, 0.05, 5, 1,  62,   0,  0),
    (529,   0, -0.09, 0.050, 0.74, 0.05, 5, 1,  16,   0,  0),
    (528,   0, -0.05, 0.000, 0.79, 0.05, 5, 1,  16,   0,  0),
]
SGN = [-1, -1, -1, 1, 1, 1, 1, 1]
WV = 0.08                  # vertical width term (outer rows wider), faded per column by (8 - k) / 8
YC_R = 530.0

def q11(v):
    return int(round(v * 2048))

def cos_rom():
    return [int(round(2047 * math.cos(2 * math.pi * i / 1024.0))) for i in range(1024)]

def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]

def tables():
    t = {}
    t['YC'] = [int(round(c[0] - TILT0 * s)) for c, s in zip(COLS, SGN)]
    t['SGN'] = SGN
    t['PSI'] = [c[1] for c in COLS]
    t['C0'] = [q11(c[2]) for c in COLS]
    t['S'] = [q11(c[3]) for c in COLS]
    t['W'] = [q11(c[4]) for c in COLS]
    t['WR'] = [q11(c[5]) for c in COLS]
    t['YCF'] = [y + c[1] for y, c in zip(t['YC'], COLS)]
    t['WE'] = [q11(c[4] + c[5]) for c in COLS]
    t['KHI'] = [c[6] for c in COLS]
    t['GM'] = [c[7] for c in COLS]
    t['A'] = [c[8] for c in COLS]
    t['B'] = [c[9] for c in COLS]
    t['FL'] = [c[10] for c in COLS]
    return t

def check_red_groups():
    red = [(c[8], c[9], c[10]) for c in COLS]
    assert red[2] == red[3], "RTL shares column 2's red with column 3"
    assert red[6] == red[7], "RTL shares column 6's red with column 7"
    assert all(r[1] == 0 and r[2] == 0 for r in red[5:]), "columns 5..7: no cosine term, no floor (per-field red)"
    assert COLS[0][1] == 0 and COLS[7][1] == 0, "the beam's first column (0, or 7 under Flip) must have no tilt"
    assert [c[1] for c in COLS][4:] == [0, 0, 0, 0] and COLS[0][1] == COLS[1][1] == 0, "only columns 2 and 3 tilt"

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


def vhd_table(name, typ, depth, width, vals, signed=False):
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = []
    for v in vals:
        if signed:
            items.append('to_signed(%d, %d)' % (v, width))
        else:
            items.append('x"%0*X"' % ((width + 3) // 4, v) if width % 4 == 0 else 'to_unsigned(%d, %d)' % (v, width))
    per = 8 if signed else 16
    for i in range(0, len(items), per):
        lines.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)

def int_table(name, vals):
    return "    constant %s : t_tg_i8 := (%s);" % (name, ", ".join(str(int(v)) for v in vals))

def main():
    check_red_groups()
    t = tables()
    parts = ["-- Generated by tongues.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package tongues_pkg is",
             "    type t_tg_i8 is array (0 to 7) of integer;",
             vhd_table("C_TG_COS", "signed", 1024, 12, cos_rom(), signed=True),
             vhd_table("C_TG_EXP2", "unsigned", 256, 16, exp2_rom())]
    for k in ('YC', 'YCF', 'SGN', 'PSI', 'C0', 'S', 'W', 'WR', 'WE', 'KHI', 'GM', 'A', 'B', 'FL'):
        parts.append(int_table("C_TG_" + k, t[k]))
    parts += kpal_vhdl(True)   # the shell scales luma 13/16 after the palette stage
    parts += ["end package tongues_pkg;", ""]
    with open(os.path.join(HERE, "tongues_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))

if __name__ == "__main__":
    main()
