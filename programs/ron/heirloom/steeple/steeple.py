#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
STEEPLE v0.3.0 - build hook.  Writes steeple_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  imodel.py (.heirloom_work/rb_steeple) imports the same tables.

Fitted to the photo WIN_20220428_23_47_04 (1600 x 1200 = the centre 1440 x 1080 of the 1920 x 1080 canvas;
see .heirloom_work/rb_steeple/notes.md):

  U    = (yv - 28.8 - k |x - xc_n|) / depth + 3 + phase + push       roof ramp in band units (spire = band 3)
         k = 2.197 lines per px, depth 514.8 lines, xc = 964.9 (canvas px); even / odd bands own centre lines
         (K4 Split), band n = max(floor U_e to even, floor U_o to odd), ring = n mod 8
  B    = (yv - 540 [+ k |x - xc_e|]) / P + 0.2665 + sag + scroll        bar oscillator, P = 134.73 lines
         row type: rule (frac < 1/8), bar (< 190/256), gap
  colour per class (ring, row type): R = clip(fold(aR +- W_R)), G = clip(fold(aG +- W_G)),
         B = clip(min(a1 +- W_B1, a2 +- W_B2)), each at least the class floor, + camera shade in plain bands;
         W = a wash of y and |x - xc| (clamped at 725 px) shared by all classes, + the hue-wash LFO

Package contents:
  C_ST_EXP2  256 x 16  round(32768 * 2^(i/256))
  C_ST_WX    256 x 32  wash x-terms by |x - xc| (h) >> 3 (clamped at 1450 h): R | G << 8 | B1 << 16 | (B2 / 2) << 24
                       (magnitudes: R, B1, B2 fall with |x|, G rises)
  C_ST_CLS   256 x 48  class ramp words, index = ring * 4 + row type (24 used):
                       aR(10, signed) sR fR | aG(8, signed) sG fG | a1(9) s1 | a2(11, signed) s2
                       (sX = 1: subtract the wash; fX = 1: fold = absolute value)
  C_ST_FL    256 x 32  class floors R | G << 8 | B << 16 (same index)
  C_ST_YR/YG/YB 256 x 32  RGB -> YUV terms per input channel, Y | U << 10 | V << 20 (BT.601, hardware u = Cr)
  C_KPAL     512 x 16  K5 Palette steps 2..9 (v0.3.0, uniform Heirloom controls): the shared kpal_snippet, post13 =
                       False (Steeple has no 13/16 luma scale after its palette stage; luma capped at 776 before it)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ fitted colour model (RGB levels)
GX = dict(R=-0.30 / 0.9, G=0.25 / 0.9, B1=-0.21 / 0.9, B2=-0.48 / 0.9)   # per canvas px of |x - xc|
WCLAMP_H = 1450                                                           # 725 canvas px, in h


def _c(R, G, B):
    return (R, G, B)


# ring 0..7 x row (rule, bar, gap): R = (aR, sR, fR), G = (aG, sG, fG), B = (a1, s1, a2, s2); s = +1 / -1
PAL_PHOTO = [
    # 0 corner (barred): rule mint, bar olive, gap green
    [_c((-264, -1, 0), (58, 1, 0), (104, -1, 520, 1)), _c((376, 1, 0), (-44, 1, 0), (168, 1, -360, -1)),
     _c((342, 1, 0), (-10, 1, 0), (160, 1, 408, 1))],
    # 1 cyan (plain): rule olive -> red, bar = gap cyan (R folded)
    [_c((336, 1, 0), (-10, 1, 0), (160, 1, 424, 1)), _c((252, 1, 1), (72, 1, 0), (344, 1, 536, 1)),
     _c((252, 1, 1), (72, 1, 0), (344, 1, 536, 1))],
    # 2 lavender (barred): rule red, bar lavender, gap light blue
    [_c((352, 1, 1), (-24, 1, 0), (152, 1, 424, 1)), _c((290, 1, 1), (40, 1, 0), (176, -1, 504, 1)),
     _c((250, 1, 1), (74, 1, 0), (216, -1, 536, 1))],
    # 3 spire (plain): magenta, G folded (the lit centre)
    [_c((356, 1, 0), (-38, 1, 1), (152, 1, 424, 1)), _c((360, 1, 0), (-40, 1, 1), (152, 1, 408, 1)),
     _c((356, 1, 0), (-40, 1, 1), (152, 1, 408, 1))],
    # 4 foot (barred): rule = gap purple, bar coral
    [_c((354, 1, 0), (26, -1, 0), (168, 1, 344, 1)), _c((384, 1, 0), (66, -1, 0), (128, 1, 280, 1)),
     _c((354, 1, 0), (26, -1, 0), (168, 1, 328, 1))],
    # 5 violet (plain, entering from the bottom)
    [_c((320, 1, 0), (20, -1, 0), (200, 1, 400, 1))] * 3,
    # 6 teal (barred): rule mint, bar navy teal, gap teal
    [_c((-264, -1, 0), (58, 1, 0), (104, -1, 520, 1)), _c((150, 1, 0), (20, 1, 0), (330, 1, 600, 1)),
     _c((60, 1, 0), (90, 1, 0), (300, 1, 600, 1))],
    # 7 green (plain): the top-corner sliver
    [_c((342, 1, 0), (-10, 1, 0), (160, 1, 408, 1))] * 3,
]
# per-class floors: the photo's 3rd percentile (rings 0-4), so a band far from the lit centre keeps a dim version
# of its own colour instead of going black
FLOOR = [
    [(0, 214, 99), (37, 98, 0), (2, 132, 0)],
    [(0, 72, 2), (0, 148, 102), (0, 148, 102)],
    [(0, 6, 20), (0, 48, 112), (2, 82, 136)],
    [(0, 0, 103), (0, 0, 103), (0, 0, 103)],
    [(61, 0, 161), (114, 0, 119), (61, 0, 161)],
    [(50, 0, 140)] * 3,
    [(0, 200, 90), (0, 40, 80), (0, 80, 90)],
    [(2, 132, 0)] * 3,
]


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


def wx_rom():
    """32-bit words: R | G << 8 | B1 << 16 | (B2 / 2) << 24 (B2 is used doubled)."""
    out = []
    for i in range(256):
        px = 4 * i + 2                      # bin centre, canvas px (h >> 3 = 4 px per entry)
        r = min(int(round(-GX['R'] * px)), 255)
        g = min(int(round(GX['G'] * px)), 255)
        b1 = min(int(round(-GX['B1'] * px)), 255)
        b2h = min(int(round(-GX['B2'] * px / 2)), 255)
        out.append(r | (g << 8) | (b1 << 16) | (b2h << 24))
    return out


def _tc(v, w):
    return v & ((1 << w) - 1)


def class_rom():
    """Ramp words (48 bits, 44 used), index ring * 4 + row type."""
    out = [0] * 256
    for ring in range(8):
        for rt in range(3):
            (aR, sR, fR), (aG, sG, fG), (a1, s1, a2, s2) = PAL_PHOTO[ring][rt]
            w = _tc(aR, 10) | ((sR < 0) << 10) | (fR << 11)
            w |= (_tc(aG, 8) | ((sG < 0) << 8) | (fG << 9)) << 12
            w |= (a1 | ((s1 < 0) << 9)) << 22
            w |= (_tc(a2, 11) | ((s2 < 0) << 11)) << 32
            out[ring * 4 + rt] = w
    return out


def floor_rom():
    """Class floors (32 bits, 24 used): R | G << 8 | B << 16, index ring * 4 + row type."""
    out = [0] * 256
    for ring in range(8):
        for rt in range(3):
            fl = FLOOR[ring][rt]
            out[ring * 4 + rt] = fl[0] | (fl[1] << 8) | (fl[2] << 16)
    return out


# RGB (8 bit) -> 10-bit YUV in the hardware convention (u = Cr, v = Cb), BT.601, one table per input channel,
# Y | U << 10 | V << 20 (mod 1024 terms: the sums of the three tables are taken mod 1024 and never wrap).
# The offsets 64 / 512 / 512 ride in the R table.
CY = [0.299 * 876 / 255, 0.587 * 876 / 255, 0.114 * 876 / 255]
CU = [0.5 * 896 / 255, -0.418688 * 896 / 255, -0.081312 * 896 / 255]
CV = [-0.168736 * 896 / 255, -0.331264 * 896 / 255, 0.5 * 896 / 255]


def yuv_rom(ch):
    out = []
    for v in range(256):
        y = int(round(CY[ch] * v)); u = int(round(CU[ch] * v)); w = int(round(CV[ch] * v))
        if ch == 0:
            y += 64; u += 512; w += 512
        out.append((y & 1023) | ((u & 1023) << 10) | ((w & 1023) << 20))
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


def vhd_table(name, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of std_logic_vector(%d downto 0);" % ("t_" + name.lower(), depth - 1, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % (width // 4, v) for v in vals]
    per = 8
    for i in range(0, len(items), per):
        lines.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by steeple.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package steeple_pkg is",
             vhd_table("C_ST_EXP2", 256, 16, exp2_rom()),
             vhd_table("C_ST_WX", 256, 32, wx_rom()),
             vhd_table("C_ST_CLS", 256, 48, class_rom()),
             vhd_table("C_ST_FL", 256, 32, floor_rom()),
             vhd_table("C_ST_YR", 256, 32, yuv_rom(0)),
             vhd_table("C_ST_YG", 256, 32, yuv_rom(1)),
             vhd_table("C_ST_YB", 256, 32, yuv_rom(2)),
             "\n".join(kpal_vhdl(False)),       # K5 Palette steps 2..9 (no 13/16 luma scale after this point)
             "end package steeple_pkg;", ""]
    with open(os.path.join(HERE, "steeple_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
