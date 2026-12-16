#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
SERPENT v0.2.0 - build hook.  Writes serpent_pkg.vhd next to this file (pure python: the builder runs it with
the system python3).  imodel.py (.heirloom_work/rb_serpent) imports the same constants and tables.

Fitted to the clip still WIN_20230529_01_27_21 at 0.5 s (see .heirloom_work/rb_serpent/notes.md):

  u(x, y)  = phi(y) + m(y) (x - 1000) / 1000           the S colour field: one ramp per line (a horizontal ramp
                                                       whose offset and gain are vertical CVs), fitted per row
                                                       with coherence 0.93-0.98
  phi(y)   = 0.8662 + 0.2715 cos(th - 0.1041) + 5.480 E      E = max(0, y - 630) / 1080: the bottom fan
  m(y)     = 0.9097 + 6.360 E                                (u per 1000 px)
  th(y)    = 2 pi (y - 110) / 790 - scroll              the vertical oscillator (scrolls down 160 lines/s)
  colour   = R 100 X + 90 Y - 20 frac(u), G 10 + 213 frac(u), B 297 - 136 X - 55 Y - 25 frac(u)
             (X, Y = px / 1000; G is a sawtooth of u, R / B a diagonal ramp: rms 5 / 31 / 17 levels)
  body     = between xL(y) = 726.5 + 74.4 cos(th - 2.726) - 1477 E and xR(y) = 1396.6 + 194.0 cos(th - 3.080)
             (blended to the kink line x = 1390 in the fan); a soft window T, keyed against a sawtooth column
             oscillator (22.48 per 1920 px, fast 1/8 fall): fins, teeth and the body's vertical right edges
  holes    = lens slots in alternate columns where |cos(th + 0.119 + 6.8 E)| > 0.62
  tails    = fins and red bands along the integer contours of u right of the body (the tip, and in the fan
             a second, gentler field beyond x = 1390: 0.594 u(1390) + 0.41 + 0.45 (x - 1390) / 1000)
  halo     = a red layer (246, 9, 1) around the body and the tails, with black stripes, showing through holes

Package contents:
  C_SP_COS   1024 x 16  round(32767 cos(2 pi i / 1024)), signed
  C_SP_EXP2  256 x 16   round(32768 * 2^(i/256))
  C_SP_GR, C_SP_GG, C_SP_GB   256 x 32   per-gun YCrCb contributions of the level (R, G, B guns):
                        {Y' * 876 * 16/13 (10 bits), Cr * 896 (11 bits signed), Cb * 896 (11 bits signed)}
                        (luma pre-scaled 16/13 for the shell's 13/16 output scale; the RTL caps it at 940)
  C_KPAL     512 x 16   the K5 Palette's shared steps 2..9 (v0.2.0, the Heirloom kpal snippet, post13)
Colours are summed in the hardware convention (U register = Cr, V register = Cb).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ fitted model, fixed point
Q24 = 1 << 24
PHI0_Q24 = 14531920          # 0.86617 u
CPHI_Q24 = 4554836           # 0.27149 u (cos amplitude of phi)
PSI_PHI = 277969             # phase of phi's cosine, Q24 periods
FPHI_Q28 = 85136             # 5.48044 u per E, per Q4 line: 5.48044 / 17280 * 2^28
MH0_Q28 = 122098             # m0 / 2000 u per h (0.90970 u per 1000 px)
MH1_Q36 = 12647              # Fm / 1080 / 2000 / 16 * 2^36 (u per h per Q4 line)
XL0_Q8 = 371979              # 726.52 px = 1453.04 h, Q8
CL_Q8 = 38107                # 74.43 px (cos amplitude of xL), h Q8
PSI_L = 7279932
FL_Q16 = -11201              # -1476.76 px per E: h Q16 per Q4 line
XR0_Q8 = 715059              # 1396.60 px
CR_Q8 = 99315                # 193.97 px
PSI_R = 8223516
XK_H = 2780                  # the kink line, 1390 px
YF4 = 10080                  # fan start, line 630 (Q4)
TQ0 = 21237                  # 1080 / 790 turns per 1080 lines: Q24 periods per line
Y0_LINES = 110               # the oscillator's peak (the tongue) at line 110
DH_Q24 = 318553              # hole rows: + 15 / 790 period
HW_Q24 = 1051                # hole rows: + 6.8 rad per E, per Q4 line (Q24 periods)
BL_Q24 = 16182               # xR blend: f E / 0.06, per Q4 line
HV0 = 20316                  # 0.62 * 32767
HA_Q12 = 3277                # hole amplitude 0.8
TC_Q24 = 6878658             # tail field: + 0.41
TST_Q28 = 60398              # tail field slope 0.45 u per 1000 px, per h
CPH_Q24 = 98225              # 22.482 columns per 1920 px: Q24 column phase per h
COLX0_H = 37                 # column phase origin 18.6 px


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


def cos_rom():
    return [int(round(32767 * math.cos(2 * math.pi * i / 1024.0))) for i in range(1024)]


def gun_rom(g):
    """per-gun contributions: Y' (pre-scaled 16/13) and Cr / Cb, 10-bit units"""
    wy = (0.299, 0.587, 0.114)
    wcr = (0.5, -0.587 / 1.402, -0.114 / 1.402)
    wcb = (-0.299 / 1.772, -0.587 / 1.772, 0.5)
    out = []
    if True:
        for v in range(256):
            y = int(round(wy[g] * v / 255.0 * 876 * 16 / 13))
            cr = int(round(wcr[g] * v / 255.0 * 896)) & 0x7FF
            cb = int(round(wcb[g] * v / 255.0 * 896)) & 0x7FF
            out.append((y << 22) | (cr << 11) | cb)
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


def main():
    parts = ["-- Generated by serpent.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package serpent_pkg is",
             vhd_table("C_SP_COS", "signed", 1024, 16, cos_rom(), signed=True),
             vhd_table("C_SP_EXP2", "unsigned", 256, 16, exp2_rom()),
             vhd_table("C_SP_GR", "std_logic_vector", 256, 32, gun_rom(0)),
             vhd_table("C_SP_GG", "std_logic_vector", 256, 32, gun_rom(1)),
             vhd_table("C_SP_GB", "std_logic_vector", 256, 32, gun_rom(2)),
             "\n".join(kpal_vhdl(True)),   # the shell scales luma 13/16 after the palette stage
             "end package serpent_pkg;", ""]
    with open(os.path.join(HERE, "serpent_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
