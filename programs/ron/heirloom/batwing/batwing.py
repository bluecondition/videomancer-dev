#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
BATWING v0.1.0 - build hook.  Writes batwing_pkg.vhd next to this file (pure python: the builder runs it with the
system python3; imodel.py imports the same tables).

Fitted to the clip WIN_20230927_23_58_07 at 2.5 s (see .heirloom_work/rb_batwing/notes.md):

  xp  = distance from the tile seam, 0 .. 511 units (1 unit = 0.9297 virtual px at the photo's 952 px tile)
  sA  = TA(xp + waist(y) * max(0, 1 - xp / 184)) - 64             the wing sides (a sqrt-like ramp off the seam)
        TA(w) = 256 (0.0282 (0.9297 w)^0.6 - 0.165) + 64
  sB  = (795.6 - Dv(phi) (1 + 0.00154 xpb) - 0.226 xp) / 419.6     the bowtie's top / bottom (rolling vertical wave)
        Dv = the vertical oscillator's waveform (measured on the photo's top path), xpb = xp + RND(511 - xp)
        (the tile-centre fold rounded, radius 129 units)
  s   = min(sA, sB) -> palette; plateau key: xp > 202 and (Dv - 155) < 0.372 (511 - xp)

Package contents:
  C_BW_TA     512 x 9   TA(w) + 64 bias (s in Q8: 256 = one palette span, magenta edge at 0)
  C_BW_DV    1024 x 10  Dv(phi): phase 0.5 = the oscillator's peak row; virtual lines at the photo's 1117-line period
  C_BW_RND    512 x 8   u + r - sqrt(u^2 + r^2), r = 129 units
  C_BW_PAL   1024 x 24  {Y8, U8 (bit 0 = shade flag), V8}: index = colours * 512 + palette index
                        palette index: s < 1.0 -> s * 256 + 128 (clamped at 0); s >= 1.0 -> 384 + ((s - 1) * 256 mod 128)
  C_BW_EXP2   256 x 16  round(32768 * 2^(i/256))
  C_KPAL      512 x 16  K5 Palette steps 2..9 (v0.2.0, the shared Heirloom snippet below, pasted unchanged)
Colours in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 for the shell's 13/16
output scale, capped at 940.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ fitted model
UNIT = 476.0 / 512.0                 # virtual px per xp unit
KA, PA, A0 = 0.0282, 0.6, 0.165
PER = 1117.0
KN_PHI = [-558.5, -520, -480, -397, -365, -359, -327, -309, -281, -261, -249, -235, -225, -215, -204, -193, -185, -177,
          -170, -160, -100, 0, 100, 300, 470, 520, 558.5]
KN_DV = [558.5, 548, 525, 397, 370, 366, 349, 345, 332, 305, 276, 246, 231, 218, 204.5, 192.5, 182.7, 175.4,
         170.5, 155, 98, 0, 100, 300, 470, 535, 558.5]
RF = 129.0                           # fold rounding radius (xp units)

def interp(x, xs, ys):
    if x <= xs[0]: return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + t * (ys[i] - ys[i - 1])
    return ys[-1]

def ta_rom():
    out = []
    for w in range(512):
        v = 256.0 * (KA * (w * UNIT) ** PA - A0) + 64
        out.append(max(0, min(511, int(round(v)))))
    return out

def dv_rom():
    return [max(0, min(1023, int(round(interp((i / 1024.0 - 0.5) * PER, KN_PHI, KN_DV))))) for i in range(1024)]

def rnd_rom():
    return [max(0, min(255, int(round(u + RF - math.sqrt(u * u + RF * RF))))) for u in range(512)]

# ------------------------------------------------------------------ colours
def rgb_to_hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876.0, 512 + cr * 896.0, 512 + cb * 896.0)

def prescale8(yuv):
    """10-bit hardware YUV -> 8-bit words (luma pre-scaled 16/13, capped 940)"""
    y, u, v = yuv
    y2 = 64 + (y - 64) * 16.0 / 13.0
    y2 = min(940, max(64, y2))
    return (int(round(y2 / 4.0)) & 255, max(0, min(255, int(round(u / 4.0)))), max(0, min(255, int(round(v / 4.0)))))

# the photo's colours (k-means of the still) and the alternative "Meadow" set (the green / yellow alt clip)
MAG = (252, 0, 255); VIO = (99, 8, 243); YEL = (215, 223, 27); GRN = (17, 54, 7); NAV = (59, 25, 109)
DRK = (44, 31, 59); LIL = (178, 70, 249)
RAMP_END = (90, 8, 245)
# (every run >= 0.03 of the span: >= 3 rows at the steepest default gradient, so no band thins to a single row)
RUNS = [(0.20, 'GRN'), (0.27, 'VIO'), (0.30, 'YEL'), (0.335, 'GRN'), (0.38, 'YEL'),
        (0.50, 'VIO'), (0.565, 'YEL'), (0.60, 'GRN'), (0.63, 'YEL'), (0.685, 'VIO'), (0.74, 'GRN'), (0.795, 'VIO'),
        (0.845, 'GRN'), (0.88, 'VIO'), (0.91, 'GRN'), (0.94, 'YEL'), (0.97, 'VIO'), (1.0, 'DRK')]
SETS = [
    dict(MAG=MAG, RAMP_END=RAMP_END, VIO=VIO, YEL=YEL, GRN=GRN, NAV=NAV, DRK=DRK, LIL=LIL, SHD=(62, 16, 120)),
    dict(MAG=(232, 240, 4), RAMP_END=(150, 200, 40), VIO=(5, 108, 0), YEL=(240, 246, 70), GRN=(8, 57, 3),
         NAV=(81, 58, 141), DRK=(53, 43, 85), LIL=(124, 98, 176), SHD=(3, 62, 0)),
]

def step_colour(s, C):
    """(rgb, shade flag) of the palette at s (the photo's band sequence, from the bottom path at the tile centre)"""
    if s < 0: return C['MAG'], 0
    if s < 0.11:
        t = s / 0.11
        return tuple(C['MAG'][j] + t * (C['RAMP_END'][j] - C['MAG'][j]) for j in range(3)), 0
    prev = 0.11
    for end, name in RUNS:
        if s < end: return C[name], 1 if name == 'VIO' else 0
        prev = end
    return C['DRK'], 0

def pal_rom():
    out = [0] * 1024
    for p, C in enumerate(SETS):
        for i in range(512):
            if i < 384: s = (i - 128) / 256.0
            else: s = 0.5 + 0.5 * (i - 384) / 128.0          # s >= 1: the upper bands repeat (inside an inverted key)
            acc = [0.0, 0.0, 0.0]; fl = 0
            for d in (-0.012, -0.006, 0.0, 0.006, 0.012):     # soft band edges (~2 px at the photo's gradient)
                c, f = step_colour(s + d, C)
                for j in range(3): acc[j] += c[j] / 5.0
                if d == 0.0: fl = f
            y, u, v = prescale8(rgb_to_hw10(acc))
            u = (u & 0xFE) | fl
            out[p * 512 + i] = (y << 16) | (u << 8) | v
    return out

def lilac_words():
    return [prescale8(rgb_to_hw10(C['LIL'])) for C in SETS]

def shade_words():
    """the violet bands where the wing-side term wins (the photo's navy / dark-purple sides)"""
    return [prescale8(rgb_to_hw10(C['SHD'])) for C in SETS]

def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]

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
    items = []
    for v in vals:
        items.append('x"%0*X"' % ((width + 3) // 4, v) if width % 4 == 0 else 'to_unsigned(%d, %d)' % (v, width))
    per = 16 if width % 4 == 0 else 8
    for i in range(0, len(items), per):
        lines.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)

def main():
    lw = lilac_words(); sw = shade_words()
    parts = ["-- Generated by batwing.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package batwing_pkg is",
             vhd_table("C_BW_TA", "unsigned", 512, 9, ta_rom()),
             vhd_table("C_BW_DV", "unsigned", 1024, 10, dv_rom()),
             vhd_table("C_BW_RND", "unsigned", 512, 8, rnd_rom()),
             vhd_table("C_BW_PAL", "std_logic_vector", 1024, 24, pal_rom()),
             vhd_table("C_BW_EXP2", "unsigned", 256, 16, exp2_rom()),
             "    constant C_BW_LIL0 : std_logic_vector(23 downto 0) := x\"%02X%02X%02X\";" % lw[0],
             "    constant C_BW_LIL1 : std_logic_vector(23 downto 0) := x\"%02X%02X%02X\";" % lw[1],
             "    constant C_BW_SHD0 : std_logic_vector(23 downto 0) := x\"%02X%02X%02X\";" % sw[0],
             "    constant C_BW_SHD1 : std_logic_vector(23 downto 0) := x\"%02X%02X%02X\";" % sw[1],
             "\n".join(kpal_vhdl(True)),   # the shell scales luma 13/16 after the palette stage
             "end package batwing_pkg;", ""]
    with open(os.path.join(HERE, "batwing_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))

if __name__ == "__main__":
    main()
