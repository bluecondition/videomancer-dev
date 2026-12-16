#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
MARBLE v0.2.0 - build hook.  Writes marble_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  Fitted to the clip still WIN_20230914_01_59_34 at 4.0 s (.heirloom_work/rb_marble/notes.md).

The still is an RGB patch:
  B  = the cream-band key of one hard-synced, FM'd horizontal oscillator u (band ROM: kb, kg, kr over u)
  G  = a wider, slower window of the same oscillator (kg) over a warm floor and the figure field
  R  = a nested-rhombus lattice (rotated triangle pair over a kaleidoscope-folded x) through a ring colouriser

Package contents (all tables also read by .heirloom_work/rb_marble/imodel.py):
  C_MB_BAND  256 x 16   {kb(6), kg(6), kr(4)} over u = i / 256 (cream band from u = 0 to the duty 0.485)
  C_MB_RING  1024 x 8   R over the ring index i / 64 (black core below 0.424 rings, then a ring every 1.0)
  C_MB_SIN   256 x 8    round(127 sin(2 pi i / 256)), signed (melt oscillators)
  C_MB_COS   1024 x 16  round(32767 cos(2 pi i / 1024)), signed (the vertical FM sine)
  C_MB_EXP2  256 x 16   round(32768 * 2^(i / 256))
  C_KPAL     512 x 16   K5 Palette steps 2..9 (v0.2.0, the shared Heirloom snippet below, pasted unchanged)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DUTY = 0.485          # cream / period
CORE = 50.0 / 118.0   # core radius, ring units
RMIN = 70.0           # darkest ring level
RHW = 0.30            # ring half-width (of a ring period)

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

def band_rom():
    out = []
    for i in range(256):
        u = (i + 0.5) / 256.0
        du = u - 1.0 if u > 0.5 else u
        if u > 0.5 + DUTY / 2:
            kb = clamp((du + 0.045) / 0.09, 0, 1)
            kg = clamp((du + 0.07) / 0.04, 0, 1)
        else:
            kb = clamp(min((du + 0.045) / 0.09, (DUTY + 0.03 - u) / 0.06), 0, 1)
            kg = clamp(min((du + 0.07) / 0.04, (DUTY + 0.13 - u) / 0.11), 0, 1)
        kr = 1.0 - 0.85 * clamp(1.0 - abs(du + 0.045) / 0.03, 0, 1)
        kb6 = int(round(kb * 63)); kg6 = int(round(kg * 63)); kr4 = int(round(kr * 15))
        out.append((kb6 << 10) | (kg6 << 4) | kr4)
    return out

def ring_rom():
    out = []
    for i in range(1024):
        r = i / 64.0
        if r < CORE:
            a = CORE - 20.0 / 118.0
            v = 0.0 if r < a else 240.0 * (r - a) / (CORE - a)
        else:
            q = (r - CORE) % 1.0
            bump = clamp(1.0 - abs(q - 0.55) / RHW, 0, 1)
            v = 240.0 - (240.0 - RMIN) * clamp(bump * 1.25, 0, 1)
        out.append(int(round(clamp(v, 0, 255))))
    return out

def sin_rom():
    return [int(round(127 * math.sin(2 * math.pi * i / 256.0))) for i in range(256)]

def cos_rom():
    return [int(round(32767 * math.cos(2 * math.pi * i / 1024.0))) for i in range(1024)]

def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]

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
    parts = ["-- Generated by marble.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package marble_pkg is",
             vhd_table("C_MB_BAND", "unsigned", 256, 16, band_rom()),
             vhd_table("C_MB_RING", "unsigned", 1024, 8, ring_rom()),
             vhd_table("C_MB_SIN", "signed", 256, 8, sin_rom(), signed=True),
             vhd_table("C_MB_COS", "signed", 1024, 16, cos_rom(), signed=True),
             vhd_table("C_MB_EXP2", "unsigned", 256, 16, exp2_rom()),
             "\n".join(kpal_vhdl(True)),   # post13: marble scales luma 13/16 after the palette stage
             "end package marble_pkg;", ""]
    with open(os.path.join(HERE, "marble_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))

if __name__ == "__main__":
    main()
