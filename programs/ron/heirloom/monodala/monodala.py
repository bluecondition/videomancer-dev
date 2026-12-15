#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
MONODALA - build hook.  Generates monodala_pkg.vhd (pure Python, no numpy).

Monodala: concentric contour rings over the whole screen, bent by the video, drawn as accent lines over a
ground of one colour (Heirloom Mandala's contour shaper and colour look, without its face).

ROMs (std_logic_vector):
  C_GP   2048 x 8          line pulse, address width(4) & phase(7); entry = 232 * shape(phase)^e(width)
                           (Mandala's 16 width banks, exponent 0.12 .. 8)
  C_HUE   512 x 30         colour wheel, address ink(1) & hue(8): Y - 64 (10, unsigned) & U (10, signed)
                           & V (10, signed), hardware convention (U = Cr, V = Cb). Ink 0 = the pure hue at
                           full level (HSV S = V = 1), ink 1 = the same hue at 3/8 level.
  C_KPAL  512 x 16         K5 Palette steps 2..9 (v0.3.0): the shared Heirloom palettes (kpal snippet below)
"""

import colorsys
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# the stripe profile over one period (16 samples, peak 234) and the 16 width exponents
GS = [234, 211, 172, 127, 82, 44, 15, 6, 8, 22, 50, 85, 125, 160, 192, 220]
WEXP = [0.12, 0.15, 0.19, 0.24, 0.31, 0.4, 0.52, 0.68, 0.84, 1.0, 1.35, 1.85, 2.6, 3.7, 5.4, 8.0]


def gp_table():
    out = []
    for w in range(len(WEXP)):
        for p in range(128):
            ph = (p + 0.5) / 128 * 16
            i0 = int(ph) % 16
            fr = ph - int(ph)
            sh = (GS[i0] * (1 - fr) + GS[(i0 + 1) % 16] * fr) / 234.0
            out.append(min(255, int(round(232 * sh ** WEXP[w]))))
    return out


def hue_table():
    out = []
    for ink, lev in ((0, 1.0), (1, 0.375)):
        for h in range(256):
            r, g, b = (round(255 * lev * c) for c in colorsys.hsv_to_rgb(h / 256.0, 1.0, 1.0))
            y = (66 * r + 129 * g + 25 * b) >> 6
            u = (112 * r - 94 * g - 18 * b) >> 6
            v = (112 * b - 38 * r - 75 * g) >> 6
            out.append(((y & 1023) << 20) | ((u & 1023) << 10) | (v & 1023))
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



def emit():
    def arr(name, typ, vals, bits):
        vals = [v & ((1 << bits) - 1) for v in vals]
        body = []
        for i in range(0, len(vals), 16):
            body.append("        " + ", ".join(f'"{v:0{bits}b}"' for v in vals[i:i + 16]))
        return f"    constant {name} : {typ} := (\n" + ",\n".join(body) + "\n    );"
    consts = [arr("C_GP", "t_rom_gp", gp_table(), 8), arr("C_HUE", "t_rom_hue", hue_table(), 30)]
    consts.extend(kpal_vhdl(True))   # the output box scales luma 13/16 toward black after the palette stage
    txt = f"""-- monodala_pkg.vhd -- GENERATED by monodala.py; edit the generator, not this file.
--
-- C_GP:  line pulse, address width(4) & phase(7).
-- C_HUE: colour wheel, address ink(1) & hue(8): Y - 64 & U & V (10 bits each; U, V signed; U = Cr).
-- C_KPAL: K5 Palette steps 2..9 (the shared Heirloom palettes), slot & warm & band -> Y/16, U/32, V/32.

library ieee;
use ieee.std_logic_1164.all;

package monodala_pkg is
    type t_rom_gp is array(0 to 2047) of std_logic_vector(7 downto 0);
    type t_rom_hue is array(0 to 511) of std_logic_vector(29 downto 0);
{chr(10).join(consts)}
end package monodala_pkg;
"""
    with open(os.path.join(HERE, "monodala_pkg.vhd"), "w") as fh:
        fh.write(txt)


if __name__ == "__main__":
    emit()
