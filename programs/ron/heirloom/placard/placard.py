#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
PLACARD v0.3.0 - build hook.  Writes placard_pkg.vhd next to this file (pure python: the builder runs it with
the system python3).

Heirloom from the clip WIN_20230221_00_58_22 at 0.5 s (see .heirloom_work/rb_placard/notes.md).  The picture:
a magenta ground with thin black arcs (contours of an H ramp whose rate is modulated by a vertical oscillator,
F = x * u(phi) / lambda), diagonal CMYK zones (a folded diagonal ramp Z = |x - 1.8 y|: white, cyan, flat
magenta, yellow, black), vertical bars / horizontal stripes / hatched bars keyed inside the white and cyan
zones, two kinds of band (the "roads": contours of the product field P = (x + 200)(y - y0) coloured by the
cyclic CMYK palette), dark mosaic skirts, all rolling down the frame, inside a black letterbox frame.

Package contents (also read by imodel.py):
  C_PL_COS   1024 x 8   signed round(127 cos(2 pi (i - 108) / 470)), i = vertical phase in lines (0..939)
  C_PL_EXP2  256 x 16   round(32768 * 2^(i/256))
  C_PL_STR   1024 x 4   bit 0 = stripe row ((i mod 30) < 15), bits 2..1 = hatch row ((i mod 8) >> 1)
  C_PL_PAL   512 x 32   {Y, U, V, 00}: index = K5 step * 32 + class.  Steps 0 / 1 (Print / Neon, the clip's
                        palettes): luma pre-scaled 16/13 for the shell's 13/16 output scale and capped at 940
                        (drawn whites ~777).  Steps 2..9 (v0.3.0, uniform Heirloom controls): the shared K5
                        palettes (KPAL from the snippet below, pasted unchanged; C_KPAL is not emitted) as one tone
                        ramp per palette (kpal_tone), luma stored as is (post13: the shell's 13/16 comes after).
                        Steps 10..15 (never selected) repeat Print.  Colours in the hardware convention
                        (U register = Cr, V register = Cb).
Classes: 0 ground, 1 ground + thin arc, 2 black arc, 3 white, 4 cyan, 5 flat magenta, 6 yellow, 7 black,
8 navy (mosaic), 9 navy thin, 10 navy thick, 11..14 hatch W / C / M / k, 15 band dark, 16..31 band palette.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

BAND_RGB = [(130, 140, 140), (175, 185, 185), (215, 220, 220), (235, 240, 240), (120, 240, 250), (40, 250, 255),
            (200, 90, 240), (252, 22, 252), (252, 22, 252), (170, 110, 250), (150, 220, 240), (165, 175, 175),
            (65, 70, 65), (140, 140, 25), (70, 75, 70), (100, 105, 105)]
BAND_RGB_NEON = [(130, 140, 140), (175, 185, 185), (215, 220, 220), (235, 240, 240), (120, 250, 130), (40, 255, 60),
                 (250, 90, 90), (250, 40, 40), (250, 40, 40), (120, 140, 255), (160, 190, 255), (165, 175, 175),
                 (65, 70, 65), (40, 40, 160), (70, 75, 70), (100, 105, 105)]

def mul(c, k):
    return tuple(int(round(v * k)) for v in c)

PALS = []
# palette 0: Print (the clip)
g = (251, 18, 175); nv = (24, 27, 55); bk = (12, 12, 14)
PALS.append([g, mul(g, 0.62), bk, (234, 238, 240), (31, 247, 252), (252, 22, 252), (252, 249, 10), bk,
             nv, mul(nv, 0.7), mul(nv, 0.45), (234, 238, 240), (31, 247, 252), (252, 22, 252), bk, (60, 62, 60)] + BAND_RGB)
# palette 1: Neon (navy ground, white / green / red / blue zones)
g = (20, 20, 90); nv = (60, 10, 30)
PALS.append([g, mul(g, 0.62), bk, (240, 240, 240), (40, 250, 60), (250, 40, 40), (60, 90, 255), bk,
             nv, mul(nv, 0.7), mul(nv, 0.45), (240, 240, 240), (40, 250, 60), (250, 40, 40), bk, (60, 62, 60)] + BAND_RGB_NEON)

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

def kpal_tone(i):
    """32 class colours of shared palette i (KPAL[i], K5 step i + 2), 10-bit (y, u, v).  The palette's four colours
    sorted by luma make one ramp c0 -> c1 -> c2 -> c3 (position t = 0 .. 3), and each class takes the place on it
    that its Print colour has in the clip's tone order: black arcs / frame / zone K = c0, the ground = c1 (the
    thin-arc ground 0.62 of the way up from c0, as Print darkens it), the flat-magenta zone a little above the
    ground (1.3), the cyan zone c2, the yellow zone half-way to c3 (2.5), the white zone c3, the mosaic navies dark
    (0.3 / 0.45 / 0.6).  The road palette and its dark line take t from their Print luma through the same knots
    (black 116 -> 0, ground 511 -> 1, cyan 838 -> 2, white 940 -> 3).  The tone-band table of the yolk block
    would put white, cyan and yellow (Y 838..940 pre-scale, all but yellow cool) on one accent, merging the zones."""
    cs = sorted([kpal_hw10(x) for x in KPAL[i][1:]], key=lambda c: c[0])

    def at(t):
        k = min(2, int(t))
        f = t - k
        return tuple(cs[k][j] + (cs[k + 1][j] - cs[k][j]) * f for j in range(3))

    def from_luma(y):
        for (y0, t0), (y1, t1) in zip(KNOTS, KNOTS[1:]):
            if y <= y1:
                return t0 + (t1 - t0) * max(0.0, (y - y0)) / float(y1 - y0)
        return 3.0
    KNOTS = [(116, 0.0), (511, 1.0), (838, 2.0), (940, 3.0)]
    t = [1.0, 0.62, 0.0, 3.0, 2.0, 1.3, 2.5, 0.0, 0.6, 0.45, 0.3, 3.0, 2.0, 1.3, 0.0]
    t += [from_luma(prescale(rgb_to_hw10(c))[0]) for c in PALS[0][15:32]]
    out = []
    for tt in t:
        y, u, v = at(tt)
        out.append((max(64, min(940, int(round(y)))), max(24, min(1000, int(round(u)))),
                    max(24, min(1000, int(round(v))))))
    return out

def rgb_to_hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (round(64 + y * 876), round(512 + cr * 896), round(512 + cb * 896))

def prescale(yuv):
    y, u, v = yuv
    y2 = 64 + (y - 64) * 16.0 / 13.0
    y2 = int(round(min(940, max(64, y2))))
    return (y2, min(1000, max(24, int(u))), min(1000, max(24, int(v))))

def word(yuv):
    y, u, v = prescale(yuv)
    return (y << 22) | (u << 12) | (v << 2)

def cos_rom():
    out = []
    for i in range(1024):
        if i < 940:
            out.append(int(round(127 * math.cos(2 * math.pi * (i - 108) / 470.0))))
        else:
            out.append(0)
    return out

def str_rom():
    return [(1 if (i % 30) < 15 else 0) | (((i % 8) >> 1) << 1) for i in range(1024)]

def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]

def pal_rom():
    """512 words: K5 step * 32 + class (steps 0 / 1 Print / Neon, 2..9 the shared palettes, 10..15 Print)."""
    out = []
    for pal in PALS:
        assert len(pal) == 32
        out += [word(rgb_to_hw10(c)) for c in pal]
    for i in range(len(KPAL)):
        out += [(y << 22) | (u << 12) | (v << 2) for (y, u, v) in kpal_tone(i)]
    while len(out) < 512:
        out += out[:32]
    return out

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
    parts = ["-- Generated by placard.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package placard_pkg is",
             vhd_table("C_PL_COS", "signed", 1024, 8, cos_rom(), signed=True),
             vhd_table("C_PL_EXP2", "unsigned", 256, 16, exp2_rom()),
             vhd_table("C_PL_STR", "unsigned", 1024, 4, str_rom()),
             vhd_table("C_PL_PAL", "std_logic_vector", 512, 32, pal_rom()),
             "end package placard_pkg;", ""]
    with open(os.path.join(HERE, "placard_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))

if __name__ == "__main__":
    main()
