#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
BOBBIN v0.3.0 - build hook.  Writes bobbin_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  imodel.py (.heirloom_work/rb_bobbin) imports the same numbers and tables.

Fitted to the photo WIN_20221124_23_13_07 (1920 x 1080 = the whole canvas; .heirloom_work/rb_bobbin/notes.md).
The picture is a 2-D tiling of a column pattern:
  across   u = (x - 520) mod 948 virtual px (u = 0 at the bulb axis, the eye axis at u = 462), in half px here
  down     s = (y - 7) mod 522; yf = min(s, 522 - s) (Mirror) or s / 2 (Run) = distance to the bulb row;
           ve = 261 - yf; se = |s - 255| (the eye row, 6 lines above the mirror line)
  columns  16 regions between 15 edges (base x K4 spread about the eye axis + pinch weight x profile(ve) x K3);
           each region draws a solid ink, a ladder (a dash bit of the line phase), a quad (two dash bits) or a
           bar (blue around the bulb rows), with other inks in the eye zone (ve < 72), the lens and its core
  eye      lens se * 256 / He < g(|dx|) (g = 255 (1 - (dx / 272)^2), Diamond 383 (1 - |dx| / 272)), pupil
  bulb     half-width A + B f(yf / Hb) (the measured profile), soft 28 px; post (neck) half-width 84, soft
  stack    the post / bulb / pupil inks change with absolute y (black block, magenta band, red mound, blue slab)

Package contents (all integer):
  C_BB_EXP2  256 x 16  round(32768 * 2^(i/256))
  C_BB_LROM  1024 x 8  the per-line engine's tables: 0..255 bulb profile FPRO f(i / 255) (i = yf / Hb in 1/255,
                       255 at the centre); 256..511 pupil half-width PUPR 255 sqrt(1 - (q / 256)^2);
                       512..767 pinch profile PLR 255 cos^2(pi ve / 522) (index ve / 2); 768..1023 the
                       S8 Diamond bulb profile FPROD 255 (1 - i / 255) (faceted, a straight taper)
  C_BB_GLEN  512 x 9   lid table, index = s8 * 256 + |dx| / 2 (virtual px): lens 255 (1 - (dx / 272)^2);
                       S8 Diamond 511 (1 - |dx| / 380) (twice as tall, longer, pointed)
  C_BB_EBD   16 x 12   column edge bases minus the eye axis (half px, signed), entry 15 unused
  C_BB_EW    16 x 9    edge weights: src(2) n1(1) sa(2) useb(1) n2(1) sb(2)
  C_BB_OCT   128 x 4   per (palette, region, zone): octave(2) solid(1) invert(1) (the dash ink is the darker one;
                       the invert bit is unused, kept so the table stays as reviewed)
  C_BB_PAT   512 x 3   ink per (region 4, zone 2, bar, d1, d0)
  C_BB_PAL   512 x 32  blend palette, Y | U << 10 | V << 20: night * 256 + ink_a * 32 + ink_b * 8 + k (an overlay
                       over ink a, k / 7).  (v0.1.0's second half, the camera duotone, is gone: v0.2.0's camera only
                       bends and reshapes the geometry, see CAM)
  C_KPAL     512 x 16  K5 Palette steps 2..9 (v0.3.0, uniform Heirloom controls): the shared Kinetic palettes,
                       from the kpal snippet below (pasted unchanged; post13: luma 13/16 comes after the stage)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# inks: 0 cream, 1 maroon, 2 black, 3 blue, 4 olive, 5 yellow, 6 magenta, 7 red (hardware convention, measured)
CR, MA, BK, BL, OL, YE, MG, RD = range(8)
PAL_CREAM = [(842, 553, 493), (255, 658, 513), (175, 526, 477), (247, 469, 870),
             (280, 538, 415), (777, 628, 102), (432, 883, 672), (355, 894, 360)]
# Night: a black ground, the cream and the dark inks swapped (rgb picks, converted below)
NIGHT_RGB = [(22, 18, 28), (238, 168, 190), (243, 220, 217), (130, 150, 255),
             (214, 205, 118), (122, 86, 8), (255, 16, 188), (237, 22, 8)]
BINK = [BK, BL, MG, RD]                      # the overlay inks (ink_b codes 0..3)

# camera (v0.2.0: geometry only).  d = Lm - mean (the smooth cell luma minus the last field's mean),
# kg = (3 K6 + K6^2 / 1024) / 64 (0..63).  One tap T = clip(floor(d kg / 2^SW), +-CW) (half px): the warp target (the
# warp tracker moves every x-driven element sideways); the bulb latch clip(T / 2, +-CB) (each bulb's half-width
# x (1 + c / 128), latched per bulb where the line crosses its axis); the lid term T / 2^(1 + lsh) uv.
# VC: the vertical pole's step clamp per 1080 line (state units: 256 = one luma level), x2 at 1080i, x4 at SD;
# BHH: the horizontal pole's shift at 1080 (one less at 720p / SD); NP: one horizontal pole (the read-ahead is
# 2^(BH - 3) cells).
CAM = dict(SW=5, CW=160, CB=63, VC=1024, BHH=5, NP=1)


def _rgb_to_hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return (int(round(64 + y * 876)), int(round(512 + cr * 896)), int(round(512 + cb * 896)))


PAL_NIGHT = [_rgb_to_hw10(c) for c in NIGHT_RGB]

# ------------------------------------------------------------------ geometry (virtual px / lines; half px = h)
TILE_H = 1896              # tile period, half px
EYE_H = 924                # eye axis, half px (u = 462 px)
POST_OFF_H = 42            # post centre = bulb centre - 21 px
POST_R_H = 190             # neck alpha = (190 - |dp|) >> 3   (84 px post, 28 px ramp)
PH0 = 8192                 # ladder phase offset, Q16 periods (0.125)
RUN_TOP = 189              # the run window min(yf, 189 - yf) ends at the eye zone (ve = 72)
EZ = 72                    # eye zone half-height (lines): ladders halve their octave
INNER = 16                 # lens core half-height (lines)
HB0 = 100                  # blue bars: yf < 100 + |dx| / 4
ARROW_H = 480              # arrowhead apex |dx| (half px) at se = 0, slope 6.625 h per line, base 620 h
ARROW_B = 620
PUPIL_X_H = 38             # pupil centre dx (half px)
PUPIL_W_H = 124            # pupil half-width (half px)
STACK = (700, 840, 790, 985)   # post black from 700, magenta from 840; bulbs below 790: red, blue from 985

# column edges (u in half px) and their pinch weights: src 0 none, 1 long pinch PLk, 2 stepped PLr, 3 chevron PSk;
# term = (-1)^n1 (v >> sa) + useb (-1)^n2 (v >> sb)   (arithmetic shifts of the signed per-line value v)
EDGES = [  # (base_h, src, n1, sa, useb, n2, sb)
    (270, 2, 1, 0, 1, 1, 2),     # cream | rail          -1.25 PLr
    (354, 2, 1, 0, 1, 1, 2),     # rail | fine ladder    -1.25 PLr
    (400, 2, 1, 1, 1, 1, 3),     # fine | quad           -0.625 PLr
    (500, 0, 0, 0, 0, 0, 0),     # quad | ladder A
    (620, 0, 0, 0, 0, 0, 0),     # ladder A | ladder B
    (736, 3, 0, 0, 0, 0, 0),     # ladder B | blue bar L (chevron +PSk)
    (852, 0, 0, 0, 0, 0, 0),     # bar | cream bar
    (972, 0, 0, 0, 0, 0, 0),     # cream | maroon
    (1094, 3, 0, 0, 0, 0, 0),    # maroon | blue bar R (chevron)
    (1210, 0, 0, 0, 0, 0, 0),    # bar | maroon band
    (1366, 1, 0, 0, 1, 1, 3),    # maroon | cream         +0.875 PLk (the maroon band widens)
    (1442, 0, 0, 0, 0, 0, 0),    # cream | magenta wedge
    (1444, 1, 0, 0, 1, 1, 3),    # magenta | olive        +0.875 PLk
    (1512, 1, 0, 1, 1, 0, 2),    # olive | yellow         +0.75 PLk
    (1564, 0, 0, 0, 0, 0, 0),    # yellow | cream
]
DIA_P = 511                # S8 Diamond lids: peak (uv units, 2 He) and half-length (virtual px)
DIA_L = 380
MIN_H = 24                 # a region narrower than 12 px is absorbed (merged into the next)


def weight(v, n1, sa, useb, n2, sb):
    """the per-line pinch term of one edge (integer, half px)."""
    t = -(v >> sa) if n1 else (v >> sa)
    if useb:
        t += -(v >> sb) if n2 else (v >> sb)
    return t


# region patterns.  zone 0 outside, 1 eye zone (ve < 72), 2 lens, 3 lens core (se < 16)
# ('s', ink, alt, oct)  solid (camera gaps of the alt ink at the octave)
# ('l', oct, on, off)   ladder
# ('q', oct, [i0, i1, i2, i3])  quad, index d0 + 2 d1
# ('b', bar_ink, else_ink, alt, oct)  bar keyed on yf < HB0 + |dx| / 4
OUTZ = [('s', CR, MA, 1), ('s', YE, OL, 1), ('l', 0, CR, OL), ('q', 2, [CR, YE, OL, MG]),
        ('l', 1, CR, MA), ('l', 1, MA, CR), ('b', BL, MA, CR, 1), ('s', CR, MA, 1),
        ('s', MA, CR, 1), ('b', BL, MA, CR, 1), ('s', MA, CR, 1), ('s', CR, MA, 1),
        ('s', MG, CR, 1), ('s', OL, YE, 1), ('s', YE, OL, 1), ('s', CR, MA, 1)]
EYEZ = {2: ('l', 0, CR, OL), 3: ('q', 1, [YE, CR, OL, MG]), 4: ('l', 0, OL, CR), 5: ('l', 0, CR, OL)}
LENZ = [('e', CR), ('e', CR), ('l', 0, OL, CR), ('l', 0, MG, YE), ('l', 0, OL, CR), ('l', 0, CR, OL),
        ('e', YE), ('e', OL), ('e', OL), ('e', MG), ('e', CR), ('e', CR), ('e', CR), ('e', CR), ('e', CR),
        ('e', CR)]
CORZ = {4: ('l', 0, MG, YE), 5: ('l', 0, YE, MG)}


def zone_spec(r, z):
    if z == 0:
        return OUTZ[r]
    if z == 1:
        return EYEZ.get(r, OUTZ[r])
    if z == 2:
        return LENZ[r]
    return CORZ.get(r, LENZ[r])


def build_tables():
    T = {}
    T['EXP2'] = [int(round(32768 * 2 ** (i / 256))) for i in range(256)]
    # bulb profile, measured half-widths (px) at yf lines; normalised to Hb = 196, 255 at the centre
    py = [0, 20, 40, 60, 80, 100, 120, 140, 160, 180, 196]
    pw = [141, 139, 134, 126, 116, 103, 87, 68, 50, 26, 0]

    def interp(v, xs, ys):
        if v <= xs[0]:
            return ys[0]
        for i in range(1, len(xs)):
            if v <= xs[i]:
                t = (v - xs[i - 1]) / (xs[i] - xs[i - 1])
                return ys[i - 1] + t * (ys[i] - ys[i - 1])
        return ys[-1]
    T['FPRO'] = [int(round(255 * interp(i / 255 * 196, py, pw) / 141)) for i in range(256)]
    gl = []
    for s8 in range(2):
        for i in range(256):
            d = 2 * i / 272.0
            if d >= 1 and s8 == 0:
                gl.append(0)
            elif s8 == 0:
                gl.append(int(round(255 * (1 - d * d))))
            else:
                dd = 2 * i / DIA_L
                gl.append(0 if dd >= 1 else int(round(DIA_P * (1 - dd))))
    T['GLEN'] = gl
    T['FPROD'] = [int(round(255 * (1 - i / 255))) for i in range(256)]
    T['PUPR'] = [int(round(255 * math.sqrt(max(0.0, 1 - (q / 256) ** 2)))) for q in range(256)]
    T['PLR'] = [int(round(255 * math.cos(math.pi * min(2 * i, 261) / 522) ** 2)) for i in range(256)]
    T['EB'] = [e[0] for e in EDGES] + [0]
    T['EW'] = [(e[1] << 7) | (e[2] << 6) | (e[3] << 4) | (e[4] << 3) | (e[5] << 2) | e[6] for e in EDGES] + [0]
    oc, pat = [], []
    for night in range(2):
        Y = [c[0] for c in (PAL_NIGHT if night else PAL_CREAM)]
        for r in range(16):
            for z in range(4):
                sp = zone_spec(r, z)
                k = sp[0]
                inv = 0
                if k == 's':
                    o, solid = sp[3], 1
                    inv = int(Y[sp[1]] < Y[sp[2]])
                elif k == 'b':
                    o, solid = sp[4], 1
                    inv = int(max(Y[sp[1]], Y[sp[2]]) < Y[sp[3]])
                elif k == 'e':
                    o, solid = 0, 1
                elif k == 'l':
                    o, solid = sp[1], 0
                    inv = int(Y[sp[2]] < Y[sp[3]])
                else:
                    o, solid = sp[1], 0
                oc.append((o & 3) | (solid << 2) | (inv << 3))
    for r in range(16):
        for z in range(4):
            sp = zone_spec(r, z)
            for bar in range(2):
                for d1 in range(2):
                    for d0 in range(2):
                        k = sp[0]
                        if k == 's':
                            ink = sp[1] if d0 else sp[2]
                        elif k == 'e':
                            ink = sp[1]
                        elif k == 'l':
                            ink = sp[2] if d0 else sp[3]
                        elif k == 'q':
                            ink = sp[2][d0 + 2 * d1]
                        else:
                            ink = (sp[1] if bar else sp[2]) if d0 else sp[3]
                        pat.append(ink)
    T['OCT'] = oc
    T['PAT'] = pat
    pal = []
    for night in range(2):
        P = PAL_NIGHT if night else PAL_CREAM
        for a in range(8):
            for b in range(4):
                for k in range(8):
                    ya, ua, va = P[a]
                    yb, ub, vb = P[BINK[b]]
                    y = int(round(ya + (yb - ya) * k / 7))
                    u = int(round(ua + (ub - ua) * k / 7))
                    v = int(round(va + (vb - va) * k / 7))
                    pal.append(y | (u << 10) | (v << 20))
    T['PAL'] = pal
    return T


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


def _vec(name, vals, width, depth):
    lines = ['    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);' % (name.lower(), depth - 1, width - 1),
             '    constant %s : t_%s := (' % (name, name.lower())]
    body = []
    for i, v in enumerate(vals):
        body.append('        %d => "%s"' % (i, format(v & ((1 << width) - 1), '0%db' % width)))
    lines.append(',\n'.join(body))
    lines.append('    );')
    return '\n'.join(lines)


def write_pkg(path):
    T = build_tables()
    parts = ['-- generated by bobbin.py (do not edit)', 'library ieee;', 'use ieee.std_logic_1164.all;', '',
             'package bobbin_pkg is']
    parts.append(_vec('C_BB_EXP2', T['EXP2'], 16, 256))
    parts.append(_vec('C_BB_LROM', T['FPRO'] + T['PUPR'] + T['PLR'] + T['FPROD'], 8, 1024))
    parts.append(_vec('C_BB_GLEN', T['GLEN'], 9, 512))
    parts.append(_vec('C_BB_EBD', [b - EYE_H for b in T['EB']], 12, 16))
    parts.append(_vec('C_BB_EW', T['EW'], 9, 16))
    parts.append(_vec('C_BB_OCT', T['OCT'], 4, 128))
    parts.append(_vec('C_BB_PAT', T['PAT'], 3, 512))
    parts.append(_vec('C_BB_PAL', T['PAL'], 32, 512))
    parts.append('\n'.join(kpal_vhdl(True)))   # the output box scales luma 13/16 after the palette stage
    parts.append('end package bobbin_pkg;')
    with open(path, 'w') as f:
        f.write('\n'.join(parts) + '\n')


if __name__ == '__main__':
    write_pkg(os.path.join(HERE, 'bobbin_pkg.vhd'))
