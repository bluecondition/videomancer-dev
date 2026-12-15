#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CHICANE v0.2.0 - build hook.  Writes chicane_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  imodel.py (.heirloom_work/rb_chicane) imports the same numbers and tables.

Fitted to the photo WIN_20221124_23_23_55 (1920 x 1080 = the whole canvas; see .heirloom_work/rb_chicane/notes.md).
The picture is a SUM OF SEPARATELY QUANTIZED TERMS read mod 8 through a cyclic staircase of colours
(white, cyan, magenta, yellow, black, dark grey, mid grey, light grey):

  L = qd + u1 + u2 + qc + ql (+ camera)                                           (mod 8; mod 16 for Bounce)
  qd   diagonal:  floor(min(gn |s| , 7.2) + 4.197),  s = 3.39 X + 11.28 Y - 1.68 Y^2 + 0.54 X Y - 6.573
                  (X, Y in 1000 px), gn = 35/32 on the negative side; the clip at 7.2 is the yellow disc
  u_k  ribbon k:  floor(max(0, h - |min(v_k, a_k)|))  (a tent, h = 6 at the photo)
                  v_k = (y - track_k(x)) / 15.7   track = c_k + A_k (net x + zigzag), bends every 480 px
                  a_k = (X_k - kappa_k (y - 781)^2 - x) / 30.75    the curved fall at the ribbon's end
  qc   crescents: min(floor((605 - x) / 176 + ((y - 781) / 247.5)^2 + 1.166) - 1, floor(max(q_2, 0) / 2)), x < 605
  ql   lens:      +1 inside |x - 1441| / 69 + ((y - 777) / 170)^2 < 1

Package contents:
  integer constants C_CH_*      (see CONST below; the VHDL and imodel.py use the same values)
  C_CH_EXP2  256 x 16  round(32768 * 2^(i/256))
  C_CH_PAL   512 x 32  palette, index = mono * 256 + bounce * 128 + f, f = 8 * level + eighths (lerp to the next
                       level): Y | U << 10 | V << 20 (hardware convention u = Cr)
  C_CH_L1S / L1D / L2S / L2D   8 x 24  ribbon track line terms (Q16 levels), index = s7 * 4 + format
                       (format 0: 1080 lines, 1: 720p, 2: SD = the centre 1440 px)
  C_KPAL     512 x 16  K5 Palette steps 2..9 (v0.2.0, uniform Heirloom controls): the shared palettes, from the
                       snippet between the "K5 Palette" markers below (master: .heirloom_work/uniformity/palette)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ the photo's fitted parameters (float)
FIT = dict(
    da=3.3944, db=11.2845, dc=-1.6838, dd=0.5398, ds0=6.57315, dphi=0.19735, dK=4, dmax=7.2,
    xb=522.5, tc=0.13, td=0.5025,
    c1=148.75, A1=0.9625, X1=1883.0, k1=0.000795,
    c2=411.25, A2=1.11875, X2=747.5, k2=0.0006875,
    cy=781.25, rv=15.7, ra=30.75, h=6.0,
    xc=605.0, cra=176.25, crb=247.5, crphi=1.16625, crK=-1, crg=0.5,
    lx=1441.0, ly=777.0, lw=69.0, lh=170.0,
    xr=330.0,
)
PAL_PHOTO = [(251, 254, 248), (21, 254, 254), (253, 27, 253), (254, 253, 13),
             (46, 41, 21), (78, 76, 57), (151, 152, 141), (216, 222, 211)]
PAL_MONO = [(round(250 - 220 * i / 7),) * 3 for i in range(8)]

_f = FIT
_m = (_f['td'] + _f['tc']) / 2          # zigzag slope (lines per px)
_net = (_f['td'] - _f['tc']) / 2        # mean descent of the track (lines per px)


def _cprime(k):
    return _f['c%d' % k] + _f['A%d' % k] * (_net * (960 - _f['xb']) + 240 * _m)


CONST = dict(
    TA0=round(_f['da'] * 524.288),                      # (da + tilt) in units of 2^20 / 2000 per h: alpha = g ta >> 12
    IN0=round(_f['ds0'] * 256),                         # -ds0 in Q8 levels (subtracted)
    GB=round(_f['db'] * 2 ** 20 / 1000),                # g db / 1000, Q20 per line (x g Q12 >> 12)
    GC=round(-_f['dc'] * 32 * 2 ** 24 / 1e6),           # -g dc / 1e6, Q24 per (y^2 >> 5)
    BE=round(_f['dd'] / 2 * 2 ** 32 / 1e6),             # g dd / 1e6 / 2, Q32 per h per line
    TOP=round((_f['dmax'] + _f['dphi'] + _f['dK']) * 256),   # the clip (the yellow disc), Q8
    KDG=round(_f['dmax'] * 256),                        # Kd = TOP - g * KDG
    KA1=round(_f['A1'] * _m / (2 * _f['rv']) * 65536),  # zigzag gain per h, Q16, x k3e^2 >> 18
    KA2=round(_f['A2'] * _m / (2 * _f['rv']) * 65536),
    XB=round(2 * _f['xb']),                             # first bend, h
    KR=round(256 / _f['rv'] * 2 ** 11),                 # Yr = y KR >> 11 (Q8 levels)
    X10=round((_f['X1'] - _f['xr']) * 256 / _f['ra']),  # falls: vertex - ring centre, Q8 levels
    X20=round((_f['X2'] - _f['xr']) * 256 / _f['ra']),
    KQ1=round(_f['k1'] * 2 ** 27 / _f['ra']),           # kappa / ra, x (w^2 >> 5) >> 14 (x 1/R^2 Q12)
    KQ2=round(_f['k2'] * 2 ** 27 / _f['ra']),
    IRA=round(65536 / _f['ra']),                        # x / ra per px, Q16 (x 1/R Q12)
    IRC=round(65536 / _f['cra']),
    IRL=round(65536 / _f['lw']),
    CX=round((_f['xc'] - _f['xr']) * 256 / _f['cra'] + _f['crphi'] * 256),
    CG=int((_f['xc'] - _f['xr']) * 256 / _f['cra']) + 1,  # crescent gate: Xc8 < CG
    KC=round(2 ** 27 / _f['crb'] ** 2),
    KLE=round(2 ** 25 / _f['lh'] ** 2),                 # lens ellipse: (al KL) >> 12 = Q8 of ((y - ly) / lh)^2
    KLD=round(2 ** 17 / _f['lh']),                      # lens diamond
    XR=round(_f['xr']), CY=round(_f['cy']), LX=round(_f['lx']), LY=round(_f['ly']),
)


def lterms():
    """ribbon track line terms: start at x0 and step per pixel (Q16 levels), index s7 * 4 + format"""
    out = {'L1S': [], 'L1D': [], 'L2S': [], 'L2D': []}
    for s7 in (0, 1):
        for fmt in range(4):
            xs, x0 = [(2, 0), (3, 0), (4, 240), (2, 0)][fmt]
            net = 0.0 if s7 else _net
            for k in (1, 2):
                A = _f['A%d' % k]
                out['L%dS' % k].append(round((_cprime(k) + A * net * (x0 - 960)) / _f['rv'] * 65536))
                out['L%dD' % k].append(round(A * net * (xs / 2) / _f['rv'] * 65536))
    return out


def exp2_rom():
    return [round(32768 * 2 ** (i / 256)) for i in range(256)]


def _hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return round(64 + y * 876), round(512 + cr * 896), round(512 + cb * 896)


def pal_rom():
    out = []
    for mono in (0, 1):
        P = PAL_MONO if mono else PAL_PHOTO
        for bounce in (0, 1):
            def idx(n):
                if not bounce:
                    return n & 7
                n &= 15
                return n if n < 8 else 15 - n
            for f in range(128):
                n, fr = f >> 3, f & 7
                a, b = P[idx(n)], P[idx(n + 1)]
                rgb = [a[i] + (b[i] - a[i]) * fr / 8.0 for i in range(3)]
                y, u, v = _hw10(rgb)
                out.append(y | (u << 10) | (v << 20))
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
    lines = ['    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);' % (name.lower(), depth - 1, width - 1),
             '    constant %s : t_%s := (' % (name, name.lower())]
    body = []
    for i, v in enumerate(vals):
        body.append('x"%0*X"' % ((width + 3) // 4, v & ((1 << width) - 1)) if width % 4 == 0 else
                    '"%s"' % format(v & ((1 << width) - 1), '0%db' % width))
    for i in range(0, len(body), 8):
        lines.append('        ' + ', '.join(body[i:i + 8]) + (',' if i + 8 < len(body) else ''))
    lines.append('    );')
    return '\n'.join(lines)


def main():
    parts = ['-- generated by chicane.py: do not edit',
             'library ieee;', 'use ieee.std_logic_1164.all;', '',
             'package chicane_pkg is']
    for k, v in CONST.items():
        parts.append('    constant C_CH_%s : integer := %d;' % (k, v))
    parts.append(vhd_table('C_CH_EXP2', 256, 16, exp2_rom()))
    parts.append(vhd_table('C_CH_PAL', 512, 32, pal_rom()))
    lt = lterms()
    for k, v in lt.items():
        parts.append(vhd_table('C_CH_' + k, 8, 24, v))
    parts.extend(kpal_vhdl(True))   # the output stage scales luma 13/16 after the palette stage
    parts.append('end package chicane_pkg;')
    with open(os.path.join(HERE, "chicane_pkg.vhd"), "w") as f:
        f.write("\n".join(parts) + "\n")


if __name__ == "__main__":
    main()
