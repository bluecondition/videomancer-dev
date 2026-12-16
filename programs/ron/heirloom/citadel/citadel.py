#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CITADEL v0.3.0 - build hook.  Writes citadel_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  imodel.py (.heirloom_work/rb_citadel) imports the same numbers and tables.

Rebuilt from the photo WIN_20220409_02_13_40 (1600 x 1200 = the centre 1440 x 1080 of the 1920 x 1080 canvas;
see .heirloom_work/rb_citadel/notes.md): a hot-pink / orange brick pyramid of nested diamond rings, a striped
wall at the left, scan bars at the upper right and zigzag-striped clouds with black holes.

  pyramid  d = |x - 960| + K(y), K = 516/504 (576 - y) above the widest row, 516/384 (y - 576) below
           (Terrace: max(|x - 960|, K)); core d < S, skirt (lower half) d < 2.2 S, grey glow outside the
           upper flanks
  rings    the same field in ring units (pitch 63 px at K1 50 %), sampled per brick at its top-left
  bricks   27 x 9 photo px (24.3 x 8.1 canvas), odd rows staggered half a brick; value = BASE(ring) + hash
           level + 2 x outline (ring fraction < 0.3) + palette LFO (the camera never shades: v0.2.0 bends the
           pyramid field, rings, wall / bar / smear edges and stripe phases, swells the blobs and slides the
           brick courses)
  stripes  24.3 px period in the wall, the clouds (with a triangle zigzag per line) and the bottom comb
  clouds   F = sum of three soft blobs max(0, W + camera - u^2 - v^2); cloud F > 0.04 (fringe below
           0.10), halo and black hole near F = 1
  bars     a 512-line table of bars 4..19 lines thick, rolling, at the upper right

Package contents:
  integer constants C_CI_*      (see CONST below)
  C_CI_EXP2  256 x 16  round(32768 * 2^(i/256))
  C_CI_SQ    512 x 16  (u * u) >> 8   (u in Q8, 0 .. 2)
  C_CI_PAL   512 x 32  palette, index = cold * 256 + i:  0..127 bricks (16 levels x 8 eighths), 128..215 eleven
                       inks x 8 tone steps (v0.2.0 uses step 4 only), 216..254 the glow ramp, 255 neutral:
                       Y | U << 10 | V << 20 (hardware u = Cr);
                       luma pre-scaled toward black (x 13/16)
  C_CI_BAR   512 x 16  scan-bar table per virtual line: present | bright << 1 | jitter << 2 (3 bits) |
                       line-in-bar << 5 (5 bits)
  C_CI_HJ    256 x 16  row offset J (bits 7..0) and the brick hash level 0 / 1 / 2 (bits 9..8)
  C_CI_BASE  16 x 4    ring index -> base level
  C_CI_SLOT  256 x 32  the serial multiplier's slot table (operand sources, constants, sign mode)
  C_KPAL     512 x 16  K5 Palette steps 2..9 (v0.3.0, uniform Heirloom controls): the shared kpal snippet below,
                       emitted with post13 = False (C_CI_PAL's luma is already scaled 13/16)
"""
import os
import random
import colorsys

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ the photo's palette (RGB)
RAMP = [(255, 112, 40), (252, 82, 52), (248, 58, 72), (245, 47, 90), (238, 38, 108), (228, 25, 120),
        (218, 13, 127), (192, 10, 134), (165, 9, 142), (150, 7, 152), (128, 36, 138), (111, 69, 118),
        (88, 56, 98), (65, 46, 71), (46, 34, 52), (32, 24, 30)]
BASE = [1, 1, 1, 2, 2, 3, 4, 6, 8, 7, 5, 3, 2, 1, 1, 1]
BLACK = (32, 24, 30)
GLOW = (150, 140, 150)
# inks: (photo colour, dark partner, light partner); tone step 4 = the photo colour
INKS = [
    ((242, 60, 165), (140, 18, 104), (255, 150, 212)),    # 0 wall light stripe
    ((108, 8, 84), (44, 8, 42), (186, 56, 150)),          # 1 wall dark stripe
    ((232, 72, 200), (136, 28, 140), (250, 160, 240)),    # 2 cloud light stripe
    ((128, 14, 132), (52, 10, 62), (200, 80, 200)),       # 3 cloud dark stripe
    ((252, 84, 60), (170, 30, 52), (255, 170, 112)),      # 4 comb light stripe
    ((214, 20, 128), (110, 10, 80), (250, 112, 182)),     # 5 comb dark stripe
    ((246, 52, 150), (140, 20, 100), (255, 150, 210)),    # 6 bright bar
    ((176, 30, 112), (80, 10, 60), (232, 100, 172)),      # 7 dim bar
    ((196, 12, 140), (90, 5, 70), (236, 90, 200)),        # 8 halo
    ((96, 70, 236), (50, 30, 120), (170, 150, 255)),      # 9 fringe
    (BLACK, (22, 16, 24), (112, 62, 112)),                # 10 black ground / hole
]
GLOW_N = 39            # 216..254; 255 is the neutral blanking entry
GLOW_FULL = 36          # the ramp reaches the full grey here
GLOW_GAMMA = 1.6

# ------------------------------------------------------------------ geometry (virtual 1920 x 1080 canvas)
XC, YC = 960, 576
BLOBS = [  # cx, cy, rx, ry, weight
    (600, 30, 500, 235, 1.3),       # top: the C-cloud at the top left, the top band, the hole cores
    (1312, 931, 175, 95, 2.0),      # lower right hole
    (1990, 1000, 520, 560, 0.8),    # right edge cloud
]


def _blob_consts():
    out = {}
    for n, (cx, cy, rx, ry, w) in enumerate(BLOBS, 1):
        out['CX%d' % n] = cx
        out['CY%d' % n] = cy
        out['GU%d' % n] = round(w ** 0.5 / rx * 65536)      # Q16 per virtual px
        out['GV%d' % n] = round(w ** 0.5 / ry * 65536)      # Q16 per virtual line
        out['W%d' % n] = round(w * 256)                      # Q8
    return out


CONST = dict(
    S0=516,             # pyramid half-width at P12 50 % (px)
    S2M=563,            # skirt = S x 563 / 256 (2.2 S)
    KU=4193, KD=5504,   # K slopes Q12 (516/504, 516/384)
    KUG=1065, KDG=1398,  # the same in Q16 rings per line at pitch 63 (x 2^(-e1/256))
    GX=520,             # Q16 rings per h unit (x xs, x 2^(-e1/256))
    BXS=1348,           # Q16 bricks (and stripe periods) per h unit: 65536 / 48.6
    GW0=190,            # glow width (px)
    HOLE=256,           # hole level (Q8)
    T_CL=10, T_FR=26, T_HA=31,   # cloud > 10, fringe <= 26, halo > hole - 31
    OUTL=77,            # ring outline: fraction < 77 / 256
    BXL=600,            # bar start (h) at the top of the region
    BYT=150, BYB=423,   # bar region: boundary starts sloping at y 150, bars start above 423
    BSL=1644,           # boundary slope Q8 (h per line: 6.42)
    ZA=8513,            # zigzag depth: As = ((k4 (k4 + 948)) >> 4) x 8513 >> 14   (Q16 stripe periods)
    ZS=2048,            # zig phase per virtual line (Q16) at K4 50 %
    WB=375,             # wall base (px)
    WY=600,             # the wall widens below this line
    WR=1374,            # right wall: 3840 - max(0, eL - 1374) (h)
    CMB=80,             # comb height at K3 50 % (lines)
    **_blob_consts(),
)


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


def sq_rom():
    return [(u * u) >> 8 for u in range(512)]


def _hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return round(64 + y * 876), round(512 + cr * 896), round(512 + cb * 896)


def _cold(rgb):
    """hot hues (purple .. magenta .. pink .. red .. orange) onto cold ones (violet .. blue .. cyan)"""
    r, g, b = [c / 255.0 for c in rgb]
    h, s, v = colorsys.rgb_to_hsv(r, g, b)
    hr = ((h * 360.0 - 290.0) % 360.0)          # purple 0, magenta 30, pink 45, red 60, orange 95
    if hr > 200:
        hr -= 360.0
    hn = (270.0 - hr * 85.0 / 95.0) % 360.0
    r2, g2, b2 = colorsys.hsv_to_rgb(hn / 360.0, s, v)
    return (r2 * 255, g2 * 255, b2 * 255)


def _mix(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(3))


def pal_rgb():
    """the 256 hot colours (RGB floats), by index"""
    out = []
    for f in range(128):
        n, fr = f >> 3, f & 7
        a, b = RAMP[n], RAMP[min(n + 1, 15)]
        out.append(_mix(a, b, fr / 8.0))
    for ink, dk, lt in INKS:
        for t in range(8):
            if t < 4:
                out.append(_mix(ink, dk, (4 - t) / 4.0))
            else:
                out.append(_mix(ink, lt, (t - 4) / 3.0))
    for k in range(GLOW_N):
        a = min(1.0, k / float(GLOW_FULL)) ** GLOW_GAMMA
        out.append(_mix(BLACK, GLOW, a))
    out.append(None)                     # 255: neutral (the blanking index)
    assert len(out) == 256
    return out


def pal_rom():
    out = []
    for cold in (0, 1):
        for rgb in pal_rgb():
            if rgb is None:
                out.append(64 | (512 << 10) | (512 << 20)); continue
            c = _cold(rgb) if cold else rgb
            y, u, v = _hw10(c)
            d = max(0, y - 64)
            y = y - (d >> 3) - (d >> 4)          # luma toward black (x 13/16), the HD-bars conditioning
            out.append(y | (u << 10) | (v << 20))
    return out


def bars_list(n=512, seed=3):
    """(start, thickness, bright, jitter) per bar; gaps 4..40, bars 4..19 lines, a gap >= 4 at the wrap"""
    rng = random.Random(seed)
    bars = []
    y = 0
    while True:
        y += rng.randint(4, 39)
        th = rng.randint(4, 19)
        bright = 1 if (th >= 8 or rng.random() < 0.4) else 0
        if y + th > n - 4:
            break
        bars.append((y, th, bright, rng.randint(0, 7)))
        y += th
    return bars


def bar_rom():
    t = [0] * 512
    for (s, th, br, j) in bars_list():
        for k in range(th):
            t[s + k] = 1 | (br << 1) | (j << 2) | (k << 5)
    return t


def hj_rom(seed=11):
    rng = random.Random(seed)
    out = []
    for i in range(256):
        J = rng.randint(0, 255)
        r = rng.randint(0, 255)
        lv = 0 if r < 120 else (1 if r < 210 else 2)
        out.append(J | (lv << 8))
    return out


# ------------------------------------------------------------------ the multiplier's slot table
# Address = slot (6 bits) & f (2 bits); f = the format (xs 2 / 3 / 4 = 0 / 1 / 2), or the operand's sign (the
# exponent slots 30, 35, 39, 40) or the lower half (line slot 51).  Word: constant (15..0) | A source (19..16) |
# B source (23..20) | sign mode (26..24).
#   A: 0 const, 1 ph, 2 r (chain), 3 |q|, 4 2^(e/256), 5 K6, 6 field sum, 7 |y - 576|, 8 y, 9 As, 10 wall y term,
#      11 bar y term, 12 blob |s|, 13 v10
#   B: 0 const, 1 field count, 2 32767 - ph, 3 K5 x 8, 4 RS(t), 5 K4, 6 x0 - CX - dx, 7 K6, 8 RC(t), 9 KDG / KUG,
#      10 ZS, 11 tri, 12 K3, 13 v10
#   sign: 0 +, 1 -, 2 - if q >= 0, 3 - if q < 0, 4 - if ph >= 32768
INC = [27, 37, 74, 44, 57, 64, 78, 98, 105, 54]

def slot_rom():
    t = [0] * 256

    def put(slot, a, b, n, const=0, by_f=None):
        for f in range(4):
            c = by_f[f] if by_f is not None else const
            t[slot * 4 + f] = (c & 0xFFFF) | (a << 16) | (b << 20) | (n << 24)
    for n in range(10):
        put(3 * n, 0, 1, 0, INC[n])
        put(3 * n + 1, 1, 2, 0)
        put(3 * n + 2, 2, 3, 4)
    put(30, 3, 0, 2, by_f=[256, 169, 256, 169])          # -e1 = -q1 (q1 >= 0) | 169 |q1| / 256
    put(31, 4, 0, 0, by_f=[CONST['GX'] * 2, CONST['GX'] * 3, CONST['GX'] * 4, CONST['GX'] * 2])
    put(32, 2, 0, 1, by_f=[960, 640, 360, 960])           # XG0 = -NC GXS
    put(33, 4, 0, 0, CONST['KUG'])
    put(34, 4, 0, 0, CONST['KDG'])
    put(35, 3, 0, 2, by_f=[256, 128, 256, 128])          # -e2
    put(36, 4, 0, 0, by_f=[CONST['BXS'] * 2, CONST['BXS'] * 3, CONST['BXS'] * 4, CONST['BXS'] * 2])
    put(37, 2, 0, 0, by_f=[0, 0, 120, 0])                 # BX0 = 120 BXS (SD)
    put(38, 4, 4, 0)                                      # RS = RS(t) 2^(-e2/256)
    put(39, 3, 0, 2, 64)                                  # e4 = -q4 / 4
    put(40, 3, 0, 3, by_f=[169, 256, 169, 256])          # es = 169 q / 256 | q
    put(41, 4, 0, 0, CONST['S0'])
    put(42, 2, 0, 0, CONST['S2M'])
    put(43, 2, 5, 0)                                      # t = (k4 + 948) k4
    put(44, 2, 0, 0, CONST['ZA'])                         # As = (t >> 4) ZA >> 14
    put(45, 0, 12, 0, CONST['CMB'])                       # cmb = 80 k3 >> 9
    for n in (1, 2, 3):
        put(45 + n, 0, 6, 0, CONST['GU%d' % n])           # U0n = GUn (x0 - CXn - dx)
    put(49, 2, 7, 0)                                      # kq = (K6 + 3072) K6 >> 15 (r = K6 + 3072)
    put(50, 6, 8, 0)                                      # mean
    # line slots (51 + s - 1 for s = 1..12)
    put(51, 7, 0, 0, by_f=[CONST['KU'], CONST['KD'], CONST['KU'], CONST['KD']])
    put(52, 7, 9, 0)
    put(53, 8, 10, 0)
    put(54, 9, 11, 0)
    put(55, 10, 12, 0)
    put(56, 11, 0, 0, CONST['BSL'])
    for n, sl in ((1, 57), (2, 59), (3, 61)):
        put(sl, 12, 0, 0, CONST['GV%d' % n])
        put(sl + 1, 13, 13, 0)
    return t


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
    for v in vals:
        body.append('x"%0*X"' % ((width + 3) // 4, v & ((1 << width) - 1)) if width % 4 == 0 else
                    '"%s"' % format(v & ((1 << width) - 1), '0%db' % width))
    for i in range(0, len(body), 8):
        lines.append('        ' + ', '.join(body[i:i + 8]) + (',' if i + 8 < len(body) else ''))
    lines.append('    );')
    return '\n'.join(lines)


def main():
    parts = ['-- generated by citadel.py: do not edit',
             'library ieee;', 'use ieee.std_logic_1164.all;', '',
             'package citadel_pkg is']
    for k, v in CONST.items():
        parts.append('    constant C_CI_%s : integer := %d;' % (k, v))
    parts.append(vhd_table('C_CI_EXP2', 256, 16, exp2_rom()))
    parts.append(vhd_table('C_CI_SQ', 512, 16, sq_rom()))
    parts.append(vhd_table('C_CI_PAL', 512, 32, pal_rom()))
    parts.append(vhd_table('C_CI_BAR', 512, 16, bar_rom()))
    parts.append(vhd_table('C_CI_HJ', 256, 16, hj_rom()))
    parts.append(vhd_table('C_CI_BASE', 16, 4, BASE))
    parts.append(vhd_table('C_CI_SLOT', 256, 32, slot_rom()))
    parts.extend(kpal_vhdl(False))   # v0.3.0 K5 Palette; no 13/16 luma stage after it (C_CI_PAL is pre-scaled)
    parts.append('end package citadel_pkg;')
    with open(os.path.join(HERE, "citadel_pkg.vhd"), "w") as f:
        f.write("\n".join(parts) + "\n")


if __name__ == "__main__":
    main()
