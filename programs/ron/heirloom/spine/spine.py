#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
SPINE v0.2.0 - build hook.  Writes spine_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).

Fitted to the still WIN_20230906_00_33_30 at 11.0 s (see .heirloom_work/rb_spine/notes.md):

  key   K = tri(x - xc(y)) - hw + Ah hk(x) + Av cos(2 pi (y - 378) / 700)   (virtual px; texture where K > 0)
          tri = |.| folded with a 4096 px period, xc(y) = 325 + 1.25 (y - 540), hw = 645, Ah = 200, Av = 160,
          hk = 1/4 cos(ph) + 3/4 (1 - 2 |sin(ph / 2)| + 0.273), ph = 2 pi (x - 26) / 230  (round bays, pointed teeth)
  rings r = 0.96 (cos(ph) + 9 cos(2 pi (y - 155) / 1250)) rings: a two-ring cyclic colouriser (TEX)
  zone  purple where cos(2 pi (y - 155) / 1250) > 0.35 (the O rows), green below
  bg    a vertical palette over a V wave of 1100 lines (BG), dark plum at y = 760
  rim   magenta one-shot over the 22 px BEFORE the texture (scanning right); shadow: a slewed dark violet after it

Package contents:
  C_SP_EXP2  256 x 16   round(32768 * 2^(i/256))
  C_SP_COS   1024 x 16  round(32767 cos(2 pi i / 1024)), signed (line engine)
  C_SP_CH    256 x 8    round(127 cos(2 pi i / 256)), signed (texture H wave)
  C_SP_HK    256 x 8    round(100 hk(2 pi i / 256)), signed (key H wave: rounded bays, pointed teeth)
  C_SP_TEX   512 x 32   {Y, U, V, 00}: index = zone(3) & ringB & phase(5)
  C_SP_BG    256 x 32   {Y, U, V, 00}: the background over its V phase
  C_SP_SHA   64 x 5     shadow alpha (0..16) by distance after the texture, in virtual px
  C_KPAL     512 x 16   the K5 Palette's eight shared steps (v0.2.0; the kpal_snippet below, post13)
Colours are in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 for the shell's
13/16 output scale, capped at 940.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# background: every 8th entry of the 256-phase profile (phase 0 = y 210, dark plum at phase 0.5 = y 760)
BG_CP = [(255, 0, 246), (255, 0, 247), (255, 0, 246), (255, 0, 246), (255, 0, 246), (255, 0, 245),
         (251, 0, 247), (231, 0, 247), (205, 0, 249), (176, 0, 251), (150, 0, 241), (129, 0, 194),
         (115, 6, 154), (104, 16, 123), (95, 22, 100), (93, 25, 92), (92, 27, 89), (94, 25, 93),
         (96, 21, 103), (105, 17, 120), (110, 10, 140), (121, 3, 168), (134, 0, 199), (149, 0, 239),
         (164, 0, 251), (187, 0, 250), (209, 0, 249), (229, 0, 246), (234, 0, 246), (240, 0, 246),
         (246, 0, 246), (251, 0, 246)]
# texture ring colours (bright body, dark line) for ring A / ring B, purple (O rows) and green families
P_HI = [(150, 0, 238), (104, 4, 200)]
P_LO = [(76, 8, 132), (44, 14, 64)]
G_HI = [(8, 104, 0), (52, 64, 8)]
G_LO = [(24, 26, 14), (28, 24, 20)]
RIM = (255, 0, 248)
SHADOW = (84, 8, 172)


def hw10(rgb):
    r, g, b = [v / 255.0 for v in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    yy = 64 + y * 876
    yy = 64 + (yy - 64) * 16.0 / 13.0
    yy = min(940, int(round(yy)))
    uu = max(0, min(1023, int(round(512 + cr * 896))))
    vv = max(0, min(1023, int(round(512 + cb * 896))))
    return yy, uu, vv


def word(c):
    return '"' + format((c[0] << 22) | (c[1] << 12) | (c[2] << 2), '032b') + '"'


def lerp(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(3))


def tex_entry(zone, ringb, ph):
    rr = (ph + 0.5) / 32.0
    sh = rr / 0.6 if rr < 0.6 else (1 - rr) / 0.4 * 0.6 + 0.4
    sh = max(0.0, min(1.0, sh))
    wp = zone / 7.0
    hi = lerp(G_HI[ringb], P_HI[ringb], wp)
    lo = lerp(G_LO[ringb], P_LO[ringb], wp)
    return lerp(lo, hi, sh)


def hk(i):
    # pointed teeth, rounded bays: 1/4 cosine + 3/4 inverted full-wave-rectified sine (zero mean)
    ph = 2 * math.pi * i / 256.0
    return 0.25 * math.cos(ph) + 0.75 * (1 - 2 * abs(math.sin(ph / 2)) + 0.273)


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
    exp2 = [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]
    cos = [int(round(32767 * math.cos(2 * math.pi * i / 1024))) for i in range(1024)]
    ch = [int(round(127 * math.cos(2 * math.pi * i / 256))) for i in range(256)]
    hkt = [int(round(100 * hk(i))) for i in range(256)]
    tex = [hw10(tex_entry(a >> 6, (a >> 5) & 1, a & 31)) for a in range(512)]
    bg = []
    for i in range(256):
        j, t = divmod(i, 8)
        bg.append(hw10(lerp(BG_CP[j], BG_CP[(j + 1) % 32], t / 8.0)))
    sha = []
    for n in range(64):
        v = max(0.0, 1 - n / 56.0) ** 0.7
        sha.append(int(round(16 * v)))
    rim = hw10(RIM)
    shd = hw10(SHADOW)
    L = []
    L.append('-- Generated by spine.py (do not edit).  Hardware colour convention: U = Cr, V = Cb; luma x16/13.')
    L.append('library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n')
    L.append('package spine_pkg is')
    L.append('    type t_sp_u16 is array (natural range <>) of unsigned(15 downto 0);')
    L.append('    type t_sp_s16 is array (natural range <>) of signed(15 downto 0);')
    L.append('    type t_sp_s8 is array (natural range <>) of signed(7 downto 0);')
    L.append('    type t_sp_w32 is array (natural range <>) of std_logic_vector(31 downto 0);')
    L.append('    type t_sp_u5 is array (natural range <>) of unsigned(4 downto 0);')
    L.append('    constant C_SP_RIM_Y : integer := %d;' % rim[0])
    L.append('    constant C_SP_RIM_U : integer := %d;' % rim[1])
    L.append('    constant C_SP_RIM_V : integer := %d;' % rim[2])
    L.append('    constant C_SP_SHD_Y : integer := %d;' % shd[0])
    L.append('    constant C_SP_SHD_U : integer := %d;' % shd[1])
    L.append('    constant C_SP_SHD_V : integer := %d;' % shd[2])

    def arr(name, typ, n, vals, fmt):
        L.append('    constant %s : %s(0 to %d) := (' % (name, typ, n - 1))
        items = [fmt(v) for v in vals]
        for k in range(0, n, 8):
            L.append('        ' + ', '.join(items[k:k + 8]) + (',' if k + 8 < n else ''))
        L.append('    );')
    arr('C_SP_EXP2', 't_sp_u16', 256, exp2, lambda v: 'to_unsigned(%d, 16)' % v)
    arr('C_SP_COS', 't_sp_s16', 1024, cos, lambda v: 'to_signed(%d, 16)' % v)
    arr('C_SP_CH', 't_sp_s8', 256, ch, lambda v: 'to_signed(%d, 8)' % v)
    arr('C_SP_HK', 't_sp_s8', 256, hkt, lambda v: 'to_signed(%d, 8)' % v)
    arr('C_SP_TEX', 't_sp_w32', 512, tex, word)
    arr('C_SP_BG', 't_sp_w32', 256, bg, word)
    arr('C_SP_SHA', 't_sp_u5', 64, sha, lambda v: 'to_unsigned(%d, 5)' % v)
    L.extend(kpal_vhdl(True))   # v0.2.0 K5 Palette; the shell scales luma 13/16 after the palette stage
    L.append('end package spine_pkg;')
    with open(os.path.join(HERE, 'spine_pkg.vhd'), 'w') as f:
        f.write('\n'.join(L) + '\n')


if __name__ == '__main__':
    main()
