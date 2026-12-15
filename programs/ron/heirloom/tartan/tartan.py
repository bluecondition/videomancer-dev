#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
TARTAN v0.7.0 - build hook.  Emits tartan_pkg.vhd (pure Python, no dependencies).
v0.7.0 (2026-12-15, uniform Heirloom controls): C_TT_PAL grew to 16 K5 steps x 8 codes (step 0 Photo, step 1
Night, steps 2..9 8-colour versions of the shared palettes from the K5 snippet below, see kpal8; 10..15 repeat
Photo, never selected), 32-bit words (30 used) in block RAM.

Fitted to the source photo WIN_20230410_01_13_24 in .heirloom_work/rb_tartan (notes.md,
mkbar.py, rowfit.py); the fitted tables are carried here as data.

  C_TT_BAR  4096 x 8: the A-frame colourizer.  Address = side (0 = left family, 1 = right)
            & 11-bit index (u + 1024, u = |x - 984.5| - 0.9 y in virtual px, folded at the
            table ends).  Bits 2..0 = colour code in the bright bands, 5..3 = in the dark
            bands, 6 = the top-left corner flag (left family, u > 438).
            Codes: 0 black, 1 cyan, 2 green, 3 orange, 4 magenta.
  C_TT_SIN  256 x 16: quarter-wave sine (sin(2 pi (i + 0.5) / 1024) * 32767) for the row
            oscillator's FM.
  C_TT_PAL  128 x 32: K5 step (4 bits) & code (3 bits) -> "00" & Y & U & V (10 bits each).  Codes: black,
            cyan, green, orange, magenta, the yellow fringe on cyan, the fringe on green, the sync-glitch
            dot.  Steps 0 / 1 (Photo / Night) Y pre-boosted 16/13 for the output's 13/16 luma scale;
            steps 2..9 luma as the snippet stores it with post13 (the 13/16 comes after).  U = Cr, V = Cb.
"""
import math, os
HERE = os.path.dirname(os.path.abspath(__file__))

# measured barcodes: (start index, code) runs; index = u + 1024
RLE = {
    (0, 0): [(0, 1), (73, 2), (109, 1), (255, 2), (263, 1), (298, 2), (339, 3), (451, 4), (459, 3), (483, 4),
             (538, 3), (740, 2), (765, 3), (823, 2), (859, 3), (899, 2), (948, 3), (975, 2), (1161, 1), (1187, 2),
             (1230, 1), (1374, 2), (1386, 1), (1419, 2), (1465, 3), (1550, 4), (1747, 3), (1773, 4), (1815, 3)],
    (0, 1): [(0, 0), (53, 2), (75, 0), (130, 2), (163, 0), (454, 1), (472, 0), (534, 1), (563, 0), (609, 1),
             (650, 0), (682, 1), (791, 0), (1251, 2), (1284, 0), (1656, 1), (1674, 0), (1724, 1), (1761, 0),
             (1792, 1), (1874, 0)],
    (1, 0): [(0, 1), (299, 2), (333, 1), (534, 2), (613, 3), (736, 2), (763, 3), (811, 2), (851, 3), (887, 2),
             (944, 3), (967, 2), (1170, 1), (1213, 2), (1240, 1), (1425, 2), (1460, 1), (1660, 2), (1746, 3),
             (1789, 4), (1824, 3)],
    (1, 1): [(0, 0), (132, 2), (280, 0), (457, 1), (480, 0), (530, 1), (566, 0), (604, 1), (657, 0), (683, 1),
             (885, 2), (909, 1), (1081, 0), (1258, 2), (1299, 0), (1328, 2), (1346, 0), (1582, 1), (1603, 0),
             (1657, 1), (1690, 0), (1732, 1), (1782, 0), (1811, 1)],
}
CORNER_IDX = 1024 + 438

# photo colours (RGB), then the alternate "Night" palette
PAL_RGB = [
    [(16, 21, 10), (2, 217, 218), (4, 245, 137), (251, 96, 7), (253, 18, 174), (205, 222, 93), (90, 240, 30),
     (185, 200, 84)],
    [(10, 12, 48), (40, 110, 255), (150, 70, 255), (255, 214, 40), (255, 90, 150), (110, 215, 225),
     (240, 150, 240), (120, 200, 210)],
]


def expand(runs):
    out = [0] * 2048
    for k, (i, c) in enumerate(runs):
        j = runs[k + 1][0] if k + 1 < len(runs) else 2048
        for n in range(i, j):
            out[n] = c
    return out


def bar_table():
    t = []
    for side in (0, 1):
        w = expand(RLE[(side, 0)]); d = expand(RLE[(side, 1)])
        for i in range(2048):
            v = w[i] | (d[i] << 3)
            if side == 0 and i > CORNER_IDX:
                v |= 64
            t.append(v)
    return t


def sin_table():
    return [int(round(32767 * math.sin(2 * math.pi * (i + 0.5) / 1024))) for i in range(256)]


def rgb_to_hw10(r, g, b):
    y = (0.299 * r + 0.587 * g + 0.114 * b) / 255.0
    cb = (b / 255.0 - y) / 1.772
    cr = (r / 255.0 - y) / 1.402
    y10 = 64 + y * 876
    y10 = 64 + (y10 - 64) * 16.0 / 13.0          # pre-boost for the output's 13/16
    return (min(1015, int(round(y10))), max(16, min(1008, int(round(512 + cr * 896)))),
            max(16, min(1008, int(round(512 + cb * 896)))))


def pal_table():
    out = []
    for p in PAL_RGB:
        for rgb in p:
            out.append(rgb_to_hw10(*rgb))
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


def kpal8(i):
    """8-colour version of shared palette i (KPAL[i], K5 step i + 2) for the tartan codes, by role: black ->
    the ground; cyan -> the cooler middle colour B, green -> B half-way to the accent; magenta -> the warmer
    middle colour A, orange -> A half-way to the accent (so the photo's warm / cool split and the C < G < O < M
    colourizer order keep their steps); the fringe on cyan -> the accent, the fringe on green -> 3/4 accent +
    1/4 B, the dots -> 3/4 accent + 1/4 ground.  Luma stored as is (post13: the output's 13/16 comes after)."""
    g, a, b, acc = [kpal_hw10(x) for x in KPAL[i][1:]]
    if a[1] < b[1]:
        a, b = b, a

    def mix(p, q, f=0.5):
        return tuple(p[j] + (q[j] - p[j]) * f for j in range(3))
    cols = [g, b, mix(b, acc), mix(a, acc), a, acc, mix(acc, b, 0.25), mix(acc, g, 0.25)]
    return [(max(0, min(1023, int(round(c[0])))), max(16, min(1008, int(round(c[1])))),
             max(16, min(1008, int(round(c[2]))))) for c in cols]


def pal_k5():
    """16 K5 steps x 8 codes: Photo, Night, the eight shared palettes, then Photo again (never selected)."""
    pal = pal_table()
    steps = [pal[0:8], pal[8:16]] + [kpal8(i) for i in range(len(KPAL))]
    steps += [pal[0:8]] * (16 - len(steps))
    return [c for st in steps for c in st]


def arr(name, typ, vals, w):
    rows = []
    for i in range(0, len(vals), 16):
        rows.append("        " + ", ".join('"' + format(v & ((1 << w) - 1), "0" + str(w) + "b") + '"' for v in vals[i:i + 16]))
    return "    constant " + name + " : " + typ + " := (\n" + ",\n".join(rows) + "\n    );"


def emit():
    pal = pal_k5()
    cs = [arr("C_TT_BAR", "t_tt_bar", bar_table(), 8),
          arr("C_TT_SIN", "t_tt_sin", sin_table(), 16),
          arr("C_TT_PAL", "t_tt_pal", [(y << 20) | (u << 10) | v for (y, u, v) in pal], 32)]
    txt = ("-- tartan_pkg.vhd -- GENERATED by tartan.py; edit the generator, not this file.\n"
           "-- C_TT_BAR: A-frame colourizer barcodes.  C_TT_SIN: quarter sine.  C_TT_PAL: K5 palettes (step & code).\n\n"
           "library ieee;\nuse ieee.std_logic_1164.all;\n\npackage tartan_pkg is\n"
           "    type t_tt_bar is array(0 to 4095) of std_logic_vector(7 downto 0);\n"
           "    type t_tt_sin is array(0 to 255) of std_logic_vector(15 downto 0);\n"
           "    type t_tt_pal is array(0 to 127) of std_logic_vector(31 downto 0);\n" +
           "\n".join(cs) + "\nend package tartan_pkg;\n")
    with open(os.path.join(HERE, "tartan_pkg.vhd"), "w") as fh:
        fh.write(txt)


if __name__ == "__main__":
    emit()
