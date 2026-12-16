#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
HORIZON v0.2.0 - build hook.  Writes horizon_pkg.vhd next to this file (pure python: the builder runs it with
the system python3).  Heirloom from the video clips; still WIN_20230703_01_29_07 t10.0.

The patch, as fitted (.heirloom_work/rb_horizon/notes.md), in virtual 1080-line coordinates:
  G  = |cG(y) + hG(|x - 973|)|            one folded V field: cG = 172 - 0.528 y (y < 600), slope 0.28 below;
                                          hG(u) = 174 (1 - exp(-u / 550))
  R  = ramp(y, |u|) x key(lobes OR the central column cut by the sun's diamond), or the stripe S(y) below
  B  = 255 outside the key
  mountains: a black key on a band of a linear H x V field (top edge 288 + 0.36 / 0.46 |u|, 95 lines thick)
  stripes: S(y) = E(y - start) x (tri(phase(y)) - 0.1) / 0.9, phase = -8.0513 + 0.013967 y + 2.882e-6 y^2
  the ribs: a rib comb (period 156 virtual px, peak at x = 961) against the gap-tip curve yg(|u|) under the
  horizon arc(|u|): gap half-width 0.00833 sqrt(y - yg) cycles (capped), rounded tips at the arc (40 lines)

ROMs (all indexed by virtual px from an axis, 2 px per entry):
  C_HZ_A    512 x 16 : u = |x - 1000|: (arc(u) - 565) / 2 in bits 15..8, yg(u) / 4 in bits 7..0
  C_HZ_G    512 x 16 : u = |x - 973| : hG(u) in bits 15..8, the lobe distance qL (1/256 cycle, 0..128) in 7..0
  C_HZ_C    512 x 16 : u = |x - 1000|: the mountain top edge 288 + 0.406 u in bits 15..6, the central gap cap
                       min(31, (150 - u) / 4) in bits 5..1
  C_HZ_SQ   256 x 8  : round(2.133 sqrt(4 i + 2))         the gap half-width below the tip (1/256 cycle)
  C_HZ_EX   256 x 8  : round(240 (1 - exp(-(4 i + 2) / 130)))   the stripe envelope
  C_HZ_EXP2 256 x 16 : round(32768 2^(i / 256))           knob curves
  C_HZ_CIR  40 x 6   : round(63 sqrt(1 - (1 - t / 40)^2))  the rounded rib tips (and the lobe ends)
  C_HZ_GL   64 x 7   : max(12, round(110 exp(-d / 19.7)))  the glow on the ribs' rising edges
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

ARC_U = [0, 120, 195, 300, 400, 500, 600, 700, 800, 900, 1000, 3000]
ARC_Y = [880, 818, 784, 728, 682, 642, 610, 588, 573, 566, 565, 565]
YG_U = [0, 191, 273, 300, 350, 420, 505, 573, 660, 725, 815, 867, 1000, 3000]
YG_Y = [430, 520, 620, 700, 815, 868, 912, 928, 945, 958, 965, 975, 985, 985]


def interp(xs, ys, x):
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + t * (ys[i] - ys[i - 1])
    return ys[-1]


def tables():
    A, G, C, SQ, EX, E2, CIR, GL = [], [], [], [], [], [], [], []
    for i in range(512):
        u = 2 * i + 1
        arc0 = int(round((interp(ARC_U, ARC_Y, u) - 565) / 2))
        yg0 = int(round(interp(YG_U, YG_Y, u) / 4))
        A.append((max(0, min(255, arc0)) << 8) | max(0, min(255, yg0)))
        hg = int(round(174 * (1 - math.exp(-u / 550.0))))
        th = u / 192.0 - 0.08
        ql = int(round(256 * abs(th - round(th))))
        G.append((max(0, min(255, hg)) << 8) | max(0, min(128, ql)))
        su = 288 + int(round(0.406 * u))
        gq = min(31, max(0, 150 - u) >> 2)
        C.append((su << 6) | (gq << 1))
    for i in range(256):
        SQ.append(min(255, int(round(2.133 * math.sqrt(4 * i + 2)))))
        EX.append(min(255, int(round(240 * (1 - math.exp(-(4 * i + 2) / 130.0))))))
        E2.append(min(65535, int(round(32768 * 2 ** (i / 256.0)))))
    for t in range(40):
        CIR.append(int(round(63 * math.sqrt(1 - (1 - t / 40.0) ** 2))))
    for d in range(64):
        GL.append(max(12, int(round(110 * math.exp(-d / 19.7)))))
    return A, G, C, SQ, EX, E2, CIR, GL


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


def vrow(vals, fmt, per=8):
    out = []
    for i in range(0, len(vals), per):
        out.append("        " + ", ".join(fmt % v for v in vals[i:i + per]) + ("," if i + per < len(vals) else ""))
    return out


def main():
    A, G, C, SQ, EX, E2, CIR, GL = tables()
    L = ["-- Generated by horizon.py: do not edit.  ROMs for horizon.vhd (see horizon.py for the model).",
         "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
         "package horizon_pkg is"]
    L.append("    type t_hz_w16 is array (0 to 511) of std_logic_vector(15 downto 0);")
    L.append("    constant C_HZ_A : t_hz_w16 := (")
    L += vrow(A, 'x"%04x"')
    L.append("    );")
    L.append("    constant C_HZ_G : t_hz_w16 := (")
    L += vrow(G, 'x"%04x"')
    L.append("    );")
    L.append("    constant C_HZ_C : t_hz_w16 := (")
    L += vrow(C, 'x"%04x"')
    L.append("    );")
    L.append("    type t_hz_b8 is array (0 to 511) of std_logic_vector(7 downto 0);")
    L.append("    constant C_HZ_SQ : t_hz_b8 := (")
    L += vrow(SQ + [0] * 256, 'x"%02x"')
    L.append("    );")
    L.append("    constant C_HZ_EX : t_hz_b8 := (")
    L += vrow(EX + [EX[-1]] * 256, 'x"%02x"')
    L.append("    );")
    L.append("    type t_hz_e2 is array (0 to 255) of unsigned(15 downto 0);")
    L.append("    constant C_HZ_EXP2 : t_hz_e2 := (")
    L += vrow(E2, 'x"%04x"')
    L.append("    );")
    L.append("    type t_hz_cir is array (0 to 63) of unsigned(5 downto 0);")
    L.append("    constant C_HZ_CIR : t_hz_cir := (")
    L += vrow(CIR + [63] * 24, 'to_unsigned(%d, 6)')
    L.append("    );")
    L.append("    type t_hz_gl is array (0 to 63) of unsigned(6 downto 0);")
    L.append("    constant C_HZ_GL : t_hz_gl := (")
    L += vrow(GL, 'to_unsigned(%d, 7)')
    L.append("    );")
    L += kpal_vhdl(True)   # the shell scales luma 13/16 after the palette stage
    L.append("end package horizon_pkg;")
    with open(os.path.join(HERE, "horizon_pkg.vhd"), "w") as f:
        f.write("\n".join(L) + "\n")
    print("horizon_pkg.vhd written")


if __name__ == "__main__":
    main()
