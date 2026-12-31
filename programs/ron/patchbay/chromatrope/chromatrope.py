#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""CHROMATROPE build hook: generates chromatrope_pkg.vhd (the paint table, the band-shape table, the keyer's
distance table and the log2 correction table).

Paint table C_CT_COL (1024 x 32, block RAM): address = set (3) & glow (1) & disc A code (3) & disc B code (3).
  A code 0 .. 5 = the set's disc-A paints, 6 / 7 = clear warm glass (the camera's light tone);
  B code 0 .. 5 = the set's disc-B paints, 6 / 7 = clear glass (S8 Single, the camera's mid and light tones).
  Gel: lamp x A x B per channel; Glow: 1 - exp(-1.25 x 0.62 (A + B)).  Lamp and warm glass per set (LAMPS).  Stored as Y, U, V (10 bits each, the
  HARDWARE convention: U carries Cr, V carries Cb) and two spare bits.
Shape table C_CT_SHP (512 x 16): kind (2) & folded angle (7): kind 0 petal 0.55 |sin(pi a)| (Q.8 band),
  1 wave 0.40 sin(2 pi a) (Q.8, magnitude; the sign is the angle's top bit); upper half = the star f(a) (six
  points), folded angle (8): the even one of two half steps, f x 2040 - 1024 (10 bits), and how much less the odd
  one is (4 bits): 512 steps of 1/2048 per half arm.
Distance table C_CT_DST (2048 x 2): timing class (3) & dh (4) & dv (4) -> (bold ink, fine ink): ink where
  1 / sqrt(1 / dh'^2 + 1 / dv'^2) < w, dh' = (dh + 0.5) sx, dv' = (dv + 0.5) sy virtual px, a count of 15 = far.
Log correction C_CT_LOGC (512 x 8): 1024 log2(1 + m) - 1024 m at the centre of each 1/512.
Lantern vignette C_CT_VIG (128 x 4) and the camera gain curve C_CT_GAIN (64 x 8): small LUT ROMs.
"""
import math
import os
import sys

try:
    import numpy as np
except ImportError:
    _HERE = os.path.dirname(os.path.realpath(__file__))
    _VENV = os.path.normpath(os.path.join(_HERE, "..", "..", "..", "..", "videomancer-sdk", "tools",
                                          "vhdl-image-tester", ".venv", "bin", "python"))
    if os.path.exists(_VENV) and "CHROMATROPE_HOOK_REEXEC" not in os.environ and __name__ == "__main__":
        env = {k: v for k, v in os.environ.items()
               if k not in ("PYTHONHOME", "PYTHONPATH", "PYTHONSTARTUP", "PYTHONNOUSERSITE", "PYTHONEXECUTABLE",
                            "VIRTUAL_ENV")}
        env["CHROMATROPE_HOOK_REEXEC"] = "1"
        os.execve(_VENV, [_VENV, os.path.abspath(__file__)], env)
    if __name__ == "__main__" and os.path.exists(os.path.join(_HERE, "chromatrope_pkg.vhd")):
        print("numpy unavailable: keeping the existing chromatrope_pkg.vhd")
        sys.exit(0)
    raise

# ---------------------------------------------------------------------------------------------------------------
# paints (transmissions, 0 .. 1), from the approved concept
# ---------------------------------------------------------------------------------------------------------------
Yc, Mc, Cc, Wc = (1.00, 0.90, 0.14), (0.96, 0.26, 0.62), (0.14, 0.72, 0.96), (1.00, 0.98, 0.92)
K = (0.03, 0.02, 0.03)     # opaque black
PAINT = [  # (disc A paints, disc B paints) for Primary, Victorian, Jewel, Sepia, Neon, Ocean, Sunset, Black + White
    ([Yc, Mc, Cc, Wc], [Cc, Wc, Yc, Mc]),
    ([(0.97, 0.80, 0.10), (0.90, 0.18, 0.22), (0.20, 0.72, 0.92), (0.98, 0.95, 0.85), (0.30, 0.78, 0.30),
      (0.95, 0.45, 0.10)],
     [(0.95, 0.30, 0.62), (0.98, 0.92, 0.55), (0.20, 0.45, 0.95), (0.55, 0.92, 0.85), (0.98, 0.62, 0.20),
      (0.70, 0.40, 0.95)]),
    ([(1.00, 0.78, 0.16), (0.03, 0.02, 0.03), (0.92, 0.22, 0.42), (0.20, 0.62, 0.98), (0.03, 0.02, 0.03),
      (0.98, 0.95, 0.80)],
     [(0.30, 0.85, 0.95), (0.98, 0.70, 0.30), (0.03, 0.02, 0.03), (0.85, 0.45, 0.95), (1.00, 0.95, 0.60)]),
    ([(0.98, 0.84, 0.58), (0.80, 0.55, 0.32), (0.95, 0.92, 0.82), (0.62, 0.38, 0.20), (0.90, 0.72, 0.46),
      (0.98, 0.95, 0.88)],
     [(0.90, 0.70, 0.45), (0.98, 0.92, 0.78), (0.70, 0.48, 0.28), (0.96, 0.84, 0.62), (0.82, 0.62, 0.40),
      (0.99, 0.97, 0.90)]),
    # Neon: tubes on black (disc A: colour, black, colour, black ..; disc B light tints that keep them pure)
    ([(1.00, 0.10, 0.62), K, (0.08, 0.95, 1.00), (0.45, 1.00, 0.12), K, (1.00, 0.50, 0.08)],
     [(1.00, 1.00, 1.00), K, (0.55, 0.62, 1.00), (1.00, 0.70, 1.00), (1.00, 1.00, 0.45), (0.60, 1.00, 1.00)]),
    # Ocean: deep blues, teal, aqua, foam
    ([(0.05, 0.30, 0.62), (0.30, 0.88, 0.86), (0.04, 0.12, 0.36), (0.86, 0.98, 0.96), (0.08, 0.58, 0.70),
      (0.20, 0.48, 0.92)],
     [(0.72, 0.98, 1.00), (0.20, 0.62, 0.90), (0.94, 1.00, 0.96), (0.36, 0.90, 0.78), (0.10, 0.34, 0.70),
      (0.60, 0.80, 1.00)]),
    # Sunset: gold, orange, red, rose, violet, dusk
    ([(1.00, 0.76, 0.18), (0.88, 0.16, 0.22), (0.36, 0.10, 0.42), (1.00, 0.48, 0.12), (0.96, 0.36, 0.50),
      (0.20, 0.08, 0.30)],
     [(1.00, 0.88, 0.62), (0.98, 0.48, 0.34), (0.92, 0.62, 0.86), (0.52, 0.22, 0.56), (1.00, 0.72, 0.30),
      (1.00, 0.94, 0.86)]),
    # Black + White
    ([(1.00, 1.00, 1.00), (0.02, 0.02, 0.02), (0.55, 0.55, 0.55), (0.02, 0.02, 0.02), (1.00, 1.00, 1.00),
      (0.22, 0.22, 0.22)],
     [(1.00, 1.00, 1.00), (0.60, 0.60, 0.60), (1.00, 1.00, 1.00), (0.02, 0.02, 0.02), (1.00, 1.00, 1.00),
      (0.30, 0.30, 0.30)]),
]
OLD = ((1.0, 0.96, 0.86), (0.98, 0.94, 0.84))
LAMPS = [OLD, OLD, OLD, OLD,                                           # (lamp, the camera's clear glass) per set
         ((1.0, 1.0, 1.0), (0.90, 0.94, 1.00)), ((0.94, 1.0, 1.0), (0.88, 0.99, 0.97)),
         ((1.0, 0.96, 0.88), (1.00, 0.90, 0.70)), ((1.0, 1.0, 1.0), (0.96, 0.96, 0.96))]
CLEAR = np.array([1.0, 1.0, 1.0])


def hw10(rgb):
    """rgb 0..1 -> (Y, U = Cr, V = Cb) 10-bit, the hardware convention"""
    r, g, b = [float(min(max(c, 0.0), 1.0)) for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (int(round(64 + y * 876)), int(round(512 + cr * 896)), int(round(512 + cb * 896)))


def col_rgb(s, glow, a, b):
    pa, pb = PAINT[s]
    LAMP, WARM = np.array(LAMPS[s][0]), np.array(LAMPS[s][1])
    ca = np.array(pa[a]) if a < len(pa) else (WARM if a >= 6 else np.array(pa[a % len(pa)]))
    cb = np.array(pb[b]) if b < len(pb) else (CLEAR if b >= 6 else np.array(pb[b % len(pb)]))
    if glow:
        return 1 - np.exp(-1.25 * 0.62 * (ca + cb))
    return LAMP * ca * cb


def col_rom():
    out = []
    for i in range(1024):
        s, glow, a, b = i >> 7, (i >> 6) & 1, (i >> 3) & 7, i & 7
        y, u, v = hw10(col_rgb(s, glow, a, b))
        out.append((y << 22) | (u << 12) | (v << 2))
    return out


# ---------------------------------------------------------------------------------------------------------------
# band shapes
# ---------------------------------------------------------------------------------------------------------------
def star(i):
    fa = (i + 0.5) / 1024.0
    n = 6
    al = (2 * math.pi / n) * (fa - 0.5)
    return int(round(2040 * math.cos(math.pi / n) / math.cos(al) * (0.58 + 0.42 * abs(2 * fa - 1))))


def shp_rom():
    out = []
    for i in range(128):
        out.append(int(round(0.55 * abs(math.sin(math.pi * (i + 0.5) / 256.0)) * 256)))
    for i in range(128):
        out.append(int(round(0.40 * math.sin(2 * math.pi * (i + 0.5) / 256.0) * 256)))
    for i in range(256):
        a, b = star(2 * i), star(2 * i + 1)
        assert 1024 <= a < 2048 and 0 <= a - b < 16
        out.append(((a - b) << 10) | (a - 1024))
    return out


# ---------------------------------------------------------------------------------------------------------------
# keyer distance table
# ---------------------------------------------------------------------------------------------------------------
# timing class -> (sx, sy) virtual px per pixel / per line: 0 1080p, 1 1080i, 2 720p, 3 480p, 4 576p, 5 480i, 6 576i
TCLS_SXY = [(1.0, 1.0), (1.0, 2.0), (1.5, 1.5), (2.0, 2.25), (2.0, 1.875), (2.0, 4.445), (2.0, 3.75), (1.0, 1.0)]
W_FINE, W_BOLD = 5.0, 12.0


def ink_test(dh, dv, sx, sy, w):
    a = 0.0 if dh >= 15 else 1.0 / ((dh + 0.5) * sx) ** 2
    b = 0.0 if dv >= 15 else 1.0 / ((dv + 0.5) * sy) ** 2
    return (a + b) > 1.0 / (w * w)


def dst_rom():
    out = []
    for c in range(8):
        sx, sy = TCLS_SXY[c]
        for dh in range(16):
            for dv in range(16):
                out.append((int(ink_test(dh, dv, sx, sy, W_BOLD)) << 1) | int(ink_test(dh, dv, sx, sy, W_FINE)))
    return out


LOGC = [int(round(1024 * math.log2(1 + (i + 0.5) / 512) - (i + 0.5) * 2)) for i in range(512)]
# lantern vignette 1 - 0.35 (r / R)^4 in 32nds, indexed by (M >> 7), R = 0.47 x 1080 virtual px (M units: r x 26.348)
VIG = [int(round(11.2 * ((i * 8 + 4) / 836.0) ** 4)) if (i * 8 + 4) < 836 else 11 for i in range(128)]
# camera gain G = 150 x (2x - x^2) / 4 (6 bits), x = K6 / 1024 in 64 steps (0 at the bottom)
GAIN = [0] + [int(round(37.5 * (2 * x - x * x))) for x in [((i * 16 + 8) / 1024.0) for i in range(1, 64)]]


def vhd_table(name, depth, width, vals, typ="unsigned"):
    digits = (width + 3) // 4
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    mask = (1 << width) - 1
    pre = "" if width % 4 == 0 else "%d" % width
    items = ['%sx"%0*X"' % (pre, digits, v & mask) for v in vals]
    for i in range(0, len(items), 12):
        lines.append("        " + ", ".join(items[i:i + 12]) + ("," if i + 12 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by chromatrope.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package chromatrope_pkg is",
             vhd_table("C_CT_COL", 1024, 32, col_rom(), "std_logic_vector"),
             vhd_table("C_CT_SHP", 512, 16, shp_rom(), "std_logic_vector"),
             vhd_table("C_CT_DST", 2048, 2, dst_rom(), "std_logic_vector"),
             vhd_table("C_CT_LOGC", 512, 8, LOGC, "std_logic_vector"),
             vhd_table("C_CT_VIG", 128, 4, VIG),
             vhd_table("C_CT_GAIN", 64, 6, GAIN),
             "end package chromatrope_pkg;", ""]
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "chromatrope_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
    print("chromatrope_pkg.vhd written")
