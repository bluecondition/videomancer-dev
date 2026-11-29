#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
ORB v0.1.0 (Hardline) - build hook.  Writes orb_pkg.vhd next to this file (pure python: the builder runs it with
the system python3).  The integer model (.hardline_work/rb_orb/imodel.py) imports this file for the same tables.

Package contents:
  C_OR_EXP   256 x 16   round(32768 * 2^(i/256))                (Period and Size are exponential; Drift mantissa)
  C_OR_SIN   256 x 16   round(32767 * sin(2 pi (j + 1/2) / 1024))  (a quarter wave; the stripe-plane angles)
  C_OR_SQI   1024 x 16  round(2^16 sqrt((1 + i / 512) 2^p)) - 65536, index = p & i (9 bits): the sphere's depth,
                        linearly interpolated with the step f_sqsl (one per 16 entries, a fabric table)
  C_OR_FT    512 x 16   T(i) = round(65535 F(i / 512)),  F(u) = asin(k u) / asin(k), k = 0.985:  the stripe
  C_OR_FS    512 x 16   S(i) = T(i + 1) - T(i)               latitude of the plane height u (interpolated)
  f_rr       16 x 5     round(16 / (1 + (m + 1/2) / 16))      (the footprint reciprocal, as guilloche)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
KAPPA = 0.985


def exp_rom():
    return [min(65535, int(round(32768 * 2 ** (i / 256.0)))) for i in range(256)]


def sin_rom():
    return [int(round(32767 * math.sin(2 * math.pi * (j + 0.5) / 1024.0))) for j in range(256)]


def sqrt_rom():
    out = []
    for p in (0, 1):
        for i in range(512):
            m = (1.0 + (i + 0.5) / 512.0) * (2 ** p)
            out.append(int(round(16384 * math.sqrt(m))))
    return out


def sqrti_rom():
    """interpolated sqrt: round(2^16 sqrt((1 + i / 512) 2^p)) - 65536 at the LEFT end of each step."""
    out = []
    for p in (0, 1):
        for i in range(512):
            out.append(int(round(65536 * math.sqrt((1.0 + i / 512.0) * (2 ** p)))) - 65536)
    return out


def sqrt_slopes():
    """the step of the interpolated sqrt ROM, one value per 16 entries (64 x 7 bits, a fabric table)."""
    out = []
    for p in (0, 1):
        for g in range(32):
            v = [65536 * (math.sqrt((1.0 + (i + 1) / 512.0) * 2 ** p) - math.sqrt((1.0 + i / 512.0) * 2 ** p))
                 for i in range(g * 16, g * 16 + 16)]
            out.append(int(round(sum(v) / 16)))
    return out


def sqrt_slopes5():
    """the interpolated sqrt's step / 4, one value per 32 entries (32 x 5 bits, a fabric table)."""
    out = []
    for p in (0, 1):
        for g in range(16):
            v = [65536 * (math.sqrt((1.0 + (i + 1) / 512.0) * 2 ** p) - math.sqrt((1.0 + i / 512.0) * 2 ** p))
                 for i in range(g * 32, g * 32 + 32)]
            out.append(int(round(sum(v) / 32 / 4)))
    return out


def f_of(u):
    return math.asin(KAPPA * u) / math.asin(KAPPA)


def f_roms():
    T = [int(round(65535 * f_of(i / 512.0))) for i in range(513)]
    S = [T[i + 1] - T[i] for i in range(512)]
    return T[:512], S


def rr_rom():
    return [int(round(16.0 / (1.0 + (wm + 0.5) / 16.0))) for wm in range(16)]


# ---------------------------------------------------------------------------------------------------------------
# The engine's microcode (per field: steps 0 .. 37, then the line program 38 .. 45 twice; per line: 38 .. 45).
# Each step: res = C + s (|A| |B| >> (sh + var)), s = sign(A) xor sign(B) xor neg; RF[d] = res (and the fabric
# copy named by d).  A: an RF entry or an external value; B: an immediate, an RF entry or an external value;
# C: an RF entry or 0.  norm: the product is normalised to bit 29 (mantissa + shift count); clamp: min(P, 8191).
# ---------------------------------------------------------------------------------------------------------------
EXT_A = ["GP", "GS", "GT", "GXS", "GYS", "GC", "SPD", "EXF", "SNF", "YS", "XS", "X0S", "YTOP", "YM1B", "YINIT"]
EXT_B = ["XS", "YS", "X0S", "CM", "2XS", "GC", "GS"]
NEG = ["+", "-", "sga", "nsga", "sgb", "nsgb", "with", "nwith", "vneg", "nvneg"]
SHV = ["", "shP", "shR", "jn"]
ROM = ["", "EXPnP", "EXPR", "EXPnR", "SIN", "COS"]
RF = ["OP", "OR", "TH", "ML", "CX", "CY", "TG", "GDX", "GX0", "TGS", "GDY", "GT", "GT2", "GAIN", "DA", "DG", "EG",
      "RQ4", "R2", "MR", "AA", "AB", "MX", "TA2", "DU", "X0A", "UA0", "TB", "DUL", "Y1N", "EU", "NN", "S0", "XS2",
      "D0", "T", "K64", "EY", "YT", "YP", "NQ", "NU", "NG"]


def S(d, a, b, sh=0, c=None, shv="", neg="+", zb=0, norm=0, clamp=0, rom=""):
    """a: 'RF:NAME' or an EXT_A name; b: an int (immediate), 'RF:NAME' or 'B:NAME' (EXT_B)."""
    return dict(d=d, a=a, b=b, sh=sh, c=c, shv=shv, neg=neg, zb=zb, norm=norm, clamp=clamp, rom=rom)


PROGRAM = [
    S("OP", "GP", 768, 16),                                   # 0  Period octave (Q8), 32 .. 256 virtual px
    S("OR", "GS", 692, 16),                                   # 1  Size octave, R = 216 .. 1404 virtual px
    S("TH", "GT", 598, 16),                                   # 2  the roll angle, 1024 per turn (0 .. 210 deg)
    S("ML", "EXF", 1, 4, rom="EXPnP"),                        # 3  1/lambda_h = ML 2^(-17-shP)
    S("CX", "GXS", 69, 10),                                   # 4  cx (h) = +-(|gX - 32768| 69) >> 10: +-1101 virtual px
    S("CY", "GYS", 11, 1),                                    # 5  cy (Q8 virtual px) = (gY - 32768) 5.5: +-703 virtual px
    S("TG", "RF:ML", "B:GC", 8),                              # 6  ground: cos(beta) / lambda
    S("GDX", "RF:TG", "B:XS", 4, shv="shP"),                  # 7  ground phase per pixel (Q4.20)
    S("GX0", "RF:TG", "B:X0S", 4, shv="shP", neg="-"),        # 8  ground phase at pixel 0, x part
    S("TGS", "RF:ML", "B:GS", 10),                            # 9  ground: |sin(beta)| / lambda
    S("GDY", "RF:TGS", "B:YS", 9, shv="shP", neg="nwith"),    # 10 ground phase per line
    S("GT", "YTOP", "RF:TGS", 9, c="GX0", shv="shP", neg="with"),   # 11 + the top line's y part
    S("GT2", "RF:GDY", 1, 0, c="GT", neg="-"),                # 12 - one line (line -1)
    S("GAIN", "GC", "B:CM", 22),                              # 13 camera gain
    S("DA", "SPD", 1, 0, c="DA", neg="vneg", zb=1),           # 14 ball drift
    S("DG", "SPD", 21845, 16, c="DG", neg="nvneg", zb=1),     # 15 ground drift, a third the other way
    S("EG", "RF:DG", 1, 0, c="GT2", neg="-"),                 # 16 ground phase at line -1, pixel 0
    S("RQ4", "EXF", 6912, 13, shv="jn", rom="EXPR"),          # 17 R (Q4 h)
    S("R2", "RF:RQ4", "RF:RQ4", 8),                           # 18 R^2 (h^2)
    S("MR", "EXF", 19418, 16, rom="EXPnR"),                   # 19 1/R = MR 2^(-22-shR)
    S("AA", "SNF", 12275, 15, rom="SIN"),                     # 20 |a| = |sin th| sin 22
    S("AB", "SNF", 30381, 15, rom="SIN"),                     # 21 |b| = |sin th| cos 22
    S("MX", "SNF", "RF:MR", 0, norm=1, rom="COS"),            # 22 |c| / R normalised -> Mx, base
    S("TA2", "RF:AA", "RF:MR", 11),                           # 23
    S("DU", "RF:TA2", "B:XS", 0, shv="shR", neg="sga"),       # 24 plane height per pixel (Q2.26)
    S("X0A", "X0S", 1, 0, c="CX"),                            # 25 -x' of pixel 0
    S("UA0", "RF:TA2", "RF:X0A", 0, shv="shR", neg="nsga"),   # 26 plane height at pixel 0, x part
    S("TB", "RF:AB", "RF:MR", 14),                            # 27
    S("DUL", "RF:TB", "B:YS", 4, shv="shR", neg="nsgb"),      # 28 plane height per line
    S("Y1N", "YM1B", 1, 0, c="CY"),                           # 29 -y' of line -1 (Q8)
    S("EU", "RF:Y1N", "RF:TB", 4, c="UA0", shv="shR", neg="sgb"),   # 30 plane height at line -1, pixel 0
    S("NN", "RF:RQ4", "B:XS", 4, norm=1),                     # 31 R per pixel normalised -> the limb ramp
    S("S0", "RF:X0A", "RF:X0A", 0),                           # 32 x'^2 of pixel 0
    S("XS2", "XS", "B:XS", 0),                                # 33 xs^2
    S("D0", "RF:X0A", "B:2XS", 0, c="XS2", neg="-"),          # 34 its first difference
    S("T", "RF:RQ4", "RF:ML", 9, shv="shP"),                  # 35
    S("K64", "RF:T", 25736, 20, clamp=1),                     # 36 K = (pi/2) R / lambda (Q7.6)
    S("EY", "YINIT", 1, 0, neg="-"),                          # 37 y of line -1, + 64 (the y' rounding)
    # the line program (computes one line; the engine runs it at every line start, and twice per field)
    S("YT", "RF:CY", 1, 0, c="EY", neg="-"),                  # 38 y - cy + 64
    S("YP", "RF:YT", 1, 7),                                   # 39 y' (integer h, toward zero)
    S("NQ", "RF:YP", "RF:YP", 0, c="R2", neg="-"),            # 40 Q = R^2 - y'^2
    S("EY", "YS", 1, 0, c="EY"),                              # 41 next line
    S("NU", "YS", 0, 0, c="EU"),                              # 42 hand over the plane height
    S("EU", "RF:DUL", 1, 0, c="EU"),                          # 43
    S("NG", "YS", 0, 0, c="EG"),                              # 44 hand over the ground phase
    S("EG", "RF:GDY", 1, 0, c="EG"),                          # 45
]
LINE_START = 38
FIELD_END = 37


def uc_word(st):
    w = RF.index(st["d"])
    a = st["a"]
    if a.startswith("RF:"):
        w |= RF.index(a[3:]) << 7
    else:
        w |= (1 << 6) | (EXT_A.index(a) << 7)
    b = st["b"]
    if isinstance(b, int):
        bm, bi, imm = 0, 0, b
    elif b.startswith("RF:"):
        bm, bi, imm = 1, RF.index(b[3:]), 0
    else:
        bm, bi, imm = 2, EXT_B.index(b[2:]), 0
    w |= bm << 13 | bi << 15 | imm << 21
    if st["c"] is not None:
        w |= 1 << 37 | RF.index(st["c"]) << 38
    w |= st["sh"] << 44 | SHV.index(st["shv"]) << 49 | NEG.index(st["neg"]) << 51
    w |= st["zb"] << 55 | st["norm"] << 56 | st["clamp"] << 57 | ROM.index(st["rom"]) << 58
    return w


def uc_func():
    vals = []
    for k in range(64):
        w = uc_word(PROGRAM[k]) if k < len(PROGRAM) else 0
        vals += [w & 0xFFFFFFFF, w >> 32]
    return [vhd_table("C_OR_UC", 128, 32, vals)], []


def vhd_table(name, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of unsigned(%d downto 0);" % ("t_" + name.lower(), depth - 1, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    if width % 4 == 0:
        items = ['x"%0*X"' % (width // 4, v) for v in vals]
    else:
        items = ['%dx"%0*X"' % (width, (width + 3) // 4, v) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def case_func(name, nin, nout, vals):
    lines = ["    function %s(i : unsigned(%d downto 0)) return unsigned;" % (name, nin - 1)]
    body = ["    function %s(i : unsigned(%d downto 0)) return unsigned is" % (name, nin - 1),
            "    begin", "        case to_integer(i) is"]
    for k, v in enumerate(vals):
        body.append("            when %d => return to_unsigned(%d, %d);" % (k, v, nout))
    body += ["            when others => return to_unsigned(0, %d);" % nout, "        end case;", "    end function;"]
    return lines, body


def main():
    T, Sv = f_roms()
    d1, b1 = case_func("f_sqsl", 5, 5, sqrt_slopes5())
    d2, b2 = case_func("f_rr", 4, 5, rr_rom())
    d3, b3 = uc_func()
    d3 = d3 + ["    constant C_D_%s : integer := %d;" % (n, i) for i, n in enumerate(RF)] + \
        ["    constant C_LINE_START : integer := %d;" % LINE_START, "    constant C_FIELD_END : integer := %d;" % FIELD_END,
         "    constant C_LINE_END : integer := %d;" % (len(PROGRAM) - 1)]
    parts = ["-- Generated by orb.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package orb_pkg is",
             vhd_table("C_OR_EXP", 256, 16, exp_rom()),
             vhd_table("C_OR_SIN", 256, 16, sin_rom()),
             vhd_table("C_OR_SQI", 1024, 16, sqrti_rom()),
             vhd_table("C_OR_FT", 512, 16, T),
             vhd_table("C_OR_FS", 512, 16, Sv)] + d1 + d2 + d3 + [
             "end package orb_pkg;", "", "package body orb_pkg is"] + b1 + b2 + b3 + ["end package body orb_pkg;", ""]
    with open(os.path.join(HERE, "orb_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
