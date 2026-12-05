#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CORONET v0.2.0 - build hook.  Writes coronet_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  imodel.py (.heirloom_work/rb_coronet) imports the same tables.

Fitted to the photo WIN_20220225_23_32_13 (1600 x 1200 = the centre 1440 x 1080 of the 1920 x 1080 canvas; see
.heirloom_work/rb_coronet/notes.md).  Colours are 8-bit YUV in the hardware convention (u = Cr, v = Cb),
Y8 = Y10 / 4.

Package contents:
  C_CR_EXP2  256 x 16   round(32768 * 2^(i/256))
  C_CR_SQ   1024 x 8    round(128 * sqrt(i / 512))            star curve source (u in Q9, sqrt in Q7)
  C_CR_DIA   512 x 32   diamond colouriser, index wdn * 128 + d (d in Q6): Y | U << 8 | V << 16 | alpha(0..16) << 24
  C_CR_STC   256 x 32   star colours, index night * 128 + kind * 32 + i: kind 0 = grey (0) / grey-pink (1),
                        kind 1 = fish hue i (32 per turn), kind 2 = faint fish hue i: Y | U << 8 | V << 16
  C_CR_BASE   16 x 24   crown / ground classes, index night * 8 + class: 0 fleck, 1 pink, 2 warm, 3 comb light,
                        4 comb dark, 5 rim light, 6 rim dark, 7 roll bar
  C_CR_PK    512 x 11   round(KF w^2): the crown's parabola drop at distance w from a segment's centre
  f_seg_s / f_seg_c / f_seg_h   crown segments in u = a G (virtual px at G = 1): the end of segment n,
                        its centre and its height (lines at height scale 1), both indexed petal * 8 + n;
                        Petal's heights are 1.25 x Fin's (the dome's 615 either way)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def hw8(rgb):
    """rgb 0..255 -> (Y8, U8 = Cr, V8 = Cb), BT.601, 10-bit levels / 4."""
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    y10 = 64 + y * 876; u10 = 512 + cr * 896; v10 = 512 + cb * 896
    return (min(255, max(0, int(round(y10 / 4)))), min(255, max(0, int(round(u10 / 4)))),
            min(255, max(0, int(round(v10 / 4)))))


def ycc_rgb(y, cb, cr):
    r = y + 1.402 * cr; b = y + 1.772 * cb; g = (y - 0.299 * r - 0.114 * b) / 0.587
    return tuple(min(255.0, max(0.0, c * 255.0)) for c in (r, g, b))


def mix(a, b, w):
    return tuple(a[i] * (1 - w) + b[i] * w for i in range(3))


# ------------------------------------------------------------------ measured palette (photo RGB) and Night
PHOTO = dict(ground=(253, 128, 6), fleck=(255, 190, 30), pink=(234, 30, 112), warm=(225, 80, 60),
             comb_l=(240, 60, 130), comb_d=(201, 30, 86), rim_l=(240, 110, 150), rim_d=(200, 40, 60),
             grey=(89, 95, 90), greypink=(162, 62, 101), bar=(196, 190, 2), glitch=(40, 120, 40))
NIGHT = dict(ground=(12, 30, 112), fleck=(110, 160, 255), pink=(20, 190, 210), warm=(40, 120, 225),
             comb_l=(110, 235, 245), comb_d=(10, 120, 150), rim_l=(190, 250, 255), rim_d=(10, 90, 130),
             grey=(62, 56, 88), greypink=(40, 118, 150), bar=(235, 90, 205), glitch=(200, 60, 200))
BASE_ORDER = ['fleck', 'pink', 'warm', 'comb_l', 'comb_d', 'rim_l', 'rim_d', 'bar']

# diamond ramps (photo RGB against d = a / 208 + b / 161, see proto.py)
DIA_UP = ([0, .38, .6, .69, .82, 1.25], [192, 192, 200, 199, 139, 89], [192, 192, 160, 133, 145, 95],
          [0, 0, 20, 60, 76, 90])
DIA_DN = ([0, .38, .7, .95, 1.1, 1.3], [192, 192, 200, 211, 202, 200], [192, 192, 150, 110, 93, 90],
          [0, 0, 20, 47, 89, 95])


def interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + (ys[i] - ys[i - 1]) * t
    return ys[-1]


# crown profile in u-space: dome (n = 0) then fins / petals, each 0.9 as long and 0.81 as tall as the last
# (equal curvature KF for every fin); the dome's and petals' curvatures by scaling the distance:
# dome w = t - t/4 + t/32 (x 0.781), petal w = t + t/4 + t/8 (x 1.375), fin w = t
KF = 1.624 * 418.0 / 330.0 ** 2
SEG_L = [347.0, 330.0] + [330.0 * 0.9 ** k for k in range(1, 7)]
SEG_S = [0]
for L in SEG_L[:-1]:
    SEG_S.append(int(round(SEG_S[-1] + L)))
SEG_END = SEG_S[1:] + [4095]                       # end of segment n (n = 0..7)
SEG_CF = [0] + [int(round(SEG_S[n] + 0.163 * SEG_L[n])) for n in range(1, 8)]
SEG_CP = [0] + [int(round(SEG_S[n] + 0.5 * SEG_L[n])) for n in range(1, 8)]
SEG_H = [615] + [int(round(418.0 * 0.81 ** (n - 1))) for n in range(1, 8)]
SEG_HP = [615] + [int(round(1.25 * 418.0 * 0.81 ** (n - 1))) for n in range(1, 8)]   # Petal: 1.25 x as tall
CAP = 475


def pk_rom():
    return [min(2047, int(round(KF * w * w))) for w in range(512)]


def vhd_case_fn(name, arg, width, vals, signed=False, abits=3):
    t = 'signed' if signed else 'unsigned'
    conv = 'to_signed' if signed else 'to_unsigned'
    lines = ["    function %s(%s : unsigned(%d downto 0)) return %s;" % (name, arg, abits - 1, t)]
    body = ["    function %s(%s : unsigned(%d downto 0)) return %s is" % (name, arg, abits - 1, t), "    begin",
            "        case to_integer(%s) is" % arg]
    for i, v in enumerate(vals):
        body.append("            when %d => return %s(%d, %d);" % (i, conv, v, width) if i < len(vals) - 1 else
                    "            when others => return %s(%d, %d);" % (conv, v, width))
    body += ["        end case;", "    end function;"]
    return lines[0], "\n".join(body)


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


def sq_rom():
    return [min(255, int(round(128 * math.sqrt(i / 512.0)))) for i in range(1024)]


def dia_rom():
    out = []
    for w2 in range(4):
        w = w2 / 3.0
        for d7 in range(128):
            d = d7 / 64.0
            up = [interp(d, DIA_UP[0], DIA_UP[c]) for c in (1, 2, 3)]
            dn = [interp(d, DIA_DN[0], DIA_DN[c]) for c in (1, 2, 3)]
            col = mix(up, dn, w)
            al = (1 - w) * min(1.0, max(0.0, (1.3 - d) / 0.45)) + w * min(1.0, max(0.0, (1.3 - d) / 0.25))
            a16 = int(round(16 * al))
            y, u, v = hw8(col)
            out.append(y | (u << 8) | (v << 16) | (a16 << 24))
    return out


def fish_rgb(i):
    th = 2 * math.pi * i / 32.0
    cb = 0.46 * math.cos(th); cr = 0.46 * math.cos(th + math.radians(70))
    yl = 0.46 + 0.10 * math.cos(th + math.pi)
    return ycc_rgb(yl, cb, cr)


def stc_rom():
    out = [0] * 256
    for night in range(2):
        P = NIGHT if night else PHOTO
        g = P['grey']
        for i in range(32):
            base = night * 128
            c0 = P['greypink'] if i == 1 else g
            f = fish_rgb(i)
            if night:                                   # Night: the fish's chroma turned half a turn
                y, u, v = hw8(f)
                fy, fu, fv = y, 256 - u, 256 - v
                fn = (fy, min(255, fu), min(255, fv))
            fa = mix(g, f, 0.22)
            for kind, col in ((0, c0), (1, f), (2, fa), (3, g)):
                if night and kind == 1:
                    y, u, v = fn
                elif night and kind == 2:
                    gy, gu, gv = hw8(g)
                    y = int(round(gy * 0.78 + fn[0] * 0.22)); u = int(round(gu * 0.78 + fn[1] * 0.22))
                    v = int(round(gv * 0.78 + fn[2] * 0.22))
                else:
                    y, u, v = hw8(col)
                out[base + kind * 32 + i] = y | (u << 8) | (v << 16)
    return out


def base_rom():
    out = []
    for night in range(2):
        P = NIGHT if night else PHOTO
        for nm in BASE_ORDER:
            y, u, v = hw8(P[nm])
            out.append(y | (u << 8) | (v << 16))
    return out


GROUND = [hw8(PHOTO['ground']), hw8(NIGHT['ground'])]
GLITCH = [hw8(PHOTO['glitch']), hw8(NIGHT['glitch'])]


def vhd_table(name, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of std_logic_vector(%d downto 0);" % ("t_" + name.lower(), depth - 1, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % ((width + 3) // 4, v) for v in vals]
    if width % 4:
        items = ['"%s"' % format(v, '0%db' % width) for v in vals]
    per = 8
    for i in range(0, len(items), per):
        lines.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    consts = ["    constant C_CR_GND_P : std_logic_vector(23 downto 0) := x\"%02X%02X%02X\";" % GROUND[0][::-1],
              "    constant C_CR_GND_N : std_logic_vector(23 downto 0) := x\"%02X%02X%02X\";" % GROUND[1][::-1],
              "    constant C_CR_GLT_P : std_logic_vector(23 downto 0) := x\"%02X%02X%02X\";" % GLITCH[0][::-1],
              "    constant C_CR_GLT_N : std_logic_vector(23 downto 0) := x\"%02X%02X%02X\";" % GLITCH[1][::-1]]
    fns = [vhd_case_fn("f_seg_s", "n", 12, SEG_END), vhd_case_fn("f_seg_h", "pn", 12, SEG_H + SEG_HP, abits=4),
           vhd_case_fn("f_seg_c", "pn", 12, SEG_CF + [SEG_CF[0]] + SEG_CP[1:], abits=4)]
    parts = ["-- Generated by coronet.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package coronet_pkg is",
             vhd_table("C_CR_PK", 512, 11, pk_rom()),
             vhd_table("C_CR_EXP2", 256, 16, exp2_rom()),
             vhd_table("C_CR_SQ", 1024, 8, sq_rom()),
             vhd_table("C_CR_DIA", 512, 32, dia_rom()),
             vhd_table("C_CR_STC", 256, 32, stc_rom()),
             vhd_table("C_CR_BASE", 16, 24, base_rom())] + consts + [
             "    constant C_CR_CAP : integer := %d;" % CAP] + [f[0] for f in fns] + [
             "end package coronet_pkg;", "", "package body coronet_pkg is"] + [f[1].replace("\\n", "\n") for f in fns] + [
             "end package body coronet_pkg;", ""]
    with open(os.path.join(HERE, "coronet_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
