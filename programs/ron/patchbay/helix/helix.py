#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
HELIX v0.1.0 - build hook.  Writes helix_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  The integer model (.patchbay_work/rb_helix/imodel.py) imports the same tables.

Package contents:
  C_HX_ROMA  256 x 32   u8 << 20 | INV0 << 11 | SIN, where
                          SIN  = round(2047 sin(2 pi (i + 1/2) / 1024)) (quarter-wave sine, 11 bits)
                          INV0 = round(256 / sqrt(1 + (i / 32)^2)), capped at 255 (tube width law)
                          u8   = round(255 smoothstep(i / 255)) (the unzip ramp)
  C_HX_CT    1024 x 32  colour ROM [colours * 512 + entry] {Y, U, V, 00}: entry = A + (C - A) f / 256 (+ Yadd),
                          A = black or the ground, C = the palette slot, f / Yadd the shading factor:
                          0 .. 255 strand tubes (pair * 128 + strand * 64 + depth * 16 + signed profile),
                          256 .. 319 glow (+ pair * 32 + strand * 16 + depth * 8 + level),
                          320 .. 447 base-pair bars (+ base * 32 + shade * 4 + depth)
                        palette slots: 0-3 strands (pair 0 A, B; pair 1 A, B), 4-7 glow targets, 8-11 bases A T G C
  C_HX_SHD   64 x 4     base-pair bar on / shade from the rung pulse triangle, [Ladder * 32 + tri5]
  C_HX_GND*, C_HX_TINT* ground and hatch tint per palette; C_HX_K black
Colours are in the hardware convention (U register = Cr, V register = Cb).  Luma is pre-scaled 16/13 for the
shell's 13/16 output scale (capped at 940).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

PALS = [
    dict(gnd=(6, 10, 62), tint=(190, 200, 250),
         strands=[(255, 52, 196), (40, 214, 255), (255, 170, 30), (120, 255, 90)],
         glow=[(255, 52, 196), (40, 214, 255), (255, 170, 30), (120, 255, 90)],
         base=[(255, 206, 40), (255, 72, 36), (110, 255, 70), (150, 96, 255)]),
    dict(gnd=(226, 214, 186), tint=(60, 40, 30),
         strands=[(232, 112, 24), (40, 96, 190), (150, 40, 120), (30, 140, 110)],
         glow=[(70, 50, 34), (70, 50, 34), (70, 50, 34), (70, 50, 34)],
         base=[(40, 170, 70), (220, 40, 40), (250, 196, 30), (40, 120, 230)]),
]


def rgb_to_hw10f(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def prescale(yuv):
    y, u, v = yuv
    y2 = 64 + (y - 64) * 16.0 / 13.0
    y2 = int(round(min(940, max(64, y2))))
    return (y2, int(round(min(1023, max(0, u)))), int(round(min(1023, max(0, v)))))


def word(yuv):
    y, u, v = yuv
    return (y << 22) | (u << 12) | (v << 2)


def wrgb(rgb):
    return word(prescale(rgb_to_hw10f(rgb)))


def sin_rom():
    return [int(round(2047 * math.sin(2 * math.pi * (i + 0.5) / 1024))) for i in range(256)]


def ss_rom():
    out = []
    for t in range(256):
        x = t / 255.0
        u = int(round(255 * x * x * (3 - 2 * x)))
        out.append((u << 8) | int(round(0.45 * u)))
    return out


def inv0_rom():
    return [min(255, int(round(256.0 / math.sqrt(1 + (v / 32.0) ** 2)))) for v in range(256)]


def mant_rom():
    return [int(round(4096 * 2 ** (i / 256.0))) for i in range(256)]


YWHITE = 900


def fac_rom():
    out = [0] * 128
    for d in range(4):
        dep = 0.42 + 0.58 * (d + 0.5) / 4
        for qs in range(16):
            sg, mg = qs >> 3, qs & 7
            q = (mg + 0.5) / 8.0 * (-1 if sg else 1)
            lit = (0.30 + 0.70 * math.sqrt(max(0.0, 1 - q * q))) * dep
            spec = max(0.0, 1 - abs(q + 0.30) / 0.28) ** 2 * 0.55 * dep
            f = int(round(256 * lit * (1 - spec)))
            ya = int(round(spec * (YWHITE - 64)))
            out[d * 16 + qs] = (f << 16) | ya
    for d1 in range(2):
        dep = 0.42 + 0.58 * (2 * d1 + 1) / 4
        for lv in range(8):
            g = ((lv + 0.5) / 8.0) ** 2 * 0.42 * dep
            out[64 + d1 * 8 + lv] = int(round(256 * g)) << 16
    for sh in range(8):
        shade = 0.6 + 0.4 * math.sqrt((sh + 0.5) / 8.0)
        for r in range(4):
            dm = 0.7 + 0.3 * (r + 0.5) / 4
            out[96 + sh * 4 + r] = min(256, int(round(256 * shade * dm))) << 16
    return out


def pal_rom():
    out = []
    for p in PALS:
        cols = p['strands'] + p['glow'] + p['base'] + [p['gnd']] * 4
        out += [wrgb(c) for c in cols]
    return out


def shd(mode, tri5):
    """base-pair bar: on flag << 3 | shade (0 .. 7) from the rung pulse's triangle (0 .. 31); mode 1 = Ladder"""
    thr = 12 if mode else 18
    if tri5 < thr:
        return 0
    return 8 | min(7, ((tri5 - thr) * 8) // (32 - thr))


def roma():
    """line-engine / writer ROM: u8 << 20 | INV0 << 11 | sine magnitude (11 bits)"""
    ss, iv, sn = ss_rom(), inv0_rom(), sin_rom()
    return [((ss[k] >> 8) << 20) | (iv[k] << 11) | sn[k] for k in range(256)]


def ct_entries(pal):
    """the 448 shaded colours of one palette: entry = A + (C - A) f / 256 (+ Yadd), A = black or the ground"""
    words = pal_rom()[pal * 16:pal * 16 + 16]
    cols = [((w >> 22) & 1023, (w >> 12) & 1023, (w >> 2) & 1023) for w in words]
    g = wrgb(PALS[pal]['gnd'])
    gnd = ((g >> 22) & 1023, (g >> 12) & 1023, (g >> 2) & 1023)
    fac = fac_rom()
    out = []
    for e in range(448):
        if e < 256:
            slot, fi, A = (e >> 6) & 3, e & 63, (64, 512, 512)
        elif e < 320:
            slot, fi, A = 4 + ((e >> 4) & 3), 64 + (e & 15), gnd
        else:
            slot, fi, A = 8 + ((e - 320) >> 5), 96 + ((e - 320) & 31), (64, 512, 512)
        f, ya = fac[fi] >> 16, fac[fi] & 1023
        C = cols[slot]
        y = min(1023, A[0] + (((C[0] - A[0]) * f) >> 8) + ya)
        u = A[1] + (((C[1] - A[1]) * f) >> 8)
        v = A[2] + (((C[2] - A[2]) * f) >> 8)
        out.append((y, u, v))
    return out


def ct_rom():
    """colour ROM: [colours * 512 + entry]: 0 .. 255 strand tubes (pair, strand, depth, signed profile),
    256 .. 319 glow (pair, strand, depth, level), 320 .. 447 base-pair bars (base, shade, depth)"""
    out = []
    for p in (0, 1):
        out += [word(c) for c in ct_entries(p)] + [0] * 64
    return out


def vhd_table(name, typ, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % ((width + 3) // 4, v & ((1 << width) - 1)) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by helix.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package helix_pkg is",
             vhd_table("C_HX_ROMA", "std_logic_vector", 256, 32, roma()),
             vhd_table("C_HX_CT", "std_logic_vector", 1024, 32, ct_rom()),
             vhd_table("C_HX_SHD", "unsigned", 64, 4, [shd(m, t) for m in (0, 1) for t in range(32)]),
             '    constant C_HX_GND0 : std_logic_vector(31 downto 0) := x"%08X";' % wrgb(PALS[0]['gnd']),
             '    constant C_HX_GND1 : std_logic_vector(31 downto 0) := x"%08X";' % wrgb(PALS[1]['gnd']),
             '    constant C_HX_TINT0 : std_logic_vector(31 downto 0) := x"%08X";' % wrgb(PALS[0]['tint']),
             '    constant C_HX_TINT1 : std_logic_vector(31 downto 0) := x"%08X";' % wrgb(PALS[1]['tint']),
             '    constant C_HX_K : std_logic_vector(31 downto 0) := x"%08X";' % word((64, 512, 512)),
             "end package helix_pkg;", ""]
    with open(os.path.join(HERE, "helix_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
