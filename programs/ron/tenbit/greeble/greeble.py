#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
GREEBLE v0.1.0 - build hook.  Writes greeble_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  The integer model (.tenbit_work/rb_greeble/imodel.py) imports the same tables.

Package contents:
  C_GB_RCP   256 x 32   reciprocal of the normalised depth coordinate: m = 1 + i/256:
                        [31:14] R = 2^18/m (18 b), [13:4] slope R(i) - R(i+1) (10 b), [3:0] 16 log2(m + 1/512)
  C_GB_EXP   256 x 16   2^15 * 2^(i/256) (the lens: 1/f without a divide)
  C_GB_PAL   512 x 32   the scalar palettes {Y, U, V, 00}: Hull 0 .. 255, Reactor 256 .. 511
                        (0 = black .. 204 = the brightest plate .. 224 haze .. 255 warm white)
  C_GB_LIT   128 x 32   the additive light colour {dY, dU, dV} (signed 10 b each): palette x 64 + core x 16 + e
  C_GB_XS .. C_GB_OYS   per-mode constants indexed by the timing ID (registers_in(8)), see mode_consts
Colours are in the hardware convention (U register = Cr, V register = Cb).  Luma is pre-scaled 16/13 for the shell's
13/16 output scale (capped at 940).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# plate ramps (dark -> bright) over I = 0 .. 204, then haze (I = 224) and warm white (I = 255)
HULL = dict(plate=[(6, 8, 13), (30, 37, 50), (68, 79, 98), (116, 128, 148), (180, 190, 206)],
            haze=(176, 194, 218), glow=(255, 242, 220),
            light=(255, 168, 40), core=(255, 236, 190))
REACTOR = dict(plate=[(10, 4, 3), (38, 16, 11), (76, 34, 21), (120, 60, 36), (176, 104, 66)],
               haze=(255, 146, 72), glow=(255, 236, 204),
               light=(40, 230, 255), core=(235, 255, 255))
PALS = [HULL, REACTOR]
IPMAX = 204          # the brightest plate
IHZ = 224            # haze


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


def lerp3(a, b, f):
    return tuple(a[k] + (b[k] - a[k]) * f for k in range(3))


def pal_rgb(p, i):
    P = PALS[p]
    if i <= IPMAX:
        x = i / float(IPMAX) * (len(P['plate']) - 1)
        k = min(int(math.floor(x)), len(P['plate']) - 2)
        return lerp3(P['plate'][k], P['plate'][k + 1], x - k)
    if i <= IHZ:
        return lerp3(P['plate'][-1], P['haze'], (i - IPMAX) / float(IHZ - IPMAX))
    return lerp3(P['haze'], P['glow'], (i - IHZ) / float(255 - IHZ))


def pal_rom():
    return [word(prescale(rgb_to_hw10f(pal_rgb(p, i)))) for p in (0, 1) for i in range(256)]


def s10(v):
    v = int(round(v))
    v = max(-512, min(511, v))
    return v & 1023


def lit_rom():
    """additive emission, palette x 64 + core level c (0 .. 3) x 16 + e: c = 0 is e / 15 of the light colour (x 0.85);
    a core pixel shows k / 15 of the core colour, k = min(e, 4 c + 2) (the core fades in with the panel's size)"""
    out = []
    for p in (0, 1):
        P = PALS[p]
        for c4 in range(4):
            for e in range(16):
                k = min(e, 4 * c4 + 2) if c4 else 0
                if k > 0:
                    col = tuple(x * k / 15.0 for x in P['core'])
                else:
                    col = tuple(0.85 * x * e / 15.0 for x in P['light'])
                y, u, v = rgb_to_hw10f(col)
                dy = (y - 64) * 16.0 / 13.0
                out.append((s10(dy) << 22) | (s10(u - 512) << 12) | (s10(v - 512) << 2))
    return out


def rcp_rom():
    out = []
    for i in range(256):
        m = 1.0 + i / 256.0
        r = min((1 << 18) - 1, int(round((1 << 18) / m)))
        r1 = int(round((1 << 18) / (1.0 + (i + 1) / 256.0)))
        sl = min(1023, r - r1) if i < 255 else min(1023, r - (1 << 17))
        lg = min(15, int(round(16 * math.log2(m + 1.0 / 512))))
        out.append((r << 14) | (sl << 4) | lg)
    return out


def exp_rom():
    return [int(round((1 << 15) * 2.0 ** (i / 256.0))) & 0xFFFF for i in range(256)]


def mode_class(tid):
    """(name, xs half px per pixel, ys Q.8 virtual lines per field line, sd, interlaced)"""
    if tid == 0:
        return '480i', 4, 1138, True, True
    if tid == 4:
        return '480p', 4, 576, True, False
    if tid == 8:
        return '576i', 4, 960, True, True
    if tid == 12:
        return '576p', 4, 480, True, False
    if tid in (5, 6, 14):
        return '720p', 3, 384, False, False
    if tid in (1, 2, 10):
        return '1080i', 2, 512, False, True
    return '1080p', 2, 256, False, False


LINES = {'480i': 240, '480p': 480, '576i': 288, '576p': 576, '720p': 720, '1080i': 540, '1080p': 1080}
VSHM = {'480i': 2, '576i': 2, '480p': 3, '576p': 3, '720p': 3, '1080i': 3, '1080p': 4}


def mode_consts(tid):
    nm, xs, ys, sd, il = mode_class(tid)
    width = 720 if sd else (1280 if nm == '720p' else 1920)
    stp = max(xs * 128, ys)                          # the coarser of the pixel / field-line step (Q.8 virtual px)
    lnq = int(round(16 * math.log2(3.0 * stp / 256.0)))
    ws = max(16, int(round(stp / 256.0 * 8 * 1.6)))  # seam width, Q.3 virtual px (>= 1.6 rows / pixels)
    return dict(
        XS=xs, YS=ys, SD=1 if sd else 0,
        X0Q=(-2880 if sd else -3840) + xs,          # the first pixel's centre, quarter virtual px
        Y0Q=-2160 + ys // 128,                       # the first line's centre, quarter virtual px
        LNQ=lnq,                                     # 16 log2 (the Nyquist fade's 3-step threshold)
        WS=ws,
        WSV=min(56, max(ws, int(round(2.2 * ys / 32)))),   # the v-side seam (horizontal on the planes): >= 2.2 rows
        WBV=min(48, ys // 16),                       # the v-side bevel: >= 2 rows
        VSH=VSHM[nm],                                # camera: vertical slew 1 / 2^VSH per line
        RCM=int(round((1 << 24) / ((width // 8) * LINES[nm]))),   # camera mean: 2^24 / cells per field
        OXS=13 * xs,                                 # Osc band: phase per pixel
        OYS=(15 * ys) >> 8,                          # Osc band: phase per line
    )


MROM_KEYS = ["XS", "YS", "SD", "X0Q", "Y0Q", "LNQ", "WS"]


def mrom():
    out = []
    for t in range(16):
        mc = mode_consts(t)
        for j in range(16):
            out.append((mc[MROM_KEYS[j]] & 0xFFFFFFFF) if j < len(MROM_KEYS) else 0)
    return out


def vhd_marr(name, key):
    vals = [mode_consts(t)[key] for t in range(16)]
    return "    constant %s : t_gb_m16 := (%s);" % (name, ", ".join(str(v) for v in vals))


def vhd_table(name, depth, width, vals):
    lines = ["    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (name.lower(), depth - 1, width - 1),
             "    constant %s : t_%s := (" % (name, name.lower())]
    items = ['x"%0*X"' % ((width + 3) // 4, v & ((1 << width) - 1)) for v in vals]
    for i in range(0, len(items), 12):
        lines.append("        " + ", ".join(items[i:i + 12]) + ("," if i + 12 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by greeble.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package greeble_pkg is",
             vhd_table("C_GB_RCP", 256, 32, rcp_rom()),
             vhd_table("C_GB_EXP", 256, 16, exp_rom()),
             vhd_table("C_GB_PAL", 512, 32, pal_rom()),
             vhd_table("C_GB_LIT", 128, 32, lit_rom()),
             "    type t_gb_m16 is array (0 to 15) of integer;",
             vhd_marr("C_GB_XS", "XS"), vhd_marr("C_GB_YS", "YS"), vhd_marr("C_GB_SD", "SD"),
             vhd_marr("C_GB_X0Q", "X0Q"), vhd_marr("C_GB_Y0Q", "Y0Q"), vhd_marr("C_GB_LNQ", "LNQ"),
             vhd_marr("C_GB_WS", "WS"), vhd_marr("C_GB_WSV", "WSV"), vhd_marr("C_GB_WBV", "WBV"), vhd_marr("C_GB_VSH", "VSH"), vhd_marr("C_GB_RCM", "RCM"),
             vhd_marr("C_GB_OXS", "OXS"), vhd_marr("C_GB_OYS", "OYS"),
             "end package greeble_pkg;", ""]
    with open(os.path.join(HERE, "greeble_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
