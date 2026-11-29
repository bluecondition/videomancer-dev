#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
SONOGRAM v0.1.0 - build hook.  Writes sonogram_pkg.vhd next to this file (pure python: the builder runs it with
the system python3).  The integer model (.patchbay_work/rb_sonogram/imodel.py) imports the same tables.

Pitch units: 252 per octave (21 per semitone).  Energies: 0 .. 255 "dB units" (the heat colouriser's input).
Package contents:
  C_SG_PAL   256 x 32  {Y, U, V, 00} heat colouriser wheel (black, indigo, magenta, orange, white, then the cold
                       return arc cyan, blue, navy, black); index = ((energy + rotation) mod 512) / 2
  C_SG_PHI   256 x 16  per step phase phi = (i + 1/2) / 256:  [15:8] kick chirp pitch / 4 (pitch units above the
                       bottom of the screen), [7:0] vibrato (signed) = 127 min(1, 2.5 phi) sin(2 pi 3 phi)
  C_SG_EA    512 x 8   [0 .. 255] slew limiter ease-out round(256 (1 - (1 - u/256)^2)); [256 ..] arc 255 * 4 phi (1 - phi)
  C_SG_LP    512 x 8   [0 .. 255] round(252 log2(1 + m / 256)) (the Linear scale's log converter mantissa);
                       [256 ..] harmonic peak profile drop min(255, round(120 (i / 64)^2))
  C_SG_SEQ   256 x 16  the shift register's power-up contents (steps 0 .. 63: degree in bits 3..0)
Colours are in the hardware convention (U register = Cr, V register = Cb).  Luma is pre-scaled 16/13 for the
shell's 13/16 output scale (capped at 940).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OCT = 252
SCALE = [0, 3, 5, 7, 10, 12, 15, 17, 19, 22, 24, 27, 29, 31, 34, 36]      # minor pentatonic degrees
BASE = [3, 5, 6, 5, 3, 2, 4, 1, 3, 5, 7, 8, 7, 5, 4, 2]                    # the sequencer's first pattern
DRUM = [1, 0, 3, 0, 2, 0, 0, 3, 1, 0, 3, 0, 2, 0, 3, 2]                    # 1 kick, 2 snare, 3 hat
CHQ = [0, 1, 0, 0, 1, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1, 0]                    # chord third: 1 = minor (+3), 0 = major (+4)
KMAX = 15
WHEEL_PTS = [(0, (0, 0, 0)), (34, (12, 0, 40)), (76, (55, 0, 135)), (118, (165, 0, 165)), (156, (240, 30, 90)),
             (188, (255, 105, 0)), (218, (255, 195, 30)), (242, (255, 245, 190)), (256, (255, 255, 255)),
             (290, (170, 255, 250)), (330, (0, 215, 215)), (380, (0, 110, 165)), (430, (25, 35, 150)),
             (480, (10, 5, 55)), (512, (0, 0, 0))]


def h12(x):
    """12-bit step hash (the sequencer's noise source)"""
    x1 = (x ^ 0x5A5) & 0xFFF
    x2 = (x1 + (x1 << 3) + 0x3B) & 0xFFF
    x3 = x2 ^ (x2 >> 5)
    x4 = (x3 + (x3 << 6)) & 0xFFF
    return x4 ^ (x4 >> 4)


def rnd(s):
    h = h12(s & 0xFFF)
    return 1 + (h & 7) + ((h >> 3) & 1)


def degree(s):
    """the sequencer's degree at absolute step s (12 bits): the 16-step pattern with one step re-rolled per bar by
    the noise source; a re-rolled note persists for the next bar too"""
    s &= 0xFFF
    j, b = s & 15, s >> 4
    if j == (h12(b) & 15):
        return rnd(s ^ 0xA5A)
    if j == (h12((b - 1) & 0xFF) & 15):
        return rnd(((s - 16) & 0xFFF) ^ 0xA5A)
    return BASE[j]


def seq_init():
    return [degree(s) for s in range(64)]


def bnd():
    """table index ia (= a + 100) at which the nearest harmonic becomes k + 1, for k = 1 .. 14"""
    out = []
    for k in range(1, KMAX):
        a = math.ceil(OCT * math.log2(k + 0.5))
        out.append(a + 100)
    return out


def first_ia():
    """the first table index of harmonic k (k = 1 .. 15)"""
    return [0, 0] + bnd()


def d0_list():
    """ck(k) - a at harmonic k's first entry (always > 0)"""
    c = ck(); f = first_ia()
    return [0] + [c[k] - (f[k] - 100) for k in range(1, 16)]


def dd0_list(look):
    """|d| x 1 / half-width at harmonic k's first entry"""
    d = d0_list(); iv = invhw(look)
    return [d[k] * iv[k] for k in range(16)]


def ck():
    return [0] + [int(round(OCT * math.log2(k))) for k in range(1, KMAX + 1)]


def invhw(look):
    out = [0]
    for k in range(1, KMAX + 1):
        spc = OCT * math.log2((k + 1) / k)
        hw = min(0.5 * spc, 60.0) if look == 0 else min(0.15 * spc, 14.0)
        out.append(min(255, int(round(16 * 64 / hw))))
    return out


def wheel():
    out = []
    for i in range(512):
        for (a, ca), (b, cb) in zip(WHEEL_PTS[:-1], WHEEL_PTS[1:]):
            if a <= i < b:
                t = (i - a) / (b - a)
                out.append(tuple(ca[j] * (1 - t) + cb[j] * t for j in range(3)))
                break
    return out


def rgb_to_hw10f(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def wrgb(rgb):
    y, u, v = rgb_to_hw10f(rgb)
    y2 = int(round(min(940, max(64, 64 + (y - 64) * 16.0 / 13.0))))
    u2 = int(round(min(1023, max(0, u))))
    v2 = int(round(min(1023, max(0, v))))
    return (y2 << 22) | (u2 << 12) | (v2 << 2)


def pal_rom():
    w = wheel()
    return [wrgb(w[2 * i]) for i in range(256)]


K0 = (0, 0, 0)


def ease_rom():
    return [min(255, int(round(256 * (1 - (1 - u / 256.0) ** 2)))) for u in range(256)]


def phi_rom():
    """[15:8] kick chirp pitch / 4, [7:0] vibrato (signed)"""
    out = []
    for i in range(256):
        p = (i + 0.5) / 256.0
        kick = int(round((0.3 + 2.4 * math.exp(-p / 0.12)) * OCT / 4))
        vib = int(round(127 * min(1.0, 2.5 * p) * math.sin(2 * math.pi * 3 * p)))
        out.append((kick << 8) | (vib & 255))
    return out


def arc_rom():
    return [int(round(255 * 4 * ((i + 0.5) / 256.0) * (1 - (i + 0.5) / 256.0))) for i in range(256)]


def easearc_rom():
    """512 x 8: [0 .. 255] the slew ease, [256 .. 511] the arc"""
    return ease_rom() + arc_rom()


def logprof_rom():
    """512 x 8: [0 .. 255] the log converter mantissa, [256 .. 511] the harmonic profile"""
    return log_rom() + prof_rom()


def log_rom():
    return [int(round(OCT * math.log2(1 + m / 256.0))) for m in range(256)]


def prof_rom():
    return [min(255, int(round(120 * (i / 64.0) ** 2))) for i in range(256)]


def form_rom():
    """formant hump: index = |L - Lf| / 4 (pitch units), value 0 .. 50"""
    return [int(round(50 * math.exp(-((4 * i + 2) / 151.0) ** 2))) for i in range(64)]


def seq_rom():
    s = seq_init()
    return [s[i] if i < 64 else 0 for i in range(256)]


def vhd_fun(name, iw, ow, vals, default=0):
    """a small constant LUT as a case function (no array-constant reads)"""
    t = []
    t.append('    function %s(i : unsigned(%d downto 0)) return unsigned is' % (name, iw - 1))
    t.append('    begin')
    t.append('        case to_integer(i) is')
    for k, v in enumerate(vals):
        t.append('            when %d => return to_unsigned(%d, %d);' % (k, v, ow))
    t.append('            when others => return to_unsigned(%d, %d);' % (default, ow))
    t.append('        end case;')
    t.append('    end function;')
    return '\n'.join(t)


def vhd_arr(name, typ, vals, w, fmt):
    lines = ['    constant %s : %s := (' % (name, typ)]
    body = []
    for i in range(0, len(vals), 8):
        body.append('        ' + ', '.join(fmt(v, w) for v in vals[i:i + 8]))
    lines.append(',\n'.join(body))
    lines.append('    );')
    return '\n'.join(lines)


def hx(v, w):
    return 'x"%0*X"' % (w // 4, v)


def bits(v, w):
    return '"' + format(v, '0%db' % w) + '"'


def main():
    o = []
    o.append('-- Generated by sonogram.py - do not edit.')
    o.append('library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n')
    o.append('package sonogram_pkg is')
    o.append('    type t_sg_w32 is array (0 to 255) of std_logic_vector(31 downto 0);')
    o.append('    type t_sg_w16 is array (0 to 255) of std_logic_vector(15 downto 0);')
    o.append('    type t_sg_w8 is array (0 to 255) of std_logic_vector(7 downto 0);')
    o.append(vhd_arr('C_SG_PAL', 't_sg_w32', pal_rom(), 32, hx))
    o.append(vhd_arr('C_SG_PHI', 't_sg_w16', phi_rom(), 16, hx))
    o.append('    type t_sg_w8x is array (0 to 511) of std_logic_vector(7 downto 0);')
    o.append(vhd_arr('C_SG_EA', 't_sg_w8x', easearc_rom(), 8, hx))
    o.append(vhd_arr('C_SG_LP', 't_sg_w8x', logprof_rom(), 8, hx))
    o.append(vhd_arr('C_SG_SEQ', 't_sg_w16', seq_rom(), 16, hx))
    o.append('    constant C_SG_K : std_logic_vector(31 downto 0) := %s;' % hx(wrgb(K0), 32))
    funs = [('f_sg_sc21', 4, 10, [21 * v for v in SCALE], 0),
            ('f_sg_ck', 4, 10, ck(), 0),
            ('f_sg_bndi', 4, 11, [2047] + bnd() + [2047], 2047),
            ('f_sg_inv', 5, 8, invhw(0) + invhw(1)[:16] if len(invhw(1)) >= 16 else invhw(0) + invhw(1), 0),
            ('f_sg_drum', 4, 2, DRUM, 0),
            ('f_sg_base', 4, 4, BASE, 0),
            ('f_sg_k50', 4, 10, [50 * k for k in range(16)], 0),
            ('f_sg_d0', 4, 9, d0_list(), 0),
            ('f_sg_dd0', 5, 16, dd0_list(0) + dd0_list(1), 0),
            ('f_sg_chq', 4, 1, CHQ, 0),
            ('f_sg_form', 6, 6, form_rom(), 0)]
    for f in funs:
        o.append('    function %s(i : unsigned(%d downto 0)) return unsigned;' % (f[0], f[1] - 1))
    o.append('end package sonogram_pkg;')
    o.append('')
    o.append('package body sonogram_pkg is')
    for f in funs:
        o.append(vhd_fun(*f))
    o.append('end package body sonogram_pkg;')
    with open(os.path.join(HERE, 'sonogram_pkg.vhd'), 'w') as f:
        f.write('\n'.join(o) + '\n')


if __name__ == '__main__':
    main()
    print('BND', bnd()); print('CK', ck()); print('INVH', invhw(0)); print('INVL', invhw(1))
    print('SCALE21', [21 * s for s in SCALE])
