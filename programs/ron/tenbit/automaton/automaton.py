#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
AUTOMATON v0.1.1 - build hook.  Writes automaton_pkg.vhd next to this file (pure python; the builder runs it with
the system python3).  The integer model (.tenbit_work/rb_automaton/imodel.py) imports the same tables.

Package contents:
  C_AU_RULE  4096 x 2   the rule tables: address mode (3) & rule (3) & l (2) & c (2) & r (2), data = next state
  C_AU_PAL   128 x 32   palettes {Y, U, V, 00}: palette (S10) x 64 + colour state x 16 + age index
  C_AU_EXP2  256 x 16   2^(i / 256) in Q15 (32768 .. 65447)
  C_AU_P25   64 x 8     (i / 63)^2.5 in Q8 (P12 seed-count curve; linearly interpolated in the sequencer)
Colours are in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 for the shell's
13/16 output scale.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------- rule families
def tab(f):
    return [f(l, c, r) & 3 for l in range(4) for c in range(4) for r in range(4)]


def elem(n):
    return tab(lambda l, c, r: (n >> ((l > 0) * 4 + (c > 0) * 2 + (r > 0))) & 1)


def elemL(n):
    """elementary rule n with lineage colours: a live result keeps the centre's colour, else the live parent's;
    two live parents of one colour pass it on, two different colours make the third"""
    t = elem(n)

    def f(l, c, r):
        if t[l * 16 + c * 4 + r] == 0:
            return 0
        if c > 0:
            return c
        if l > 0 and r > 0:
            return l if l == r else 6 - l - r
        if l > 0:
            return l
        if r > 0:
            return r
        return 1
    return tab(f)


def tot3(code):
    d = [(code // 3 ** k) % 3 for k in range(7)]
    return tab(lambda l, c, r: d[min(l, 2) + min(c, 2) + min(r, 2)])


def cyclic(k, nb='lr', thr=1):
    def f(l, c, r):
        cc = min(c, k - 1)
        n = (cc + 1) % k
        ns = ([min(l, k - 1)] if 'l' in nb else []) + ([min(r, k - 1)] if 'r' in nb else []) + ([cc] if 'c' in nb else [])
        return n if sum(1 for v in ns if v == n) >= thr else cc
    return tab(f)


def gh(k=4, thr=1):
    def f(l, c, r):
        if c == 0:
            return 1 if ((l == 1) + (r == 1)) >= thr else 0
        return (c + 1) % k if c < k else 0
    return tab(f)


def rev(n):
    """second-order rule nR as a 4-state first-order table: state = cur + 2 prev"""
    def f(l, c, r):
        lc, cc, rc, cp = l & 1, c & 1, r & 1, c >> 1
        nc = ((n >> (lc * 4 + cc * 2 + rc)) & 1) ^ cp
        return nc + 2 * cc
    return tab(f)


def pascal(k, w=(1, 0, 1)):
    return tab(lambda l, c, r: (w[0] * (l % k) + w[1] * (c % k) + w[2] * (r % k)) % k)


def perc(kind):
    def f(l, c, r):
        a = (l > 0) + (r > 0)
        if kind == 'dead':
            return 0
        if a == 0:
            return 0
        if a == 2:
            return l if l == r else 6 - l - r
        return l if l > 0 else r
    return tab(f)


def traffic2(mode):
    """4-state traffic: 1 = right-mover, 2 = left-mover, 3 = both / jam"""
    def f(l, c, r):
        inr = (l & 1) == 1
        inl = (r & 2) == 2
        if mode == 0:     # ballistic, both species pass through each other
            return (1 if inr else 0) + (2 if inl else 0)
        if mode == 1:     # collisions rest one generation as 3, then free
            if inr and inl:
                return 3
            if c == 3:
                return 0
            return (1 if inr else 0) + (2 if inl else 0)
        v = 0             # 184-like exclusion: a mover waits while the cell ahead is occupied
        if (c & 1) and r != 0:
            v |= 1
        if inr and c == 0:
            v |= 1
        if (c & 2) and l != 0:
            v |= 2
        if inl and c == 0:
            v |= 2
        return v
    return tab(f)


MODES = ['Elementary', 'Totalistic', 'Cyclic', 'Reversible', 'Percolate', 'Traffic', 'Pascal', 'Alloy']
# per mode: the eight tables (tame -> wild) and the constants the RTL carries per mode:
#   tk   seed re-fire period: 8 = once per renewal epoch, k < 8 = every 2^k generations
#   sk   seed state: 0 = 1 2 3 1 by (rank + fire count) & 3 (each renewal a new colour), 1 = 1 + (fire count & 1),
#        2 = fire count & 3, 3 = 1
#   lin  K2 is a continuous probability (no plateaus)
#   alloy  two neighbouring tables in diagonal bands of 32 cells
#   bases  per rule, the minimum seed count at P12 0 %: N >> base (0 = one seed, where its cone fills the frame)
#   dmap state -> colour state
FAMILIES = [
    dict(tabs=[elemL(n) for n in [182, 126, 90, 18, 150, 54, 110, 30]], tk=8, sk=0, bases=[0, 6, 5, 5, 0, 0, 3, 0]),
    dict(tabs=[tot3(n) for n in [1635, 2159, 1676, 237, 1365, 2049, 1020, 777]], tk=8, sk=1, bases=[0, 0, 0, 2, 0, 0, 2, 2]),
    dict(tabs=[cyclic(4, 'lr'), cyclic(3, 'lr'), cyclic(4, 'lcr'), cyclic(3, 'lcr'), cyclic(4, 'l'), cyclic(5, 'lr'),
               cyclic(5, 'lcr'), cyclic(5, 'l')], tk=5, sk=2, bases=[6, 5, 3, 5, 3, 3, 3, 3]),
    dict(tabs=[rev(n) for n in [150, 105, 106, 30, 214, 62, 110, 73]], tk=8, sk=3, dmap=[0, 1, 1, 3], bases=[0, 0, 2, 0, 0, 0, 3, 0]),
    dict(tabs=[perc('dead'), perc('or')] + [perc('or')] * 6, tk=6, sk=0, lin=True, bases=[5] * 8),
    dict(tabs=[elem(184), traffic2(2), traffic2(1), traffic2(0), elem(226), traffic2(2), traffic2(1), elem(184)], tk=3, sk=1,
         bases=[4] * 8),
    dict(tabs=[pascal(4), pascal(3), pascal(2), pascal(4, (1, 2, 1)), pascal(4, (1, 1, 1)), pascal(4, (1, 3, 1)),
               pascal(3, (1, 1, 2)), pascal(4, (3, 1, 3))], tk=8, sk=0, bases=[6, 2, 2, 2, 2, 0, 2, 0]),
    dict(tabs=[elemL(n) for n in [150, 90, 30, 110, 54, 18, 126, 73]], tk=8, sk=0, alloy=True, bases=[0, 0, 0, 2, 0, 0, 0, 0]),
]


def rule_rom():
    rom = []
    for f in FAMILIES:
        assert len(f['tabs']) == 8
        for t in f['tabs']:
            assert len(t) == 64
            rom += t
    return rom


def dmap(m):
    return FAMILIES[m].get('dmap', [0, 1, 2, 3])


# ---------------------------------------------------------------- palettes
def mix(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(3))


def rgb_to_hw10f(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def prescale(yuv):
    y, u, v = yuv
    y2 = 64 + (y - 64) * 16.0 / 13.0
    return (int(round(min(940, max(64, y2)))), int(round(min(1023, max(0, u)))), int(round(min(1023, max(0, v)))))


def word(yuv):
    y, u, v = yuv
    return (y << 22) | (u << 12) | (v << 2)


SIGNAL = dict(ground=(12, 16, 40), after=(36, 52, 118), cols=[(255, 150, 30), (30, 200, 255), (255, 40, 150)],
              hot=(240, 230, 200))
LITHO = dict(paper=(214, 206, 186), ghost=(150, 162, 188), cols=[(20, 110, 190), (225, 60, 70), (70, 40, 90)])


def palette_rgb(pal):
    """[colour state][age index] -> RGB as displayed.  age index 0 = just changed, 15 = settled"""
    P = [[None] * 16 for _ in range(4)]
    for a in range(16):
        e = (a / 15.0) ** 0.7
        if pal == 0:
            P[0][a] = mix(SIGNAL['after'], SIGNAL['ground'], e)
            for s in range(3):
                P[s + 1][a] = mix(SIGNAL['cols'][s], SIGNAL['hot'], e * 0.6)
        else:
            P[0][a] = mix(LITHO['ghost'], LITHO['paper'], e)
            for s in range(3):
                c = LITHO['cols'][s]
                P[s + 1][a] = mix(c, tuple(x * 0.55 for x in c), e)
    return P


def pal_rom():
    rom = []
    for pal in range(2):
        P = palette_rgb(pal)
        for s in range(4):
            for a in range(16):
                rom.append(word(prescale(rgb_to_hw10f(P[s][a]))))
    return rom


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


def p25_rom():
    return [int(round(255 * (i / 63.0) ** 2.5)) for i in range(64)]


BLACK = word((64, 512, 512))


def base_rom():
    """per (mode, rule) the minimum seed count's shift: 0 = none (one seed), else N >> code"""
    out = []
    for f in FAMILIES:
        out += [f['bases'][r] for r in range(8)]
    return out


def write_pkg():
    L = []
    L.append('-- Generated by automaton.py -- do not edit.')
    L.append('library ieee;\nuse ieee.std_logic_1164.all;\n')
    L.append('package automaton_pkg is')
    L.append('    type t_au_rule is array (0 to 4095) of std_logic_vector(1 downto 0);')
    L.append('    type t_au_pal is array (0 to 255) of std_logic_vector(31 downto 0);')
    L.append('    type t_au_exp is array (0 to 255) of std_logic_vector(15 downto 0);')
    L.append('    type t_au_p25 is array (0 to 63) of std_logic_vector(7 downto 0);')
    L.append('    type t_au_base is array (0 to 63) of integer range 0 to 7;')
    rr = rule_rom()
    L.append('    constant C_AU_RULE : t_au_rule := (')
    L.append(',\n'.join('        ' + ', '.join('"%s"' % format(v, '02b') for v in rr[i:i + 16]) for i in range(0, 4096, 16)) + ');')
    pr = pal_rom() + [BLACK] * 128
    L.append('    constant C_AU_PAL : t_au_pal := (')
    L.append(',\n'.join('        ' + ', '.join('x"%08X"' % v for v in pr[i:i + 8]) for i in range(0, 256, 8)) + ');')
    er = exp2_rom()
    L.append('    constant C_AU_EXP2 : t_au_exp := (')
    L.append(',\n'.join('        ' + ', '.join('x"%04X"' % v for v in er[i:i + 12]) for i in range(0, 256, 12)) + ');')
    p25 = p25_rom()
    L.append('    constant C_AU_P25 : t_au_p25 := (')
    L.append(',\n'.join('        ' + ', '.join('x"%02X"' % v for v in p25[i:i + 16]) for i in range(0, 64, 16)) + ');')
    br = base_rom()
    L.append('    constant C_AU_BASE : t_au_base := (' + ', '.join(str(v) for v in br) + ');')
    L.append('end package automaton_pkg;')
    open(os.path.join(HERE, 'automaton_pkg.vhd'), 'w').write('\n'.join(L) + '\n')


if __name__ == '__main__':
    write_pkg()
