#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
WISP v0.1.0 (Acetate) - build hook.  Writes wisp_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  The integer model (.acetate_work/rb_wisp/imodel.py) imports this file: FE below is the bit-exact
emulator of the field engine (wisp.vhd [C]), so the model and the RTL run one program.

THE PICTURE.  Smoke in coloured light.  Each plume is a sheet seen edge-on, drawn as N STRANDS (lines of constant
place w on the sheet); the film between neighbouring strands has density mass / gap, capped, so where the sheet is
stretched it is faint, where it is squeezed it is bright, and where it doubles over the layers add.  Four plumes on
the right half (the centre one crosses the centre line), the left half the mirror image (Soliton's folded cells).

  on a row (h = how far up the plume, 0 at the source):
    wid   = halfw x kw(K2) x F(h)            F = 0.55 + 1.9 h^1.3
    grow  = (0.10 + 0.90 smoothstep((h - onset) / (1 - onset))) x amp(P12)
    sway  = h^1.4 x (SW(K3) sin(2 pi 1.1 h + sd_k + 0.35 t) + 150 sw)
    x_j   = x0 + sway + w_j + sum_c 0.8 AMP_c grow sin(P_c + 2 pi KY_c h + 2 pi w_j / LAM_c),  w_j = wl_j wid
    strip j..j+1: d = min(G 0.4343 mass_j fade(h) / gap, DMAX) x m_k (the K1 fade), a film word d x colour

THE FIELD ENGINE (FE).  A small multi-cycle scalar machine: 256 x 16 register file (two block-RAM copies, the
constants are its initial values), a 256 x 32 program ROM, a 512 x 16 table ROM, an iterative radix-4 multiplier, a
serial divider.  Per field (the vblank zone) it runs FIELD (knobs, glides, the camera, the clocks, the per-field
constants), falling into ROW for row 0; at every line-engine kick it runs ROW for the next row.  Results go to the
row RAM (registers 0xC0 .. 0xFF also write it): the row area (two banks by row parity) and the field area.
  instruction [31:28] op  [27:20] d  [19:12] a  [11:4] b  [3:0] s
  0 ADD  d = a + b          1 SUB  d = a - b              (16-bit wrap)
  2 MUL  d = (a x b) >> (8 + s), signed                   3 MULU  the same unsigned
  4 MIN  5 MAX  (signed)    6 TAB  d = T[(a >> s) + b]    7 TABI  T0 + ((T1 - T0) x frac) >> s (frac = a mod 2^s)
  8 DIV  d = min(65535, (a << s) / b)   9 IN  d = port[a]   10 SHL  d = a << s   11 SHR  d = a >> s (arithmetic)
  12 BR   if cond(a): pc = b + 256 (d & 1)   cond s: 0 a < 0, 1 a == 0, 2 a >= 0, 3 a != 0, 4 always
  13 WAIT halt (done)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
M16 = 0xFFFF


def s16(v):
    v &= M16
    return v - 0x10000 if v & 0x8000 else v


def sx(v, n):
    v &= (1 << n) - 1
    return v - (1 << n) if v >> (n - 1) else v


# --------------------------------------------------------------------------------------------------------------
# the picture's constants
# --------------------------------------------------------------------------------------------------------------
SCALE = 200                       # cell density units a decade: the sums wrap at 5.12 decades (the pixel path's
                                  # exp table matches; 256 wrapped a few cells a second at P12 100 % + Width max)
GAIN_L, GAIN_G = 0.55, 0.62       # film gain (Light, Gel)
DMAX = 0.75                       # the strip's density cap (decades)
FLOOR = 0.15                      # Light: film colour = FLOOR + (1 - FLOOR) colour
GEL_K = 0.85                      # Gel: the film takes 0.85 colour away
MASSEXP = 0.5                     # the sheet's mass x kw^MASSEXP (K2 Width)
# waves: LAM_0 / LAM_c = R_C (shift-add ratios: the line engine expands one phase step), AMP px, KY turns over the
# height, SP rad per second (the page: (620, 260, 120, 60) px)
R_C = (1.0, 2.375, 5.125, 10.25)
LAM0 = 620.0
LAM = tuple(LAM0 / r for r in R_C)
AMP = (230.0, 96.0, 40.0, 14.0)
KY = (1.4, 2.5, 4.1, 6.0)
SP = (1.0, 1.7, 2.4, 3.1)
# plumes (the right half): x0 px, half-width px, the sway's seed (rad), the waves' phases (numpy default_rng(seed)
# uniform(0, 6.28), the page model's draw, as constants: this hook runs without numpy)
X0 = (0.0, 330.0, 640.0, 900.0)
HALFW = (95.0, 80.0, 95.0, 70.0)
SEED = (3, 9, 5, 11)
PH = ((0.537876769661961, 3.6559775864842297, 3.008442152324438, 0.7138602851064134),
      (5.4651650009321315, 4.882914040738723, 5.403272116868516, 2.7459174408133147),
      (5.055418361120988, 1.7948326669535293, 2.565211730037592, 6.274826002608648),
      (0.8074208733905737, 0.18016697257581177, 0.44224121824835616, 3.905428962761284))
SWAY_KY = 1.1                     # the sway's turns over the height
SWAY_W = 0.35                     # rad per second
SW_MAX = 340.0                    # K3 Sway: 0 .. 340 px
CAM_PX = 150.0                    # the camera's lean: 150 px x sw x h^1.4

# colour sets at four positions (the centre plume first): K4.  Set 0 is the page's hero ("Incense": amber,
# magenta, teal, blue); it displaces round 19's Neon.
SETS = [
    ('Incense', [(1.00, 0.66, 0.16), (0.98, 0.26, 0.62), (0.12, 0.86, 0.80), (0.24, 0.48, 1.00)]),
]
_R19 = [   # round 19's sets (Soliton's PALS), sampled at 0, 1/3, 2/3, 1
    ('Dusk', [(0.0, (1.00, 0.84, 0.30)), (0.25, (0.99, 0.58, 0.34)), (0.5, (0.95, 0.40, 0.58)),
              (0.75, (0.64, 0.46, 0.92)), (1.0, (0.36, 0.62, 0.98))]),
    ('Garden', [(0.0, (0.95, 0.40, 0.56)), (0.25, (0.99, 0.58, 0.32)), (0.5, (0.99, 0.86, 0.30)),
                (0.75, (0.48, 0.80, 0.42)), (1.0, (0.26, 0.68, 0.82))]),
    ('Ember', [(0.0, (1.00, 0.90, 0.40)), (0.35, (0.99, 0.60, 0.22)), (0.7, (0.90, 0.26, 0.26)),
               (1.0, (0.58, 0.18, 0.46))]),
    ('Ice', [(0.0, (0.55, 0.95, 0.92)), (0.4, (0.40, 0.70, 0.98)), (0.75, (0.52, 0.46, 0.95)),
             (1.0, (0.85, 0.50, 0.92))]),
    ('Prism', [(0.0, (0.98, 0.30, 0.36)), (0.2, (1.00, 0.62, 0.22)), (0.4, (0.98, 0.90, 0.30)),
               (0.6, (0.36, 0.84, 0.48)), (0.8, (0.28, 0.62, 0.98)), (1.0, (0.66, 0.40, 0.95))]),
]


def _ramp(st, t):
    for (t0, c0), (t1, c1) in zip(st, st[1:]):
        if t <= t1 + 1e-9:
            f = (t - t0) / (t1 - t0)
            return tuple(a + (b - a) * f for a, b in zip(c0, c1))
    return st[-1][1]


for _n, _st in _R19:
    SETS.append((_n, [_ramp(_st, i / 3.0) for i in range(4)]))
SETN = [n for n, _ in SETS]

# timing classes (Soliton's): 0 1080p, 1 1080i, 2 720p, 3 480i, 4 576i, 5 480p, 6 576p
TCLASS = [3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0]
FIELD_HZ = [59.94, 50.0, 59.94, 24.0, 59.94, 50.0, 59.94, 30.0, 50.0, 23.976, 60.0, 25.0, 50.0, 29.97, 60.0, 60.0]
TF_US = [int(round(1e6 / f)) for f in FIELD_HZ]
XS = [1.0, 1.0, 2 / 3, 0.5, 0.5, 0.5, 0.5]                 # real px per virtual px
NSTR = [96, 96, 72, 40, 40, 40, 40]                        # strands a plume
NAB = {96: (5, 4), 72: (5, 2), 40: (4, 2)}                 # (N - 1) / 2 = 2^a + 2^b - 1/2
HDEF = [1080, 540, 720, 240, 288, 480, 576]                # rows a field before the first measure
X0F = [1.0, 1.0, 1.0, 0.75, 0.75, 0.75, 0.75]              # SD: the plumes closer together
for _n in NSTR:
    _a, _b = NAB[_n]
    assert (1 << _a) + (1 << _b) - 0.5 == (_n - 1) / 2.0

# K-tables (33 entries over the Q5 knob, interpolated): K2 width factor (two exponentials through 1.0 at 512)
def kw_of(k):
    return 0.35 * (1 / 0.35) ** (k / 512.0) if k <= 512 else 1.6 ** ((k - 512) / 511.0)


RATE0 = 0.5                       # K5's 1 x = half the page model's rate (strip.png at the model's rate was busy)


def rk_of(k):                     # K5 Rise: 0.2 .. 1 (512) .. 4 (x RATE0)
    return 0.2 * 5.0 ** (k / 512.0) if k <= 512 else 4.0 ** ((k - 512) / 511.0)


# --------------------------------------------------------------------------------------------------------------
# line-engine tables (the strand loop)
# --------------------------------------------------------------------------------------------------------------
def sinq_table():
    """Quarter sine, 512 words {T (12 bits) << 4 | delta (4 bits)}: T[i] = 4095 sin(pi/2 (4 i + 0.5) / 2048)."""
    T = [int(round(4095 * math.sin(math.pi / 2 * (4 * i + 0.5) / 2048))) for i in range(513)]
    out = []
    for i in range(512):
        d = T[i + 1] - T[i]
        assert 0 <= d < 16 and 0 <= T[i] < 4096
        out.append((T[i] << 4) | d)
    return out


SINQ = sinq_table()


def sin_le(th):
    """The strand loop's sine of a Q21 phase: Q12 signed (+-4095).  Quadrant from bits 20:19, 11 bits 18:8 (a
    9-bit index and a 2-bit fraction), mirrored by the one's complement in the odd quadrants."""
    q = (th >> 19) & 3
    p = (th >> 8) & 2047
    if q & 1:
        p = 2047 - p
    w = SINQ[p >> 2]
    t, d = w >> 4, w & 15
    s = t + ((d * (p & 3) + 2) >> 2)
    return -s if q & 2 else s


LDMAX = int(round(64 * math.log2(DMAX * SCALE)))          # the cap, Q6 log2 of counts
I0 = 511 - LDMAX                                          # EXP index offset
EXP8 = [min(255, int(round(2.0 ** ((i - I0) / 64.0)))) for i in range(512)]
LOGM = [int(round(64 * math.log2(1 + m / 64.0))) for m in range(64)]
GLOG = [int(round(64 * math.log2(SCALE * 0.4343 * g))) for g in (GAIN_G, GAIN_L)]   # the gain (Gel, Light), Q6
LWH = [int(round(64 * math.log2(hw))) for hw in HALFW]                             # the plumes' half-widths, Q6
assert max(LOGM) < 64


def prof(wl):
    return 0.55 + 0.45 * (1 - (1 - wl * wl) ** 0.35)


def lprof_table(n):
    """strand j = 1 .. N - 1: -64 log2 of strip (j - 1)'s mean profile (a magnitude); entry 0 unused."""
    wl = [-1 + 2.0 * j / (n - 1) for j in range(n)]
    out = [0]
    for j in range(1, n):
        p = 0.5 * (prof(wl[j - 1]) + prof(wl[j]))
        out.append(int(round(-64 * math.log2(p))))
    return out


LPROF = {n: lprof_table(n) for n in (96, 72, 40)}
LPBASE = {96: 0, 72: 96, 40: 168}                          # in the strand ROM (512 x 8)
LOGMBASE = 256                                             # 64-aligned: the address is the base | m
LCOLBASE = 320                                             # 6 sets x 2 (Gel, Light) x 4 plumes x 3 channels = 144


def lcol(setn, light, k, ch):
    c = SETS[setn][1][k][ch]
    v = FLOOR + (1 - FLOOR) * c if light else 1 - GEL_K * c
    return int(round(-64 * math.log2(v)))                  # a magnitude


def strand_rom():
    r = [0] * 512
    for n, base in LPBASE.items():
        for j, v in enumerate(LPROF[n]):
            assert 0 <= v < 256
            r[base + j] = v
    for m, v in enumerate(LOGM):
        r[LOGMBASE + m] = v
    for s in range(6):
        for lt in range(2):
            for k in range(4):
                for ch in range(3):
                    v = lcol(s, lt, k, ch)
                    assert 0 <= v < 256
                    r[LCOLBASE + s * 24 + lt * 12 + k * 3 + ch] = v
    return r


SROM = strand_rom()

# pixel path: transmittance 1023 x 10^(-2 i / SCALE) over the cell density's top 8 bits (d < 512); the Gel paper
PIX_EXP = [int(round(1023 * 10 ** (-2.0 * i / SCALE))) for i in range(256)]
GEL_PAPER = [int(round(-math.log10(v) * SCALE)) for v in (0.975, 0.965, 0.94)]


# --------------------------------------------------------------------------------------------------------------
# FE table ROM (512 x 16)
# --------------------------------------------------------------------------------------------------------------
TT = {}


def _ftables():
    t = []

    def add(name, vals):
        TT[name] = len(t)
        t.extend(int(v) & M16 for v in vals)
    q12 = lambda v: int(round(4096 * v))
    hs = [i / 64.0 for i in range(65)]
    add('F', [q12(0.55 + 1.9 * h ** 1.3) for h in hs])
    add('H14', [q12(h ** 1.4) for h in hs])
    add('LF', [int(round(64 * math.log2(0.55 + 0.45 * (1 - 0.6 * h)))) for h in hs])

    def grow(u):
        e = min(max(u, 0.0), 1.0)
        return 0.10 + 0.90 * e * e * (3 - 2 * e)
    add('GROW', [q12(grow(i / 64.0)) for i in range(65)])
    add('SIN', [q12(math.sin(2 * math.pi * i / 64.0)) for i in range(65)])
    ks = [32 * i for i in range(33)]
    add('KW', [q12(kw_of(k)) for k in ks])
    add('LKW', [int(round(64 * MASSEXP * math.log2(kw_of(k)))) for k in ks])
    add('RK', [q12(RATE0 * rk_of(k)) for k in ks])
    # per class (8 entries each, entry 7 unused); the plumes' own factors are register constants
    cls = range(7)

    def addc(name, f):
        add(name, [int(round(f(c))) for c in cls] + [0])
    addc('XSQ8', lambda c: 256 * XS[c])                                   # real px per virtual px, Q8
    addc('HDEF', lambda c: HDEF[c])
    addc('DKC', lambda c: 2.0 / ((NSTR[c] - 1) * LAM0) * 2 ** 29)          # x halfw >> 8 = DK0 at kw F 1, Q21
    addc('EC', lambda c: 2.0 * XS[c] / (NSTR[c] - 1) * 2 ** 20)           # x halfw >> 8 = dw at kw F 1, Q12 px
    addc('X0G', lambda c: XS[c] * X0F[c] * 16 * 256)                      # x x0 >> 8 = Q4 real px
    addc('LWC', lambda c: 64 * math.log2(2.0 / (NSTR[c] - 1) * XS[c] * 4))  # LA's class part (gap in quarter px)
    assert len(t) <= 512, len(t)
    t += [0] * (512 - len(t))
    return t


FTAB = _ftables()


# --------------------------------------------------------------------------------------------------------------
# the FE assembler
# --------------------------------------------------------------------------------------------------------------
OPS = dict(ADD=0, SUB=1, MUL=2, MULU=3, MIN=4, MAX=5, TAB=6, TABI=7, DIV=8, IN=9, SHL=10, SHR=11, BR=12, WAIT=13)
COND = dict(LT=0, EQ=1, GE=2, NE=3, AL=4)
# the shift amounts wisp.vhd implements, by op (no barrels: a case of slices)
SHIFTS = {2: (0, 2, 4, 6, 8), 3: (0, 2, 4, 6, 8), 6: (0, 8, 10), 7: (8, 10), 8: (0, 8, 12), 10: (5, 15),
          11: (0, 1, 2, 3)}
# IN ports (wisp.vhd p_fe)
PORTS = dict(K2=0, K3=1, K5=2, K6=3, P12=4, GF=5, S8=6, LIGHT=7, SRC=8, TF=9, CLS=10, ROWS=11, CS0=12, CSO=13,
             MASK=14, ONE=15)
# row RAM: row area (two banks of 32) at d = 0xC0 .. 0xDF, field area at d = 0xE0 .. 0xFF
RA = dict(A=0xC0, KYH=0xC4, DK=0xC8, DW=0xCC, XC=0xD0, LA=0xD4)
FA = dict(PHT=0xE0, LM=0xF0)
DEFAULTS = dict(k1=6, k2=512, k3=512, k4=0, k5=512, k6=1023, p12=852)


class Asm:
    def __init__(self):
        self.code = []
        self.labels = {}
        self.fix = []
        self.rf = {}                  # register -> initial value
        self.names = {}
        self.consts = {}
        self.nxt = 0

    def reg(self, name, init=0):
        if name in self.names:
            return self.names[name]
        r = self.nxt
        self.nxt += 1
        assert r < 0xC0, 'out of registers'
        self.names[name] = r
        self.rf[r] = init & M16
        return r

    def k(self, v):
        v &= M16
        if v not in self.consts:
            r = self.nxt
            self.nxt += 1
            assert r < 0xC0
            self.consts[v] = r
            self.rf[r] = v
        return self.consts[v]

    def r(self, x):
        if isinstance(x, str):
            return self.reg(x)
        return x

    def op(self, op, d=0, a=0, b=0, s=0):
        self.code.append([OPS[op], self.r(d), self.r(a), self.r(b), s])

    def label(self, n):
        self.labels[n] = len(self.code)

    def br(self, cond, a, target):
        self.fix.append((len(self.code), target))
        self.code.append([OPS['BR'], 0, self.r(a), 0, COND[cond]])

    def finish(self):
        for i, t in self.fix:
            pc = self.labels[t]
            self.code[i][1] = pc >> 8
            self.code[i][3] = pc & 255
        words = []
        for op, d, a, b, s in self.code:
            assert 0 <= d < 256 and 0 <= a < 256 and 0 <= b < 256 and 0 <= s < 16
            words.append((op << 28) | (d << 20) | (a << 12) | (b << 4) | s)
        assert len(words) <= 256, len(words)
        for op, d, a, b, s in self.code:
            assert s in SHIFTS.get(op, range(16)), ('shift amount not in the RTL', op, s)
        return words


def PROGRAM():
    a = Asm()
    op, k, br, L = a.op, a.k, a.br, a.label
    # state (initial values = the power-up: the hero at t = 0, the defaults, glides settled)
    a.reg('first', 1)
    a.reg('gk2', DEFAULTS['k2'] * 32)
    a.reg('gk3', DEFAULTS['k3'] * 32)
    a.reg('gp12', DEFAULTS['p12'] * 32)
    for c in range(4):
        a.reg('T%d' % c, 0)
    a.reg('tsw', 0)
    a.reg('tosc', 0)
    a.reg('sw', 0)
    for nm in ('x', 'y', 'z', 'cls', 'tf', 'gf', 'kw', 'lkw', 'h', 'dh', 'B11', 'B11s', 'onset', 'den', 'R1',
               'SWr', 'CAMr', 'F', 'H14', 'LF', 'G', 'SWH', 'CAMH', 'u', 'hc', 'xs'):
        a.reg(nm)
    for c in range(4):
        a.reg('AMPK%d' % c); a.reg('KYR%d' % c)
    for j in range(4):
        a.reg('WKD%d' % j); a.reg('WKW%d' % j); a.reg('PHI%d' % j); a.reg('LW%d' % j); a.reg('X0R%d' % j)
    P = PORTS
    T = lambda n: k(TT[n])

    # ================================================================ FIELD (at the vblank zone)
    L('field')
    op('IN', 'cls', P['CLS'])
    op('IN', 'tf', P['TF'])
    op('IN', 'gf', P['GF'])
    br('EQ', 'first', 'glide')
    op('ADD', 'gf', k(4096), k(0))                    # the first field takes the knobs as they are
    L('glide')
    # glides (Q5 knobs): g += ((k << 5) - g) x gf >> 12
    for port, g in ((P['K2'], 'gk2'), (P['K3'], 'gk3'), (P['P12'], 'gp12')):
        op('IN', 'x', port)
        op('SHL', 'x', 'x', s=5)
        op('SUB', 'x', 'x', g)
        op('MUL', 'x', 'x', 'gf', s=4)                 # >> 12
        op('ADD', g, g, 'x')
    # K2: the width factor kw (Q12) and the mass's log (Q6)
    op('TABI', 'kw', 'gk2', T('KW'), s=10)
    op('TABI', 'lkw', 'gk2', T('LKW'), s=10)
    # K3: SW, Q4 real px (340 px x 16 / 1023 / 32 = 0.1662 a Q5 count, Q16), x XS
    op('TAB', 'xs', 'cls', T('XSQ8'))
    op('MULU', 'SWr', 'gk3', k(int(round(SW_MAX * 16 / 1023 / 32 * 65536))), s=8)
    op('MULU', 'SWr', 'SWr', 'xs', s=0)
    # P12: onset (Q14) = 1.1 - 1.2 p; den = max(1 - onset, 1/16); R1 = 1 / den (Q8); amp = 1 + 0.2 (p - 852) / 171
    op('MULU', 'x', 'gp12', k(39361), s=8)             # 1.2 x 16384 / 32736 (Q16)
    op('SUB', 'onset', k(18022), 'x')
    op('SUB', 'den', k(16384), 'onset')
    op('MAX', 'den', 'den', k(1024))
    op('DIV', 'R1', k(16384), 'den', s=8)
    op('SUB', 'x', 'gp12', k(852 * 32))
    op('MAX', 'x', 'x', k(0))
    op('MULU', 'x', 'x', k(int(round(0.2 * 4096 / (171 * 32) * 65536))), s=8)
    op('ADD', 'x', 'x', k(4096))                       # amp (Q12)
    for c in range(4):
        op('MULU', 'y', k(int(round(0.8 * AMP[c] * 16))), 'xs', s=0)
        op('MULU', 'AMPK%d' % c, 'y', 'x', s=4)        # Q4 real px at grow 1
    # K2 x the plumes: DK0 (Q21 turns / strand) and dw (Q12 px) at F = 1; LW (Q6 log2); X0R (Q4 real px)
    op('TAB', 'x', 'cls', T('DKC'))
    op('TAB', 'y', 'cls', T('EC'))
    op('TAB', 'z', 'cls', T('X0G'))
    for j in range(4):
        op('MULU', 'WKD%d' % j, 'x', k(int(HALFW[j])), s=0)
        op('MULU', 'WKD%d' % j, 'WKD%d' % j, 'kw', s=4)
        op('MULU', 'WKW%d' % j, 'y', k(int(HALFW[j])), s=0)
        op('MULU', 'WKW%d' % j, 'WKW%d' % j, 'kw', s=4)
        if j:
            op('MULU', 'X0R%d' % j, 'z', k(int(X0[j])), s=0)
            op('ADD', 'X0R%d' % j, 'X0R%d' % j, k(2))          # + 2: the line engine's Q2 is then x >> 2
    op('IN', 'y', P['LIGHT'])
    op('ADD', 'x', k(GLOG[0]), k(0))                   # Gel
    br('EQ', 'y', 'gain')
    op('ADD', 'x', k(GLOG[1]), k(0))                   # Light
    L('gain')
    op('TAB', 'y', 'cls', T('LWC'))
    op('ADD', 'x', 'x', 'y')
    op('ADD', 'x', 'x', 'lkw')
    for j in range(4):
        op('ADD', 'LW%d' % j, 'x', k(LWH[j]))
    # the camera's sw (Q12, +-1.5): Video: the outer share of the light - 1/2, x K6 x 3.75, clipped; Osc: K6 x a
    # 20-s sine; eased 1/8 a field at 60 Hz
    op('IN', 'x', P['SRC'])
    br('NE', 'x', 'osc')
    op('IN', 'x', P['CS0'])
    op('SUB', 'y', 'x', k(16))
    op('ADD', 'z', k(0), k(0))
    br('LT', 'y', 'ease')
    op('IN', 'y', P['CSO'])
    op('DIV', 'y', 'y', 'x', s=12)                     # the outer share (Q12)
    op('SUB', 'y', 'y', k(2048))
    op('IN', 'x', P['K6'])
    op('MUL', 'y', 'y', 'x', s=2)                      # x K6 / 1024 (Q12)
    op('MAX', 'y', 'y', k(-1638))
    op('MIN', 'y', 'y', k(1638))
    op('MUL', 'z', 'y', k(int(3.75 * 256)), s=0)       # x 3.75
    br('AL', 'x', 'ease')
    L('osc')
    op('TABI', 'z', 'tosc', T('SIN'), s=10)
    op('IN', 'x', P['K6'])
    op('MUL', 'z', 'z', 'x', s=2)                      # x K6 / 1024
    L('ease')
    op('SUB', 'z', 'z', 'sw')
    op('MULU', 'y', 'tf', k(int(round(0.125 * 60 / 1e6 * 65536 * 65536))), s=8)   # 1/8 a field at 60 Hz (Q16)
    op('MUL', 'z', 'z', 'y', s=8)
    op('ADD', 'sw', 'sw', 'z')
    op('MUL', 'CAMr', 'sw', k(int(round(CAM_PX * 16))), s=4)   # 150 px x sw, Q4 virtual px
    op('MUL', 'CAMr', 'CAMr', 'xs', s=0)               # real
    # K1: the plumes' fade (Q6 log2, -512 = off .. 0), 512 a second
    op('IN', 'x', P['MASK'])
    op('MULU', 'y', 'tf', k(34), s=8)                  # tf x 512 / 1e6
    for j in range(4):
        op('SHR', 'z', 'x', s=j)
        op('SHL', 'z', 'z', s=15)                      # bit j -> the sign
        br('LT', 'z', 'on%d' % j)
        op('SUB', FA['LM'] + j, FA['LM'] + j, 'y')
        op('MAX', FA['LM'] + j, FA['LM'] + j, k(-512))
        br('AL', 'z', 'lm%d' % j)
        L('on%d' % j)
        op('ADD', FA['LM'] + j, FA['LM'] + j, 'y')
        op('MIN', FA['LM'] + j, FA['LM'] + j, k(0))
        L('lm%d' % j)
    # the waves' phases at this field (Q16 turns): PHT = PH - T_c; the sway's phases PHI = sd + tsw
    for j in range(4):
        for c in range(4):
            op('SUB', FA['PHT'] + 4 * j + c, k(int(round(PH[j][c] / (2 * math.pi) * 65536))), 'T%d' % c)
        op('ADD', 'PHI%d' % j, k(int(round(SEED[j] / (2 * math.pi) * 65536))), 'tsw')
    # the rows: h (Q14) from the top row; dh by the measured rows (the class default before the first measure)
    op('IN', 'x', P['ROWS'])
    op('SUB', 'y', 'x', k(64))
    br('GE', 'y', 'rows')
    op('TAB', 'x', 'cls', T('HDEF'))
    L('rows')
    op('DIV', 'dh', k(16384), 'x', s=0)
    op('IN', 'y', P['S8'])
    br('NE', 'y', 'fall')
    op('SUB', 'h', k(16384), 'dh')                     # Rising: h0 = 1 - dh (the top row), going down
    op('SUB', 'dh', k(0), 'dh')
    br('AL', 'y', 'hset')
    L('fall')
    op('ADD', 'h', k(0), k(0))                         # Falling: h0 = 0
    L('hset')
    op('SUB', 'h', 'h', 'dh')                          # ROW adds dh first
    for c in range(4):
        op('MUL', 'KYR%d' % c, 'dh', k(int(round(KY[c] * 4 * 256))), s=0)    # turns Q16 per row
        op('MUL', RA['KYH'] + c, 'h', k(int(round(KY[c] * 4 * 256))), s=0)
    op('MUL', 'B11s', 'dh', k(int(round(SWAY_KY * 4 * 256))), s=0)
    op('MUL', 'B11', 'h', k(int(round(SWAY_KY * 4 * 256))), s=0)
    # the clocks (for the next field): dt = rk(K5) x tf (4-us units); T_c += SP_c dt; tsw += 0.35 dt; tosc
    op('IN', 'x', P['K5'])
    op('SHL', 'x', 'x', s=5)
    op('TABI', 'x', 'x', T('RK'), s=10)
    op('MULU', 'y', 'x', 'tf', s=6)                    # >> 14
    for c in range(4):
        op('MULU', 'z', 'y', k(int(round(SP[c] / (2 * math.pi) * 65536 / 1e6 * 4 * 65536))), s=8)
        op('ADD', 'T%d' % c, 'T%d' % c, 'z')
    op('MULU', 'z', 'y', k(int(round(SWAY_W / (2 * math.pi) * 65536 / 1e6 * 4 * 65536))), s=8)
    op('ADD', 'tsw', 'tsw', 'z')
    op('MULU', 'z', 'tf', k(int(round(65536 / 20e6 * 65536))), s=8)      # 1 turn in 20 s
    op('ADD', 'tosc', 'tosc', 'z')
    op('ADD', 'first', k(0), k(0))

    # ================================================================ ROW (the next row)
    L('row')
    op('ADD', 'h', 'h', 'dh')
    op('ADD', 'B11', 'B11', 'B11s')
    for c in range(4):
        op('ADD', RA['KYH'] + c, RA['KYH'] + c, 'KYR%d' % c)
    op('MAX', 'hc', 'h', k(0))                         # rows past the far end (not shown) hold the end
    op('MIN', 'hc', 'hc', k(16383))
    op('TABI', 'F', 'hc', T('F'), s=8)
    op('TABI', 'H14', 'hc', T('H14'), s=8)
    op('TABI', 'LF', 'hc', T('LF'), s=8)
    op('SUB', 'u', 'hc', 'onset')
    op('MAX', 'u', 'u', k(0))
    op('MIN', 'u', 'u', 'den')
    op('MULU', 'u', 'u', 'R1', s=0)
    op('MIN', 'u', 'u', k(16383))
    op('TABI', 'G', 'u', T('GROW'), s=8)
    for c in range(4):
        op('MULU', RA['A'] + c, 'AMPK%d' % c, 'G', s=4)
    op('MULU', 'SWH', 'SWr', 'H14', s=4)
    op('MUL', 'CAMH', 'CAMr', 'H14', s=4)
    for j in range(4):
        op('MULU', RA['DK'] + j, 'WKD%d' % j, 'F', s=4)
        op('MULU', RA['DW'] + j, 'WKW%d' % j, 'F', s=4)
        op('ADD', 'x', 'B11', 'PHI%d' % j)
        op('TABI', 'x', 'x', T('SIN'), s=10)
        op('MUL', 'x', 'SWH', 'x', s=4)
        op('ADD', 'x', 'x', 'CAMH')
        op('ADD', RA['XC'] + j, 'x', 'X0R%d' % j if j else k(2))
        op('ADD', RA['LA'] + j, 'LW%d' % j, 'LF')
    op('WAIT')
    return a


# --------------------------------------------------------------------------------------------------------------
# the FE emulator (values bit-exact to wisp.vhd; cycles as its state machine counts them)
# --------------------------------------------------------------------------------------------------------------
CYC = dict(base=5, MUL=10, MULU=10, TABI=15, TAB=2, DIV=18)     # wisp.vhd's states (an estimate)


class FE:
    def __init__(self, asm=None):
        self.asm = asm or PROGRAM()
        self.code = self.asm.finish()
        self.rf = [0] * 256
        for r, v in self.asm.rf.items():
            self.rf[r] = v
        self.ram = [0] * 96                 # the row RAM: banks 0 / 1 at 0 / 32, the field area at 64
        self.bank = 0
        self.ports = [0] * 16
        self.cycles = 0
        self.entry = dict(field=self.asm.labels['field'], row=self.asm.labels['row'])

    def R(self, name):
        return self.rf[self.asm.names[name]]

    def run(self, entry):
        pc = self.entry[entry]
        cyc = 0
        while True:
            w = self.code[pc]
            op, d, a, b, s = w >> 28, (w >> 20) & 255, (w >> 12) & 255, (w >> 4) & 255, w & 15
            A, B = self.rf[a], self.rf[b]
            cyc += CYC['base']
            pc += 1
            r = None
            if op == 0:
                r = A + B
            elif op == 1:
                r = A - B
            elif op == 2:
                r = (s16(A) * s16(B)) >> (8 + s)
                cyc += CYC['MUL']
            elif op == 3:
                r = (A * B) >> (8 + s)
                cyc += CYC['MULU']
            elif op == 4:
                r = A if s16(A) < s16(B) else B
            elif op == 5:
                r = A if s16(A) > s16(B) else B
            elif op == 6:
                r = FTAB[((A >> s) + B) & 511]
                cyc += CYC['TAB']
            elif op == 7:
                i = ((A >> s) + B) & 511
                t0, t1 = s16(FTAB[i]), s16(FTAB[(i + 1) & 511])
                fr = A & ((1 << s) - 1)
                r = t0 + (((t1 - t0) * fr) >> s)
                cyc += CYC['TABI']
            elif op == 8:
                r = min(65535, (A << s) // B) if B else 65535
                cyc += CYC['DIV']
            elif op == 9:
                r = self.ports[a]
            elif op == 10:
                r = A << s
            elif op == 11:
                r = s16(A) >> s
            elif op == 12:
                sa = s16(A)
                ok = (sa < 0, sa == 0, sa >= 0, sa != 0, True)[s]
                if ok:
                    pc = b + 256 * (d & 1)
            elif op == 13:
                self.cycles = cyc
                return cyc
            if r is not None:
                r &= M16
                self.rf[d] = r
                if d >= 0xE0:
                    self.ram[64 + (d & 31)] = r
                elif d >= 0xC0:
                    self.ram[32 * self.bank + (d & 31)] = r


def set_ports(fe, tid=14, k1=None, k2=512, k3=512, k5=512, k6=1023, p12=852, s7=1, s8=0, light=1, s11=0, rows=0,
              cam=(0, 0), mask=None):
    """The IN ports as wisp.vhd presents them: raw knobs, the glide factor, field-latched switches, the field period,
    the class, the measured rows, the camera's counts, the plume mask from K1's decode."""
    c = TCLASS[tid]
    slow = tid in (3, 7, 9, 11, 13)
    p = [0] * 16
    p[PORTS['K2']], p[PORTS['K3']], p[PORTS['K5']], p[PORTS['K6']], p[PORTS['P12']] = k2, k3, k5, k6, p12
    p[PORTS['GF']] = 4096 if not s7 else (512 if slow else 256)
    p[PORTS['S8']], p[PORTS['LIGHT']], p[PORTS['SRC']] = s8, 256 if light else 0, s11
    p[PORTS['TF']] = TF_US[tid]
    p[PORTS['CLS']] = c
    p[PORTS['ROWS']] = rows
    p[PORTS['CS0']], p[PORTS['CSO']] = cam
    if mask is None:
        mask = plume_mask(k1_zone(6 if k1 is None else k1))
    p[PORTS['MASK']] = mask
    p[PORTS['ONE']] = 1
    fe.ports = p


def k1_zone(v):
    """K1 Plumes: the label index at load (0 .. 6), else seven zones (7 K1 / 1024).  (The RTL holds a zone until the
    knob is 8 counts inside a new one; the model takes the zone.)"""
    if v < 7:
        return v
    return min(6, (v * 7) >> 10)


def plume_mask(z):
    """z + 1 plumes: odd counts include the centre; pairs from the inside out."""
    n = z + 1
    m = 1 if n & 1 else 0
    pairs = n >> 1
    for j in range(pairs):
        m |= 2 << j
    return m


# --------------------------------------------------------------------------------------------------------------
# VHDL package
# --------------------------------------------------------------------------------------------------------------
def vhd_table(name, depth, width, vals):
    lines = ["    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (name.lower(), depth - 1,
                                                                                    width - 1),
             "    constant %s : t_%s := (" % (name, name.lower())]
    mask = (1 << width) - 1
    vals = list(vals) + [0] * (depth - len(vals))
    if width % 4:
        items = ['"%s"' % format(v & mask, '0%db' % width) for v in vals]
    else:
        items = ['x"%0*X"' % (width // 4, v & mask) for v in vals]
    for i in range(0, len(items), 8):
        lines.append("        " + ", ".join(items[i:i + 8]) + ("," if i + 8 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def int_table(name, vals, lo, hi):
    return "    type t_%s is array (0 to %d) of integer range %d to %d;\n    constant %s : t_%s := (%s);" % (
        name.lower(), len(vals) - 1, lo, hi, name, name.lower(), ", ".join(str(v) for v in vals))


def main():
    a = PROGRAM()
    code = a.finish()
    rf = [0] * 256
    for r, v in a.rf.items():
        rf[r] = v
    parts = ["-- Generated by wisp.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package wisp_pkg is",
             vhd_table("C_WS_PROG", 256, 32, code), vhd_table("C_WS_RFI", 256, 16, rf),
             vhd_table("C_WS_FTAB", 512, 16, FTAB), vhd_table("C_WS_SINQ", 512, 16, SINQ),
             vhd_table("C_WS_EXP8", 512, 8, EXP8), vhd_table("C_WS_SROM", 512, 8, SROM),
             vhd_table("C_WS_PEXP", 256, 10, PIX_EXP),
             vhd_table("C_WS_LCOL", 256, 8, SROM[LCOLBASE:LCOLBASE + 144]),
             int_table("C_WS_TF", TF_US, 0, 65535), int_table("C_WS_TCLASS", TCLASS, 0, 7),
             int_table("C_WS_NM1", [NSTR[c] - 1 for c in range(7)] + [95], 0, 127),
             int_table("C_WS_NA", [NAB[NSTR[c]][0] for c in range(7)] + [5], 0, 7),
             int_table("C_WS_NB", [NAB[NSTR[c]][1] for c in range(7)] + [4], 0, 7),
             int_table("C_WS_LPB", [LPBASE[NSTR[c]] for c in range(7)] + [0], 0, 511),
             int_table("C_WS_GEL", GEL_PAPER, 0, 63),
             "    constant C_WS_ROW : integer := %d;" % a.labels['row'],
             "    constant C_WS_LDMAX : integer := %d;" % LDMAX,
             "    constant C_WS_I0 : integer := %d;" % I0,
             "    constant C_WS_LOGMB : integer := %d;" % LOGMBASE,
             "    constant C_WS_LCOLB : integer := %d;" % LCOLBASE,
             "end package wisp_pkg;", ""]
    with open(os.path.join(HERE, "wisp_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
