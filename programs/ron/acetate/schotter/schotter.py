#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
SCHOTTER v0.1.1 (Acetate) - build hook.  Writes schotter_pkg.vhd next to this file (pure python, run by the builder with
the system python3).  The integer model (.acetate_work/rb_schotter/imodel.py) imports this file: VE below is the
bit-exact emulator of the per-field vector engine (Soliton's engine, schotter_ve.vhd), so the model and the RTL run
one microprogram.

THE PICTURE.  Georg Nees's plotter drawing Schotter (1968) in film: a wall of square panes, one pane a lane of the
engine (up to 30 a side, mirrored about the centre line), each row its own film colour; tidy at the top, each row
more turned and knocked out of place than the last.  A pane is the closed quad E -> B -> B' -> E' of its own lane:
the line engine's four film-edge slots draw its four sides (E-E', E-B, B-B', and E'-B' in Soliton's diagonal slot),
so the winding fill puts the pane's film inside it and overlapping panes add up in the cells (Gel or Light).

LOOSENESS a (0 = in place, 1 = loose) per pane: v from where its home is (S8 From: End = down the wall, Middle =
out from the middle), u = clamp(v + (GAIN / 2) k lc, 0, 1), t = clamp(2 u + 3 s - 2, 0, 1) (s = P12),
a = 0.65 t + 0.35 t^2.  lc = the pane's light less the mean light of the wall's panes (v0.1.1): light = the
picture's mean luma over the home cell and its mirror twin, a field behind, eased (Osc: OSCA (1 + a slow diagonal
wave)); so brighter panes loosen, darker ones tighten, and a black or flat picture leaves the wall as drawn.  POSE (closed form): turn = a TMAX (0.75 R1 + 0.25 sin), x / y = home + a SMAX pitch
(0.75 R + 0.25 sin) (+ 0.2 a^2 pitch of sag on y); R1..R3, the sway frequencies and phases from a hash of
(size, lane).  Every pane rests exactly on the grid when a = 0.

VECTOR ENGINE (Soliton's, unchanged).  Every vector instruction runs over 32 elements.
  RF    512 x 24  16 vector registers x 32 elements
  UMEM  512 x 32  microcode 0..399, tables 400..447 (16-bit entries, two a word), 64 scalars 448..511 (24-bit)
  CRAM  512 x 16  quarter sine 0..255 (Q15, mid-cell); films 256..471 (channel c, set p, position i at
                  256 + 72 c + 12 p + i, i = 0 .. 11 at t = i / 11: Light byte 15:8, Gel byte 7:0)
Instruction word: [31] scalar, [30:27] op;
  vector  [26:23] d, [22:19] a, [18:15] b, [14:9] s, [8:4] w, [3:0] m
  scalar  [26:21] d, [20:15] a, [14:9] s, [8:4] w, [3:0] m   (A = S[a], B = S[d], Sv = S[s])
  control op 15: [26:24] sub (0 JMP, 1 CALL, 2 RET, 3 BR, 4 WAIT, 5 GEND), [23:15] target, [14:9] s, [3:0] m
  scalar op 8 = ADDI: A +- ({s, w} << (m2 ? 5 : 0));  scalar op 14 = MULI: rnd(lo(A) x signed {s, m}, w)
24-bit two's complement, wrapping.  hi(x) = (x >> 6) | (x[5:0] != 0) (jammed top 18 bits), lo(x) = x[17:0].
Vector TAB reads CRAM[s x 8 + (A >> w) (+ 12 x set)] with w = 2 or 15 only (the RTL's two index slices).
IN port 17 = the camera word the fabric reads at the pointer last given on OUT 3 (schotter.vhd p_cams).
"""
import math
import os
try:                            # the emulator only (the build hook itself is pure python)
    import numpy as np
except ImportError:
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
M24 = (1 << 24) - 1
NCODE = 400
TBASE = 400
SBASE = 448
TURN = 1 << 24


def sx(v, b=24):
    v &= (1 << b) - 1
    return v - (1 << b) if v >> (b - 1) else v


def hi18(x):
    return (x >> 6) | (1 if x & 63 else 0)


def lo18(x):
    return sx(x, 18)


def rnd(p, w):
    return (p + (1 << (w - 1))) >> w if w else p


def vsx(v, b=24):
    v = np.asarray(v, np.int64) & ((1 << b) - 1)
    return np.where(v >> (b - 1), v - (1 << b), v)


def vhi18(x):
    return (x >> 6) | ((x & 63) != 0).astype(np.int64)


def vrnd(p, w):
    return (p + (1 << (w - 1))) >> w if w else p


# --------------------------------------------------------------------------------------------------------------
# tables
# --------------------------------------------------------------------------------------------------------------
def _even(stops):
    n = len(stops) - 1
    return [(i / float(n), c) for i, c in enumerate(stops)]


# The six film sets.  Dusk, Garden, Ice and Neon are the round-23 page's own (the sketch that drew the Schotter
# stills: gold to deep violet-blue for Dusk); Ember and Prism are the round-19 sets (the page has none).
PALS = [
    _even([(0.99, 0.86, 0.42), (0.99, 0.66, 0.26), (0.97, 0.42, 0.24), (0.90, 0.22, 0.36), (0.66, 0.20, 0.56),
           (0.36, 0.22, 0.66), (0.18, 0.24, 0.62)]),
    _even([(0.96, 0.84, 0.30), (0.62, 0.80, 0.30), (0.20, 0.66, 0.50), (0.10, 0.56, 0.70), (0.30, 0.36, 0.76),
           (0.76, 0.30, 0.62), (0.95, 0.42, 0.42)]),
    [(0.0, (1.00, 0.90, 0.40)), (0.35, (0.99, 0.60, 0.22)), (0.7, (0.90, 0.26, 0.26)), (1.0, (0.58, 0.18, 0.46))],
    _even([(0.80, 0.95, 0.98), (0.50, 0.84, 0.94), (0.26, 0.64, 0.90), (0.20, 0.42, 0.84), (0.36, 0.30, 0.78),
           (0.60, 0.36, 0.80), (0.86, 0.56, 0.86)]),
    _even([(1.00, 0.30, 0.60), (1.00, 0.56, 0.16), (0.98, 0.90, 0.20), (0.30, 0.92, 0.50), (0.16, 0.80, 0.96),
           (0.40, 0.44, 1.00), (0.80, 0.34, 0.98)]),
    [(0.0, (0.98, 0.30, 0.36)), (0.2, (1.00, 0.62, 0.22)), (0.4, (0.98, 0.90, 0.30)), (0.6, (0.36, 0.84, 0.48)),
     (0.8, (0.28, 0.62, 0.98)), (1.0, (0.66, 0.40, 0.95))],
]
PALN = ['Dusk', 'Garden', 'Ember', 'Ice', 'Neon', 'Prism']
NPAL, NPOS = 6, 12
DU = 128.0                      # density units: 128 a decade (cells: 10 bits a channel, mod 1024)
GEL_B = 2 * DU                  # film bytes: 256 a decade (Gel: -log10 c; Light: c x 1.6 / ln 10)
LIGHT_B = 1.6 / math.log(10) * 2 * DU


def pal_rgb(p, t):
    st = PALS[p]
    for (t0, c0), (t1, c1) in zip(st, st[1:]):
        if t <= t1 + 1e-9:
            f = (t - t0) / (t1 - t0)
            return tuple(a + (b - a) * f for a, b in zip(c0, c1))
    return st[-1][1]


def film_word(v):
    g = min(255, int(round(-math.log10(min(max(v, 0.03), 1.0)) * GEL_B)))
    lt = int(round(v * LIGHT_B))
    assert 0 <= g < 256 and 0 <= lt < 256, (v, g, lt)
    return g | (lt << 8)


def cram():
    t = [int(round(32767 * math.sin(math.pi / 2 * (i + 0.5) / 256))) for i in range(256)]
    for c in range(3):
        for p in range(NPAL):
            for i in range(NPOS):
                t.append(film_word(pal_rgb(p, i / (NPOS - 1.0))[c]))
    t += [0] * (512 - len(t))
    assert len(t) == 512
    return t


CRAM = cram()
PALB = 256 // 8                 # + 9 per channel (72 words); the set (x 12) is added by TAB's PAL mode
PALC = 72 // 8

# per timing ID: field period (us), class (for the virtual -> real scales)
FIELD_HZ = [59.94, 50.0, 59.94, 24.0, 59.94, 50.0, 59.94, 30.0, 50.0, 23.976, 60.0, 25.0, 50.0, 29.97, 60.0, 60.0]
TF_US = [int(round(1e6 / f)) for f in FIELD_HZ]
TCLASS = [3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0]
SLOW = (3, 7, 9, 11, 13)                                          # 24 - 30 fields a second
VXS = [1.0, 1.0, 2 / 3, 0.5, 0.5, 0.5, 0.5]                      # real px per virtual px
VYS = [1.0, 0.5, 2 / 3, 256 / 1138, 256 / 960, 256 / 576, 256 / 480]   # real lines per virtual line
# the line engine's rod / bead / pin constants (Soliton's; Schotter issues none of those slots)
CY, R_ROD, R_BEAD, R_SPINE = 520.0, 1.4, 6.5, 1.6

# the wall, by K1 Size (0 = the largest panes): pitch (virtual px), columns a side, rows
SIZES = [(480, 2, 3), (320, 3, 4), (240, 4, 5), (192, 5, 6)]
D055 = 141                      # the panes' film density 0.55 (Q8)
# the pose's sway: every pane's three sways have their own periods, 6 .. 14 s at K5 = 1 x (from the hash);
# FQ = f x 2^24 x 4 us x 2^12 (the phase step is rnd(FQ x RT, 12), RT = rate x tf / 4 us, Q12)
FQK = 2.0 ** 24 * 4e-6 * 4096
BAND = (6.0, 14.0)
FQC = int(round(FQK * (1 / BAND[0] + 1 / BAND[1]) / 2))
FQH = int(round(FQK * (1 / BAND[0] - 1 / BAND[1]) / 2))
# the hash: key = lane + 32 size + SEED; h0 = key x M0; h += lo(h)^2 >> 9; then h += hi(h) x M (mod 2^24) per round
# (.acetate_work/rb_schotter/hashspot.py: the nine draws' correlations over lanes at the level of random numbers)
SEED = 11
HM = [91463, 104729, 76541]


def class_consts(c):
    """The line engine's per-class constants (the RTL's package): real px / lines Q2 (Soliton's)."""
    vx, vy = VXS[c], VYS[c]
    qx, qy = vq(c)
    q2 = lambda v: int(round(4 * v))
    return dict(PY4=sm_val(qy, CY * 4 / 1024.0),
                FRX=sm_val(qx, R_ROD * 4 / 1024.0), FRY=sm_val(qy, R_ROD * 4 / 1024.0),
                FBX=q2(R_BEAD * vx), FBY=q2(R_BEAD * vy), ABD=q2(R_BEAD * math.sqrt(2) * vx),
                K16=int(round(16 * vx / vy)),
                SPX=q2(R_SPINE * vx), SPY=max(2, q2(R_SPINE * vy)),
                VXQ=qx, VYQ=qy)


UT = {}


def utables():
    ent = []

    def add(name, vals):
        UT[name] = len(ent) // 2
        assert len(ent) % 2 == 0
        for v in vals:
            assert 0 <= v < 65536, (name, v)
            ent.append(v)
        if len(ent) % 2:
            ent.append(0)
    # K5 speed: rate = 2^(K5 / 256 - 2) (0.25 .. 4 x) at K5 = 64 i, Q12, 17 entries (interpolated)
    add('RATE', [int(round(4096 * 2 ** (i / 4.0 - 2))) for i in range(17)])
    add('PIT', [s[0] for s in SIZES])
    add('COLS', [s[1] for s in SIZES])
    add('ROWS', [s[2] for s in SIZES])
    # the film position of row j is (2 j + 1) x ROWK (Q15 of 11 positions): 11 x 16384 / rows
    add('ROWK', [int(round(11 * 16384.0 / s[2])) for s in SIZES])
    # 1 / panes (Q18) for the wall's mean light: 6, 12, 20, 30 panes
    add('RCP', [int(round(2 ** 18 / (s[1] * s[2]))) for s in SIZES])
    words = [ent[2 * i] | (ent[2 * i + 1] << 16) for i in range(len(ent) // 2)]
    assert len(words) <= SBASE - TBASE, len(words)
    return words


UTAB = utables()

# --------------------------------------------------------------------------------------------------------------
# ISA
# --------------------------------------------------------------------------------------------------------------
OPS = ['ADD', 'MUL', 'MNX', 'CSG', 'DIV', 'FLT', 'SIN', 'TAB', 'IDX', 'OUTS', 'OUTR', 'INR', 'IN', 'OUT', 'MULI',
       'CTL']
CTLS = ['JMP', 'CALL', 'RET', 'BR', 'WAIT', 'GEND']
QS, NQ, DQ, NA = 1, 2, 4, 8             # ADD: Q = Sv, -Q, 2Q, -A
AH, QH, ACC = 2, 4, 8                   # MUL: hi(A), hi(Q), + B (+ A when Q = B)
MAX = 2                                 # MNX
CB, ZR = 1, 2                           # CSG: the condition from B; zero instead of negate
NS = 2                                  # DIV: the dividend from Sv
COS = 1                                 # SIN
SEL, PAL = 4, 8                         # TAB (vector): the Gel / Light byte by the latched Blend; + 12 x set
FMT, NB = 1, 2                          # OUTS: {B[7:0], A[23:0]}; A and B from element e + 1
LT, GE, EQ, NE = 0, 1, 2, 3             # BR
OFF = {0: 0, 1: 1, -1: 2}               # ADD element offsets (w field): A in w[1:0], B in w[3:2]
# IN ports: the raw knobs, the glide factor (Q12: 512 = 1/8 a field; 1024 at 24 - 30 fields a second), the decoded
# Size (0 .. 3), the field-latched From / Source / Tint, the field period (us), the class's virtual -> real scales
# (Q10), the camera word at the pointer
P_K2, P_K3, P_GF, P_K5, P_K6, P_P12, P_SZ = 1, 2, 3, 4, 5, 6, 7
P_S8, P_S11, P_TF, P_S7, P_VX, P_VY, P_CAM = 8, 9, 10, 11, 13, 14, 17
# OUT ports: the camera sampler's pitch (real px), pitch (real lines), {cols, the first row's lines}; the pointer
Q_PX, Q_PL, Q_R1, Q_CP = 0, 1, 2, 3


def vq(c):
    """The class's virtual -> real scales, Q10 (the VX / VY ports)."""
    return int(round(1024 * VXS[c])), int(round(1024 * VYS[c]))


DEFAULTS = dict(sz=3, k2=532, k3=512, k5=512, k6=1023, p12=512)
# the camera's gain on t's scale: t gets GAIN x k x lc (lc = the pane's light less the wall's mean)
GAIN = 4.0
# the Osc wave's light: OSCA x (1 + sin(...)), about its mean like the camera's
OSCA = 0.25


def set_ports(ve, tid=14, s7=0, s8=0, s11=0, sz=3, k2=532, k3=512, k5=512, k6=1023, p12=512):
    """The IN ports as the fabric presents them (schotter.vhd p_vctl)."""
    c = TCLASS[tid]
    P = ve.inp
    P[P_K2], P[P_K3], P[P_K5], P[P_K6], P[P_P12], P[P_SZ] = k2, k3, k5, k6, p12, sz
    P[P_GF] = 1024 if tid in SLOW else 512
    P[P_S7], P[P_S8], P[P_S11] = s7, s8, s11
    P[P_TF] = TF_US[tid]
    P[P_VX], P[P_VY] = vq(c)


def sm_kw(f, w=None):
    """MULI's immediate k (signed 10 bits) and shift w (<= 15, the multiplier's shifter) for a factor f."""
    if w is None:
        w = 0
        while w < 15 and abs(round(f * 2 ** (w + 1))) <= 511:
            w += 1
    k = int(round(f * 2 ** w))
    assert -512 <= k <= 511 and 0 <= w <= 15, (f, w, k)
    return k, w


def sm_val(x, f):
    """What SM computes for a factor f on a value x (the fabric's tables that must agree with the engine)."""
    k, w = sm_kw(f)
    return rnd(lo18(x) * k, w)


class Asm:
    def __init__(self):
        self.code = []
        self.labels = {}
        self.fix = []
        self.sc = {}
        self.sinit = [0] * 64

    def scal(self, name, init=None):
        if name not in self.sc:
            assert len(self.sc) < 64, 'out of scalars at ' + name
            self.sc[name] = len(self.sc)
        if init is not None:
            self.sinit[self.sc[name]] = int(init) & M24
        return self.sc[name]

    def s(self, x):
        if isinstance(x, int) and x == 0:
            return self.scal('zero')
        if isinstance(x, str):
            return self.scal(x)
        return self.scal('#%d' % x, x)

    def label(self, n):
        assert n not in self.labels, n
        self.labels[n] = len(self.code)

    def V(self, op, d=0, a=0, b=0, s=0, w=0, m=0, oa=0, ob=0):
        assert op != 'MUL' or w <= 15, w
        assert op not in ('OUTR', 'INR'), op
        assert op != 'TAB' or w in (2, 15), w
        assert op != 'DIV' or w in (0, 9, 12, 14, 15), w
        if op == 'ADD':
            w |= OFF[oa] | (OFF[ob] << 2)
        sv = s if op == 'TAB' else self.s(s)
        self.code.append((OPS.index(op) << 27) | (d << 23) | (a << 19) | (b << 15) | (sv << 9) | (w << 4) | m)

    def S(self, op, d, a=0, s=0, w=0, m=0):
        assert op != 'MUL' or w <= 15, w
        assert op != 'TAB' or w in (0, 5, 11), w
        assert op != 'DIV' or w in (0, 9, 12, 14, 15), w
        sv = s if op == 'TAB' else self.s(s)
        self.code.append((1 << 31) | (OPS.index(op) << 27) | (self.s(d) << 21) | (self.s(a) << 15) | (sv << 9)
                         | (w << 4) | m)

    def SI(self, d, a, imm):
        """d = a + imm (|imm| < 2048, or a multiple of 32 below 65536)."""
        neg = imm < 0
        v = abs(imm)
        sh = 0
        if v >= 2048:
            assert v % 32 == 0 and v < 65536, imm
            v //= 32
            sh = 1
        self.code.append((1 << 31) | (8 << 27) | (self.s(d) << 21) | (self.s(a) << 15) | (v << 4)
                         | (NQ if neg else 0) | (4 if sh else 0))

    def SM(self, d, a, f, w=None):
        """d = rnd(lo(a) x k, w) ~ a x f, k a signed 10-bit immediate."""
        k, w = sm_kw(f, w)
        k &= 1023
        self.code.append((1 << 31) | (14 << 27) | (self.s(d) << 21) | (self.s(a) << 15) | ((k >> 4) << 9)
                         | (w << 4) | (k & 15))

    def C(self, sub, target=None, s=0, m=0):
        self.code.append((1 << 31) | (15 << 27) | (CTLS.index(sub) << 24) | (self.s(s) << 9) | m)
        if target is not None:
            self.fix.append((len(self.code) - 1, target))

    def finish(self):
        if getattr(self, '_done', False):
            return self.code
        for i, t in self.fix:
            self.code[i] |= self.labels[t] << 15
        assert len(self.code) <= NCODE, 'code %d > %d' % (len(self.code), NCODE)
        self._done = True
        return self.code


# --------------------------------------------------------------------------------------------------------------
# the microprogram
# --------------------------------------------------------------------------------------------------------------
# vector registers.  Kept across fields: the three sway phases (turns Q24, less each pane's own phase) and the eased
# light (Q15).  Written by the picture-time pass for the geometry pass: the pane's centre and its two half-diagonal
# offsets U = h (cos + sin), D = h (cos - sin) in real px / lines Q2, and the film word.
PH1, PH2, PH3, LE = 0, 1, 2, 3
RX, RY, RUX, RDX, RUY, RDY, RPQ = 4, 5, 6, 7, 8, 9, 10


def _round(a, h, k):
    """The hash's round: h = h + hi(h) x M_k (mod 2^24)."""
    a.V('MUL', h, h, h, s=HM[k % 3], m=QS | AH | ACC)


def _top(a, d, h):
    """d = the hash's top 16 bits, signed (Q15, -1 .. 1)."""
    a.V('MUL', d, h, s=1, w=2, m=QS | AH)


def PROGRAM():
    a = Asm()
    V, S, C, SI, SM = a.V, a.S, a.C, a.SI, a.SM
    a.scal('zero', 0)
    a.scal('first', 1)
    a.scal('gk2', DEFAULTS['k2'] * 64)
    a.scal('gk3', DEFAULTS['k3'] * 64)
    a.scal('gpp', DEFAULTS['p12'] * 64)
    a.scal('tosc', 0)
    a.scal('d055', D055)

    C('JMP', 'comp')

    # ================================================================ per field: the geometry pass (the vblank)
    # corners E = (X - DX, Y - UY), B = (X + UX, Y - DY), B' = (X + DX, Y + UY), E' = (X - UX, Y + DY): the pane
    # E -> B -> B' -> E' clockwise on the screen; the two edge directions (UX + DX, UY - DY) and (DX - UX, UY + DY)
    a.label('main')
    C('WAIT')
    # the camera sampler's grid for the field that follows: the pitch in real px and lines; the first row's lower
    # edge (540 - (rows - 2) pitch / 2, real lines), the columns and the rows
    S('MUL', 'x', 'pit', s='vx', w=10, m=QS)
    S('OUT', 'x', 'x', w=Q_PX)
    S('MUL', 'x', 'pit', s='vy', w=10, m=QS)
    S('OUT', 'x', 'x', w=Q_PL)
    SI('x', 'omr', 1)
    S('MUL', 'x', 'x', s='pit', w=1, m=QS)
    SI('x', 'x', 540)
    S('MUL', 'x', 'x', s='vy', w=10, m=QS)
    SI('y', 'zero', 1)
    S('ADD', 'y', 'y', s='omr', m=QS | NQ)              # rows
    SM('y', 'y', 16, w=0)
    S('ADD', 'y', 'y', s='cols', m=QS)
    SM('y', 'y', 256, w=0)
    SM('y', 'y', 256, w=0)
    S('ADD', 'x', 'x', s='y', m=QS)
    S('OUT', 'x', 'x', w=Q_R1)                          # r1 + cols 2^16 + rows 2^20
    for wd, (ya, yb, yneg), (xa, xb, xneg) in ((0, (RY, RUY, 1), (RX, RDX, 1)),
                                                (1, (RY, RDY, 1), (RX, RUX, 0)),
                                                (2, (RY, RDY, 0), (RX, RUX, 1)),
                                                (3, (RY, RUY, 0), (RX, RDX, 0))):
        V('ADD', 11, ya, yb, m=NQ if yneg else 0)
        V('ADD', 12, xa, xb, m=NQ if xneg else 0)
        V('OUTS', 0, 11, 12, w=wd)
    # the slopes dx 2^12 / dy as floats: f1 along E -> B (and E' -> B'), f2 along E -> E' (and B -> B')
    V('ADD', 11, RUX, RDX)
    V('ADD', 12, RUY, RDY, m=NQ)
    V('DIV', 11, 11, 12, w=12)
    V('FLT', 12, 11)
    V('ADD', 11, RDX, RUX, m=NQ)
    V('ADD', 13, RUY, RDY)
    V('DIV', 11, 11, 13, w=12)
    V('FLT', 13, 11)
    V('OUTS', 0, 12, 12, w=5)                           # {f1, -}: E -> B (the rod slot carries nothing)
    V('OUTS', 0, 13, 13, w=13)                          # {f2, f2}: E -> E', B -> B'
    V('OUTS', 0, 12, 12, w=14)                          # {f1, -}: E' -> B' (Soliton's diagonal slot)
    # the film: E -> B and B -> B' carry +Pq (the pane's way round), E' -> B' and E -> E' -Pq (stored backwards);
    # the rod and the bead none
    V('ADD', 11, RPQ, s=0, m=QS | NA)
    V('OUTS', 0, 11, 11, w=9, m=FMT)
    V('OUTS', 0, RPQ, RPQ, w=10, m=FMT)
    V('OUTS', 0, RPQ, RPQ, w=11, m=FMT)
    V('OUTS', 0, 11, 11, w=12, m=FMT)
    V('ADD', 11, 11, 11, m=NQ)
    V('OUTS', 0, 11, 11, w=6, m=FMT)
    V('OUTS', 0, 11, 11, w=7, m=FMT)
    C('GEND')

    # ================================================================ the picture: scalars, the light, every pane
    a.label('comp')
    C('CALL', 'fs')
    # ---- the lane's place on the wall: j = lane / cols (R13), i = lane - j cols (R12)
    V('IDX', 14)
    V('DIV', 13, 14, s='cols', w=9, m=QS)
    V('MUL', 12, 13, s='cols', m=QS)
    V('ADD', 12, 14, 12, m=NQ)
    # ---- the light per pane (Q15, 0 .. 1) into R15
    S('IN', 'x', w=P_S11)
    C('BR', 'osc', s='x', m=NE)
    # Video: the 32 panes' {sum, count} words, read one at a time (OUT the pointer, IN the word) and shifted in at
    # lane 31 (the vector moves one lane down as each value enters: after 32, lane k holds read k + 1), then
    # mean = sum / count, eased
    V('ADD', 4, 14, s=31, m=QS | NQ)
    V('MUL', 5, 4, s=131071, m=QS)                      # 0 on lane 31, < -2^17 on the others
    for r in (6, 7):
        V('ADD', r, r, r, m=NQ)
    SI('cp', 'zero', 0)
    SI('cnt', 'zero', 16)
    a.label('cam')
    for (ss, sc, ds, dc) in ((6, 7, 8, 9), (8, 9, 6, 7)):
        S('OUT', 'x', 'cp', w=Q_CP)
        S('IN', 'y', w=P_CAM)
        SI('cp', 'cp', 1)
        S('OUT', 'x', 'cp', w=Q_CP)
        S('IN', 'z', w=P_CAM)
        SI('cp', 'cp', 1)
        for src, dst, sv in ((ss, ds, 'y'), (sc, dc, 'z')):
            V('ADD', 10, 5, s=sv, m=QS)
            V('CSG', 10, 10, m=ZR)
            V('ADD', dst, src, 10, oa=1)
    SI('cnt', 'cnt', -1)
    C('BR', 'cam', s='cnt', m=NE)
    V('ADD', 8, 6, 7, m=NQ | DQ)
    V('ADD', 8, 8, 7, m=NQ | DQ)                        # sum - 4 count: (Y >> 4) - 4 = 0 at black
    V('MNX', 8, 8, s=0, m=QS | MAX)
    V('MNX', 7, 7, s=1, m=QS | MAX)
    V('MUL', 7, 7, s=219, w=2, m=QS)                    # count x 54.75 (white - black in Y >> 4)
    V('DIV', 8, 8, 7, w=15)
    V('MNX', 8, 8, s=32768, m=QS)                       # the mean light, Q15
    V('ADD', 9, 8, LE, m=NQ)
    V('MUL', LE, 9, LE, s='ef', w=15, m=QS | ACC)       # eased 1/4 of the gap a field (at 60 Hz)
    V('ADD', 15, LE, s=0, m=QS)
    C('JMP', 'lit')
    a.label('osc')
    # Osc: OSCA (1 + sin(2 pi T / 16 s - 0.9 i - 0.6 j)), a slow diagonal wave of looseness across the wall
    V('MUL', 4, 12, s=147, m=QS)
    V('MUL', 4, 13, 4, s=98, m=QS | ACC)                # (0.9 i + 0.6 j) / 2 pi, 1024ths of a turn
    V('MUL', 4, 4, s=16384, m=QS)
    V('ADD', 4, 4, s='tosc', m=QS | NA)
    V('SIN', 4, 4)
    V('ADD', 4, 4, s=32767, m=QS)
    V('MUL', 15, 4, s=int(round(OSCA * 32768)), w=15, m=QS)
    a.label('lit')
    # ---- the wall's mean light (Video and Osc alike): the panes in use, light / 8 (Q12, so 30 of them fit the
    # multiplier's 18 bits), summed round the lanes (31 rotate-adds, two registers in turn: every lane ends with the
    # total) x 1 / panes; then lc = light - mean (signed Q15): bright panes loosen, dark ones tighten, the wall as a
    # whole keeps its look (a black or flat input gives lc = 0 everywhere)
    V('IDX', 11)
    V('ADD', 11, 11, s='npm1', m=QS | NA)               # (panes - 1) - lane: < 0 past the wall
    V('MUL', 9, 15, s=1, w=3, m=QS)
    V('CSG', 9, 9, 11, m=CB | ZR)
    V('ADD', 8, 9, s=0, m=QS)
    SI('cnt', 'zero', 15)
    a.label('sum')
    V('ADD', 4, 8, 9, oa=1)
    V('ADD', 8, 4, 9, oa=1)
    SI('cnt', 'cnt', -1)
    C('BR', 'sum', s='cnt', m=NE)
    V('ADD', 4, 8, 9, oa=1)                             # the 31st: the sum of all 32 lanes
    V('MUL', 4, 4, s='rcp', w=15, m=QS)                 # the mean (Q15)
    V('ADD', 15, 15, 4, m=NQ)                           # lc
    # ---- k lc (Q15, signed) for the looseness
    V('MUL', 14, 15, s='kg', w=10, m=QS)
    # ---- the film word (RPQ): the row's place in the set (2 j + 1) / (2 rows) (+ 11 k lc with S7 Tint: either way
    # about the row's own colour), 12 positions, interpolated; x 0.55; none past the wall's panes
    V('ADD', 4, 13, 13)
    V('ADD', 4, 4, s=1, m=QS)
    V('MUL', 4, 4, s='rowk', m=QS)
    S('IN', 'x', w=P_S7)
    C('BR', 'tnt', s='x', m=EQ)
    V('MUL', 11, 15, s='k6t', w=10, m=QS)
    V('ADD', 4, 4, 11)
    a.label('tnt')
    V('MNX', 4, 4, s=11 * 32768, m=QS)
    V('MNX', 4, 4, s=0, m=QS | MAX)
    V('DIV', 9, 4, s=32768, w=9, m=QS)
    V('MUL', 9, 9, s=32768, m=QS)
    V('ADD', 9, 4, 9, m=NQ)                             # the fraction (Q15)
    V('ADD', 8, 4, s=32768, m=QS)                       # the next position
    for c, reg in ((0, 5), (1, 6), (2, 7)):
        V('TAB', 11, 8, s=PALB + c * PALC, w=15, m=SEL | PAL)
        V('TAB', reg, 4, s=PALB + c * PALC, w=15, m=SEL | PAL)
        V('ADD', 11, 11, reg, m=NQ)
        V('MUL', 11, 11, 9, w=15)
        V('ADD', reg, reg, 11)
    V('MUL', RPQ, 7, w=9, s='d055', m=QS)
    V('MUL', 11, 6, w=9, s='d055', m=QS)
    V('MUL', RPQ, RPQ, 11, s=256, m=QS | ACC)
    V('MUL', 11, 5, w=9, s='d055', m=QS)
    V('MUL', RPQ, RPQ, 11, s=256, m=QS | ACC)
    V('IDX', 11)
    V('ADD', 11, 11, s='npm1', m=QS | NA)               # (panes - 1) - lane: < 0 past the wall
    V('CSG', RPQ, RPQ, 11, m=CB | ZR)
    # ---- v (Q15, R4): where the pane's home is.  hy (virtual Q2, R11) = 2160 + (2 j + 1 - rows) 2 pitch
    V('ADD', 11, 13, 13)
    V('ADD', 11, 11, s='omr', m=QS)                     # 2 j + 1 - rows
    V('ADD', 11, 11, 11)
    V('MUL', 11, 11, s='pit', m=QS)
    V('ADD', 11, 11, s=2160, m=QS)                      # hy
    S('IN', 'x', w=P_S8)
    C('BR', 'mid', s='x', m=NE)
    V('MUL', 4, 11, s=31068, w=12, m=QS)                # End: hy / 1080
    C('JMP', 'vdn')
    a.label('mid')
    V('ADD', 4, 12, 12)
    V('ADD', 4, 4, s=1, m=QS)
    V('ADD', 4, 4, 4)
    V('MUL', 4, 4, s='pit', m=QS)                       # hx = (2 i + 1) 2 pitch
    V('MUL', 4, 4, s=34953, w=12, m=QS)                 # hx / 960
    V('ADD', 9, 11, s=2160, m=QS | NQ)
    V('CSG', 9, 9)
    V('MUL', 9, 9, s=62137, w=12, m=QS)                 # |hy - 540| / 540
    V('MNX', 8, 4, 9, m=MAX)
    V('MNX', 9, 4, 9)
    V('MUL', 8, 9, 8, s=12288, w=15, m=QS | ACC)        # rho = max + 3/8 min (the octagonal norm)
    V('MUL', 8, 8, s=29789, w=15, m=QS)                 # / 1.1
    V('MNX', 8, 8, s=32768, m=QS)
    V('ADD', 4, 8, s=32768, m=QS | NA)                  # 1 - min(1, rho / 1.1)
    a.label('vdn')
    V('MNX', 4, 4, s=32768, m=QS)
    V('MNX', 4, 4, s=0, m=QS | MAX)
    # ---- u = clamp(v + k lc, 0, 1); t = clamp(2 u + 3 s - 2, 0, 1); a = 0.65 t + 0.35 t^2 (R14), a^2 (R15)
    V('ADD', 4, 4, 14)
    V('MNX', 4, 4, s=32768, m=QS)
    V('MNX', 4, 4, s=0, m=QS | MAX)
    V('ADD', 4, 4, 4)
    V('ADD', 4, 4, s='s3m2', m=QS)
    V('MNX', 4, 4, s=32768, m=QS)
    V('MNX', 4, 4, s=0, m=QS | MAX)
    V('MUL', 15, 4, 4, w=15)
    V('MUL', 15, 15, s=11469, w=15, m=QS)
    V('MUL', 14, 4, 15, s=21299, w=15, m=QS | ACC)      # a
    V('MUL', 15, 14, 14, w=15)                          # a^2
    # ---- the pane's hash (R8): key = lane + 32 size + seed
    V('IDX', 8)
    V('ADD', 8, 8, s='key', m=QS)
    V('MUL', 8, 8, s=HM[0], m=QS)
    V('MUL', 8, 8, 8, w=9, m=ACC)                       # h += lo(h)^2 >> 9 (the nonlinear step)
    _round(a, 8, 2)
    # ---- the three sways: R_m (the rest, -1 .. 1), the band frequency, the phase; W = 0.75 R + 0.25 sin; a W
    # m = 0: the turn -> R7; m = 1: x -> R6; m = 2: y -> R5
    for m_, (ph, dst) in enumerate(((PH1, 7), (PH2, 6), (PH3, 5))):
        _round(a, 8, 3 + 2 * m_)
        _top(a, dst, 8)                                 # R
        _round(a, 8, 4 + 2 * m_)
        V('ADD', 9, ph, 8)                              # the phase + the pane's own
        V('SIN', 9, 9)
        V('ADD', 9, 9, dst, m=DQ)
        V('ADD', dst, 9, dst)                           # 4 W = 3 R + sin
        V('MUL', dst, dst, 14, w=15)                    # 4 a W
        # the frequency from the hash's low bits, and the phase step (after this field's pose)
        V('MUL', 9, 8, s=1, w=2, m=QS)
        V('MUL', 9, 9, s=FQH, w=15, m=QS)
        V('ADD', 9, 9, s=FQC, m=QS)
        V('MUL', ph, 9, ph, s='RT', w=12, m=QS | ACC)
    V('MUL', 7, 7, s='TM', w=10, m=QS)                  # turn = a W1 TMAX (turns Q24)
    V('MUL', 6, 6, s='SP', w=15, m=QS)                  # dx = a W2 SMAX pitch (virtual Q2)
    V('MUL', 5, 5, s='SP', w=15, m=QS)
    V('MUL', 5, 15, 5, s='SG', w=15, m=QS | ACC)        # dy + 0.2 a^2 pitch
    # ---- the centre: X = (2 i + 1) HX + dx vx; Y = CYR + (2 j + 1 - rows) HY + dy vy (real Q2; the grid exact)
    V('ADD', 11, 12, 12)
    V('ADD', 11, 11, s=1, m=QS)
    V('MUL', RX, 6, s='vx', w=10, m=QS)
    V('MUL', RX, 11, RX, s='HX', m=QS | ACC)
    V('ADD', 11, 13, 13)
    V('ADD', 11, 11, s='omr', m=QS)
    V('MUL', RY, 5, s='vy', w=10, m=QS)
    V('MUL', RY, 11, RY, s='HY', m=QS | ACC)
    V('ADD', RY, RY, s='CYR', m=QS)
    # ---- cos / sin of the turn, each the sum of two samples a quarter cell either side (exactly 2 / 0 at no turn),
    # x pitch: P = h cos, Q = h sin (h = 2 pitch, virtual Q2); U = P + Q, D = P - Q, in real px / lines Q2
    V('ADD', 11, 7, s=8192, m=QS)
    V('ADD', 7, 7, s=8192, m=QS | NQ)
    V('SIN', 8, 11, m=COS)
    V('SIN', 9, 7, m=COS)
    V('ADD', 8, 8, 9)
    V('SIN', 9, 11)
    V('SIN', 12, 7)
    V('ADD', 9, 9, 12)
    V('MUL', 8, 8, s='pit', w=15, m=QS)
    V('MUL', 9, 9, s='pit', w=15, m=QS)
    V('ADD', 11, 8, 9)                                  # U
    V('ADD', 12, 8, 9, m=NQ)                            # D
    V('MUL', RUX, 11, s='vx', w=10, m=QS)
    V('MUL', RUY, 11, s='vy', w=10, m=QS)
    V('MUL', RDX, 12, s='vx', w=10, m=QS)
    V('MUL', RDY, 12, s='vy', w=10, m=QS)
    S('ADD', 'first', 'zero', s='zero', m=QS)
    C('JMP', 'main')

    # ---------------------------------------------------------------- fs: the field's scalars
    a.label('fs')
    S('IN', 'vx', w=P_VX)
    S('IN', 'vy', w=P_VY)
    # glides of K2, K3 and P12 (Q6, always on): 1/8 of the gap a field (1/4 at 24 - 30 fields a second); the first
    # field takes the knobs as they are
    S('IN', 'y', w=P_GF)
    C('BR', 'gl', s='first', m=EQ)
    SI('y', 'zero', 4096)
    a.label('gl')
    for port, g in ((P_K2, 'gk2'), (P_K3, 'gk3'), (P_P12, 'gpp')):
        S('IN', 'x', w=port)
        SM('x', 'x', 64, w=0)
        S('ADD', 'x', 'x', s=g, m=QS | NQ)
        S('MUL', g, 'x', s='y', w=12, m=QS | ACC)
    # K1 Size: the wall (pitch, columns, rows) from the decoded size
    S('IN', 'z', w=P_SZ)
    S('TAB', 'pit', 'z', s=UT['PIT'], w=0)
    S('TAB', 'cols', 'z', s=UT['COLS'], w=0)
    S('TAB', 'y', 'z', s=UT['ROWS'], w=0)
    S('TAB', 'rowk', 'z', s=UT['ROWK'], w=0)
    S('TAB', 'rcp', 'z', s=UT['RCP'], w=0)
    S('MUL', 'npm1', 'cols', s='y', m=QS)
    SI('npm1', 'npm1', -1)
    SI('omr', 'zero', 1)
    S('ADD', 'omr', 'omr', s='y', m=QS | NQ)            # 1 - rows
    SM('key', 'z', 32, w=0)
    SI('key', 'key', SEED)
    S('MUL', 'HX', 'pit', s='vx', w=9, m=QS)            # the half-size 2 pitch in real px / lines Q2 (the grid's
    S('MUL', 'HY', 'pit', s='vy', w=9, m=QS)            # step)
    S('MUL', 'CYR', 'vy', s=2160, w=10, m=QS)           # the picture's middle, real lines Q2
    SM('pq', 'pit', 0.25)
    # K2 Turn: TMAX 0 .. 100 degrees (turn = rnd(4 a W x TM, 10), turns Q24); K3 Scatter: SMAX 0 .. 1 x pitch
    # (Q2 virtual: SP = SMAX x pitch, for 4 a W); the sag 0.2 x 4 pitch
    SM('TM', 'gk2', 100.0 / 360 * TURN / 128 / 65472)
    S('MUL', 'SP', 'gk3', s='pq', w=14, m=QS)
    SM('SG', 'pit', 0.8)
    # P12 Disorder: s3m2 = 3 s - 2 (Q15)
    SM('x', 'gpp', 0.5015)
    S('ADD', 'x', 'x', s='gpp', m=QS)
    SI('s3m2', 'x', -32768)
    SI('s3m2', 's3m2', -32768)
    # K6: k (Q10) for the looseness (u = v + k lc: 2 k lc on t's scale), k x 11 (Q10) for Tint (the set's length)
    S('IN', 'x', w=P_K6)
    SM('kg', 'x', GAIN / 2 * 1024 / 1023.0)
    SM('k6t', 'x', 11.0 * 1024 / 1023.0)
    # K5 Speed: the rate 0.25 .. 4 (Q12, 17 entries interpolated); RT = rate x the field period / 4 us
    S('IN', 'x', w=P_K5)
    SM('y', 'x', 32, w=0)
    S('DIV', 'z', 'x', s=64, m=QS)
    S('MUL', 'z', 'z', s=64, m=QS)
    S('ADD', 'z', 'x', s='z', m=QS | NQ)               # the fraction (Q6)
    S('TAB', 'x', 'y', s=UT['RATE'], w=11)
    SI('y', 'y', 2048)
    S('TAB', 'y', 'y', s=UT['RATE'], w=11)
    S('ADD', 'y', 'y', s='x', m=QS | NQ)
    S('MUL', 'y', 'y', s='z', w=6, m=QS)
    S('ADD', 'x', 'x', s='y', m=QS)
    S('IN', 'y', w=P_TF)
    S('MUL', 'RT', 'x', s='y', w=14, m=QS)
    # the camera's ease: 1/4 of the gap a field at 60 Hz (Q15, by the field period)
    SM('ef', 'y', 0.25 * 32768 / 16683.0)
    # the Osc wave's clock: 1/16 turn a second x the rate
    SM('x', 'RT', 2.0 ** 24 * 4e-6 / 16)
    S('ADD', 'tosc', 'tosc', s='x', m=QS)
    C('RET')
    return a


# --------------------------------------------------------------------------------------------------------------
# emulator (bit-exact to the RTL's instruction semantics; counts the RTL's clocks approximately).  numpy over lanes.
# --------------------------------------------------------------------------------------------------------------
CRAM_NP = np.array(CRAM, np.int64) if np is not None else None
LANES = np.arange(32) if np is not None else None


class VE:
    CLK_S, CLK_C = 14, 4

    def __init__(self, asm=None, rf_init=None):
        self.asm = asm or PROGRAM()
        self.code = self.asm.finish()
        self.rf = np.zeros((16, 32), np.int64)
        if rf_init is not None:
            for r in range(len(rf_init)):
                self.rf[r] = vsx(rf_init[r])
        self.sc = [sx(v) for v in self.asm.sinit]
        self.st = [0] * 512
        self.inp = [0] * 32
        self.out = [0] * 8
        self.cam = [0] * 64                            # the camera words the fabric shows at each pointer
        self.pc = 0
        self.lr = 0
        self.light = 0
        self.pal = 0
        self.clk = 0
        self.gend_clk = 0
        self.lanes = 32

    def vclk(self, op, m, w):
        """The RTL's clocks for a vector instruction (approximate: issue + the drain)."""
        n = self.lanes
        if op == 1:
            return 6 * n + 16                          # MUL: the serial multiplier, 6 clocks an element
        if op == 4:                                    # DIV: one divider, 26 (w = 9: 11) clocks an element
            return (11 if w == 9 else 26) * n + 12
        fast = (op in (0, 2) and m & 1) or (op == 3 and not m & 1) or op in (5, 6, 7, 8)
        return (n if fast else 2 * n) + 14

    def S(self, name):
        return self.sc[self.asm.sc[name]]

    def setS(self, name, v):
        self.sc[self.asm.sc[name]] = sx(v)

    def field(self, maxinstr=400000):
        """Run to the next WAIT (the first call runs from reset through the first WAIT)."""
        n = 0
        self.clk = 0
        while True:
            n += 1
            assert n < maxinstr, 'runaway at pc %d' % self.pc
            iw = self.code[self.pc]
            self.pc += 1
            if self.exec(iw):
                return

    def umem(self, a):
        if a < len(self.code):
            return self.code[a]
        if TBASE <= a < TBASE + len(UTAB):
            return UTAB[a - TBASE]
        if a >= SBASE:
            return self.sc[a - SBASE] & M24
        return 0

    def exec(self, iw):
        sc = iw >> 31
        op = (iw >> 27) & 15
        sidx = (iw >> 9) & 63
        w = (iw >> 4) & 31
        m = iw & 15
        if op == 15:
            sub = (iw >> 24) & 7
            tgt = (iw >> 15) & 511
            sv = self.sc[sidx]
            self.clk += self.CLK_C
            if sub == 0:
                self.pc = tgt
            elif sub == 1:
                self.lr = self.pc
                self.pc = tgt
            elif sub == 2:
                self.pc = self.lr
            elif sub == 3:
                if (sv < 0, sv >= 0, sv == 0, sv != 0)[m & 3]:
                    self.pc = tgt
            elif sub == 4:
                return True
            elif sub == 5:
                self.gend_clk = self.clk
            return False
        sv = self.sc[sidx]
        if sc:
            d = (iw >> 21) & 63
            A = self.sc[(iw >> 15) & 63]
            B = self.sc[d]
            self.clk += 34 if op == 4 else 24 if op in (1, 14) else self.CLK_S
            if op == 12:
                if w == P_CAM:
                    self.sc[d] = sx(self.cam[self.out[Q_CP] & 63] & 0xFFFF)
                else:
                    self.sc[d] = sx(self.inp[w])
            elif op == 13:
                self.out[w] = A
            elif op == 7:
                idx = (A >> w) & 127
                word = self.umem(TBASE + ((sidx + (idx >> 1)) & 63))
                self.sc[d] = (word >> 16) & 0xFFFF if idx & 1 else word & 0xFFFF
            elif op == 8:
                imm = ((sidx << 5) | w) << (5 if m & 4 else 0)
                self.sc[d] = sx(A - imm if m & NQ else A + imm)
            elif op == 14:
                k = sx((sidx << 4) | m, 10)
                self.sc[d] = sx(rnd(lo18(A) * k, w))
            else:
                r = self.alu(op, np.array([A], np.int64), np.array([B], np.int64), sv, w, m, sidx,
                             np.array([0], np.int64))
                self.sc[d] = int(r[0])
            return False
        d = (iw >> 23) & 15
        ai = (iw >> 19) & 15
        bi = (iw >> 15) & 15
        rf = self.rf
        self.clk += self.vclk(op, m, w)
        if op == 9:                                    # OUTS
            nb = 1 if m & NB else 0
            for e in range(32):
                ea = (e + nb) & 31
                A, B = int(rf[ai][ea]), int(rf[bi][ea])
                if m & FMT:
                    v = ((B & 0xFF) << 24) | (A & 0xFFFFFF)
                else:
                    v = ((A & 0xFFFF) << 16) | (B & 0xFFFF)
                self.st[e * 16 + (w & 15)] = v
            return False
        if op == 0:
            oa = (0, 1, -1, 0)[w & 3]
            ob = (0, 1, -1, 0)[(w >> 2) & 3]
            A = rf[ai][(LANES + oa) & 31]
            B = rf[bi][(LANES + ob) & 31]
        else:
            A = rf[ai].copy()
            B = rf[bi].copy()
        rf[d] = self.alu(op, A, B, sv, w, m, sidx, LANES)
        return False

    def alu(self, op, A, B, sv, w, m, sidx, E):
        if op == 0:                                    # ADD
            q = np.full_like(A, sv) if m & QS else B
            if m & DQ:
                q = 2 * q
            return vsx((-A if m & NA else A) + (-q if m & NQ else q))
        if op == 1:                                    # MUL
            q = np.full_like(A, sv) if m & QS else B
            fa = vhi18(A) if m & AH else vsx(A, 18)
            fb = vhi18(q) if m & QH else vsx(q, 18)
            acc = ((B if m & QS else A) if m & ACC else 0)
            return vsx(vrnd(fa * fb, w) + acc)
        if op == 2:                                    # MNX
            q = np.full_like(A, sv) if m & QS else B
            return np.maximum(A, q) if m & MAX else np.minimum(A, q)
        if op == 3:                                    # CSG
            c = B if m & CB else A
            alt = np.zeros_like(A) if m & ZR else vsx(-A)
            return np.where(c < 0, alt, A)
        if op == 4:                                    # DIV (w = 9: a 9-bit quotient, saturating past it)
            nn = np.full_like(A, sv) if m & NS else A
            q = np.full_like(A, sv) if m & QS else B
            an, aq = np.abs(nn), np.abs(q)
            ww = 0 if w == 9 else w
            if w == 9:
                sat = (aq == 0) | ((an >> 9) >= aq)
            else:
                sat = (aq == 0) | (((an << w) >> 24) >= aq)
            v = np.where(sat, (1 << 23) - 1, np.minimum((an << ww) // np.maximum(aq, 1), (1 << 23) - 1))
            return np.where((nn < 0) != (q < 0), -v, v)
        if op == 5:                                    # FLT
            u = np.where(A >= 0, A, ~A)
            p = np.zeros_like(A)
            for b in range(24):
                p = np.where(u >> b, b + 1, p)
            e = np.clip(p - 9, 0, 14)
            mm = np.where(e < 2, A << np.maximum(2 - e, 0), A >> np.maximum(e - 2, 0))
            return (e << 12) | (mm & 0xFFF)
        if op == 6:                                    # SIN
            x = (A + (1 << 22)) & M24 if m & COS else A & M24
            q = x >> 22
            j = (x >> 14) & 255
            v = CRAM_NP[np.where(q & 1, 255 - j, j)]
            return np.where(q & 2, -v, v)
        if op == 7:                                    # TAB (vector)
            ad = (sidx * 8 + (A >> w) + (12 * self.pal if m & PAL else 0)) & 511
            v = CRAM_NP[ad]
            if m & SEL:
                v = v >> 8 if self.light else v & 255
            return v
        if op == 8:                                    # IDX
            return np.array(E, np.int64).copy()
        raise ValueError('op %d' % op)


def vhd_table(name, depth, width, vals):
    lines = ["    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (name.lower(), depth - 1,
                                                                                    width - 1),
             "    constant %s : t_%s := (" % (name, name.lower())]
    mask = (1 << width) - 1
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


def exp_table():
    """Transmittance 1023 x 10^(-2 i / 128) for density 2 i units (256 entries x 10 bits)."""
    vals = [int(round(1023 * 10 ** (-2.0 * i / DU))) for i in range(256)]
    return vhd_table("C_SC_EXP", 256, 10, vals)


# power-up: every register 0 (the boot computes the first field before the first WAIT: the hero at T = 0)
RF_INIT = None


def main():
    a = PROGRAM()
    code = a.finish()
    umem = code + [0] * (TBASE - len(code)) + UTAB + [0] * (SBASE - TBASE - len(UTAB)) + a.sinit
    assert len(umem) == 512
    rf = [0] * 512
    cc = [class_consts(c) for c in range(7)]
    keys = ['PY4', 'FRX', 'FRY', 'FBX', 'FBY', 'ABD', 'K16', 'SPX', 'SPY', 'VXQ', 'VYQ']
    parts = ["-- Generated by schotter.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package schotter_pkg is",
             vhd_table("C_SC_UMEM", 512, 32, umem), vhd_table("C_SC_CRAM", 512, 16, CRAM),
             vhd_table("C_SC_RFI", 512, 24, rf),
             int_table("C_SC_TF", TF_US, 0, 65535), int_table("C_SC_TCLASS", TCLASS, 0, 7)]
    for k in keys:
        parts.append(int_table("C_SC_" + k, [cc[c][k] for c in range(7)] + [0], 0, (1 << 23) - 1))
    parts += [exp_table(), "end package schotter_pkg;", ""]
    with open(os.path.join(HERE, "schotter_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
