#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
BATON v0.1.0 (Acetate) - build hook.  Writes baton_pkg.vhd next to this file (pure python, run by the builder with the
system python3).  The integer model (.acetate_work/rb_baton/imodel.py) imports this file: VE below is the bit-exact
emulator of the per-field vector engine (Bouquet's engine, baton_ve.vhd), so the model and the RTL run one microprogram.

THE PICTURE.  Edgerton's strobe photograph of twirled batons.  Up to five lanes a side throw batons from the right
hand across to the left one (Cascade: the fold shows that part as its mirror image, the other hand's throw coming
back) or straight up and down (Columns).  A baton's middle flies on a parabola, it turns at a steady rate (alternate
throws of a lane the other way), and a strobe on its own clock catches it: the present baton (a bold rod with a bead
at each end) and its last K flashes (thin rods), with film stretched from each drawn state to the next of the same
throw (a pane that fades with age).  Nothing is integrated: every pose is the closed form from the time into the
lane's throw.

ELEMENTS.  32 a side (24 at SD): lane i of nL takes P = floor(32 / nL) of them (the present + K = P - 1 flashes):
element e = i P + j, j = 0 the present, j = 1 .. K the flashes newest to oldest.  Bouquet's Fan window per element:
E := end A, B := end B; rod E -> B (the baton: half-width 2.6 for the present, 1.3 for a flash), a bead at B (r 5.5,
the present only), a bead at E (r 10, the present only: the window's seventh slot), and the quad (E, B, B', E') to the
next element = the web (zero across a catch, to a state in the hand, at a lane's last element).

STATE (scalars, 5 lanes always): v_i = +-(u_i + 1), u_i the time into lane i's current throw (TU = 16 us), the sign the
throw's parity; ts the time since the last strobe flash.  Per field: u += step (tf x the K5 rate), past the lane's
cycle (Tf + 0.12 s) the next throw; ts mod the strobe period.

VECTOR ENGINE (Bouquet's, the trail ring removed, six film sets).  Every vector instruction runs over 32 elements.
  RF    512 x 24  16 vector registers x 32 elements
  UMEM  512 x 32  microcode 0..399, tables 400..447 (16-bit entries, two a word), 64 scalars 448..511 (24-bit)
  CRAM  512 x 16  quarter sine 0..255 (Q15, mid-cell); films 256..471 (channel c, set p, position i at
                  256 + 72 c + 12 p + i: f = i / 12 for i <= 10, f = 1 at i = 11; Light byte 15:8, Gel byte 7:0);
                  q = sqrt(1 - 0.66 f) at 472 + 12 f; the lanes' start angles at 488 + i (turns Q16)
Instruction word: [31] scalar, [30:27] op;
  vector  [26:23] d, [22:19] a, [18:15] b, [14:9] s, [8:4] w, [3:0] m
  scalar  [26:21] d, [20:15] a, [14:9] s, [8:4] w, [3:0] m   (A = S[a], B = S[d], Sv = S[s])
  control op 15: [26:24] sub (0 JMP, 1 CALL, 2 RET, 3 BR, 4 WAIT, 5 GEND), [23:15] target, [14:9] s, [3:0] m
  scalar op 8 = ADDI: A +- ({s, w} << (m2 ? 5 : 0));  scalar op 14 = MULI: rnd(lo(A) x signed {s, m}, w)
  vector TAB: CRAM[8 s + (w3 ? A >> 15 : A >> 2) (+ 12 x set)]; scalar TAB: UMEM table entry (A >> w) & 127
24-bit two's complement, wrapping.  hi(x) = (x >> 6) | (x[5:0] != 0) (jammed top 18 bits), lo(x) = x[17:0].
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
PALS = [   # round 19's six sets: Dusk, Garden, Ember, Ice, Neon, Prism
    [(0.0, (1.00, 0.84, 0.30)), (0.25, (0.99, 0.58, 0.34)), (0.5, (0.95, 0.40, 0.58)),
     (0.75, (0.64, 0.46, 0.92)), (1.0, (0.36, 0.62, 0.98))],
    [(0.0, (0.95, 0.40, 0.56)), (0.25, (0.99, 0.58, 0.32)), (0.5, (0.99, 0.86, 0.30)),
     (0.75, (0.48, 0.80, 0.42)), (1.0, (0.26, 0.68, 0.82))],
    [(0.0, (1.00, 0.90, 0.40)), (0.35, (0.99, 0.60, 0.22)), (0.7, (0.90, 0.26, 0.26)), (1.0, (0.58, 0.18, 0.46))],
    [(0.0, (0.55, 0.95, 0.92)), (0.4, (0.40, 0.70, 0.98)), (0.75, (0.52, 0.46, 0.95)), (1.0, (0.85, 0.50, 0.92))],
    [(0.0, (0.20, 0.95, 0.85)), (0.3, (0.30, 0.55, 1.00)), (0.55, (0.80, 0.35, 0.98)), (0.8, (1.00, 0.35, 0.60)),
     (1.0, (1.00, 0.72, 0.25))],
    [(0.0, (0.98, 0.30, 0.36)), (0.2, (1.00, 0.62, 0.22)), (0.4, (0.98, 0.90, 0.30)), (0.6, (0.36, 0.84, 0.48)),
     (0.8, (0.28, 0.62, 0.98)), (1.0, (0.66, 0.40, 0.95))],
]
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
    g = int(round(-math.log10(min(max(v, 0.03), 1.0)) * GEL_B))
    lt = int(round(v * LIGHT_B))
    assert 0 <= g < 256 and 0 <= lt < 256, (v, g, lt)
    return g | (lt << 8)


def pos_f(i):
    """The film position's lane place f: i / 12 (i <= 10), 1 at i = 11 (12 f takes 0, 3, 4, 6, 8, 9, 12 only)."""
    return 1.0 if i == 11 else i / 12.0


G_PX = 2400.0                   # gravity, virtual px / s^2
QDROP = 0.66                    # lane f's height: Hmax (1 - 0.66 f)
TU_US = 16                      # the time unit (us)
TU_S = 1e6 / TU_US              # TU a second
QT = [int(round(32767 * math.sqrt(1 - QDROP * k / 12.0))) for k in range(13)]   # q at 12 f = 0 .. 12 (Q15)
A0 = [int(round(((-1.2 + 0.9 * i) / (2 * math.pi)) % 1.0 * 65536)) & 0xFFFF for i in range(5)]   # turns Q16


def cram():
    t = [int(round(32767 * math.sin(math.pi / 2 * (i + 0.5) / 256))) for i in range(256)]
    for c in range(3):
        for p in range(NPAL):
            for i in range(NPOS):
                t.append(film_word(pal_rgb(p, pos_f(i))[c]))
    assert len(t) == 472
    t += QT + [0] * 3                          # 472 .. 484 q, 485 .. 487 spare
    assert len(t) == 488
    t += A0
    t += [0] * (512 - len(t))
    assert len(t) == 512
    return t


CRAM = cram()
PALB = 256 // 8                 # + 9 per channel (72 words); the set (x 12) is added by TAB's PAL mode
PALC = 72 // 8
QTB = 472 // 8                  # TAB base of q (index 12 f)
A0B = 488 // 8                  # TAB base of the start angles (index the lane)

# per timing ID: field period (us), class (for the virtual -> real scales)
FIELD_HZ = [59.94, 50.0, 59.94, 24.0, 59.94, 50.0, 59.94, 30.0, 50.0, 23.976, 60.0, 25.0, 50.0, 29.97, 60.0, 60.0]
TF_US = [int(round(1e6 / f)) for f in FIELD_HZ]
TCLASS = [3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0]
VXS = [1.0, 1.0, 2 / 3, 0.5, 0.5, 0.5, 0.5]                      # real px per virtual px
VYS = [1.0, 0.5, 2 / 3, 256 / 1138, 256 / 960, 256 / 576, 256 / 480]   # real lines per virtual line
# the geometry (virtual px): rods' half-widths (a flash; the present twice), the beads' radii
R_ROD, R_BEAD, R_BIG = 1.3, 5.5, 10.0
Y_HAND = 1050.0
NE_HD, NE_SD = 32, 24           # elements a side (SD: 24 windows of 28 clocks fit the 858-clock line)


def class_consts(c):
    """The line engine's per-class constants (the RTL's package): real px / lines Q2.  The rods' nibs are what the
    engine's SM gives from VX / VY (rx, ry: they must agree; the present's are twice them)."""
    vx, vy = VXS[c], VYS[c]
    qx, qy = vq(c)
    q2 = lambda v: int(round(4 * v))
    return dict(FRX=sm_val(qx, R_ROD * 4 / 1024.0), FRY=sm_val(qy, R_ROD * 4 / 1024.0),
                FBX=q2(R_BEAD * vx), FBY=q2(R_BEAD * vy), ABD=q2(R_BEAD * math.sqrt(2) * vx),
                FBX2=q2(R_BIG * vx), FBY2=q2(R_BIG * vy), ABD2=q2(R_BIG * math.sqrt(2) * vx),
                K16=int(round(16 * vx / vy)), VXQ=qx, VYQ=qy)


UT = {}


def tmax_s(k1):
    """The tallest throw's flight time (s) at K1: Hmax = 300 .. 1000 px, Tmax = 2 sqrt(2 g Hmax) / g."""
    hmax = 300.0 + 700.0 * k1 / 1023.0
    return 2.0 * math.sqrt(2 * G_PX * hmax) / G_PX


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
    # K1: Tmax / 2 (TU) at K1 = 32 i, 33 entries, interpolated over the glided K1 (Q6 >> 11)
    add('TM2', [int(round(tmax_s(32 * i) * TU_S / 2)) for i in range(33)])
    # K2: the strobe period (TU) at K2 = 32 i: 5 x 7.2^(K2 / 1023) flashes a second, interpolated (K2 >> 5)
    add('DTS', [int(round(TU_S / (5.0 * 7.2 ** (32 * i / 1023.0)))) for i in range(33)])
    # q = sqrt(1 - 0.66 f) (Q15) at 12 f = 0 .. 12: the lane's speed against the tallest
    add('Q', QT)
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
# IN ports: the raw knobs, the glide factor (Q12: 4096 = none, S7 off; 256 = 1/16 a field; 512 at 24 - 30 fields a
# second), the field-latched Pattern / Source, the field period (us), the elements a side (32, SD 24), the class's
# virtual -> real scales (Q10) and the camera's two counts
P_K1, P_K2, P_K3, P_GF, P_K5, P_K6, P_P12 = range(7)
P_S8, P_S11, P_TF, P_NE, P_VX, P_VY, P_CS0, P_CSO = 8, 9, 10, 11, 13, 14, 15, 16
Q_N = 0                                 # OUT ports: the elements drawn a side


def vq(c):
    """The class's virtual -> real scales, Q10 (the VX / VY ports)."""
    return int(round(1024 * VXS[c])), int(round(1024 * VYS[c]))


# the TOML defaults (K2: 8 flashes a second, the page's 13 flashes' 1.13 s in 9 flashes)
DEFAULTS = dict(k1=880, k2=244, k3=512, k4=1, k5=389, k6=1023, p12=409)


def set_ports(ve, tid=14, s8=0, s11=0, k1=880, k2=244, k3=512, k5=389, k6=1023, p12=409, s7=1, cam=(0, 0)):
    """The IN ports as the fabric presents them (baton.vhd p_vctl)."""
    c = TCLASS[tid]
    slow = tid in (3, 7, 9, 11, 13)
    P = ve.inp
    P[P_K1], P[P_K2], P[P_K3], P[P_K5], P[P_K6], P[P_P12] = k1, k2, k3, k5, k6, p12
    P[P_GF] = 4096 if not s7 else (512 if slow else 256)
    P[P_S8], P[P_S11] = s8, s11
    P[P_TF] = TF_US[tid]
    P[P_NE] = NE_SD if c >= 3 else NE_HD
    P[P_VX], P[P_VY] = vq(c)
    P[P_CS0], P[P_CSO] = cam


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
        if op == 'ADD':
            w |= OFF[oa] | (OFF[ob] << 2)
        sv = s if op == 'TAB' else self.s(s)
        self.code.append((OPS.index(op) << 27) | (d << 23) | (a << 19) | (b << 15) | (sv << 9) | (w << 4) | m)

    def S(self, op, d, a=0, s=0, w=0, m=0):
        assert op != 'MUL' or w <= 15, w
        assert op != 'TAB' or w in (0, 5, 11), w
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
# the registers the picture's pass (prep) leaves for the next geometry pass
R_EX, R_EY, R_BX, R_BY, R_POS, R_GV, R_W6, R_W7, R_PRF = 9, 10, 12, 13, 4, 5, 11, 2, 8
# power-up: the integer model at the page's hero (.acetate_work/rb_baton/hero.py: the concept's t = 11.37 s + 90 fields
# at the default Time, black input): the lanes' v = +-(u + 1) (TU) and the strobe's phase
HERO_V = [93284, -74973, 1402, -31998, 62594]
HERO_TS = 171


def _sl(a, dx, dy):
    """The slope dx / dy (Q2) -> dy = the float slope {e, m} (Q12.12, saturating)."""
    a.V('DIV', dx, dx, dy, w=12)
    a.V('FLT', dy, dx)


def _weight(a, films, dens, dst, tmp):
    """dst = the packed signed film weight w_r + 256 w_g + 65536 w_b, w_c = rnd(film_c x density, 9) (128 units a
    decade); dens a register (Q8)."""
    r, g, b = films
    a.V('MUL', dst, b, dens, w=9)
    a.V('MUL', tmp, g, dens, w=9)
    a.V('MUL', dst, dst, tmp, s=256, m=QS | ACC)
    a.V('MUL', tmp, r, dens, w=9)
    a.V('MUL', dst, dst, tmp, s=256, m=QS | ACC)


def PROGRAM(hero_v=None, hero_ts=None):
    a = Asm()
    V, S, C, SI, SM = a.V, a.S, a.C, a.SI, a.SM
    hv = HERO_V if hero_v is None else hero_v
    a.scal('zero', 0)
    a.scal('first', 1)
    a.scal('gk1', DEFAULTS['k1'] * 64)
    a.scal('gpp', DEFAULTS['p12'] * 64)
    a.scal('AL', 0)
    a.scal('tosc', 0)
    a.scal('ts', HERO_TS if hero_ts is None else hero_ts)
    for i in range(5):
        a.scal('v%d' % i, hv[i])

    C('JMP', 'boot')

    # ================================================================ per field: the geometry pass (the vblank)
    # in: E (R9, R10), B (R12, R13) real px Q2 from the centre; POS (R4, the film position x 4); GV (R5, the web's
    # gain, 0 = none); W6 (R11, the rod's film), W7 (R2, the small bead's); PRF (R8: 32768 for the present, < 0 else)
    a.label('main')
    C('WAIT')
    S('OUT', 'x', 'N', w=Q_N)
    V('OUTS', 0, R_EY, R_EX, w=0)                       # E
    V('OUTS', 0, R_BY, R_BX, w=1)                       # B
    V('OUTS', 0, R_EY, R_EX, w=2, m=NB)                 # E'
    V('OUTS', 0, R_BY, R_BX, w=3, m=NB)                 # B'
    V('OUTS', 0, R_W6, R_W6, w=6, m=FMT)                # the rod's film
    V('OUTS', 0, R_W7, R_W7, w=7, m=FMT)                # the small bead's (B)
    V('CSG', 0, R_W6, R_PRF, m=CB | ZR)                 # the big bead's (E): the present's rod film
    V('OUTS', 0, 0, 0, w=8, m=FMT)
    # the edges: E -> B (the rod), E -> B' (the web's diagonal); the triangle (E, B, B'), twice its area (4 px^2)
    V('ADD', 0, R_BX, R_EX, m=NQ)
    V('ADD', 1, R_BY, R_EY, m=NQ)
    V('ADD', 2, R_BX, R_EX, m=NQ, oa=1)
    V('ADD', 3, R_BY, R_EY, m=NQ, oa=1)
    V('MUL', 6, 0, 3, w=6)
    V('MUL', 7, 1, 2, w=6)
    V('ADD', 6, 6, 7, m=NQ)                             # T1
    # the rod: {slope, half-width}; half-width = rx + ry |s|, the present's twice with bit 15 set (its nib twice)
    V('DIV', 0, 0, 1, w=12)
    V('FLT', 1, 0)
    V('CSG', 0, 0)
    V('MUL', 0, 0, s='ry', w=6, m=QS | AH)
    V('ADD', 0, 0, s='rx', m=QS)
    V('CSG', 7, 0, R_PRF, m=CB | ZR)
    V('ADD', 0, 0, 7)
    V('MNX', 0, 0, s=32767, m=QS)
    V('CSG', 7, R_PRF, m=ZR)
    V('ADD', 0, 0, 7)
    V('OUTS', 0, 1, 0, w=5)
    # E -> E', B -> B'; the triangle (E, B', E')
    V('ADD', 0, R_EX, R_EX, m=NQ, oa=1)
    V('ADD', 1, R_EY, R_EY, m=NQ, oa=1)
    V('ADD', 7, R_BX, R_BX, m=NQ, oa=1)
    V('ADD', 8, R_BY, R_BY, m=NQ, oa=1)                 # (R8: PRF is spent)
    V('MUL', 9, 2, 1, w=6)
    V('MUL', 10, 3, 0, w=6)
    V('ADD', 9, 9, 10, m=NQ)                            # T2
    _sl(a, 0, 1)                                        # f2 (E -> E')
    _sl(a, 7, 8)                                        # f4 (B -> B')
    V('OUTS', 0, 1, 8, w=13)
    _sl(a, 2, 3)                                        # f5 (E -> B')
    V('OUTS', 0, 3, 3, w=14)
    # the web's density clamp(M / net area, 0.13, 0.5) x the gain (0.3 + 0.7 fade; 0 = no web)
    V('ADD', 0, 6, 9)
    V('CSG', 0, 0)
    V('DIV', 0, 0, 0, s='CQ', w=9, m=NS)
    V('MNX', 0, 0, s=128, m=QS)
    V('MNX', 0, 0, s=33, m=QS | MAX)
    V('MUL', 0, 0, R_GV, w=8)
    V('TAB', 1, R_POS, s=PALB, w=2, m=SEL | PAL)
    V('TAB', 2, R_POS, s=PALB + PALC, w=2, m=SEL | PAL)
    V('TAB', 3, R_POS, s=PALB + 2 * PALC, w=2, m=SEL | PAL)
    _weight(a, (1, 2, 3), 0, 7, 8)                      # Pq
    V('CSG', 10, 7, 6, m=CB)                            # Pq1, by T1's side
    V('CSG', 11, 7, 9, m=CB)                            # Pq2, by T2's side
    V('ADD', 0, 11, s=0, m=QS | NA)                     # E -> E': -Pq2
    V('OUTS', 0, 0, 0, w=9, m=FMT)
    V('ADD', 0, 10, 11, m=NQ, ob=-1)                    # E -> B: Pq1 - Pq2[k-1]
    V('OUTS', 0, 0, 0, w=10, m=FMT)
    V('OUTS', 0, 10, 10, w=11, m=FMT)                   # B -> B': Pq1
    V('ADD', 0, 11, 10, m=NQ)                           # E -> B': Pq2 - Pq1
    V('OUTS', 0, 0, 0, w=12, m=FMT)
    C('GEND')

    # ================================================================ the picture: the field's scalars, the next poses
    C('CALL', 'fs')
    C('CALL', 'prep')
    C('JMP', 'main')

    a.label('boot')
    C('CALL', 'fs')
    C('CALL', 'prep')
    S('ADD', 'first', 'zero', s='zero', m=QS)
    C('JMP', 'main')

    # ---------------------------------------------------------------- fs: the field's scalars
    a.label('fs')
    S('IN', 'tf', w=P_TF)
    # the glides of K1 and P12 (Q6): S7 eases 1/16 of the gap a field (1/8 at 24 - 30 fields a second); the first
    # field takes the knobs as they are
    S('IN', 'gf', w=P_GF)
    C('BR', 'gl', s='first', m=EQ)
    SI('gf', 'zero', 4096)
    a.label('gl')
    for port, g in ((P_K1, 'gk1'), (P_P12, 'gpp')):
        S('IN', 'x', w=port)
        SM('x', 'x', 64, w=0)
        S('ADD', 'x', 'x', s=g, m=QS | NQ)
        S('MUL', g, 'x', s='gf', w=12, m=QS | ACC)
    # the class's scales: the webs' film amount, the flash rods' half-width, the hands' y
    S('IN', 'vx', w=P_VX)
    S('IN', 'vy', w=P_VY)
    S('MUL', 'y', 'vx', s='vy', w=10, m=QS)
    SI('x', 'zero', 750)
    S('MUL', 'CQ', 'y', s='x', m=QS)                    # 128 x 6000 x vx vy: density Q8 = CQ / |T1 + T2|
    SM('rx', 'vx', R_ROD * 4 / 1024.0)
    SM('ry', 'vy', R_ROD * 4 / 1024.0)
    SI('x', 'zero', 4192)
    SI('x', 'x', 8)
    S('MUL', 'YH4', 'vy', s='x', w=10, m=QS)            # the hands at y 1050 (real Q2)
    # K1 Height: 4 Hmax (real Q2), Tmax (TU, the table interpolated over the glided K1)
    SM('x', 'gk1', 2800 / 65472.0)
    SI('x', 'x', 1200)
    S('MUL', 'H16', 'x', s='vy', w=8, m=QS)
    SI('z', 'zero', 2048)
    S('DIV', 'y', 'gk1', s='z', m=QS)
    S('MUL', 'y', 'y', s='z', m=QS)
    S('ADD', 'z', 'gk1', s='y', m=QS | NQ)              # the fraction (Q11)
    S('TAB', 'x', 'gk1', s=UT['TM2'], w=11)
    SI('y', 'gk1', 2048)
    S('TAB', 'y', 'y', s=UT['TM2'], w=11)
    S('ADD', 'y', 'y', s='x', m=QS | NQ)
    S('MUL', 'y', 'y', s='z', w=11, m=QS)
    S('ADD', 'y', 'x', s='y', m=QS)
    S('ADD', 'Tmax', 'zero', s='y', m=QS | DQ)
    # K2 Strobe: the flashes' period (TU, interpolated over K2 >> 5)
    S('IN', 'x', w=P_K2)
    SI('z', 'zero', 32)
    S('DIV', 'y', 'x', s='z', m=QS)
    S('MUL', 'y', 'y', s='z', m=QS)
    S('ADD', 'z', 'x', s='y', m=QS | NQ)                # the fraction (Q5)
    S('TAB', 'dts', 'x', s=UT['DTS'], w=5)
    SI('y', 'x', 32)
    S('TAB', 'y', 'y', s=UT['DTS'], w=5)
    S('ADD', 'y', 'y', s='dts', m=QS | NQ)
    S('MUL', 'y', 'y', s='z', w=5, m=QS)
    S('ADD', 'dts', 'dts', s='y', m=QS)
    # K5 Time: the rate (Q11), real speed in a 6 % dead centre, up to 2.2 x right, down to 0.12 x left; the step (TU)
    S('IN', 'x', w=P_K5)
    SM('x', 'x', 2, w=0)
    SI('x', 'x', -1023)
    S('CSG', 'y', 'x')
    SI('y', 'y', -61)
    S('MNX', 'y', 'y', s='zero', m=QS | MAX)
    C('BR', 'tslow', s='x', m=LT)
    SM('y', 'y', 1.2 * 2048 / 962)
    C('JMP', 'trate')
    a.label('tslow')
    SM('y', 'y', -0.88 * 2048 / 962)
    a.label('trate')
    SI('y', 'y', 2048)                                  # the rate (Q11)
    S('MUL', 'step', 'tf', s='y', w=15, m=QS)           # us x rate / 16
    # the strobe's clock: ts = the time since the last flash (mod the period); tsd = ts - dts
    C('BR', 'tsk', s='first', m=NE)                     # (the power-up draws its state as it is)
    S('ADD', 'ts', 'ts', s='step', m=QS)
    a.label('tsk')
    S('DIV', 'x', 'ts', s='dts', m=QS)
    S('MUL', 'x', 'x', s='dts', m=QS)
    S('ADD', 'ts', 'ts', s='x', m=QS | NQ)
    S('ADD', 'tsd', 'ts', s='dts', m=QS | NQ)
    # K3 Count: nL = round(1 + 4 K3 / 1023) lanes; P = floor(NE / nL) elements a lane (the present + K flashes); the
    # fades' steps 0.65 x 128 / K (the flash rods) and 0.7 x 256 / K (the webs) in Q8; 12 f a lane (12 / (nL - 1))
    S('IN', 'x', w=P_K3)
    SM('x', 'x', 4, w=0)
    SI('x', 'x', 511)
    SI('y', 'zero', 1023)
    S('DIV', 'nm1', 'x', s='y', m=QS)
    SI('y', 'nm1', 1)
    S('IN', 'x', w=P_NE)
    S('DIV', 'P', 'x', s='y', m=QS)
    S('MUL', 'N', 'P', s='y', m=QS)
    SI('Pm2', 'P', -2)
    SI('y', 'P', -1)
    SI('x', 'zero', 21312)
    S('DIV', 'FK', 'x', s='y', m=QS)
    SM('x', 'FK', 1 / 256.0)
    SI('D0', 'x', 128)
    SI('x', 'zero', 45888)
    S('DIV', 'GK', 'x', s='y', m=QS)
    SI('x', 'zero', 12)
    S('DIV', 'k12', 'x', s='nm1', m=QS)                 # (nL = 1: saturated, only ever x 0)
    SM('k48', 'k12', 4, w=0)
    # the camera's AL (Bouquet's measure, turns Q24, +-0.6 rad): the light's spread (Video) or a 20-s wave (Osc),
    # both x K6, eased 1/8 a field
    S('IN', 'x', w=P_S11)
    C('BR', 'osc', s='x', m=NE)
    S('IN', 'x', w=P_CS0)
    SI('y', 'x', -16)
    S('ADD', 'z', 'zero', s='zero', m=QS)
    C('BR', 'alc', s='y', m=LT)
    S('IN', 'y', w=P_CSO)
    S('DIV', 'y', 'y', s='x', w=12, m=QS)               # the outer fraction of the light (Q12)
    SI('y', 'y', -2048)
    S('IN', 'x', w=P_K6)
    S('MUL', 'y', 'y', s='x', w=10, m=QS)               # (off - 1/2) K6 (Q12)
    S('CSG', 'z', 'y')
    SI('z', 'z', -1638)                                 # |.| <= 0.6 rad / 1.5 rad
    S('MNX', 'z', 'z', s='zero', m=QS)
    SI('z', 'z', 1638)
    S('CSG', 'y', 'z', m=CB)
    SM('z', 'y', 489, w=0)
    S('ADD', 'z', 'zero', s='z', m=QS | DQ)             # x 1.5 rad (turns Q24 per Q12)
    C('JMP', 'alc')
    a.label('osc')
    SM('y', 'tf', (1 << 24) / 20e6)                     # 1 turn in 20 s
    S('ADD', 'tosc', 'tosc', s='y', m=QS)
    S('SIN', 'z', 'tosc')
    SM('z', 'z', 0.4 / (2 * math.pi) * (1 << 24) / 32767)   # x 0.4 rad
    S('IN', 'x', w=P_K6)
    S('MUL', 'z', 'z', s='x', w=4, m=QS | AH)           # x K6
    a.label('alc')
    S('ADD', 'z', 'z', s='AL', m=QS | NQ)
    SM('y', 'tf', 0.125 * 60 / 1e6 * 65536)             # 1/8 a field at 60 Hz (Q16)
    S('MUL', 'z', 'z', s='y', w=10, m=QS | AH)
    S('ADD', 'AL', 'AL', s='z', m=QS)
    # the hands: hx = HX0 + HXD f4 / 256 (real Q2) x (1 + 0.12 sw), sw = AL / 0.4 rad (x 1.0181 here);
    # cx = hx (1 - KX s): Cascade lands at -0.93 hx (across the middle), Columns at +0.22 hx
    SI('x', 'zero', 65504)
    S('MUL', 'x', 'AL', s='x', w=15, m=QS | AH)         # sw (Q15)
    SM('x', 'x', 0.12 * 64306 / 65504.0)
    SI('x', 'x', 32768)                                 # 1 + 0.12 sw (Q15)
    S('MUL', 'y', 'x', s='vx', w=13, m=QS)              # x vx (Q12)
    S('IN', 'x', w=P_S8)
    C('BR', 'cols', s='x', m=NE)
    SM('HX0', 'y', 700 / 1024.0)
    SM('HXD', 'y', (330 - 700) / 192.0)
    SI('KX', 'zero', 31616)                             # 1.93 (Q14)
    C('JMP', 'hxd')
    a.label('cols')
    SM('HX0', 'y', 760 / 1024.0)
    SM('HXD', 'y', (300 - 760) / 192.0)
    SI('KX', 'zero', 12768)                             # 0.78
    a.label('hxd')
    # the half-length R = 170 - 50 f (real Q2: R0 + RD f4 / 256)
    SM('RX0', 'vx', 170 * 4 / 1024.0)
    SM('RXD', 'vx', -50 * 4 / 48.0 / 1024 * 256)
    SM('RY0', 'vy', 170 * 4 / 1024.0)
    SM('RYD', 'vy', -50 * 4 / 48.0 / 1024 * 256)
    # P12 Spin: 3.2 x spin turns in the tallest throw's flight (Q20)
    SM('TS', 'gpp', 51.25, w=3)
    C('RET')

    # ---------------------------------------------------------------- prep: the poses for the next geometry pass
    a.label('prep')
    V('IDX', 9)
    V('DIV', 10, 9, s='P', w=9, m=QS)                   # the lane
    V('MUL', 11, 10, s='P', m=QS)
    V('ADD', 11, 9, 11, m=NQ)                           # j (0 the present, then the flashes)
    V('MUL', R_PRF, 11, s=32768, m=QS)
    V('ADD', R_PRF, R_PRF, R_PRF)
    V('ADD', R_PRF, R_PRF, s=32768, m=QS | NA)          # PRF = 32768 (1 - 2 j)
    V('MNX', 12, 10, s='nm1', m=QS)
    V('MUL', 12, 12, s='k48', m=QS)                     # f4 = 48 f (lanes past nL: f = 1)
    V('MNX', R_POS, 12, s=44, m=QS)                     # the film position x 4
    V('TAB', 9, 12, s=QTB, w=2)                         # q = sqrt(1 - 0.66 f) (Q15)
    V('MUL', 13, 9, s='Tmax', w=15, m=QS)               # Tf (TU)
    # the lanes: advance each (u += step; past its cycle the next throw, the sign flips) and spread v_lane to the
    # lane's elements (R0); lane 0's scalars rotate through v0
    SI('li', 'zero', -1)
    a.label('lane')
    SI('x', 'li', 1)
    S('MNX', 'x', 'x', s='nm1', m=QS)
    S('MUL', 'x', 'x', s='k12', m=QS)
    S('TAB', 'x', 'x', s=UT['Q'], w=0)
    S('MUL', 'x', 'x', s='Tmax', w=15, m=QS)
    SI('x', 'x', 7488)
    SI('x', 'x', 13)                                    # cycle + 1 (TU)
    C('BR', 'lsk', s='first', m=NE)
    S('CSG', 'y', 'v0')                                 # u + 1
    S('ADD', 'y', 'y', s='step', m=QS)
    S('ADD', 'z', 'y', s='x', m=QS | NQ)
    C('BR', 'lkp', s='z', m=LT)
    SI('y', 'z', 1)
    S('ADD', 'v0', 'zero', s='v0', m=QS | NQ)
    a.label('lkp')
    S('CSG', 'v0', 'y', m=CB)                           # +-(u + 1) by the throw's sign
    a.label('lsk')
    V('ADD', 1, 10, s='li', m=QS | NA)                  # < 0 for lane >= i
    V('ADD', 2, 0, s='v0', m=QS | NQ)
    V('CSG', 2, 2, 1, m=CB | ZR)
    V('ADD', 0, 2, s='v0', m=QS)
    S('ADD', 'z', 'v0', s='zero', m=QS)
    S('ADD', 'v0', 'v1', s='zero', m=QS)
    S('ADD', 'v1', 'v2', s='zero', m=QS)
    S('ADD', 'v2', 'v3', s='zero', m=QS)
    S('ADD', 'v3', 'v4', s='zero', m=QS)
    S('ADD', 'v4', 'z', s='zero', m=QS)
    SI('li', 'li', 1)
    SI('x', 'li', -4)
    C('BR', 'lane', s='x', m=NE)
    # each element's time into its throw: u - (the flash's age: ts + (j - 1) dts; the present 0); before the throw
    # began it is the previous throw (+ the cycle, the other sign)
    V('CSG', 1, 0)
    V('ADD', 1, 1, s=1, m=QS | NQ)                      # u
    V('MUL', 3, 11, s='dts', m=QS)
    V('ADD', 3, 3, s='tsd', m=QS)
    V('MNX', 3, 3, s=0, m=QS | MAX)                     # the age (the present: tsd < 0 -> 0)
    V('ADD', 1, 1, 3, m=NQ)                             # ue
    V('CSG', 0, 0, 1, m=CB)                             # the throw's sign (flipped for the previous throw)
    V('ADD', 14, 13, s=7500, m=QS)                      # the cycle
    V('CSG', 3, 14, 1, m=CB | ZR)
    V('ADD', 3, 14, 3, m=NQ)                            # the previous throw: + the cycle (and its id)
    V('ADD', 1, 1, 3)
    # drawn: 0 <= ue <= Tf and the lane is in use (DR < 0 = not drawn)
    V('ADD', 2, 13, 1, m=NQ)
    V('MNX', 2, 2, 1)
    V('ADD', 14, 10, s='nm1', m=QS | NA)
    V('MNX', 2, 2, 14)
    # the web to the next element: both drawn, the same throw, not the lane's last (WE < 0 = none); gain 1 - 0.7 j / K
    V('ADD', 5, 3, 3, m=NQ, ob=1)
    V('ADD', 14, 2, s=0, m=QS, oa=1)
    V('MNX', 5, 5, 14)
    V('MNX', 5, 5, 2)
    V('ADD', 14, 11, s='Pm2', m=QS | NA)
    V('MNX', 5, 5, 14)
    V('MUL', 14, 11, s='GK', w=8, m=QS)
    V('ADD', 14, 14, s=256, m=QS | NA)
    V('CSG', R_GV, 14, 5, m=CB | ZR)
    # s = ue / Tf (Q15)
    V('DIV', 3, 1, 13, w=15)
    V('MNX', 3, 3, s=32768, m=QS)
    V('MNX', 3, 3, s=0, m=QS | MAX)
    # the angle: a0 +- 3.2 spin u / Tmax turns (Q24)
    V('MUL', 1, 9, 3, w=15)
    V('MUL', 1, 1, s='TS', w=5, m=QS | QH)
    V('CSG', 1, 1, 0, m=CB)
    V('ADD', 6, 10, 10)
    V('ADD', 6, 6, 6)
    V('TAB', 6, 6, s=A0B, w=2)
    V('MUL', 6, 6, s=256, m=QS)
    V('ADD', 6, 6, 1)
    V('SIN', 7, 6)
    V('SIN', 6, 6, m=COS)
    # the half-length's x and y (real Q2): R cos, R sin
    V('MUL', 0, 12, s='RXD', w=8, m=QS)
    V('ADD', 0, 0, s='RX0', m=QS)
    V('MUL', 0, 6, 0, w=15)
    V('MUL', 1, 12, s='RYD', w=8, m=QS)
    V('ADD', 1, 1, s='RY0', m=QS)
    V('MUL', 1, 7, 1, w=15)
    # the middle: cx = hx (1 - KX s), cy = 1050 - 4 Hh s (1 - s), Hh = Hmax q^2
    V('MUL', 6, 12, s='HXD', w=8, m=QS)
    V('ADD', 6, 6, s='HX0', m=QS)
    V('MUL', 7, 6, 3, w=15)
    V('MUL', 7, 7, s='KX', w=14, m=QS)
    V('ADD', 6, 6, 7, m=NQ)
    V('ADD', 7, 3, s=32768, m=QS | NA)
    V('MUL', 7, 3, 7, w=15)
    V('MUL', 3, 9, 9, w=15)
    V('MUL', 3, 3, s='H16', w=15, m=QS)
    V('MUL', 7, 7, 3, w=15)
    V('ADD', 7, 7, s='YH4', m=QS | NA)
    # the ends A (E) and B
    V('ADD', R_EX, 6, 0, m=NQ)
    V('ADD', R_BX, 6, 0)
    V('ADD', R_EY, 7, 1, m=NQ)
    V('ADD', R_BY, 7, 1)
    # the rods' densities (Q8): a flash 0.5 (0.35 + 0.65 fade), the present 0.6; the small bead 0.55 (the present)
    V('MUL', 0, 11, s='FK', w=8, m=QS)
    V('ADD', 0, 0, s='D0', m=QS | NA)                   # 128 - (j - 1) FK / 256 (D0 = 128 + FK / 256)
    V('ADD', 1, 0, s=154, m=QS | NQ)
    V('CSG', 1, 1, R_PRF, m=CB | ZR)
    V('ADD', 0, 0, 1, m=NQ)                             # the present: 154
    V('ADD', 1, 0, s=13, m=QS | NQ)
    V('CSG', 1, 1, R_PRF, m=CB | ZR)                    # the small bead: 141 on the present
    V('CSG', 0, 0, 2, m=CB | ZR)                        # nothing when not drawn
    V('CSG', 1, 1, 2, m=CB | ZR)
    V('TAB', 3, R_POS, s=PALB, w=2, m=SEL | PAL)
    V('TAB', 6, R_POS, s=PALB + PALC, w=2, m=SEL | PAL)
    V('TAB', 7, R_POS, s=PALB + 2 * PALC, w=2, m=SEL | PAL)
    _weight(a, (3, 6, 7), 0, R_W6, 14)
    _weight(a, (3, 6, 7), 1, R_W7, 14)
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
        self.pc = 0
        self.lr = 0
        self.light = 1
        self.pal = 1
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
        if op == 7:                                    # TAB (vector): the index A[23:15] (w3) or A[10:2]
            ix = ((A >> 15) if w & 8 else (A >> 2)) & 511
            ad = (sidx * 8 + ix + (12 * self.pal if m & PAL else 0)) & 511
            v = CRAM_NP[ad]
            if m & SEL:
                v = v >> 8 if self.light else v & 255
            return v
        if op == 8:                                    # IDX
            return np.array(E, np.int64).copy()
        raise ValueError('op %d' % op)


RF_INIT = None                  # (no vector state survives a field: the lanes live in scalars)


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


def main():
    a = PROGRAM()
    code = a.finish()
    umem = code + [0] * (TBASE - len(code)) + UTAB + [0] * (SBASE - TBASE - len(UTAB)) + a.sinit
    assert len(umem) == 512
    rf = [0] * 512
    cc = [class_consts(c) for c in range(7)]
    keys = ['FRX', 'FRY', 'FBX', 'FBY', 'ABD', 'FBX2', 'FBY2', 'ABD2', 'K16', 'VXQ', 'VYQ']
    parts = ["-- Generated by baton.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package baton_pkg is",
             vhd_table("C_BT_UMEM", 512, 32, umem), vhd_table("C_BT_CRAM", 512, 16, CRAM),
             vhd_table("C_BT_RFI", 512, 24, rf),
             int_table("C_BT_TF", TF_US, 0, 65535), int_table("C_BT_TCLASS", TCLASS, 0, 7)]
    for k in keys:
        parts.append(int_table("C_BT_" + k, [cc[c][k] for c in range(7)] + [0], 0, (1 << 23) - 1))
    parts += [exp_table(), "end package baton_pkg;", ""]
    with open(os.path.join(HERE, "baton_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


def exp_table():
    """Transmittance 1023 x 10^(-2 i / 128) for density 2 i units (256 entries x 10 bits)."""
    vals = [int(round(1023 * 10 ** (-2.0 * i / DU))) for i in range(256)]
    return vhd_table("C_BT_EXP", 256, 10, vals)


if __name__ == "__main__":
    main()
