#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
POLAGE v0.1.0 (Acetate) - build hook.  Writes polage_pkg.vhd next to this file (pure python, run by the builder with
the system python3).  The integer model (.acetate_work/rb_polage/imodel.py) imports this file: VE below is the
bit-exact emulator of the per-field vector engine (Soliton's engine, polage_ve.vhd), so the model and the RTL run one
microprogram.

THE PICTURE.  Clear tape between two polarising filters.  Up to 16 wide strips a side (mirrored about the centre
line) cross the frame; each strip is the film between two of the engine's 32 lanes (lane 2k and 2k + 1 = strip k's
two long edges), and its film word is its THICKNESS as three phases (nm x 256 / lambda for lambda = 640 / 545 /
450 nm, mod 256 a wavelength), so the cells add up the total retardation per channel and one table turns it into
the interference colour sin^2(pi s / 256)^0.9 (Crossed = the Light slot) or its complement (Parallel = the Gel slot).
P12 adds a plate (0 .. 560 nm) to every cell in the pixel path (three 8-bit adds).

MOTION (closed form, nothing integrated but the time phases): every strip has its own slow swing (angle phase PA)
and slide (offset phase PO), K3 blends three lays (Fan / Lattice / Scatter), the camera scissors odd against even.
Each strip's ends are put where its centre line leaves a box 400 virtual px outside the picture (a slab clip by four
divides), so no end is ever seen and every coordinate stays inside the line engine's words.

VECTOR ENGINE (Soliton's, unchanged).  Every vector instruction runs over 32 elements.
  RF    512 x 24  16 vector registers x 32 elements
  UMEM  512 x 32  microcode 0..399, tables 400..447 (16-bit entries, two a word), 64 scalars 448..511 (24-bit)
  CRAM  512 x 16  quarter sine 0..255 (Q15, mid-cell); the strips' tables 256..463
Instruction word: [31] scalar, [30:27] op;
  vector  [26:23] d, [22:19] a, [18:15] b, [14:9] s, [8:4] w, [3:0] m
  scalar  [26:21] d, [20:15] a, [14:9] s, [8:4] w, [3:0] m   (A = S[a], B = S[d], Sv = S[s])
  control op 15: [26:24] sub (0 JMP, 1 CALL, 2 RET, 3 BR, 4 WAIT, 5 GEND), [23:15] target, [14:9] s, [3:0] m
  scalar op 8 = ADDI: A +- ({s, w} << (m2 ? 5 : 0));  scalar op 14 = MULI: rnd(lo(A) x signed {s, m}, w)
24-bit two's complement, wrapping.  hi(x) = (x >> 6) | (x[5:0] != 0) (jammed top 18 bits), lo(x) = x[17:0].
Vector TAB reads CRAM[s x 8 + (A >> w)] with w = 2 or 15 only (the RTL's two index slices).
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


TURN = 1 << 24

# --------------------------------------------------------------------------------------------------------------
# the strips (the page's hero: polage_img(seed 11, widths 150 .. 440, rets 110 / 150 / 200), strips 0 .. 8 drawn
# at the defaults, 9 .. 15 the same generator's continuation for K1): x from the centre line, y from the top,
# direction angle (degrees from +x, y down), half-width, retardation (nm)
# --------------------------------------------------------------------------------------------------------------
STRIPS = [
    (155.7132, 539.2201, 108.2697, 79.1599, 150), (875.3899, 76.0542, 23.3593, 212.5076, 110),
    (599.6952, 398.5126, 92.0502, 171.1122, 200), (164.1713, 851.0828, 120.6649, 149.2954, 110),
    (775.0628, 593.0013, 176.5645, 104.6539, 110), (475.2622, 381.5368, 106.4872, 109.1187, 150),
    (761.9824, 936.7202, 23.1767, 142.7256, 200), (114.8053, 967.6199, 77.3908, 96.4152, 110),
    (646.0261, 218.3933, 162.2576, 106.4865, 150), (220.6921, 373.4077, 84.4035, 206.3895, 110),
    (667.6250, 366.4663, 3.0379, 98.1744, 110), (453.7444, 746.3231, 9.8403, 79.9373, 200),
    (801.3011, 634.9125, 55.5678, 121.0196, 110), (195.4026, 26.5530, 151.0425, 142.6140, 110),
    (154.4826, 798.3866, 35.2175, 83.9784, 110), (846.1820, 29.0989, 144.9245, 102.5747, 150)]
NSTRIP = 16
LAM = (640.0, 545.0, 450.0)                  # R G B (nm)
PH = 256                                     # phase counts a wavelength (the table's period; cells wrap at 1024)
GAMMA = 0.9                                  # the page's colour: sin^2(pi G / lambda) ^ 0.9


def motion_consts():
    """The strips' own swing and slide, fixed per strip (a seeded generator; every period different by >= 2.5 s):
    SA +-(0.06 .. 0.16) turn every 40 .. 160 s, SO +-(60 .. 180) px every 50 .. 200 s."""
    import random
    r = random.Random(2312)
    def periods(lo, hi):
        while True:
            p = sorted(r.uniform(lo, hi) for _ in range(NSTRIP))
            if min(b - a for a, b in zip(p, p[1:])) >= 2.5:
                r.shuffle(p)
                return p
    pa, po = periods(40.0, 160.0), periods(50.0, 200.0)
    sa = [r.choice((-1, 1)) * r.uniform(0.06, 0.16) for _ in range(NSTRIP)]
    so = [r.choice((-1, 1)) * r.uniform(60.0, 180.0) for _ in range(NSTRIP)]
    return sa, pa, so, po


SA_T, PA_T, SO_T, PO_T = motion_consts()
FQ = 4 * 16.777216 * 4096                    # a frequency (Hz) as the phase step per RT4 (= rate x tf / 4 us), Q12
# CRAM: the quarter sine at 0 .. 255, then the strips' tables (16 entries a strip, or 32 a lane), 8-word aligned
CT = dict(A=256, CX=272, CY=288, NM=304, SA=320, FA=336, SO=352, FO=368, SK=384, K21=400, KQ=416, HS=432)


def cram():
    t = [int(round(32767 * math.sin(math.pi / 2 * (i + 0.5) / 256))) for i in range(256)]
    t += [0] * (512 - 256)
    for k, (x0, y0, ang, half, nm) in enumerate(STRIPS):
        t[CT['A'] + k] = int(round(ang / 360.0 * 65536)) & 0xFFFF        # turns Q16 (direction, mod 1/2)
        t[CT['CX'] + k] = int(round(4 * x0))                            # virtual px Q2 from the centre
        t[CT['CY'] + k] = int(round(4 * y0))
        t[CT['NM'] + k] = nm
        t[CT['SA'] + k] = 32768 + int(round(SA_T[k] * 65536))            # turns Q16, offset
        t[CT['FA'] + k] = int(round(FQ / PA_T[k]))
        t[CT['SO'] + k] = 32768 + int(round(4 * SO_T[k]))                # virtual px Q2, offset
        t[CT['FO'] + k] = int(round(FQ / PO_T[k]))
        t[CT['SK'] + k] = 32768 + (1 if k % 2 == 0 else -1)              # (-1)^k, offset
        t[CT['K21'] + k] = 2 * k + 1
        t[CT['KQ'] + k] = 4096 * k
        t[CT['HS'] + 2 * k] = 32768 + int(round(4 * half))               # per lane: the edge's side
        t[CT['HS'] + 2 * k + 1] = 32768 - int(round(4 * half))
    assert all(0 <= v < 65536 for v in t)
    return t


CRAM = cram()

# per timing ID: field period (us), class (for the virtual -> real scales)
FIELD_HZ = [59.94, 50.0, 59.94, 24.0, 59.94, 50.0, 59.94, 30.0, 50.0, 23.976, 60.0, 25.0, 50.0, 29.97, 60.0, 60.0]
TF_US = [int(round(1e6 / f)) for f in FIELD_HZ]
TCLASS = [3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0]
VXS = [1.0, 1.0, 2 / 3, 0.5, 0.5, 0.5, 0.5]                      # real px per virtual px
VYS = [1.0, 0.5, 2 / 3, 256 / 1138, 256 / 960, 256 / 576, 256 / 480]   # real lines per virtual line
# the line engine's rod / bead / pin constants (Soliton's; Polage draws none of them: their film words are 0)
CY, R_ROD, R_BEAD, R_SPINE = 520.0, 1.4, 6.5, 1.6
# the clip box: 400 virtual px outside the picture (>= the widest half-width, 212.5 x 1.7)
MARGIN = 400
XM4 = 4 * (960 + MARGIN)
HM4 = 4 * (540 + MARGIN)
CY4 = 4 * 540
# the lays: Lattice angle 1/6 turn, the Fan's foot (0, 1330)
A_LAT = int(round(TURN / 6.0))
FAN_Y4 = 4 * 1330


def class_consts(c):
    """The line engine's per-class constants (the RTL's package): real px / lines Q2."""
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
    # K4 tape: ts = 0.5 x 5^(K4 / 1023) at K4 = 32 i, Q12, 33 entries (the glided K4 in Q6 >> 11, interpolated)
    add('TS', [int(round(4096 * 0.5 * 5 ** (32 * i / 1023.0))) for i in range(33)])
    # K5 speed: 0.2 x 5^(K5 / 512) up to 512, 4^((K5 - 512) / 511) above, at K5 = 64 i, Q12, 17 entries
    add('RATE', [int(round(4096 * (0.2 * 5 ** (64 * i / 512.0) if 64 * i <= 512 else 4 ** ((64 * i - 512) / 511.0))))
                 for i in range(17)])
    words = [ent[2 * i] | (ent[2 * i + 1] << 16) for i in range(len(ent) // 2)]
    assert len(words) <= SBASE - TBASE, len(words)
    return words


UTAB = utables()


def colour_table():
    """The cell's phase s (mod 256 a wavelength) -> T = 1023 (1 - sin^2(pi s / 256)^0.9): the Gel slot shows T
    (Parallel filters), the Light slot 1023 - T (Crossed)."""
    return [int(round(1023 * (1.0 - math.sin(math.pi * i / PH) ** (2 * GAMMA)))) for i in range(256)]


# per channel: the thickness word's factor 256 / lambda (MULI k, w on ts Q12 -> Q12) and the plate's (on the glided
# P12, Q6: 560 nm x 256 / lambda / 1023 per count -> Q6 phase)
KC_MULI = [(410, 10), (481, 10), (291, 9)]
KP_MULI = [(448, 11), (263, 10), (319, 10)]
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
# second), the field-latched Layers / Source, the field period (us), the class's virtual -> real scales (Q10) and
# the camera's two counts
P_K1, P_K2, P_K3, P_GF, P_K5, P_K6, P_P12, P_K4 = range(8)
P_S8, P_S11, P_TF, P_VX, P_VY, P_CS0, P_CSO = 8, 9, 10, 13, 14, 15, 16
Q_PR, Q_PG, Q_PB = 1, 2, 3              # OUT ports: P12's plate, one phase byte a channel (port 0 unused)


def vq(c):
    """The class's virtual -> real scales, Q10 (the VX / VY ports)."""
    return int(round(1024 * VXS[c])), int(round(1024 * VYS[c]))


DEFAULTS = dict(k1=426, k2=512, k3=1023, k4=440, k5=512, k6=1023, p12=0)


def set_ports(ve, tid=14, s8=0, s11=0, k1=426, k2=512, k3=1023, k4=440, k5=512, k6=1023, p12=0, s7=1, cam=(0, 0)):
    """The IN ports as the fabric presents them (polage.vhd p_vctl)."""
    c = TCLASS[tid]
    slow = tid in (3, 7, 9, 11, 13)
    P = ve.inp
    P[P_K1], P[P_K2], P[P_K3], P[P_K4], P[P_K5], P[P_K6], P[P_P12] = k1, k2, k3, k4, k5, k6, p12
    P[P_GF] = 4096 if not s7 else (512 if slow else 256)
    P[P_S8], P[P_S11] = s8, s11
    P[P_TF] = TF_US[tid]
    P[P_VX], P[P_VY] = vq(c)
    P[P_CS0], P[P_CSO] = cam
def vq(c):
    """The class's virtual -> real scales, Q10 (the VX / VY ports)."""
    return int(round(1024 * VXS[c])), int(round(1024 * VYS[c]))


DEFAULTS = dict(k1=512, k2=460, k3=1023, k4=3, k5=358, k6=1023, p12=409)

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
PA, PO = 0, 1                   # state: each lane's swing and slide phases (turns Q24; both lanes of a strip equal)
# the geometry pass reads: E (y, x), B (y, x) in real px Q2, the long edge's slope float, the end's, the film word, 0
R_EY, R_EX, R_BY, R_BX, R_FD, R_F2, R_PQ, R_Z = 4, 15, 2, 3, 5, 6, 8, 9


def _tab(a, d, idx, name):
    a.V('TAB', d, idx, s=CT[name] // 8, w=2)


def PROGRAM():
    a = Asm()
    V, S, C, SI, SM = a.V, a.S, a.C, a.SI, a.SM
    a.scal('zero', 0)
    a.scal('first', 1)
    for g in ('k1', 'k2', 'k3', 'k4'):
        a.scal('g' + g, DEFAULTS[g] * 64)
    a.scal('gpp', DEFAULTS['p12'] * 64)
    a.scal('phL', 0)
    a.scal('AL', 0)
    a.scal('tosc', 0)
    a.scal('AL6', A_LAT)                                # the Lattice angle, 1/6 turn
    a.scal('QAL', (TURN >> 2) + A_LAT)                  # a quarter turn + the Lattice angle (the Fan's offset)

    C('JMP', 'comp')

    # ================================================================ per field: the geometry pass (the vblank)
    a.label('main')
    C('WAIT')
    S('OUT', 'x', 'pr', w=Q_PR)
    S('OUT', 'x', 'pg', w=Q_PG)
    S('OUT', 'x', 'pb', w=Q_PB)
    V('OUTS', 0, R_EY, R_EX, w=0)                       # E
    V('OUTS', 0, R_BY, R_BX, w=1)                       # B
    V('OUTS', 0, R_EY, R_EX, w=2, m=NB)                 # E' (the next lane's E)
    V('OUTS', 0, R_BY, R_BX, w=3, m=NB)                 # B'
    V('OUTS', 0, R_FD, R_Z, w=5)                        # {the long edge's slope, the rod's half-width 0}
    V('OUTS', 0, R_Z, R_Z, w=6, m=FMT)                  # the rod's film: none
    V('OUTS', 0, R_Z, R_Z, w=7, m=FMT)                  # the bead's: none
    V('OUTS', 0, R_F2, R_F2, w=13)                      # {E -> E', B -> B'}: the ends (parallel)
    V('OUTS', 0, R_FD, R_FD, w=14)                      # E -> B' (carries nothing)
    V('ADD', 10, R_PQ, s=0, m=QS | NA)                  # E -> E': -Pq
    V('OUTS', 0, 10, 10, w=9, m=FMT)
    V('OUTS', 0, R_PQ, R_PQ, w=11, m=FMT)               # B -> B': Pq
    V('ADD', 10, R_PQ, R_PQ, m=NQ, ob=-1)               # E -> B: Pq - Pq[j - 1]
    V('OUTS', 0, 10, 10, w=10, m=FMT)
    V('OUTS', 0, R_Z, R_Z, w=12, m=FMT)                 # E -> B': none
    C('GEND')

    # ================================================================ the picture: scalars, then every lane
    a.label('comp')
    C('CALL', 'fs')
    V('IDX', 10)                                        # j
    V('ADD', 11, 10, 10)                                # 2j: TAB index of the strip k = j >> 1
    V('ADD', 12, 11, 11)                                # 4j: TAB index of the lane j
    V('ADD', R_Z, R_Z, R_Z, m=NQ)                       # 0
    # ---- the angle (turns Q24): Lattice + wF wrap(Fan - Lattice) + wS wrap(Scatter - Lattice), each difference
    # taken the short way round (mod 1/2 turn: doubled, so the 24-bit wrap is the half-turn wrap)
    _tab(a, 13, 11, 'A')
    V('MUL', 13, 13, s=256, m=QS)                       # Scatter (Q16 -> Q24)
    V('ADD', 13, 13, s='AL6', m=QS | NQ)
    V('ADD', 13, 13, 13)                                # 2 wrap(Scatter - Lattice)
    _tab(a, 14, 11, 'K21')
    V('MUL', 14, 14, s='X3', m=QS)                      # Fan: (2k + 1) x 40 deg / nf (Q21 turns)
    for _ in range(3):
        V('ADD', 14, 14, 14)                            # Q24
    V('ADD', 14, 14, s='QAL', m=QS | NQ)                # - 1/4 turn - Lattice
    V('ADD', 14, 14, 14)                                # 2 wrap(Fan - Lattice)
    V('MUL', 15, 14, s='wF', w=10, m=QS | AH)
    V('MUL', 15, 13, 15, s='wS', w=10, m=QS | AH | ACC)
    V('ADD', 15, 15, s='AL6', m=QS)
    # the strip's own swing sI SA sin(2 pi PA), the Lattice's swing (scalar), the camera's scissor (-1)^k cam
    V('SIN', 13, PA)
    _tab(a, 14, 11, 'SA')
    V('ADD', 14, 14, s=32768, m=QS | NQ)
    V('MUL', 14, 14, s='sI', w=15, m=QS)                # sI SA (Q16 turns)
    V('MUL', 13, 13, 14, w=7)                           # x sin (Q24)
    V('ADD', 15, 15, 13)
    V('ADD', 15, 15, s='SWL', m=QS)
    _tab(a, 13, 11, 'SK')
    V('ADD', 13, 13, s=32768, m=QS | NQ)                # (-1)^k
    V('ADD', 14, R_Z, s='cam', m=QS)
    V('CSG', 14, 14, 13, m=CB)
    V('ADD', 15, 15, 14)                                # a
    V('SIN', 13, 15)                                    # sin a (Q15)
    V('SIN', 14, 15, m=COS)                             # cos a: d = (cos, sin), n = (-sin, cos)
    # ---- the centre (virtual px Q2): Lattice ((2k + 1) 480 / nf, 540) + wF (Fan - Lattice) + wS (Scatter - Lattice)
    _tab(a, 10, 11, 'K21')
    V('MUL', 10, 10, s='Y8', w=8, m=QS)                 # the Lattice's x
    _tab(a, 2, 11, 'CX')
    V('ADD', 2, 2, 10, m=NQ)
    V('MUL', 2, 2, s='wS', w=15, m=QS)
    V('ADD', 3, R_Z, 10, m=NQ)                          # the Fan's foot is on the centre line
    V('MUL', 3, 3, 2, s='wF', w=15, m=QS | ACC)
    V('ADD', 3, 3, 10)                                  # x
    _tab(a, 2, 11, 'CY')
    V('ADD', 2, 2, s=CY4, m=QS | NQ)
    V('MUL', 2, 2, s='wS', w=15, m=QS)
    V('ADD', 2, 2, s='YF', m=QS)                        # y (YF = 540 + wF x 790, Q2)
    # the slide across the strip: sI SO sin(2 pi PO) along n
    V('SIN', 10, PO)
    _tab(a, 4, 11, 'SO')
    V('ADD', 4, 4, s=32768, m=QS | NQ)
    V('MUL', 4, 4, s='sI', w=15, m=QS)
    V('MUL', 4, 4, 10, w=15)
    V('MUL', 5, 4, 13, w=15)
    V('ADD', 3, 3, 5, m=NQ)
    V('MUL', 5, 4, 14, w=15)
    V('ADD', 2, 2, 5)
    # inside the box
    V('MNX', 3, 3, s=XM4, m=QS)
    V('MNX', 3, 3, s=-XM4, m=QS | MAX)
    V('MNX', 2, 2, s=CY4 + HM4, m=QS)
    V('MNX', 2, 2, s=CY4 - HM4, m=QS | MAX)
    # ---- where the centre line leaves the box ahead (tf) and behind (tb): the slab clip, four divides (Q2 px)
    V('CSG', 4, 3, 14, m=CB)                            # sgn(cos) x
    V('ADD', 5, 4, s=XM4, m=QS | NA)                    # XM - sgn x
    V('ADD', 4, 4, s=XM4, m=QS)                         # XM + sgn x
    V('CSG', 10, 14)                                    # |cos|
    V('DIV', 5, 5, 10, w=15)
    V('DIV', 4, 4, 10, w=15)
    V('ADD', 15, 2, s=CY4, m=QS | NQ)
    V('CSG', 15, 15, 13, m=CB)                          # sgn(sin) (y - 540)
    V('ADD', 6, 15, s=HM4, m=QS | NA)
    V('ADD', 7, 15, s=HM4, m=QS)
    V('CSG', 10, 13)                                    # |sin|
    V('DIV', 6, 6, 10, w=15)
    V('DIV', 7, 7, 10, w=15)
    V('MNX', 5, 5, 6)                                   # tf
    V('MNX', 4, 4, 7)                                   # tb
    # ---- the edge: P = c + h n, h = +-half (lane 2k / 2k + 1) x K2's width x K1's grow-in
    _tab(a, 6, 12, 'HS')
    V('ADD', 6, 6, s=32768, m=QS | NQ)
    V('MUL', 6, 6, s='WS', w=12, m=QS)
    _tab(a, 7, 11, 'KQ')
    V('ADD', 7, 7, s='nf', m=QS | NA)                   # nf - k (Q12)
    V('MNX', 7, 7, s=4096, m=QS)
    V('MNX', 10, 7, s=0, m=QS | MAX)                    # grow = clamp(nf - k, 0, 1)
    V('MUL', 6, 6, 10, w=12)                            # h
    V('MUL', 10, 6, 13, w=15)
    V('ADD', 3, 3, 10, m=NQ)                            # Px = x - h sin
    V('MUL', 10, 6, 14, w=15)
    V('ADD', 2, 2, 10)                                  # Py = y + h cos
    # ---- E = P - tb d, B = P + tf d; to real px Q2
    V('MUL', 10, 4, 14, w=15)
    V('ADD', R_EX, 3, 10, m=NQ)
    V('MUL', 10, 4, 13, w=15)
    V('ADD', R_EY, 2, 10, m=NQ)
    V('MUL', 10, 5, 14, w=15)
    V('ADD', R_BX, 3, 10)
    V('MUL', 10, 5, 13, w=15)
    V('ADD', R_BY, 2, 10)
    V('MUL', R_EX, R_EX, s='vx', w=10, m=QS)
    V('MUL', R_EY, R_EY, s='vy', w=10, m=QS)
    V('MUL', R_BX, R_BX, s='vx', w=10, m=QS)
    V('MUL', R_BY, R_BY, s='vy', w=10, m=QS)
    # ---- the slopes (dx 2^12 / dy, as floats): the long edge E -> B, the end E -> E'
    V('ADD', R_FD, R_BX, R_EX, m=NQ)
    V('ADD', 10, R_BY, R_EY, m=NQ)
    V('DIV', R_FD, R_FD, 10, w=12)
    V('FLT', R_FD, R_FD)
    V('ADD', R_F2, R_EX, R_EX, m=NQ, oa=1)
    V('ADD', 10, R_EY, R_EY, m=NQ, oa=1)
    V('DIV', R_F2, R_F2, 10, w=12)
    V('FLT', R_F2, R_F2)
    # ---- the film word: nm (x -1 on odd strips with S8 Cancel), 0 on odd lanes and strips not grown in; each
    # channel's phase rnd(nm x ts x 256 / lambda) taken to -127 .. 127 (mod 256), packed r + 256 g + 65536 b
    _tab(a, R_PQ, 11, 'NM')
    S('IN', 'x', w=P_S8)
    C('BR', 'add', s='x', m=EQ)
    _tab(a, 13, 11, 'SK')
    V('ADD', 13, 13, s=32768, m=QS | NQ)
    V('CSG', R_PQ, R_PQ, 13, m=CB)
    a.label('add')
    _tab(a, 13, 12, 'HS')
    V('ADD', 13, 13, s=32768, m=QS | NQ)                # < 0 on odd lanes
    V('ADD', 14, 7, s=1, m=QS | NQ)                     # < 0 where nf <= k
    V('MNX', 13, 13, 14)
    V('CSG', R_PQ, R_PQ, 13, m=CB | ZR)
    for ch, (reg, kn) in enumerate(((13, 'KB'), (14, 'KG'), (10, 'KR'))):
        V('MUL', reg, R_PQ, s=kn, w=12, m=QS)
        V('MUL', reg, reg, s=65536, m=QS)               # (phase mod 256) << 16, signed
        V('MNX', reg, reg, s=-127 * 65536, m=QS | MAX)
    V('MUL', 13, 14, 13, s=1, w=2, m=QS | AH | ACC)     # b << 16 + g << 8
    V('MUL', R_PQ, 10, 13, s=1, w=10, m=QS | AH | ACC)  # + r
    # ---- time: the phases advance (after the picture's geometry, so the power-up frame is the hero)
    _tab(a, 13, 11, 'FA')
    V('MUL', 13, 13, s='RT4', w=12, m=QS)
    V('ADD', PA, PA, 13)
    _tab(a, 13, 11, 'FO')
    V('MUL', 13, 13, s='RT4', w=12, m=QS)
    V('ADD', PO, PO, 13)
    SM('x', 'RT4', FQ / 90.0 / 4096, w=9)               # the Lattice's 90-s swing
    S('ADD', 'phL', 'phL', s='x', m=QS)
    S('ADD', 'first', 'zero', s='zero', m=QS)
    C('JMP', 'main')

    # ---------------------------------------------------------------- fs: the field's scalars
    a.label('fs')
    S('IN', 'tf', w=P_TF)
    S('IN', 'vx', w=P_VX)
    S('IN', 'vy', w=P_VY)
    # glides of K1 .. K4 and P12 (Q6): S7 eases 1/16 of the gap a field (1/8 at 24 - 30 fields a second); the first
    # field takes the knobs as they are
    S('IN', 'gf', w=P_GF)
    C('BR', 'gl', s='first', m=EQ)
    SI('gf', 'zero', 4096)
    a.label('gl')
    for port, g in ((P_K1, 'gk1'), (P_K2, 'gk2'), (P_K3, 'gk3'), (P_K4, 'gk4'), (P_P12, 'gpp')):
        S('IN', 'x', w=port)
        SM('x', 'x', 64, w=0)
        S('ADD', 'x', 'x', s=g, m=QS | NQ)
        S('MUL', g, 'x', s='gf', w=12, m=QS | ACC)
    # K1 Strips: nf = 4 + 12 K1 / 1023 (Q12); the Fan's angle step and the Lattice's spacing per (2k + 1)
    SM('nf', 'gk1', 0.75, w=9)
    SM('x', 'gk1', 24 / 32768.0, w=15)
    S('ADD', 'nf', 'nf', s='x', m=QS)
    SI('nf', 'nf', 16384)
    S('DIV', 'X3', int(round(TURN / 9.0 / 8)), s='nf', w=12, m=QS)    # 40 deg / nf (Q21 turns)
    S('DIV', 'Y8', 4 * 480 * 256, s='nf', w=12, m=QS)                  # 480 px / nf (Q2 x 2^8)
    # K2 Width: x 0.3 .. 1.7 (Q12)
    SM('WS', 'gk2', 359 / 4096.0, w=12)
    SI('WS', 'WS', 1229)
    # K3 Lay: the weights of the Fan (0 .. 512) and the Scatter (512 .. 1023) against the Lattice (Q15); the
    # intrinsic motion sI = 0.15 wF + wS, the Lattice's swing sL = 1 - wF - wS; the centre's y
    SI('x', 'gk3', -32768)
    S('ADD', 'wF', 'zero', s='x', m=QS | NQ)
    S('MNX', 'wF', 'wF', s='zero', m=QS | MAX)
    SM('y', 'x', 64 / 32768.0, w=15)
    S('ADD', 'wS', 'x', s='y', m=QS)
    S('MNX', 'wS', 'wS', s='zero', m=QS | MAX)
    S('MNX', 'wS', 'wS', s=32768, m=QS)
    SM('sI', 'wF', 307 / 2048.0, w=11)
    S('ADD', 'sI', 'sI', s='wS', m=QS)
    SI('sL', 'zero', 32768)
    S('ADD', 'sL', 'sL', s='wF', m=QS | NQ)
    S('ADD', 'sL', 'sL', s='wS', m=QS | NQ)
    SM('YF', 'wF', 395 / 4096.0, w=12)                  # (1330 - 540) x 4 / 32768
    SI('YF', 'YF', 2048)
    SI('YF', 'YF', CY4 - 2048)
    # K4 Tape: ts = 0.5 x 5^(K4 / 1023) (Q12, 33 entries interpolated); each channel's 256 / lambda x ts
    S('DIV', 'y', 'gk4', s=2048, m=QS)
    S('MUL', 'z', 'y', s=2048, m=QS)
    S('ADD', 'z', 'gk4', s='z', m=QS | NQ)              # the fraction (Q11)
    S('TAB', 'x', 'gk4', s=UT['TS'], w=11)
    SI('y', 'gk4', 2048)
    S('TAB', 'y', 'y', s=UT['TS'], w=11)
    S('ADD', 'y', 'y', s='x', m=QS | NQ)
    S('MUL', 'y', 'y', s='z', w=11, m=QS)
    S('ADD', 'x', 'x', s='y', m=QS)
    for kn, (k, w) in zip(('KR', 'KG', 'KB'), KC_MULI):
        SM(kn, 'x', -k / float(1 << w), w=w)          # negative: the cells' sums count the tape positive
    # P12 Thickness: the plate, 0 .. 560 nm, as each channel's phase byte (out at the vblank)
    for pn, (k, w) in zip(('pr', 'pg', 'pb'), KP_MULI):
        SM(pn, 'gpp', k / float(1 << w), w=w)
        SM(pn, pn, 1 / 64.0, w=6)
    # K5 Speed: the rate 0.2 .. 4 (Q12, 17 entries interpolated); RT4 = rate x the field period / 4 us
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
    S('MUL', 'RT4', 'x', s='tf', w=14, m=QS)
    # the Lattice's swing: sL x 1/16 turn x sin(2 pi phL) (Q24)
    S('SIN', 'y', 'phL')
    S('MUL', 'SWL', 'y', s='sL', w=10, m=QS)
    # the camera's AL (Bouquet's measure, turns Q24, +-0.6 rad): the light's spread (Video) or a 20-s wave (Osc),
    # both x K6, eased 1/8 a field; the scissor cam = 0.05 turn x sw, sw = AL / 0.4 rad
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
    SM('y', 'tf', TURN / 20e6)                          # 1 turn in 20 s
    S('ADD', 'tosc', 'tosc', s='y', m=QS)
    S('SIN', 'z', 'tosc')
    SM('z', 'z', 0.4 / (2 * math.pi) * TURN / 32767)    # x 0.4 rad
    S('IN', 'x', w=P_K6)
    S('MUL', 'z', 'z', s='x', w=4, m=QS | AH)           # x K6
    a.label('alc')
    S('ADD', 'z', 'z', s='AL', m=QS | NQ)
    SM('y', 'tf', 0.125 * 60 / 1e6 * 65536)             # 1/8 a field at 60 Hz (Q16)
    S('MUL', 'z', 'z', s='y', w=10, m=QS | AH)
    S('ADD', 'AL', 'AL', s='z', m=QS)
    S('MUL', 'cam', 'AL', s=int(round(0.05 * 2 * math.pi / 0.4 * 64 * 512)), w=9, m=QS | AH)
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




# --------------------------------------------------------------------------------------------------------------
# power-up: every phase 0 (the hero: the page's still is the strips at their table angles and centres)
# --------------------------------------------------------------------------------------------------------------
RF_INIT = None


def main():
    a = PROGRAM()
    code = a.finish()
    umem = code + [0] * (TBASE - len(code)) + UTAB + [0] * (SBASE - TBASE - len(UTAB)) + a.sinit
    assert len(umem) == 512
    rf = [0] * 512
    cc = [class_consts(c) for c in range(7)]
    keys = ['PY4', 'FRX', 'FRY', 'FBX', 'FBY', 'ABD', 'K16', 'SPX', 'SPY', 'VXQ', 'VYQ']
    parts = ["-- Generated by polage.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package polage_pkg is",
             vhd_table("C_PL_UMEM", 512, 32, umem), vhd_table("C_PL_CRAM", 512, 16, CRAM),
             vhd_table("C_PL_RFI", 512, 24, rf),
             int_table("C_PL_TF", TF_US, 0, 65535), int_table("C_PL_TCLASS", TCLASS, 0, 7)]
    for k in keys:
        parts.append(int_table("C_PL_" + k, [cc[c][k] for c in range(7)] + [0], 0, (1 << 23) - 1))
    parts += [vhd_table("C_PL_EXP", 256, 10, colour_table()), "end package polage_pkg;", ""]
    with open(os.path.join(HERE, "polage_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
