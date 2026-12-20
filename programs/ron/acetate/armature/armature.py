#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
ARMATURE v0.1.0 (Acetate) - build hook.  Writes armature_pkg.vhd next to this file (pure python, run by the builder
with the system python3).  The integer model (.acetate_work/rb_armature/imodel.py) imports this file: VE below is the
bit-exact emulator of the per-field vector engine (Soliton's engine, armature_ve.vhd, plus the stride offset), so the
model and the RTL run one microprogram.

THE MECHANISM.  One equation of motion and one layout, eight FORMS (K6), each a row of constants (FORMS below).
32 lanes a side; K2 gives S = 1 .. 8 links an arm, lane k = arm a x S + link s; K3 the arms A.  Per lane: phi (turns
Q24, the link's turn from its arm's rest direction rho) and om (turns/s Q20).  A substep (h = rate / 600 s, the
substeps a field = round(600 / field rate)):
    om += om (mu (1 - min(r^2, 6)) - c) h,  r = om / (W0 f)                         the pump and the damping
    om += [kb (phi[k-1] - phi) + kb (phi[k+1] - phi) - ks phi (shoulder)
           + kx ((phi[k+S] - phi) + (phi[k-S] - phi))                               the neighbour arms (masked ends;
           - G gF sin(rho + phi) + wind] f^2 h                                       head mirror -2 phi; crank ghosts)
    phi += om h
Every coefficient carries f^2 h per lane (per field), so the substep is a handful of vector ops.

VECTOR ENGINE (Soliton's).  Every vector instruction runs over 32 elements.
  RF    512 x 24  16 vector registers x 32 elements
  CODE  512 x 32  microcode (ROM)
  DATA  256 x 32  tables 0..127 (16-bit entries, two a word; at UMEM 512..639), scalars 192..255 (UMEM 704..767)
  CRAM  512 x 16  quarter sine 0..255 (Q15, mid-cell); films 256..471 (Light byte 15:8, Gel byte 7:0)
Instruction word: [31] scalar, [30:27] op;
  vector  [26:23] d, [22:19] a, [18:15] b, [14:9] s, [8:4] w, [3:0] m
  scalar  [26:21] d, [20:15] a, [14:9] s, [8:4] w, [3:0] m   (A = S[a], B = S[d], Sv = S[s])
  control op 15: [26:24] sub (0 JMP, 1 CALL, 2 RET, 3 BR, 4 WAIT, 5 GEND), [23:15] target, [14:9] s, [3:0] m
  scalar op 8 = ADDI: A +- ({s, w} << (m2 ? 5 : 0));  scalar op 14 = MULI: rnd(lo(A) x signed {s, m}, w)
  ADD element offsets (w[1:0] for A, w[3:2] for B): 0, +1, -1, and 3 = the STRIDE: +st on A, -st on B (mod 32),
  st = a 5-bit latch set by OUT port 3.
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
NCODE = 512                     # CODE ROM
TBASE = 512                     # DATA RAM word 0 (tables: a 128-word window)
TWIN = 128
SBASE = 704                     # scalars (DATA RAM 192..255)
UMEM_N = 768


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
# films (Soliton's six sets x 12 positions)
# --------------------------------------------------------------------------------------------------------------
PALS = [   # Dusk, Garden, Ember, Ice, Neon, Prism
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

# per timing ID: field period (us), substeps a field, class (for the virtual -> real scales)
FIELD_HZ = [59.94, 50.0, 59.94, 24.0, 59.94, 50.0, 59.94, 30.0, 50.0, 23.976, 60.0, 25.0, 50.0, 29.97, 60.0, 60.0]
TF_US = [int(round(1e6 / f)) for f in FIELD_HZ]
NSUB = [int(round(600.0 / f)) for f in FIELD_HZ]
TCLASS = [3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0]
VXS = [1.0, 1.0, 2 / 3, 0.5, 0.5, 0.5, 0.5]                      # real px per virtual px
VYS = [1.0, 0.5, 2 / 3, 256 / 1138, 256 / 960, 256 / 576, 256 / 480]   # real lines per virtual line
R_ROD, R_BEAD, R_JOINT, R_SPINE = 1.4, 6.5, 3.2, 1.6               # virtual px
SPINE_Y = 525.0
SPINE_RGB, SPINE_D = (0.9, 0.9, 0.9), 77                           # density 0.30 (Q8)
CY = SPINE_Y


def class_consts(c):
    """The line engine's per-class constants (the RTL's package): real px / lines Q2.  The spine's y and the rods'
    nibs are what the engine's SM gives from VX / VY (they must agree).  FB* / ABD: the tip's bead (6.5 px), FJ* / AJD:
    a joint's bead (3.2 px)."""
    vx, vy = VXS[c], VYS[c]
    qx, qy = vq(c)
    q2 = lambda v: int(round(4 * v))
    return dict(PY4=sm_val(qy, CY * 4 / 1024.0),
                FRX=sm_val(qx, R_ROD * 4 / 1024.0), FRY=sm_val(qy, R_ROD * 4 / 1024.0),
                FBX=q2(R_BEAD * vx), FBY=q2(R_BEAD * vy), ABD=q2(R_BEAD * math.sqrt(2) * vx),
                FJX=q2(R_JOINT * vx), FJY=max(2, q2(R_JOINT * vy)), AJD=q2(R_JOINT * math.sqrt(2) * vx),
                K16=int(round(16 * vx / vy)),
                SPX=q2(R_SPINE * vx), SPY=max(2, q2(R_SPINE * vy)),
                VXQ=qx, VYQ=qy)


def _wspine():
    """The spine's packed film weight (grey 0.9, density 0.30), Gel and Light."""
    out = []
    for light in (0, 1):
        ws = []
        for v in SPINE_RGB:
            byte = int(round(v * LIGHT_B)) if light else int(round(-math.log10(v) * GEL_B))
            ws.append(rnd(byte * SPINE_D, 9))
        out.append(ws[0] + 256 * ws[1] + 65536 * ws[2])
    return out


WSPINE = _wspine()


# --------------------------------------------------------------------------------------------------------------
# the forms (r21_core.js FORMS): a row of constants each
# --------------------------------------------------------------------------------------------------------------
PI, TAU = math.pi, 2 * math.pi
FORMS = [
    dict(key="curtain", C=[0, -30], D=[935, 0], R=0, Q=0, b0=0, db=0, L0=1010, lam=0, kap=0.46, plaw=1, gF=1, ks=0,
         kb=7, kx=0, mu=0.9, eF=1.0, c=0.02, wind=[0, 0.2, 0, 0], thru=0, head=1, ring=0, conv=0, init=0.55,
         film=9000),
    dict(key="fan", C=[0, 1035], D=[0, 0], R=0, Q=0, b0=PI, db=-0.46 * PI, L0=900, lam=0.0, kap=0.3, plaw=0,
         gF=0.45, ks=13, kb=7, kx=0, mu=0.8, eF=0.62, c=0.04, wind=[0, 0.15, 0, 0], thru=0, head=1, ring=0, conv=0,
         init=0.3, film=9000),
    dict(key="suns", C=[480, 540], D=[0, 0], R=120, Q=0, b0=PI, db=-TAU, L0=335, lam=0, kap=0, plaw=0, gF=0.6, ks=13,
         kb=6, kx=0, mu=0.0, eF=1, c=0.8, wind=[8.5, 0.2, 2, 0.3], thru=0, head=0, ring=1, conv=0.01, init=0.0,
         film=6200),
    dict(key="twist", C=[0, 525], D=[945, 0], R=0, Q=0, b0=0, db=0, L0=430, lam=0, kap=0, plaw=0, gF=1.0, ks=0,
         kb=9, kx=110, mu=0, eF=1, c=0.35, wind=[4.2, 0.07, 0, 0], thru=0.3, head=1, ring=0, conv=0, init=0.0,
         film=9800),
    dict(key="reeds", C=[0, 1100], D=[900, 0], R=0, Q=0, b0=PI, db=0, L0=1030, lam=-0.42, kap=0, plaw=0, gF=0.45,
         ks=13, kb=10, kx=0, mu=0.0, eF=1, c=0.6, wind=[9.0, 0.17, 0.85, 0.55], thru=0, head=1, ring=0, conv=0,
         init=0.0, film=9000),
    dict(key="whirl", C=[480, 540], D=[0, 0], R=0, Q=0, b0=0, db=TAU, L0=250, lam=0.9, kap=0.32, plaw=0, gF=0.035,
         ks=0, kb=5, kx=0, mu=1.6, eF=0.85, c=0.0, wind=[0, 0.1, 0, 0], thru=0, head=0, ring=1, conv=0, init=0.0,
         spin=1, film=7000),
    dict(key="toss", C=[40, 1010], D=[880, 0], R=0, Q=860, b0=0, db=0, L0=190, lam=0, kap=0, plaw=0, gF=0.0, ks=0,
         kb=5, kx=0, mu=2.0, eF=0.8, c=0.0, wind=[0, 0.1, 0, 0], thru=1.0, head=0, ring=0, conv=0.085, init=0.0,
         spin=1, film=5200),
    dict(key="plume", C=[0, 1010], D=[0, -900], R=0, Q=0, b0=0.56 * PI, db=0.2 * PI, L0=900, lam=-0.72, kap=0,
         plaw=0, gF=0.3, ks=20, kb=10, kx=0, mu=0.0, eF=1, c=0.6, wind=[9.5, 0.2, 1.1, 0.3], thru=0, head=0, ring=0,
         conv=0, init=0.0, film=9000),
]
NFORM = len(FORMS)
FORM_NAMES = ["Curtain", "Fan", "Suns", "Twist", "Reeds", "Whirl", "Toss", "Plume"]
O16 = 32768                     # offset of the signed columns


def form_columns():
    """The table columns (16-bit entries, one per form).  The seam (Toss: thrown sticks) is the form with a throw
    arc (Q > 0); the crank (Twist) is the form with its own kx > 0."""
    cols = {}

    def col(name, fn):
        cols[name] = [int(round(fn(F))) for F in FORMS]

    col('CX2', lambda F: 16 * (F['C'][0] + F['D'][0] / 2.0))                # virtual px Q4
    col('CY2', lambda F: 16 * (F['C'][1] + F['D'][1] / 2.0 - F['Q']) + O16)  # virtual px Q4 + offset
    col('DX', lambda F: F['D'][0])
    col('DY', lambda F: F['D'][1] + O16)
    col('R', lambda F: 16 * F['R'])
    col('Q', lambda F: 64 * F['Q'])
    col('B0', lambda F: ((F['b0'] + F['db'] / 2.0) / TAU % 1.0) * 65536 % 65536)   # turns Q16
    col('DB', lambda F: F['db'] / TAU * 16384 + O16)                        # turns Q14 + offset
    col('L0', lambda F: F['L0'])
    col('LAM', lambda F: F['lam'] * 16384 + O16)
    col('KAP', lambda F: F['kap'] * 2048)
    col('PLAW', lambda F: F['plaw'])
    col('GF', lambda F: F['gF'] * 16384)
    col('KS', lambda F: F['ks'] * 256)
    col('KB', lambda F: F['kb'] * 256)
    col('KX', lambda F: F['kx'] * 16)
    col('MU', lambda F: F['mu'] * 16384)
    col('EF', lambda F: F['eF'] * 16384)
    col('C', lambda F: F['c'] * 16384)
    col('W0', lambda F: F['wind'][0] * 2048)
    col('W1', lambda F: F['wind'][1] * 65536)
    col('W2', lambda F: F['wind'][2] * 16384)
    col('W3', lambda F: F['wind'][3] * 65536)
    col('THRU', lambda F: F['thru'] * 16384)
    col('CONV', lambda F: F['conv'] * 524288)
    col('POSE', lambda F: O16 - 1 if F.get('spin') else O16 + F['init'] / TAU * 65536)
    col('FILM', lambda F: F['film'] / 8.0)
    col('HEAD', lambda F: F['head'])
    col('RING', lambda F: F['ring'])
    for k, v in cols.items():
        assert all(0 <= x < 65536 for x in v), (k, v)
    return cols


FCOLS = form_columns()
# K1 / K5 / P12 exponentials: one 17-entry table of 512 x 2^(6 i / 16), interpolated (EXPO)
EXPT = [int(round(512 * 2 ** (6.0 * i / 16))) for i in range(17)]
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
    add('EXPT', EXPT)
    for name, vals in FCOLS.items():
        add(name, vals)
    words = [ent[2 * i] | (ent[2 * i + 1] << 16) for i in range(len(ent) // 2)]
    assert len(words) <= TWIN, len(words)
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
ST = 'st'
OFF = {0: 0, 1: 1, -1: 2, ST: 3}        # ADD element offsets (w field): A in w[1:0], B in w[3:2]
# IN ports: K1, K2's zone (S - 1), K3, the glide factor (Q12: 4096 = none; 256 = 1/16 a field; 512 at 24 - 30 fields
# a second), K5, K6's zone (the form), P12, the field-latched Colour-by / Couple, the field period (us), the substeps
# a field, the class's virtual -> real scales (Q10)
P_K1, P_K2, P_K3, P_GF, P_K5, P_K6, P_P12 = range(7)
P_S8, P_S11, P_TF, P_NSUB, P_VX, P_VY = 8, 9, 10, 11, 13, 14
Q_N, Q_SP, Q_ST = 0, 1, 3               # OUT ports: the drawn lanes (31: all), the spine on, the stride latch


def vq(c):
    """The class's virtual -> real scales, Q10 (the VX / VY ports)."""
    return int(round(1024 * VXS[c])), int(round(1024 * VYS[c]))


DEFAULTS = dict(k1=512, k2=1, k3=1023, k4=0, k5=409, k6=1, p12=460)


def set_ports(ve, tid=14, s8=0, s11=0, k1=512, k2=1, k3=1023, k5=409, k6=1, p12=460, s7=1):
    """The IN ports as the fabric presents them (armature.vhd p_vctl).  k2, k6: the decoded zones (0 .. 7); the K2
    port gives S = the zone + 1."""
    c = TCLASS[tid]
    slow = tid in (3, 7, 9, 11, 13)
    P = ve.inp
    P[P_K1], P[P_K2], P[P_K3], P[P_K5], P[P_K6], P[P_P12] = k1, k2 + 1, k3, k5, k6, p12
    P[P_GF] = 4096 if not s7 else (512 if slow else 256)
    P[P_S8], P[P_S11] = s8, s11
    P[P_TF], P[P_NSUB] = TF_US[tid], NSUB[tid]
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
    k, w = sm_kw(f)
    return rnd(lo18(x) * k, w)


class Asm:
    def __init__(self):
        self.code = []
        self.labels = {}
        self.fix = []
        self.sc = {}
        self.sinit = [0] * 64
        self.alias = {}

    def scal(self, name, init=None):
        name = self.alias.get(name, name)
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
        else:
            assert oa == 0 and ob == 0, op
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
TURN = 1 << 24
DT = 600.0 / (512 * 1e6)        # sim seconds per unit of ht = HQ x tf / 2^15
PHI, OM = 0, 1
# the substep's per-field vectors (made in the setup, before the substeps)
KM, KSF, KXF, GFV, FCV, RHO, IWP = 2, 3, 4, 5, 6, 7, 8
LI = 11                         # the lane code a x 32 + s (made at a reset and at boot)
TT, F2 = 14, 15                 # t' (the arm's place - 1/2, turns Q24) and f (then f^2, Q14), kept into the prep
# the drawing (the prep -> the geometry pass -> rodw)
EX, EY, BX, BY, IW, GV, RI = 2, 3, 4, 5, 8, 9, 10
# scalar slots shared by lifetime: the substep's (b*) are dead before the prep makes its own
ALIASES = dict(gf='t2', tf='t2', ht='t1',
               nMUH='b0', MC='b1', cU='b2', cH='b3', cnt='b7',
               vx='b0', vy='b1')
OMX = 7 << 20                   # the substeps' om clamp, 7 turns/s (Q20)
LG_SPEED = math.log2(2.6 / 0.14)
LG_G = math.log2(6.2 / 0.16)
LG_W0 = math.log2(9.5 / 0.22)
LG_WA = math.log2(2.7 / 0.2)


def _sl(a, dx, dy, hw=True):
    """The slope dx / dy (Q2) -> dy = the float slope; with hw, dx = rx + ry |s| (Q2), |s| by its top bits."""
    a.V('DIV', dx, dx, dy, w=12)                        # s = dx 2^12 / dy (Q12.12, saturating)
    a.V('FLT', dy, dx)
    if hw:
        a.V('CSG', dx, dx)
        a.V('MUL', dx, dx, s='ry', w=6, m=QS | AH)      # hi(|s|): a steep slope keeps its size
        a.V('ADD', dx, dx, s='rx', m=QS)
        a.V('MNX', dx, dx, s=65535, m=QS)


def _weight(a, films, dens, dst, tmp):
    """dst = the packed signed film weight w_r + 256 w_g + 65536 w_b, w_c = rnd(film_c x density, 9)."""
    r, g, b = films
    if isinstance(dens, str):
        a.V('MUL', dst, b, w=9, s=dens, m=QS)
        a.V('MUL', tmp, g, w=9, s=dens, m=QS)
        a.V('MUL', dst, dst, tmp, s=256, m=QS | ACC)
        a.V('MUL', tmp, r, w=9, s=dens, m=QS)
        a.V('MUL', dst, dst, tmp, s=256, m=QS | ACC)
    else:
        a.V('MUL', dst, b, dens, w=9)
        a.V('MUL', tmp, g, dens, w=9)
        a.V('MUL', dst, dst, tmp, s=256, m=QS | ACC)
        a.V('MUL', tmp, r, dens, w=9)
        a.V('MUL', dst, dst, tmp, s=256, m=QS | ACC)


def _lane_s(a, d):
    """d = s = LI - 32 a, a = (LI + 16) >> 5."""
    a.V('MUL', d, LI, s=1, w=5, m=QS)
    a.V('MUL', d, d, s=32, m=QS)
    a.V('ADD', d, LI, d, m=NQ)


def _tab(a, d, col):
    """d = the form's entry of a table column (s is 6 bits: a column past word 63 is reached by fmh = fm + 120, whose
    idx / 2 adds 60 words)."""
    u = UT[col]
    if u < 64:
        a.S('TAB', d, 'fm', s=u, w=0)
    else:
        assert u - 60 < 64, col
        a.S('TAB', d, 'fmh', s=u - 60, w=0)


def PROGRAM(hero=None, boot_reset=False):
    """hero: the power-up scalars (HERO below); boot_reset: the first field restarts the form (the hero's run)."""
    a = Asm()
    V, S, C, SI, SM = a.V, a.S, a.C, a.SI, a.SM
    H = HERO if hero is None else hero
    a.alias.update(ALIASES)
    a.scal('zero', 0)
    a.scal('first', 1)
    a.scal('gk1', H['gk1'])
    a.scal('gpp', H['gpp'])
    a.scal('crank', H['crank'])
    a.scal('wph', H['wph'])
    a.scal('cph', H['cph'])
    a.scal('fmo', -1 if boot_reset else DEFAULTS['k6'])
    a.scal('So', DEFAULTS['k2'] + 1)
    a.scal('S', DEFAULTS['k2'] + 1)
    a.scal('d010', 26)                                  # the rods' and beads' base density 0.10 (Q8)

    C('JMP', 'boot')

    # ================================================================ per field: the geometry pass (the vblank)
    a.label('main')
    C('WAIT')
    V('OUTS', 0, EY, EX, w=0)                           # E
    V('OUTS', 0, BY, BX, w=1)                           # B
    V('ADD', 6, EY, s=0, m=QS, oa=ST)                   # E' = E of lane k + S (the same link of the next arm)
    V('ADD', 7, EX, s=0, m=QS, oa=ST)
    V('OUTS', 0, 6, 7, w=2)
    V('ADD', 6, BY, s=0, m=QS, oa=ST)                   # B'
    V('ADD', 7, BX, s=0, m=QS, oa=ST)
    V('OUTS', 0, 6, 7, w=3)
    # the edges: E -> B (the rod), E -> B' (the web's diagonal), B -> B', E -> E'
    V('ADD', 6, BX, EX, m=NQ)
    V('ADD', 7, BY, EY, m=NQ)
    V('ADD', 12, BX, EX, m=NQ, oa=ST)
    V('ADD', 13, BY, EY, m=NQ, oa=ST)
    V('ADD', 14, BX, BX, m=NQ, oa=ST)
    V('ADD', 15, BY, BY, m=NQ, oa=ST)
    V('ADD', BX, EX, EX, m=NQ, oa=ST)
    V('ADD', BY, EY, EY, m=NQ, oa=ST)
    _sl(a, 14, 15, hw=False)                            # f4 (R15)
    # the web's two triangles (E, B, B') and (E, B', E'), twice their areas in 4 px^2
    V('MUL', EX, 6, 13, w=6)
    V('MUL', EY, 7, 12, w=6)
    V('ADD', EX, EX, EY, m=NQ)                          # T1
    V('MUL', EY, 12, BY, w=6)
    V('MUL', 14, 13, BX, w=6)
    V('ADD', EY, EY, 14, m=NQ)                          # T2
    _sl(a, 6, 7)                                        # the rod: {slope, half-width}
    V('OUTS', 0, 7, 6, w=5)
    _sl(a, BX, BY, hw=False)                            # f2
    V('OUTS', 0, BY, 15, w=13)                          # {f2, f4}
    _sl(a, 12, 13, hw=False)                            # f5
    V('OUTS', 0, 13, 13, w=14)
    # the web's density clamp(M / area, 0.11, 0.55) x (1, the head web 1/2, off 0)
    V('ADD', 6, EX, EY)
    V('CSG', 6, 6)
    V('DIV', 6, 0, 6, s='CQ', w=9, m=NS)
    V('MNX', 6, 6, s=141, m=QS)
    V('MNX', 6, 6, s=28, m=QS | MAX)
    V('MUL', 6, 6, GV, w=1)
    V('TAB', 7, IW, s=PALB, w=15, m=SEL | PAL)
    V('TAB', 9, IW, s=PALB + PALC, w=15, m=SEL | PAL)
    V('TAB', 14, IW, s=PALB + 2 * PALC, w=15, m=SEL | PAL)
    _weight(a, (7, 9, 14), 6, 12, 13)                   # Pq
    V('CSG', 13, 12, EX, m=CB)                          # Pq1, by T1's side
    V('CSG', 14, 12, EY, m=CB)                          # Pq2, by T2's side
    V('IDX', 15)
    V('ADD', 15, 15, s='hl', m=QS | NA)                 # hl - k: < 0 in the head block (its level edges: nothing)
    V('ADD', 6, 14, s=0, m=QS | NA)                     # E -> E': -Pq2
    V('CSG', 6, 6, 15, m=CB | ZR)
    V('OUTS', 0, 6, 6, w=9, m=FMT)
    V('ADD', 6, 13, 14, m=NQ, ob=ST)                    # E -> B: Pq1 - Pq2[k - S]
    V('OUTS', 0, 6, 6, w=10, m=FMT)
    V('CSG', 6, 13, 15, m=CB | ZR)                      # B -> B': Pq1
    V('OUTS', 0, 6, 6, w=11, m=FMT)
    V('ADD', 6, 14, 13, m=NQ)                           # E -> B': Pq2 - Pq1
    V('OUTS', 0, 6, 6, w=12, m=FMT)
    C('CALL', 'rodw')                                   # the rods' and beads' films (still in the vblank)
    C('GEND')

    # ================================================================ the picture: the field's scalars
    a.label('field')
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
    # the form (K6's zone) and the links (K2's zone + 1); the arms A = amin + round((amax - amin) K3), amax = 32 / S
    # less the copy blocks (the head's mirror, the ring's closing arm), amin 2 (6 with the seam: Toss)
    S('IN', 'fm', w=P_K6)
    SI('fmh', 'fm', 120)
    S('IN', 'S', w=P_K2)                                # (the fabric gives S = the zone + 1)
    _tab(a, 'hd', 'HEAD')
    _tab(a, 'rg', 'RING')
    _tab(a, 'kx', 'KX')                                 # the form's own kx: the crank form (Twist)
    _tab(a, 'qf', 'Q')                                  # the throw arc: the seam form (Toss)
    S('MNX', 'qf', 'qf', s=1, m=QS)
    S('ADD', 'x', 'hd', s='rg', m=QS)
    S('DIV', 'y', 32, s='S', m=QS)
    S('ADD', 'y', 'y', s='x', m=QS | NQ)                # amax
    SM('z', 'qf', 4, w=0)
    SI('z', 'z', 2)
    S('MNX', 'z', 'z', s='y', m=QS)                     # amin
    S('ADD', 'y', 'y', s='z', m=QS | NQ)
    S('IN', 'x', w=P_K3)
    S('MUL', 'y', 'y', s='x', w=10, m=QS)
    S('ADD', 'A', 'y', s='z', m=QS)
    # a new form or a new S restarts the pose (the arms do not)
    S('ADD', 'y', 'fm', s='fmo', m=QS | NQ)
    C('BR', 'rst', s='y', m=NE)
    S('ADD', 'y', 'S', s='So', m=QS | NQ)
    C('BR', 'rst', s='y', m=NE)
    a.label('frs')
    SI('Sm1', 'S', -1)
    S('OUT', 'x', 'S', w=Q_ST)                          # the stride: the next arm
    S('OUT', 'x', 'kx', w=Q_SP)                         # the spine (Twist: kx /= 0)
    # K5 Speed: rate = 0.14 x 18.6^k; a substep h = rate / 600 s, HQ = h x 2^24; ht = h x the field (us) / 2^15
    S('IN', 'x', w=P_K5)
    SM('ex', 'x', LG_SPEED * 32768 / (6 * 1023.0))
    C('CALL', 'expo')
    SM('HQ', 'ev', 0.14 / 512 / 600 * TURN)
    S('IN', 'tf', w=P_TF)
    S('MUL', 'ht', 'HQ', s='tf', w=15, m=QS)
    # the conveyor (Suns, Toss): t += conv sqrt(G / 7) dt, sqrt(G / 7) = 0.4 x 6.2^K1; non-conveyor forms t = (a +
    # 1/2) / A; the seam (Toss) restarts an arm whose t wraps (dcs: the step, 0 without the seam)
    SM('ex', 'gk1', LG_G / 2 * 32768 / (6 * 65472.0))
    C('CALL', 'expo')
    _tab(a, 'x', 'CONV')
    S('MUL', 'x', 'ht', s='x', w=15, m=QS)
    S('MUL', 'x', 'x', s='ev', w=15, m=QS)
    SM('x', 'x', 32768 / 16.0 * DT * 0.4 / 512 * TURN)
    S('ADD', 'cph', 'cph', s='x', m=QS)                 # (0 in the other forms: a reset clears it)
    SI('dcs', 'qf', -1)
    S('CSG', 'dcs', 'x', m=CB | ZR)
    # the wind's phase (wind[1] a sim second)
    _tab(a, 'x', 'W1')
    S('MUL', 'x', 'ht', s='x', w=15, m=QS)
    SM('x', 'x', 32768 * DT * TURN / 65536)
    S('ADD', 'wph', 'wph', s='x', m=QS)
    # Twist's crank: the target P12 x 5 turns (Q20), followed at 1.6 turns a sim second at most; c24 in Q24
    SM('x', 'gpp', 80, w=0)
    S('ADD', 'x', 'x', s='crank', m=QS | NQ)
    SM('y', 'ht', 1.6 * 2 ** 20 * DT)
    S('MNX', 'x', 'x', s='y', m=QS)
    S('ADD', 'y', 'zero', s='y', m=QS | NQ)
    S('MNX', 'x', 'x', s='y', m=QS | MAX)
    S('ADD', 'crank', 'crank', s='x', m=QS)
    S('MUL', 'c24', 'crank', s=1024, m=QS | AH)        # x 16 (Q24)

    # ================================================================ the setup: the substeps' per-field vectors
    _lane_s(a, 13)                                      # s
    V('MUL', TT, LI, s=1, w=4, m=QS)                    # 2a
    SI('x', 'A', -1)
    V('ADD', TT, TT, s='x', m=QS | NQ)                  # 2a + 1 - A
    SM('x', 'A', 2, w=0)
    V('DIV', TT, TT, s='x', w=15, m=QS)
    V('MUL', TT, TT, s=512, m=QS)
    V('ADD', TT, TT, s='cph', m=QS)                     # t' = (a + 1/2) / A + cph - 1/2 (wraps: a copy block = arm 0)
    # f = 1 + kap t (Q14); 1 / (W0 f), W0 = eF x 0.22 x 43.2^P12 (rad/s); f^2
    _tab(a, 'x', 'KAP')
    V('MUL', F2, TT, s='x', w=15, m=QS | AH)
    SM('x', 'x', 4, w=0)
    SI('x', 'x', 16384)
    V('ADD', F2, F2, s='x', m=QS)
    SM('ex', 'gpp', LG_W0 * 32768 / (6 * 65472.0))
    C('CALL', 'expo')
    _tab(a, 'x', 'EF')
    S('MUL', 'x', 'x', s='ev', w=14, m=QS)
    S('DIV', 'x', 7311, s='x', w=12, m=QS)              # 2^12 pi / W0 (7311 = pi 512 / 0.22; s/turn Q12 ...)
    V('DIV', IWP, 0, F2, s='x', w=14, m=NS)             # ... / f
    V('MUL', F2, F2, F2, w=14)
    # the joints' springs kb kq, the shoulders' ks kq (kq = S^2 in a sprung form, else 1), x f^2 h 2^14
    _tab(a, 'y', 'KS')
    SI('z', 'zero', 1)
    C('BR', 'nsq', s='y', m=EQ)
    S('MUL', 'z', 'S', s='S', m=QS)
    a.label('nsq')
    _tab(a, 'x', 'KB')
    S('MUL', 'x', 'HQ', s='x', w=15, m=QS)
    S('MUL', 'x', 'x', s='z', w=3, m=QS)
    V('ADD', 12, 13, s=1, m=QS | NQ)                    # s - 1: < 0 at the shoulders
    V('MUL', KM, F2, s='x', w=14, m=QS)
    V('CSG', KM, KM, 12, m=CB | ZR)
    S('MUL', 'x', 'HQ', s='y', w=15, m=QS)
    S('MUL', 'x', 'x', s='z', w=3, m=QS)
    V('ADD', 12, 13, s=0, m=QS | NA)                    # -s: < 0 off the shoulders
    V('MUL', KSF, F2, s='x', w=14, m=QS)
    V('CSG', KSF, KSF, 12, m=CB | ZR)
    # the neighbour arms: kx (+ 26 with Couple)
    S('IN', 'x', w=P_S11)
    SM('x', 'x', 26 * 16, w=0)
    S('ADD', 'x', 'x', s='kx', m=QS)
    S('MUL', 'x', 'HQ', s='x', w=14, m=QS)
    V('MUL', KXF, F2, s='x', w=14, m=QS)
    # K1 Gravity: G = 7 x 0.16 x 38.75^K1 (rad/s^2) x gF
    SM('ex', 'gk1', LG_G * 32768 / (6 * 65472.0))
    C('CALL', 'expo')
    _tab(a, 'x', 'GF')
    S('MUL', 'x', 'ev', s='x', w=13, m=QS)
    S('MUL', 'x', 'x', s='HQ', w=15, m=QS)
    SM('x', 'x', -7 * 0.16 * 16384 / (512 * 16 * TAU))
    V('MUL', GFV, F2, s='x', w=14, m=QS)
    # rho = b0 + db t
    _tab(a, 'x', 'DB')
    SI('x', 'x', -O16)
    SM('x', 'x', 4, w=0)                                # db (turns Q16)
    V('MUL', RHO, TT, s='x', w=10, m=QS | AH)
    _tab(a, 'x', 'B0')
    SM('x', 'x', 256, w=0)
    V('ADD', RHO, RHO, s='x', m=QS)
    # the wind: wamp sin(wph - w2 t - w3 s / S) f^2, wamp = wind0 x 0.2 x 13.5^P12
    _tab(a, 'x', 'W2')
    V('MUL', 12, TT, s='x', w=8, m=QS | AH)             # w2 t'
    S('MUL', 'x', 'x', s=512, m=QS)                     # w2 / 2
    S('ADD', 'y', 'wph', s='x', m=QS | NQ)
    _tab(a, 'x', 'W3')
    S('DIV', 'x', 'x', s='S', m=QS)                     # w3 / S (turns Q16)
    V('MUL', 13, 13, s='x', m=QS)
    V('MUL', 13, 13, s=256, m=QS)
    V('ADD', 12, 12, 13)
    V('ADD', 12, 12, s='y', m=QS | NA)
    V('SIN', 12, 12)
    SM('ex', 'gpp', LG_WA * 32768 / (6 * 65472.0))
    C('CALL', 'expo')
    _tab(a, 'x', 'W0')
    S('MUL', 'x', 'x', s='ev', w=13, m=QS)
    S('MUL', 'x', 'x', s='HQ', w=15, m=QS)
    SM('x', 'x', 0.2 * 16 / TAU)
    V('MUL', 12, 12, s='x', w=15, m=QS)
    V('MUL', FCV, 12, F2, w=14)
    # the crank's ghosts (Twist: the lanes a >= A hold the crank)
    V('ADD', 12, PHI, s='c24', m=QS | NA)
    SM('x', 'A', 32, w=0)
    C('BR', 'ck1', s='kx', m=NE)
    SI('x', 'zero', 2048)
    a.label('ck1')
    V('ADD', 13, LI, s='x', m=QS | NQ)
    V('CSG', 12, 12, 13, m=CB | ZR)
    V('ADD', PHI, PHI, 12)
    # the seam (Toss): an arm whose t has wrapped is thrown again (phi = 0)
    V('ADD', 12, TT, s='dcs', m=QS | NQ)                # last field's t'
    V('CSG', 12, TT, 12, m=CB | ZR)                     # < 0: was >= 0, now < 0
    V('CSG', PHI, PHI, 12, m=CB | ZR)
    # the substeps' scalars: the pump and the damping (mu h, c h: Q21), the lane thresholds (LI = a x 32 + s: the
    # freeze a >= A, the next-arm mask a >= A - 1 (none in the crank form: its ghosts), the head mirror a = 0)
    _tab(a, 'x', 'MU')
    S('MUL', 'x', 'x', s='HQ', w=15, m=QS)
    SM('x', 'x', 0.25, w=2)
    S('ADD', 'nMUH', 'zero', s='x', m=QS | NQ)
    _tab(a, 'y', 'C')
    S('MUL', 'y', 'y', s='HQ', w=15, m=QS)
    SM('y', 'y', 0.25, w=2)
    S('ADD', 'MC', 'x', s='y', m=QS | NQ)
    SM('cA', 'A', 32, w=0)
    SI('cA', 'cA', -1)
    SI('cU', 'cA', -32)
    C('BR', 'ck2', s='kx', m=EQ)
    SI('cU', 'cU', 2048)
    a.label('ck2')
    SM('cH', 'hd', 32, w=0)
    SI('cH', 'cH', -1)
    S('IN', 'cnt', w=P_NSUB)
    C('BR', 'nophys', s='first', m=NE)

    # ================================================================ the substeps
    a.label('sub')
    V('MUL', 12, OM, IWP, w=13, m=AH)                   # r = om / (W0 f) (Q12)
    V('CSG', 12, 12)
    V('MNX', 12, 12, s=int(round(math.sqrt(6) * 4096)), m=QS)
    V('MUL', 12, 12, 12, w=12)                          # min(r^2, 6)
    V('MUL', 12, 12, s='nMUH', w=12, m=QS)
    V('ADD', 12, 12, s='MC', m=QS)                      # (mu (1 - r^2) - c) h (Q21)
    V('MUL', OM, OM, 12, w=15, m=AH | ACC)              # the pump and the damping, on the old om
    V('ADD', 12, PHI, PHI, ob=-1, m=NQ)                 # the joints: U = KM (phi - phi[k-1])
    V('MUL', 12, 12, KM, w=12, m=AH)
    V('ADD', 13, 12, 12, oa=1, m=NQ)                    # U[k+1] - U
    V('MUL', 12, PHI, KSF, w=12, m=AH)                  # - ks phi at the shoulders
    V('ADD', 13, 13, 12, m=NQ)
    V('ADD', 12, PHI, PHI, oa=ST, m=NQ)                 # the neighbour arms: phi[k+S] - phi ...
    V('ADD', 9, LI, s='cU', m=QS | NA)
    V('CSG', 12, 12, 9, m=CB | ZR)                      # ... not past the last arm (the crank form: its ghosts)
    V('ADD', 10, PHI, PHI, ob=ST, m=NA)                 # phi[k-S] - phi ...
    V('ADD', 9, LI, s=32, m=QS | NQ)
    V('CSG', 10, 10, 9, m=CB | ZR)                      # ... not before arm 0
    V('ADD', 12, 12, 10)
    V('ADD', 10, PHI, PHI, m=NA | NQ)                   # the head form's mirror at arm 0: -2 phi
    V('ADD', 9, LI, s='cH', m=QS | NA)
    V('CSG', 10, 10, 9, m=CB | ZR)
    V('ADD', 12, 12, 10)
    V('MUL', 12, 12, KXF, w=12, m=AH)
    V('ADD', 13, 13, 12)
    V('ADD', 12, RHO, PHI)                              # gravity
    V('SIN', 12, 12)
    V('MUL', 12, 12, GFV, w=15)
    V('ADD', 13, 13, 12)
    V('ADD', 13, 13, FCV)                               # the wind
    V('ADD', OM, OM, 13)
    V('MNX', OM, OM, s=OMX, m=QS)
    V('MNX', OM, OM, s=-OMX, m=QS | MAX)
    V('ADD', 9, LI, s='cA', m=QS | NA)                  # the unused lanes hold still
    V('CSG', OM, OM, 9, m=CB | ZR)
    V('MUL', PHI, OM, PHI, s='HQ', w=14, m=QS | AH | ACC)
    SI('cnt', 'cnt', -1)
    C('BR', 'sub', s='cnt', m=NE)
    a.label('nophys')

    # ================================================================ the prep: the drawing for the next pass
    S('IN', 'vx', w=P_VX)
    S('IN', 'vy', w=P_VY)
    # the ring's closing arm (the lanes a >= A of a ring form): phi of lane k - A S
    S('MUL', 'x', 'A', s='S', m=QS)
    S('OUT', 'x', 'x', w=Q_ST)
    SM('x', 'A', 32, w=0)
    C('BR', 'rcp', s='rg', m=NE)
    SI('x', 'zero', 2048)
    a.label('rcp')
    V('ADD', 12, PHI, PHI, ob=ST, m=NA)
    V('ADD', 13, LI, s='x', m=QS | NQ)
    V('CSG', 12, 12, 13, m=CB | ZR)
    V('ADD', PHI, PHI, 12)
    S('OUT', 'x', 'S', w=Q_ST)
    V('ADD', 12, RHO, PHI)                              # the link's direction
    V('SIN', 9, 12)
    V('SIN', 10, 12, m=COS)
    # the link L / S (virtual px Q6), L = L0 (1 + lam t) / (plaw ? f^2 : 1); real px Q2
    _tab(a, 'x', 'L0')
    SM('x', 'x', 64, w=0)
    S('DIV', 'x', 'x', s='S', m=QS)
    _tab(a, 'y', 'LAM')
    SI('y', 'y', -O16)                                  # lam (Q14)
    S('MUL', 'z', 'x', s='y', w=14, m=QS)               # lam L0 / S
    SM('u', 'z', 0.125, w=3)
    V('MUL', 13, TT, s='u', w=15, m=QS | AH)
    SM('z', 'z', 0.5, w=1)
    S('ADD', 'z', 'x', s='z', m=QS)                     # L0 (1 + lam / 2) / S
    V('ADD', 13, 13, s='z', m=QS)
    _tab(a, 'y', 'PLAW')
    V('ADD', 12, F2, s=16384, m=QS | NQ)
    V('MUL', 12, 12, s='y', m=QS)
    V('ADD', 12, 12, s=16384, m=QS)
    V('DIV', 13, 13, 12, w=14)
    V('MUL', 12, 13, s='vx', w=14, m=QS)
    V('MUL', 13, 13, s='vy', w=14, m=QS)
    V('MUL', 15, 9, 12, w=15)                           # DX
    V('MUL', 10, 10, 13, w=15)                          # DY
    # the joints: the running sum along each arm, S - 1 passes (C: the offset from the shoulder)
    _lane_s(a, 9)
    V('ADD', 9, 9, s=1, m=QS | NQ)                      # s - 1
    V('ADD', 12, LI, LI, m=NQ)
    V('ADD', 13, LI, LI, m=NQ)
    SI('cnt', 'Sm1', 0)
    C('BR', 'csd', s='cnt', m=EQ)
    a.label('csl')
    V('ADD', 2, 12, 15, oa=-1, ob=-1)
    V('CSG', 12, 2, 9, m=CB | ZR)
    V('ADD', 3, 13, 10, oa=-1, ob=-1)
    V('CSG', 13, 3, 9, m=CB | ZR)
    SI('cnt', 'cnt', -1)
    C('BR', 'csl', s='cnt', m=NE)
    a.label('csd')
    # the shoulders P = C + D t + R (sin, -cos)(2 pi t) - (0, 4 Q t (1 - t)), virtual px Q4, then real px Q2 (x from
    # the centre)
    _tab(a, 'x', 'DX')
    V('MUL', 2, TT, s='x', w=14, m=QS | AH)
    _tab(a, 'x', 'CX2')
    V('ADD', 2, 2, s='x', m=QS)
    _tab(a, 'z', 'R')
    V('SIN', 3, TT)
    V('MUL', 3, 3, s='z', w=15, m=QS)
    V('ADD', 2, 2, 3, m=NQ)
    V('MUL', 2, 2, s='vx', w=12, m=QS)                  # Px
    _tab(a, 'x', 'DY')
    SI('x', 'x', -O16)
    V('MUL', 3, TT, s='x', w=14, m=QS | AH)
    _tab(a, 'x', 'CY2')
    SI('x', 'x', -O16)
    V('ADD', 3, 3, s='x', m=QS)
    V('SIN', 4, TT, m=COS)
    V('MUL', 4, 4, s='z', w=15, m=QS)
    V('ADD', 3, 3, 4)
    _tab(a, 'x', 'Q')
    V('MUL', 4, TT, TT, w=15, m=AH | QH)                # t'^2 (Q21)
    V('MUL', 4, 4, s='x', w=15, m=QS | AH)
    V('ADD', 3, 3, 4)
    V('MUL', 3, 3, s='vy', w=12, m=QS)                  # Py
    # E = P + C, B = E + D; a thru form's first link starts thru x the link before its shoulder
    V('ADD', EX, 2, 12)
    V('ADD', EY, 3, 13)
    V('ADD', BX, EX, 15)
    V('ADD', BY, EY, 10)
    _tab(a, 'x', 'THRU')
    V('ADD', 6, 9, s=1, m=QS | NA | NQ)                 # -s
    V('MUL', 7, 15, s='x', w=14, m=QS)
    V('CSG', 7, 7, 6, m=CB | ZR)
    V('ADD', EX, EX, 7, m=NQ)
    V('MUL', 7, 10, s='x', w=14, m=QS)
    V('CSG', 7, 7, 6, m=CB | ZR)
    V('ADD', EY, EY, 7, m=NQ)
    # the head block (lanes k > hl = 31 - S of a head form): the mirror image of arm 0, from lane k + S
    SI('hl', 'zero', 99)
    C('BR', 'nhd', s='hd', m=EQ)
    SI('hl', 'zero', 31)
    S('ADD', 'hl', 'hl', s='S', m=QS | NQ)
    a.label('nhd')
    SI('x', 'hl', 1)
    V('IDX', 6)
    V('ADD', 6, 6, s='x', m=QS | NQ)                    # k - hl - 1: >= 0 in the head block
    for r, neg in ((EX, True), (EY, False), (BX, True), (BY, False)):
        V('ADD', 7, r, r, oa=ST, m=(NA | NQ) if neg else NQ)
        V('CSG', 7, 7, 6, m=CB | ZR)
        V('ADD', r, r, 7)
    # the colours: RI (the rod and its bead; < 0 = not drawn), IW (the web); film position x 11 + 1/2 (Q15)
    S('IN', 'x', w=P_S8)
    C('BR', 'cang', s='x', m=NE)
    S('DIV', 'x', 50464, s='S', m=QS)                   # 0.14 x 11 x 2^15 / S
    V('ADD', 12, 9, s=1, m=QS)                          # s
    V('MUL', 12, 12, s='x', m=QS)
    SM('x', 'x', 0.5, w=1)
    S('ADD', 'x', 'x', s=171392, m=QS)                  # + 0.43 x 11 x 2^15 + 1/2
    V('MUL', 13, TT, s=38752, w=15, m=QS | AH)          # 0.86 x 11 x 2^15 / 2^18 (Q15)
    V('ADD', 12, 12, 13)
    V('ADD', RI, 12, s='x', m=QS)                       # Place: 0.86 t + 0.14 (s + 1/2) / S
    S('DIV', 'z', 155008, s='A', m=QS)
    V('ADD', IW, RI, s='z', m=QS)                       # the web: half an arm on
    V('ADD', 12, RI, s=0, m=QS, oa=ST)                  # the head web: arm 0's own colour
    V('ADD', 12, 12, IW, m=NQ)
    V('CSG', 12, 12, 6, m=CB | ZR)
    V('ADD', IW, IW, 12)
    C('JMP', 'cdone')
    a.label('cang')
    V('SIN', 12, PHI, m=COS)                            # Angle: (1 - cos phi) / 2
    V('ADD', 12, 12, s=32767, m=QS | NA)
    V('MUL', 12, 12, s=11, w=1, m=QS)
    V('ADD', RI, 12, s=16384, m=QS)
    V('ADD', 12, PHI, PHI, oa=ST, m=NQ)                 # the web: the mean of phi and phi[k+S]
    V('MUL', 12, 12, s=256, w=3, m=QS | AH)
    V('ADD', 12, 12, PHI)
    V('SIN', 12, 12, m=COS)
    V('ADD', 12, 12, s=32767, m=QS | NA)
    V('MUL', 12, 12, s=11, w=1, m=QS)
    V('ADD', IW, 12, s=16384, m=QS)
    V('ADD', 12, IW, s=6 * 32768, m=QS | NA)            # the head web: 1/2
    V('CSG', 12, 12, 6, m=CB | ZR)
    V('ADD', IW, IW, 12)
    a.label('cdone')
    V('ADD', 12, LI, s='cA', m=QS | NA)                 # not an arm: the rod and the bead off
    V('CSG', RI, RI, 12, m=CB)
    # the web gains: 2 to the next arm (the last arm's only round a ring), 1 the head block, 0 the rest; none
    # across the seam (Toss: where the next arm's t has wrapped)
    SM('x', 'A', 32, w=0)
    C('BR', 'gring', s='rg', m=NE)
    SI('x', 'x', -32)
    a.label('gring')
    V('ADD', GV, LI, s='x', m=QS | NA)
    V('MNX', GV, GV, s=1, m=QS)
    V('MNX', GV, GV, s=0, m=QS | MAX)
    V('ADD', GV, GV, GV)
    V('ADD', 7, 6, s=1, m=QS)
    V('MNX', 7, 7, s=1, m=QS)
    V('MNX', 7, 7, s=0, m=QS | MAX)
    V('ADD', GV, GV, 7)
    S('ADD', 'x', 'zero', s='qf', m=QS | NQ)            # -1 with the seam, else 0
    V('MUL', 7, TT, s=1, m=QS | AH)                     # t' in Q18, so the difference below cannot wrap
    V('ADD', 7, 7, 7, oa=ST, m=NQ)                      # t'[k+S] - t': about -1 across the seam
    V('MNX', 7, 7, s='x', m=QS | MAX)
    V('CSG', GV, GV, 7, m=CB | ZR)
    # the webs' film amount M = film x 32 / (A S) in 4 px^2 x Q8 / 2; the rods' nibs
    _tab(a, 'x', 'FILM')
    S('MUL', 'y', 'A', s='S', m=QS)
    S('DIV', 'x', 'x', s='y', w=12, m=QS)
    S('MUL', 'y', 'vx', s='vy', w=10, m=QS)
    S('MUL', 'CQ', 'x', s='y', w=1, m=QS | AH)
    SM('rx', 'vx', R_ROD * 4 / 1024.0)
    SM('ry', 'vy', R_ROD * 4 / 1024.0)
    S('ADD', 'first', 'zero', s=0, m=QS)
    C('JMP', 'main')

    # ---------------------------------------------------------------- a reset: the form's opening pose
    a.label('rst')
    C('CALL', 'li')
    S('ADD', 'cph', 'zero', s=0, m=QS)
    _tab(a, 'x', 'POSE')
    SI('x', 'x', -O16)                                  # init (turns Q16), or -1: spin
    S('MNX', 'y', 'x', s=0, m=QS)
    SM('y', 'y', -391, w=0)
    SM('y', 'y', 256, w=0)                              # spin: 0.6 rad/s (Q20 turns/s)
    S('MNX', 'x', 'x', s=0, m=QS | MAX)
    SM('x', 'x', 256, w=0)                              # init (turns Q24): every link
    V('ADD', OM, LI, LI, m=NQ)
    V('ADD', PHI, OM, s='x', m=QS)
    V('ADD', OM, OM, s='y', m=QS)
    C('BR', 'rs2', s='kx', m=EQ)
    # the crank form: phi = crank (a + 1/2) / A, the crank at P12's target
    SM('crank', 'gpp', 80, w=0)
    SM('x', 'A', 2, w=0)
    V('MUL', 12, LI, s=1, w=4, m=QS)                    # 2a
    V('ADD', 12, 12, s=1, m=QS)
    V('DIV', 12, 12, s='x', w=15, m=QS)
    V('MUL', PHI, 12, s='crank', w=5, m=QS | QH)
    a.label('rs2')
    S('ADD', 'fmo', 'fm', s=0, m=QS)
    S('ADD', 'So', 'S', s=0, m=QS)
    C('JMP', 'frs')

    # ---------------------------------------------------------------- li: LI = k + a (32 - S) = 32 a + s
    a.label('li')
    V('IDX', 12)
    V('DIV', 13, 12, s='S', m=QS)
    S('ADD', 'x', 32, s='S', m=QS | NQ)
    V('MUL', 13, 13, s='x', m=QS)
    V('ADD', LI, 12, 13)
    C('RET')

    # ---------------------------------------------------------------- rodw: the rods' and beads' films
    a.label('rodw')
    V('TAB', 6, RI, s=PALB, w=15, m=SEL | PAL)
    V('TAB', 7, RI, s=PALB + PALC, w=15, m=SEL | PAL)
    V('TAB', 12, RI, s=PALB + 2 * PALC, w=15, m=SEL | PAL)
    _weight(a, (6, 7, 12), 'd010', 13, 14)
    V('CSG', 13, 13, RI, m=CB | ZR)
    V('ADD', 14, 13, 13)                                # x 2
    V('ADD', 15, 14, 14)                                # x 4
    V('ADD', 6, 15, 13)                                 # x 5: the rod (0.5)
    V('OUTS', 0, 6, 6, w=6, m=FMT)
    _lane_s(a, 7)
    V('ADD', 7, 7, s='Sm1', m=QS | NQ)                  # s - (S - 1): 0 at the tip, < 0 inside
    V('CSG', 12, 13, 7, m=CB | ZR)
    V('ADD', 6, 6, 12)                                  # the tip's bead 0.6, a joint's 0.5
    V('OUTS', 0, 6, 7, w=7, m=FMT)                      # the word's bit 31: a joint's (small) bead
    C('RET')

    # ---------------------------------------------------------------- expo: ev = 512 x 2^(6 ex / 32768)
    a.label('expo')
    S('TAB', 'ev', 'ex', s=UT['EXPT'], w=11)
    SI('u', 'ex', 2048)
    S('TAB', 'u', 'u', s=UT['EXPT'], w=11)
    S('ADD', 'u', 'u', s='ev', m=QS | NQ)
    S('DIV', 'v', 'ex', s=2048, m=QS)
    S('MUL', 'v', 'v', s=2048, m=QS)
    S('ADD', 'v', 'ex', s='v', m=QS | NQ)               # the fraction (Q11)
    S('MUL', 'u', 'u', s='v', w=11, m=QS)
    S('ADD', 'ev', 'ev', s='u', m=QS)
    C('RET')

    # ---------------------------------------------------------------- boot
    a.label('boot')
    SI('x', 'zero', 31)
    S('OUT', 'x', 'x', w=Q_N)
    C('CALL', 'li')
    C('JMP', 'field')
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
        if rf_init is None:
            rf_init = RF_INIT
        for r in range(len(rf_init)):
            self.rf[r] = vsx(rf_init[r])
        self.sc = [sx(v) for v in self.asm.sinit]
        self.st = [0] * 512
        self.inp = [0] * 32
        self.out = [0] * 8
        self.stl = 0                                   # the stride latch (OUT port 3)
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
        name = self.asm.alias.get(name, name)
        return self.sc[self.asm.sc[name]]

    def setS(self, name, v):
        name = self.asm.alias.get(name, name)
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
                self.out[w & 3] = A
                if (w & 3) == Q_ST:
                    self.stl = A & 31
            elif op == 7:
                idx = (A >> w) & 127
                word = self.umem(TBASE + ((sidx + (idx >> 1)) & (TWIN - 1)))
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
            st = self.stl
            oa = (0, 1, -1, st)[w & 3]
            ob = (0, 1, -1, -st)[(w >> 2) & 3]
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


# --------------------------------------------------------------------------------------------------------------
# power-up state: the integer model's state at the hero (imodel.py hero: Fan at the defaults, 1.5 s after a reset)
# --------------------------------------------------------------------------------------------------------------
# @@HERO@@
HERO = dict(gk1=32768, gpp=29440, crank=2355200, wph=1733368, cph=0)
RF_INIT = [
    [51505, 16225806, 16766156, 16124305, 16700703, 16025315, 16637003, 15931362, 16572421, 15842570, 16509878, 15760716, 16447877, 15686327, 16389227, 15621400, 16334120, 15565837, 16282803, 15520662, 16234561, 15487903, 16190894, 15466835, 16152293, 15457805, 16118012, 15462387, 16090792, 15479211, 801024, 801024],
    [16715672, 16686790, 16698631, 16691892, 16682108, 16698165, 16667856, 16704902, 16654381, 16712912, 16642903, 16722361, 16632810, 16733593, 16624583, 16746632, 16618750, 16761037, 16614726, 276, 16613188, 18707, 16614218, 38410, 16618076, 59474, 16625216, 81650, 16635183, 103702, 0, 0]]
# @@END@@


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
    rom = code + [0] * (NCODE - len(code))
    data = UTAB + [0] * (SBASE - TBASE - len(UTAB)) + a.sinit
    assert len(rom) == NCODE and len(data) == UMEM_N - TBASE
    rf = [0] * 512
    for r in range(len(RF_INIT)):
        for e in range(32):
            rf[r * 32 + e] = RF_INIT[r][e] & M24
    cc = [class_consts(c) for c in range(7)]
    keys = ['PY4', 'FRX', 'FRY', 'FBX', 'FBY', 'ABD', 'FJX', 'FJY', 'AJD', 'K16', 'SPX', 'SPY', 'VXQ', 'VYQ']
    parts = ["-- Generated by armature.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package armature_pkg is",
             vhd_table("C_AR_CODE", NCODE, 32, rom), vhd_table("C_AR_DATA", UMEM_N - TBASE, 32, data),
             vhd_table("C_AR_CRAM", 512, 16, CRAM), vhd_table("C_AR_RFI", 512, 24, rf),
             int_table("C_AR_TF", TF_US, 0, 65535), int_table("C_AR_NSUB", NSUB, 0, 255),
             int_table("C_AR_TCLASS", TCLASS, 0, 7)]
    for k in keys:
        parts.append(int_table("C_AR_" + k, [cc[c][k] for c in range(7)] + [0], 0, (1 << 23) - 1))
    parts.append("    constant C_AR_WSP_GEL : integer := %d;\n    constant C_AR_WSP_LIGHT : integer := %d;" % tuple(WSPINE))
    parts += [exp_table(), "end package armature_pkg;", ""]
    with open(os.path.join(HERE, "armature_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


def exp_table():
    """Transmittance 1023 x 10^(-2 i / 128) for density 2 i units (256 entries x 10 bits)."""
    vals = [int(round(1023 * 10 ** (-2.0 * i / DU))) for i in range(256)]
    return vhd_table("C_AR_EXP", 256, 10, vals)


if __name__ == "__main__":
    main()
