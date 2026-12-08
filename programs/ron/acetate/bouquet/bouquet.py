#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
BOUQUET v0.1.0 (Acetate) - build hook.  Writes bouquet_pkg.vhd next to this file (pure python, run by the builder
with the system python3).  The integer model (.acetate_work/rb_bouquet/imodel.py) imports this file: VE below is the
bit-exact emulator of the per-field vector engine, so the model and the RTL run one microprogram.

VECTOR ENGINE.  Every vector instruction runs over all 32 pendulums (elements), two clocks an element (one register
file read port: A then B), so the multiplier's pipeline is hidden and there are no hazards.
  RF    512 x 24  16 vector registers x 32 elements.  R0..R3 = the state: T1, T2 (turns Q0.24, natural wrap),
                  V1 = l1 w1, V2 = l2 w2 (m/s Q5.18)
  UMEM  512 x 32  microcode 0..399, tables 400..447 (16-bit entries, two a word), 64 scalars 448..511 (24-bit)
  CRAM  512 x 16  quarter sine 0..255 (Q15, mid-cell), 32767 / (1 + q) 256..319, films 320..511 (channel c,
                  palette p, position i at 320 + 64 c + 16 p + i: Light byte 15:8, Gel byte 7:0)
Instruction word: [31] scalar, [30:27] op;
  vector  [26:23] d, [22:19] a, [18:15] b, [14:9] s, [8:4] w, [3:0] m
  scalar  [26:21] d, [20:15] a, [14:9] s, [8:4] w, [3:0] m   (A = S[a], B = S[d], Sv = S[s])
  control op 15: [26:24] sub (0 JMP, 1 CALL, 2 RET, 3 BR, 4 WAIT, 5 GEND), [23:15] target, [14:9] s, [3:0] m
  scalar op 8 = ADDI: A +- ({s, w} << (m2 ? 5 : 0));  scalar op 14 = MULI: rnd(lo(A) x signed {s, m}, w)
24-bit two's complement, wrapping.  hi(x) = (x >> 6) | (x[5:0] != 0) (jammed top 18 bits), lo(x) = x[17:0].
"""
import math
import os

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


# --------------------------------------------------------------------------------------------------------------
# tables
# --------------------------------------------------------------------------------------------------------------
PALS = [   # the concept's palettes: Dusk, Garden, Ember, Ice
    [(0.0, (1.00, 0.84, 0.30)), (0.25, (0.99, 0.58, 0.34)), (0.5, (0.95, 0.40, 0.58)),
     (0.75, (0.64, 0.46, 0.92)), (1.0, (0.36, 0.62, 0.98))],
    [(0.0, (0.95, 0.40, 0.56)), (0.25, (0.99, 0.58, 0.32)), (0.5, (0.99, 0.86, 0.30)),
     (0.75, (0.48, 0.80, 0.42)), (1.0, (0.26, 0.68, 0.82))],
    [(0.0, (1.00, 0.90, 0.40)), (0.35, (0.99, 0.60, 0.22)), (0.7, (0.90, 0.26, 0.26)), (1.0, (0.58, 0.18, 0.46))],
    [(0.0, (0.55, 0.95, 0.92)), (0.4, (0.40, 0.70, 0.98)), (0.75, (0.52, 0.46, 0.95)), (1.0, (0.85, 0.50, 0.92))],
]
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


def cram():
    t = [int(round(32767 * math.sin(math.pi / 2 * (i + 0.5) / 256))) for i in range(256)]
    t += [int(round(32767 / (1 + (i + 0.5) / 64))) for i in range(64)]
    for c in range(3):
        for p in range(4):
            for i in range(16):
                v = pal_rgb(p, i / 15.0)[c]
                g = int(round(-math.log10(min(max(v, 0.03), 1.0)) * GEL_B))
                lt = int(round(v * LIGHT_B))
                assert 0 <= g < 256 and 0 <= lt < 256, (c, p, i, g, lt)
                t.append(g | (lt << 8))
    assert len(t) == 512
    return t


CRAM = cram()
RCPB = 256 // 8
PALB = 320 // 8                 # + 8 per channel; the palette (x 16) is added by TAB's PAL mode

# per timing ID: field period (us), RK4 step cap, class (for the virtual -> real scales)
FIELD_HZ = [59.94, 50.0, 59.94, 24.0, 59.94, 50.0, 59.94, 30.0, 50.0, 23.976, 60.0, 25.0, 50.0, 29.97, 60.0, 60.0]
TF_US = [int(round(1e6 / f)) for f in FIELD_HZ]
NMAX = [8 if i == 0 else 10 if i == 8 else 20 if i in (4, 12) else 60 for i in range(16)]
TCLASS = [3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0]
VXS = [1.0, 1.0, 2 / 3, 0.5, 0.5, 0.5, 0.5]                      # real px per virtual px
VYS = [1.0, 0.5, 2 / 3, 256 / 1138, 256 / 960, 256 / 576, 256 / 480]   # real lines per virtual line
SC = 280.0                      # virtual px per metre (reach 560 px for 2 m)
PIV_Y = 500.0                   # the pivot's virtual y
# film densities (Q8) and nibs (virtual px): Fan rods 1.4, bob 7; Trails rods 2.6, bob 9, ribbon 7
D_FROD, D_FBOB = 77, 102        # 0.30, 0.40
D_TROD, D_TBOB, D_TRAIL = 54, 102, 77    # 0.21, 0.40, 0.30
R_FROD, R_TROD, R_SEG = 1.4, 2.6, 7.0
R_FBOB, R_TBOB = 7.0, 9.0


def class_consts(c):
    """The line engine's per-class constants (the RTL's package): the pivot, nibs and bead discs, real px / lines
    Q2.  The pivot and the rods' and ribbon's nibs are what the engine's SM gives from VX / VY (they must agree)."""
    vx, vy = VXS[c], VYS[c]
    qx, qy = vq(c)
    q2 = lambda v: int(round(4 * v))
    return dict(PY4=sm_val(qy, PIV_Y * 4 / 1024.0),
                FRX=sm_val(qx, R_FROD * 4 / 1024.0), FRY=sm_val(qy, R_FROD * 4 / 1024.0),
                TRX=sm_val(qx, R_TROD * 4 / 1024.0), TRY=sm_val(qy, R_TROD * 4 / 1024.0),
                SRX=sm_val(qx, R_SEG * 4 / 1024.0), SRY=sm_val(qy, R_SEG * 4 / 1024.0),
                FBX=q2(R_FBOB * vx), FBY=q2(R_FBOB * vy), TBX=q2(R_TBOB * vx), TBY=q2(R_TBOB * vy),
                A7=q2(R_FBOB * math.sqrt(2) * vx), A9=q2(R_TBOB * math.sqrt(2) * vx), K16=int(round(16 * vx / vy)),
                VXQ=qx, VYQ=qy)


UT = {}


def _wpin():
    """The pivot pin's packed film weight (gold, density 0.45), Gel and Light."""
    out = []
    for light in (0, 1):
        ws = []
        for v in (0.98, 0.80, 0.36):
            byte = int(round(v * LIGHT_B)) if light else int(round(-math.log10(v) * GEL_B))
            ws.append(rnd(byte * 115, 9))
        out.append(ws[0] + 256 * ws[1] + 65536 * ws[2])
    return out


WPIN = _wpin()


def utables():
    ent = []

    def add(name, vals):
        UT[name] = len(ent) // 2
        assert len(ent) % 2 == 0
        for v in vals:
            assert 0 <= v < 65536, (name, v)
            ent.append(v)
    # K3 count: 8 x 4^(K3 / 1023), 32 steps (the glided K3 in Q6 >> 11)
    add('COUNT', [int(round(8 * 4 ** (i / 31.0))) for i in range(32)])
    # K5 time: centre deadband (472..552) real speed, right 2^((K5 - 552) / 471) to 2x, left to 1/8 (Q12)
    sp = []
    for i in range(32):
        k = 32 * i + 16
        e = (k - 552) / 471.0 if k > 552 else (-3.0 * (472 - k) / 472.0 if k < 472 else 0.0)
        sp.append(int(round(4096 * 2 ** e)))
    add('SPEED', sp)
    # release fan step eps = 0.003 rad x 2^((u - 640) / 128), u = K1 + 0.589 max(0, 665 - P12), 48-count steps;
    # turns Q18 (<= 1/64 turn)
    eps = []
    for i in range(32):
        u = 48 * i + 24
        e = 0.003 * 2 ** ((u - 640) / 128.0) / (2 * math.pi) * 2 ** 18
        eps.append(min(4096, int(round(e))))
    add('EPS', eps)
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
SEL, PAL = 4, 8                         # TAB (vector): the Gel / Light byte by the latched Blend; + 16 x palette
FMT, NB, PLUS = 1, 2, 4                 # OUTS: {B[7:0], A[23:0]}; A and B from element e + 1; word + Sv
HIGH = 1                                # INR
LT, GE, EQ, NE = 0, 1, 2, 3             # BR
OFF = {0: 0, 1: 1, -1: 2}               # ADD element offsets (w field): A in w[1:0], B in w[3:2]
# IN ports: the raw knobs (the engine glides K2 / K3 / P12 and runs K1's gather itself), the glide factor (Q12:
# 4096 = none, S7 off; 256 = 1/16 a field; 512 = 1/8 at 24 - 30 fields a second), the lanes (24 at SD), the
# field-latched Look / Source, the field period (us), the step cap, the width, the class's virtual -> real scales
# (Q10) and the camera's two counts
P_K1, P_K2, P_K3, P_GF, P_K5, P_K6, P_P12, P_LANES = range(8)
P_S8, P_S11, P_TF, P_NMAX, P_W, P_VX, P_VY, P_CS0, P_CSO = 8, 9, 10, 11, 12, 13, 14, 15, 16
# OUT ports
Q_N, Q_HEAD = 0, 2


def vq(c):
    """The class's virtual -> real scales, Q10 (the VX / VY ports)."""
    return int(round(1024 * VXS[c])), int(round(1024 * VYS[c]))


def set_ports(ve, tid=14, look=0, s11=0, k1=640, k2=512, k3=1023, k5=512, k6=1023, p12=665, s7=1, cam=(0, 0),
              W=None, first=False):
    """The IN ports as the fabric presents them (bouquet.vhd p_vctl)."""
    c = TCLASS[tid]
    if W is None:
        W = {0: 1920, 1: 1920, 2: 1280}.get(c, 720)
    slow = tid in (3, 7, 9, 11, 13)
    P = ve.inp
    P[P_K1], P[P_K2], P[P_K3], P[P_K5], P[P_K6], P[P_P12] = k1, k2, k3, k5, k6, p12
    P[P_GF] = 4096 if not s7 else (512 if slow else 256)
    P[P_LANES] = 24 if c >= 3 else 32
    P[P_S8], P[P_S11] = look, s11
    P[P_TF], P[P_NMAX], P[P_W] = TF_US[tid], NMAX[tid], W
    P[P_VX], P[P_VY] = vq(c)
    P[P_CS0], P[P_CSO] = cam
    ve.lanes = P[P_LANES]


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
        if op == 'ADD':
            w |= OFF[oa] | (OFF[ob] << 2)
        sv = s if op == 'TAB' else self.s(s)
        self.code.append((OPS.index(op) << 27) | (d << 23) | (a << 19) | (b << 15) | (sv << 9) | (w << 4) | m)

    def S(self, op, d, a=0, s=0, w=0, m=0):
        assert op != 'MUL' or w <= 15, w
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
G = 9.81
TURN = 1 << 24
C_CYF = int(round(22.0e6 / 64))         # cycle in 64-us units: 22 s free, 2 s gather, release at 24 s
C_CYE = int(round(24.0e6 / 64))
C_SAMP = int(round(0.6e6 / 7 / 64))     # Trails: a ribbon sample every 0.6 / 7 s (7 segments = 0.6 s)
HERO_T = 234520                         # power-up: 15 s after a release (the concept's default frame;
                                        # the cycle clock the hero state was taken at, .acetate_work hero.py)
DEFAULTS = dict(k1=640, k2=512, k3=1023, k4=0, k5=512, k6=1023, p12=665)


def PROGRAM():
    a = Asm()
    V, S, C, SI, SM = a.V, a.S, a.C, a.SI, a.SM
    T1, T2, V1, V2 = 0, 1, 2, 3
    C0 = 4
    U0, U1, U2, U3 = 8, 9, 10, 11
    X, Z, K0, K1 = 12, 13, 14, 15
    a.scal('zero', 0)
    a.scal('G3', round(3 * G * 512))
    a.scal('G1', round(G * 512))
    a.scal('tcy', HERO_T)
    a.scal('first', 1)
    a.scal('k1r', DEFAULTS['k1'])
    a.scal('gk2', DEFAULTS['k2'] * 64)
    a.scal('gk3', DEFAULTS['k3'] * 64)
    a.scal('gpp', DEFAULTS['p12'] * 64)

    C('JMP', 'main')

    # ---- f: the derivative.  In U0..U3 = T1, T2, V1, V2 (consumed).  Out K0 = dT1, K1 = dT2, U0 = dV1, Z = dV2
    a.label('f')
    V('MUL', K0, U2, s='iL1', w=8, m=QS | AH)          # W1 = rnd(hi(V1) iL1, 8)
    V('MUL', K1, U3, s='iL2', w=8, m=QS | AH)          # W2
    V('MUL', U2, U2, K0, w=11, m=AH | QH)              # u1 = rnd(hi(V1) hi(W1), 11)
    V('MUL', U3, U3, K1, w=11, m=AH | QH)              # u2
    V('ADD', X, U0, U1, m=NQ)                          # D = T1 - T2
    V('ADD', U1, X, U1, m=NQ)                          # T1 - 2 T2
    V('ADD', U1, U1, s='AL', m=QS)                     # B = T1 - 2 T2 + AL
    V('ADD', U0, U0, s='AL', m=QS | NQ)                # A = T1 - AL
    V('SIN', Z, U0, m=COS)
    V('MUL', Z, Z, s='G1', w=11, m=QS)                 # g2 = rnd(2 G1 cos A, 12)
    V('SIN', U0, U0)
    V('MUL', U0, U0, s='G3', w=12, m=QS)               # rnd(G3 sin A, 12)
    V('SIN', U1, U1)
    V('MUL', U0, U1, U0, s='G1', w=12, m=QS | ACC)     # g1 = rnd(G1 sin B, 12) + that
    V('SIN', U1, X, m=COS)                             # cos D
    V('SIN', X, X)                                     # sin D
    V('ADD', Z, Z, U2, m=DQ)                           # g2 + 2 u1
    V('MUL', U2, U2, U1, w=9, m=AH)                    # rnd(hi(u1) cos D, 9)
    V('ADD', U2, U2, U3)                               # S1 = u2 + that
    V('MUL', U3, U3, U1, w=9, m=AH)                    # rnd(hi(u2) cos D, 9)
    V('ADD', Z, Z, U3)                                 # S2 = g2 + 2 u1 + that
    V('MUL', U2, U2, X, w=9, m=AH)                     # m1 = rnd(hi(S1) sin D, 9)
    V('MUL', Z, Z, X, w=9, m=AH)                       # m2
    V('ADD', U0, U0, U2, m=NA | NQ | DQ)               # n1 = -g1 - 2 m1
    V('MUL', X, X, X, w=10, m=AH | QH)                 # q = rnd(hi(sin D)^2, 10) (Q8)
    V('MNX', X, X, s=255, m=QS)
    V('TAB', X, X, s=RCPB, w=2)                        # R = 32767 / (1 + q)
    V('MUL', U0, U0, X, w=10, m=AH)                    # A1 = rnd(hi(n1) R, 10)
    V('MUL', Z, Z, X, w=9, m=AH)                       # A2 = rnd(hi(m2) R, 9)
    C('RET')

    # ---- SL: slope of the edge (dx, dy) in (U0, U1) Q2 -> U1 = the float slope, U0 = hw = rx + ry |s| (Q2)
    a.label('SL')
    V('DIV', U0, U0, U1, w=12)                         # s = dx 2^12 / dy (Q12.12, saturating)
    V('FLT', U1, U0)
    V('CSG', U0, U0)
    V('MUL', U0, U0, s='ry', w=12, m=QS)
    V('ADD', U0, U0, s='rx', m=QS)
    V('MNX', U0, U0, s=65535, m=QS)
    C('RET')
    # ---- SLE: the slope alone (film edges)
    a.label('SLE')
    V('DIV', U0, U0, U1, w=12)
    V('FLT', U1, U0)
    C('RET')

    # ---- per field ----------------------------------------------------------------------------------------
    a.label('main')
    C('WAIT')
    S('IN', 'tf', w=P_TF)
    # the glides of K2, K3 and P12 (Q6): S7 eases 1/16 of the gap a field (1/8 at 24 - 30 fields a second); the
    # first field takes the knobs as they are
    S('IN', 'gf', w=P_GF)
    C('BR', 'gl', s='first', m=EQ)
    SI('gf', 'zero', 4096)
    a.label('gl')
    for port, g in ((P_K2, 'gk2'), (P_K3, 'gk3'), (P_P12, 'gpp')):
        S('IN', 'x', w=port)
        SM('x', 'x', 64, w=0)
        S('ADD', 'x', 'x', s=g, m=QS | NQ)
        S('MUL', g, 'x', s='gf', w=12, m=QS | ACC)
    # count n (at most the lanes: 24 a side at SD), the films' step 15 / (n - 1) (Q15)
    S('TAB', 'y', 'gk3', s=UT['COUNT'], w=11)
    S('IN', 'x', w=P_LANES)
    S('MNX', 'y', 'y', s='x', m=QS)
    S('OUT', 'x', 'y', w=Q_N)
    SI('nm1', 'y', -1)
    SI('nm2', 'y', -2)
    SI('x', 'zero', 15)
    S('DIV', 'nst', 'x', s='nm1', w=15, m=QS)
    # arms: l1 = 0.5 + K2 / 1023 (Q14: short upper arms and long whips on the left), l2 = 2 - l1; iL = 2^13 / l;
    # the arms in real px (Q2) per unit sine (the class's scales VX, VY, Q10); the pump's constants
    SM('y', 'gk2', 0.25, w=2)
    SI('x', 'zero', 8192)
    S('ADD', 'l1', 'x', s='y', m=QS)
    SI('x', 'zero', 32768)
    S('ADD', 'l2', 'x', s='l1', m=QS | NQ)
    SI('x', 'zero', 8192)
    S('DIV', 'iL1', 'x', s='l1', w=14, m=QS)
    S('DIV', 'iL2', 'x', s='l2', w=14, m=QS)
    S('IN', 'vx', w=P_VX)
    S('IN', 'vy', w=P_VY)
    S('MUL', 'vxy', 'vx', s='vy', w=10, m=QS)
    SM('x', 'vx', SC * 4 / 1024.0)                     # AX: real px (Q2) a metre
    S('MUL', 'L1X', 'l1', s='x', w=14, m=QS)
    S('MUL', 'L2X', 'l2', s='x', w=14, m=QS)
    SM('x', 'vy', SC * 4 / 1024.0)                     # AY
    S('MUL', 'L1Y', 'l1', s='x', w=14, m=QS)
    S('MUL', 'L2Y', 'l2', s='x', w=14, m=QS)
    SM('g1', 'l1', -2 * G * 1024 / 16384.0)            # -2 g l1 (Q10)
    SM('g2', 'l2', -G * 1024 / 16384.0)                # -g l2 (Q10)
    SI('Es', 'l1', 32768)                              # 2 l1 + l2 = l1 + 2 (Q14) ...
    SM('Es', 'Es', G * 1024 / 16384.0)                 # x g (Q10), x cos(th0 - AL) later
    SM('PY4', 'vy', PIV_Y * 4 / 1024.0)

    # ---- geometry (the vblank holds only what moves; the films follow the GEND): the rods' nibs (real px Q2)
    S('IN', 'lk', w=P_S8)
    C('BR', 'rtr', s='lk', m=NE)
    SM('rx', 'vx', R_FROD * 4 / 1024.0)
    SM('ry', 'vy', R_FROD * 4 / 1024.0)
    C('JMP', 'rdn')
    a.label('rtr')
    SM('rx', 'vx', R_TROD * 4 / 1024.0)
    SM('ry', 'vy', R_TROD * 4 / 1024.0)
    a.label('rdn')
    # positions (real px Q2, x from the centre): E = P + (L1X sin T1, L1Y cos T1), B = E + (L2X sin T2, L2Y cos T2)
    V('SIN', 4, T1)
    V('MUL', 4, 4, s='L1X', w=15, m=QS)
    V('SIN', 5, T1, m=COS)
    V('MUL', 5, 5, s='L1Y', w=15, m=QS)
    V('ADD', 5, 5, s='PY4', m=QS)
    V('SIN', 6, T2)
    V('MUL', 6, 6, 4, s='L2X', w=15, m=QS | ACC)
    V('SIN', 7, T2, m=COS)
    V('MUL', 7, 7, 5, s='L2Y', w=15, m=QS | ACC)
    V('OUTS', 0, 5, 4, w=0)
    V('OUTS', 0, 7, 6, w=1)
    # rods: P -> E (word 4) and E -> B (word 5): {slope, half-width}
    V('ADD', U0, 4, s='zero', m=QS)
    V('ADD', U1, 5, s='PY4', m=QS | NQ)
    V('ADD', 12, U0, s='zero', m=QS)                   # dx1, dy1 kept for the web areas
    V('ADD', 13, U1, s='zero', m=QS)
    C('CALL', 'SL')
    V('OUTS', 0, U1, U0, w=4)
    V('ADD', U0, 6, 4, m=NQ)
    V('ADD', U1, 7, 5, m=NQ)
    V('ADD', 14, U0, s='zero', m=QS)                   # dx3, dy3 kept for tri1
    V('ADD', 15, U1, s='zero', m=QS)
    C('CALL', 'SL')
    V('OUTS', 0, U1, U0, w=5)
    C('BR', 'trails', s='lk', m=NE)

    # ---- Fan: neighbours, the web (P, E, E') and the quad (E, B, B', E') as two triangles ---------------------
    S('ADD', 'tvalid', 'zero', s='zero', m=QS)
    V('OUTS', 0, 5, 4, w=2, m=NB)                      # E'
    V('OUTS', 0, 7, 6, w=3, m=NB)                      # B'
    # web area AW = dx1 dy1' - dy1 dx1' (px^2): R12 = dx1, R13 = dy1
    V('ADD', U0, 13, s='zero', m=QS, oa=1)
    V('MUL', U0, 12, U0, w=4)
    V('ADD', U1, 12, s='zero', m=QS, oa=1)
    V('MUL', U1, 13, U1, w=4)
    V('ADD', 12, U0, U1, m=NQ)                         # AW (R12)
    # e5: E -> B' (dx5, dy5 in U2, U3); tri1 = dx3 dy5 - dy3 dx5 (R14 = dx3, R15 = dy3)
    V('ADD', U2, 6, 4, m=NQ, oa=1)
    V('ADD', U3, 7, 5, m=NQ, oa=1)
    V('MUL', U0, 14, U3, w=4)
    V('MUL', U1, 15, U2, w=4)
    V('ADD', 14, U0, U1, m=NQ)                         # T1 area (R14)
    # e2: E -> E' (dx2, dy2 in U0, U1); tri2 = dx5 dy2 - dy5 dx2
    V('ADD', U0, 4, 4, m=NQ, oa=1)
    V('ADD', U1, 5, 5, m=NQ, oa=1)
    V('MUL', 13, U2, U1, w=4)
    V('MUL', 15, U3, U0, w=4)
    V('ADD', 13, 13, 15, m=NQ)                         # T2 area (R13)
    C('CALL', 'SLE')                                   # slope e2 (film edges: no half-width)
    V('ADD', 15, U1, s='zero', m=QS)
    V('ADD', U0, U2, s='zero', m=QS)
    V('ADD', U1, U3, s='zero', m=QS)
    C('CALL', 'SLE')                                   # slope e5
    V('OUTS', 0, U1, U1, w=14)                         # {f5, -}
    V('ADD', U0, 6, 6, m=NQ, oa=1)
    V('ADD', U1, 7, 7, m=NQ, oa=1)
    C('CALL', 'SLE')                                   # slope e4
    V('OUTS', 0, 15, U1, w=13)                         # {f2, f4}
    # densities: web min(0.55, CW / |AW|), quad min(0.55, CQ / |T1 + T2|), signed by the triangles' sides,
    # zero for k >= n - 1
    SM('x', 'vxy', 580 * 256 / 1024.0)                # CW
    V('CSG', 4, 12)
    V('DIV', 4, 0, 4, s='x', w=9, m=NS)
    V('MNX', 4, 4, s=141, m=QS)
    V('CSG', 4, 4, 12, m=CB)                           # dw (R4)
    SM('x', 'vxy', 1050 * 256 / 1024.0)               # CQ
    V('ADD', 5, 14, 13)
    V('CSG', 5, 5)
    V('DIV', 5, 0, 5, s='x', w=9, m=NS)
    V('MNX', 5, 5, s=141, m=QS)                        # dq (R5)
    V('IDX', 6)
    V('ADD', 6, 6, s='nm2', m=QS | NA)                 # (n - 2) - k
    for r in (4, 5):
        V('CSG', r, r, 6, m=CB | ZR)
    # the films at (k + 1/2) / (n - 1)
    V('IDX', 6)
    V('MUL', 6, 6, s='nst', m=QS)
    SM('x', 'nst', 0.5, w=1)
    SI('x', 'x', 16384)
    V('ADD', 6, 6, s='x', m=QS)
    V('TAB', 8, 6, s=PALB, w=15, m=SEL | PAL)
    V('TAB', 9, 6, s=PALB + 8, w=15, m=SEL | PAL)
    V('TAB', 10, 6, s=PALB + 16, w=15, m=SEL | PAL)
    _weight(a, (8, 9, 10), 4, 11, 6)                   # Pw (R11)
    _weight(a, (8, 9, 10), 5, 15, 6)                   # Pq (R15)
    V('CSG', 12, 15, 14, m=CB)                         # Pq1 (R12), by tri1's side
    V('CSG', 13, 15, 13, m=CB)                         # Pq2 (R13), by tri2's side
    V('ADD', 5, 11, 11, m=NQ, ob=-1)                   # e1 = Pw - Pw[k-1]
    V('OUTS', 0, 5, 5, w=8, m=FMT)
    V('ADD', 5, 11, 13, m=NQ)                          # e2 = Pw - Pq2
    V('OUTS', 0, 5, 5, w=9, m=FMT)
    V('ADD', 5, 12, 13, m=NQ, ob=-1)                   # e3 = Pq1 - Pq2[k-1]
    V('OUTS', 0, 5, 5, w=10, m=FMT)
    V('OUTS', 0, 12, 12, w=11, m=FMT)                  # e4 = Pq1
    V('ADD', 5, 13, 12, m=NQ)                          # e5 = Pq2 - Pq1
    V('OUTS', 0, 5, 5, w=12, m=FMT)
    C('JMP', 'gend')

    # ---- Trails: the head segment (bob -> the newest sample), sampling, a fresh ribbon on entry --------------
    a.label('trails')
    C('BR', 'tr_ok', s='tvalid', m=NE)
    SI('tvalid', 'zero', 1)
    S('ADD', 'head', 'zero', s='zero', m=QS)
    SI('cnt', 'zero', 8)
    V('ADD', 12, 12, 12, m=NQ)                         # zeros
    a.label('tr_in')
    SI('cnt', 'cnt', -1)
    V('OUTR', 0, 7, 6, s='cnt')
    V('OUTS', 0, 12, 12, s='cnt', w=8, m=PLUS)
    C('BR', 'tr_in', s='cnt', m=NE)
    a.label('tr_ok')
    SM('rx', 'vx', R_SEG * 4 / 1024.0)
    SM('ry', 'vy', R_SEG * 4 / 1024.0)
    V('INR', U0, s='head')
    V('INR', U1, s='head', m=HIGH)
    V('ADD', U0, U0, 6, m=NQ)
    V('ADD', U1, U1, 7, m=NQ)
    C('CALL', 'SL')
    V('OUTS', 0, U1, U0, w=2)
    SI('y', 'tsm', -C_SAMP)
    C('BR', 'gend', s='y', m=LT)
    S('ADD', 'tsm', 'y', s='zero', m=QS)
    SI('head', 'head', 1)
    SI('y', 'head', -8)
    C('BR', 'tr_h', s='y', m=LT)
    S('ADD', 'head', 'zero', s='zero', m=QS)
    a.label('tr_h')
    V('OUTR', 0, 7, 6, s='head')
    V('OUTS', 0, U1, U0, s='head', w=8, m=PLUS)

    a.label('gend')
    S('OUT', 'x', 'head', w=Q_HEAD)
    C('GEND')

    # ---- the rods', bob's and ribbon's films (at k / (n - 1)), written a field late (they change only with K3,
    # K4, S8 and S9): the base weight (density 0.10), then x 2 / 3 / 4 by full-width adds of the packed weight
    V('IDX', 4)
    V('MUL', 4, 4, s='nst', m=QS)
    V('ADD', 4, 4, s=16384, m=QS)
    V('TAB', 5, 4, s=PALB, w=15, m=SEL | PAL)
    V('TAB', 6, 4, s=PALB + 8, w=15, m=SEL | PAL)
    V('TAB', 7, 4, s=PALB + 16, w=15, m=SEL | PAL)
    V('IDX', 4)
    V('ADD', 4, 4, s='nm1', m=QS | NA)                 # (n - 1) - k: < 0 = not drawn
    a.scal('d010', 26)
    _weight(a, (5, 6, 7), 'd010', 8, 9)
    V('CSG', 8, 8, 4, m=CB | ZR)
    V('ADD', 9, 8, 8)                                  # x 2
    V('ADD', 4, 9, 9)                                  # x 4: the bob (0.40)
    V('OUTS', 0, 4, 4, w=7, m=FMT)
    V('ADD', 4, 9, 8)                                  # x 3
    C('BR', 'ftr', s='lk', m=NE)
    V('OUTS', 0, 4, 4, w=6, m=FMT)                     # Fan: rods 0.30 (word 3 is B')
    C('JMP', 'fdn')
    a.label('ftr')
    V('OUTS', 0, 9, 9, w=6, m=FMT)                     # Trails: rods 0.20, the ribbon 0.30
    V('OUTS', 0, 4, 4, w=3, m=FMT)
    a.label('fdn')

    # ---- motion: speed, steps, h ------------------------------------------------------------------------------
    S('IN', 'x', w=P_K5)
    S('TAB', 'x', 'x', s=UT['SPEED'], w=5)
    S('MUL', 'x', 'x', s='tf', w=12, m=QS)             # simulated us this field
    SI('y', 'x', 1666)
    SI('z', 'zero', 1667)
    S('DIV', 'cnt', 'y', s='z', m=QS)                  # N = ceil(x / 1666.7), at most NMAX
    S('IN', 'z', w=P_NMAX)
    S('MNX', 'cnt', 'cnt', s='z', m=QS)
    SM('y', 'x', 16.777216)                            # us -> Q24 s
    S('DIV', 'HV1', 'y', s='cnt', m=QS)
    SM('HV3', 'HV1', 1 / 3.0)
    SM('HT1', 'HV1', 4 / (2 * math.pi))
    SM('HT3', 'HV3', 4 / (2 * math.pi))
    # the cycle and the ribbon's sample clock (64-us units of simulated time)
    SM('y', 'x', 1 / 64.0, w=6)
    S('ADD', 'tcy', 'tcy', s='y', m=QS)
    S('ADD', 'tsm', 'tsm', s='y', m=QS)
    # K1: a turn of more than 12 counts gathers (held 0.5 s of real time past the last move), the release takes
    # the value it settles at; the first field takes the knob as it is
    S('IN', 'x', w=P_K1)
    S('ADD', 'y', 'x', s='k1r', m=QS | NQ)
    S('CSG', 'y', 'y')
    SI('y', 'y', -13)
    C('BR', 'k1s', s='y', m=LT)
    S('ADD', 'k1r', 'x', s='zero', m=QS)
    SI('k1h', 'zero', 7808)                            # 0.5 s in 64-us units
    a.label('k1s')
    SM('y', 'tf', 1 / 64.0, w=6)
    S('ADD', 'k1h', 'k1h', s='y', m=QS | NQ)
    S('MNX', 'k1h', 'k1h', s='zero', m=QS | MAX)
    C('BR', 'k1n', s='first', m=EQ)
    S('ADD', 'k1h', 'zero', s='zero', m=QS)
    S('ADD', 'first', 'zero', s='zero', m=QS)
    a.label('k1n')
    C('BR', 'k1d', s='k1h', m=EQ)
    S('MNX', 'tcy', 'tcy', s=C_CYF, m=QS | MAX)
    a.label('k1d')
    # the release: th0 = 25 + 153 P deg (turns Q24); eps from u = K1 + 0.589 max(0, 665 - P) (turns Q18)
    SM('th0', 'gpp', 27880 / 256.0)
    S('ADD', 'th0', 'th0', s=int(round(25 / 360 * TURN)), m=QS)
    SI('y', 'zero', 42560)
    S('ADD', 'y', 'y', s='gpp', m=QS | NQ)
    S('MNX', 'y', 'y', s='zero', m=QS | MAX)
    SM('y', 'y', 0.589 / 64)
    S('ADD', 'y', 'y', s='k1r', m=QS)
    SM('y', 'y', 1 / 48.0, w=14)
    S('TAB', 'eps', 'y', s=UT['EPS'])
    # gravity tilt AL (turns Q24): the camera's light spread (Video) or a 20-s wave of +-0.4 rad (Osc), eased
    S('IN', 'x', w=P_S11)
    C('BR', 'osc', s='x', m=NE)
    S('IN', 'x', w=P_CS0)
    SI('y', 'x', -16)
    S('ADD', 'z', 'zero', s='zero', m=QS)
    C('BR', 'alc', s='y', m=LT)
    S('IN', 'y', w=P_CSO)
    S('DIV', 'y', 'y', s='x', w=12, m=QS)              # the outer fraction of the light (Q12)
    SI('y', 'y', -2048)
    S('IN', 'x', w=P_K6)
    S('MUL', 'y', 'y', s='x', w=10, m=QS)              # (off - 1/2) K6 (Q12)
    S('CSG', 'z', 'y')
    SI('z', 'z', -1638)                                # |.| <= 0.6 rad / 1.5 rad
    S('MNX', 'z', 'z', s='zero', m=QS)
    SI('z', 'z', 1638)
    S('CSG', 'y', 'z', m=CB)                           # y = sign(y) min(|y|, 1638)
    # x 1.5 rad (turns Q24 per Q12): the fraction of the light in the outer half answers about twice as steeply
    # as the concept's light-weighted mean distance, so half the concept's gain gives its tilt (bear 100 %: ~17 deg)
    S('MUL', 'z', 'y', s=978, m=QS)
    C('JMP', 'alc')
    a.label('osc')
    SM('y', 'tf', TURN / 20e6)                         # 1 turn in 20 s
    S('ADD', 'tosc', 'tosc', s='y', m=QS)
    S('SIN', 'z', 'tosc')
    SM('z', 'z', 0.4 / (2 * math.pi) * TURN / 32767)   # x 0.4 rad
    a.label('alc')
    S('ADD', 'z', 'z', s='AL', m=QS | NQ)
    SM('y', 'tf', 0.125 * 60 / 1e6 * 65536)            # 1/8 a field at 60 Hz (Q16)
    S('MUL', 'z', 'z', s='y', w=10, m=QS | AH)
    S('ADD', 'AL', 'AL', s='z', m=QS)
    # the release pose per pendulum (U2): th0 + k eps
    V('IDX', U2)
    V('MUL', U2, U2, s=64, m=QS)
    V('MUL', U2, U2, s='eps', m=QS)
    V('ADD', U2, U2, s='th0', m=QS)
    S('ADD', 'y', 'tcy', s=C_CYE, m=QS | NQ)
    C('BR', 'gath', s='y', m=LT)
    S('ADD', 'tcy', 'zero', s='zero', m=QS)            # release
    V('ADD', T1, U2, s='zero', m=QS)
    V('ADD', T2, U2, s='zero', m=QS)
    V('ADD', V1, V1, V1, m=NQ)
    V('ADD', V2, V2, V2, m=NQ)
    C('JMP', 'main')
    a.label('gath')
    S('ADD', 'y', 'tcy', s=C_CYF, m=QS | NQ)
    C('BR', 'pump', s='y', m=LT)
    SM('z', 'tf', 65536 / 0.4e6)                       # ease 1 / 0.4 s (Q16)
    S('ADD', 'y', 'zero', s='z', m=QS | NQ)
    for r in (T1, T2):
        V('ADD', U3, U2, r, m=NQ)                      # pose - angle (wraps: the short way)
        V('MUL', r, U3, r, s='z', w=10, m=QS | AH | ACC)
    for r in (V1, V2):
        V('MUL', r, r, r, s='y', w=10, m=QS | AH | ACC)
    C('JMP', 'main')

    # ---- free swing: pump toward E* = -g (2 l1 + l2) cos(pose - AL), at most 1/32 of the speed a field
    a.label('pump')
    V('ADD', 7, U2, s='AL', m=QS | NQ)                 # each pendulum's own release energy E*
    V('SIN', 7, 7, m=COS)
    V('MUL', 7, 7, s='Es', w=15, m=QS)                 # -E* (Q10)
    V('MUL', 4, V1, V1, w=14, m=AH | QH)               # V1^2 (Q10)
    V('MUL', 5, V2, V2, w=15, m=AH | QH)               # V2^2 / 2
    V('ADD', 4, 4, 5)
    V('ADD', 6, T1, T2, m=NQ)
    V('SIN', 6, 6, m=COS)
    V('MUL', 5, V1, V2, w=14, m=AH | QH)
    V('MUL', 5, 5, 6, w=9, m=AH)                       # V1 V2 cos D
    V('ADD', 4, 4, 5)
    V('ADD', 6, T1, s='AL', m=QS | NQ)
    V('SIN', 6, 6, m=COS)
    V('MUL', 4, 6, 4, s='g1', w=15, m=QS | ACC)
    V('ADD', 6, T2, s='AL', m=QS | NQ)
    V('SIN', 6, 6, m=COS)
    V('MUL', 4, 6, 4, s='g2', w=15, m=QS | ACC)        # E (Q10)
    V('ADD', 4, 4, 7, m=NA | NQ)                       # -E - (-E*) = E* - E  (Q10 = f - 1 in Q17 after /128)
    V('MNX', 4, 4, s=4096, m=QS)
    V('MNX', 4, 4, s=-4096, m=QS | MAX)
    V('MUL', V1, V1, 4, w=11, m=AH | ACC)              # V += rnd(hi(V) (f - 1), 11)
    V('MUL', V2, V2, 4, w=11, m=AH | ACC)

    # ---- the RK4 steps ----------------------------------------------------------------------------------------
    C('BR', 'main', s='cnt', m=EQ)
    a.label('step')
    for i in range(4):
        V('ADD', U0 + i, i, s='zero', m=QS)
    for st, (fa, fb) in enumerate(((6, 2), (3, 2), (3, 1), (6, None))):
        C('CALL', 'f')
        for kreg, yi in ((U0, 2), (Z, 3), (K0, 0), (K1, 1)):
            hh, w_ = ('HV', 12) if yi >= 2 else ('HT', 13)
            acc = yi if st == 0 else C0 + yi
            dst = C0 + yi if st < 3 else yi
            V('MUL', dst, kreg, acc, s=hh + ('3' if fa in (3, 6) else '1'), w=w_ + (1 if fa == 6 else 0),
              m=QS | AH | ACC)
            if fb is not None:
                V('MUL', U0 + yi, kreg, yi, s=hh + '1', w=w_ + (1 if fb == 2 else 0), m=QS | AH | ACC)
    SI('cnt', 'cnt', -1)
    C('BR', 'step', s='cnt', m=NE)
    C('JMP', 'main')
    return a


def _weight(a, films, dens, dst, tmp):
    """dst = the packed signed film weight w_r + 256 w_g + 65536 w_b, w_c = rnd(film_c x density, 9) (128 units a
    decade).  dens: a register, or a scalar name (str)."""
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


# --------------------------------------------------------------------------------------------------------------
# emulator (bit-exact to the RTL's instruction semantics; counts the RTL's clocks approximately)
# --------------------------------------------------------------------------------------------------------------
class VE:
    CLK_S, CLK_C = 14, 4

    def __init__(self, asm=None, rf_init=None):
        self.asm = asm or PROGRAM()
        self.code = self.asm.finish()
        self.rf = [[0] * 32 for _ in range(16)]
        if rf_init is not None:
            for r in range(4):
                self.rf[r] = [sx(v) for v in rf_init[r]]
        self.sc = [sx(v) for v in self.asm.sinit]
        self.st = [0] * 512
        self.ring = [0] * 256
        self.inp = [0] * 32
        self.out = [0] * 8
        self.pc = 0
        self.lr = 0
        self.light = 0
        self.pal = 0
        self.clk = 0
        self.gend_clk = 0
        self.lanes = 32

    def vclk(self, op, m):
        """The RTL's clocks for a vector instruction (approximate: issue + the drain)."""
        n = self.lanes
        if op == 1:
            return 6 * n + 16                          # MUL: the serial multiplier, 6 clocks an element
        if op == 4:                                    # DIV: one divider, 26 (w = 9: 11) clocks an element
            return (11 if (self._w == 9) else 26) * n + 12
        fast = (op in (0, 2) and m & 1) or (op == 3 and not m & 1) or op in (5, 6, 7, 8, 11)
        return (n if fast else 2 * n) + 14

    def S(self, name):
        return self.sc[self.asm.sc[name]]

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
                self.sc[d] = self.alu(op, [A], [B], sv, w, m, sidx, [0], True)[0]
            return False
        d = (iw >> 23) & 15
        ai = (iw >> 19) & 15
        bi = (iw >> 15) & 15
        rf = self.rf
        n = self.lanes
        self._w = w
        self.clk += self.vclk(op, m)
        if op == 9:                                    # OUTS
            nb = 1 if m & NB else 0
            wd = (w + (sv if m & PLUS else 0)) & 15
            for e in range(n):
                ea = (e + nb) & 31
                A, B = rf[ai][ea], rf[bi][ea]
                if m & FMT:
                    v = ((B & 0xFF) << 24) | (A & 0xFFFFFF)
                else:
                    v = ((A & 0xFFFF) << 16) | (B & 0xFFFF)
                self.st[e * 16 + wd] = v
            return False
        if op == 10:                                   # OUTR
            for e in range(n):
                self.ring[e * 8 + ((w + sv) & 7)] = ((rf[ai][e] & 0xFFFF) << 16) | (rf[bi][e] & 0xFFFF)
            return False
        if op == 11:                                   # INR
            out = []
            for e in range(n):
                v = self.ring[e * 8 + ((w + sv) & 7)]
                out.append(sx(v >> 16 if m & HIGH else v, 16))
            rf[d][:n] = out
            return False
        if op == 0:
            oa = (0, 1, -1, 0)[w & 3]
            ob = (0, 1, -1, 0)[(w >> 2) & 3]
            A = [rf[ai][(e + oa) & 31] for e in range(n)]
            B = [rf[bi][(e + ob) & 31] for e in range(n)]
        else:
            A = rf[ai][:n]
            B = rf[bi][:n]
        rf[d][:n] = self.alu(op, A, B, sv, w, m, sidx, range(n), False)
        return False

    def alu(self, op, A, B, sv, w, m, sidx, E, scalar):
        n = len(A)
        if op == 0:                                    # ADD
            out = []
            for i in range(n):
                q = sv if m & QS else B[i]
                if m & DQ:
                    q = 2 * q
                out.append(sx((-A[i] if m & NA else A[i]) + (-q if m & NQ else q)))
            return out
        if op == 1:                                    # MUL
            out = []
            for i in range(n):
                q = sv if m & QS else B[i]
                fa = hi18(A[i]) if m & AH else lo18(A[i])
                fb = hi18(q) if m & QH else lo18(q)
                acc = (B[i] if m & QS else A[i]) if m & ACC else 0
                out.append(sx(rnd(fa * fb, w) + acc))
            return out
        if op == 2:                                    # MNX
            return [max(A[i], sv if m & QS else B[i]) if m & MAX else min(A[i], sv if m & QS else B[i])
                    for i in range(n)]
        if op == 3:                                    # CSG
            out = []
            for i in range(n):
                c = B[i] if m & CB else A[i]
                out.append((0 if m & ZR else sx(-A[i])) if c < 0 else A[i])
            return out
        if op == 4:                                    # DIV (w = 9: a 9-bit quotient, saturating past it)
            out = []
            for i in range(n):
                nn = sv if m & NS else A[i]
                q = sv if m & QS else B[i]
                an, aq = abs(nn), abs(q)
                ww = 0 if w == 9 else w
                if w == 9:
                    sat = aq == 0 or (an >> 9) >= aq
                else:
                    sat = aq == 0 or ((an << w) >> 24) >= aq
                if sat:
                    v = (1 << 23) - 1
                else:
                    v = min((an << ww) // aq, (1 << 23) - 1)
                out.append(-v if (nn < 0) != (q < 0) else v)
            return out
        if op == 5:                                    # FLT
            out = []
            for i in range(n):
                x = A[i]
                p = (x if x >= 0 else ~x).bit_length()       # one's complement: no negator (same value)
                e = min(max(p - 9, 0), 14)
                mm = x << (2 - e) if e < 2 else x >> (e - 2)
                out.append((e << 12) | (mm & 0xFFF))
            return out
        if op == 6:                                    # SIN
            out = []
            for i in range(n):
                x = (A[i] + (1 << 22)) & M24 if m & COS else A[i] & M24
                q = x >> 22
                j = (x >> 14) & 255
                v = CRAM[255 - j if q & 1 else j]
                out.append(-v if q & 2 else v)
            return out
        if op == 7:                                    # TAB (vector)
            out = []
            for i in range(n):
                ad = (sidx * 8 + (A[i] >> w) + (16 * (self.pal & 3) if m & PAL else 0)) & 511
                v = CRAM[ad]
                if m & SEL:
                    v = v >> 8 if self.light else v & 255
                out.append(v)
            return out
        if op == 8:                                    # IDX
            return list(E)
        raise ValueError('op %d' % op)


# --------------------------------------------------------------------------------------------------------------
# power-up state (T1, T2, V1, V2 x 32): the model's state 15 s after a release at the defaults (imodel.py --hero)
# --------------------------------------------------------------------------------------------------------------
RF_INIT = [
    [
     0x0CB42E, 0x3C1CB8, 0xDA6FB9, 0x392263, 0xDA2E53, 0xC45CB9, 0x5F94EA, 0xFAB037,
     0x3CD2DF, 0xEFBB76, 0xD8DF9A, 0x9419B7, 0x87D91D, 0xDA10D2, 0xDB3602, 0xA2FD9D,
     0x453F0C, 0xF71934, 0x9B9716, 0xBD8011, 0x86B5CE, 0x106C8A, 0xF0823E, 0xC15542,
     0xF6275E, 0xA847DA, 0x413752, 0xDA0A64, 0x7325C6, 0xFA0EE9, 0x2E7B09, 0x605865],
    [
     0x67D43A, 0xDB5E62, 0x684EBC, 0x4F64F9, 0x71159A, 0x3FC16D, 0x4D2648, 0x864B8A,
     0x825CD2, 0xEDDAB5, 0x1691F1, 0x1084B7, 0xF13576, 0xE31179, 0x32DC48, 0x28D274,
     0x13E19F, 0x7B349B, 0x21ECD9, 0xA5E6DE, 0xFE8DA4, 0xD8D226, 0x2E68BB, 0xBABA54,
     0xFC8DA4, 0x2F80BA, 0x824323, 0x5CD465, 0xF86097, 0xAB3316, 0x76D7BD, 0xE318E3],
    [
     0xE9011B, 0x1051E3, 0x089E1B, 0x142A8C, 0x00675A, 0x0F6014, 0x02E269, 0x1A7EA8,
     0x04C31A, 0x200D87, 0xEE4BB8, 0x017F4A, 0x01512D, 0x1B9637, 0xE86EE0, 0x09E7ED,
     0xF43E00, 0x0AE503, 0xF496E6, 0x1051E1, 0x0D5797, 0x172F5A, 0x024F5A, 0xFFE1D3,
     0x224899, 0xF72E84, 0x01DC22, 0xE4575B, 0x103786, 0xEA19AE, 0xEFD2D4, 0xEC8A59],
    [
     0xEDAD8E, 0xF7D777, 0xF02214, 0xF267DD, 0xE745CE, 0x22A270, 0xFEB0EE, 0x0F36E1,
     0xF10187, 0xF3A17A, 0xE95010, 0xF06A3B, 0x109103, 0xF88CCF, 0xFDA9AE, 0xFABEA4,
     0xED8822, 0x264A51, 0xE7D6AD, 0xF44D3E, 0x169A62, 0xEA363A, 0x23CC8F, 0x17FDD8,
     0xEFB691, 0xE62C56, 0xF00A84, 0xE5EFDA, 0x095FE7, 0x0567CB, 0xF5D066, 0xE84702]]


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
    if RF_INIT is not None:
        for r in range(4):
            for e in range(32):
                rf[r * 32 + e] = RF_INIT[r][e] & M24
    cc = [class_consts(c) for c in range(7)]
    keys = ['PY4', 'FRX', 'FRY', 'TRX', 'TRY', 'SRX', 'SRY', 'FBX', 'FBY', 'TBX', 'TBY', 'A7', 'A9', 'K16', 'VXQ', 'VYQ']
    parts = ["-- Generated by bouquet.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package bouquet_pkg is",
             vhd_table("C_BQ_UMEM", 512, 32, umem), vhd_table("C_BQ_CRAM", 512, 16, CRAM),
             vhd_table("C_BQ_RFI", 512, 24, rf),
             int_table("C_BQ_TF", TF_US, 0, 65535), int_table("C_BQ_NMAX", NMAX, 0, 255),
             int_table("C_BQ_TCLASS", TCLASS, 0, 7)]
    for k in keys:
        parts.append(int_table("C_BQ_" + k, [cc[c][k] for c in range(7)] + [0], 0, (1 << 23) - 1))
    parts.append("    constant C_BQ_WPIN_GEL : integer := %d;\n    constant C_BQ_WPIN_LIGHT : integer := %d;" % tuple(WPIN))
    parts += [exp_table(), "end package bouquet_pkg;", ""]
    with open(os.path.join(HERE, "bouquet_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


def exp_table():
    """Transmittance 1023 x 10^(-2 i / 128) for density 2 i units (256 entries x 10 bits)."""
    vals = [int(round(1023 * 10 ** (-2.0 * i / DU))) for i in range(256)]
    return vhd_table("C_BQ_EXP", 256, 10, vals)


if __name__ == "__main__":
    main()
