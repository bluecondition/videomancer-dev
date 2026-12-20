#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
SOLITON v0.1.0 (Acetate) - build hook.  Writes soliton_pkg.vhd next to this file (pure python, run by the builder with
the system python3).  The integer model (.acetate_work/rb_soliton/imodel.py) imports this file: VE below is the
bit-exact emulator of the per-field vector engine (Bouquet's engine, soliton_ve.vhd), so the model and the RTL run one
microprogram.

THE MECHANISM.  A sine-Gordon chain: 32 rods a side on a torsion spine (lane k = rod k from the centre; lane 31 is the
crank).  Each rod: angle TH (turns Q0.24, natural wrap: every neighbour difference is far below half a turn, so the
spine's differences come out true), velocity OM (turns/s Q20).  Per substep (dt = 1/600 s, N a field by the field rate):
    OM += -0.35 OM dt + c (TH[k+1] - 2 TH[k] + TH[k-1]) dt - g/2pi sin(2 pi TH) dt + tide      (symplectic Euler)
    TH += OM dt
the centre's mirror is the odd image (TH[-1] = -TH[0]), the crank lane holds the crank (OM = 0).  Drawn rods (m = 8 ..
31 a side) sample the chain with interpolation (a gather by lane rotation); lane 31 of the drawn set is the mirror
image of rod 0, so its web is the centre web.

VECTOR ENGINE (as Bouquet's, the trail ring removed, six film sets).  Every vector instruction runs over 32 elements.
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

# per timing ID: field period (us), substeps a field (dt = 1/600 s), class (for the virtual -> real scales)
FIELD_HZ = [59.94, 50.0, 59.94, 24.0, 59.94, 50.0, 59.94, 30.0, 50.0, 23.976, 60.0, 25.0, 50.0, 29.97, 60.0, 60.0]
TF_US = [int(round(1e6 / f)) for f in FIELD_HZ]
NSUB = [int(round(600.0 / f)) for f in FIELD_HZ]
TCLASS = [3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0]
VXS = [1.0, 1.0, 2 / 3, 0.5, 0.5, 0.5, 0.5]                      # real px per virtual px
VYS = [1.0, 0.5, 2 / 3, 256 / 1138, 256 / 960, 256 / 576, 256 / 480]   # real lines per virtual line
# the geometry (virtual px): spine at CY, rod length L below the spine, tail T above it; rod / bead / spine
L_ROD, T_ROD, CY = 430.0, 129.0, 520.0
R_ROD, R_BEAD, R_SPINE = 1.4, 6.5, 1.6
SPINE_RGB, SPINE_D = (0.9, 0.9, 0.9), 77                          # density 0.30 (Q8)
# the physics (dt = 1/600 s): OM in turns/s Q20, TH in turns Q24
DT = 1.0 / 600
C_SPINE = 110.0
KC = int(round(C_SPINE * DT / 16 * 64 * 32768))                  # rnd(hi(lap) KC, 15)
KD = int(round(-0.35 * DT * 64 * 32768))                         # rnd(hi(OM) KD, 15)
KD_RELAX = int(round(-3.0 * DT * 64 * 32768))                    # the power-up relaxation's damping
KT = int(round(16 * DT * 64 * 32768))                            # TH += rnd(hi(OM) KT, 15)
KGC = 2 ** 35 / (2 * math.pi * 32767 * 600)                      # KG = g KGC: OM += rnd(sin KG, 15)
CRANK_K = 80                                                     # target = gpp x 80 (4.995 turns Q20 at 1023)


def class_consts(c):
    """The line engine's per-class constants (the RTL's package): real px / lines Q2.  The spine's y and the rods'
    nibs are what the engine's SM gives from VX / VY (they must agree)."""
    vx, vy = VXS[c], VYS[c]
    qx, qy = vq(c)
    q2 = lambda v: int(round(4 * v))
    return dict(PY4=sm_val(qy, CY * 4 / 1024.0),
                FRX=sm_val(qx, R_ROD * 4 / 1024.0), FRY=sm_val(qy, R_ROD * 4 / 1024.0),
                FBX=q2(R_BEAD * vx), FBY=q2(R_BEAD * vy), ABD=q2(R_BEAD * math.sqrt(2) * vx),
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
    # K2 grip: KG at K2 = 32 i (g = 0.15 x 200^(K2 / 1023)), 33 entries, interpolated (the glided K2 in Q6 >> 11)
    add('GRIP', [int(round(0.15 * 200 ** (32 * i / 1023.0) * KGC)) for i in range(33)])
    # K3 count: round(8 x 4^(K3 / 1023)) at the cell centres, at most 31 (lane 31 is the centre web)
    add('COUNT', [min(31, int(round(8 * 4 ** ((32 * i + 16) / 1023.0)))) for i in range(32)])
    # K5 tide: (1/40) x 16^(K5 / 1023) tides a second at K5 = 64 i, as the phase step per us (turns Q24, Q12)
    add('TIDE', [int(round(0.025 * 16 ** (64 * i / 1023.0) * 16.777216 * 4096)) for i in range(17)])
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
# second), the field-latched Colour-by / Source, the field period (us), the substeps a field, the class's
# virtual -> real scales (Q10) and the camera's two counts
P_K1, P_K2, P_K3, P_GF, P_K5, P_K6, P_P12 = range(7)
P_S8, P_S11, P_TF, P_NSUB, P_VX, P_VY, P_CS0, P_CSO = 8, 9, 10, 11, 13, 14, 15, 16
Q_N = 0                                 # OUT ports: the drawn rods a side


def vq(c):
    """The class's virtual -> real scales, Q10 (the VX / VY ports)."""
    return int(round(1024 * VXS[c])), int(round(1024 * VYS[c]))


DEFAULTS = dict(k1=512, k2=460, k3=1023, k4=3, k5=358, k6=1023, p12=409)


def set_ports(ve, tid=14, s8=0, s11=0, k1=512, k2=460, k3=1023, k5=358, k6=1023, p12=409, s7=1, cam=(0, 0)):
    """The IN ports as the fabric presents them (soliton.vhd p_vctl)."""
    c = TCLASS[tid]
    slow = tid in (3, 7, 9, 11, 13)
    P = ve.inp
    P[P_K1], P[P_K2], P[P_K3], P[P_K5], P[P_K6], P[P_P12] = k1, k2, k3, k5, k6, p12
    P[P_GF] = 4096 if not s7 else (512 if slow else 256)
    P[P_S8], P[P_S11] = s8, s11
    P[P_TF], P[P_NSUB] = TF_US[tid], NSUB[tid]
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
TURN = 1 << 24
TH, OM, TD, PX, IW, GV = 0, 1, 2, 3, 4, 5     # TD, PX, IW, GV: prepared for the next geometry pass
# power-up: the integer model's state at the hero (.acetate_work/rb_soliton/hero.py): crank (turns Q20), tide phase
HERO_CRANK = 2094080             # the default slider's target (409 x 64 x 80, Q20 turns)
HERO_TPH = 1684774


def _sl(a, dx, dy, hw=True):
    """The slope dx / dy (Q2) -> dy = the float slope; with hw, dx = rx + ry |s| (Q2)."""
    a.V('DIV', dx, dx, dy, w=12)                        # s = dx 2^12 / dy (Q12.12, saturating)
    a.V('FLT', dy, dx)
    if hw:
        a.V('CSG', dx, dx)
        a.V('MUL', dx, dx, s='ry', w=6, m=QS | AH)      # hi(|s|): a steep slope keeps its size
        a.V('ADD', dx, dx, s='rx', m=QS)
        a.V('MNX', dx, dx, s=65535, m=QS)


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


def physics_block(a, label):
    """The substeps: 'cnt' of them (>= 1).  Uses R6 .. R11."""
    V, SI, C = a.V, a.SI, a.C
    V('IDX', 9)
    V('ADD', 11, 9, s=30, m=QS | NA)                    # 30 - k: all but lane 31
    V('ADD', 10, 11, s=1, m=QS | NA | NQ)               # k - 31: lane 31 only
    V('ADD', 9, 9, s=0, m=QS | NA)                      # -k: lane 0 only
    V('ADD', 7, TH, s='c24', m=QS | NA)                 # the crank lane holds the crank
    V('CSG', 7, 7, 10, m=CB | ZR)
    V('ADD', TH, TH, 7)
    a.label(label)
    V('MUL', OM, OM, OM, s='nKD', w=15, m=QS | AH | ACC)    # damping (on the old velocity)
    V('ADD', 6, TH, TH, oa=1, ob=-1)                    # TH[k+1] + TH[k-1]
    V('ADD', 7, TH, TH, ob=-1, m=NA | NQ)               # -(TH[k] + TH[k-1]) ...
    V('CSG', 7, 7, 9, m=CB | ZR)                        # ... on lane 0: its left neighbour is -TH[0] (the mirror)
    V('ADD', 6, 6, 7)
    V('ADD', 6, 6, TH, m=NQ | DQ)                       # the spine's second difference
    V('MUL', OM, 6, OM, s='KC', w=15, m=QS | AH | ACC)
    V('SIN', 8, TH)
    V('MUL', OM, 8, OM, s='nKG', w=15, m=QS | ACC)      # gravity
    V('ADD', OM, OM, s='TINC', m=QS)                    # the tide and the camera's push
    V('CSG', OM, OM, 11, m=CB | ZR)                     # the crank does not move by itself
    V('MUL', TH, OM, TH, s='KT', w=15, m=QS | AH | ACC)
    SI('cnt', 'cnt', -1)
    C('BR', label, s='cnt', m=NE)


def PROGRAM(notide=False):
    """notide: a test build with no tide (the model's creep test only)."""
    a = Asm()
    V, S, C, SI, SM = a.V, a.S, a.C, a.SI, a.SM
    a.scal('zero', 0)
    a.scal('first', 1)
    a.scal('gk1', DEFAULTS['k1'] * 64)
    a.scal('gk2', DEFAULTS['k2'] * 64)
    a.scal('gpp', DEFAULTS['p12'] * 64)
    a.scal('KC', KC)
    a.scal('nKD', KD)
    a.scal('KT', KT)
    a.scal('crank', HERO_CRANK)
    a.scal('tph', HERO_TPH)
    a.scal('AL', 0)
    a.scal('tosc', 0)
    a.scal('d010', 26)                                  # the rods' and beads' base density 0.10 (Q8)

    C('JMP', 'boot')

    # ================================================================ per field: the geometry pass (the vblank)
    a.label('main')
    C('WAIT')
    S('OUT', 'x', 'mp', w=Q_N)
    # positions (real px Q2, x from the centre): tail E = (PX - aT sin, PY - T cos), tip B = (PX + aL sin, PY + L cos)
    V('SIN', 6, TD)
    V('SIN', 7, TD, m=COS)
    V('MUL', 8, 6, PX, s='ALX', w=15, m=QS | ACC)
    V('MUL', 9, 7, s='LY4', w=15, m=QS)
    V('ADD', 9, 9, s='PY4', m=QS)
    V('MUL', 10, 6, PX, s='nATX', w=15, m=QS | ACC)
    V('MUL', 11, 7, s='nTY4', w=15, m=QS)
    V('ADD', 11, 11, s='PY4', m=QS)
    V('OUTS', 0, 11, 10, w=0)                           # E (tail)
    V('OUTS', 0, 9, 8, w=1)                             # B (tip)
    V('OUTS', 0, 11, 10, w=2, m=NB)                     # E'
    V('OUTS', 0, 9, 8, w=3, m=NB)                       # B'
    # the edges: E -> B (the rod), E -> B' (the web's diagonal), B -> B', E -> E'
    V('ADD', 6, 8, 10, m=NQ)
    V('ADD', 7, 9, 11, m=NQ)
    V('ADD', 12, 8, 10, m=NQ, oa=1)
    V('ADD', 13, 9, 11, m=NQ, oa=1)
    V('ADD', 14, 8, 8, m=NQ, oa=1)
    V('ADD', 15, 9, 9, m=NQ, oa=1)
    V('ADD', 8, 10, 10, m=NQ, oa=1)
    V('ADD', 9, 11, 11, m=NQ, oa=1)
    _sl(a, 14, 15, hw=False)                            # f4 (R15)
    # the web's two triangles (E, B, B') and (E, B', E'), twice their areas in 4 px^2
    V('MUL', 10, 6, 13, w=6)
    V('MUL', 11, 7, 12, w=6)
    V('ADD', 10, 10, 11, m=NQ)                          # T1
    V('MUL', 11, 12, 9, w=6)
    V('MUL', 14, 13, 8, w=6)
    V('ADD', 11, 11, 14, m=NQ)                          # T2
    _sl(a, 6, 7)                                        # the rod: {slope, half-width}
    V('OUTS', 0, 7, 6, w=5)
    _sl(a, 8, 9, hw=False)                              # f2
    V('OUTS', 0, 9, 15, w=13)                           # {f2, f4}
    _sl(a, 12, 13, hw=False)                            # f5
    V('OUTS', 0, 13, 13, w=14)
    # the web's density clamp(M / area, 0.11, 0.55) x (1, the centre web 1/2, off 0)
    V('ADD', 6, 10, 11)
    V('CSG', 6, 6)
    V('DIV', 6, 0, 6, s='CQ', w=9, m=NS)
    V('MNX', 6, 6, s=141, m=QS)
    V('MNX', 6, 6, s=28, m=QS | MAX)
    V('MUL', 6, 6, GV, w=1)
    V('TAB', 7, IW, s=PALB, w=15, m=SEL | PAL)
    V('TAB', 8, IW, s=PALB + PALC, w=15, m=SEL | PAL)
    V('TAB', 9, IW, s=PALB + 2 * PALC, w=15, m=SEL | PAL)
    _weight(a, (7, 8, 9), 6, 12, 13)                    # Pq
    V('CSG', 13, 12, 10, m=CB)                          # Pq1, by T1's side
    V('CSG', 14, 12, 11, m=CB)                          # Pq2, by T2's side
    V('IDX', 15)
    V('ADD', 15, 15, s=30, m=QS | NA)                   # 30 - k: lane 31's level edges carry nothing
    V('ADD', 6, 14, s=0, m=QS | NA)                     # E -> E': -Pq2
    V('CSG', 6, 6, 15, m=CB | ZR)
    V('OUTS', 0, 6, 6, w=9, m=FMT)
    V('ADD', 6, 13, 14, m=NQ, ob=-1)                    # E -> B: Pq1 - Pq2[k-1]
    V('OUTS', 0, 6, 6, w=10, m=FMT)
    V('CSG', 6, 13, 15, m=CB | ZR)                      # B -> B': Pq1
    V('OUTS', 0, 6, 6, w=11, m=FMT)
    V('ADD', 6, 14, 13, m=NQ)                           # E -> B': Pq2 - Pq1
    V('OUTS', 0, 6, 6, w=12, m=FMT)
    C('GEND')

    # ================================================================ the picture: rods' films, scalars, physics, prep
    C('CALL', 'rodw')
    C('CALL', 'fs')
    S('IN', 'cnt', w=P_NSUB)
    C('BR', 'nophys', s='cnt', m=EQ)
    physics_block(a, 'step')
    a.label('nophys')
    C('CALL', 'prep')
    C('JMP', 'main')

    a.label('boot')
    C('CALL', 'fs')
    C('CALL', 'prep')
    C('CALL', 'rodw')
    S('ADD', 'first', 'zero', s='zero', m=QS)
    C('JMP', 'main')

    # ---------------------------------------------------------------- rodw: the rods' and beads' films
    a.label('rodw')
    V('IDX', 6)
    S('IN', 'x', w=P_S8)
    C('BR', 'irt', s='x', m=NE)
    V('MUL', 7, 6, s='nst', m=QS)                       # Place: k / (m - 1) x 11 + 1/2 (Q15)
    V('ADD', 7, 7, s=16384, m=QS)
    C('JMP', 'ird')
    a.label('irt')
    V('SIN', 7, TD, m=COS)                              # Twist: (1 - cos) / 2 x 11 + 1/2
    V('ADD', 7, 7, s=32767, m=QS | NA)
    V('MUL', 7, 7, s=11, w=1, m=QS)
    V('ADD', 7, 7, s=16384, m=QS)
    a.label('ird')
    V('TAB', 8, 7, s=PALB, w=15, m=SEL | PAL)
    V('TAB', 9, 7, s=PALB + PALC, w=15, m=SEL | PAL)
    V('TAB', 10, 7, s=PALB + 2 * PALC, w=15, m=SEL | PAL)
    _weight(a, (8, 9, 10), 'd010', 11, 12)
    V('ADD', 7, 6, s='nm1', m=QS | NA)                  # (m - 1) - k: < 0 = not drawn (lane 31 too)
    V('CSG', 11, 11, 7, m=CB | ZR)
    V('ADD', 12, 11, 11)                                # x 2
    V('ADD', 13, 12, 12)                                # x 4
    V('ADD', 14, 13, 11)                                # x 5: the rod (0.5)
    V('OUTS', 0, 14, 14, w=6, m=FMT)
    V('ADD', 14, 13, 12)                                # x 6: the bead (0.6)
    V('OUTS', 0, 14, 14, w=7, m=FMT)
    C('RET')

    # ---------------------------------------------------------------- fs: the field's scalars
    a.label('fs')
    S('IN', 'tf', w=P_TF)
    # the glides of K1, K2 and P12 (Q6): S7 eases 1/16 of the gap a field (1/8 at 24 - 30 fields a second); the
    # first field takes the knobs as they are
    S('IN', 'gf', w=P_GF)
    C('BR', 'gl', s='first', m=EQ)
    SI('gf', 'zero', 4096)
    a.label('gl')
    for port, g in ((P_K1, 'gk1'), (P_K2, 'gk2'), (P_P12, 'gpp')):
        S('IN', 'x', w=port)
        SM('x', 'x', 64, w=0)
        S('ADD', 'x', 'x', s=g, m=QS | NQ)
        S('MUL', g, 'x', s='gf', w=12, m=QS | ACC)
    # K1 View: a = 0.2 .. 0.9 (Q14); the reach a L, a T and L, T in real px Q2 per unit sine; the spine's y; nibs
    S('IN', 'vx', w=P_VX)
    S('IN', 'vy', w=P_VY)
    S('MUL', 'vxy', 'vx', s='vy', w=10, m=QS)
    SM('x', 'gk1', 0.7 * 16384 / 65472.0, w=11)
    SI('x', 'x', 2048)
    SI('x', 'x', 1229)                                  # + 0.2 (Q14)
    SM('y', 'vx', L_ROD * 4 / 1024.0)
    S('MUL', 'ALX', 'x', s='y', w=14, m=QS)
    SM('nATX', 'ALX', -T_ROD / L_ROD)
    SM('LY4', 'vy', L_ROD * 4 / 1024.0)
    SM('nTY4', 'LY4', -T_ROD / L_ROD)
    SM('PY4', 'vy', CY * 4 / 1024.0)
    SM('rx', 'vx', R_ROD * 4 / 1024.0)
    SM('ry', 'vy', R_ROD * 4 / 1024.0)
    # K2 Grip: KG from the table, interpolated (33 entries over the glided K2)
    S('DIV', 'y', 'gk2', s=2048, m=QS)
    S('MUL', 'z', 'y', s=2048, m=QS)
    S('ADD', 'z', 'gk2', s='z', m=QS | NQ)              # the fraction (Q11)
    S('TAB', 'x', 'gk2', s=UT['GRIP'], w=11)
    SI('y', 'gk2', 2048)
    S('TAB', 'y', 'y', s=UT['GRIP'], w=11)
    S('ADD', 'y', 'y', s='x', m=QS | NQ)
    S('MUL', 'y', 'y', s='z', w=11, m=QS)
    S('ADD', 'KG', 'x', s='y', m=QS)
    S('ADD', 'nKG', 'zero', s='KG', m=QS | NQ)
    # K5 Tide: the phase steps (1/40 .. 1/2.5 a second, 17 entries interpolated); sin
    S('IN', 'x', w=P_K5)
    SM('y', 'x', 32, w=0)
    S('DIV', 'z', 'x', s=64, m=QS)
    S('MUL', 'z', 'z', s=64, m=QS)
    S('ADD', 'ts', 'x', s='z', m=QS | NQ)               # the fraction (Q6)
    S('TAB', 'x', 'y', s=UT['TIDE'], w=11)
    SI('y', 'y', 2048)
    S('TAB', 'y', 'y', s=UT['TIDE'], w=11)
    S('ADD', 'y', 'y', s='x', m=QS | NQ)
    S('MUL', 'y', 'y', s='ts', w=6, m=QS)
    S('ADD', 'x', 'x', s='y', m=QS)
    S('MUL', 'x', 'x', s='tf', w=12, m=QS)
    S('ADD', 'tph', 'tph', s='x', m=QS)
    S('SIN', 'y', 'tph')
    SM('ts', 'y', 0.0 if notide else 0.55)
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
    # the push on every rod (Q15 of g): 0.55 sin(tide) - 0.35 sw, sw = AL / 0.4 rad (the minus: kinks go toward the
    # light); TINC = that x KG
    S('MUL', 'x', 'AL', s=65535, w=15, m=QS | AH)       # sw x 1.0186 (Q15)
    SM('x', 'x', -0.35 * 64340 / 65535.0)
    S('ADD', 'x', 'x', s='ts', m=QS)
    S('MUL', 'TINC', 'x', s='KG', w=15, m=QS)
    # P12 Wind: the crank's target 0 .. 5 turns (Q20), followed at 1.6 turns a second at most; on the lane in Q24
    SM('x', 'gpp', 80, w=0)
    S('ADD', 'x', 'x', s='crank', m=QS | NQ)
    SM('y', 'tf', 1.6 * 1.048576)
    S('MNX', 'x', 'x', s='y', m=QS)
    S('ADD', 'y', 'zero', s='y', m=QS | NQ)
    S('MNX', 'x', 'x', s='y', m=QS | MAX)
    S('ADD', 'crank', 'crank', s='x', m=QS)
    S('ADD', 'c24', 'zero', s='crank', m=QS | DQ)
    for _ in range(3):
        S('ADD', 'c24', 'zero', s='c24', m=QS | DQ)
    C('RET')

    # ---------------------------------------------------------------- prep: the drawn rods for the next pass
    a.label('prep')
    S('IN', 'x', w=P_K3)
    S('TAB', 'mp', 'x', s=UT['COUNT'], w=5)
    SI('nm1', 'mp', -1)
    SI('nm2', 'mp', -2)
    SI('x', 'zero', 11)
    S('DIV', 'nst', 'x', s='nm1', w=15, m=QS)           # 11 x 2^15 / (m - 1)
    SM('x', 'nst', 0.5, w=1)
    S('ADD', 'nsh', 'x', s=16384, m=QS)
    SM('x', 'vx', 480, w=0)
    S('DIV', 'hs', 'x', s='mp', m=QS)                   # half a rod's spacing, real px Q2 x 2^8
    SI('x', 'zero', 128)
    S('DIV', 'S16', 'x', s='mp', w=12, m=QS)            # 16 / m (Q15)
    SI('x', 'zero', 1225)
    S('DIV', 'x', 'x', s='mp', w=12, m=QS)              # the webs' film amount 9800 x 32 / m ...
    S('MUL', 'CQ', 'x', s='vxy', w=1, m=QS | AH)        # ... in 4 px^2 x Q8 / 2
    # drawn rod j samples the chain at x_j = (j + 1/2) 32 / m - 1/2: i = floor(x_j), fr; the gather's counter
    V('IDX', 6)
    V('ADD', 7, 6, 6)
    V('ADD', 7, 7, s=1, m=QS)
    V('MUL', 8, 7, s='S16', m=QS)
    V('ADD', 8, 8, s=16384, m=QS | NQ)                  # x_j (Q15)
    V('DIV', 9, 8, s=32768, m=QS)                       # i
    V('MUL', 10, 9, s=32768, m=QS)
    V('ADD', 10, 8, 10, m=NQ)                           # fr
    V('MUL', 11, 6, s=32768, m=QS)
    V('ADD', 11, 8, 11, m=NQ)                           # C = x_j - j
    # the gather: rotate the chain one lane at a time; lane j keeps R_s while s <= i - j (G0) / i + 1 - j (G1)
    V('ADD', 12, TH, s=0, m=QS)
    V('ADD', 7, TH, s=0, m=QS)
    SI('cnt', 'zero', 12)
    a.label('gth')
    for ra, rb in ((12, 6), (6, 12)):
        V('ADD', rb, ra, s=0, m=QS, oa=1)
        V('ADD', 14, rb, 13, m=NQ)
        V('CSG', 14, 14, 11, m=CB | ZR)
        V('ADD', 13, 13, 14)
        V('ADD', 11, 11, s=32768, m=QS | NQ)
        V('ADD', 14, rb, 7, m=NQ)
        V('CSG', 14, 14, 11, m=CB | ZR)
        V('ADD', 7, 7, 14)
    SI('cnt', 'cnt', -1)
    C('BR', 'gth', s='cnt', m=NE)
    V('ADD', 14, 13, 7, m=NQ)                           # G1 - G0
    V('MUL', 14, 14, 10, w=9, m=AH)                     # x fr
    V('ADD', TD, 7, 14)
    # lane 31 = the mirror image of rod 0 (angle -TD[0], at -PX[0]): its web is the centre web
    V('IDX', 6)
    V('ADD', 15, 6, s=30, m=QS | NA)                    # 30 - k
    V('ADD', 8, 15, s=1, m=QS | NA | NQ)                # k - 31
    V('ADD', 9, TD, TD, oa=1, m=NA | NQ)
    V('CSG', 9, 9, 8, m=CB | ZR)
    V('ADD', TD, TD, 9)
    V('ADD', 7, 6, 6)
    V('ADD', 7, 7, s=1, m=QS)
    V('ADD', 9, 6, 6, m=NQ)
    V('ADD', 9, 9, s=-64, m=QS)
    V('CSG', 9, 9, 8, m=CB | ZR)
    V('ADD', 7, 7, 9)                                   # 2 j + 1 (lane 31: -1)
    V('MUL', PX, 7, s='hs', w=8, m=QS)
    # the webs' gain: 2 for webs 0 .. m - 2, 1 for the centre web (lane 31), else 0
    V('ADD', 7, 6, s='nm2', m=QS | NA)
    V('ADD', GV, 6, 6, m=NQ)
    V('ADD', GV, GV, s=1, m=QS | DQ)
    V('CSG', GV, GV, 7, m=CB | ZR)
    V('ADD', 9, 6, 6, m=NQ)
    V('ADD', 9, 9, s=1, m=QS)
    V('CSG', 9, 9, 8, m=CB | ZR)
    V('ADD', GV, GV, 9)
    # the webs' film positions: Place (k + 1/2) / (m - 1), Twist the mean angle's (1 - cos) / 2; the centre web 0
    S('IN', 'x', w=P_S8)
    C('BR', 'iwt', s='x', m=NE)
    V('MUL', IW, 6, s='nst', m=QS)
    V('ADD', IW, IW, s='nsh', m=QS)
    C('JMP', 'iwd')
    a.label('iwt')
    V('ADD', 7, TD, TD, m=NQ, oa=1)
    V('MUL', 7, 7, s=256, w=3, m=QS | AH)
    V('ADD', 7, 7, TD)
    V('SIN', 7, 7, m=COS)
    V('ADD', 7, 7, s=32767, m=QS | NA)
    V('MUL', IW, 7, s=11, w=1, m=QS)
    V('ADD', IW, IW, s=16384, m=QS)
    a.label('iwd')
    V('CSG', IW, IW, 15, m=CB | ZR)
    C('RET')
    return a


def RELAX_PROGRAM():
    """The power-up relaxation (hero.py): the same substeps, at the start damping, no tide, looping 'cnt' substeps
    between WAITs."""
    a = Asm()
    a.scal('zero', 0)
    a.C('JMP', 'r')
    a.label('r')
    a.C('WAIT')
    a.S('IN', 'cnt', w=P_NSUB)
    physics_block(a, 'rs')
    a.C('JMP', 'r')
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


# --------------------------------------------------------------------------------------------------------------
# power-up state (TH, OM x 32): the model's state at the hero (hero.py: relaxed, then 1.5 s at the defaults)
# --------------------------------------------------------------------------------------------------------------
RF_INIT = [
    [
     0x08210A, 0x1851B6, 0x28ADE8, 0x396435, 0x4A91A7, 0x5C372E, 0x6E38DC, 0x80668E,
     0x927ED8, 0xA441B5, 0xB57C5B, 0xC612E4, 0xD60230, 0xE5600B, 0xF4557C, 0x031698,
     0x11DBCC, 0x20DC6B, 0x304565, 0x403437, 0x50B39D, 0x61B657, 0x7313F3, 0x8492CA,
     0x95EDF6, 0xA6E516, 0xB74577, 0xC6F07C, 0xD5E2A3, 0xE42995, 0xF1E664, 0xFF4000],
    [
     0x000FAE, 0x002E17, 0x004B0C, 0x006668, 0x008047, 0x0098CC, 0x00ADCF, 0x00BDE0,
     0x00C975, 0x00D09B, 0x00D3DA, 0x00D3DC, 0x00D338, 0x00D138, 0x00CFF2, 0x00CF40,
     0x00CFDA, 0x00D27F, 0x00D53B, 0x00D7AB, 0x00D7FC, 0x00D64F, 0x00CFE8, 0x00C4ED,
     0x00B594, 0x00A277, 0x008B73, 0x0071D8, 0x0057CB, 0x003BC9, 0x001E8A, 0x000000]]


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
        for r in range(len(RF_INIT)):
            for e in range(32):
                rf[r * 32 + e] = RF_INIT[r][e] & M24
    cc = [class_consts(c) for c in range(7)]
    keys = ['PY4', 'FRX', 'FRY', 'FBX', 'FBY', 'ABD', 'K16', 'SPX', 'SPY', 'VXQ', 'VYQ']
    parts = ["-- Generated by soliton.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package soliton_pkg is",
             vhd_table("C_SL_UMEM", 512, 32, umem), vhd_table("C_SL_CRAM", 512, 16, CRAM),
             vhd_table("C_SL_RFI", 512, 24, rf),
             int_table("C_SL_TF", TF_US, 0, 65535), int_table("C_SL_NSUB", NSUB, 0, 255),
             int_table("C_SL_TCLASS", TCLASS, 0, 7)]
    for k in keys:
        parts.append(int_table("C_SL_" + k, [cc[c][k] for c in range(7)] + [0], 0, (1 << 23) - 1))
    parts.append("    constant C_SL_WSP_GEL : integer := %d;\n    constant C_SL_WSP_LIGHT : integer := %d;" % tuple(WSPINE))
    parts += [exp_table(), "end package soliton_pkg;", ""]
    with open(os.path.join(HERE, "soliton_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


def exp_table():
    """Transmittance 1023 x 10^(-2 i / 128) for density 2 i units (256 entries x 10 bits)."""
    vals = [int(round(1023 * 10 ** (-2.0 * i / DU))) for i in range(256)]
    return vhd_table("C_SL_EXP", 256, 10, vals)


if __name__ == "__main__":
    main()
