#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CADENCE v0.1.0 (Acetate) - build hook.  Writes cadence_pkg.vhd next to this file (pure python, run by the builder
with the system python3).  The integer model (.acetate_work/rb_cadence/imodel.py) imports this file: VE below is the
bit-exact emulator of the per-field vector engine (Bouquet's engine, cadence_ve.vhd), so the model and the RTL run one
microprogram.

THE PENDULUM WAVE.  n pendulums a side hang from a rail above the picture, pendulum k at x = (k + 1/2) 960 / n x Rail
(virtual 1920 x 1080 px), length L = 1010 (51 / (51 + 31 u))^2 (u = k / (n - 1), or 1 - u for Arch).  Each follows
the true pendulum's swing from amplitude A (K2, 8 .. 172 deg) as a four-term Fourier series in its phase:
    theta = lean + C1 cos p - C3 cos 3p + C5 cos 5p - C7 cos 7p,   C_m = 8 Q^m / (m (1 + q^m)) (the nome q = Q^2)
(C1 = A + C3 - C5 + C7 so the turn-round sits at A; within 0.4 deg of the true swing), period 2.4 s x (1 + 2q + 2q^4)^2.
The phases: p_k = ph0 + (k + 1/2) step, step = Wave / 2 + psi (psi creeps with Drift).  Film webs between neighbours
(pivot k, bob k, bob k + 1, pivot k + 1) as two triangles at density clamp(M / net area, 0.11, 0.55), M = 9000 x 32 / n
virtual px^2; the centre web between pendulum 0 and its mirror image at half weight; rods 1.4 px at 0.5, beads 6.5 px
at 0.6.

VECTOR ENGINE (as Bouquet's).  Every vector instruction runs over all 32 pendulums (24 at SD).
  RF    512 x 24  16 vector registers x 32 elements.  R0..R3 = the next field's geometry: Ex, Bx, By (real px Q2, x from
                  the centre), EY (the rail); R4..R6 the webs' films
  UMEM  512 x 32  microcode 0..399, tables 400..447 (16-bit entries, two a word), 64 scalars 448..511 (24-bit)
  CRAM  512 x 16  quarter sine 0..255 (Q15, mid-cell), films 256..399 (channel c, palette p, position i at
                  256 + 48 c + 8 p + i: Light byte 15:8, Gel byte 7:0; eight positions a palette, interpolated)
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
PALS = [   # the concept's palettes: Dusk, Garden, Ember, Ice, Neon, Prism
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
NPAL = 6
NPOS = 8                        # film positions a palette (t = i / 7), linearly interpolated by the engine
DU = 128.0                      # density units: 128 a decade (cells: 10 bits a channel, mod 1024)
GEL_B = 2 * DU                  # film bytes: 256 a decade (Gel: -log10 c; Light: c x 1.6 / ln 10)
LIGHT_B = 1.6 / math.log(10) * 2 * DU


def pal_rgb(p, t):
    st = PALS[p]
    t = min(1.0, max(0.0, t))
    for (t0, c0), (t1, c1) in zip(st, st[1:]):
        if t <= t1 + 1e-9:
            f = (t - t0) / (t1 - t0)
            return tuple(a + (b - a) * f for a, b in zip(c0, c1))
    return st[-1][1]


def cram():
    t = [int(round(32767 * math.sin(math.pi / 2 * (i + 0.5) / 256))) for i in range(256)]
    for c in range(3):
        for p in range(NPAL):
            for i in range(NPOS):
                v = pal_rgb(p, i / float(NPOS - 1))[c]
                g = int(round(-math.log10(min(max(v, 0.03), 1.0)) * GEL_B))
                lt = int(round(v * LIGHT_B))
                assert 0 <= g < 256 and 0 <= lt < 256, (c, p, i, g, lt)
                t.append(g | (lt << 8))
    t += [0] * (512 - len(t))
    assert len(t) == 512
    return t


CRAM = cram()
PALB = 256 // 8                 # + 6 per channel; the palette (x 8) is added by TAB's PAL mode

# per timing ID: field period (us), class (for the virtual -> real scales)
FIELD_HZ = [59.94, 50.0, 59.94, 24.0, 59.94, 50.0, 59.94, 30.0, 50.0, 23.976, 60.0, 25.0, 50.0, 29.97, 60.0, 60.0]
TF_US = [int(round(1e6 / f)) for f in FIELD_HZ]
TCLASS = [3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0]
VXS = [1.0, 1.0, 2 / 3, 0.5, 0.5, 0.5, 0.5]                      # real px per virtual px
VYS = [1.0, 0.5, 2 / 3, 256 / 1138, 256 / 960, 256 / 576, 256 / 480]   # real lines per virtual line
PIV_Y = -48.0                   # the fabric's pivot (Bouquet's: rod 1 and the pin), above the picture: never drawn
RAIL_Y = -14.0                  # the rail's virtual y (above the picture)
R_ROD = 1.4                     # rod half-width (virtual px)
R_BEAD = 6.5                    # bead radius
R_PIN = 9.0                     # (Bouquet's pin: never drawn)
LEN0 = 1010.0                   # the longest pendulum (virtual px)


def class_consts(c):
    """The line engine's per-class constants (the RTL's package): the pivot, the rods' nib and the bead disc, real
    px / lines Q2.  The nib is what the engine's SM gives from VX / VY (they must agree)."""
    vx, vy = VXS[c], VYS[c]
    qx, qy = vq(c)
    q2 = lambda v: int(round(4 * v))
    return dict(PY4=sm_val(qy, PIV_Y * 4 / 1024.0),
                FRX=sm_val(qx, R_ROD * 4 / 1024.0), FRY=sm_val(qy, R_ROD * 4 / 1024.0),
                FBX=q2(R_BEAD * vx), FBY=q2(R_BEAD * vy), TBX=q2(R_PIN * vx), TBY=q2(R_PIN * vy),
                A7=q2(R_BEAD * math.sqrt(2) * vx), A9=q2(R_PIN * math.sqrt(2) * vx), K16=int(round(16 * vx / vy)),
                VXQ=qx, VYQ=qy)


UT = {}


def _wpin():
    """The pivot pin's packed film weight (Bouquet's gold; the pin sits above the picture here and never draws)."""
    out = []
    for light in (0, 1):
        ws = []
        for v in (0.98, 0.80, 0.36):
            byte = int(round(v * LIGHT_B)) if light else int(round(-math.log10(v) * GEL_B))
            ws.append(rnd(byte * 115, 9))
        out.append(ws[0] + 256 * ws[1] + 65536 * ws[2])
    return out


WPIN = _wpin()


def _agm(a, b):
    for _ in range(40):
        a, b = (a + b) / 2, math.sqrt(a * b)
    return a


def ellipk(m):
    return math.pi / (2 * _agm(1.0, math.sqrt(1.0 - m)))


def nome(A):
    """The nome q of the pendulum released at amplitude A (radians), and its period over the small-swing period."""
    k = math.sin(A / 2)
    K, Kp = ellipk(k * k), ellipk(1 - k * k)
    return math.exp(-math.pi * Kp / K), 2 / math.pi * K


def swing_deg(k2):
    return 8.0 + 164.0 * k2 / 1023.0


def drift_rate(k5):
    """The concept's Drift (turns of step a second) at the knob position k5 (0 .. 1023)."""
    d = 2.0 * k5 / 1023.0 - 1.0
    ad = abs(d)
    if ad < 0.06:
        return 0.0
    return math.copysign((1 / 400.0) * (400 / 12.0) ** ((ad - 0.06) / 0.94), d)


def utables():
    ent = []

    def add(name, vals):
        UT[name] = len(ent) // 2
        assert len(ent) % 2 == 0
        for v in vals:
            assert 0 <= v < 65536, (name, v)
            ent.append(v)
    # K2 swing: the nome's root Q = sqrt(q) (Q15) at x = K2 x 64 x 31 / 32 = 2048 i (interpolated by the engine)
    add('Q', [int(round(32768 * math.sqrt(nome(math.radians(swing_deg(1024.0 * i / 31)))[0]))) for i in range(32)])
    # K5 drift: half the step's creep a field per us of field period (Q15 of turns Q24), offset binary; the two
    # middle entries (480 .. 543) hold the pattern
    add('RATE', [32768 + int(round(drift_rate(32 * i + 15.5) / 2 * (1 << 24) * 1e-6 * 32768)) for i in range(32)])
    # K3 count: 8 x 4^(i / 31) (the knob >> 5)
    add('COUNT', [int(round(8 * 4 ** (i / 31.0))) for i in range(32)])
    words = [ent[2 * i] | (ent[2 * i + 1] << 16) for i in range(len(ent) // 2)]
    assert len(words) <= SBASE - TBASE, len(words)
    return words


UTAB = utables()

# --------------------------------------------------------------------------------------------------------------
# ISA
# --------------------------------------------------------------------------------------------------------------
OPS = ['ADD', 'MUL', 'MNX', 'CSG', 'DIV', 'FLT', 'SIN', 'TAB', 'IDX', 'OUTS', 'OUTR', 'INR', 'IN', 'OUT', 'MULI',
       'CTL']                                   # (OUTR / INR: Bouquet's trail ring, not built here)
CTLS = ['JMP', 'CALL', 'RET', 'BR', 'WAIT', 'GEND']
QS, NQ, DQ, NA = 1, 2, 4, 8             # ADD: Q = Sv, -Q, 2Q, -A
AH, QH, ACC = 2, 4, 8                   # MUL: hi(A), hi(Q), + B (+ A when Q = B)
MAX = 2                                 # MNX
CB, ZR = 1, 2                           # CSG: the condition from B; zero instead of negate
NS = 2                                  # DIV: the dividend from Sv
COS = 1                                 # SIN
SEL, PAL = 4, 8                         # TAB (vector): the Gel / Light byte by the latched Blend; + 8 x palette
FMT, NB, PLUS = 1, 2, 4                 # OUTS: {B[7:0], A[23:0]}; A and B from element e + 1; word + Sv
LT, GE, EQ, NE = 0, 1, 2, 3             # BR
OFF = {0: 0, 1: 1, -1: 2}               # ADD element offsets (w field): A in w[1:0], B in w[3:2]
# IN ports: the raw knobs (the engine glides K1 / K2 / P12 itself), the glide factor (Q12: 4096 = none, S7 off; 256 =
# 1/16 a field; 512 = 1/8 at 24 - 30 fields a second), the lanes (24 at SD), the field-latched Hang / Source, the field
# period (us), the class's virtual -> real scales (Q10) and the camera's two counts
P_K1, P_K2, P_K3, P_GF, P_K5, P_K6, P_P12, P_LANES = range(8)
P_S8, P_S11, P_TF, P_W, P_VX, P_VY, P_CS0, P_CSO = 8, 9, 10, 12, 13, 14, 15, 16
# OUT ports
Q_N = 0


def vq(c):
    """The class's virtual -> real scales, Q10 (the VX / VY ports)."""
    return int(round(1024 * VXS[c])), int(round(1024 * VYS[c]))


DEFAULTS = dict(k1=1023, k2=174, k3=1023, k4=0, k5=634, k6=1023, p12=143)


def set_ports(ve, tid=14, arch=0, s11=0, k1=1023, k2=174, k3=1023, k5=634, k6=1023, p12=143, s7=1, cam=(0, 0),
              W=None):
    """The IN ports as the fabric presents them (cadence.vhd p_vctl)."""
    c = TCLASS[tid]
    if W is None:
        W = {0: 1920, 1: 1920, 2: 1280}.get(c, 720)
    slow = tid in (3, 7, 9, 11, 13)
    P = ve.inp
    P[P_K1], P[P_K2], P[P_K3], P[P_K5], P[P_K6], P[P_P12] = k1, k2, k3, k5, k6, p12
    P[P_GF] = 4096 if not s7 else (512 if slow else 256)
    P[P_LANES] = 24 if c >= 3 else 32
    P[P_S8], P[P_S11] = arch, s11
    P[P_TF], P[P_W] = TF_US[tid], W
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
        assert op not in ('OUTR', 'INR'), op
        if op == 'ADD':
            w |= OFF[oa] | (OFF[ob] << 2)
        if op == 'TAB':
            assert w in (2, 15), w
        if op == 'DIV':
            assert w in (0, 9, 12, 14, 15), w
        sv = s if op == 'TAB' else self.s(s)
        self.code.append((OPS.index(op) << 27) | (d << 23) | (a << 19) | (b << 15) | (sv << 9) | (w << 4) | m)

    def S(self, op, d, a=0, s=0, w=0, m=0):
        assert op != 'MUL' or w <= 15, w
        if op == 'TAB':
            assert w in (0, 5, 11), w
        if op == 'DIV':
            assert w in (0, 9, 12, 14, 15), w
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
# the power-up state: the concept's opening frame (1.5 s from the start at the defaults, with its 20-s Osc sway at
# 0.075 turn); the reset pass advances one field (60 Hz) and eases AL once before the first frame shows
# --------------------------------------------------------------------------------------------------------------
TURN = 1 << 24
HERO_T = 1.5


def _hero():
    A = math.radians(swing_deg(DEFAULTS['k2']))
    per = nome(A)[1]
    ph0 = (HERO_T / (2.4 * per)) % 1.0
    tf = TF_US[14]
    dph0 = tf * 1e-6 / (2.4 * per)
    hpsi = HERO_T * drift_rate(0.62 * 1023) / 2
    i5 = DEFAULTS['k5'] >> 5
    rate_ent = UTAB[UT['RATE'] + i5 // 2] >> (16 if i5 & 1 else 0) & 0xFFFF
    dhpsi = rnd(tf * (rate_ent - 32768), 15)
    tosc = 0.075
    lean = 0.30 * math.sin(2 * math.pi * tosc)        # radians (the concept's sway at 1.5 s, K6 = 100 %)
    al = lean / 0.75                                  # lean = 0.75 AL
    ease = 0.125 * 60 / 1e6 * 65536                   # the AL ease (Q16 of the gap) at 60 Hz, as the engine
    ease = rnd(lo18(tf) * sm_kw(ease)[0], sm_kw(ease)[1]) / 1024.0 / 64.0
    al0 = al / (1.0 - ease)
    return dict(ph0=int(round((ph0 - dph0) * TURN)) & M24, hpsi=(int(round(hpsi * TURN)) - dhpsi) & M24,
                AL=int(round(al0 / (2 * math.pi) * TURN)), tosc=int(round(tosc * TURN)))


HERO = _hero()


# --------------------------------------------------------------------------------------------------------------
# the microprogram
# --------------------------------------------------------------------------------------------------------------
def PROGRAM():
    a = Asm()
    V, S, C, SI, SM = a.V, a.S, a.C, a.SI, a.SM
    EX, BX, BY, EYR = 0, 1, 2, 3
    FR, FG, FB = 4, 5, 6
    U0, U1 = 14, 15
    a.scal('zero', 0)
    a.scal('first', 1)
    a.scal('gk1', DEFAULTS['k1'] * 64)
    a.scal('gk2', DEFAULTS['k2'] * 64)
    a.scal('gpp', DEFAULTS['p12'] * 64)
    a.scal('ph0', HERO['ph0'])
    a.scal('hpsi', HERO['hpsi'])
    a.scal('AL', HERO['AL'])
    a.scal('tosc', HERO['tosc'])

    C('JMP', 'start')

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

    # ---- per field: the vblank pass writes the shape table from R0 .. R6 ------------------------------------
    a.label('main')
    C('WAIT')
    V('OUTS', 0, EYR, EX, w=0)                         # E: the pivot {y, x}
    V('OUTS', 0, BY, BX, w=1)                          # B: the bob
    V('OUTS', 0, BY, BX, w=3, m=NB)                    # B': the next pendulum's bob
    V('ADD', 7, BX, s='zero', m=QS | NA)               # -Bx
    V('OUTS', 0, BY, 7, w=15)                          # B_m: the bob's mirror image (the centre web)
    # the rod E -> B: {slope, half-width}; dx3, dy3 kept (R8, R9)
    V('ADD', 8, BX, EX, m=NQ)
    V('ADD', 9, BY, EYR, m=NQ)
    V('ADD', U0, 8, s='zero', m=QS)
    V('ADD', U1, 9, s='zero', m=QS)
    C('CALL', 'SL')
    V('OUTS', 0, U1, U0, w=5)
    # the centre web's diagonal E -> B_m (word 4: its slope)
    V('ADD', U0, 7, EX, m=NQ)
    V('ADD', U1, 9, s='zero', m=QS)
    C('CALL', 'SLE')
    V('OUTS', 0, U1, U1, w=4)
    # e5: E -> B' (dx5, dy5 in R10, R11); the quad's triangles (E, B, B') and (E, B', E'): T1 = dx3 dy5 - dy3 dx5
    # (R12), -T2 = dy5 dx2 (R13), twice their areas in 2 px^2 units
    V('ADD', 10, BX, EX, m=NQ, oa=1)
    V('ADD', 11, BY, EYR, m=NQ, oa=1)
    V('MUL', 12, 8, 11, w=6)
    V('MUL', U0, 9, 10, w=6)
    V('ADD', 12, 12, U0, m=NQ)                         # T1
    V('ADD', U0, EX, EX, m=NQ, oa=1)                   # dx2 (E -> E' is level: dy2 = 0)
    V('MUL', 13, 11, U0, w=6)                          # -T2
    V('ADD', U0, 10, s='zero', m=QS)
    V('ADD', U1, 11, s='zero', m=QS)
    C('CALL', 'SLE')
    V('OUTS', 0, U1, U1, w=14)                         # {f5, -}
    V('ADD', U0, BX, BX, m=NQ, oa=1)                   # e4: B -> B'
    V('ADD', U1, BY, BY, m=NQ, oa=1)
    C('CALL', 'SLE')
    V('OUTS', 0, U1, U1, w=13)                         # {-, f4}
    # the centre web (m0, mb, b0, p0) as (m0, mb, b0) and (m0, b0, p0): -T1c = Bx dy3, -T2c = Ex dy3 (the same units)
    V('MUL', 10, BX, 9, w=5)
    V('MUL', 11, EX, 9, w=5)
    # densities: the quad's clamp(CQ / |T1 + T2|, 0.11, 0.55), zero for k >= nd - 1 (no neighbour)
    V('ADD', U0, 12, 13, m=NQ)
    V('CSG', U0, U0)
    V('DIV', U0, 0, U0, s='CQ', w=9, m=NS)
    V('MNX', U0, U0, s=141, m=QS)
    V('MNX', U0, U0, s=28, m=QS | MAX)
    V('IDX', U1)
    V('ADD', U1, U1, s='nd2', m=QS | NA)               # (nd - 2) - k
    V('CSG', U0, U0, U1, m=CB | ZR)                    # dq (U0)
    # the centre web's: half (the fold draws its mirror image too), lane 0 only
    V('ADD', 8, 10, 11)
    V('CSG', 8, 8)
    V('DIV', 8, 0, 8, s='CQh', w=9, m=NS)
    V('MNX', 8, 8, s=70, m=QS)
    V('MNX', 8, 8, s=14, m=QS | MAX)
    V('IDX', U1)
    V('ADD', U1, U1, s='zero', m=QS | NA)              # -k
    V('CSG', 8, 8, U1, m=CB | ZR)                      # dqc (R8)
    # the quads' weight (films R4 .. R6), signed by each triangle's side
    _weight(a, (FR, FG, FB), U0, 9, 7)                 # Pq (R9)
    V('CSG', 12, 9, 12, m=CB)                          # Pq1 (R12)
    V('CSG', 13, 9, 13, m=CB)                          # -Pq2 (R13)
    # the centre web's weight: the films at pal(0)
    V('ADD', U1, U1, U1, m=NQ)                         # 0
    V('TAB', 7, U1, s=PALB, w=15, m=SEL | PAL)
    V('TAB', 9, U1, s=PALB + 6, w=15, m=SEL | PAL)
    V('TAB', U0, U1, s=PALB + 12, w=15, m=SEL | PAL)
    _weight(a, (7, 9, U0), 8, U0, 9)                   # Pc (U0)
    V('CSG', 10, U0, 10, m=CB)                         # -Pq1c
    V('CSG', 11, U0, 11, m=CB)                         # -Pq2c
    # the edges' weights: e3 (E -> B, the rod's line) = Pq1 - Pq2[k-1] - Pq1c - Pq2c (pendulum 0 has no k - 1),
    # e4 (B -> B') = Pq1, e5 (E -> B') = Pq2 - Pq1, the centre diagonal (E -> B_m) = Pq1c - Pq2c
    V('ADD', 7, 13, s='zero', m=QS, oa=-1)             # -Pq2[k-1]
    V('IDX', U1)
    V('ADD', U1, U1, s=1, m=QS | NQ)                   # k - 1
    V('CSG', 7, 7, U1, m=CB | ZR)
    V('ADD', 7, 7, 12)
    V('ADD', 7, 7, 10)
    V('ADD', 7, 7, 11)
    V('OUTS', 0, 7, 7, w=10, m=FMT)
    V('OUTS', 0, 12, 12, w=11, m=FMT)
    V('ADD', 7, 13, 12, m=NA | NQ)
    V('OUTS', 0, 7, 7, w=12, m=FMT)
    V('ADD', 7, 11, 10, m=NQ)
    V('OUTS', 0, 7, 7, w=8, m=FMT)
    C('GEND')

    # ---- the rest of the field (and the reset pass): inputs, films, the next field's geometry -----------------
    a.label('start')
    S('IN', 'tf', w=P_TF)
    # the glides of K1, K2 and P12 (Q6): S7 eases 1/16 of the gap a field (1/8 at 24 - 30 fields a second); the
    # first pass takes the knobs as they are
    S('IN', 'z', w=P_GF)
    C('BR', 'gl', s='first', m=EQ)
    SI('z', 'zero', 4096)
    S('ADD', 'first', 'zero', s='zero', m=QS)
    a.label('gl')
    for port, g in ((P_K1, 'gk1'), (P_K2, 'gk2'), (P_P12, 'gpp')):
        S('IN', 'x', w=port)
        SM('x', 'x', 64, w=0)
        S('ADD', 'x', 'x', s=g, m=QS | NQ)
        S('MUL', g, 'x', s='z', w=12, m=QS | ACC)
    # count n (spacing, lengths, colours, film rule) and the pendulums drawn nd = min(n, lanes: 24 at SD)
    S('IN', 'x', w=P_K3)
    S('TAB', 'n', 'x', s=UT['COUNT'], w=5)
    S('IN', 'x', w=P_LANES)
    S('MNX', 'y', 'n', s='x', m=QS)
    S('OUT', 'x', 'y', w=Q_N)
    SI('nd2', 'y', -2)
    SI('nm1', 'n', -1)
    S('IN', 'vx', w=P_VX)
    S('IN', 'vy', w=P_VY)
    SM('rx', 'vx', R_ROD * 4 / 1024.0)                 # the rods' nib (real px Q2)
    SM('ry', 'vy', R_ROD * 4 / 1024.0)
    # the film rule: density = M / area, M = 9000 x 32 / n virtual px^2: CQ = 128 M in real px (areas in 2 px^2)
    S('MUL', 'x', 'vx', s='vy', w=10, m=QS)
    SM('x', 'x', 9000 / 1024.0)
    S('DIV', 'CQ', 'x', s='n', w=12, m=QS)
    S('MUL', 'CQh', 'CQ', s=64, w=1, m=QS | AH)        # half: the centre web

    # ---- the films (positions x 7 in Q15, between the palette's eight entries): the webs at (k + 1/2) / (n - 1)
    # (R4 .. R6), the rods and beads at k / (n - 1) (density 0.10, then x 5 and x 6 by adds)
    SI('x', 'zero', 7)
    S('DIV', 'nst', 'x', s='nm1', w=15, m=QS)
    V('IDX', 7)
    V('MUL', 7, 7, s='nst', m=QS)
    SM('x', 'nst', 0.5, w=1)
    V('ADD', 7, 7, s='x', m=QS)
    _film(a, 7, (FR, FG, FB), (8, 9, 10, 11))
    V('IDX', 7)
    V('MUL', 7, 7, s='nst', m=QS)
    _film(a, 7, (12, 13, 14), (8, 9, 10, 11))
    a.scal('d010', 26)
    _weight(a, (12, 13, 14), 'd010', 14, 13)
    V('ADD', 13, 14, 14)                               # x 2
    V('ADD', 12, 13, 13)                               # x 4
    V('ADD', 11, 12, 14)                               # x 5: the rods (0.5)
    V('OUTS', 0, 11, 11, w=6, m=FMT)
    V('ADD', 11, 12, 13)                               # x 6: the beads (0.6)
    V('OUTS', 0, 11, 11, w=7, m=FMT)

    # ---- Drift: psi / 2 creeps by tf x rate / 2 (turns Q24)
    S('IN', 'x', w=P_K5)
    S('TAB', 'x', 'x', s=UT['RATE'], w=5)
    SI('x', 'x', -32768)
    S('MUL', 'x', 'x', s='tf', w=15, m=QS)
    S('ADD', 'hpsi', 'hpsi', s='x', m=QS)
    # ---- Swing: the nome's root Q (Q15) from its table, interpolated at x = gk2 x 31 / 32
    SM('x', 'gk2', 31 / 32.0)
    S('TAB', 't0', 'x', s=UT['Q'], w=11)
    SI('y', 'x', 2048)
    S('TAB', 't1', 'y', s=UT['Q'], w=11)
    SI('y', 'x', -1024)
    SM('y', 'y', 1 / 2048.0, w=11)                     # x >> 11
    S('ADD', 'fr', 'x', s='zero', m=QS)
    S('MUL', 'fr', 'y', s=-2048, m=QS | ACC)           # x - 2048 (x >> 11)
    S('ADD', 't1', 't1', s='t0', m=QS | NQ)
    S('MUL', 't0', 't1', s='fr', w=11, m=QS | ACC)     # Q
    S('MUL', 't1', 't0', s='t0', w=15, m=QS)           # Q^2 = q
    S('MUL', 't2', 't1', s='t0', w=15, m=QS)           # Q^3
    S('MUL', 't3', 't2', s='t1', w=15, m=QS)           # Q^5
    S('MUL', 't4', 't3', s='t1', w=15, m=QS)           # Q^7
    S('MUL', 't5', 't2', s='t2', w=15, m=QS)           # q^3
    S('MUL', 't6', 't5', s='t1', w=15, m=QS)           # q^4
    # the period factor F = (1 + 2 q + 2 q^4)^2 (Q15); the base swing advances tf / (2.4 s F) turns
    S('ADD', 'y', 't1', s='t6', m=QS)
    SI('z', 'zero', 32768)
    S('ADD', 'y', 'z', s='y', m=QS | DQ)
    S('MUL', 'y', 'y', s='y', w=15, m=QS)
    SM('x', 'tf', TURN / 2.4e6)
    S('DIV', 'x', 'x', s='y', w=15, m=QS)
    S('ADD', 'ph0', 'ph0', s='x', m=QS)
    # the series' coefficients (turns): -C7 (Q24), C5 (Q23), -C3 (Q20), C1 (Q17) = A + C3 - C5 + C7
    SM('nC7', 't4', -8 / 7.0 / (2 * math.pi) * 512)
    SM('C5', 't3', 8 / 5.0 / (2 * math.pi) * 256)
    SM('x', 't2', -8 / 3.0 / (2 * math.pi) * 32)
    SI('y', 't5', 32768)
    S('DIV', 'nC3', 'x', s='y', w=15, m=QS)
    SI('x', 'gk2', 2048)                               # + 8 deg in gk2 units (3194)
    SI('x', 'x', 1146)
    SM('x', 'x', 164 / 360.0 / 1023 / 64 * TURN)       # A (turns Q24)
    SM('y', 'nC3', 16)
    S('ADD', 'x', 'x', s='y', m=QS | NQ)
    S('ADD', 'x', 'x', s='C5', m=QS | NQ | DQ)
    S('ADD', 'x', 'x', s='nC7', m=QS | NQ)
    S('MUL', 'C1', 'x', s=1, w=1, m=QS | AH)

    # ---- the camera's lean (Bouquet's measure, AL eased 1/8 a field at 60 Hz, |AL| <= 0.6 rad): the light in the
    # outer half (Video) or a 20-s sway of 0.4 rad (Osc), both x K6; the lean = 0.30 rad x AL / 0.4 rad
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
    S('CSG', 'y', 'z', m=CB)
    S('MUL', 'z', 'y', s=978, m=QS)                    # x 1.5 rad (turns Q24 per Q12)
    C('JMP', 'alc')
    a.label('osc')
    SM('y', 'tf', TURN / 20e6)                         # 1 turn in 20 s
    S('ADD', 'tosc', 'tosc', s='y', m=QS)
    S('SIN', 'z', 'tosc')
    S('IN', 'x', w=P_K6)
    S('MUL', 'z', 'z', s='x', w=10, m=QS)
    SM('z', 'z', 0.4 / (2 * math.pi) * TURN / 32767)   # x 0.4 rad
    a.label('alc')
    S('ADD', 'z', 'z', s='AL', m=QS | NQ)
    SM('y', 'tf', 0.125 * 60 / 1e6 * 65536)            # 1/8 a field at 60 Hz (Q16)
    S('MUL', 'z', 'z', s='y', w=10, m=QS | AH)
    S('ADD', 'AL', 'AL', s='z', m=QS)
    S('MUL', 'lean', 'AL', s=48, m=QS | AH)            # 0.75 AL

    # ---- lengths: r = 51 / (51 + 31 ul) (Q15) from 4096 (51 +- 31 k / (n - 1)); L = 1010 r^2 (real px Q2)
    SI('x', 'zero', 63488)
    SI('x', 'x', 63488)                                # 31 x 4096
    S('DIV', 'y', 'x', s='nm1', w=0, m=QS)
    S('IN', 't6', w=P_S8)
    S('ADD', 'z', 'zero', s=208896, m=QS)              # 51 x 4096
    C('BR', 'hv', s='t6', m=EQ)
    S('ADD', 'z', 'x', s=208896, m=QS)                 # Arch: 82 x 4096 - k c
    S('ADD', 'y', 'zero', s='y', m=QS | NQ)
    a.label('hv')
    V('IDX', 7)
    V('MUL', 7, 7, s='y', m=QS)
    V('ADD', 7, 7, s='z', m=QS)
    V('DIV', 7, 0, 7, s=208896, w=15, m=NS)            # r
    V('MUL', 7, 7, 7, w=15)                            # r^2
    SM('x', 'vx', LEN0 * 4 / 1024.0)
    V('MUL', 8, 7, s='x', w=15, m=QS)                  # LX (R8)
    SM('x', 'vy', LEN0 * 4 / 1024.0)
    V('MUL', 9, 7, s='x', w=15, m=QS)                  # LY (R9)
    # pivots on the rail: Ex = (2k + 1) x half the spacing; EY (R3)
    V('IDX', 10)
    V('MUL', 10, 10, s=128, m=QS)
    V('ADD', 10, 10, s=64, m=QS)                       # (2k + 1) 64 (R10)
    S('MUL', 'x', 'gk1', s='vx', w=10, m=QS)
    SM('x', 'x', 1920 * 512 / 65472.0)
    S('DIV', 'x', 'x', s='n', w=0, m=QS)               # half the spacing (real px Q2 x 2^9)
    V('MUL', EX, 10, s='x', w=15, m=QS)
    SM('y', 'vy', RAIL_Y * 4 / 1024.0)
    V('ADD', EYR, EYR, EYR, m=NQ)
    V('ADD', EYR, EYR, s='y', m=QS)
    # phases: p_k = ph0 + (2k + 1) HS, HS = Wave / 4 + psi / 2 (turns: half the neighbours' step)
    SM('x', 'gpp', 64, w=0)
    S('ADD', 'x', 'x', s='hpsi', m=QS)
    V('MUL', 11, 10, s='x', m=QS | QH)
    V('ADD', 11, 11, s='ph0', m=QS)                    # p (R11)
    # theta = lean + C1 cos p - C3 cos 3p + C5 cos 5p - C7 cos 7p (turns Q24, R7), each cosine interpolated
    V('ADD', 12, 11, s='zero', m=QS)
    for i, (cs, w) in enumerate((('C1', 8), ('nC3', 11), ('C5', 14), ('nC7', 15))):
        if i:
            V('ADD', 12, 12, 11, m=DQ)                 # + 2p
        _cos(a, 12, 13, 14, 15)
        if i == 0:
            V('MUL', 7, 13, s=cs, w=w, m=QS)
            V('ADD', 7, 7, s='lean', m=QS)
        else:
            V('MUL', 7, 13, 7, s=cs, w=w, m=QS | ACC)
    # sin and cos of theta (interpolated), the bob
    V('ADD', 13, 7, s=8192, m=QS)
    V('MUL', 13, 13, s=1024, m=QS)
    V('MUL', 13, 13, s=25, w=15, m=QS | AH)            # d (rad Q15)
    V('SIN', 14, 7)
    V('SIN', 15, 7, m=COS)
    V('MUL', 12, 13, 15, w=15)
    V('ADD', 12, 12, 14)                               # sin theta (R12)
    V('MUL', 14, 13, 14, w=15)
    V('ADD', 15, 15, 14, m=NQ)                         # cos theta (R15)
    V('MUL', BX, 8, 12, w=15)
    V('ADD', BX, BX, EX)
    V('MUL', BY, 9, 15, w=15)
    V('ADD', BY, BY, EYR)
    C('JMP', 'main')
    return a


def _cos(a, X, R, T1, T2):
    """R = cos X, the table's mid-cell value corrected by the offset d into the cell: cos - d sin (Q15)."""
    a.V('ADD', T1, X, s=8192, m=QS)
    a.V('MUL', T1, T1, s=1024, m=QS)                  # the offset (14 bits, wrapped) x 2^10
    a.V('MUL', T1, T1, s=25, w=15, m=QS | AH)         # d in radians (Q15): 16 d' x 25 / 2^15 ~ d' pi / 256
    a.V('SIN', T2, X)
    a.V('MUL', T2, T2, T1, w=15)
    a.V('SIN', R, X, m=COS)
    a.V('ADD', R, R, T2, m=NQ)


def _film(a, q, dst, t):
    """dst = the three film bytes at position q (x 7, Q15) of the latched palette and blend, interpolated between
    its eight entries.  t: four temporaries (i / ta, f, q + 1, tb)."""
    ta, f, q1, tb = t
    a.V('ADD', ta, q, s=16384, m=QS | NQ)
    a.V('MUL', ta, ta, s=1, w=9, m=QS | AH)           # floor(q / 2^15)
    a.V('MUL', f, ta, q, s=-32768, m=QS | ACC)        # the fraction (Q15)
    a.V('ADD', q1, q, s=32768, m=QS)
    for c in range(3):
        a.V('TAB', ta, q, s=PALB + 6 * c, w=15, m=SEL | PAL)
        a.V('TAB', tb, q1, s=PALB + 6 * c, w=15, m=SEL | PAL)
        a.V('ADD', tb, tb, ta, m=NQ)
        a.V('MUL', tb, tb, f, w=15)
        a.V('ADD', dst[c], ta, tb)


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

    def __init__(self, asm=None):
        self.asm = asm or PROGRAM()
        self.code = self.asm.finish()
        self.rf = [[0] * 32 for _ in range(16)]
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
        if op in (10, 11):
            raise ValueError('OUTR / INR: no trail ring in this engine')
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
                ad = (sidx * 8 + (A[i] >> w) + (8 * (self.pal & 7) if m & PAL else 0)) & 511
                v = CRAM[ad]
                if m & SEL:
                    v = v >> 8 if self.light else v & 255
                out.append(v)
            return out
        if op == 8:                                    # IDX
            return list(E)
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


def main():
    a = PROGRAM()
    code = a.finish()
    umem = code + [0] * (TBASE - len(code)) + UTAB + [0] * (SBASE - TBASE - len(UTAB)) + a.sinit
    assert len(umem) == 512
    cc = [class_consts(c) for c in range(7)]
    keys = ['PY4', 'FRX', 'FRY', 'FBX', 'FBY', 'TBX', 'TBY', 'A7', 'A9', 'K16', 'VXQ', 'VYQ']
    parts = ["-- Generated by cadence.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package cadence_pkg is",
             vhd_table("C_CD_UMEM", 512, 32, umem), vhd_table("C_CD_CRAM", 512, 16, CRAM),
             int_table("C_CD_TF", TF_US, 0, 65535), int_table("C_CD_TCLASS", TCLASS, 0, 7)]
    for k in keys:
        parts.append(int_table("C_CD_" + k, [cc[c][k] for c in range(7)] + [0], -(1 << 23), (1 << 23) - 1))
    parts.append("    constant C_CD_WPIN_GEL : integer := %d;\n    constant C_CD_WPIN_LIGHT : integer := %d;" % tuple(WPIN))
    parts += [exp_table(), "end package cadence_pkg;", ""]
    with open(os.path.join(HERE, "cadence_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


def exp_table():
    """Transmittance 1023 x 10^(-2 i / 128) for density 2 i units (256 entries x 10 bits)."""
    vals = [int(round(1023 * 10 ** (-2.0 * i / DU))) for i in range(256)]
    return vhd_table("C_CD_EXP", 256, 10, vals)


if __name__ == "__main__":
    main()
