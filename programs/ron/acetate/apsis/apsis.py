#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
APSIS v0.1.0 (Acetate) - build hook.  Writes apsis_pkg.vhd next to this file (pure python, run by the builder with
the system python3).  The integer model (.acetate_work/rb_apsis/imodel.py) imports this file: VE below is the
bit-exact emulator of the per-field vector engine (Bouquet's engine, apsis_ve.vhd), so the model and the RTL run one
microprogram.

KEPLER'S SECOND LAW IN FILM.  A sun on each side (+420, 540 virtual px; the left one is the fold's mirror image) and
n = 1 .. 4 planets round it on ellipses (planet i: far end Q = 860 .. 340 px, a = Q / (1 + e), e = 0.86 P12, period
9 s (Q / 420)^1.5).  Each planet is drawn at K = lanes / n positions a fixed time apart (mean anomaly M0 - span j /
(K - 1)), Kepler's equation solved for each (Newton, seven rounds), every position joined to the sun by a spoke, a
pane of film between neighbouring spokes (density clamp(5600 / area, 0.10, 0.55) x (0.35 + 0.65 fade), so a fan's
panes, all of one area, share one depth of colour), rim rods between the positions, a bead at the planet, a gold
bead at the sun.  Join = Next: each planet but the innermost is tied to the next one in (tie rods and woven webs,
clamp(9000 / area, 0.10, 0.5)).

VECTOR ENGINE (as Bouquet's).  Every vector instruction runs over all 32 elements (24 at SD); element k = planet
i = k / K, position j = K - 1 - k mod K (oldest first, so a lane's spoke and rim rod share one fade).
  RF    512 x 24  16 vector registers x 32 elements.  Into the vblank pass: R0, R1 = E (the position, real px Q2, x
                  from the centre), R2, R3 = B (Sun: the next position = E'; Next: the next planet's position of the
                  same j), R4 .. R6 the pane's (web's) films x its gain, R7 the lane code x 4
  UMEM  512 x 32  microcode 0..399, tables 400..447 (16-bit entries, two a word), 64 scalars 448..511 (24-bit)
  CRAM  512 x 16  quarter sine 0..255 (Q15, mid-cell), films 256..399 (channel c, palette p, position i at
                  256 + 48 c + 8 p + i: Light byte 15:8, Gel byte 7:0; eight positions a palette, interpolated), the
                  lane-code tables 400..463 (eight a table: tied + 2 head + 4 unused)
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

# the lane-code tables (CRAM 400 + 8 t + index; index = tied + 2 head + 4 unused): per table its sidx (x 8 = base)
D_THIN, D_BOLD = 1.3, 2.2       # rod half-widths (virtual px): the rods, the planet's own spoke / tie
G_BOLD = int(round(256 * D_BOLD / D_THIN))
CODE_TABS = {
    #          fan  tied  fan-head tied-head  unused x 4
    'G1':    [256, 256, G_BOLD, 0, 0, 0, 0, 0],       # rod 1 (P15 -> E): spoke / rim rod; the head's own spoke
    'G2':    [256, 256, 0, G_BOLD, 0, 0, 0, 0],       # rod 2 (E -> B): rim rod / tie rod; the head's own tie
    'RMAX':  [141, 128, 0, 0, 0, 0, 0, 0],            # the film's cap (Q8: 0.55 pane, 0.50 web; none: no film)
    'RATIO': [512, 823, 512, 823, 512, 823, 512, 823],  # the film rule's M over 5600 (Q9: 9000 / 5600 for webs)
    'CT':    [0, 1, 0, 1, 0, 1, 0, 1],                # tied
    'CF':    [1, 0, 1, 0, 1, 0, 1, 0],                # fan
    'RA':    [115, 115, 0, 0, 0, 0, 0, 0],            # rods' density x fade (Q8: 0.45)
    'RB':    [0, 0, 154, 154, 0, 0, 0, 0],            # + this (0.60: the head's spoke / tie and the bead)
}
CT_SIDX = {name: 50 + i for i, name in enumerate(CODE_TABS)}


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
    assert len(t) == 400
    for name, vals in CODE_TABS.items():
        assert len(t) == 8 * CT_SIDX[name] and len(vals) == 8
        t += vals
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
SUN_X, SUN_Y = 420.0, 540.0     # the sun (virtual px from the centre line, from the top)
R_BOX = D_BOLD                  # the rods' nib box (the fabric's: the bold half-width; thin rods are cut by their hw)
R_BEAD = 11.0                   # the planet's bead radius
R_PIN = 13.0                    # the sun's bead
Q_FAR, Q_NEAR = 860.0, 340.0    # far-end distances of the outermost / innermost planet
NR = 7                          # Newton rounds (from E = M)


def class_consts(c):
    """The line engine's per-class constants (the RTL's package): the sun (the fabric pivot), the rods' nib box and
    the bead discs, real px / lines Q2.  The sun is what the engine's SM gives from VX / VY (they must agree)."""
    vx, vy = VXS[c], VYS[c]
    qx, qy = vq(c)
    q2 = lambda v: int(round(4 * v))
    return dict(PX4=sm_val(qx, SUN_X * 4 / 1024.0), PY4=sm_val(qy, SUN_Y * 4 / 1024.0),
                FRX=sm_val(qx, R_BOX * 4 / 1024.0), FRY=sm_val(qy, R_BOX * 4 / 1024.0),
                FBX=q2(R_BEAD * vx), FBY=q2(R_BEAD * vy), TBX=q2(R_PIN * vx), TBY=q2(R_PIN * vy),
                A7=q2(R_BEAD * math.sqrt(2) * vx), A9=q2(R_PIN * math.sqrt(2) * vx), K16=int(round(16 * vx / vy)),
                VXQ=qx, VYQ=qy)


UT = {}


def _wpin():
    """The sun's bead: its packed film weight (gold 1.0 / 0.85 / 0.45 at density 0.6)."""
    out = []
    for light in (0, 1):
        ws = []
        for v in (1.0, 0.85, 0.45):
            byte = int(round(v * LIGHT_B)) if light else int(round(-math.log10(v) * GEL_B))
            ws.append(rnd(byte * 154, 9))
        out.append(ws[0] + 256 * ws[1] + 65536 * ws[2])
    return out


WPIN = _wpin()


def expo(a, b, t):
    return a * (b / a) ** t


def period(Q):
    return 9.0 * (Q / 420.0) ** 1.5


def planet_f(n, p):
    return p / (n - 1.0) if n > 1 else 0.0


def utables():
    ent = []

    def add(name, vals):
        UT[name] = len(ent) // 2
        assert len(ent) % 2 == 0
        for v in vals:
            assert 0 <= v < 65536, (name, v)
            ent.append(v)
    # K5 Time: |rate| = expo(0.06, 4, |d|) (Q13) at |2 K5 - 1023| = 64 i (interpolated by the engine, 32 x that >> 11)
    add('RATE', [int(round(8192 * expo(0.06, 4.0, 64.0 * i / 1023.0))) for i in range(17)] + [0])
    # the mean anomalies' rates as Newton forward differences over the planets (per (n - 1) x 4 + k: the k-th
    # difference of 1 / T (2^24 x 2 us / T s x 2^12) over p = 0 .. n - 1; all positive, 0 past n - 1), and the
    # orientations' spread 0.3 / (n - 1) (Q15; W_p = W0 - p Wd, W_p gains dW (1 - 0.3 f))
    itn = []
    for n in range(1, 5):
        it = [int(round((1 << 24) * 2e-6 / period(Q_FAR + (Q_NEAR - Q_FAR) * planet_f(n, p)) * 4096))
              for p in range(n)]
        for k in range(4):
            itn.append(sum((-1) ** (k - m) * math.comb(k, m) * it[m] for m in range(k + 1)) if k < n else 0)
    add('ITN', itn)
    add('CWD', [0] + [int(round(32768 * 0.3 / (n - 1))) for n in range(2, 5)])
    # P12 Plunge: sqrt(1 - e^2) (Q15) at gpp = 2048 i (e = 0.86 P12; interpolated)
    add('BQ', [min(32768, int(round(32768 * math.sqrt(1 - (0.86 * 2048 * i / 65472.0) ** 2)))) for i in range(33)]
        + [0])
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
# IN ports: the raw knobs (the engine glides K1 / P12 itself), the glide factor (Q12: 4096 = none, S7 off; 256 =
# 1/16 a field; 512 = 1/8 at 24 - 30 fields a second), the lanes (24 at SD), the field-latched Join / Source, the field
# period (us), the class's virtual -> real scales (Q10) and the camera's two counts
P_K1, P_K2, P_K3, P_GF, P_K5, P_K6, P_P12, P_LANES = range(8)
P_S8, P_S11, P_TF, P_W, P_VX, P_VY, P_CS0, P_CSO = 8, 9, 10, 12, 13, 14, 15, 16
# OUT ports
Q_N = 0


def vq(c):
    """The class's virtual -> real scales, Q10 (the VX / VY ports)."""
    return int(round(1024 * VXS[c])), int(round(1024 * VYS[c]))


DEFAULTS = dict(k1=870, k2=614, k3=685, k4=0, k5=818, k6=1023, p12=512)


def set_ports(ve, tid=14, join=0, s11=0, k1=870, k2=614, k3=685, k5=818, k6=1023, p12=512, s7=1, cam=(0, 0),
              W=None):
    """The IN ports as the fabric presents them (apsis.vhd p_vctl)."""
    c = TCLASS[tid]
    if W is None:
        W = {0: 1920, 1: 1920, 2: 1280}.get(c, 720)
    slow = tid in (3, 7, 9, 11, 13)
    P = ve.inp
    P[P_K1], P[P_K2], P[P_K3], P[P_K5], P[P_K6], P[P_P12] = k1, k2, k3, k5, k6, p12
    P[P_GF] = 4096 if not s7 else (512 if slow else 256)
    P[P_LANES] = 24 if c >= 3 else 32
    P[P_S8], P[P_S11] = join, s11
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
# the power-up state: the concept's opening frame (the JS model run 1.5 s from t = 31.7 s at its defaults, with its
# 20-s Osc sway at 0.075 turn); the reset pass advances one field (60 Hz) and eases AL once before the first frame
# --------------------------------------------------------------------------------------------------------------
TURN = 1 << 24
HERO_T = 1.5


def _rate_tab(k5):
    """The engine's |rate| (Q13) and sign at K5 (the interpolated table, as the microprogram)."""
    sg = 2 * k5 - 1023
    x = abs(sg) * 32
    i, fr = x >> 11, x & 2047
    t0 = UTAB[UT['RATE'] + i // 2] >> (16 if i & 1 else 0) & 0xFFFF
    j = i + 1
    t1 = UTAB[UT['RATE'] + j // 2] >> (16 if j & 1 else 0) & 0xFFFF
    return rnd((t1 - t0) * fr, 11) + t0, sg


def _tab(name, idx):
    return UTAB[UT[name] + idx // 2] >> (16 if idx & 1 else 0) & 0xFFFF


def _hero(n=3):
    """The scalar inits one field before the hero (n planets; the power-up uses the concept's three): D0 .. D3 (the planets' mean anomalies as Newton forward
    differences over p, turns Q24: M_p = sum_k C(p, k) D_k), W0 and Wd (orientation W_p = W0 - p Wd), AL (turns Q18),
    tosc."""
    rate_js = expo(0.06, 4.0, 0.6)                    # the concept's Time 0.8
    t_h = 31.7 + HERO_T * rate_js
    w_h = HERO_T * rate_js * (0.6 - 0.5) * 0.22       # the ellipses' own turn (rad), Turn 0.6
    tosc = 0.075
    sw = math.sin(2 * math.pi * tosc)                 # the concept's sway at 1.5 s (K6 = 100 %)
    tf = TF_US[14]
    rt, sg = _rate_tab(DEFAULTS['k5'])
    rr = rnd(rt * tf, 14)
    rrs = rr if sg >= 0 else -rr
    t = rnd(rr * (2 * DEFAULTS['k2'] - 1023), 10)
    k, w = sm_kw(0.5881)
    dW = rnd(lo18(t) * k, w)
    M, W = [], []
    for p in range(n):
        f = planet_f(n, p)
        T = period(Q_FAR + (Q_NEAR - Q_FAR) * f)
        M.append(int(round((t_h / T + 2.1 * p / (2 * math.pi)) * TURN)))
        W.append(int(round((0.25 + 2.1 * p + w_h * (1 - 0.3 * f)) / (2 * math.pi) * TURN)))
    out = {}
    for kk in range(4):
        d = sum((-1) ** (kk - m) * math.comb(kk, m) * M[m] for m in range(kk + 1)) if kk < n else 0
        d -= rnd(rrs * _tab('ITN', 4 * (n - 1) + kk), 12)
        out['D%d' % kk] = d & M24
    out['W0'] = (W[0] - dW) & M24
    out['Wd'] = (W[0] - W[1] - rnd(dW * _tab('CWD', n - 1), 15)) & M24 if n > 1 else 0
    al = 0.4 * sw                                     # AL (rad): the lean 0.75 AL = 0.3 sw
    ease = rnd(lo18(tf) * sm_kw(EASE_F)[0], sm_kw(EASE_F)[1]) / 32768.0
    al0 = al / (1.0 - ease)
    out['AL'] = int(round(al0 / (2 * math.pi) * (1 << 18)))
    out['tosc'] = int(round(tosc * TURN))
    return out


EASE_F = 0.125 * 60 / 1e6 * 32768                     # the AL ease: 1/8 of the gap a field at 60 Hz (Q15 per us)


HERO = _hero()


# --------------------------------------------------------------------------------------------------------------
# the microprogram
# --------------------------------------------------------------------------------------------------------------
def PROGRAM():
    a = Asm()
    V, S, C, SI, SM = a.V, a.S, a.C, a.SI, a.SM
    U0, U1 = 14, 15
    T = CT_SIDX
    a.scal('zero', 0)
    a.scal('first', 1)
    a.scal('gk1', DEFAULTS['k1'] * 64)
    a.scal('gpp', DEFAULTS['p12'] * 64)
    for k, v in HERO.items():
        a.scal(k, v)

    C('JMP', 'start')

    # ---- SL: rod slope (dx, dy) in (U0, U1) Q2, gain in R13 (Q8) -> U1 = the float slope, U0 = hw =
    # (rx + ry |s|) x gain (Q2; rx, ry the thin nib)
    a.label('SL')
    V('DIV', U0, U0, U1, w=12)                         # s = dx 2^12 / dy (Q12.12, saturating)
    V('FLT', U1, U0)
    V('CSG', U0, U0)
    V('MUL', U0, U0, s='ry', w=6, m=QS | AH)          # |s| ry (|s| by its top 18 bits: a level rod's |s| > 32)
    V('ADD', U0, U0, s='rx', m=QS)
    V('MNX', U0, U0, s=65535, m=QS)
    V('MUL', U0, U0, 13, w=8)
    V('MNX', U0, U0, s=65535, m=QS)
    C('RET')
    # ---- SLE: the slope alone (film edges)
    a.label('SLE')
    V('DIV', U0, U0, U1, w=12)
    V('FLT', U1, U0)
    C('RET')

    # ---- per field: the vblank pass writes the shape table from R0 .. R7 ------------------------------------
    a.label('main')
    C('WAIT')
    V('OUTS', 0, 1, 0, w=0)                            # E {y, x}
    V('OUTS', 0, 3, 2, w=1)                            # B
    V('OUTS', 0, 1, 0, w=2, m=NB)                      # E'
    V('OUTS', 0, 3, 2, w=3, m=NB)                      # B'
    # P15 (rod 1's start, the pane's corner): the sun, or E' for a tied lane (its rim rod)
    V('TAB', 8, 7, s=T['CT'], w=2)
    V('ADD', 8, 8, s=1, m=QS | NQ)                     # fan -1, tied 0
    V('ADD', 9, 0, s='sunx', m=QS | NQ, oa=1)
    V('CSG', 9, 9, 8, m=CB | ZR)
    V('ADD', 9, 9, s='sunx', m=QS)
    V('ADD', 10, 1, s='suny', m=QS | NQ, oa=1)
    V('CSG', 10, 10, 8, m=CB | ZR)
    V('ADD', 10, 10, s='suny', m=QS)
    V('OUTS', 0, 10, 9, w=15)
    # rod 1: P15 -> E (word 4 {slope, hw}); dx1, dy1 kept (R9, R10)
    V('ADD', U0, 0, 9, m=NQ)
    V('ADD', U1, 1, 10, m=NQ)
    V('ADD', 9, U0, s='zero', m=QS)
    V('ADD', 10, U1, s='zero', m=QS)
    V('TAB', 13, 7, s=T['G1'], w=2)
    C('CALL', 'SL')
    V('OUTS', 0, U1, U0, w=4)
    # the pane (P15, E, E'): AW = dx1 dy1' - dy1 dx1' (twice its area in 4 px^2 units)
    V('ADD', 11, 10, s='zero', m=QS, oa=1)
    V('MUL', 11, 9, 11, w=6)
    V('ADD', 12, 9, s='zero', m=QS, oa=1)
    V('MUL', 12, 10, 12, w=6)
    V('ADD', 9, 11, 12, m=NQ)                          # AW (R9)
    # rod 2: E -> B (word 5); dx3, dy3 kept (R10, R11)
    V('ADD', U0, 2, 0, m=NQ)
    V('ADD', U1, 3, 1, m=NQ)
    V('ADD', 10, U0, s='zero', m=QS)
    V('ADD', 11, U1, s='zero', m=QS)
    V('TAB', 13, 7, s=T['G2'], w=2)
    C('CALL', 'SL')
    V('OUTS', 0, U1, U0, w=5)
    # e5: E -> B' (R12, R13); the quad's triangles (E, B, B') and (E, B', E'): T1 = dx3 dy5 - dy3 dx5,
    # T2 = dx5 dy2 - dy5 dx2
    V('ADD', 12, 2, 0, m=NQ, oa=1)
    V('ADD', 13, 3, 1, m=NQ, oa=1)
    V('MUL', 10, 10, 13, w=6)
    V('MUL', 11, 11, 12, w=6)
    V('ADD', 10, 10, 11, m=NQ)                         # T1 (R10)
    V('ADD', U0, 0, 0, m=NQ, oa=1)                     # e2: E -> E'
    V('ADD', U1, 1, 1, m=NQ, oa=1)
    V('MUL', 11, 12, U1, w=6)
    V('MUL', 8, 13, U0, w=6)
    V('ADD', 11, 11, 8, m=NQ)                          # T2 (R11)
    C('CALL', 'SLE')
    V('ADD', 8, U1, s='zero', m=QS)                    # f2
    V('ADD', U0, 12, s='zero', m=QS)
    V('ADD', U1, 13, s='zero', m=QS)
    C('CALL', 'SLE')
    V('OUTS', 0, U1, U1, w=14)                         # {f5, -}
    V('ADD', U0, 2, 2, m=NQ, oa=1)                     # e4: B -> B'
    V('ADD', U1, 3, 3, m=NQ, oa=1)
    C('CALL', 'SLE')
    V('OUTS', 0, 8, U1, w=13)                          # {f2, f4}
    # the film's density: clamp(M / area, 0.10, cap), area = the quad's (tied) or the pane's; M and the cap by the
    # lane's code (heads and unused lanes: cap 0)
    V('ADD', 12, 10, 11)
    V('ADD', 12, 12, 9, m=NQ)
    V('TAB', 13, 7, s=T['CT'], w=2)
    V('ADD', 13, 13, s=1, m=QS | NQ)                   # fan -1, tied 0 (R13)
    V('CSG', 12, 12, 13, m=CB | ZR)
    V('ADD', 12, 12, 9)
    V('CSG', 12, 12)                                   # |area|
    V('TAB', U0, 7, s=T['RATIO'], w=2)
    V('MUL', U0, U0, s='CQp', w=3, m=QS | QH)          # 128 M (real px^2)
    V('DIV', 12, U0, 12, w=9)
    V('MNX', 12, 12, s=26, m=QS | MAX)
    V('TAB', U0, 7, s=T['RMAX'], w=2)
    V('MNX', 12, 12, U0)                               # density (Q8, R12)
    _weight(a, (4, 5, 6), 12, 8, U0)                   # P (R8)
    V('CSG', 10, 8, 10, m=CB)                          # Pq1, by its side; tied lanes only
    V('CSG', 10, 10, 13, m=CB | ZR)
    V('CSG', 11, 8, 11, m=CB)                          # Pq2
    V('CSG', 11, 11, 13, m=CB | ZR)
    V('CSG', 9, 8, 9, m=CB)                            # Pw; fan lanes only
    V('TAB', U0, 7, s=T['CF'], w=2)
    V('ADD', U0, U0, s=1, m=QS | NQ)
    V('CSG', 9, 9, U0, m=CB | ZR)
    # the edges' weights: E -> P15 = Pw[k-1] - Pw, E -> E' = Pw - Pq2, E -> B = Pq1 - Pq2[k-1], B -> B' = Pq1,
    # E -> B' = Pq2 - Pq1 (element 0 has no k - 1)
    V('IDX', U1)
    V('ADD', U1, U1, s=1, m=QS | NQ)
    V('ADD', 12, 9, s='zero', m=QS, oa=-1)
    V('CSG', 12, 12, U1, m=CB | ZR)
    V('ADD', 12, 12, 9, m=NQ)
    V('OUTS', 0, 12, 12, w=8, m=FMT)
    V('ADD', 12, 9, 11, m=NQ)
    V('OUTS', 0, 12, 12, w=9, m=FMT)
    V('ADD', 12, 11, s='zero', m=QS, oa=-1)
    V('CSG', 12, 12, U1, m=CB | ZR)
    V('ADD', 12, 12, 10, m=NA)
    V('OUTS', 0, 12, 12, w=10, m=FMT)
    V('OUTS', 0, 10, 10, w=11, m=FMT)
    V('ADD', 12, 11, 10, m=NQ)
    V('OUTS', 0, 12, 12, w=12, m=FMT)
    C('GEND')

    # ---- the rest of the field (and the reset pass): inputs, the motion, the next field's positions, films -------
    a.label('start')
    S('IN', 'tf', w=P_TF)
    # the glides of K1 and P12 (Q6): S7 eases 1/16 of the gap a field (1/8 at 24 - 30 fields a second); the first
    # pass takes the knobs as they are
    S('IN', 'z', w=P_GF)
    C('BR', 'gl', s='first', m=EQ)
    SI('z', 'zero', 4096)
    S('ADD', 'first', 'zero', s='zero', m=QS)
    a.label('gl')
    for port, g in ((P_K1, 'gk1'), (P_P12, 'gpp')):
        S('IN', 'x', w=port)
        SM('x', 'x', 64, w=0)
        S('ADD', 'x', 'x', s=g, m=QS | NQ)
        S('MUL', g, 'x', s='z', w=12, m=QS | ACC)
    # planets: n - 1 = round(3 K3 / 1023) = (3 K3 + 515) >> 10 ('n' holds n - 1); positions a planet K = lanes / n
    # (24 lanes at SD); the elements drawn nK
    S('IN', 'x', w=P_K3)
    SI('x', 'x', 1)
    SM('n', 'x', 3 / 1024.0, w=10)
    SI('y', 'n', 1)
    S('IN', 'x', w=P_LANES)
    S('DIV', 'K', 'x', s='y', w=0, m=QS)
    S('MUL', 'nKm1', 'K', s='y', m=QS)
    S('OUT', 'x', 'nKm1', w=Q_N)
    SI('nKm1', 'nKm1', -1)
    SI('Km1', 'K', -1)
    # the class's scales: the sun, the thin nib, the film rule's 128 M (5600 virtual px^2, in real px)
    S('IN', 'vx', w=P_VX)
    S('IN', 'vy', w=P_VY)
    SM('sunx', 'vx', SUN_X * 4 / 1024.0)
    SM('suny', 'vy', SUN_Y * 4 / 1024.0)
    SM('rx', 'vx', D_THIN * 4 / 1024.0)
    SM('ry', 'vy', D_THIN * 4 / 1024.0)
    S('MUL', 'x', 'vx', s='vy', w=4, m=QS)
    SM('CQp', 'x', 700 / 64.0)
    # Join: the planets tied to the next one in are i < tsh (Next: n - 1; Sun: none)
    S('IN', 'x', w=P_S8)
    SI('tsh', 'zero', -64)
    C('BR', 'sj', s='x', m=EQ)
    S('ADD', 'tsh', 'n', s='zero', m=QS)
    a.label('sj')
    # Sweep: span = 0.04 .. 0.5 turn of mean anomaly, its step between positions; the fade step; the films' step
    SI('x', 'gk1', 5696)                               # 0.04 / 0.46 of the knob's range
    SM('x', 'x', 0.46 * TURN / 65472.0)
    S('DIV', 'step', 'x', s='Km1', w=0, m=QS)
    SI('x', 'zero', 24576)
    S('DIV', 'fsq', 'x', s='Km1', w=0, m=QS)           # 0.75 / (K - 1) (Q15 x 64)
    SI('x', 'zero', 7)
    S('DIV', 'nst', 'x', s='n', w=14, m=QS)            # 7 / (n - 1) (Q14)
    # Time: |rate| = expo(0.06, 4, |d|) from the interpolated table (Q13), signed by d = 2 K5 - 1023; rr = tf |rate|,
    # sg = rr signed
    S('IN', 'x', w=P_K5)
    S('ADD', 'sg', 'x', s='x', m=QS)
    SI('sg', 'sg', -1023)
    S('CSG', 'x', 'sg')
    SM('x', 'x', 32, w=0)
    _interp(a, 'x', 'RATE', 't0')
    S('MUL', 'rr', 't0', s='tf', w=14, m=QS)
    S('CSG', 'sg', 'rr', m=CB)
    # Turn: the ellipses swing |rate| x (K2 / 1023 - 1/2) x 0.22 rad/s (turns Q24 a field, into rr)
    S('IN', 'x', w=P_K2)
    S('ADD', 'y', 'x', s='x', m=QS)
    SI('y', 'y', -1023)
    S('MUL', 'y', 'y', s='rr', w=10, m=QS)
    SM('rr', 'y', 0.5881)
    # every planet's mean anomaly by its Newton differences (D_k += tf rate x the k-th difference of 1 / T); the
    # orientations W0 += dW, Wd += dW 0.3 / (n - 1)
    SM('x', 'n', 4, w=0)
    for k in range(4):
        S('TAB', 'y', 'x', s=UT['ITN'], w=0)
        S('MUL', 'D%d' % k, 'y', s='sg', w=12, m=QS | ACC)
        if k < 3:
            SI('x', 'x', 1)
    S('ADD', 'W0', 'W0', s='rr', m=QS)
    S('TAB', 'y', 'n', s=UT['CWD'], w=0)
    S('MUL', 'Wd', 'y', s='rr', w=15, m=QS | ACC)

    # ---- the camera (Bouquet's measure, AL eased 1/8 a field at 60 Hz, |AL| <= 0.6 rad, turns Q18): the light in
    # the outer half (Video) or a 20-s sway of 0.4 rad (Osc), both x K6; every orbit turns 0.3 rad x AL / 0.4 rad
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
    SM('z', 'y', 978 / 64.0)                           # x 1.5 rad (turns Q18 per Q12)
    C('JMP', 'alc')
    a.label('osc')
    SM('y', 'tf', TURN / 20e6)                         # 1 turn in 20 s
    S('ADD', 'tosc', 'tosc', s='y', m=QS)
    S('SIN', 'z', 'tosc')
    S('IN', 'x', w=P_K6)
    S('MUL', 'z', 'z', s='x', w=10, m=QS)
    SM('z', 'z', 0.4 / (2 * math.pi) * (1 << 18) / 32767)   # x 0.4 rad
    a.label('alc')
    S('ADD', 'z', 'z', s='AL', m=QS | NQ)
    SM('y', 'tf', EASE_F)                              # 1/8 a field at 60 Hz (Q15)
    S('MUL', 'z', 'z', s='y', w=15, m=QS)
    S('ADD', 'AL', 'AL', s='z', m=QS)
    SM('Wb', 'AL', 48, w=0)                            # the lean 0.75 AL (turns Q24)
    S('ADD', 'Wb', 'Wb', s='W0', m=QS)
    # Plunge: e (Q15), e / 2 pi (for the residual in turns: Q24 x 2^10 / 2^15), sqrt(1 - e^2) (interpolated)
    SM('eq', 'gpp', 0.86 * 32768 / 65472.0)
    SM('eT', 'eq', (1 << 19) / (2 * math.pi) / 32768.0)
    S('ADD', 'x', 'gpp', s='zero', m=QS)
    _interp(a, 'x', 'BQ', 'bq')
    # a = Q / (1 + e) (virtual px Q3) for the outermost planet, and its step in per planet (Q is linear in i)
    SI('x', 'zero', int(Q_FAR * 8))
    S('ADD', 'y', 'eq', s=32768, m=QS)
    S('DIV', 'a0', 'x', s='y', w=15, m=QS)
    SI('x', 'zero', int((Q_FAR - Q_NEAR) * 8))
    S('DIV', 'z', 'x', s='n', w=0, m=QS)
    S('DIV', 'da', 'z', s='y', w=15, m=QS)

    # ---- lanes: the planet i (R4) and the position j x 64 (R5, oldest first)
    V('IDX', 4)
    V('DIV', 4, 4, s='K', w=0, m=QS)
    V('MUL', 6, 4, s='K', m=QS)
    V('IDX', 5)
    V('ADD', 5, 5, 6, m=NQ)
    V('ADD', 5, 5, s='Km1', m=QS | NA)
    V('MUL', 5, 5, s=64, m=QS)
    # E (R0, R1): planet i at j
    V('ADD', 7, 4, s='zero', m=QS)
    _solve(a, 5)
    V('ADD', 0, 9, s='zero', m=QS)
    V('ADD', 1, 10, s='zero', m=QS)
    # B (R2, R3): a tied lane's partner (planet i + 1 at j), else E' (planet i at j - 1); R6 = -1 tied, else 0
    V('ADD', 6, 4, s='tsh', m=QS | NQ)
    V('MNX', 6, 6, s=0, m=QS)
    V('MNX', 6, 6, s=-1, m=QS | MAX)
    V('ADD', 7, 4, 6, m=NQ)
    V('MUL', 2, 6, 5, s=-64, m=QS | ACC)
    V('ADD', 2, 2, s=64, m=QS | NQ)                    # j - 1 - (-1 tied, else 0)
    _solve(a, 2)
    V('ADD', 2, 9, s='zero', m=QS)
    V('ADD', 3, 10, s='zero', m=QS)

    # ---- the lane code x 4 (R7): tied + 2 head + 4 unused
    V('IDX', 9)
    V('ADD', 9, 9, s='nKm1', m=QS | NA)                # nK - 1 - k: < 0 unused
    V('MNX', 9, 9, s=0, m=QS)
    V('MNX', 9, 9, s=-1, m=QS | MAX)                   # -1 unused, else 0
    V('MNX', 8, 5, s=1, m=QS)
    V('ADD', 8, 8, s=1, m=QS | NQ)                     # -1 head (j = 0), else 0
    V('ADD', 6, 6, 8, m=DQ)
    V('ADD', 9, 9, 9)
    V('ADD', 6, 6, 9, m=DQ)
    V('ADD', 6, 6, 6, m=NA | NQ)
    V('ADD', 7, 6, 6)
    # fade = 1 - 0.75 j / (K - 1) (Q15, R6)
    V('MUL', 6, 5, s='fsq', w=6, m=QS)
    V('ADD', 6, 6, s=32768, m=QS | NA)
    # the rods' and bead's films (the planet's colour, at i / (n - 1)): rods 0.45 fade (the head's 0.6), bead 0.6
    V('MUL', 8, 4, s='nst', m=QS)                      # (Q14 x 7)
    V('ADD', 12, 8, 8)
    C('CALL', 'film')
    V('TAB', 12, 7, s=T['RA'], w=2)
    V('MUL', 12, 6, 12, w=15)
    V('TAB', 13, 7, s=T['RB'], w=2)
    V('ADD', 12, 12, 13)
    _weight(a, (9, 10, 11), 12, 14, 15)
    V('OUTS', 0, 14, 14, w=6, m=FMT)
    _weight(a, (9, 10, 11), 13, 14, 15)
    V('OUTS', 0, 14, 14, w=7, m=FMT)
    # the pane's / web's films (a web half a planet further in) x (0.35 + 0.65 fade) -> R4 .. R6
    V('TAB', 12, 7, s=T['CT'], w=2)
    V('MUL', 12, 12, s='nst', m=QS)
    V('ADD', 8, 8, 8)
    V('ADD', 12, 12, 8)
    C('CALL', 'film')
    V('MUL', 12, 6, s=int(round(0.65 * 32768)), w=15, m=QS)
    V('ADD', 12, 12, s=int(round(0.35 * 32768)), m=QS)
    V('MUL', 4, 9, 12, w=15)
    V('MUL', 5, 10, 12, w=15)
    V('MUL', 6, 11, 12, w=15)
    C('JMP', 'main')

    # ---- film: R9 .. R11 = the three film bytes at position R12 (x 7, Q15) of the latched palette and blend,
    # interpolated between its eight entries (R13, R14, R15, R4 temporaries)
    a.label('film')
    _film(a, 12, (9, 10, 11), (13, 14, 15, 4))
    C('RET')

    # ---- sel: from the planet index q (R7): M (R8) = D0 + q D1 + C(q, 2) D2 + C(q, 3) D3 (q <= 3), W (R10) =
    # Wb - q Wd (the scalars' jammed top 18 bits x 64: within 3 x 2^-18 turn)
    a.label('sel')
    V('MUL', 11, 7, s=64, m=QS)                        # 64 q
    V('ADD', 12, 7, s=1, m=QS | NQ)
    V('MUL', 12, 12, 11, w=1)                          # 64 C(q, 2)
    V('ADD', 13, 11, s=128, m=QS | NQ)
    V('MNX', 13, 13, s=0, m=QS | MAX)                  # 64 C(q, 3)
    V('MUL', 8, 11, s='D1', m=QS | QH)
    V('MUL', 8, 12, 8, s='D2', m=QS | QH | ACC)
    V('MUL', 8, 13, 8, s='D3', m=QS | QH | ACC)
    V('ADD', 8, 8, s='D0', m=QS)
    V('MUL', 10, 11, s='Wd', m=QS | QH)
    V('ADD', 10, 10, s='Wb', m=QS | NA)
    C('RET')

    # ---- kep: the orientation's sine and cosine (R10, R7) from W (R10); then E from M (R8) by Newton (E = M, then
    # NR rounds of E -= (E - e sin E - M) / (1 - e cos E), turns); x = a (cos E - e), y = a b' sin E (a in R9,
    # virtual px Q3); turned by W; real px Q2 + the sun -> R9, R10
    a.label('kep')
    V('ADD', 11, 10, s='zero', m=QS)
    SI('x', 'zero', -1)
    a.label('kl')
    _sincos(a, 11, 12, 13, 14, 15)
    C('BR', 'kn', s='x', m=GE)
    V('ADD', 10, 12, s='zero', m=QS)
    V('ADD', 7, 13, s='zero', m=QS)
    V('ADD', 11, 8, s='zero', m=QS)
    SI('x', 'zero', NR)
    C('JMP', 'kl')
    a.label('kn')
    C('BR', 'kd', s='x', m=EQ)
    SI('x', 'x', -1)
    V('MUL', 15, 12, s='eT', w=10, m=QS)
    V('ADD', 15, 11, 15, m=NQ)
    V('ADD', 15, 15, 8, m=NQ)
    V('MUL', 13, 13, s='eq', w=15, m=QS)
    V('ADD', 13, 13, s=32768, m=QS | NA)
    V('DIV', 15, 15, 13, w=15)
    V('ADD', 11, 11, 15, m=NQ)
    C('JMP', 'kl')
    a.label('kd')
    V('ADD', 13, 13, s='eq', m=QS | NQ)
    V('MUL', 13, 9, 13, w=15)                          # x
    V('MUL', 12, 12, s='bq', w=15, m=QS)
    V('MUL', 12, 9, 12, w=15)                          # y
    V('MUL', 9, 13, 7, w=15)
    V('MUL', 8, 12, 10, w=15)
    V('ADD', 9, 9, 8, m=NQ)                            # X = x cos w - y sin w
    V('MUL', 8, 13, 10, w=15)
    V('MUL', 10, 12, 7, w=15)
    V('ADD', 10, 10, 8)                                # Y = x sin w + y cos w
    V('MUL', 9, 9, s='vx', w=11, m=QS)
    V('ADD', 9, 9, s='sunx', m=QS)
    V('MUL', 10, 10, s='vy', w=11, m=QS)
    V('ADD', 10, 10, s='suny', m=QS)
    C('RET')
    return a


def _solve(a, j):
    """One planet position per lane from the planet index in R7 and the position (x 64) in register j: the select,
    j's offset back along the orbit, a (linear in the planet), Kepler and the turn -> R9, R10."""
    a.C('CALL', 'sel')
    a.V('MUL', 14, j, s='step', m=QS | QH)             # j x span / (K - 1)
    a.V('ADD', 8, 8, 14, m=NQ)
    a.V('MUL', 9, 7, s='da', m=QS)
    a.V('ADD', 9, 9, s='a0', m=QS | NA)
    a.C('CALL', 'kep')


def _interp(a, x, name, out):
    """out = the table at x / 2048, linearly interpolated (x >= 0; x, y, z destroyed)."""
    a.S('TAB', out, x, s=UT[name], w=11)
    a.SI('z', x, 2048)
    a.S('TAB', 'z', 'z', s=UT[name], w=11)
    a.S('ADD', 'z', 'z', s=out, m=QS | NQ)
    a.SI('y', x, -1024)
    a.SM('y', 'y', 1 / 2048.0, w=11)                  # x >> 11
    a.S('MUL', x, 'y', s=-32768, w=4, m=QS | ACC)     # x - 2048 (x >> 11)
    a.S('MUL', out, 'z', s=x, w=11, m=QS | ACC)


def _sincos(a, X, S_, C_, D, T_):
    """S_, C_ = sin, cos of X (turns Q24): the table's mid-cell values corrected by the offset d into the cell
    (Q15: sin + d cos, cos - d sin)."""
    a.V('ADD', D, X, s=8192, m=QS)
    a.V('MUL', D, D, s=1024, m=QS)                    # the offset (14 bits, wrapped) x 2^10
    a.V('MUL', D, D, s=25, w=15, m=QS | AH)           # d in radians (Q15): 16 d' x 25 / 2^15 ~ d' pi / 256
    a.V('SIN', S_, X)
    a.V('SIN', C_, X, m=COS)
    a.V('MUL', T_, D, C_, w=15)
    a.V('MUL', D, D, S_, w=15)
    a.V('ADD', S_, S_, T_)
    a.V('ADD', C_, C_, D, m=NQ)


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
    keys = ['PX4', 'PY4', 'FRX', 'FRY', 'FBX', 'FBY', 'TBX', 'TBY', 'A7', 'A9', 'K16', 'VXQ', 'VYQ']
    parts = ["-- Generated by apsis.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package apsis_pkg is",
             vhd_table("C_AP_UMEM", 512, 32, umem), vhd_table("C_AP_CRAM", 512, 16, CRAM),
             int_table("C_AP_TF", TF_US, 0, 65535), int_table("C_AP_TCLASS", TCLASS, 0, 7)]
    for k in keys:
        parts.append(int_table("C_AP_" + k, [cc[c][k] for c in range(7)] + [0], -(1 << 23), (1 << 23) - 1))
    parts.append("    constant C_AP_WPIN_GEL : integer := %d;\n    constant C_AP_WPIN_LIGHT : integer := %d;" % tuple(WPIN))
    parts += [exp_table(), "end package apsis_pkg;", ""]
    with open(os.path.join(HERE, "apsis_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


def exp_table():
    """Transmittance 1023 x 10^(-2 i / 128) for density 2 i units (256 entries x 10 bits)."""
    vals = [int(round(1023 * 10 ** (-2.0 * i / DU))) for i in range(256)]
    return vhd_table("C_AP_EXP", 256, 10, vals)


if __name__ == "__main__":
    main()
