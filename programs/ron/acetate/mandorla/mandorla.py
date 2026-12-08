#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
MANDORLA v0.1.0 (Acetate) - build hook.  Writes mandorla_pkg.vhd next to this file (pure python, run by the builder
with the system python3).  The integer model (.acetate_work/rb_mandorla/imodel.py) imports this file for its tables,
so the model and the RTL share them.

Tables
  C_MD_SQRT  256 x 16  sqrt of a normalised m in [2^14, 2^16): index m >> 8 (64 .. 255): T = 16 sqrt(256 i) in bits
                       15:4 (Q4), the slope to the next entry minus 8 (Q4 per 256 of m) in bits 3:0
  C_MD_PAL   256 x 16  films: address Light & set (2 bits) & position (5 bits); 4-bit densities R 3:0, G 7:4, B 11:8
                       (64 a decade; Gel: the film's base density 0.32; Light: half scale)
  C_MD_EXP   256 x 10  1023 x 10^(-i / 64) (Gel transmittance; Light = 1023 - it)
  C_MD_OSC   64 x 8    the Osc wave: 127 sin(2 pi i / 64)
  C_MD_SEQ   1024 x 16 the field engine's memory: tables, constants, variables, program (see Asm / Engine)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

DU = 64.0                       # density units a decade (cells: 8 bits a channel, mod 256)
DENS = 0.32                     # a film's base density (the prototype's)
PALS = [   # K4 Colour: films from the centre to the rim (transmissions over the light table)
    [(0.0, (1.00, 0.80, 0.30)), (0.2, (0.98, 0.46, 0.34)), (0.4, (0.88, 0.34, 0.62)),
     (0.6, (0.58, 0.42, 0.94)), (0.8, (0.32, 0.62, 0.96)), (1.0, (0.36, 0.86, 0.66))],           # Jewel
    [(0.0, (1.00, 0.86, 0.36)), (0.25, (1.00, 0.62, 0.34)), (0.5, (0.96, 0.44, 0.58)),
     (0.75, (0.66, 0.48, 0.94)), (1.0, (0.38, 0.64, 0.98))],                                      # Dusk
    [(0.0, (1.00, 0.94, 0.52)), (0.3, (1.00, 0.72, 0.60)), (0.6, (0.98, 0.52, 0.72)),
     (1.0, (0.80, 0.46, 0.90))],                                                                  # Lotus
    [(0.0, (0.86, 1.00, 0.64)), (0.3, (0.50, 0.94, 0.80)), (0.6, (0.36, 0.74, 0.98)),
     (1.0, (0.52, 0.46, 0.96))],                                                                  # Lagoon
]
NPOS = 32


def pal_rgb(p, t):
    st = PALS[p]
    t = min(max(t, 0.0), 1.0)
    for (t0, c0), (t1, c1) in zip(st, st[1:]):
        if t <= t1 + 1e-9:
            f = (t - t0) / (t1 - t0)
            return tuple(a + (b - a) * f for a, b in zip(c0, c1))
    return st[-1][1]


def sqrt_table():
    out = []
    for i in range(256):
        if i < 64:
            out.append(0)
            continue
        t0 = 16.0 * math.sqrt(256.0 * i)
        t1 = 16.0 * math.sqrt(256.0 * (i + 1))
        T = int(round(t0))
        D = int(round(t1)) - T
        assert 8 <= D <= 16 and T < 4096, (i, T, D)
        out.append((T << 4) | (D - 8))
    return out


def pal_table():
    out = []
    for light in range(2):
        for p in range(4):
            for i in range(NPOS):
                c = pal_rgb(p, i / (NPOS - 1.0))
                if light:
                    g = [v ** 2.2 for v in c]
                    m = max(g)
                    vals = [min(15, int(round(v / m * DENS / math.log(10) * DU))) for v in g]
                else:
                    vals = [min(15, int(round(-math.log10(min(max(v, 0.03), 1.0)) * DENS * DU))) for v in c]
                out.append(vals[0] | (vals[1] << 4) | (vals[2] << 8))
    return out


def exp_table():
    return [int(round(1023 * 10 ** (-i / DU))) for i in range(256)]


def osc_table():
    return [int(round(127 * math.sin(2 * math.pi * i / 64))) for i in range(64)]


def sin_table():
    return [int(round(32767 * math.sin(math.pi / 2 * i / 64))) for i in range(65)]


SQRT = sqrt_table()
PAL = pal_table()
EXP = exp_table()
OSC = osc_table()
SIN = sin_table()


# ------------------------------------------------------------------------------------------------ the field
COUNTS = [3, 4, 5, 6, 7, 8, 10, 12]
FIELD_HZ = [59.94, 50.0, 59.94, 24.0, 59.94, 50.0, 59.94, 30.0, 50.0, 23.976, 60.0, 25.0, 50.0, 29.97, 60.0, 60.0]
TCLASS = [3, 1, 1, 0, 5, 2, 2, 0, 4, 0, 1, 0, 6, 0, 2, 0]   # 0 1080p 1 1080i 2 720p 3 480i 4 576i 5 480p 6 576p
CLS_KX = [0, 0, 1, 2, 2, 2, 2]                   # px a vpx: 1, 2/3, 1/2
CLS_DY = [16, 32, 24, 72, 60, 36, 30]            # vpx a field line, Q4
CLS_Y0 = [8, 16, 12, 36, 30, 18, 15]
CLS_AL = [3, 2, 2, 1, 1, 1, 1]                   # camera column one-pole: 1 / 2^al a line
CLS_LINES = [1080, 540, 720, 240, 288, 480, 576]
CLS_COLS = [60, 60, 40, 45, 45, 45, 45]          # camera columns (32 px; SD 16 px)
TF = [int(round(65536.0 / f)) for f in FIELD_HZ]          # the field period, Q16 s
OSTEP = [int(round(65536.0 / f * 0.08 * 64 * 256 / 65536.0)) for f in FIELD_HZ]  # Osc phase a field, Q8 (0.08 Hz)
HOLD = 11796                                     # 0.18 of a half step, Q16
EASEK = 79922                                    # 65536 / (1 - 0.18)
S_TAB = [int(round(530.0 / (K + 1) * 128)) for K in range(3, 8)]          # disc spacing, vpx Q7
RCAP = [(s * 563) >> 11 for s in S_TAB]                                    # 2.2 s, Q4
FPA_M = [int(round(1024.0 / (K + 0.5))) for K in range(3, 8)]              # film position a ring, Q10
FPA_F = [int(round(1024.0 / (1100.0 / (530.0 / (K + 1)) + 0.5))) for K in range(3, 8)]
FPB_M = [(v * 154) >> 8 for v in FPA_M]                                    # 0.6 of a ring
FPB_F = [(v * 154) >> 8 for v in FPA_F]
EK = [[int(round(256 * min(2.0 * k / K - 1.0, 1.0))) for k in range(8)] for K in range(3, 8)]
E2 = [int(round(4096 * 2 ** ((i - 16) / 16.0))) for i in range(34)]
HDIAG = [int(round(16 * math.hypot(960, 540))), int(round(16 * math.hypot(720, 540)))]   # Q4 vpx
INV = [[int(round(2 ** 20 / (S_TAB[K - 3] / 8.0 * math.cos(math.pi / c)))) for K in range(3, 8)] for c in COUNTS]
INV2C = [int(round(2 ** 20 / (2.0 * c))) for c in COUNTS]                  # a half step, Q20 turns
SDKN = [63, 63, 63, 63, 63, 63, 63, 63]          # Field's ring limit at SD (none: K1 is capped instead)
SDCAP = [4, 5, 6, 7, 6, 5, 4, 3]                 # K1's ring limit at SD (858-clock lines, walkclk.py)
HDCAP = [7, 7, 7, 7, 7, 7, 7, 6]                 # K1's ring limit at 720p (1650-clock lines)
GEL_TINT = [1, 1, 3]                             # the light table's tint (0.97 0.95 0.90)
INK_YUV = [112, 515, 520]
MEANK = [int(round(2 ** 24 / (CLS_COLS[c] * CLS_LINES[c]))) for c in range(7)]
BLOOM = [(0, 307), (256, 512), (666, 1024), (1023, 1587)]                  # P12 -> radius / spacing, Q10


# ------------------------------------------------------------------------------------------------ the field engine
# A microcoded accumulator machine (mandorla.vhd [S]): one 1024 x 16 block RAM holds its tables, constants,
# variables and program.  ACC is 34-bit signed.  Instruction: op 15:12, flag A 11, flag B 10, address 9:0.
#   LD a    ACC = M[a (+X if A)] (zero-extended if B, else sign-extended)
#   ADD/SUB/MUL a   ACC op= M[...] (same operand rules; MUL keeps the low 34 bits)
#   AND a   ACC &= M[...] (zero-extended)          MIN a   ACC = min(ACC, M[a]) (A: max; B: zero-extended)
#   STA a   M[a (+X)] = ACC[15:0]                   LDX a   X = M[a] (A: X = ACC) [9:0]
#   SHR n / SHL n   arithmetic shifts               NEG     ACC = -ACC
#   IN p    ACC = port p (zero-extended)            OUT p   port p = ACC
#   BR a    A B: 00 always, 01 ACC < 0, 10 ACC = 0, 11 ACC /= 0      HALT   wait for the next field (PC = PROG)
OPS = dict(LD=0, ADD=1, SUB=2, MUL=3, AND=4, MIN=5, STA=6, LDX=7, SHR=8, SHL=9, NEG=10, IN=11, OUT=12, BR=13, HALT=14)
P_IK, P_IC, P_C, P_K5, P_P12, P_K2, P_HW, P_SD, P_FLD, P_KXC, P_MSUM, P_TID, P_CLS = range(13)
O_RTAB, O_RY, O_HX, O_KN, O_FPA, O_FPB, O_GB, O_MEAN, O_OST, O_GEO, O_GADDR, O_DONE = range(12)
A_SIN, A_E2, A_EK, A_CB = 0, 66, 100, 140
A_STAB, A_RCAP, A_FPAM, A_FPAF, A_FPBM, A_FPBF = 266, 271, 276, 281, 286, 291
A_INV, A_HS, A_HDIAG, A_TF, A_OSTEP, A_MEANK, A_CBB, A_SDKN, A_POOL = 296, 360, 368, 370, 386, 402, 409, 417, 425
MASK34 = (1 << 34) - 1


def sx34(v):
    v &= MASK34
    return v - (1 << 34) if v >> 33 else v


class Asm:
    def __init__(self):
        self.code, self.labels, self.fix = [], {}, []
        self.pool, self.vars = {}, {}
        self.mem = [0] * 1024

    def K(self, v):
        v &= 0xFFFF
        if v not in self.pool:
            self.pool[v] = None
        return ("K", v)

    def V(self, n):
        self.vars.setdefault(n, None)
        return ("V", n)

    def L(self, n):
        self.labels[n] = len(self.code)

    def __call__(self, op, a=0, fa=0, fb=0):
        self.code.append([op, a, fa, fb])

    def build(self):
        addr = A_POOL
        for v in self.pool:
            self.pool[v] = addr; self.mem[addr] = v; addr += 1
        for n in self.vars:
            self.vars[n] = addr; addr += 1
        self.prog = addr
        assert addr + len(self.code) <= 1024, (addr, len(self.code))
        for i, (op, a, fa, fb) in enumerate(self.code):
            if isinstance(a, tuple):
                a = self.pool[a[1]] if a[0] == "K" else self.vars[a[1]]
            elif isinstance(a, str):
                a = self.prog + self.labels[a]
            self.mem[self.prog + i] = (OPS[op] << 12) | (fa << 11) | (fb << 10) | (a & 1023)
        return self.mem


def program():
    m = Asm()
    K, V, L = m.K, m.V, m.L
    ZERO, ONE = K(0), K(1)
    # ---- the turn: d = K5 - 512, |d| > 16: rate = 3932 + 61604 t^2, t = (|d| - 16) 132; du = rate x TF
    m("IN", P_K5); m("SUB", K(512)); m("STA", V("d")); m("BR", "dn", 0, 1)
    m("LD", ONE); m("STA", V("dir")); m("LD", V("d")); m("BR", "ad")
    L("dn"); m("LD", ZERO); m("STA", V("dir")); m("LD", V("d")); m("NEG")
    L("ad"); m("SUB", K(17)); m("BR", "dead", 0, 1)
    m("ADD", ONE); m("MUL", K(132), 0, 1); m("STA", V("t")); m("MUL", V("t"), 0, 1); m("SHR", 16)
    m("MUL", K(61604), 0, 1); m("SHR", 16); m("ADD", K(3932), 0, 1); m("STA", V("rate"))
    m("IN", P_TID); m("LDX", 0, 1); m("LD", V("rate"), 0, 1); m("MUL", A_TF, 1, 1); m("SHR", 16); m("STA", V("du"))
    m("BR", "step")
    L("dead"); m("LD", V("uf"), 0, 1); m("SUB", K(HOLD), 0, 1); m("BR", "hold", 0, 1)
    m("IN", P_TID); m("LDX", 0, 1); m("LD", A_TF, 1, 1); m("SHR", 2); m("STA", V("du")); m("BR", "step")
    L("hold"); m("LD", ZERO); m("STA", V("du"))
    L("step"); m("IN", P_C); m("SHL", 1); m("STA", V("c2"))
    m("LD", V("dir")); m("BR", "back", 1, 0)
    m("LD", V("uf"), 0, 1); m("ADD", V("du"), 0, 1); m("STA", V("uf")); m("SHR", 16); m("BR", "ease", 1, 0)
    m("LD", V("n")); m("ADD", ONE); m("STA", V("n")); m("BR", "ease")
    L("back"); m("LD", V("uf"), 0, 1); m("SUB", V("du"), 0, 1); m("STA", V("uf")); m("BR", "ease", 1, 0)
    m("BR", "ease", 0, 1)
    m("LD", V("n")); m("SUB", ONE); m("STA", V("n")); m("BR", "ease", 0, 1)
    m("LD", V("c2")); m("SUB", ONE); m("STA", V("n"))
    L("ease"); m("LD", V("n")); m("SUB", V("c2")); m("BR", "e1", 0, 1); m("LD", ZERO); m("STA", V("n"))
    # ---- the ease: x = (u - HOLD) / (1 - HOLD) (Q15); e = smootherstep (Q16)
    L("e1"); m("LD", V("uf"), 0, 1); m("SUB", K(HOLD), 0, 1); m("BR", "ez", 0, 1)
    m("MUL", K(39961), 0, 1); m("SHR", 16); m("MIN", K(32767)); m("STA", V("x"))
    m("MUL", V("x")); m("SHR", 15); m("STA", V("x2")); m("MUL", V("x")); m("SHR", 15); m("STA", V("x3"))
    m("LD", V("x2")); m("SHR", 3); m("MUL", K(6)); m("STA", V("p6"))
    m("LD", V("x")); m("SHR", 3); m("MUL", K(15)); m("NEG"); m("ADD", V("p6")); m("ADD", K(40960), 0, 1)
    m("STA", V("poly")); m("LD", V("x3")); m("MUL", V("poly"), 0, 1); m("SHR", 11); m("MIN", K(65535), 0, 1)
    m("BR", "eset")
    L("ez"); m("LD", ZERO)
    L("eset"); m("STA", V("e"))
    # ---- theta = n HS + e HS / 65536 (Q16 turns)
    m("IN", P_IC); m("LDX", 0, 1); m("LD", V("e"), 0, 1); m("MUL", A_HS, 1, 1); m("SHR", 16); m("STA", V("th"))
    m("LD", V("n")); m("MUL", A_HS, 1, 1); m("ADD", V("th"), 0, 1); m("STA", V("th"))
    # ---- sin, cos of theta (quarter table, interpolated)
    for nm, off in (("sn", 0), ("cs", 16384)):
        m("LD", V("th"), 0, 1)
        if off:
            m("ADD", K(off), 0, 1)
        m("STA", V("sa")); m("AND", K(16383)); m("STA", V("sx"))
        m("LD", V("sa"), 0, 1); m("AND", K(16384)); m("BR", nm + "1", 1, 0)
        m("LD", K(16384), 0, 1); m("SUB", V("sx"), 0, 1); m("STA", V("sx"))
        L(nm + "1"); m("LD", V("sx"), 0, 1); m("SHR", 8); m("LDX", 0, 1); m("LD", V("sx"), 0, 1); m("AND", K(255))
        m("STA", V("sf")); m("LD", A_SIN + 1, 1, 1); m("SUB", A_SIN, 1, 1); m("MUL", V("sf"), 0, 1); m("SHR", 8)
        m("ADD", A_SIN, 1, 1); m("STA", V(nm)); m("LD", V("sa"), 0, 1); m("AND", K(32768), 0, 1)
        m("BR", nm + "2", 1, 0); m("LD", V(nm)); m("NEG"); m("STA", V(nm))
        L(nm + "2")
    # ---- the spacing s and sx = s px a vpx; A = sx cos, B = sx sin, A' = s cos, B' = s sin (Q7)
    m("IN", P_IK); m("LDX", 0, 1); m("LD", A_STAB, 1, 1); m("STA", V("s"))
    m("IN", P_KXC); m("BR", "kx0", 1, 0); m("SUB", ONE); m("BR", "kx1", 1, 0)
    m("LD", V("s"), 0, 1); m("SHR", 1); m("BR", "kxd")
    L("kx1"); m("LD", V("s"), 0, 1); m("MUL", K(171)); m("SHR", 8); m("BR", "kxd")
    L("kx0"); m("LD", V("s"), 0, 1)
    L("kxd"); m("STA", V("sxs"))
    for dst, a, b in (("pa", "sxs", "cs"), ("pb", "sxs", "sn"), ("pa2", "s", "cs"), ("pb2", "s", "sn")):
        m("LD", V(a), 0, 1); m("MUL", V(b)); m("SHR", 15); m("STA", V(dst))
    # ---- the corners q = 0 .. c (q mod c from the per-count table), 8 geometry words for corner q - 1
    m("IN", P_IC); m("LDX", 0, 1); m("LD", A_CBB, 1, 1); m("STA", V("cb0"))
    m("LD", ZERO); m("STA", V("q")); m("STA", V("qm"))
    L("cq"); m("LD", V("qm")); m("SHL", 1); m("ADD", V("cb0")); m("LDX", 0, 1)
    m("LD", A_CB, 1); m("MUL", V("pa")); m("SHR", 15); m("STA", V("p1"))
    m("LD", A_CB + 1, 1); m("MUL", V("pb")); m("SHR", 15); m("STA", V("p2"))
    m("LD", A_CB + 1, 1); m("MUL", V("pa2")); m("SHR", 15); m("STA", V("p3"))
    m("LD", A_CB, 1); m("MUL", V("pb2")); m("SHR", 15); m("STA", V("p4"))
    m("LD", V("p1")); m("ADD", V("p2")); m("STA", V("vxp"))
    m("LD", V("p1")); m("SUB", V("p2")); m("STA", V("vxm"))
    m("LD", V("p4")); m("SUB", V("p3")); m("STA", V("vyp"))
    m("LD", V("p3")); m("NEG"); m("SUB", V("p4")); m("STA", V("vym"))
    m("LD", V("q")); m("BR", "cn", 1, 0)
    m("SUB", ONE); m("SHL", 2); m("OUT", O_GADDR)
    m("LD", V("oxp")); m("OUT", O_GEO); m("LD", V("oyp")); m("OUT", O_GEO)
    m("LD", V("vxp")); m("SUB", V("oxp")); m("OUT", O_GEO); m("LD", V("vyp")); m("SUB", V("oyp")); m("OUT", O_GEO)
    m("LD", V("q")); m("SUB", ONE); m("SHL", 2); m("ADD", K(64)); m("OUT", O_GADDR)
    m("LD", V("oxm")); m("OUT", O_GEO); m("LD", V("oym")); m("OUT", O_GEO)
    m("LD", V("vxm")); m("SUB", V("oxm")); m("OUT", O_GEO); m("LD", V("vym")); m("SUB", V("oym")); m("OUT", O_GEO)
    L("cn")
    for a in ("xp", "xm", "yp", "ym"):
        m("LD", V("v" + a)); m("STA", V("o" + a))
    m("LD", V("q")); m("ADD", ONE); m("STA", V("q"))
    m("LD", V("qm")); m("ADD", ONE); m("STA", V("qm")); m("IN", P_C); m("SUB", V("qm")); m("BR", "cq1", 0, 1)
    m("BR", "cq2", 1, 1)
    L("cq1"); m("LD", ZERO); m("STA", V("qm"))
    L("cq2"); m("IN", P_C); m("SUB", V("q")); m("BR", "rad", 0, 1)
    m("BR", "cq")
    # ---- the radii: ratio (P12), R = ratio s, r_k = R 2^(T e_k) capped
    # SD lines are 858 clocks: above the default (the Flower of Life, 665) Bloom's travel is compressed to
    # 0.66 at SD, so its top reaches ~900 there (the walker's emit rate); the default picture is unchanged
    L("rad"); m("IN", P_SD); m("BR", "radh", 1, 0); m("IN", P_P12); m("SUB", K(665)); m("BR", "radh", 0, 1)
    m("MUL", K(168)); m("SHR", 8); m("ADD", K(665)); m("BR", "radp")
    L("radh"); m("IN", P_P12)
    L("radp"); m("SUB", K(256)); m("BR", "sg0", 0, 1); m("SUB", K(410)); m("BR", "sg1", 0, 1)
    m("MUL", K(404)); m("SHR", 8); m("ADD", K(1024)); m("BR", "sgd")
    L("sg1"); m("ADD", K(410)); m("MUL", K(320)); m("SHR", 8); m("ADD", K(512)); m("BR", "sgd")
    L("sg0"); m("ADD", K(256)); m("MUL", K(205)); m("SHR", 8); m("ADD", K(307))
    L("sgd"); m("STA", V("rat")); m("MUL", V("s"), 0, 1); m("SHR", 13); m("STA", V("R"))
    m("IN", P_IK); m("LDX", 0, 1); m("LD", A_RCAP, 1, 1); m("STA", V("cap"))
    m("LD", V("rat")); m("SUB", K(1024)); m("BR", "gb16", 0, 1); m("MUL", K(7)); m("SHR", 10); m("NEG")
    m("ADD", K(16)); m("BR", "gbo")
    L("gb16"); m("LD", K(16))
    L("gbo"); m("OUT", O_GB)
    m("IN", P_K2); m("SUB", K(512)); m("STA", V("T"))
    # taper never swells: the large end stays at R, the small end goes to R / 4 (off = 1024 - |T|)
    m("NEG"); m("MIN", V("T"), 1); m("NEG"); m("ADD", K(1024)); m("STA", V("off"))
    m("LD", ZERO); m("STA", V("kk")); m("STA", V("rmax"))
    L("rl"); m("IN", P_IK); m("SHL", 3); m("ADD", V("kk")); m("LDX", 0, 1)
    m("LD", A_EK, 1); m("MUL", V("T")); m("SHR", 8); m("ADD", V("off")); m("MIN", ZERO, 1); m("MIN", K(1024))
    m("STA", V("xi")); m("SHR", 5); m("LDX", 0, 1); m("LD", V("xi")); m("AND", K(31)); m("STA", V("f"))
    m("LD", A_E2 + 1, 1, 1); m("SUB", A_E2, 1, 1); m("MUL", V("f"), 0, 1); m("SHR", 5); m("ADD", A_E2, 1, 1)
    m("MUL", V("R"), 0, 1); m("SHR", 13); m("MIN", V("cap"), 0, 1); m("MIN", K(8191))
    m("OUT", O_RTAB); m("STA", V("rk"))
    m("IN", P_IK); m("ADD", K(3)); m("SUB", V("kk")); m("BR", "rs", 0, 1)
    m("LD", V("rk"), 0, 1); m("MIN", V("rmax"), 1, 1); m("STA", V("rmax"))
    L("rs"); m("LD", V("kk")); m("ADD", ONE); m("STA", V("kk")); m("SUB", K(8)); m("BR", "rl", 1, 1)
    # ---- the band: ry = rmax / 16 + 2 vpx; hx = W / 2 + ry kx + 2 px
    m("LD", V("rmax"), 0, 1); m("SHR", 4); m("ADD", K(2)); m("OUT", O_RY); m("STA", V("ry"))
    m("IN", P_KXC); m("BR", "hx0", 1, 0); m("SUB", ONE); m("BR", "hx1", 1, 0)
    m("LD", V("ry")); m("SHR", 1); m("BR", "hxd")
    L("hx1"); m("LD", V("ry")); m("MUL", K(171)); m("SHR", 8); m("BR", "hxd")
    L("hx0"); m("LD", V("ry"))
    L("hxd"); m("STA", V("rx")); m("IN", P_HW); m("ADD", V("rx")); m("ADD", K(2)); m("OUT", O_HX)
    # ---- the last ring: Field to the corners (SD capped), else K
    m("IN", P_IK); m("ADD", K(3)); m("STA", V("kq"))
    m("IN", P_FLD); m("BR", "kmed", 1, 0)
    m("IN", P_SD); m("LDX", 0, 1); m("LD", V("ry")); m("SHL", 4); m("ADD", A_HDIAG, 1, 1); m("STA", V("hd"))
    m("IN", P_IC); m("SHL", 3); m("STA", V("tx")); m("IN", P_IK); m("ADD", V("tx")); m("LDX", 0, 1)
    m("LD", V("hd"), 0, 1); m("MUL", A_INV, 1, 1); m("SHR", 20); m("ADD", K(2)); m("MIN", V("kq"), 1); m("MIN", K(63))
    m("STA", V("kn")); m("IN", P_SD); m("BR", "kld", 1, 0)
    m("IN", P_IC); m("ADD", K(A_SDKN)); m("LDX", 0, 1); m("LD", 0, 1, 0); m("STA", V("tx"))
    m("LD", V("kn")); m("MIN", V("tx")); m("STA", V("kn")); m("BR", "kld")
    L("kmed"); m("LD", V("kq")); m("STA", V("kn"))
    L("kld"); m("LD", V("kn"))
    L("kout"); m("OUT", O_KN)
    # ---- the films' steps
    m("IN", P_IK); m("LDX", 0, 1); m("IN", P_FLD); m("BR", "fpm", 1, 0)
    m("LD", A_FPAF, 1, 1); m("OUT", O_FPA); m("LD", A_FPBF, 1, 1); m("OUT", O_FPB); m("BR", "fpd")
    L("fpm"); m("LD", A_FPAM, 1, 1); m("OUT", O_FPA); m("LD", A_FPBM, 1, 1); m("OUT", O_FPB)
    # ---- the camera's mean; the Osc clock
    L("fpd"); m("IN", P_CLS); m("LDX", 0, 1); m("IN", P_MSUM); m("MUL", A_MEANK, 1, 1); m("SHR", 16)
    m("MIN", K(255)); m("OUT", O_MEAN)
    m("IN", P_TID); m("LDX", 0, 1); m("LD", V("ost"), 0, 1); m("ADD", A_OSTEP, 1, 1); m("STA", V("ost"))
    m("OUT", O_OST); m("OUT", O_DONE); m("HALT")
    return m


def seq_mem():
    m = program()
    mem = m.build()
    for i in range(65):
        mem[A_SIN + i] = int(round(32767 * math.sin(math.pi / 2 * i / 64)))
    for i in range(34):
        mem[A_E2 + i] = E2[i]
    for K in range(5):
        for k in range(8):
            mem[A_EK + K * 8 + k] = EK[K][k] & 0xFFFF
    a, cbb = A_CB, []
    for c in COUNTS:
        cbb.append(a - A_CB)
        for q in range(c):
            mem[a] = int(round(32767 * math.sin(2 * math.pi * q / c))) & 0xFFFF
            mem[a + 1] = int(round(32767 * math.cos(2 * math.pi * q / c))) & 0xFFFF
            a += 2
    assert a <= A_STAB
    for K in range(5):
        mem[A_STAB + K] = S_TAB[K]; mem[A_RCAP + K] = RCAP[K]
        mem[A_FPAM + K] = FPA_M[K]; mem[A_FPAF + K] = FPA_F[K]; mem[A_FPBM + K] = FPB_M[K]; mem[A_FPBF + K] = FPB_F[K]
    for ic in range(8):
        for K in range(5):
            mem[A_INV + ic * 8 + K] = INV[ic][K]
        mem[A_HS + ic] = int(round(65536.0 / (2 * COUNTS[ic])))
        mem[A_CBB + ic] = cbb[ic]
        mem[A_SDKN + ic] = SDKN[ic]
    mem[A_HDIAG], mem[A_HDIAG + 1] = HDIAG
    for t in range(16):
        mem[A_TF + t] = TF[t]; mem[A_OSTEP + t] = OSTEP[t] * 2
    for c in range(7):
        mem[A_MEANK + c] = MEANK[c]
    assert all(0 <= v < 65536 for v in mem)
    return mem, m


class Engine:
    """Bit-exact emulator of the field engine.  run(ports) -> outputs; the memory (turn state) persists."""

    def __init__(self):
        self.mem, self.asm = seq_mem()
        self.mem = list(self.mem)
        self.clocks = 0

    def ext(self, v, z):
        return v if z else (v - 65536 if v & 0x8000 else v)

    def run(self, ports, max_steps=20000):
        mem, acc, x, pc = self.mem, 0, 0, self.asm.prog
        out = dict(rtab=[], geo={}, gaddr=0)
        clk = 0
        for _ in range(max_steps):
            w = mem[pc]
            op, fa, fb, a = w >> 12, (w >> 11) & 1, (w >> 10) & 1, w & 1023
            pc += 1
            ea = (a + (x if fa and op in (0, 1, 2, 3, 4, 6) else 0)) & 1023
            opnd = op in (0, 1, 2, 3, 4, 5) or (op == 7 and not fa)
            clk += 5 if opnd else 3
            if op == 0:
                acc = self.ext(mem[ea], fb)
            elif op == 1:
                acc = sx34(acc + self.ext(mem[ea], fb))
            elif op == 2:
                acc = sx34(acc - self.ext(mem[ea], fb))
            elif op == 3:
                assert -(1 << 17) < acc < (1 << 17), (pc, acc)
                acc = sx34(acc * self.ext(mem[ea], fb)); clk += 17
            elif op == 4:
                acc = sx34(acc & mem[ea])
            elif op == 5:
                v = self.ext(mem[a], fb)
                acc = max(acc, v) if fa else min(acc, v); clk += 1
            elif op == 6:
                mem[ea] = acc & 0xFFFF
            elif op == 7:
                x = (acc if fa else mem[a]) & 1023
            elif op == 8:
                acc = acc >> (a & 31); clk += (a & 31) // 4 + (a & 3)
            elif op == 9:
                acc = sx34(acc << (a & 31)); clk += (a & 31) // 4 + (a & 3)
            elif op == 10:
                acc = sx34(-acc)
            elif op == 11:
                acc = ports[a & 15]
            elif op == 12:
                p = a & 15
                if p == O_RTAB:
                    out["rtab"].append(acc & 8191)
                elif p == O_GEO:
                    out["geo"][out["gaddr"] & 255] = acc & 0xFFFF; out["gaddr"] += 1
                elif p == O_GADDR:
                    out["gaddr"] = acc & 255
                else:
                    out[p] = acc
            elif op == 13:
                c = (fa << 1) | fb
                if c == 0 or (c == 1 and acc < 0) or (c == 2 and acc == 0) or (c == 3 and acc != 0):
                    pc = a
            elif op == 14:
                self.clocks = clk
                return out
        raise RuntimeError("engine did not halt")


SEQ, ASM = seq_mem()


def vhd_table(name, depth, width, vals):
    lines = ["    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (name.lower(), depth - 1, width - 1),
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


def signed_table(name, vals, width):
    return "    type t_%s is array (0 to %d) of signed(%d downto 0);\n    constant %s : t_%s := (\n        %s\n    );" % (
        name.lower(), len(vals) - 1, width - 1, name, name.lower(),
        ",\n        ".join(", ".join("to_signed(%d, %d)" % (v, width) for v in vals[i:i + 8])
                           for i in range(0, len(vals), 8)))


def extra_parts():
    """Per-field tables (filled in with the sequencer)."""
    return []


def main():
    parts = ["-- Generated by mandorla.py -- DO NOT EDIT.", "library ieee;", "use ieee.std_logic_1164.all;",
             "use ieee.numeric_std.all;", "", "package mandorla_pkg is",
             vhd_table("C_MD_SQRT", 256, 16, SQRT), vhd_table("C_MD_PAL", 256, 16, PAL),
             vhd_table("C_MD_EXP", 256, 10, EXP), signed_table("C_MD_OSC", OSC, 8),
             vhd_table("C_MD_SEQ", 1024, 16, SEQ),
             int_table("C_MD_TCLASS", TCLASS, 0, 7),
             "    constant C_MD_PROG : integer := %d;" % ASM.prog] + extra_parts() + ["end package mandorla_pkg;", ""]
    with open(os.path.join(HERE, "mandorla_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
