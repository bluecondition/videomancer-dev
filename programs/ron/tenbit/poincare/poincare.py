#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
POINCARE v0.1.0 - build hook.  Writes poincare_pkg.vhd next to this file (pure python, run by the builder with
the system python3).  The integer model (.tenbit_work/rb_poincare/imodel.py) imports the same tables, the same
microcode and the same emulator.

The per-field engine is a small microcoded machine (cubist pattern): a 48-bit accumulator ACC with a 24-bit
extension MQ, a 24-bit multiplier register MB, a 256 x 48 register file (block RAM, initialised constants) and a
1024 x 16 microcode ROM.  Instruction = op(15..12) a(11..4) n(3..0).
  0 HLT          stop
  1 LDA a[,x]    ACC <- RF[a']                       a' = a + 8 class when n(3) = 1 (timing-class tables)
  2 ADD a[,x]    ACC <- ACC + RF[a']
  3 SUB a[,x]    ACC <- ACC - RF[a']
  4 STA a        RF[a] <- ACC
  5 LDB a[,x]    MB <- RF[a'](23..0)
  6 MUL a[,x]    {ACC, MQ} <- RF[a'] x MB            (signed 48 x unsigned 24, exact; ACC = product >> 24)
  7 SHL n        {ACC, MQ} <- {ACC, MQ} << (n + 1)       (MQ is cleared by every other op that writes ACC)
  8 SAR n        ACC <- ACC >> (n + 1) (arithmetic)
  9 SLV a        {ACC, MQ} <- {ACC, MQ} << (RF[a] & 15)
  10 SETC        comp <- ACC(1..0)     (n(2) = 1 on LDA/ADD/SUB/STA/LDB/MUL: a' = a + 16 comp)
  11 INP a       ACC <- input a (zero-extended)
  12 (unused)
  13 JMP a,n     if cond(n(1..0)) then PC <- n(3..2) & a   (0 always, 1 S7 = half-plane, 2 ACC < 0, 3 no zone yet)
  14 (unused)
  15 (unused)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
S3 = math.sqrt(3.0)

# ------------------------------------------------------------------ colours (hardware convention U = Cr, V = Cb)
def rgb_to_hw10f(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def prescale(yuv):
    """luma pre-scaled 16/13 for the shell's 13/16 output scale, capped at 940"""
    y, u, v = yuv
    y2 = 64 + (y - 64) * 16.0 / 13.0
    return (int(round(min(940, max(64, y2)))), int(round(min(1023, max(0, u)))), int(round(min(1023, max(0, v)))))


def hw(rgb):
    return prescale(rgb_to_hw10f(rgb))


WOOD_PAPER = (240, 222, 180)
WOOD_INK = (16, 14, 24)
WOOD_RED = (168, 38, 26)
WOOD_BLUE = (30, 52, 104)
WOOD_GOLD = (196, 150, 52)
AUR_GROUND = (4, 5, 14)
AUR_FILL = [(30, 40, 120), (120, 30, 110), (10, 90, 100)]       # parity-1 fills: O, M, P tiles
AUR_FILL0 = [(8, 8, 26), (18, 6, 22), (4, 16, 20)]              # parity-0 fills
GLOW_W = (255, 246, 224)
GLOW_A = (210, 240, 255)
MEAN_W = (0.55 * WOOD_PAPER[0] + 0.25 * WOOD_RED[0] + 0.2 * WOOD_INK[0],
          0.55 * WOOD_PAPER[1] + 0.25 * WOOD_RED[1] + 0.2 * WOOD_INK[1],
          0.55 * WOOD_PAPER[2] + 0.25 * WOOD_RED[2] + 0.2 * WOOD_INK[2])
MEAN_A = (40, 34, 80)
HALO_DARK = (2, 3, 8)


def hue_rgb(h):
    """the Aurora hue wheel, h in turns"""
    out = []
    for ph in (0.0, 0.33, 0.67):
        c = 0.5 + 0.5 * math.cos(2 * math.pi * (h - ph))
        out.append((0.12 + 0.88 * c ** 1.3) * 255 * 0.95)
    return tuple(out)


def fills():
    """16 fill colours: index = palette(1) region(2: 0 O, 1 M, 2 P, 3 = ground) parity(1)
    Woodcut: parity 1 -> red (O) / gold (M) / blue (P), parity 0 -> paper, ground paper.
    Aurora:  parity 1 -> AUR_FILL, parity 0 -> AUR_FILL0, ground AUR_GROUND."""
    out = []
    for pal in (0, 1):
        for reg in range(4):
            for par in (0, 1):
                if pal == 0:
                    c = WOOD_PAPER if (par == 0 or reg == 3) else (WOOD_RED, WOOD_GOLD, WOOD_BLUE)[reg]
                else:
                    c = AUR_GROUND if reg == 3 else (AUR_FILL if par else AUR_FILL0)[reg]
                out.append(hw(c))
    return out


def hue_rom():
    """256 Aurora line colours by hue phase"""
    return [hw(hue_rgb(i / 256.0)) for i in range(256)]


# rim: fade (to the mean) and glow by |w| (px); index = min(255, |w| px * 2); 3 banks: Woodcut, Aurora, Halo
def smoothstep(e0, e1, x):
    t = min(1.0, max(0.0, (x - e0) / (e1 - e0)))
    return t * t * (3 - 2 * t)


def rim_rom():
    """256 words: bank(2 bits: 0 Woodcut, 1 Aurora, 2 Halo-Woodcut, 3 Halo-Aurora) x 64 |w| buckets (|w| px / 2,
    bucket 63 = 126 px and beyond).  Word = k1(4, the weight kept of the picture, 0..15 /16 -> 16 = 1 is coded 15)
    and the added colour K2 = mean a (1-g) + glow g as 8-bit Y, U, V (10-bit >> 2).  C' = C k1 / 16 + K2."""
    out = []
    for bank in range(4):
        pal = bank & 1
        halo = bank >> 1
        mean = MEAN_A if pal else MEAN_W
        glow = GLOW_A if pal else GLOW_W
        for j in range(64):
            aw = j * 2.0 + 1.0
            if halo:
                g = math.exp(-aw / 45.0) * 0.9
                k1 = 0.0
                col = tuple(HALO_DARK[i] * (1 - g) + glow[i] * g for i in range(3))
            else:
                f = smoothstep(5.0, 11.0, aw)
                g = math.exp(-aw / 10.0) * 0.8
                k1 = f * (1 - g)
                col = tuple(mean[i] * (1 - f) * (1 - g) + glow[i] * g for i in range(3))
            k1q = min(15, int(round(k1 * 16)))
            y, u, v = rgb_to_hw10f(col)
            # K2 is added to C k1/16 where C is a 10-bit colour: K2 = col - 64 (1 - k1) for Y, - 512 (1 - k1) for U, V
            k1e = k1q / 16.0
            y2 = 64 + (y - 64) * 16.0 / 13.0
            ky = y2 - 64 * k1e
            ku = u - 512 * k1e
            kv = v - 512 * k1e
            q = lambda z: max(0, min(255, int(round(z / 4.0))))
            out.append((k1q << 24) | (q(ky) << 16) | (q(ku) << 8) | q(kv))
    return out


# ------------------------------------------------------------------ timing classes
# class: 0 1080p, 1 1080i, 2 720p, 3 480i, 4 480p, 5 576i, 6 576p   (du, dv in virtual px; W virtual width)
CLASSES = [(1.0, 1.0, 1920), (1.0, 2.0, 1920), (1.5, 1.5, 1920), (2.0, 4.5, 1440), (2.0, 2.25, 1440),
           (2.0, 3.75, 1440), (2.0, 1.875, 1440)]


def tid_class(tid):
    if tid == 0:
        return 3
    if tid == 4:
        return 4
    if tid == 8:
        return 5
    if tid == 12:
        return 6
    if tid in (5, 6, 14):
        return 2
    if tid in (1, 2, 10):
        return 1
    return 0


# ------------------------------------------------------------------ register file map
# 0x00..0x3F variables, 0x40..0x6F constants, 0x80 + 16 c timing-class tables (c = 0..6), 0xF0.. ports scratch
RF = {}
_n = [0]


def var(name):
    RF[name] = _n[0]
    _n[0] += 1
    return RF[name]


# per-component blocks (16 words at 16 c, c = 0 X', 1 T', 2 Y', 3 W): lift coefficients and DDA values
COMP = ['M0', 'M1', 'M2', 'M3', 'CU', 'CV', 'TSEED', 'TE', 'TEV2', 'TD0', 'TA2', 'SEED', 'E', 'EV2', 'D0', 'A2']
for c in range(4):
    for i, k in enumerate(COMP):
        RF[f'{k}{c}'] = 16 * c + i
for i, k in enumerate(COMP):
    RF['@' + k] = i                    # component-indexed (base) addresses
_n[0] = 0x40
for nm in ('LFOD', 'LFOS', 'LFOH', 'CH', 'SH', 'CO', 'SI', 'R', 'RI', 'T0', 'T1', 'T2', 'T3', 'Y', 'NI', 'NJ',
           'Q1', 'Q2', 'EB', 'ENB', 'HS', 'S', 'H', 'X', 'X2', 'ZERO', 'U', 'V', 'TH', 'CHS', 'SHS',
           'CNT', 'PH1', 'POA', 'POB', 'POC', 'PCA', 'PCB', 'PHUE', 'LH1', 'LOA', 'LOB', 'LOC', 'LCA', 'LCB', 'LHUE', 'HQ'):
    var(nm)
assert _n[0] <= 0x70
VAR_END = _n[0]
CONST = {}


def const(name, val):
    """integer constants in the register file"""
    assert name not in RF, name
    i = len(CONST)
    n1 = 0x80 - VAR_END
    a = VAR_END + i if i < n1 else 0xB8 + (i - n1)
    assert a < 0x100
    CONST[name] = (a, int(val))
    RF[name] = a
    return a


# timing-class table layout (16 words per class): the multiplier constants, each pre-scaled by 2^k (common per row)
CT = ['DU2', 'U2', 'U0', 'V0', 'DV', 'V2', 'DV2', 'DU']
CT_SCALE = {}


def class_rows():
    """per-class exact values (rationals as floats with exact binary fractions) of the DDA multiplier constants"""
    rows = []
    for (du, dv, Wv) in CLASSES:
        u0 = -Wv / 2.0 + du / 2.0
        v0 = -540.0 + dv / 2.0
        rows.append(dict(DU2=2 * du * du, U2=-(2 * u0 * du + du * du), U0=-u0, V0=-v0, DV=dv,
                         V2=-(2 * v0 * dv + dv * dv), DV2=2 * dv * dv, DU=du))
    return rows


def class_table():
    rows = class_rows()
    tab = {}
    for key in CT:
        mx = max(abs(r[key]) for r in rows)
        if mx == 0:
            k = 0
        else:
            k = 0
            while mx * 2 ** (k + 1) < 2 ** 24 and k < 30:
                k += 1
        # every value must be an exact integer at the scale
        for r in rows:
            v = r[key] * 2 ** k
            assert abs(v - round(v)) < 1e-9, (key, r[key], k)
        CT_SCALE[key] = k
        tab[key] = [int(round(r[key] * 2 ** k)) for r in rows]
    return tab


CLASS_TAB = class_table()


def ct_addr(key):
    return 0x80 + CT.index(key)


# ------------------------------------------------------------------ data ROM
def drom():
    out = []
    for i in range(256):
        out.append(int(round(2 ** (i / 256.0) * 2 ** 15)) & 0xFFFF)
    for i in range(256):
        out.append(min(65535, int(round(math.sin(math.pi / 2 * i / 256.0) * 65535))))
    return out


DROM = drom()

# ------------------------------------------------------------------ assembler
OPS = dict(HLT=0, LDA=1, ADD=2, SUB=3, STA=4, LDB=5, MUL=6, SHL=7, SAR=8, SLV=9, SETC=10, INP=11, JMP=13)
# inputs
IN_K = dict(G2=1, G3=2, G4=3, G5=4, G6=5, GP=6, SW=7, MODE=8, TID=9)
# output ports
PORT = dict(CA=0, CB=1, H1=2, H2=3, H3=4, HUE=5, FADE=6)


def jmpword(t, cond):
    return (OPS['JMP'] << 12) | ((t & 255) << 4) | (((t >> 8) & 3) << 2) | cond


class Asm:
    def __init__(self):
        self.code = []
        self.labels = {}
        self.fix = []

    def label(self, nm):
        self.labels[nm] = len(self.code)

    def op(self, nm, a=0, n=0, x=False):
        if isinstance(a, str):
            if a.startswith('@'):
                n |= 4
            a = RF[a]
        if x:
            n |= 8
        assert 0 <= a < 256 and 0 <= n < 16
        self.code.append((OPS[nm] << 12) | (a << 4) | n)

    def jmp(self, lab, cond=0):
        self.fix.append((len(self.code), lab, cond))
        self.code.append(0)

    def done(self):
        for pc, lab, cond in self.fix:
            t = self.labels[lab]
            assert t < 1024
            self.code[pc] = jmpword(t, cond)
        return self.code

    # macros
    def shl(self, k):
        while k > 0:
            s = min(16, k)
            self.op('SHL', 0, s - 1)
            k -= s

    def sar(self, k):
        while k > 0:
            s = min(16, k)
            self.op('SAR', 0, s - 1)
            k -= s


# ------------------------------------------------------------------ the programs
# Register-file integer formats:
#   EB, ENB, CH, SH, CHS, SHS: Q28;  CO, SI: Q23 (multiplier-safe);  phases: 16-bit turns;  knobs: 10-bit codes
#   R, RH: px * 2^8;  RI, RIH: 2^38 / R_px;  Y (= b log2 e): Q20
#   DDA values: X', T' (components 0, 1): px * 2^32;  Y' (2): px * 2^21;  W (3): px * 2^24
L2E = math.log2(math.e)
P = {}
# Wythoff generator paths (G0, dG) in the triangle (O = (0,0), M = (1,0), P = (1,1)); K5 = s moves G = G0 + s dG
GPATHS = [(1.00, 1.00, 0.00, -0.50),    # Squares: P ({4,6}) -> 6.8.8
          (0.00, 0.00, 0.75, 0.00),     # Hexagons: O ({6,4}) -> 4.12.12
          (0.25, 0.00, 0.50, 0.50),     # Truncated: 4.12.12-ish -> 4.8.12
          (1.00, 0.00, -0.50, 0.50),    # Rectified: M (4.6.4.6) -> 4.4.6.4
          (0.25, 0.25, 0.50, 0.50),     # Rhombitri: along b, 4.4.6.4
          (0.50, 0.15, 0.35, 0.35)]     # Omni: through the interior, 4.8.12
PORTS = ['PH1', 'POA', 'POB', 'POC', 'PCA', 'PCB', 'PHUE']


BMAX = 1.5


def law_b(gp, psd, hp):
    """the travel law (float): b = 1.5 (0.6 p + 0.4 p^2) + 0.2 psin(drift); half-plane: half"""
    p = gp / 1023.0
    b = BMAX * (0.6 * p + 0.4 * p * p) + 0.20 * psd / 32768.0
    return b / 2 if hp else b


def build_program():
    a = Asm()
    C = const
    C('ZERO_C', 0)
    C('ONE', 1)
    C('INC_D', round(65536 / (21 * 60)))      # drift LFO 21 s (at 60 fields/s)
    C('INC_S', round(65536 / (47 * 60)))      # sway LFO 47 s
    C('INC_H', round(65536 / (8 * 60)))       # hue phase 8 s
    C('K15', 32768)
    C('BL06', round(0.6 * BMAX * L2E * 2 ** 20 / 1023 * 2 ** 14))          # x gp >> 24, << 10
    C('BL04', round(0.4 * BMAX * L2E * 2 ** 20 / 1023 ** 2 * 2 ** 24))     # x gp^2 >> 24
    C('BDR', round(0.20 * L2E * 2 ** 20 / 32768 * 2 ** 20))               # psin x BDR >> 24, << 4
    C('YOFS2', 2 << 20)
    C('YOFS3', 3 << 20)
    C('YOFS4', 4 << 20)
    C('C300', 300 * 16)                        # R(px 2^8) = 300 2^e: (2^e Q28 x C300) >> 24
    C('CRI', round(2 ** 34 / 2400))            # RI0 = 2^38 / R_px from 2^(3-e) Q28
    C('RK', round(2.35 * 2 ** 20 / 1023 * 2 ** 14))                         # e Q20 = (RK x g3) >> 24 << 10
    C('THK', round(45.0 / 360 * 65536 / 1023 * 2 ** 16))                  # theta = (THK x g2) >> 24 << 8
    C('SWA', round(5.0 / 360 * 65536 / 32768 * 2 ** 24 / 2 ** 0))          # sway 5 deg x psin/32768
    C('SWB', round(6.0 / 360 * 65536))                                       # 5 deg + a 1 deg floor
    C('Q16K', 16384)
    C('K256', 256)
    C('ISQ3', round(1 / S3 * 2 ** 24))
    C('ISQ3W', round(1 / S3 * 2 ** 28))
    C('THREE28', 3 << 28)
    C('TWO46', 1 << 46)
    C('RHK', round(0.6 * 2 ** 24))
    C('RIHK', round(5.0 / 3.0 * 2 ** 22))      # RIH = RI x 5/3: (RI x RIHK) >> 24 << 2
    C('HSK', round(0.5 / 1023 * 2 ** 24))
    C('HZ8', 260 << 8)
    C('HZ24', 260 << 24)
    C('NEG24', -(1 << 24))
    C('ONE21', 1 << 21)
    C('S5K', round(32768 / 1023 * 2 ** 24))    # cq = s 2^15
    C('HA', round(8.8 * 16))                   # h (px 2^6 = quarter px 2^4): 8.8 + 12 k + 24 k^2 quarter px
    C('HB', round(12 * 16 / 1023 * 2 ** 24))
    C('HC', round(24 * 16 / 1023 ** 2 * 2 ** 24))
    C('K075', round(0.75 * 2 ** 24))
    for m, (g0x, g0y, dgx, dgy) in enumerate(GPATHS):
        for g0, dg, dst in ((g0x, dgx, 'PCA'), (g0y, dgy, 'PCB')):
            C(f'GZ{m}{dst}', round(g0 * 2 ** 15))
            if dg:
                C(f'GD{m}{dst}', round(abs(dg) * 2 ** 24) - (1 if abs(dg) >= 1 else 0))
    C('ONE22', 1 << 22)
    C('FOUR', 4)
    C('SEVEN', 7)
    C('Q15ONE', 32768)
    # the glided knobs (Q3 codes; start at the TOML defaults)
    for nm, dflt in (('KG2', 0), ('KG3', 420), ('KG4', 330), ('KG5', 256), ('KG6', 1023), ('KGP', 0)):
        C(nm, dflt * 8)
    C('K43', round(4 / 3 * 2 ** 23))
    C('K167', round(16 / 7 / 2 * 2 ** 24))
    C('K127', round(12 / 7 / 2 * 2 ** 24))
    for i, c in enumerate([math.log(2) ** k / math.factorial(k) for k in range(6)]):
        C(f'EX{i}', round(c * 2 ** 28))
    C('RADK', round(2 * math.pi * 64 * 2 ** 14))
    C('S1C', round(1.0 * 2 ** 22)); C('S3C', -round(2 ** 22 / 6)); C('S5C', round(2 ** 22 / 120)); C('S7C', -round(2 ** 22 / 5040))
    C('C0C', round(1.0 * 2 ** 22)); C('C2C', -round(2 ** 22 / 2)); C('C4C', round(2 ** 22 / 24)); C('C6C', -round(2 ** 22 / 720))
    C('C8C', round(2 ** 22 / 40320))
    C('LN2K', round(math.log(2) / 256 / 64 * 2 ** 24 * 2 ** 6))

    def psin(ph, dst):
        """dst <- parabolic sine of the 16-bit phase RF[ph], +-32768"""
        a.op('LDA', ph); a.shl(32); a.sar(32); a.op('STA', 'T0')
        lab = f'PS{len(a.code)}'
        a.jmp(lab + 'N', 2)
        a.op('STA', 'T1'); a.jmp(lab + 'D', 0)
        a.label(lab + 'N'); a.op('LDA', 'ZERO'); a.op('SUB', 'T0'); a.op('STA', 'T1')
        a.label(lab + 'D')
        a.op('LDA', 'K15'); a.op('SUB', 'T1'); a.op('STA', 'T1')
        a.op('LDB', 'T1'); a.op('MUL', 'T0'); a.shl(11); a.op('STA', dst)

    def exp2(yreg, ofs, dst):
        """dst <- 2^frac (Taylor, 6 terms, Q28) << int, for the octave count RF[yreg] + RF[ofs] (Q20, >= 0)"""
        a.op('LDA', yreg); a.op('ADD', ofs); a.op('STA', 'X')
        a.sar(20); a.op('STA', 'NI'); a.shl(20); a.op('STA', 'T1')
        a.op('LDA', 'X'); a.op('SUB', 'T1'); a.op('STA', 'NJ')                # f (Q20)
        a.op('LDA', 'EX5'); a.op('STA', 'T1')
        for ck in ('EX4', 'EX3', 'EX2', 'EX1', 'EX0'):
            a.op('LDB', 'NJ'); a.op('MUL', 'T1'); a.shl(4); a.op('ADD', ck); a.op('STA', 'T1')
        a.op('LDA', 'T1'); a.op('SLV', 'NI'); a.op('STA', dst)

    def mulw(x, y, dst):
        """dst <- (RF[x] x RF[y]) >> 24 for a wide RF[y] >= 0 (two products: low 24 bits, high part)"""
        a.op('LDB', y); a.op('MUL', x); a.op('STA', 'T0')
        a.op('LDA', y); a.sar(24); a.op('STA', 'T1')
        a.op('LDB', 'T1'); a.op('MUL', x); a.shl(24); a.op('ADD', 'T0'); a.op('STA', dst)

    def mulk(x, k, sh, dst=None, add=None, sub=False):
        """ACC <- (RF[x] x RF[k](23..0)) >> 24 << sh  [+/- RF[add]]"""
        a.op('LDB', k); a.op('MUL', x); a.shl(sh)
        if add:
            a.op('SUB' if sub else 'ADD', add)
        if dst:
            a.op('STA', dst)

    def mulx(x, key, dst=None, acc_add=None, neg=False):
        """ACC <- RF[x] x classtable[key] (exact value: shift by 24 - k)  [+ RF[acc_add]] ; neg: acc_add - product"""
        a.op('LDB', ct_addr(key), x=True); a.op('MUL', x); a.shl(24 - CT_SCALE[key])
        if neg:
            a.op('STA', 'T2'); a.op('LDA', acc_add); a.op('SUB', 'T2')
        elif acc_add:
            a.op('ADD', acc_add)
        if dst:
            a.op('STA', dst)

    def sincos(threg):
        """SI, CO <- sin, cos of theta (16-bit turns, [0, 16384)) in Q23 (Taylor in x = radians, Q22)"""
        a.op('LDB', 'RADK'); a.op('MUL', threg); a.shl(10); a.op('STA', 'X')          # x Q22
        a.op('LDB', 'X'); a.op('MUL', 'X'); a.shl(2); a.op('STA', 'X2')               # x^2 Q22
        a.op('LDA', 'S7C'); a.op('STA', 'T1')
        for ck in ('S5C', 'S3C', 'S1C'):                                               # 1 - x^2/6 + x^4/120 - x^6/5040
            a.op('LDB', 'X2'); a.op('MUL', 'T1'); a.shl(2); a.op('ADD', ck); a.op('STA', 'T1')
        a.op('LDB', 'X'); a.op('MUL', 'T1'); a.shl(3); a.op('STA', 'SI')               # x (..) Q23
        a.op('LDA', 'C8C'); a.op('STA', 'T1')
        for ck in ('C6C', 'C4C', 'C2C', 'C0C'):
            a.op('LDB', 'X2'); a.op('MUL', 'T1'); a.shl(2); a.op('ADD', ck); a.op('STA', 'T1')
        a.op('LDA', 'T1'); a.shl(1); a.op('STA', 'CO')

    a.label('FIELD')
    # ---- the knob glide: step = (8 code - g) >> 3 ; g += step unless -5 < step < 3 (a 4-count deadband against ADC noise)
    for nm, k in (('KG2', 'G2'), ('KG3', 'G3'), ('KG4', 'G4'), ('KG5', 'G5'), ('KG6', 'G6'), ('KGP', 'GP')):
        a.op('INP', IN_K[k]); a.shl(3); a.op('SUB', nm); a.sar(3); a.op('STA', 'T0')
        a.op('ADD', 'FOUR'); a.jmp('GA' + nm, 2)
        a.op('SUB', 'SEVEN'); a.jmp('GS' + nm, 2)
        a.label('GA' + nm); a.op('LDA', 'T0'); a.op('ADD', nm); a.op('STA', nm)
        a.label('GS' + nm)
    # ---- LFOs, hue
    for nm, inc in (('LFOD', 'INC_D'), ('LFOS', 'INC_S'), ('LFOH', 'INC_H')):
        a.op('LDA', nm); a.op('ADD', inc); a.op('STA', nm)
    a.op('LDA', 'LFOH'); a.sar(8); a.op('STA', 'PHUE')
    # ---- y = b log2 e (Q20)
    psin('LFOD', 'Q1')
    a.op('LDA', 'KGP'); a.sar(3); a.op('STA', 'NI'); a.shl(24); a.op('STA', 'T0')
    a.op('LDB', 'NI'); a.op('MUL', 'T0'); a.op('STA', 'T1')                 # gp^2
    a.op('LDB', 'T1'); a.op('MUL', 'BL04'); a.op('STA', 'Y')
    a.op('LDB', 'NI'); a.op('MUL', 'BL06'); a.shl(10); a.op('ADD', 'Y'); a.op('STA', 'Y')
    a.op('LDB', 'BDR'); a.op('MUL', 'Q1'); a.shl(4); a.op('ADD', 'Y'); a.op('STA', 'Y')
    a.jmp('YHALF', 1)                                                       # half-plane: half the travel
    a.label('YBACK')
    # ---- e^b, e^-b (Q28), normalised so EB ENB = 1
    exp2('Y', 'YOFS2', 'EB'); a.op('LDA', 'EB'); a.sar(2); a.op('STA', 'EB')      # 2^(y+2) / 4 (Q28)
    a.op('LDA', 'ZERO'); a.op('SUB', 'Y'); a.op('STA', 'T2')
    exp2('T2', 'YOFS4', 'ENB'); a.op('LDA', 'ENB'); a.sar(4); a.op('STA', 'ENB')  # 2^(-y+4) / 16
    mulw('EB', 'ENB', 'T3'); a.op('LDA', 'T3'); a.sar(4); a.op('STA', 'T3')     # n = EB ENB (Q28)
    a.op('LDA', 'THREE28'); a.op('SUB', 'T3'); a.sar(6); a.op('STA', 'T3')     # k = (3 - n)/2 (Q23)
    mulk('EB', 'T3', 1, 'EB'); mulk('ENB', 'T3', 1, 'ENB')
    a.op('LDA', 'EB'); a.op('ADD', 'ENB'); a.sar(1); a.op('STA', 'CH')
    a.op('LDA', 'EB'); a.op('SUB', 'ENB'); a.sar(1); a.op('STA', 'SH')
    mulw('CH', 'ISQ3W', 'CHS'); a.op('LDA', 'CHS'); a.sar(4); a.op('STA', 'CHS')
    mulw('SH', 'ISQ3W', 'SHS'); a.op('LDA', 'SHS'); a.sar(4); a.op('STA', 'SHS')
    # ---- rotation theta (16-bit turns) = g2 45 deg + 5 deg (1 + psin(sway)); cos, sin Q23 normalised
    psin('LFOS', 'Q2')
    a.op('LDA', 'KG2'); a.sar(3); a.op('STA', 'NI'); mulk('THK', 'NI', 8, 'TH')
    mulk('Q2', 'SWA', 0, None, 'TH'); a.op('ADD', 'SWB'); a.op('STA', 'TH')
    sincos('TH')
    # N = co^2 + si^2 (Q23 -> Q22: (x x x) >> 24 = Q22) ; k = (3 - N)/2 in Q24 ; co, si *= k
    mulk('CO', 'CO', 0, 'T3'); mulk('SI', 'SI', 0, None, 'T3'); a.op('STA', 'T3')
    a.op('LDA', 'THREE28'); a.sar(6); a.op('SUB', 'T3'); a.op('STA', 'T3')     # (3 2^22 - N) = k Q23
    mulk('CO', 'T3', 1, 'CO'); mulk('SI', 'T3', 1, 'SI')
    # ---- R = 220 2^e px (Q8), RI = 2^38 / R_px (Newton from 2^(3 - e))
    a.op('LDA', 'KG3'); a.sar(3); a.op('STA', 'NI'); mulk('RK', 'NI', 10, 'T2')     # e Q20
    exp2('T2', 'ZERO', 'T3')                                               # 2^e Q28
    mulk('T3', 'C300', 0, 'R')                                             # R px 2^8 = 300 2^e
    a.op('LDA', 'YOFS3'); a.op('SUB', 'T2'); a.op('STA', 'T2')
    exp2('T2', 'ZERO', 'T3')                                               # 2^(3 - e) Q28
    mulk('T3', 'CRI', 0, 'RI')                                             # ~ 2^38 / R_px
    mulk('RI', 'R', 24, 'T3')                                                  # R x RI ~ 2^46
    a.op('LDA', 'TWO46'); a.op('SUB', 'T3'); a.op('STA', 'T3')                 # e = 2^46 - R RI
    a.op('LDA', 'RI'); a.sar(8); a.op('STA', 'T1')
    mulk('T3', 'T1', 0); a.sar(14); a.op('ADD', 'RI'); a.op('STA', 'RI')
    # ---- the lift coefficients M0..M3 of each component (X' 0, T' 1, Y' 2, W 3)
    def neg(src, dst):
        a.op('LDA', 'ZERO'); a.op('SUB', src); a.op('STA', dst)

    a.op('JMP', 0, 0)                                                       # patched: to the half-plane if S7
    patch_model = len(a.code) - 1
    # disc: X' = [sh R/2, ch c, ch s, sh/(2R)], T' = [ch R/2, sh c, sh s, ch/(2R)]/sqrt3 (px 2^32),
    #       Y' = [0, s, -c, 0] (px 2^21), W = [R/2, 0, 0, -1/(2R)] (px 2^24)
    mulk('SH', 'R', 19, 'M00'); mulk('CH', 'CO', 5, 'M10'); mulk('CH', 'SI', 5, 'M20')
    mulw('SH', 'RI', 'T3'); a.op('LDA', 'T3'); a.sar(11); a.op('STA', 'M30')
    mulk('CHS', 'R', 19, 'M01'); mulk('SHS', 'CO', 5, 'M11'); mulk('SHS', 'SI', 5, 'M21')
    mulw('CHS', 'RI', 'T3'); a.op('LDA', 'T3'); a.sar(11); a.op('STA', 'M31')
    a.op('LDA', 'ZERO'); a.op('STA', 'M02'); a.op('STA', 'M32'); a.op('STA', 'M13'); a.op('STA', 'M23')
    a.op('LDA', 'SI'); a.sar(2); a.op('STA', 'M12')
    a.op('LDA', 'CO'); a.sar(2); a.op('STA', 'T3'); neg('T3', 'M22')
    a.op('LDA', 'R'); a.shl(15); a.op('STA', 'M03')
    a.op('LDA', 'RI'); a.sar(15); a.op('STA', 'T3'); neg('T3', 'M33')
    a.op('JMP', 0, 0)
    patch_lift_end = len(a.code) - 1
    # half-plane: Rh = R, kappa = Rh/2, hs = 0.5 R g2/1023, hz = 260, eps = e^b/(2 Rh)
    #   comp 0 (fold x) = Y' = [eps H2 - k e^-b, -2 eps hs, -2 eps hz, eps], comp 1 = T' = [eps H2 + k e^-b, ...]/sqrt3,
    #   comp 2 (fold y) = X' = [-hs, 1, 0, 0], comp 3 = W = [hz, 0, -1, 0]
    hp_start = len(a.code)
    a.op('LDA', 'KG2'); a.sar(3); a.op('STA', 'NI'); mulk('R', 'NI', 24, 'T3'); mulk('T3', 'HSK', 0, 'HS')   # hs px 2^8
    mulw('EB', 'RI', 'T3'); a.op('LDA', 'T3'); a.sar(11); a.op('STA', 'M30')    # eps (px 2^32 / px^2)
    a.op('LDA', 'HS'); a.sar(7); a.op('STA', 'HS')                               # HS = 2 hs (integer half px)
    mulk('M30', 'HS', 24, 'T3'); neg('T3', 'M10')                                # -2 eps hs = -eps HS
    a.op('LDA', 'HZ8'); a.sar(7); a.op('STA', 'T1')
    mulk('M30', 'T1', 24, 'T3'); neg('T3', 'M20')                                # -2 eps hz
    mulk('HS', 'HS', 24, 'T2')                                                   # HS^2 = 4 hs^2
    a.op('LDA', 'T1'); a.op('STA', 'T3'); mulk('T1', 'T3', 24, None, 'T2'); a.op('STA', 'T2')   # + (2 hz)^2
    mulk('M30', 'T2', 22, 'U')                                                   # eps (hs^2 + hz^2) = eps (..)/4
    mulk('ENB', 'R', 19, 'V')                                                   # kappa e^-b (px 2^32)
    a.op('LDA', 'U'); a.op('SUB', 'V'); a.op('STA', 'M00')
    a.op('LDA', 'U'); a.op('ADD', 'V'); a.op('STA', 'X')
    for src, dst in (('X', 'M01'), ('M10', 'M11'), ('M20', 'M21'), ('M30', 'M31')):
        mulw(src, 'ISQ3W', dst); a.op('LDA', dst); a.sar(4); a.op('STA', dst)
    a.op('LDA', 'HS'); a.shl(20); a.op('STA', 'T3'); neg('T3', 'M02')           # -hs px 2^21 = -HS 2^20
    a.op('LDA', 'ONE21'); a.op('STA', 'M12')
    a.op('LDA', 'ZERO'); a.op('STA', 'M22'); a.op('STA', 'M32'); a.op('STA', 'M13'); a.op('STA', 'M33')
    a.op('LDA', 'HZ24'); a.op('STA', 'M03'); a.op('LDA', 'NEG24'); a.op('STA', 'M23')
    lift_end = len(a.code)
    # ---- the DDA values of each component (indexed loop):
    #   A2 = m3 DU2, EV2 = m3 DV2, D0 = m1 du - m3 U2, SEED = m0 - m1 U0 - m2 V0 + m3 (U0^2 + V0^2), E = m2 dv - m3 V2
    a.op('LDA', 'ZERO'); a.op('STA', 'CNT')
    a.label('COMP')
    a.op('LDA', 'CNT'); a.op('SETC')
    mulx('@M3', 'DU2', '@TA2')
    mulx('@M3', 'DV2', '@TEV2')
    mulx('@M1', 'DU', '@CU'); mulx('@M3', 'U2', None, '@CU', neg=True); a.op('STA', '@TD0')
    mulx('@M1', 'U0', None, '@M0', neg=True); a.op('STA', '@CV')
    mulx('@M2', 'V0', None, '@CV', neg=True); a.op('STA', '@CV')
    mulx('@M3', 'U0', 'T3'); mulx('T3', 'U0', None, '@CV'); a.op('STA', '@CV')
    mulx('@M3', 'V0', 'T3'); mulx('T3', 'V0', '@TSEED', '@CV')
    mulx('@M2', 'DV', '@CU'); mulx('@M3', 'V2', None, '@CU', neg=True); a.op('STA', '@TE')
    a.op('LDA', 'CNT'); a.op('ADD', 'ONE'); a.op('STA', 'CNT'); a.op('SUB', 'FOUR')
    a.jmp('COMP', 2)
    # ---- the draw's per-field values
    a.op('LDA', 'KG5'); a.sar(3); a.op('STA', 'NI'); mulk('S5K', 'NI', 0, 'S')        # s Q15
    a.op('LDA', 'KG4'); a.sar(3); a.op('STA', 'NI'); a.shl(24); a.op('STA', 'T0')
    a.op('LDB', 'NI'); a.op('MUL', 'T0'); a.op('STA', 'T1')                     # g4^2
    mulk('HC', 'T1', 0, 'H'); mulk('HB', 'NI', 0, None, 'H'); a.op('ADD', 'HA'); a.op('STA', 'H')   # h quarter px Q4
    a.op('LDA', 'H'); a.sar(4); a.op('STA', 'HQ')                               # h quarter px
    a.op('LDA', 'H'); a.op('STA', 'PH1')
    a.op('LDA', 'ZERO'); a.op('STA', 'PCA'); a.op('STA', 'PCB'); a.op('STA', 'POA'); a.op('STA', 'POB'); a.op('STA', 'POC')
    # generator G = G0 + s dG per Wythoff mode (Q15, the table constants); mirror modes: G = M (the forms become the
    # c and a mirrors), per-family line offsets pre-divided by the family scale (quarter px)
    a.op('INP', IN_K['MODE'])
    for m in range(6):
        a.op('SUB', 'ONE'); a.jmp(f'GM{m}', 2)
    a.op('LDA', 'Q15ONE'); a.op('STA', 'PCA')                                    # mirror modes: G = M
    mulk('H', 'S', 5, 'U')                                                       # U = h s (quarter px)
    a.op('LDA', 'HQ'); a.op('SUB', 'U'); a.op('STA', 'V')                        # V = h (1 - s)
    a.op('INP', IN_K['MODE']); a.op('SUB', 'SEVEN')
    a.jmp('RHOMBI', 2)
    # Triangles: a, b mirrors thin with s: oB = 4/3 h s, oC = 16/7 h s
    mulk('U', 'K43', 0, 'POB'); mulk('U', 'K167', 1, 'POC')
    a.jmp('DONE', 0)
    a.label('RHOMBI')        # b mirror thins with s (oB = h s), a and c thicken: oA = 3/4 h (1 - s), oC = 12/7 h (1 - s)
    a.op('LDA', 'U'); a.op('STA', 'POB')
    mulk('V', 'K075', 0, 'POA'); mulk('V', 'K127', 1, 'POC')
    a.jmp('DONE', 0)
    for m, (g0x, g0y, dgx, dgy) in enumerate(GPATHS):
        a.label(f'GM{m}')
        for g0, dg, dst in ((g0x, dgx, 'PCA'), (g0y, dgy, 'PCB')):
            if dg:
                mulk('S', f'GD{m}{dst}', 0)
                if dg < 0:
                    a.op('STA', 'T1'); a.op('LDA', f'GZ{m}{dst}'); a.op('SUB', 'T1')
                else:
                    a.op('ADD', f'GZ{m}{dst}')
            else:
                a.op('LDA', f'GZ{m}{dst}')
            a.op('STA', dst)
        a.jmp('DONE', 0)
    a.label('DONE')
    # wait for the vblank zone, then commit: T-values -> live DDA values, the draw values -> ports
    a.label('WAIT')
    a.jmp('WAIT', 3)
    a.op('LDA', 'ZERO'); a.op('STA', 'CNT')
    a.label('COMMIT')
    a.op('LDA', 'CNT'); a.op('SETC')
    for k in ('SEED', 'E', 'EV2', 'D0', 'A2'):
        a.op('LDA', '@T' + k); a.op('STA', '@' + k)
    a.op('LDA', 'CNT'); a.op('ADD', 'ONE'); a.op('STA', 'CNT'); a.op('SUB', 'FOUR')
    a.jmp('COMMIT', 2)
    for var in PORTS:
        a.op('LDA', var); a.op('STA', 'L' + var[1:])
    a.op('HLT')
    # half-plane travel halving (out of line)
    a.label('YHALF')
    a.op('LDA', 'Y'); a.sar(1); a.op('STA', 'Y')
    a.jmp('YBACK', 0)
    code = a.done()
    # patches: after Y: disc skips the halving (JMP to hp_y_end unless S7) -> encode "if S7 fall through":
    # cond 3 = S7 clear
    code[patch_model] = jmpword(hp_start, 1)
    code[patch_lift_end] = jmpword(lift_end, 0)
    return code


CODE = build_program()


def rf_init():
    img = [0] * 256
    for nm, (ad, v) in CONST.items():
        img[ad] = v & ((1 << 48) - 1)
    for ci in range(7):
        for k in CT:
            img[0x80 + 8 * ci + CT.index(k)] = CLASS_TAB[k][ci] & ((1 << 48) - 1)
    return img


# ------------------------------------------------------------------ emulator
M48 = (1 << 48) - 1


def s48(v):
    v &= M48
    return v - (1 << 48) if v >> 47 else v


class Cpu:
    def __init__(self, rf=None):
        self.rf = list(rf) if rf else rf_init()
        self.acc = 0
        self.mq = 0
        self.mb = 0
        self.ports = [0] * 8
        self.cls = 0
        self.comp = 0
        self.zone = 1
        self.inputs = {}
        self.steps = 0

    def run(self, pc, maxsteps=5000):
        while True:
            w = CODE[pc]
            op, ad, n = w >> 12, (w >> 4) & 255, w & 15
            pc += 1
            self.steps += 1
            assert self.steps < maxsteps
            aa = ad
            if op in (1, 2, 3, 4, 5, 6):
                if n & 8:
                    aa = (ad + 8 * self.cls) & 255
                elif n & 4:
                    aa = (ad + 16 * self.comp) & 255
            if op == 0:
                return
            elif op == 1:
                self.acc = s48(self.rf[aa]); self.mq = 0
            elif op == 2:
                self.acc = s48(self.acc + s48(self.rf[aa])); self.mq = 0
            elif op == 3:
                self.acc = s48(self.acc - s48(self.rf[aa])); self.mq = 0
            elif op == 4:
                self.rf[aa] = self.acc & M48
            elif op == 5:
                self.mb = self.rf[aa] & 0xFFFFFF
            elif op == 6:
                p = s48(self.rf[aa]) * self.mb
                self.acc = s48(p >> 24)
                self.mq = p & 0xFFFFFF
            elif op == 10:
                self.comp = self.acc & 3
            elif op in (7, 9):
                k = (n + 1) if op == 7 else (self.rf[ad] & 15)
                full = ((self.acc & M48) << 24) | self.mq
                full = (full << k) & ((1 << 72) - 1)
                self.acc = s48(full >> 24)
                self.mq = full & 0xFFFFFF
            elif op == 8:
                self.acc = self.acc >> (n + 1); self.mq = 0
            elif op == 11:
                self.acc = self.inputs.get(ad, 0); self.mq = 0
            elif op == 13:
                cond = n & 3
                s7 = self.inputs.get('S7', 0)
                take = cond == 0 or (cond == 1 and s7) or (cond == 2 and self.acc < 0) or (cond == 3 and not self.zone)
                if take:
                    pc = (((n >> 2) & 3) << 8) | ad


# ------------------------------------------------------------------ package
def check_fill_ranges():
    """the RTL adds the camera light to the fills without clamps: prove the sums stay in range"""
    f = fills()
    for i, (y, u, v) in enumerate(f):
        lk = 255
        if i < 8:     # Woodcut: Y - 3/4 l, U + l/4, V - l/8
            assert 64 <= y - (lk * 3 >> 2) and y <= 1023 and u + (lk >> 2) <= 1023 and v - (lk >> 3) >= 0, i
        else:         # Aurora: Y + 2 l, U - l/8, V + l/4
            assert y + 2 * lk <= 940 and u - (lk >> 3) >= 0 and v + (lk >> 2) <= 1023, i


check_fill_ranges()


def vhdl_pkg():
    L = []
    L.append('-- generated by poincare.py: do not edit')
    L.append('library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n')
    L.append('package poincare_pkg is')

    def arr(name, typ, n, w, vals):
        L.append(f'    type {typ} is array (0 to {n - 1}) of std_logic_vector({w - 1} downto 0);')
        body = ',\n        '.join(f'x"{v:0{(w + 3) // 4}x}"' if w % 4 == 0 else f'"{v:0{w}b}"' for v in vals)
        L.append(f'    constant {name} : {typ} := (\n        {body});')

    code = CODE + [0] * (1024 - len(CODE))
    arr('C_PC_CODE', 't_pc_code', 1024, 16, code)
    arr('C_PC_RF', 't_pc_rf', 256, 48, rf_init())
    fl = [(y << 22) | (u << 12) | (v << 2) for (y, u, v) in fills()]
    arr('C_PC_FILL', 't_pc_fill', 16, 32, fl)
    hr = [(y << 22) | (u << 12) | (v << 2) for (y, u, v) in hue_rom()]
    arr('C_PC_HUE', 't_pc_hue', 256, 32, hr)
    mw = [(y << 22) | (u << 12) | (v << 2) for (y, u, v) in (hw(GLOW_W), hw(GLOW_A), hw(WOOD_INK), hw((0, 0, 0)),
                                                             hw(HALO_DARK), hw((0, 0, 0)), hw((0, 0, 0)), hw((0, 0, 0)))]
    arr('C_PC_MISC', 't_pc_misc', 8, 32, mw)
    for nm in ('LH1', 'LOA', 'LOB', 'LOC', 'LCA', 'LCB', 'LHUE', 'KG6'):
        L.append(f'    constant C_RF_{nm} : integer := {RF[nm]};')
    L.append('end package;')
    return '\n'.join(L) + '\n'


if __name__ == '__main__':
    with open(os.path.join(HERE, 'poincare_pkg.vhd'), 'w') as f:
        f.write(vhdl_pkg())
