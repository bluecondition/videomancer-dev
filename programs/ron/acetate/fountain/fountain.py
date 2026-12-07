#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
FOUNTAIN v0.1.0 (Acetate) - build hook.  Writes fountain_pkg.vhd next to this file (pure python: the builder runs
it with the system python3).  The integer model (.acetate_work/rb_fountain/imodel.py) imports this file and runs
the same microprogram through emulate(), so the per-field arithmetic has one source.

Package contents:
  C_FT_UCA   512 x 16   the per-field microprogram (PROGRAM below), words 0 .. 511
  C_FT_UCB   256 x 16   words 512 .. 767
  C_FT_RFI   256 x 32   the engine's register file at power-up: knob glides at the TOML defaults, constants, and
                        at its top the engine's table (quarter sine, 2^(i/16), the palettes' film stops as 64 log2 t,
                        the palette words, film coefficients, sky, 2 / xs), read by IN ROM at the address OUT ADR set
  C_FT_EXP   256 x 16   the output table: T(i) = 1023 x 10^(-i/64) (bits 9:0) and T(i) - T(i + 1) (bits 15:10)

The per-field engine is Hardline flute's (as in kikuchi): a 37-bit accumulator, a 256 x 32 register file, one
adder, a serial 18 x 18 signed multiplier (ACC(17:0) x operand) and a serial right shift; micro-op = 4-bit opcode
+ 12-bit operand.  It runs once per field (started at the vblank zone) and writes one bank of the jet table.
Units: virtual px, ticks, g = 1 (the concept's); Q = vy^2 - 2 (1086 - y) "Q-units".  Per jet j (one side):
  word 5j + 0   K1P (31:16) / K1M (15:0), signed: (K1 +- HX) / 8 (real px, Q2), K1 = vx vy 2 / xs (Q5) and HX = the
                nib's half-width NIB h' / 2 x 2 / xs (Q5), h' = the ribbon's width (1 + 0.6 t)
  word 5j + 1   B8 (31:16, signed) = 8 (vy^2 - 2172);  HY (15:0) = the nib's half-height in Q-units x 8 = 8 NIB h'
  word 5j + 2   BP (31:16, signed) = the right-side nozzle W / 2 + x0 + half a pixel (real px, Q2);  G (15:0) =
                v / period (dash periods per unit of S, Q16)
  word 5j + 3   film R (26:18), G (17:9), B (8:0): densities (Gel, 2^sh / 64 log10) or light (Light, 2^sh / 38.9)
  word 5j + 4   PH0 (31:16) = the dash phase at the apex (Q16 of a period);  VX (15:0) = vx 2 / xs (Q6.10)
  120  CX16 (15:0) = W / 2 + 1 / 2 (real px, Q.4): the mirror constant 2 cx + 1 px = CX16 / 2 (Q2)
  121  X0 (31:16) / DX (15:0): the nozzle offset of jet 0 and its step per jet (real px, Q.4, signed; unused)
  122 .. 124  sky density R / G / B: top (31:16, Q.4 of 1/64 log10) and its step a row (15:0, Q.16, signed)
  125  bits 1:0 / 3:2 / 5:4 the channel shifts, 6 Light, 7 dashed; 10:8 / 13:11 / 16:14 the keyer's hash;
       24:17 the dash duty (a span is drawn where frac(phase) x 256 < duty)
  126  wind gain at the top (31:16, Q.12) and its decrease a row (15:0, Q.12 x 2^-8)
The line engine solves each jet's four edges on every row: the parabola where it crosses the nib's top and
bottom (two square roots), widened by the nib's half-width (see fountain.vhd).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------------------------------------
# the look (the concept's: .ideas_work/src/fountain.py + acetate.py)
# ---------------------------------------------------------------------------------------------------------
PALS = [   # films across the fan, centre jets first: Dusk, Pool, Fire, Prism (K4's labels)
    [(1.00, 0.82, 0.30), (1.00, 0.55, 0.25), (0.95, 0.30, 0.45), (0.70, 0.30, 0.80), (0.38, 0.32, 0.90)],
    [(0.85, 1.00, 0.95), (0.45, 0.92, 0.95), (0.25, 0.70, 1.00), (0.30, 0.45, 0.95), (0.50, 0.35, 0.90)],
    [(1.00, 0.95, 0.55), (1.00, 0.78, 0.25), (1.00, 0.50, 0.15), (0.95, 0.25, 0.15), (0.70, 0.12, 0.25)],
    [(1.00, 0.35, 0.35), (1.00, 0.80, 0.30), (0.40, 0.90, 0.40), (0.30, 0.65, 1.00), (0.70, 0.40, 1.00)],
]
SKY = ((0.90, 0.88, 0.98), (1.00, 0.95, 0.88))     # top, bottom (Gel's backlight)
STRENGTH = 0.42
INK = (0.05, 0.04, 0.08)                           # Leaded keyline colour
NJ = 24                                            # jets a side
Y0 = 1086                                          # nozzle row (virtual)
NIB = 0.85                                         # the rectangular nib's half-sides / the ribbon's half-width

# channel unit shifts per (palette, mode): the worst summed film (48 overlapping) must stay under 512 units
# (Gel unit 2^sh / 64 log10; Light unit 2^sh / 38.9 = 0.0514 x 2^(sh - 1) of light)
WORST = {   # from .acetate_work/rb_fountain/scan_sums.py: (R, G, B) worst sums, log10 (Gel) / light (Light)
    (0, 0): (2.05, 7.95, 6.66), (1, 0): (8.15, 3.89, 0.41), (2, 0): (0.55, 7.56, 13.3), (3, 0): (4.88, 4.02, 5.74),
    (0, 1): (18.07, 4.19, 7.28), (1, 1): (3.93, 12.23, 23.54), (2, 1): (23.25, 7.56, 1.05),
    (3, 1): (11.13, 10.4, 10.23)}


def shifts(pal, light):
    out = []
    for w in WORST[(pal, light)]:
        if light:
            units = [w * 38.9 / 2 ** s for s in (1, 2, 3)]
            s = 1 + next(i for i, u in enumerate(units) if u < 500)
        else:
            units = [w * 64 / 2 ** s for s in (0, 1, 2)]
            s = next(i for i, u in enumerate(units) if u < 500)
        out.append(s)
    return out


def film_units(pal, light, t, sh=None):
    """The film of a jet at fan position t, in the channel units (float, before rounding)."""
    f = PALS[pal]
    x = min(max(t, 0.0), 1.0) * 4
    i = min(int(x), 3)
    a = x - i
    lg = [(1 - a) * math.log2(f[i][c]) + a * math.log2(f[i + 1][c]) for c in range(3)]
    sh = sh or shifts(pal, light)
    if light:
        return [0.55 * 2 ** (2.5 * lg[c]) * 38.9 / 2 ** sh[c] for c in range(3)]
    return [-STRENGTH * lg[c] * math.log10(2) * 64 / 2 ** sh[c] for c in range(3)]


def hash_coeffs(pal, light):
    """The keyer's row-to-row signature (a R + b G + c B) mod 8: pick (a, b, c) so that no single film's change
    (all 24 films, rounded as the engine rounds them) maps to 0, and as few neighbour pairs as possible."""
    sh = shifts(pal, light)
    films = []
    for j in range(NJ):
        u = film_units(pal, light, j / (NJ - 1), sh)
        films.append([min(511, int(round(v))) for v in u])
    best = None
    for a in range(1, 8):
        for b in range(8):
            for c in range(8):
                h = [(a * f[0] + b * f[1] + c * f[2]) % 8 for f in films]
                bad = sum(1 for v in h if v == 0) * 100
                bad += sum(1 for p, q in zip(h, h[1:]) if p == q)
                if best is None or bad < best[0]:
                    best = (bad, a, b, c)
    return best[1:]


# ---------------------------------------------------------------------------------------------------------
# micro-assembler (Hardline flute's, as kikuchi)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, YS=8, XS=9, ROM=11, W=12, ZERO=15)
CONDS = dict(LT=0, GLIDE=1, LINE=2, LIGHT=3, GE=8, NGLIDE=9, NLINE=10, NLIGHT=11)
OUTS = dict(ADR=0, TA=1, TD=2)


class Asm:
    def __init__(self):
        self.code = []
        self.labels = {}
        self.regs = {}
        self.init = {}
        self.nl = 0
        self.wrap = set()                        # ST addresses that wrap mod 2^32 on purpose (phases)

    def STW(self, r):
        self.wrap.add(len(self.code))
        self.emit("ST", self.reg(r))

    def reg(self, name, init=0):
        if name not in self.regs:
            self.regs[name] = len(self.regs)
            assert len(self.regs) <= 256
            self.init[name] = init
        return self.regs[name]

    def new(self):
        self.nl += 1
        return "_L%d" % self.nl

    def label(self, name):
        assert name not in self.labels, name
        self.labels[name] = len(self.code)

    def emit(self, op, arg=0):
        self.code.append((op, arg))

    def __getattr__(self, op):
        if op in ("LD", "ADD", "SUB", "MUL", "ST"):
            return lambda r: self.emit(op, self.reg(r))
        if op in ("LDI", "ADDI", "SUBI", "MULI"):
            def f(i):
                assert -2048 <= i <= 2047, i
                self.emit(op, i & 0xFFF)
            return f
        if op == "IN":
            return lambda n: self.emit(op, INS[n])
        if op == "OUT":
            return lambda n: self.emit(op, OUTS[n])
        if op == "SHR":
            def f(n):
                assert 1 <= n <= 31
                self.emit(op, n)
            return f
        if op == "SKIP":
            return lambda c: self.emit(op, CONDS[c])
        if op in ("JMP", "CALL"):
            return lambda l: self.emit(op, l)
        if op == "RET":
            return lambda: self.emit("SPC", 0)
        if op == "HALT":
            return lambda: self.emit("SPC", 1)
        raise AttributeError(op)

    def words(self):
        out = []
        for op, arg in self.code:
            if isinstance(arg, str):
                arg = self.labels[arg]
            out.append((OPC[op] << 12) | (arg & 0xFFF))
        return out

    def const(self, v):
        n = 'C%d' % v if v >= 0 else 'CM%d' % (-v)
        self.reg(n, v)
        return n


# ---------------------------------------------------------------------------------------------------------
# the engine's table (at the top of the register file; IN ROM loads RF[ADR], the address set by OUT ADR)
# ---------------------------------------------------------------------------------------------------------
NSIN = 16
TAB_LEN = (NSIN + 1) + 16 + 60 + 8 + 24 + 6 + 3
TAB_BASE = 256 - TAB_LEN
SINA = TAB_BASE                      # 17 words: S(i) << 16 | S(i + 1) - S(i), S(i) = 32767 sin(pi/2 i/16)
EXPA = SINA + NSIN + 1               # 16 words: 16384 x 2^(i/16), Q14
PALA = EXPA + 16                     # 60 words: palette p, stop s, channel c at 15 p + 3 s + c: 64 log2 t
PSHA = PALA + 60                     # 8 words: palette 2 p + light: the line engine's word 125 (shifts, Light, hash)
COFA = PSHA + 8                      # 24 words: (2 p + light) 3 + c: Gel 8286 / 2^sh, Light 199 - 16 sh
SKYA = COFA + 24                     # 6 words: channel c: top (Q4) << 16, step a virtual line (Q4.12 x 2^6)
XSCA = SKYA + 6                      # 3 words: 2 / xs (Q15), xs = 2, 3, 4


def sky_units():
    """Gel's sky as a density offset per channel: top value and change per virtual line, units 1/64 log10."""
    top = [-64 * math.log10(c) for c in SKY[0]]
    bot = [-64 * math.log10(c) for c in SKY[1]]
    return top, [(b - t) / 1080.0 for t, b in zip(top, bot)]


def tab_rom():
    t = []
    S = [min(int(round(32768 * math.sin(math.pi / 2 * i / NSIN))), 32767) for i in range(NSIN + 1)] + [32767]
    for i in range(NSIN + 1):
        t.append((S[i] << 16) | (S[i + 1] - S[i]))
    for i in range(16):
        t.append(int(round(16384 * 2 ** (i / 16.0))))
    for p in range(4):
        for st in range(5):
            for c in range(3):
                t.append(int(round(64 * math.log2(PALS[p][st][c]))) & 0xFFFFFFFF)
    for p in range(4):
        for light in (0, 1):
            sh = shifts(p, light)
            ha, hb, hc = hash_coeffs(p, light)
            t.append(sh[0] | (sh[1] << 2) | (sh[2] << 4) | (light << 6) | (ha << 8) | (hb << 11) | (hc << 14))
    for p in range(4):
        for light in (0, 1):
            for c, s_ in enumerate(shifts(p, light)):
                t.append(199 - 16 * s_ if light else int(round(8286 / 2 ** s_)))
    top, step = sky_units()
    for c in range(3):
        t.append(int(round(top[c] * 16)) << 16)
        t.append(int(round(step[c] * 16 * 4096 * 64)) & 0xFFFFFFFF)
    for xs in (2, 3, 4):
        t.append(int(round(65536 / xs)) if xs > 2 else 32768)
    assert len(t) == TAB_LEN
    return t


TAB = tab_rom()

# ---------------------------------------------------------------------------------------------------------
# the per-field microprogram
# ---------------------------------------------------------------------------------------------------------
Q32 = 1 << 32
QT = 1 << 30                                     # a quarter turn
DEG = Q32 / 360.0
TH88 = int(round(88 * DEG))                      # the steepest launch (clamped there: vx >= v cos 88)
AA = int(round(1.2 * DEG / 32768))               # angle sway: +-1.2 deg (sin Q15 x AA)
AS = 819                                         # speed sway: +-2.5 % (sin Q15 x AS >> 15, Q15)
WA = int(round(Q32 / (11.0 * 59.94)))            # sway LFO rates: 11 s (angle), 7 s (speed)
WS = int(round(Q32 / (7.0 * 59.94)))
DA = int(round(0.035 * Q32))                     # sway phase offsets between neighbouring jets: small, so the
DS = int(round(0.025 * Q32))                     # sways run across the fan as waves and the bell keeps its order
DJ = int(round(0.37 * Q32))                      # the dash phase offset between neighbouring jets
HOLD = 96                                        # knob rests within 1.5 counts (pot noise)
DEFAULTS = dict(k1=251, k2=563, k3=544, k4=0, k5=0, k6=1023, p12=721)
PER = 210                                        # dash period (virtual px of v t) at K5 just on
PMIN = 12                                        # dash periods (virtual px) never shorter than this
V0A = int(round(math.sqrt(2 * 0.20 * 1080 / math.sin(math.radians(88)) ** 2) * 256))   # v0 at P = 0 (Q8)
V0B = int(round(math.sqrt(2 * 1.15 * 1080 / math.sin(math.radians(88)) ** 2) * 256)) - V0A


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    for n, k in (('1', 'k1'), ('2', 'k2'), ('3', 'k3'), ('4', 'k4'), ('5', 'k5'), ('6', 'k6'), ('p', 'p12')):
        a.reg('a' + n, D[k] * 64)
    a.reg('pal', D['k4'])
    a.reg('pa', 0); a.reg('ps', 0); a.reg('ph', 0); a.reg('fc', 0)
    C = a.const

    a.JMP('main')

    # ---- SIN: ACC = 32768 sin(2 pi t / 2^32), t = ACC (stored, so taken mod 2^32): folded to a quarter, a
    #      16-step table with linear interpolation, the sign applied on the way out
    a.label('SIN')
    a.STW('st'); a.LDI(1); a.ST('ng'); a.LD('st'); a.SKIP('LT'); a.JMP('sp0')
    a.ADD(C(QT)); a.ADD(C(QT)); a.ST('st'); a.LDI(-1); a.ST('ng')
    a.label('sp0')
    a.LD('st'); a.SUB(C(QT)); a.SKIP('GE'); a.JMP('sp1')
    a.LD(C(QT)); a.SUB('st'); a.ADD(C(QT)); a.ST('st')
    a.label('sp1')
    a.LD('st'); a.SHR(10); a.ST('x0'); a.SHR(16); a.ST('si'); a.ADDI(SINA); a.OUT('ADR'); a.IN('ROM'); a.ST('x2')
    a.SHR(16); a.ST('s0'); a.MUL(C(65536)); a.ST('x1'); a.LD('x2'); a.SUB('x1'); a.ST('sd')
    a.LD('si'); a.MUL(C(65536)); a.ST('x1'); a.LD('x0'); a.SUB('x1')
    a.MUL('sd'); a.SHR(16); a.ADD('s0'); a.MUL('ng'); a.RET()

    # ---- DIV: ACC = floor(dn 2^9 / den), 0 <= dn < 2^16, 2^7 <= den < 2^14 (restoring, 16 quotient bits)
    a.label('DIV')
    a.LD('dn'); a.MUL(C(512)); a.ST('dn')
    a.LD('den'); a.MUL(C(32768)); a.ST('dd'); a.LD(C(32768)); a.ST('db'); a.LDI(0); a.ST('dq')
    a.label('dvl')
    a.LD('dn'); a.SUB('dd'); a.SKIP('GE'); a.JMP('dv0')
    a.ST('dn'); a.LD('dq'); a.ADD('db'); a.ST('dq')
    a.label('dv0')
    a.LD('dd'); a.SHR(1); a.ST('dd'); a.LD('db'); a.SHR(1); a.ST('db'); a.SUBI(1); a.SKIP('LT'); a.JMP('dvl')
    a.LD('dq'); a.RET()

    # ---- HG: knob glide.  In: ACC = the knob (0 .. 1023), aa = its glide (Q6), gk = 1 (1/16 of the gap a
    #      field) or 16 (all of it).  Out: ACC = the new glide, resting once within 1.5 counts (pot noise)
    a.label('HG')
    a.MULI(64); a.SUB('aa'); a.ST('gd'); a.SKIP('GE'); a.JMP('hgn')
    a.SUBI(HOLD); a.SKIP('GE'); a.JMP('hgz'); a.JMP('hgs')
    a.label('hgn')
    a.ADDI(HOLD); a.SKIP('LT'); a.JMP('hgz')
    a.label('hgs')
    a.LD('gd'); a.MUL('gk'); a.SHR(4); a.ADD('aa'); a.RET()
    a.label('hgz')
    a.LD('aa'); a.RET()

    # ---- FILM: ACC = channel c of the jet's film (units, 0 .. 511): the palette's stops interpolated in log
    #      space (pi = the stop pair's address, pf = the fraction, Q16), then Gel's density or Light's light
    a.label('FILM')
    a.LD('pi'); a.ADD('c'); a.OUT('ADR'); a.IN('ROM'); a.ST('g0c')
    a.LD('pi'); a.ADD('c'); a.ADDI(3); a.OUT('ADR'); a.IN('ROM'); a.SUB('g0c'); a.MUL('pf'); a.SHR(16)
    a.ADD('g0c'); a.ST('lg')
    a.LD('cb'); a.ADD('c'); a.OUT('ADR'); a.IN('ROM'); a.ST('cf')
    a.SKIP('LIGHT'); a.JMP('flg')
    # Light: 0.55 t^2.5 x 38.9 / 2^sh units (Q4) = 2^(L / 16) >> 4, L = 0.625 lg + 199 - 16 sh (0 <= L < 272):
    # 2^(L / 16) = the 16-entry table (Q14) doubled L / 16 times (inline: the engine has one link register)
    a.LD('lg'); a.MULI(5); a.SHR(3); a.ADD('cf')
    a.ST('x0'); a.SHR(4); a.ST('x1'); a.MULI(16); a.ST('x2'); a.LD('x0'); a.SUB('x2'); a.ADDI(EXPA); a.OUT('ADR')
    a.IN('ROM'); a.ST('x2')
    a.label('exl')
    a.LD('x1'); a.SUBI(1); a.ST('x1'); a.SKIP('GE'); a.JMP('exd')
    a.LD('x2'); a.ADD('x2'); a.ST('x2'); a.JMP('exl')
    a.label('exd')
    a.LD('x2'); a.SHR(18); a.JMP('fld')
    a.label('flg')
    # Gel: -0.42 log10 t x 64 / 2^sh units (Q4) = -lg (8286 / 2^sh) >> 12
    a.LDI(0); a.SUB('lg'); a.MUL('cf'); a.SHR(12)
    a.label('fld')
    a.ADDI(8); a.SHR(4); a.SUBI(511); a.SKIP('LT'); a.LDI(0); a.ADDI(511); a.RET()

    a.label('main')
    # ---- glides: Spread, Fan, Width and the slider ease 1/16 a field with S7 Glide on; the others never
    a.LDI(1); a.SKIP('GLIDE'); a.LDI(16); a.ST('gk')
    for inp, n in (('K1', '1'), ('K2', '2'), ('K3', '3'), ('P12', 'p')):
        a.LD('a' + n); a.ST('aa'); a.IN(inp); a.CALL('HG'); a.ST('a' + n)
    a.LDI(16); a.ST('gk')
    a.LD('a4'); a.ST('a4o')
    for inp, n in (('K4', '4'), ('K5', '5'), ('K6', '6')):
        a.LD('a' + n); a.ST('aa'); a.IN(inp); a.CALL('HG'); a.ST('a' + n)
    # ---- K4 Colour: for the first 15 fields after load the register may hold the TOML default's label INDEX
    #      (0 .. 3): decode it as one; after that the palette is held until the knob moves (its held glide
    #      changes), then four zones of the position (0 and 1023 included: no hysteresis at the ends)
    a.LD('fc'); a.SUBI(15); a.SKIP('LT'); a.JMP('pmv')
    a.LD('fc'); a.ADDI(1); a.ST('fc')
    a.IN('K4'); a.SUBI(4); a.SKIP('LT'); a.JMP('pzn'); a.IN('K4'); a.JMP('pst')
    a.label('pmv')
    a.LD('a4'); a.SUB('a4o'); a.SKIP('GE'); a.JMP('pzn'); a.SKIP('LT'); a.ADDI(-1); a.SKIP('GE'); a.JMP('pzn')
    a.JMP('pdn')
    a.label('pzn')
    a.LD('a4'); a.SHR(14)
    a.label('pst')
    a.ST('pal')
    a.label('pdn')
    # ---- the raster: XSC = 2 / xs (Q15), pm = the shortest dash (real px Q4); ys
    a.IN('XS'); a.ADDI(XSCA - 2); a.OUT('ADR'); a.IN('ROM'); a.ST('xsc')
    a.IN('YS'); a.ST('ys8')
    # ---- LFOs: the two sways; the dash phase (runs outward faster as Pulse rises)
    a.LD('pa'); a.ADD(C(WA)); a.STW('pa')
    a.LD('ps'); a.ADD(C(WS)); a.STW('ps')
    # ---- K5 Pulse: off below 8 counts; then duty 1 -> 0.2 (Q15), period 210 -> 336 (virtual px, Q4)
    a.LD('a5'); a.SHR(6); a.SUBI(8); a.SKIP('GE'); a.LDI(0); a.ST('p5')
    a.MULI(-26); a.ADD(C(32768)); a.ST('duty')
    a.LD('p5'); a.MULI(2); a.ADD(C(PER * 16)); a.ST('per4')
    a.LD('p5'); a.MULI(31); a.SHR(4); a.ADD(C(1311)); a.MUL(C(65536)); a.ADD('ph'); a.STW('ph')
    # ---- P12 Pressure: the steepest jet's launch speed (Q8), its apex 0.20 H .. 1.15 H
    a.LD('ap'); a.MUL(C(V0B)); a.SHR(16); a.ADD(C(V0A)); a.ST('v0')
    # ---- K2 Fan: the first jet's angle and the angle step a jet (Q32 turns)
    a.LD('a2'); a.MUL(C(491)); a.ADD(C(int(round(8 * DEG / 23)))); a.ST('ast'); a.LD(C(TH88)); a.ST('th')
    a.SKIP('LINE'); a.JMP('fdn')
    a.LD('a2'); a.MUL(C(10022)); a.ST('x1'); a.LD(C(int(round(74 * DEG)))); a.SUB('x1'); a.ST('th')
    a.LD('a2'); a.MUL(C(436)); a.ADD(C(int(round(10 * DEG / 23)))); a.ST('x1'); a.LDI(0); a.SUB('x1'); a.ST('ast')
    a.label('fdn')
    # ---- K1 Spread: s = k^2 (Q16); the nozzle offset of jet 0 and its step (virtual px Q4) -> real px
    a.LD('a1'); a.SHR(1); a.MUL('a1'); a.SHR(15); a.ST('sp')
    a.MULI(340); a.SHR(12); a.MUL(C(2849)); a.SHR(16); a.ST('dxv'); a.LDI(96); a.ST('x0v')
    a.SKIP('LINE'); a.JMP('sdn')
    a.LD('sp'); a.MULI(860); a.SHR(12); a.ADD(C(640)); a.ST('x0'); a.SUBI(960); a.MUL(C(2849)); a.SHR(16)
    a.ST('dxv'); a.LDI(0); a.SUB('x0'); a.ST('x0v')
    a.label('sdn')
    a.LD('x0v'); a.MUL('xsc'); a.SHR(15); a.ST('x0r'); a.LD('dxv'); a.MUL('xsc'); a.SHR(15); a.ST('dxr')
    # ---- K3 Width: 2 + 46 s^2 virtual px (Q8)
    a.LD('a3'); a.SHR(1); a.MUL('a3'); a.SHR(15); a.MUL(C(11776)); a.SHR(16); a.ADDI(512); a.ST('wq8')
    # ---- K6 Camera: the wind gain at the top (Q12: wind px Q2 = sum8 x gain >> 12)
    a.LD('a6'); a.SHR(6); a.MULI(1217); a.SHR(10); a.MUL('xsc'); a.SHR(15); a.ST('g0')
    # ---- the palette: the line engine's word, the film coefficients, the stops
    a.LD('pal'); a.MULI(2); a.SKIP('NLIGHT'); a.ADDI(1); a.ST('x0'); a.ADDI(PSHA); a.OUT('ADR'); a.IN('ROM')
    a.ST('psw'); a.LD('x0'); a.MULI(3); a.ADDI(COFA); a.ST('cb')
    a.LD('pal'); a.MULI(15); a.ADDI(PALA); a.ST('pb')

    # ---- the jets: 5 table words each from address 0; bp4 = the right-side nozzle W / 2 + x0 (real px Q4)
    a.IN('W'); a.MULI(8); a.ADD('x0r'); a.ST('bp4')
    a.LDI(0); a.OUT('TA'); a.ST('j'); a.ST('xp'); a.LD(C(32768)); a.ST('hf'); a.ST('fv')
    a.LD('pa'); a.ST('pja'); a.LD('ps'); a.ST('pjs'); a.LDI(0); a.SUB('ph'); a.STW('uj')
    a.label('jl')
    # launch angle (sway, clamped at 88 deg) and speed (sway): vx, vy (Q8)
    a.LD('pja'); a.CALL('SIN'); a.MUL(C(AA)); a.ADD('th'); a.SUB(C(TH88)); a.SKIP('LT'); a.LDI(0); a.ADD(C(TH88))
    a.ST('tj'); a.CALL('SIN'); a.ST('sn'); a.LD('tj'); a.ADD(C(QT)); a.CALL('SIN'); a.ST('cs')
    a.LD('pjs'); a.CALL('SIN'); a.MUL(C(AS)); a.SHR(15); a.ADD(C(32768)); a.MUL('fv'); a.SHR(15); a.MUL('v0')
    a.SHR(15); a.ST('v'); a.MUL('cs'); a.SHR(15); a.ST('vx'); a.LD('v'); a.MUL('sn'); a.SHR(15); a.ST('vy')
    # h' = width (1 + 0.6 t) (Q8); K1 = vx vy 2 / xs and HX = NIB h' / 2 x 2 / xs (real px, Q5)
    a.LD('wq8'); a.MUL('hf'); a.SHR(15); a.ST('hp')
    a.LD('vx'); a.MUL('vy'); a.SHR(11); a.MUL('xsc'); a.SHR(15); a.ST('k1')
    a.LD('hp'); a.MUL('xsc'); a.SHR(15); a.MUL(C(int(round(NIB / 16 * 65536)))); a.SHR(16); a.ST('hx')
    # word 0: K1P = (K1 + HX) / 8 << 16 | K1M = (K1 - HX) / 8 (real px Q2, rounded; K1M signed)
    a.LD('k1'); a.SUB('hx'); a.ADDI(4); a.SHR(3); a.SKIP('GE'); a.ADD(C(65536)); a.ST('x0')
    a.LD('k1'); a.ADD('hx'); a.ADDI(4); a.SHR(3); a.MUL(C(65536)); a.ADD('x0'); a.OUT('TD')
    # word 1: B8 = 8 (vy^2 - 2172) (clamped) << 16 | HY = 8 NIB h' (the nib's half-height NIB h' / 2, x 16)
    a.LD('vy'); a.MUL('vy'); a.SHR(13); a.SUB(C(8 * 2 * Y0))
    a.SUB(C(32767)); a.SKIP('LT'); a.LDI(0); a.ADD(C(32767)); a.MUL(C(65536)); a.ST('w1')
    a.LD('hp'); a.MUL(C(int(round(NIB / 32 * 65536)))); a.SHR(16); a.ADD('w1'); a.OUT('TD')
    # G = v / period: dash periods per unit of S (Q16); word 2: BP = the right-side nozzle (Q2, signed) << 16 | G
    a.LD('v'); a.ST('dn'); a.LD('per4'); a.ST('den'); a.CALL('DIV'); a.MULI(8); a.ST('gg')
    a.LD('bp4'); a.ADDI(10); a.SHR(2); a.MUL(C(65536)); a.ADD('gg'); a.OUT('TD')
    # word 3: the film R (26:18), G (17:9), B (8:0)
    a.LD('xp'); a.SHR(16); a.ST('x0'); a.MULI(3); a.ADD('pb'); a.ST('pi'); a.LD('x0'); a.MUL(C(65536)); a.ST('x1')
    a.LD('xp'); a.SUB('x1'); a.ST('pf')
    a.LDI(0); a.ST('c'); a.CALL('FILM'); a.MULI(256); a.MUL(C(1024)); a.ST('fw')
    a.LDI(1); a.ST('c'); a.CALL('FILM'); a.MULI(512); a.ADD('fw'); a.ST('fw')
    a.LDI(2); a.ST('c'); a.CALL('FILM'); a.ADD('fw'); a.OUT('TD')
    # word 4: phi0 = the dash phase at the apex (Q16 of a period) << 16: vy G - phase - 0.37 j (mod 1)
    a.LD('vy'); a.MUL('gg'); a.SHR(8); a.ST('x0'); a.LD('uj'); a.SHR(16); a.ADD('x0'); a.ST('x0')
    a.SHR(16); a.MUL(C(65536)); a.ST('x1'); a.LD('x0'); a.SUB('x1'); a.MUL(C(65536)); a.STW('x0')
    a.LD('vx'); a.MUL('xsc'); a.SHR(13); a.ADD('x0'); a.OUT('TD')
    # next jet
    a.LD('th'); a.SUB('ast'); a.ST('th')
    a.LD('pja'); a.ADD(C(DA)); a.STW('pja'); a.LD('pjs'); a.ADD(C(DS)); a.STW('pjs')
    a.LD('uj'); a.SUB(C(DJ)); a.STW('uj')
    a.LD('hf'); a.ADDI(855); a.ST('hf'); a.LD('fv'); a.SUBI(256); a.ST('fv')
    a.LD('xp'); a.ADD(C(11397)); a.ST('xp')
    a.LD('bp4'); a.ADD('dxr'); a.ST('bp4')
    a.LD('j'); a.ADDI(1); a.ST('j'); a.SUBI(NJ); a.SKIP('GE'); a.JMP('jl')

    # ---- the field's constants
    a.LDI(120); a.OUT('TA')
    a.IN('W'); a.MULI(8); a.ADDI(8); a.OUT('TD')
    a.LD('x0r'); a.MUL(C(65536)); a.ST('x0'); a.LD('dxr'); a.SKIP('GE'); a.ADD(C(65536)); a.ADD('x0'); a.OUT('TD')
    # sky (Gel): top (Q4) << 16 | step a row (Q4.12): step a virtual line x the raster's virtual lines a row
    a.LDI(0); a.ST('c')
    a.label('skl')
    a.LD('c'); a.MULI(2); a.ADDI(SKYA); a.ST('x2'); a.OUT('ADR'); a.IN('ROM'); a.ST('x0')
    a.LD('x2'); a.ADDI(1); a.OUT('ADR'); a.IN('ROM'); a.MUL('ys8'); a.SHR(14); a.SKIP('GE'); a.ADD(C(65536))
    a.ADD('x0'); a.SKIP('NLIGHT'); a.LDI(0); a.OUT('TD')
    a.LD('c'); a.ADDI(1); a.ST('c'); a.SUBI(3); a.SKIP('GE'); a.JMP('skl')
    # the line engine's word: shifts, Light, hash (from the palette), + dashed (bit 7)
    a.LD('duty'); a.SHR(7); a.SUBI(255); a.SKIP('LT'); a.LDI(0); a.ADDI(255); a.MULI(2); a.MUL(C(65536)); a.ST('x0')
    a.LD('p5'); a.SUBI(1); a.SKIP('LT'); a.LDI(128); a.SKIP('GE'); a.LDI(0); a.ADD('psw'); a.ADD('x0'); a.OUT('TD')
    # wind gain: top (Q12) and its decrease a row: 0.65 / 1080 of it a virtual line, x 2^8
    a.LD('g0'); a.MUL(C(65536)); a.ST('x0')
    a.LD('g0'); a.MUL('ys8'); a.SHR(4); a.MULI(158); a.SHR(14); a.ADD('x0'); a.OUT('TD')
    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
UC_DEPTH = 768                                   # two ROMs: words 0 .. 511 and 512 .. 767
assert len(UCODE) <= UC_DEPTH, len(UCODE)
assert len(_ASM.regs) <= TAB_BASE, (len(_ASM.regs), TAB_BASE)
UC_FULL = UCODE + [0xF001] * (UC_DEPTH - len(UCODE))
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF
for _i, _v in enumerate(TAB):
    RF_INIT[TAB_BASE + _i] = _v & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field arithmetic; fountain.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def emulate(inp, flags, rf=None, max_instr=600000, check=False):
    """inp: dict over INS names (K1 .. P12 raw 10-bit registers, YS, XS, W); flags: dict GLIDE, LINE, LIGHT.
    rf: the register file (list of 256 ints, updated in place; None = the power-up file).
    Returns (table: dict address -> 32-bit word, rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = 0; lr = 0; adr = 0; ta = 0
    table = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}
    cond = {1: 'GLIDE', 2: 'LINE', 3: 'LIGHT'}
    for _ in range(max_instr):
        w = UC_FULL[pc]; op = w >> 12; arg = w & 0xFFF
        npc = pc + 1
        clocks += 3
        if op in (0, 1, 2, 3):
            b = _sx(rf[arg & 255], 32)
        elif op in (4, 5, 6, 7):
            b = _sx(arg, 12)
        if op in (0, 4):
            acc = b
        elif op in (1, 5):
            acc = _sx(acc + b, 37)
        elif op in (2, 6):
            acc = _sx(acc - b, 37)
        elif op in (3, 7):
            if check:
                assert -(1 << 17) <= acc < (1 << 17) and -(1 << 17) <= b < (1 << 17), (pc, acc, b)
            acc = _sx(_sx(acc, 18) * _sx(b, 18), 37)
            clocks += 17
        elif op == 8:
            if check and pc not in _ASM.wrap:
                assert -(1 << 31) <= acc < (1 << 31), (pc, acc)
            rf[arg & 255] = acc & 0xFFFFFFFF
        elif op == 9:
            n = arg & 15
            if n == INS['ROM']:
                acc = _sx(rf[adr], 32)
            elif n in (10, 13, 14, 15):
                acc = 0
            else:
                acc = inp[inv[n]] & 0xFFFF
        elif op == 10:
            n = arg & 3
            if n == OUTS['ADR']:
                adr = acc & 255
            elif n == OUTS['TA']:
                ta = acc & 127
            elif n == OUTS['TD']:
                table[ta] = acc & 0xFFFFFFFF; ta = (ta + 1) & 127
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags[cond[c]])
            if arg & 8:
                t = not t
            if t:
                npc = pc + 2
        elif op == 13:
            npc = arg & 1023
        elif op == 14:
            lr = pc + 1; npc = arg & 1023
        else:
            if (arg & 3) == 0:
                npc = lr
            elif arg & 1:
                break
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return table, rf, clocks


def exp_table():
    out = []
    t = [int(round(1023 * 10 ** (-i / 64.0))) for i in range(257)]
    for i in range(256):
        d = t[i] - t[i + 1]
        assert 0 <= d < 64
        out.append(t[i] | (d << 10))
    return out


EXPT = exp_table()


def vhd_table(name, depth, width, vals, typ="unsigned"):
    digits = (width + 3) // 4
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    mask = (1 << width) - 1
    items = ['x"%0*X"' % (digits, v & mask) for v in vals]
    for i in range(0, len(items), 12):
        lines.append("        " + ", ".join(items[i:i + 12]) + ("," if i + 12 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by fountain.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package fountain_pkg is",
             vhd_table("C_FT_UCA", 512, 16, UC_FULL[:512], "std_logic_vector"),
             vhd_table("C_FT_UCB", 256, 16, UC_FULL[512:768], "std_logic_vector"),
             vhd_table("C_FT_RFI", 256, 32, RF_INIT, "std_logic_vector"),
             vhd_table("C_FT_EXP", 256, 16, EXPT, "std_logic_vector"),
             "end package fountain_pkg;", ""]
    with open(os.path.join(HERE, "fountain_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
