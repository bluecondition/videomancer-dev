#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
HOPF v0.1.0 (Tenbit) - build hook.  Writes hopf_pkg.vhd next to this file (pure python, the builder runs it with
the system python3).  The integer model (.tenbit_work/rb_hopf/imodel.py) imports this file and runs the same
microprogram through emulate(), so the per-field arithmetic has one source.

Package contents:
  C_HO_UCA/B/C  512 x 16 each: the per-field microprogram (PROGRAM below), and at the top of UCC the tables
                read by IN ROM (quarter sine, acos, saturation, base width, ink density; 17 entries each)
  C_HO_RFI   256 x 32  the engine's register file at power-up (glides at the TOML defaults, constants)
  C_HO_TONE  256 x 16  the pixel side's tone table: E(i) = 1023 exp(-1.2 i / 32) (bits 9:0) and the chroma gain
                       G(i) = (1 - E) / (1.2 i / 32) x 63 (bits 15:10)

The per-field engine is Fountain's (Hardline flute's) accumulator machine, extended:
  - MUL r,s: ACC = (ACC(23:0) x RF(23:0)) >> SHT[s] (signed, a 49-bit accumulator; 24 + s clocks); MULI too
  - register operands are RF[arg(7:0) + X] when arg(8) is set (OUT X loads the index register)
  - ALU2 r,f (f = arg 11:9): MIN, MAX, CLS (clip to +-r), DIV (ACC = sign(ACC) min(floor(|ACC| 2^16 / r),
    2^31 - 1), 47 steps); SPC: RET, HALT, NEG, ABS, SQRT (ACC = floor(sqrt(ACC)), 0 <= ACC < 2^36, 18 steps)
  - SHR n with arg bit 5 shifts left; JMP with arg bit 11 jumps when ACC < 0, CALL with it jumps when
    ACC >= 0 (no link); CALL / RET use a two-deep return stack (the program nests two); 11-bit addresses (1536 words)
  - IN ROM reads the microcode memory at ADR (16 bits, sign-extended) and steps ADR
  - OUT PR writes the line engine's per-field registers
Per ring it writes six words into the idle bank of the ring table (the banks swap when the engine has finished:
one field at HD, two or three at SD):
  W0  cy1 (31:17, Q2 virtual lines from the top, signed) | h1 (16:3, Q2) | flags (2:0): bit 0 = the dash sense
  W1  dcy (31:20, Q2 signed: ellipse 2's centre - ellipse 1's) | h2 (19:6, Q2)
  W2  cx1 (31:16, Q2 real px, signed) | cx2 (15:0, the same for ellipse 2: cx1 + dcx, wrapped to 16 bits)
  W3  k1_1 (31:15, Q10 real px a virtual line, signed) | g1 (14:0, Q9)
  W4  k1_2 | g2 (the same for ellipse 2)
  W5  Y (31:24) | U (23:16, signed) | V (15:8, signed) deposits | dk (7:4): the dash period 2^dk virtual lines
A ring is the XOR of its two ellipses on every line: x = cx + k1 Y +- g sqrt(h^2 - Y^2), Y = y - cy (virtual
lines).  Rings: ellipse 1 / 2 = the tube's outer / inner ellipse (semi-axes +- the half-width, the same centre).
Ribbons: the fibres at phi -+ d / 2.  The geometry: every fibre is an exact circle on S^3; the 4-D turn, the
stereographic projection and the view make one projective map K (3 x 4, per field), so its image is the conic
D |(a, b)| = 1 - r . (a, b) in the frame (a, b) = P^-1 (u, v): centre -P r / Delta, shape M = G G^T with
G = [P / sqrt(Delta) | c], Delta = D^2 - |r|^2 (hopf notes.md).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

DIST = 6.6
NREC = 85                                   # ring records a bank (6 words each: 510 of the bank's 512)
DEFAULTS = dict(k1=1, k2=960, k3=563, k4=491, k5=327, k6=1023, p12=859)   # K1 = the label index (Nested)
NEST_LAT = (0.42, 0.92, 1.42, 1.92)
NEST_CNT = (12, 16, 22, 30)
GOLDEN = math.pi * (3 - math.sqrt(5))
HOLD = 96                                   # glides rest within 1.5 counts
GLIDE = 4                                   # 4/16 of the gap a field
GAIN_L = 0.80                               # Light: light units a ring (the concept's 0.55 + its glow)
GAIN_I = 0.55 * 1.6                         # Ink: density units a ring (the concept's)
CELL_L = 128.0                              # Y cell units per light unit (the tone table reads S >> 2 in 1/32 steps)
CELL_C = 16.0                               # chroma cell units per light unit
LN10_12 = math.log(10) / 1.2                # Ink densities into the Light table's units
RATES = dict(drift=1 / 40.0, wob=1 / 23.0, az=1 / 90.0, flow=1 / 0.9)   # turns (periods) a second
WOB = 0.35                                  # the 4-D wobble's amplitude (rad)
TICK = 1.0 / 16384                          # IN TM ticks (s)

# ---------------------------------------------------------------------------------------------------------
# assembler
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, AL2=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
AL2F = dict(MIN=0, MAX=1, CLS=2, DIV=3)
SPCF = dict(RET=0, HALT=1, NEG=2, ABS=3, SQRT=4)
SHT = (0, 10, 12, 14, 15, 16, 20, 21)       # MUL post-shifts (arg 11:9)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, XS=9, CAML=10, ROM=11, W=12, TM=13, CAMH=14, ZERO=15)
CONDS = dict(LT=0, ICE=1, RIB=2, INK=3, GE=8, NICE=9, NRIB=10, NINK=11)
OUTS = dict(ADR=0, TA=1, TD=2, PR=6, X=7)
PRS = dict(NR=0, FP=1, CLO=2, CRG=3, CK=4)   # OUT PR index (arg bits 6:3)


class Asm:
    def __init__(self):
        self.code = []
        self.labels = {}
        self.regs = {}
        self.init = {}
        self.nl = 0
        self.nreg = 0
        self.wrap = set()

    def reg(self, name, init=0):
        if name not in self.regs:
            self.regs[name] = self.nreg
            self.nreg += 1
            self.init[name] = init
        return self.regs[name]

    def _r(self, r):
        if isinstance(r, tuple):
            assert r[0] == 'X' and 0 <= r[1] < 256, r
            return 0x100 | r[1]
        return self.reg(r)

    def new(self):
        self.nl += 1
        return "_L%d" % self.nl

    def label(self, name):
        assert name not in self.labels, name
        self.labels[name] = len(self.code)

    def emit(self, op, arg=0):
        self.code.append((op, arg))

    def STW(self, r):
        self.wrap.add(len(self.code))
        self.emit("ST", self._r(r))

    def MUL(self, r, sh=0):
        self.emit("MUL", self._r(r) | (SHT.index(sh) << 9))

    def MIN(self, r):
        self.emit("AL2", self._r(r))

    def MAX(self, r):
        self.emit("AL2", self._r(r) | (AL2F['MAX'] << 9))

    def CLS(self, r):
        self.emit("AL2", self._r(r) | (AL2F['CLS'] << 9))

    def DIV(self, r):
        self.emit("AL2", self._r(r) | (AL2F['DIV'] << 9))

    def JLT(self, l):
        self.emit("JMP", ('c', l))

    def JGE(self, l):
        self.emit("CALL", ('c', l))

    def SHL(self, n):
        assert 1 <= n <= 31
        self.emit("SHR", 32 | n)

    def __getattr__(self, op):
        if op in ("LD", "ADD", "SUB", "ST"):
            return lambda r: self.emit(op, self._r(r))
        if op in ("LDI", "ADDI", "MULI"):
            def f(i):
                assert -2048 <= i <= 2047, i
                self.emit(op, i & 0xFFF)
            return f
        if op == "IN":
            return lambda n: self.emit(op, INS[n])
        if op == "OUT":
            def f(n, i=0):
                self.emit(op, OUTS[n] | (i << 3))
            return f
        if op == "SHR":
            def f(n):
                assert 1 <= n <= 31
                self.emit(op, n)
            return f
        if op == "SKIP":
            return lambda c: self.emit(op, CONDS[c])
        if op in ("JMP", "CALL"):
            return lambda l: self.emit(op, l)
        if op in SPCF:
            return lambda: self.emit("SPC", SPCF[op])
        raise AttributeError(op)

    def words(self):
        out = []
        for op, arg in self.code:
            if isinstance(arg, tuple) and arg[0] == 'c':
                arg = 0x800 | self.labels[arg[1]]
            elif isinstance(arg, str):
                arg = self.labels[arg]
            out.append((OPC[op] << 12) | (arg & 0xFFF))
        return out

    def const(self, v):
        v = int(v)
        n = 'C%d' % v if v >= 0 else 'CM%d' % (-v)
        self.reg(n, v)
        return n


# ---------------------------------------------------------------------------------------------------------
# the engine's tables (the top of the microcode memory; IN ROM reads UC[ADR], ADR steps)
# ---------------------------------------------------------------------------------------------------------
def _sat(lat):
    return 0.35 + 0.55 * math.sin(math.pi * min(max(lat * 1.15, 0.0), 1.0)) ** 0.7


def _t16(vals):
    out = [int(round(v)) for v in vals]
    assert all(-32768 <= v < 32768 for v in out), out
    return out


SINT = _t16([min(32768 * math.sin(math.pi / 2 * i / 16), 32767) for i in range(17)])
ACOST = _t16([min(32768 * math.acos(min(max(2 * i / 16 - 1, -1), 1)) / math.pi, 32767) for i in range(17)])
SATT = _t16([32767 * _sat(i / 16) for i in range(17)])
HWT = _t16([2048 * 1.2 * (0.9 + 9.0 * (i / 16) ** 1.6) for i in range(17)])  # base half-width Q11 vpx (x 1.2: no glow)
INKT = _t16([4096 * (-math.log10(0.85 * (i / 16) + 0.02) + 0.10) for i in range(17)])   # Q12 density
TAB = SINT + ACOST + SATT + HWT + INKT
UC_DEPTH = 1536
TAB_BASE = UC_DEPTH - len(TAB)
SINA = TAB_BASE
ACOSA = SINA + 17
SATA = ACOSA + 17
HWA = SATA + 17
INKA = HWA + 17

Q32 = 1 << 32
QT = 1 << 30


# ---------------------------------------------------------------------------------------------------------
# the per-field microprogram.  Formats: Q20 = 2^20 per unit; angles Q32 turns (wrapping); f-normalised screen
# units (vpx / f) for the ring geometry.
# ---------------------------------------------------------------------------------------------------------
FPAR = ('cnt', 'x0', 'dx', 'p0', 'dp', 'hd', 'kd', 'lo')     # a ring family (kind 0 latitude, 1 acos z, 2 fig-8)
KCOL = (0, 3, 2, 1)                 # the K rows' column order in the register file: every rotation pair adjacent
KP = {c: i for i, c in enumerate(KCOL)}


def PROGRAM():
    a = Asm()
    C = a.const
    D = DEFAULTS
    # fixed blocks first (read through X): the four ring families, the four rows of K, the two ellipses
    FB = a.reg('F0cnt')
    for fi in range(4):
        for p in FPAR:
            a.reg('F%d%s' % (fi, p))
    KB = a.reg('Ku0')
    for row in ('Ku', 'Kv', 'Kw', 'R4'):
        for c in KCOL:
            a.reg('%s%d' % (row, c))
    HB = a.reg('h_1')
    for r in ('k_1', 'g_1', 'h_2', 'k_2', 'g_2'):
        a.reg(r)
    for n, k in (('1', 'k1'), ('2', 'k2'), ('3', 'k3'), ('4', 'k4'), ('5', 'k5'), ('6', 'k6'), ('p', 'p12')):
        a.reg('a' + n, D[k] * 64)
    a.reg('mode', D['k1']); a.reg('fc', 0); a.reg('tmp', 0)
    for r in ('phw', 'pha', 'phf', 'phd0', 'phd1', 'phd2', 'phd3'):
        a.reg(r, 0)
    a.reg('clo', 0); a.reg('chi', 0)
    # three overlays that are never live together: per-field setup / inside CONIC / after CONIC (per ring)
    pools = (('sA', 'cA', 'sW', 'cW', 'sT', 'cT', 'sZ', 'cZ', 'sE', 'cE', 'ang', 'wb', 'w3', 'az', 'el', 'rc', 'rs',
              'zm', 'crg', 'dt', 'a1o', 'inv_n', 'dpn', 'lt', 'aa', 'gd'),
             ('p0', 'q0', 'r0', 'al', 'p1', 'q1', 'r1', 'be', 'prx', 'pry', 'sdl', 'isd', 'gx0', 'gx1', 'gy0', 'gy1',
              'isz', 'nx0', 'ny0', 'nx1', 'ny1', 'nx2', 'ny2', 'xc0', 'xc1', 'xc2', 'rho', 'den'),
             ('wh', 'apb', 'tt', 'w2', 'tab', 'wa', 'omy', 'omx', 'oab', 'lam', 'cy1', 'dcy', 'cx1', 'dcx', 'cY', 'cU',
              'cV', 'h6', 'cR', 'cG', 'cB', 'sat', 'val', 'fog', 'dY', 'dU', 'dV', 'dk'))
    base = [a.reg('_ov%d' % i) for i in range(max(len(q) for q in pools))]
    for q in pools:
        for i, nm in enumerate(q):
            a.regs[nm] = base[i]; a.init[nm] = 0
    Z = C(0)
    HALF = C(-(1 << 31))                # half a turn (and 2^31 for the sine's fold)

    def mul(r, sh=0):
        best = max(s for s in SHT if s <= sh)
        a.MUL(r, best)
        if sh > best:
            a.SHR(sh - best)

    def dot(dst, terms, sh):
        for j, (x, y) in enumerate(terms):
            a.LD(x); mul(y, sh)
            if j:
                a.ADD('t0')
            if j < len(terms) - 1:
                a.ST('t0')
        if dst:
            a.ST(dst)

    def clampv(lo, hi):
        a.MAX(C(lo)); a.MIN(C(hi))

    def divide(den):
        """ACC = sign(ACC) |ACC| 2^16 / den"""
        a.DIV(den)

    def scale(k):
        """ACC = ACC x k (k real, |k| < 128)"""
        a.MUL(C(round(k * 65536)), 16)

    a.JMP('main')

    # ---- COS / SIN: ACC = 32768 sin(2 pi t / 2^32), t = ACC (wrapped to 32 bits): the quarter table, folded
    a.label('COS')
    a.ADD(C(QT))
    a.label('SIN')
    a.STW('st'); a.LDI(SINA); a.ST('tb')
    a.LD('st'); a.ABS(); a.SUB(C(QT)); a.ABS(); a.NEG(); a.ADD(C(QT)); a.SHR(14)
    a.CALL('TLU'); a.ST('tr'); a.LD('ti'); a.ADDI(-2048); a.ADDI(-2048); a.NEG(); a.MUL('ti')
    a.MULI(round((math.pi / 32) ** 2 / 2 * 2 ** 18)); a.SHR(18); a.MUL('tr', 21); a.SHR(3); a.ADD('tr'); a.ST('tr')
    a.LD('st'); a.JLT('sneg'); a.LD('tr'); a.RET()
    a.label('sneg')
    a.LD('tr'); a.NEG(); a.RET()

    # ---- TLU: ACC = table tb (17 entries) at x = ACC (Q16, 0 .. 65536), linear between entries; ti = the fraction
    a.label('TLU')
    a.ST('tx'); a.SHR(12); a.ST('ti'); a.ADD('tb'); a.OUT('ADR'); a.IN('ROM'); a.ST('tv'); a.IN('ROM'); a.SUB('tv')
    a.ST('td'); a.LD('ti'); a.SHL(12); a.NEG(); a.ADD('tx'); a.ST('ti'); a.MUL('td', 12); a.ADD('tv'); a.RET()

    # ---- HG: knob glide (Fountain's).  In: ACC = knob (0 .. 1023), aa = its glide (Q6).  Out: ACC = new glide
    a.label('HG')
    a.MULI(64); a.SUB('aa'); a.ST('gd'); a.ABS(); a.ADDI(-HOLD); a.JLT('hgz')
    a.LD('gd'); a.MULI(GLIDE); a.SHR(4); a.ADD('aa'); a.RET()
    a.label('hgz')
    a.LD('aa'); a.RET()

    # ---- DOTA / DOTB: ACC = row . A, row . B (Q20); X = the row's base
    a.label('DOTA')
    dot(None, [('A0', ('X', KP[0])), ('A1', ('X', KP[1])), ('A2', ('X', KP[2]))], 20); a.RET()
    a.label('DOTB')
    dot(None, [('B0', ('X', KP[0])), ('B1', ('X', KP[1])), ('B3', ('X', KP[3]))], 20); a.RET()

    # ---- ROT4: ACC = row 0's position p; for the four rows (stride 4): (x, y) = (X+0, X+1) ->
    #      (x c + y s, y c - x s), c = rc, s = rs (Q15)
    a.label('ROT4')
    a.ST('t3'); a.LDI(3); a.ST('aa')
    a.label('rotl')
    a.LD('t3'); a.OUT('X')
    a.LD(('X', 0)); a.MUL('rc', 15); a.ST('t1'); a.LD(('X', 1)); a.MUL('rs', 15); a.ADD('t1'); a.ST('t2')
    a.LD(('X', 1)); a.MUL('rc', 15); a.ST('t1'); a.LD(('X', 0)); a.MUL('rs', 15); a.NEG(); a.ADD('t1')
    a.ST(('X', 1)); a.LD('t2'); a.ST(('X', 0))
    a.LD('t3'); a.ADDI(4); a.ST('t3'); a.LD('aa'); a.ADDI(-1); a.ST('aa'); a.JGE('rotl'); a.RET()

    # ---- FDEF: a family's defaults (X = its base): n rings on the torus latitude, drift 0, hand +1
    a.label('FDEF')
    a.LD('n'); a.ST(('X', 0)); a.LD('lt'); a.ST(('X', 1)); a.LD('phd0'); a.ST(('X', 3)); a.LD('dpn')
    a.ST(('X', 4)); a.LDI(1); a.ST(('X', 5)); a.LDI(0); a.ST(('X', 2)); a.ST(('X', 6)); a.ST(('X', 7)); a.RET()

    # ---- CONIC: A (A0 A1 A2) and B (B0 B1 B3), Q20 -> the fibre's screen ellipse, f-normalised:
    #      cxn cyn (Q20), del (Delta Q22), sz = s = sqrt(tr M) (Q15), my = Myy / s^2, mx = Mxy / s^2,
    #      ab = sqrt(det M) / s^2 (Q20), xc2 (the turn's sense), fz (the fog's depth term, Q16); ok = 1 if drawn
    a.label('CONIC')
    for fn, dsts in (('DOTA', ('p0', 'q0', 'r0', 'al')), ('DOTB', ('p1', 'q1', 'r1', 'be'))):
        for row, dst in enumerate(dsts):
            a.LDI(KB + 4 * row); a.OUT('X'); a.CALL(fn); a.ST(dst)
    a.LDI(0); a.ST('ok')
    # Delta (Q22) = D^2 - r0^2 - r1^2; drawable when Delta > 0.02 D^2
    dot(None, [('r0', 'r0'), ('r1', 'r1')], 18); a.NEG(); a.ADD(C(round(DIST * DIST * 2 ** 22))); a.ST('del')
    a.ADD(C(-round(0.02 * DIST * DIST * 2 ** 22))); a.SKIP('GE'); a.RET()
    a.LD('del'); a.SHL(8); a.SQRT(); a.ST('sdl')                                # sqrt(Delta) Q15
    dot('prx', [('r0', 'p0'), ('r1', 'p1')], 14)                               # P r (Q26)
    dot('pry', [('r0', 'q0'), ('r1', 'q1')], 14)
    a.LD(C(1 << 19)); divide('sdl'); a.ST('isd')                                # 1 / sqrt(Delta) Q20
    # centre (Q20) = -P r / Delta, |c| < 5.4
    for src, dst in (('prx', 'cxn'), ('pry', 'cyn')):
        a.LD(src); a.NEG(); divide('del'); a.ST(dst)
        a.ABS(); a.ADD(C(-round(5.4 * 2 ** 20))); a.SKIP('LT'); a.RET()
    # G rows (Q20): gx = (p0, p1) / sqrt(Delta) | cx ; gy = (q0, q1) / sqrt(Delta) | cy  (M = G G^T)
    for src, dst in (('p0', 'gx0'), ('p1', 'gx1'), ('q0', 'gy0'), ('q1', 'gy1')):
        a.LD(src); mul('isd', 20); a.ST(dst)
    # s = sqrt(tr M) (Q15): the sum in Q25, the root of Q30; tiny rings (s < 0.006) dropped
    dot(None, [('gx0', 'gx0'), ('gx1', 'gx1'), ('gy0', 'gy0'), ('gy1', 'gy1'), ('cxn', 'cxn'), ('cyn', 'cyn')], 15)
    a.SHL(5); a.SQRT(); a.ST('sz'); a.ADDI(-200); a.SKIP('GE'); a.RET()
    a.LD(C(16383)); divide('sz'); a.ST('isz')                                 # 1 / s, Q15
    for i, (gx, gy) in enumerate((('gx0', 'gy0'), ('gx1', 'gy1'), ('cxn', 'cyn'))):
        a.LD(gx); mul('isz', 15); a.ST('nx%d' % i); a.LD(gy); mul('isz', 15); a.ST('ny%d' % i)   # G / s, Q20
    # the normalised moments: Myy' = |gy|^2, Mxy' = gx . gy, sqrt(det') = |gx x gy| (Q20)
    dot('my', [('ny0', 'ny0'), ('ny1', 'ny1'), ('ny2', 'ny2')], 20)
    dot('mx', [('nx0', 'ny0'), ('nx1', 'ny1'), ('nx2', 'ny2')], 20)
    for dst, (i, j) in (('xc0', (1, 2)), ('xc1', (2, 0)), ('xc2', (0, 1))):
        a.LD('nx%d' % j); mul('ny%d' % i, 20); a.ST('t1'); a.LD('nx%d' % i); mul('ny%d' % j, 20); a.SUB('t1')
        a.ST(dst)
    dot(None, [('xc0', 'xc0'), ('xc1', 'xc1'), ('xc2', 'xc2')], 10)
    a.SHL(6); a.SQRT(); a.SHL(2); a.ST('ab')
    # fog depth term z = (al r0 + be r1 + D rho^2) / (1 - rho^2) (Q16), rho^2 = al^2 + be^2
    dot('rho', [('al', 'al'), ('be', 'be')], 20)
    a.NEG(); a.ADD(C(1 << 20)); a.ST('den'); a.ADDI(-64); a.JLT('fgz')
    dot('t1', [('al', 'r0'), ('be', 'r1')], 20); a.LD('rho'); scale(DIST); a.ADD('t1')
    divide('den'); a.JMP('fgd')
    a.label('fgz')
    a.LD(C(1 << 24))
    a.label('fgd')
    a.ST('fz'); a.LDI(1); a.ST('ok'); a.RET()

    # ---- ELL: sz (s, Q15), my (Myy', Q20), mx (Mxy', Q20), ab (sqrt det', Q20) -> the line form at X, in the
    #      record's units: X+0 = h = f s sqrt(Myy') (Q2 vpx), X+1 = k1 = sx Mxy' / Myy' (Q10 real px a line),
    #      X+2 = g = sx sqrt(det') / Myy' (Q9)
    a.label('ELL')
    a.LD('my'); a.SHL(10); a.SQRT(); a.MUL('sz', 15); a.MUL('ff', 16); a.MIN(C(16383)); a.ST(('X', 0))
    a.LD('mx'); divide('my'); a.CLS(C(round(63.9 * 65536))); a.MUL('sx', 21); a.ST(('X', 1))
    a.LD('ab'); divide('my'); a.MIN(C(64 << 16)); a.MUL('sx', 21); a.SHR(1); a.MIN(C(32700)); a.ST(('X', 2))
    a.RET()

    # =====================================================================================================
    a.label('main')
    # ---- time: dt = ticks since the last run (a 16-bit counter); phases (Q32 turns) advance dt x rate
    a.IN('TM'); a.ST('t0'); a.SUB('tmp'); a.SKIP('GE'); a.ADD(C(65536)); a.ST('dt'); a.LD('t0'); a.ST('tmp')
    for ph, rate in (('phw', RATES['wob']), ('pha', RATES['az']), ('phf', RATES['flow']),
                     ('phd0', RATES['drift']), ('phd1', RATES['drift'] * 0.82), ('phd2', RATES['drift'] * 0.64),
                     ('phd3', RATES['drift'] * 0.46)):
        a.LD('dt'); a.MUL(C(round(rate * TICK * Q32))); a.ADD(ph); a.STW(ph)
    # ---- glides
    a.LD('a1'); a.ST('a1o')
    for inp, n in (('K1', '1'), ('K2', '2'), ('K3', '3'), ('K4', '4'), ('K5', '5'), ('K6', '6'), ('P12', 'p')):
        a.LD('a' + n); a.ST('aa'); a.IN(inp); a.CALL('HG'); a.ST('a' + n)
    # ---- K1 Mode: for the first 15 fields after load the register may hold the TOML default's label INDEX
    #      (0 .. 7): decode it as one; after that the mode is held until the knob moves (its held glide changes),
    #      then eight zones of the position (0 and 1023 included: no hysteresis at the ends)
    a.LD('fc'); a.ADDI(-15); a.JGE('mmv')
    a.LD('fc'); a.ADDI(1); a.ST('fc')
    a.IN('K1'); a.ADDI(-8); a.JGE('mzn'); a.IN('K1'); a.JMP('mst')
    a.label('mmv')
    a.LD('a1'); a.SUB('a1o'); a.ABS(); a.ADDI(-1); a.JLT('mdn')
    a.label('mzn')
    a.IN('K1'); a.SHR(7)
    a.label('mst')
    a.ST('mode')
    a.label('mdn')

    # ---- per-field scalars
    # 24 .. 85 rings (SD, XS 4: 24 .. 44; 16 (n + 4) clocks of its 858-clock line)
    a.IN('XS'); a.ADDI(-4); a.JGE('nsd')
    a.LD('a2'); a.MULI(62); a.JMP('nmu')
    a.label('nsd')
    a.LD('a2'); a.MULI(21)
    a.label('nmu')
    a.SHR(16); a.ADDI(24); a.ST('n')
    # zoom (Q8): 4.5 on Torus (0) and Villarceau (7)
    a.LDI(256); a.ST('zm'); a.LD('mode'); a.ADDI(-1); a.JLT('zm2'); a.ADDI(-6); a.SKIP('GE')
    a.JMP('zm1')
    a.label('zm2')
    a.LDI(1152); a.ST('zm')
    a.label('zm1')
    # f (Q3 vpx) = 1700 zoom (1 + 0.5 v^2); sx (Q15) = 2 / xs real px a vpx; fx = f sx (Q3)
    a.LD('a5'); mul('a5', 17); a.ADD(C(65536)); a.ST('t0')
    a.LD('zm'); a.MULI(425); a.SHR(3); a.MUL('t0', 16); a.ST('ff')
    a.IN('XS'); a.ST('t1'); a.LDI(1); a.DIV('t1'); a.ST('sx'); a.MUL('ff', 15); a.ST('fx')
    # base half-width (Q11 vpx) from K4
    a.LDI(HWA); a.ST('tb'); a.LD('a4'); a.CALL('TLU'); a.ST('hwb')
    # the tube's least half-width (Q11 vpx) = 0.6 XS = 1.2 real rows (progressive), so a band is never under
    # ~2 rows at a tangent (no single-row runs) and stays continuous on the coarse SD field rows
    a.IN('XS'); a.MULI(1229); a.ST('wmn')
    # overlap guard (Q16): deposits x min(1, 1.6 x the default's n hw / (n hw)), so 85 fat rings cannot wrap the
    # 12-bit luma / 8-bit chroma cell sums
    a.LD('n'); a.MUL('hwb'); a.ST('t1')
    a.LD(C(round(1.6 * 82 * 2048 * 1.2 * (0.9 + 9.0 * (491 / 1023) ** 1.6)))); a.DIV('t1'); a.MIN(C(65536))
    a.ST('grd')
    # angles (Q32 turns): turn = P12 x a quarter; wobble; azimuth 0.35 rad + orbit; elevation 8 + 70 v deg
    a.LD('ap'); a.SHL(14); a.STW('ang')
    a.LD('phw'); a.CALL('SIN'); a.MUL(C(round(WOB / (2 * math.pi) * 2 ** 17))); a.STW('wb')
    a.SHR(8); a.MULI(77); a.STW('w3')                                               # 0.3 wob
    a.LD(C(round(0.35 / (2 * math.pi) * Q32))); a.ADD('pha'); a.STW('az')
    a.LD('a5'); a.MUL(C(round(70 / 360 * 65536))); a.ADD(C(round(8 / 360 * Q32))); a.STW('el')
    for nm, ang in (('A', 'ang'), ('W', 'wb'), ('T', 'w3'), ('Z', 'az'), ('E', 'el')):
        a.LD(ang); a.CALL('SIN'); a.ST('s' + nm); a.LD(ang); a.CALL('COS'); a.ST('c' + nm)
    # L rows (Q20): Lu = (ca, -sa, 0, 0), Lv = -(sa se, ca se, ce, 0), Lw = (sa ce, ca ce, -se, -D), R4 = e4
    a.LD('cZ'); a.MULI(32); a.ST('Ku0'); a.LD('sZ'); a.MULI(-32); a.ST('Ku1')
    a.LDI(0)
    for r in ('Ku2', 'Ku3', 'Kv3', 'R40', 'R41', 'R42'):
        a.ST(r)
    a.LD('sZ'); a.MUL('sE', 10); a.NEG(); a.ST('Kv0'); a.LD('cZ'); a.MUL('sE', 10); a.NEG(); a.ST('Kv1')
    a.LD('cE'); a.MULI(-32); a.ST('Kv2')
    a.LD('sZ'); a.MUL('cE', 10); a.ST('Kw0'); a.LD('cZ'); a.MUL('cE', 10); a.ST('Kw1')
    a.LD('sE'); a.MULI(-32); a.ST('Kw2'); a.LD(C(-round(DIST * 2 ** 20))); a.ST('Kw3')
    a.LD(C(1 << 20)); a.ST('R43')
    # rows x rot4(a, 0, 3) rot4(wob, 1, 2) rot4(0.3 wob, 2, 3): (ri, rj) -> (ri c + rj s, rj c - ri s)
    for (ci, cj, cn, sn) in ((0, 3, 'cA', 'sA'), (1, 2, 'cW', 'sW'), (2, 3, 'cT', 'sT')):
        pi_, pj = KP[ci], KP[cj]
        a.LD(cn); a.ST('rc'); a.LD(sn)
        if pj < pi_:
            a.NEG()
        a.ST('rs'); a.LDI(KB + min(pi_, pj)); a.CALL('ROT4')
    # ribbons: the half-offset d / 2 = 0.03 (0.6 + 1.6 t) rad, in turns
    a.LD('a4'); scale(1.6); a.ADD(C(round(0.6 * 65536))); a.MUL(C(round(0.03 / (2 * math.pi) * 65536)))
    a.ST('rbd')

    # ---- the camera's auto-range: the field's cell min / max (IN CAMH, CAML: 4 x the cell means), glided 1/4;
    #      a range under 48 / 1023 is no picture (every ring keeps its width)
    a.IN('CAMH'); a.MULI(64); a.SUB('chi'); a.SHR(2); a.ADD('chi'); a.ST('chi')
    a.IN('CAML'); a.MULI(64); a.SUB('clo'); a.SHR(2); a.ADD('clo'); a.ST('clo')
    a.LD('chi'); a.SUB('clo'); a.SHR(6); a.ST('crg'); a.ADDI(-48); a.JLT('cflat')
    a.LDI(256); divide('crg'); a.SHR(6); a.OUT('PR', PRS['CRG'])                     # 2^18 / range
    a.LD('clo'); a.SHR(6); a.OUT('PR', PRS['CLO']); a.LD('a6'); a.SHR(10); a.OUT('PR', PRS['CK']); a.JMP('cdn')
    a.label('cflat')
    a.LDI(0); a.OUT('PR', PRS['CK'])
    a.label('cdn')
    a.LD('phf'); a.SHR(24); a.OUT('PR', PRS['FP'])                                # flow phase, Q8 of a dash

    # ---- the modes: up to four ring families (FPAR), defaults from FDEF
    a.LD(C(65536)); a.DIV('n'); a.ST('dpn')         # 2^32 / n
    a.LDI(1); a.DIV('n'); a.ST('inv_n')             # 2^16 / n
    a.LD('a3'); scale(1.6 / math.pi); a.ADD(C(round(0.55 / math.pi * 65536))); a.ST('lt')   # torus latitude
    for fi in range(4):
        a.LDI(FB + 8 * fi); a.OUT('X'); a.CALL('FDEF')
    a.LD('mode'); a.ADDI(-4); a.JGE('mhi'); a.ADDI(2); a.JGE('m23'); a.ADDI(1); a.JGE('md1'); a.JMP('md0')
    a.label('m23')
    a.ADDI(-1); a.JGE('md3'); a.JMP('md2')
    a.label('mhi')
    a.ADDI(-2); a.JGE('m67'); a.ADDI(1); a.JGE('md5'); a.JMP('md4')
    a.label('m67')
    a.ADDI(-1); a.JGE('md7'); a.JMP('md6')
    GOLD = round(GOLDEN / (2 * math.pi) * Q32)
    # Torus: the defaults
    a.label('md0')
    a.LDI(1); a.JMP('mdone')
    # Nested: four tori (latitudes spread about 0.12, counts scaled by n / 82, every other half a step on,
    # each drifting at its own rate)
    a.label('md1')
    a.LD('a3'); scale(0.8); a.ADD(C(round(0.6 * 65536))); a.ST('t3')
    for j in range(4):
        a.LD('t3'); scale((NEST_LAT[j] - 0.12) / math.pi); a.ADD(C(round(0.12 / math.pi * 65536)))
        a.ST('F%dx0' % j)
        a.LD('n'); a.MULI(round(NEST_CNT[j] / 82 * 1024)); a.ADDI(512); a.SHR(10); a.ST('F%dcnt' % j)
        a.LD(C(65536)); a.DIV('F%dcnt' % j); a.ST('F%ddp' % j)
        if j == 1:
            a.SHR(1)
        elif j == 3:
            a.SHR(1); a.ADD('F%ddp' % j)
        if j:
            a.ADD('phd%d' % j)
        else:
            a.LD('phd0')
        a.STW('F%dp0' % j)
    a.LDI(4); a.JMP('mdone')
    # Fibonacci: z from (1 - 1/n) zs down in steps of 2 zs / n, zs = 0.55 + 0.45 s; golden angle
    a.label('md2')
    a.LD('a3'); scale(0.45); a.ADD(C(round(0.55 * 65536))); a.ST('t3'); a.MUL('inv_n', 16); a.ST('t1')
    a.NEG(); a.ADD('t3'); a.ST('F0x0'); a.LD('t1'); a.MULI(-2); a.ST('F0dx')
    a.LD(C(GOLD // 2)); a.ADD('phd0'); a.STW('F0p0'); a.LD(C(GOLD)); a.ST('F0dp'); a.LDI(1); a.ST('F0kd')
    a.JMP('mdone')
    # Meridian: latitudes 0.12 .. pi - 0.12, alternate sides
    a.label('md3')
    a.LD('inv_n'); scale((math.pi - 0.24) / math.pi); a.ST('F0dx'); a.SHR(1)
    a.ADD(C(round(0.12 / math.pi * 65536))); a.ST('F0x0'); a.LD(HALF); a.ST('F0dp'); a.LDI(1); a.JMP('mdone')
    # Spiral: latitudes 0.15 .. pi - 0.15, (1.5 + 3 s) turns
    a.label('md4')
    a.LD('inv_n'); scale((math.pi - 0.3) / math.pi); a.ST('F0dx'); a.SHR(1)
    a.ADD(C(round(0.15 / math.pi * 65536))); a.ST('F0x0')
    a.LD('a3'); scale(3.0); a.ADD(C(round(1.5 * 65536))); a.MUL('inv_n'); a.STW('F0dp')    # Q32 turns a ring
    a.SHR(1); a.ADD('phd0'); a.STW('F0p0'); a.LDI(1); a.JMP('mdone')
    # Figure-8: lat = 0.5 + (0.5 + 0.7 s) / pi sin u, phi = u + 0.9 / 2 pi sin 2u + drift
    a.label('md5')
    a.LD('a3'); scale(0.7 / math.pi); a.ADD(C(round(0.5 / math.pi * 65536))); a.ST('f8a')
    a.LDI(0); a.ST('F0p0'); a.LDI(2); a.ST('F0kd'); a.LDI(1); a.JMP('mdone')
    # Links: three z families of m = max(3, n // 3): (e0, p0), (e0 + d, p0 + d), (e0 - d/2, p0 - d)
    a.label('md6')
    a.LD('n'); a.MULI(1366); a.SHR(12); a.ST('t0')
    a.LDI(1); a.DIV('t0'); a.ST('t1')              # 2^16 / m
    scale(-0.9); a.ADD(C(round(0.9 * 65536))); a.ST('t2')                             # z0 = 0.9 (1 - 1/m)
    a.LD('t1'); scale(-1.8); a.ST('t1')                                               # dz = -1.8 / m
    a.LD('a3'); scale(0.25); a.ADD(C(round(0.10 * 65536))); a.ST('t3')               # d (rad), Q16
    for j, (dl, dq) in enumerate(((0.0, 0.0), (1.0, 1.0), (-0.5, -1.0))):
        a.LD('t0'); a.ST('F%dcnt' % j); a.LD('t2'); a.ST('F%dx0' % j); a.LD('t1'); a.ST('F%ddx' % j)
        a.LD(C(GOLD)); a.ST('F%ddp' % j); a.LDI(1); a.ST('F%dkd' % j)
        if dl:
            a.LD('t3'); scale(dl / math.pi); a.ST('F%dlo' % j)
            a.LD('t3'); a.MUL(C(round(dq / (2 * math.pi) * 65536))); a.ADD('phd0')
        else:
            a.LD('phd0')
        a.ADD(C(GOLD // 2)); a.STW('F%dp0' % j)
    a.LDI(3); a.JMP('mdone')
    # Villarceau: two families of n / 2, hands +1 / -1
    a.label('md7')
    a.LD('n'); a.SHR(1); a.ST('F0cnt'); a.ST('F1cnt')
    a.LD(C(65536)); a.DIV('F0cnt'); a.ST('F0dp'); a.ST('F1dp')
    a.SHR(1); a.ADD('phd0'); a.STW('F1p0'); a.LDI(-1); a.ST('F1hd'); a.LDI(2)
    a.label('mdone')
    a.ST('nf')

    # ---- the rings
    a.LDI(0); a.OUT('TA'); a.ST('nr'); a.ST('fi')
    a.label('famloop')
    a.LD('fi'); a.SUB('nf'); a.JGE('alldone')
    a.LD('fi'); a.SHL(3); a.ADDI(FB); a.OUT('X')
    for i, p in enumerate(FPAR):
        a.LD(('X', i)); a.ST('w' + p)
    a.LDI(0); a.ST('k')
    a.label('ringloop')
    a.LD('k'); a.SUB('wcnt'); a.JGE('famnext')
    a.LD('nr'); a.ADDI(-NREC); a.JGE('alldone')
    # lat (Q16 of pi), phi (Q32 turns) by kind
    a.LD('wkd'); a.ADDI(-1); a.JLT('lz0'); a.ADDI(-1); a.JGE('lz2')
    # z family: lat = acos(z) / pi + lo
    a.LDI(ACOSA); a.ST('tb'); a.LD('wx0'); a.ADD(C(65536)); a.SHR(1); a.CALL('TLU')
    a.SHL(1); a.ADD('wlo'); a.ST('lat'); a.LD('wp0'); a.STW('phi'); a.JMP('lzd')
    a.label('lz2')
    a.LD('wp0'); a.CALL('SIN'); a.MUL('f8a', 15); a.ADD(C(32768)); a.ST('lat')
    a.LD('wp0'); a.ADD('wp0'); a.CALL('SIN'); a.MUL(C(round(0.9 / (2 * math.pi) * 2 ** 17)))
    a.ADD('wp0'); a.ADD('phd0'); a.STW('phi'); a.JMP('lzd')
    a.label('lz0')
    a.LD('wx0'); a.ST('lat'); a.LD('wp0'); a.STW('phi')
    a.label('lzd')
    a.LD('lat'); clampv(0, 65536); a.ST('lat')
    # c = cos(eta / 2), s = sin(eta / 2) (Q15): eta / 2 = lat x a quarter turn
    a.LD('lat'); a.SHL(14); a.STW('t3'); a.CALL('SIN'); a.ST('sh'); a.LD('t3'); a.CALL('COS'); a.ST('ch')
    # the fibres: Rings = one at phi; Ribbons = two, at phi -+ d / 2
    a.LDI(0); a.ST('pass'); a.LD('phi'); a.SKIP('NRIB'); a.SUB('rbd'); a.STW('ph1')
    a.label('fib')
    a.LD('ph1'); a.CALL('SIN'); a.ST('sp'); a.LD('ph1'); a.CALL('COS'); a.ST('cp')
    a.LD('ch'); a.MUL('cp', 10); a.ST('A0'); a.ST('B1'); a.LD('ch'); a.MUL('sp', 10); a.ST('A1'); a.NEG()
    a.ST('B0'); a.LD('sh'); a.MULI(32); a.ST('A2'); a.MUL('whd'); a.ST('B3')
    a.CALL('CONIC')
    a.LD('ok'); a.ADDI(-1); a.JLT('skip')
    a.LD('pass'); a.ADDI(-1); a.JGE('ps1')
    for r in ('cxn', 'cyn', 'del', 'fz', 'xc2'):
        a.LD(r); a.ST('e1' + r)
    a.SKIP('RIB'); a.JMP('tube')
    # Ribbons: ellipse 1 = the fibre at phi - d/2 (now), ellipse 2 = the one at phi + d/2
    a.LDI(HB); a.OUT('X'); a.CALL('ELL')
    a.LDI(1); a.ST('pass'); a.LD('phi'); a.ADD('rbd'); a.STW('ph1'); a.JMP('fib')
    a.label('ps1')
    a.LDI(HB + 3); a.OUT('X'); a.CALL('ELL'); a.JMP('rec')

    # ---- the tube (Rings): the ellipse's semi-axes +- w, in units of s (M' = M +- 2w (M + ab I) / (a + b) + w^2 I)
    a.label('tube')
    # w (Q11 vpx) = hwb x 0.75 x clip(q (0.8 + 0.2 q), 0.2, 3.5), q = (D^2 / Delta)^(1/4) (D^2 / Delta < 16)
    a.LD('del'); a.SHR(6); a.ST('t1'); a.LD(C(round(DIST * DIST * 2 ** 16))); a.DIV('t1')
    a.MIN(C(16 * 65536)); a.SHL(16); a.SQRT(); a.SHL(16); a.SQRT(); a.ST('t0')
    scale(0.2); a.ADD(C(round(0.8 * 65536))); a.MUL('t0', 16); clampv(round(0.2 * 65536), round(3.5 * 65536))
    a.ST('t0'); a.LD('hwb'); a.MUL('t0', 16); a.MULI(3); a.SHR(2); a.MAX('wmn'); a.MIN(C(1 << 20))
    # wh = w / (f s) (Q20)
    a.SHR(4); a.DIV('ff')                                  # w / f, Q20
    a.SHR(1); a.DIV('sz'); a.MIN(C(3 << 20)); a.ST('wh')
    # apb = sqrt(1 + 2 ab); t = 2 wh / apb; w2 = wh^2; tab = t ab; wa = wh apb (Q20)
    a.LD('ab'); a.ADD('ab'); a.ADD(C(1 << 20)); a.SHL(10); a.SQRT(); a.SHL(5); a.ST('apb')
    a.LD('wh'); a.ADD('wh'); a.DIV('apb'); a.SHL(4); a.ST('tt')
    a.LD('wh'); a.MUL('wh', 20); a.ST('w2')
    a.LD('tt'); a.MUL('ab', 20); a.ST('tab')
    a.LD('wh'); a.MUL('apb', 20); a.ST('wa')
    a.LD('my'); a.ST('omy'); a.LD('mx'); a.ST('omx'); a.LD('ab'); a.ST('oab')
    # outer: Myy (1 + t) + t ab + w^2, Mxy (1 + t), ab + w apb + w^2
    a.LD('tt'); a.ADD(C(1 << 20)); a.ST('lam')
    a.LD('omy'); a.MUL('lam', 20); a.ADD('tab'); a.ADD('w2'); a.ST('my')
    a.LD('omx'); a.MUL('lam', 20); a.ST('mx')
    a.LD('oab'); a.ADD('wa'); a.ADD('w2'); a.ST('ab')
    a.LDI(HB); a.OUT('X'); a.CALL('ELL')
    # inner (exists while w < b): Myy (1 - t) - t ab + w^2, Mxy (1 - t), ab - w apb + w^2
    a.LD(C(1 << 20)); a.SUB('tt'); a.ST('lam'); a.ADDI(-64); a.JLT('nin')
    a.LD('omy'); a.MUL('lam', 20); a.SUB('tab'); a.ADD('w2'); a.ST('my'); a.ADDI(-64); a.JLT('nin')
    a.LD('omx'); a.MUL('lam', 20); a.ST('mx')
    a.LD('oab'); a.SUB('wa'); a.ADD('w2'); a.ST('ab'); a.ADDI(-16); a.JLT('nin')
    a.LDI(HB + 3); a.OUT('X'); a.CALL('ELL'); a.JMP('rec')
    a.label('nin')
    a.LDI(0); a.ST('h_2'); a.ST('k_2'); a.ST('g_2')

    # ---- the record in real units: cy (Q2 virtual lines from the top) = 4 (540 + cyn f); h (Q2) = h f;
    #      cx (Q2 real px) = 2 W + 4 cxn f sx; k1 (Q10), g (Q9) real px a virtual line = k1 sx, g sx
    a.label('rec')
    a.LD('e1cyn'); a.MUL('ff', 21); a.ADD(C(2160)); a.ST('cy1')
    a.LD('cyn'); a.MUL('ff', 21); a.ADD(C(2160)); a.SUB('cy1'); a.CLS(C(2040)); a.ST('dcy')
    a.LD('e1cxn'); a.MUL('fx', 21); a.ST('t0'); a.ABS(); a.ADD(C(-8000)); a.JGE('skip')
    a.IN('W'); a.MULI(2); a.ADD('t0'); a.ST('cx1')
    a.LD('cxn'); a.MUL('fx', 21); a.SUB('t0'); a.CLS(C(2040)); a.ST('dcx')
    a.LD('h_1'); a.ADD(C(-16000)); a.JGE('skip')
    # on screen: |cy - 540| < 3500 lines and < h + 600
    a.LD('cy1'); a.SUB(C(2160)); a.ABS(); a.ST('t0'); a.ADD(C(-14000)); a.JGE('skip')
    a.LD('t0'); a.SUB('h_1'); a.ADD(C(-2400)); a.JGE('skip')
    # ---- the colour (BT.601, Q16)
    a.SKIP('ICE'); a.JMP('spec')
    # Ice: m = 0.5 + 0.5 cos(phi + pi lat); c = a + m (b - a); whitened 0.45 (1 - clip(1.6 lat))^2
    a.LD('lat'); a.SHL(15); a.ADD('phi'); a.CALL('COS'); a.ADD(C(32768)); a.ST('t0')            # m, Q16
    a.LD('lat'); scale(1.6); a.SUB(C(65536)); a.MIN(Z); a.ST('t1'); a.MUL('t1', 16); scale(0.45); a.ST('t2')
    a.NEG(); a.ADD(C(65536)); a.ST('t1')
    for ch, p, q in (('cY', 0.6427, 0.4545), ('cU', 0.2015, 0.3077), ('cV', -0.3871, 0.0681)):
        a.LD('t0'); scale(q - p); a.ADD(C(round(p * 65536))); a.MUL('t1', 16)
        if ch == 'cY':
            a.ADD('t2')
        a.ST(ch)
    a.JMP('cdone')
    a.label('spec')
    # Spectrum: hue = phi + 0.62 lat + 0.05 (turns); sat = SAT(lat); val = 1 - 0.1 lat; HSV hexcone
    a.LD('lat'); a.MUL(C(round(0.62 * 65536))); a.ADD('phi'); a.ADD(C(round(0.05 * Q32))); a.STW('t0')
    a.LD('t0'); a.SHR(16); a.SKIP('GE'); a.ADD(C(65536)); a.MULI(6); a.ST('h6')
    for ch, cen, sg in (('R', 3, 1), ('G', 2, -1), ('B', 4, -1)):
        a.LD('h6'); a.SUB(C(cen * 65536)); a.ABS()
        if sg > 0:
            a.SUB(C(65536))
        else:
            a.NEG(); a.ADD(C(2 * 65536))
        clampv(0, 65536); a.ST('c' + ch)
    a.LDI(SATA); a.ST('tb'); a.LD('lat'); a.CALL('TLU'); a.SHL(1); a.ST('sat')
    a.NEG(); a.ADD(C(65536)); a.ST('t1')
    a.LD('lat'); scale(-0.1); a.ADD(C(65536)); a.ST('val')
    for ch in 'RGB':
        a.LD('c' + ch); a.MUL('sat', 16); a.ADD('t1'); a.MUL('val', 16); a.ST('c' + ch)
    dot('cY', [('cR', C(round(0.299 * 65536))), ('cG', C(round(0.587 * 65536))),
               ('cB', C(round(0.114 * 65536)))], 16)
    a.LD('cB'); a.SUB('cY'); scale(0.564); a.ST('cU'); a.LD('cR'); a.SUB('cY'); scale(0.713); a.ST('cV')
    a.label('cdone')
    # fog = clip(1.25 - 0.3 z, 0.2, 1.4) x fade, fade = clip((Delta / D^2 - 0.02) / 0.06, 0, 1) (Q16)
    a.LD('e1fz'); a.SHR(2); a.CLS(C(1 << 21)); scale(-1.2); a.ADD(C(round(1.25 * 65536)))
    clampv(round(0.2 * 65536), round(1.4 * 65536)); a.ST('fog')
    a.LD('e1del'); a.ADD(C(-round(0.02 * DIST * DIST * 2 ** 22))); a.SHR(6)
    a.MUL(C(round(64 / (0.06 * DIST * DIST * 2 ** 22) * 65536 * 65536)), 16); clampv(0, 65536)
    a.MUL('fog', 16); a.MUL('grd', 16); a.ST('fog')
    # deposits: Light Y = 0.8 x 128 Y fog; Ink Y = 128 ln10/1.2 x 0.88 (density(Y)) fog; U V = 0.8 x 32 x fog
    a.SKIP('INK'); a.JMP('dl')
    a.LDI(INKA); a.ST('tb'); a.LD('cY'); a.CALL('TLU'); a.MUL('fog', 16)                    # Q12 density
    a.MUL(C(round(GAIN_I * LN10_12 * CELL_L * 16)), 16); a.JMP('dc')
    a.label('dl')
    a.LD('cY'); a.MUL('fog', 16); a.MUL(C(round(GAIN_L * CELL_L * 256)), 16); a.SHR(8)
    a.label('dc')
    clampv(0, 255); a.ST('dY')
    for ch in 'UV':
        a.LD('c' + ch); a.MUL('fog', 16); a.MUL(C(round(GAIN_L * CELL_C * 256)), 16); a.SHR(8)
        a.CLS(C(127)); a.ST('d' + ch)
    # the dash period 2^dk virtual lines, h / 6 .. h / 12 (about 24 dashes a ring)
    a.LD('h_1'); a.SHR(7); a.ST('t0'); a.LDI(3); a.ST('dk')
    a.label('dkl')
    a.LD('t0'); a.ADDI(-1); a.JLT('dkd')
    a.LD('t0'); a.SHR(1); a.ST('t0'); a.LD('dk'); a.ADDI(1); a.ST('dk'); a.JMP('dkl')
    a.label('dkd')
    # ---- pack the six words (the dash sense: the sign of the fibre's turn on the screen)
    a.LD('e1xc2'); a.SHR(31); a.NEG(); a.ST('t1')
    a.LD('cy1'); a.SHL(14); a.ADD('h_1'); a.SHL(3); a.ADD('t1'); a.OUT('TD')
    a.LD('dcy'); a.SHL(14); a.ADD('h_2'); a.SHL(6); a.OUT('TD')
    a.LD('cx1'); a.ADD('dcx'); a.SKIP('GE'); a.ADD(C(65536)); a.ST('t0'); a.LD('cx1'); a.SHL(16); a.ADD('t0'); a.OUT('TD')
    a.LD('k_1'); a.SHL(15); a.ADD('g_1'); a.OUT('TD')
    a.LD('k_2'); a.SHL(15); a.ADD('g_2'); a.OUT('TD')
    a.LD('dU'); a.ADDI(128); a.ST('t0'); a.LD('dV'); a.ADDI(128); a.ST('t2')
    a.LD('dY'); a.SHL(8); a.ADD('t0'); a.SHL(8); a.ADD('t2'); a.SHL(4); a.ADD('dk'); a.SHL(4); a.OUT('TD')
    a.LD('nr'); a.ADDI(1); a.ST('nr')
    a.label('skip')
    a.LD('k'); a.ADDI(1); a.ST('k')
    a.LD('wp0'); a.ADD('wdp'); a.STW('wp0'); a.LD('wx0'); a.ADD('wdx'); a.ST('wx0')
    a.JMP('ringloop')
    a.label('famnext')
    a.LD('fi'); a.ADDI(1); a.ST('fi'); a.JMP('famloop')
    a.label('alldone')
    a.LD('nr'); a.OUT('PR', PRS['NR']); a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
assert len(UCODE) <= TAB_BASE, (len(UCODE), TAB_BASE)
NREGS = len(set(_ASM.regs.values()))
assert NREGS <= 256, NREGS
UC_FULL = UCODE + [0xF001] * (TAB_BASE - len(UCODE)) + [v & 0xFFFF for v in TAB]
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator: exactly the engine's arithmetic (hopf.vhd p_eng + the coprocessor)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def isqrt(v):
    return math.isqrt(v) if v > 0 else 0


def emulate(inp, flags, rf=None, max_instr=3000000, check=False, trap=None):
    """inp: dict over INS names (K1 .. P12 raw registers, XS, W, TM, CAMH, CAML); flags: dict ICE, RIB, INK.
    Returns (table: list of 32-bit words written by TD, params: dict PR index -> value, rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = 0; stack = [0, 0]; adr = 0; x = 0
    table = []; params = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}
    cond = {1: 'ICE', 2: 'RIB', 3: 'INK'}
    for _ in range(max_instr):
        if trap is not None and pc == trap[0]:
            trap[1] -= 1
            if trap[1] < 0:
                return None, None, list(rf), acc
        w = UC_FULL[pc]; op = w >> 12; arg = w & 0xFFF
        npc = pc + 1
        clocks += 3
        # the RTL's adder operand is registered: an op that loads one and adds it waits a clock
        if op in (0, 1, 2, 4, 5, 9) or (op == 6 and (arg >> 9) < 3) or (op in (3, 7) and (acc & 1)):
            clocks += 1
        ra = ((arg & 255) + (x if arg & 256 else 0)) & 255
        if op in (0, 1, 2, 6):
            b = _sx(rf[ra], 32)
        elif op == 3:
            b = _sx(rf[ra], 24)
            if check:
                assert -(1 << 23) <= _sx(rf[ra], 32) < (1 << 23), ("MUL rf", pc, _sx(rf[ra], 32))
        elif op in (4, 5, 7):
            b = _sx(arg, 12)
        if op in (0, 4):
            acc = b
        elif op in (1, 5):
            acc = _sx(acc + b, 49)
        elif op == 2:
            acc = _sx(acc - b, 49)
        elif op in (3, 7):
            if check:
                assert -(1 << 23) <= acc < (1 << 23), ("MUL acc", pc, acc)
            sh = SHT[arg >> 9] if op == 3 else 0
            acc = _sx(_sx(acc, 24) * b, 49) >> sh
            clocks += 23 + sh
        elif op == 6:
            f = arg >> 9
            clocks += 3 if f < 2 else (5 if f == 2 else 2)     # a compare's sign waits a clock (registered)
            if f == 0:
                acc = min(acc, b)
            elif f == 1:
                acc = max(acc, b)
            elif f == 2:
                acc = max(min(acc, b), -b)
            else:
                if check:
                    assert -(1 << 31) <= acc < (1 << 31), ("DIV num", pc, acc)
                    assert b > 0, ("DIV den", pc, b)
                # the RTL: m = ACC(30:0) xor s (one's complement), a 47-step restoring quotient, saturated,
                # then xor s again (so a negative numerator gives -q - 1)
                s = (acc >> 31) & 1
                m = (acc & 0x7FFFFFFF) ^ (0x7FFFFFFF if s else 0)
                bb = b & 0xFFFFFFFF
                q = min((m << 16) // bb, (1 << 31) - 1) if bb else (1 << 31) - 1
                acc = ~q if s else q
                clocks += 49
        elif op == 8:
            if check and pc not in _ASM.wrap:
                assert -(1 << 31) <= acc < (1 << 31), ("ST", pc, acc)
            rf[ra] = acc & 0xFFFFFFFF
        elif op == 9:
            n = arg & 15
            if n == INS['ROM']:
                acc = _sx(UC_FULL[adr % UC_DEPTH], 16)
                adr = (adr + 1) & 2047
            elif n == INS['ZERO']:
                acc = 0
            else:
                acc = inp[inv[n]] & 0xFFFFFFFF
        elif op == 10:
            n = arg & 7
            if n == OUTS['ADR']:
                adr = acc & 2047
            elif n == OUTS['TA']:
                table = []
            elif n == OUTS['TD']:
                table.append(acc & 0xFFFFFFFF)
            elif n == OUTS['PR']:
                params[(arg >> 3) & 15] = acc
            elif n == OUTS['X']:
                x = acc & 255
        elif op == 11:
            n = arg & 31
            if arg & 32:
                acc = _sx(acc << n, 49)
            else:
                acc >>= n
            clocks += max(n - 1, 0)
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags[cond[c]])
            if arg & 8:
                t = not t
            if t:
                npc = pc + 2
        elif op == 13:
            if not (arg & 0x800) or acc < 0:
                npc = arg & 2047
        elif op == 14:
            if arg & 0x800:
                if acc >= 0:
                    npc = arg & 2047
            else:
                stack = [pc + 1] + stack[:1]; npc = arg & 2047
        else:
            s = arg & 7
            if s == 0:
                npc = stack[0]; stack = stack[1:] + [stack[1]]
            elif s == 1:
                break
            elif s == 2:
                acc = _sx(-acc, 49)
            elif s == 3:
                acc = abs(acc)
            else:
                if check:
                    assert 0 <= acc <= (1 << 36), ("SQRT", pc, acc)
                acc = 0 if acc < 0 else (isqrt(acc) if acc < (1 << 36) else (1 << 18) - 1)
                clocks += 38
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return table, params, rf, clocks


# ---------------------------------------------------------------------------------------------------------
# the pixel side's tone table
# ---------------------------------------------------------------------------------------------------------
def tone_table():
    """E = 1023 exp(-1.2 i / 32) (bits 9:0) and its step to the next entry dE (15:10, <= 63): the pixel side
    interpolates E - dE f / 4 between entries (f = the luma sum's low two bits)."""
    et = [int(round(1023 * math.exp(-1.2 * i / 32.0))) for i in range(257)]
    return [et[i] | (min(et[i] - et[i + 1], 63) << 10) for i in range(256)]


TONE = tone_table()


def vhd_table(name, depth, width, vals, typ="std_logic_vector"):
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
    parts = ["-- Generated by hopf.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package hopf_pkg is",
             vhd_table("C_HO_UCA", 512, 16, UC_FULL[:512]),
             vhd_table("C_HO_UCB", 512, 16, UC_FULL[512:1024]),
             vhd_table("C_HO_UCC", 512, 16, UC_FULL[1024:1536]),
             vhd_table("C_HO_RFI", 256, 32, RF_INIT),
             vhd_table("C_HO_TONE", 256, 16, TONE),
             "end package hopf_pkg;", ""]
    with open(os.path.join(HERE, "hopf_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
