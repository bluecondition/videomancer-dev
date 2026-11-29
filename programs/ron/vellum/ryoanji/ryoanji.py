#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
RYOANJI v0.1.0 (Vellum) - build hook.  Writes ryoanji_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).  The integer model (.vellum_work/rb_ryoanji/imodel.py) imports this file and runs the
same microprogram through emulate(), so the per-field and per-line arithmetic has one source.

The engine is Hardline flute's (via Vellum corolla): a 37-bit accumulator, a 256 x 32-bit register file in block
RAM, one adder, a serial 18 x 18 signed multiplier and a serial right shift; micro-op = 4-bit opcode + 12-bit
operand; three clocks per op, a multiply 20, a shift 2 + n.  It is started from address 0 at every vblank-zone
start (the per-field program, which ends by computing line 0) and from address 1 at every line start (the
per-line program: the NEXT line's rake phase and the four stones' DDA start values).

Package contents (block-RAM ROMs unless noted):
  C_RY_FT    1024 x 16  engine tables: 0 .. 256 quarter sine (32768 sin(i pi / 512)), 257 .. 512 exp
                        (32768 2^(i/256)), 513 .. 522 2^0 .. 2^9, 523 .. 526 the coverage step by AA class (Q12)
  C_RY_UC    1024 x 16  the microprogram
  C_RY_RFI   256 x 32   the register file at power-up (holds and glides at the TOML defaults, constants)
  C_RY_SQP0/1 512 x 16 square-root tables of the stone pairs 0 + 1 and 2 + 3:
                        T = round(256 sqrt(A) sqrt(j)) (12 bits) | slope (4 bits), per stone (its shape's sqrt(A))
  C_RY_WAV   256 x 16   the swell: a quarter sine at 0.45 band (Q16)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------------------------------------
# the garden: four stones (home x, y in virtual px from the top left; minor semi-axis R; aspect = major / minor;
# tilt in radians), their creep orbits (x, y amplitude in virtual px, direction +-1, phase in cycles), and their
# P12 ramps (presence 0 -> 1 between two P12 glide values, Q6 of 0 .. 1023)
# ---------------------------------------------------------------------------------------------------------
STONES = [
    (560, 760, 165, 1.45, 0.14),     # large, lower left
    (1300, 560, 100, 1.35, -0.30),   # medium, right of centre
    (880, 255, 56, 1.30, 0.35),      # small, upper middle (always present)
    (1640, 900, 78, 1.30, 0.50),     # fourth (P12 past 55 %)
]
NST = len(STONES)
ORBIT = [(70, 40, 1, 0.00), (60, 45, -1, 0.21), (80, 30, 1, 0.33), (50, 40, -1, 0.48)]
RAMP = [(0, 19642), (9821, 32736), None, (36010, 52378)]

DEFAULTS = dict(k1=512, k2=512, k3=512, k4=512, k5=704, k6=1023, p12=512)
GDMAX = 193          # camera displacement: 0.75 band per full luma swing at K6 100 % (Q16 band per level)
KDMAX = 206          # engraving: 0.8 band per full swing about the field mean, clamped to +-1/4 band


def orbit_k(i):
    """the creep's constants: ox = (sin(th) A1 + cos(th) A2) / 32768, oy = (sin(th) B1 + cos(th) B2) / 32768 give
    (ax sin, ay cos) of the stone's angle th + phase (direction +1) or phase - th (-1)."""
    ax, ay, dr, ph = ORBIT[i]
    c, s = math.cos(2 * math.pi * ph), math.sin(2 * math.pi * ph)
    if dr > 0:
        k = (ax * c, ax * s, -ay * s, ay * c)
    else:
        k = (-ax * c, ax * s, ay * s, ay * c)
    return tuple(int(round(v)) for v in k)


def shape(asp, ang):
    """x-normalised metric Q = (dx + b dy)^2 + (s dy)^2 with b, s in Q4, and sqrt(A) that makes the minor axis
    the true distance."""
    c, s = math.cos(ang), math.sin(ang)
    A = c * c / asp ** 2 + s * s
    B = c * s * (1 / asp ** 2 - 1)
    beta = B / A
    sig = 1.0 / (asp * A)
    bq = int(round(16 * beta)); sq = int(round(16 * sig))
    b, sg = bq / 16.0, sq / 16.0
    tr = 1 + b * b + sg * sg
    lam = (tr + math.sqrt(tr * tr - 4 * sg * sg)) / 2
    return bq, sq, 1.0 / math.sqrt(lam)


SHAPES = [shape(a, t) for (_, _, _, a, t) in STONES]


def sq_table(i):
    sa = SHAPES[i][2]
    T = [int(round(256 * sa * math.sqrt(j))) for j in range(257)]
    out = []
    for j in range(256):
        sl = min(15, T[j + 1] - T[j])
        out.append((sl << 12) | min(T[j], 4095))
    return out


SQ = [sq_table(i) for i in range(NST)]
WAV = [int(round(0.45 * 65536 * math.sin(i * math.pi / 512.0))) for i in range(256)]

# ---------------------------------------------------------------------------------------------------------
# the engine's table ROM
# ---------------------------------------------------------------------------------------------------------
SINB, EXPB, P2B, KAAB = 0, 257, 513, 523
FT = [int(round(32768 * math.sin(i * math.pi / 512))) for i in range(257)]
FT += [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]
FT += [1 << k for k in range(10)]
FT += [4096, 2731, 2048, 1365]                  # 1 / AA unit (1, 1.5, 2, 3 virtual px), Q12
FT += [0] * (1024 - len(FT))

# ---------------------------------------------------------------------------------------------------------
# micro-assembler (flute's)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, P12=7, XS=8, YS=9, WC=10, ROM=11, CNT=12, LM=13, DXM=14, VY=15)
CONDS = dict(LT=0, GLIDE=1, WAVES=2, FINE=3, SRC=4, INK=5, GE=8, NGLIDE=9, NWAVES=10, NFINE=11, NSRC=12, NINK=13)
OUTS = dict(ADR=0, IS=1, PR=2, ZQ=3, BW=4, RIM=5, HW=6, WS=7, W0=8, GD=9, KD=10, ET0=11, CST=12, T0=13,
            RP0=14, RP1=15, RP2=16, RP3=17, RB=19, U0=20, U1=21, U2=22, U3=23,
            Q0=25, Q1=26, Q2=27, Q3=28, L0=18, L1=24, L2=29)


class Asm:
    def __init__(self):
        self.code = []
        self.labels = {}
        self.regs = {}
        self.init = {}
        self.nl = 0

    def reg(self, name, init=0):
        if name not in self.regs:
            self.regs[name] = len(self.regs)
            assert len(self.regs) <= 256
            self.init[name] = init
        return self.regs[name]

    def const(self, v):
        return self.reg("c%d" % v, v)

    def new(self):
        self.nl += 1
        return "_L%d" % self.nl

    def label(self, name):
        assert name not in self.labels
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

    def LDC(self, v):
        if -2048 <= v <= 2047:
            self.LDI(v)
        else:
            self.emit("LD", self.const(v))

    def MULC(self, v):
        assert -131072 <= v <= 131071
        if -2048 <= v <= 2047:
            self.MULI(v)
        else:
            self.emit("MUL", self.const(v))

    def ADDC(self, v):
        if -2048 <= v <= 2047:
            self.ADDI(v)
        else:
            self.emit("ADD", self.const(v))

    def SUBC(self, v):
        if -2048 <= v <= 2047:
            self.SUBI(v)
        else:
            self.emit("SUB", self.const(v))

    def words(self):
        out = []
        for op, arg in self.code:
            if isinstance(arg, str):
                arg = self.labels[arg]
            out.append((OPC[op] << 12) | (arg & 0xFFF))
        return out

    # macros ------------------------------------------------------------------------------------------
    def abs_(self, tmp):
        d = self.new()
        self.ST(tmp); self.SKIP('LT'); self.JMP(d); self.LDI(0); self.SUB(tmp)
        self.label(d)

    def rom(self, base):
        """acc = FT[base + acc]"""
        self.ADDI(base); self.OUT('ADR'); self.IN('ROM')

    def sin360(self):
        """acc = 32768 sin(2 pi acc / 65536)"""
        p, e = self.new(), self.new()
        self.CALL('SIN360'); self.ST('t6'); self.LD('sgn'); self.SKIP('LT'); self.JMP(p)
        self.LDI(0); self.SUB('t6'); self.JMP(e)
        self.label(p); self.LD('t6')
        self.label(e)

    def clamp0(self, hi, tmp):
        """acc = clamp(acc, 0, hi)"""
        d, z = self.new(), self.new()
        self.SKIP('LT'); self.JMP(z); self.LDI(0); self.JMP(d)
        self.label(z); self.ST(tmp); self.SUBC(hi); self.SKIP('GE'); self.JMP(d + "x")
        self.LDC(hi); self.JMP(d)
        self.label(d + "x"); self.LD(tmp)
        self.label(d)


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    for n, k in (('h1', 'k1'), ('h2', 'k2'), ('h3', 'k3'), ('h4', 'k4'), ('h6', 'k6'), ('hp', 'p12')):
        a.reg(n, D[k])
    for n, k in (('a1', 'k1'), ('a2', 'k2'), ('a3', 'k3'), ('a4', 'k4'), ('a6', 'k6'), ('ap', 'p12')):
        a.reg(n, D[k] * 64)
    a.reg('vgs', (D['k5'] - 512) * 64)
    a.reg('pk', 0); a.reg('pr20', 0); a.reg('th', 0)
    for i in range(NST):
        a.reg('bt%d' % i, SHAPES[i][0]); a.reg('sg%d' % i, SHAPES[i][1])

    a.JMP('main')

    # ---- LINE (address 1): the NEXT line's rake phase and the stones' start values at its pre-pixel.
    #      RB = (y - yc) IS / 64 - phk (Q16 band);  per stone: dy = y - cy, u0 = dx0 + b dy / 16, v = s dy / 16,
    #      Q0 = u0^2 + v^2 (Q2 h^2; y, cy, dx0, u0, v in Q1 h)
    a.label('LINE')
    a.IN('VY'); a.ST('y')
    a.SUB('yc'); a.MUL('is'); a.SHR(6); a.SUB('phk'); a.OUT('RB')
    for i in range(NST):
        a.LD('y'); a.SUB('cy%d' % i); a.ST('dy'); a.MUL('bt%d' % i); a.SHR(4); a.ADD('dx%d' % i)
        a.OUT('U%d' % i); a.ST('u'); a.MUL('u'); a.ST('q')
        a.LD('dy'); a.MUL('sg%d' % i); a.SHR(4); a.ST('v'); a.MUL('v'); a.ADD('q'); a.OUT('Q%d' % i)
    a.HALT()

    # ---- SIN360: ACC = 32768 sin(2 pi ACC / 65536), ACC in 0 .. 65535 (quarter-wave ROM, linear interpolation;
    #      one copy of the body, no nested calls: the engine has one link register)
    a.label('SIN360')
    q0, q1, q2, body, pos = a.new(), a.new(), a.new(), a.new(), a.new()
    a.ST('ang'); a.SUBC(16384); a.SKIP('GE'); a.JMP(q0)
    a.SUBC(16384); a.SKIP('GE'); a.JMP(q1)
    a.SUBC(16384); a.SKIP('GE'); a.JMP(q2)
    a.ST('t6'); a.LDI(-1); a.ST('sgn'); a.LDC(16384); a.SUB('t6'); a.JMP(body)          # quadrant 3
    a.label(q2); a.ST('t6'); a.LDI(-1); a.ST('sgn'); a.LD('t6'); a.ADDC(16384); a.JMP(body)
    a.label(q1); a.ST('t6'); a.LDI(0); a.ST('sgn'); a.SUB('t6'); a.JMP(body)
    a.label(q0); a.LDI(0); a.ST('sgn'); a.LD('ang')
    a.label(body)
    a.ST('t5'); a.SHR(6); a.ST('ix'); a.MULI(64); a.ST('t4'); a.LD('t5'); a.SUB('t4')
    a.ST('fx'); a.LD('ix'); a.ADDI(SINB); a.ST('ix'); a.OUT('ADR'); a.IN('ROM'); a.ST('v0'); a.LD('ix'); a.ADDI(1)
    a.OUT('ADR'); a.IN('ROM'); a.SUB('v0'); a.ST('dv'); a.LD('fx'); a.MUL('dv'); a.SHR(6); a.ADD('v0')
    a.ST('t6'); a.LD('sgn'); a.SKIP('LT'); a.JMP(pos); a.LDI(0); a.SUB('t6'); a.RET()
    a.label(pos); a.LD('t6'); a.RET()

    # ---- SHN: ACC >>= shn (0 .. 3), arithmetic
    a.label('SHN')
    a.ST('t5'); a.LD('shn'); a.SUBI(1); a.SKIP('GE'); a.JMP('sh0'); a.SUBI(1); a.SKIP('GE'); a.JMP('sh1')
    a.SUBI(1); a.SKIP('GE'); a.JMP('sh2'); a.LD('t5'); a.SHR(3); a.RET()
    a.label('sh2'); a.LD('t5'); a.SHR(2); a.RET()
    a.label('sh1'); a.LD('t5'); a.SHR(1); a.RET()
    a.label('sh0'); a.LD('t5'); a.RET()

    # ---- WRAP: ACC modulo the period in 'per' (one period at most outside 0 .. per - 1)
    a.label('WRAP')
    a.SKIP('GE'); a.ADD('per'); a.ST('t5'); a.SUB('per'); a.SKIP('LT'); a.RET(); a.LD('t5'); a.RET()

    # ---- HG: knob hold (it has to move more than one count) and glide (Q6, 1/16 of the gap per field, never
    #      slower than one count, landing exactly); Glide Off = this field's held value
    a.label('HG')
    u, k = a.new(), a.new()
    a.LD('raw'); a.SUB('h'); a.ADDI(1); a.SKIP('GE'); a.JMP(u); a.SUBI(3); a.SKIP('GE'); a.JMP(k)
    a.label(u); a.LD('raw'); a.ST('h')
    a.label(k)
    snap, big, pos, add = a.new(), a.new(), a.new(), a.new()
    a.LD('h'); a.MULI(64); a.ST('tg'); a.SKIP('GLIDE'); a.JMP(snap)
    a.SUB('ga'); a.ST('td'); a.abs_('t0'); a.SUBI(65); a.SKIP('GE'); a.JMP(snap)
    a.SUBI(959); a.SKIP('LT'); a.JMP(big)
    a.LD('td'); a.SKIP('LT'); a.JMP(pos); a.LDI(-64); a.JMP(add)
    a.label(pos); a.LDI(64)
    a.label(add); a.ADD('ga'); a.ST('ga'); a.RET()
    a.label(big); a.LD('td'); a.SHR(4); a.ADD('ga'); a.ST('ga'); a.RET()
    a.label(snap); a.LD('tg'); a.ST('ga'); a.RET()

    a.label('main')
    for inp, h, acc in (('K1', 'h1', 'a1'), ('K2', 'h2', 'a2'), ('K3', 'h3', 'a3'), ('K4', 'h4', 'a4'),
                        ('K6', 'h6', 'a6'), ('P12', 'hp', 'ap')):
        a.IN(inp); a.ST('raw'); a.LD(h); a.ST('h'); a.LD(acc); a.ST('ga'); a.CALL('HG')
        a.LD('h'); a.ST(h); a.LD('ga'); a.ST(acc)

    # ---- DRIFT (Hypnos v1.1.0 SPEED): glide 1/8 (Off: this field's knob), |v| < 24 still, else 2^-12 ..
    #      2^-3.9 band per field, exponential (ls = u + u/16).  phk (the rake, rate 1), phr (the rings, 3/4) and
    #      th (the stones' creep, -1/6 in orbit cycles) are Q20 and wrap exactly one period.
    vs, vz, vn, sdone = a.new(), a.new(), a.new(), a.new()
    a.IN('K5'); a.SUBI(512); a.MULI(64); a.ST('t0'); a.SKIP('GLIDE'); a.JMP(vs)
    a.SUB('vgs'); a.SHR(3); a.ADD('vgs'); a.ST('t0')
    a.label(vs); a.LD('t0'); a.ST('vgs')
    a.SHR(6); a.ST('sv'); a.abs_('t0'); a.SUBI(24); a.SKIP('GE'); a.JMP(vz)
    a.ST('su'); a.SHR(4); a.ADD('su'); a.ST('sls')
    a.SHR(6); a.ST('soc'); a.MULI(64); a.ST('t0'); a.LD('sls'); a.SUB('t0'); a.MULI(4); a.rom(EXPB)
    a.SHR(7); a.ST('smt')                                                        # mantissa 256 .. 511
    a.LD('soc'); a.rom(P2B); a.MUL('smt'); a.ST('sp')                            # Q20 band per field
    a.JMP(sdone)
    a.label(vz); a.LDI(0); a.ST('sp')
    a.label(sdone)
    a.LD('sp'); a.MULI(3); a.SHR(2); a.ST('spr')
    a.LD('sp'); a.MULI(683); a.SHR(12); a.ST('spt')
    a.LDC(1 << 20); a.ST('per')
    a.LD('sv'); a.SKIP('LT'); a.JMP(vn)
    a.LD('pk'); a.SUB('sp'); a.CALL('WRAP'); a.ST('pk')
    a.LD('pr20'); a.SUB('spr'); a.CALL('WRAP'); a.ST('pr20')
    a.LD('th'); a.ADD('spt'); a.CALL('WRAP'); a.ST('th'); a.JMP('scale')
    a.label(vn)
    a.LD('pk'); a.ADD('sp'); a.CALL('WRAP'); a.ST('pk')
    a.LD('pr20'); a.ADD('spr'); a.CALL('WRAP'); a.ST('pr20')
    a.LD('th'); a.SUB('spt'); a.CALL('WRAP'); a.ST('th')

    # ---- SCALE: s = 15 * 2^(o), o = 2.5 octaves x Scale (15 .. 85 virtual px);  o8 = o in Q8
    #      IS = 2^20 / s;  s8 = s in Q2 h (8 s)
    a.label('scale')
    f0, f1 = a.new(), a.new()
    a.LD('a3'); a.MULI(641); a.SHR(16); a.ST('o8'); a.SHR(8); a.ST('shn'); a.MULI(256); a.ST('t0')
    a.LD('o8'); a.SUB('t0'); a.ST('fo')
    a.rom(EXPB); a.MULI(120); a.SHR(15); a.ST('t0'); a.LD('shn'); a.rom(P2B); a.MUL('t0'); a.ST('s8')
    a.LD('fo'); a.SUBI(1); a.SKIP('GE'); a.JMP(f0)
    a.LDI(256); a.SUB('fo'); a.rom(EXPB); a.MULC(34953); a.SHR(15); a.CALL('SHN'); a.JMP(f1)
    a.label(f0); a.LDC(69905); a.CALL('SHN')
    a.label(f1); a.ST('is'); a.OUT('IS')
    # Fine line width wl = max(3, s / 9) virtual px: HW = wl / 2s band (Q16), the boundary half width BW (Q2 h)
    # = groove half width s / 8 (Bold) or wl / 2 (Fine); the stone's rim = max(8, s / 3) virtual px
    # (floors: 3 virtual px, and 2.5 lines of the video mode: wl >= 2.5 ys / 256)
    h0, h1 = a.new(), a.new()
    a.LD('is'); a.MULI(3); a.SHR(5); a.ST('t0'); a.SUBC(3641); a.SKIP('LT'); a.JMP(h0); a.LDC(3641); a.ST('t0')
    a.label(h0); a.IN('YS'); a.MULI(5); a.MUL('is'); a.SHR(14); a.ST('t1'); a.SUB('t0'); a.SKIP('GE'); a.JMP(h1)
    a.LD('t1'); a.ST('t0')
    a.label(h1); a.LD('t0'); a.SUBC(16384); a.SKIP('GE'); a.JMP(h1 + 'k'); a.LDC(16384); a.ST('t0')
    a.label(h1 + 'k'); a.LD('t0'); a.OUT('HW')
    b0, b1, b2 = a.new(), a.new(), a.new()
    a.SKIP('FINE'); a.JMP(b0)
    a.LD('s8'); a.MULI(455); a.SHR(13); a.ST('t0'); a.SUBI(12); a.SKIP('LT'); a.JMP(b2); a.LDI(12); a.ST('t0')
    a.label(b2); a.IN('YS'); a.MULI(5); a.SHR(7); a.ST('t1'); a.SUB('t0'); a.SKIP('GE'); a.JMP(b1 + 'f')
    a.LD('t1'); a.ST('t0')
    a.label(b1 + 'f'); a.LD('t0'); a.JMP(b1)
    a.label(b0); a.LD('s8'); a.SHR(3)
    a.label(b1); a.OUT('BW')
    r0 = a.new()
    a.LD('s8'); a.MULI(683); a.SHR(11); a.ST('t0'); a.SUBI(64); a.SKIP('LT'); a.JMP(r0); a.LDI(64); a.ST('t0')
    a.label(r0); a.LD('t0'); a.OUT('RIM')
    # the coverage table: c(j) = 1/2 + (j + 1/2) s_px / 8192 band (Q16 steps of 8 s_px; s_px = s / AA unit);
    # below 8 px a band, half the resolution (CSH = 1)
    c0, c1 = a.new(), a.new()
    a.IN('WC'); a.rom(KAAB); a.MUL('s8'); a.SHR(12); a.ST('cst'); a.SUBI(64); a.SKIP('LT'); a.JMP(c0)
    a.LD('cst'); a.MULI(2); a.ADDC(32768); a.OUT('CST'); a.JMP(c1)
    a.label(c0); a.LD('cst'); a.OUT('CST')
    a.label(c1)
    # the band levels L0 / L1 / L2 (tone 0 .. 219): Grey ridge / flank / groove, Ink white / - / black, Fine
    # ground / - / line; all fade toward the band's mean grey, ff / 32, past 2 px a quarter band
    lf, li, le = a.new(), a.new(), a.new()
    a.LDI(64); a.SUB('cst'); a.clamp0(32, 't0'); a.ST('ff')
    a.SKIP('FINE'); a.JMP(lf + 'b')
    a.SKIP('INK'); a.JMP(lf + 'g')
    a.LDI(110 - 219); a.MUL('ff'); a.SHR(5); a.ADDI(219); a.OUT('L0')
    a.LDI(110); a.MUL('ff'); a.SHR(5); a.OUT('L2'); a.JMP(le)
    a.label(lf + 'g')
    a.LDI(113 - 188); a.MUL('ff'); a.SHR(5); a.ADDI(188); a.OUT('L0')
    a.LDI(113 - 39); a.MUL('ff'); a.SHR(5); a.ADDI(39); a.OUT('L2'); a.JMP(le)
    a.label(lf + 'b')
    a.SKIP('INK'); a.JMP(li)
    a.LDI(110 - 219); a.MUL('ff'); a.SHR(5); a.ADDI(219); a.OUT('L0')
    a.LDI(110); a.MUL('ff'); a.SHR(5); a.OUT('L2'); a.JMP(le)
    a.label(li)
    a.LDI(138 - 219); a.MUL('ff'); a.SHR(5); a.ADDI(219); a.OUT('L0')
    a.LDI(138 - 140); a.MUL('ff'); a.SHR(5); a.ADDI(140); a.OUT('L1')
    a.LDI(138 - 55); a.MUL('ff'); a.SHR(5); a.ADDI(55); a.OUT('L2')
    a.label(le)

    # ---- PAN: X +-480 virtual px, Y +-270
    a.LD('a1'); a.SUBC(32768); a.MULI(480); a.SHR(15); a.ST('px')
    a.LD('a2'); a.SUBC(32768); a.MULI(1080); a.SHR(15); a.ST('py4')          # Y pan x 4 (Q1 h)
    a.ADDC(540 * 4); a.ST('yc')
    a.LD('pk'); a.SHR(4); a.ST('phk')

    # ---- WAVES: swell wavelength 12.6 s, 0.45 band; WS = wave cycles per pixel (Q16), W0 at the pre-pixel,
    #      anchored to the garden (moves with X)
    a.LD('is'); a.MULI(1300); a.SHR(15); a.ST('kw')                 # 0.5 / (12.6 s) cycles per h, Q20
    a.IN('XS'); a.MUL('kw'); a.OUT('WS')
    a.LD('px'); a.MULI(2); a.ST('t0'); a.IN('DXM'); a.ADD('t0'); a.ST('t0'); a.LDI(0); a.SUB('t0')
    a.MUL('kw'); a.OUT('W0')

    # ---- RINGS: the zone reach Zq = 8 * 130 * 2^((K4 - 512) / 290) virtual px (38 .. 441), Q2 h
    a.LD('a4'); a.SUBC(32768); a.MULI(904); a.SHR(16); a.ADDI(512); a.ST('e8')     # e8 + 2 octaves (Q8)
    a.SHR(8); a.ST('ie'); a.MULI(256); a.ST('t0'); a.LD('e8'); a.SUB('t0'); a.rom(EXPB)
    a.MULI(260); a.SHR(15); a.ST('t0'); a.LD('ie'); a.rom(P2B); a.MUL('t0'); a.ST('zq'); a.OUT('ZQ')
    a.ADDI(256); a.ST('zr')

    # ---- STONES: swell (P12 past 50 %), presence ramps, radius (absent = - (Zq + 32 virtual px)), creep orbit
    w0 = a.new()
    a.LD('ap'); a.SUBC(32736); a.SKIP('GE'); a.LDI(0); a.MULI(461); a.SHR(10); a.ADDC(32768); a.ST('sw')
    a.LD('ap'); a.clamp0(32736, 't0'); a.MULI(389); a.SHR(10); a.ADDC(20316); a.ST('ss')
    a.LD('th'); a.SHR(4); a.CALL('SIN360'); a.ST('sth')
    a.LD('th'); a.SHR(4); a.ADDC(16384); a.ST('t3'); a.SUBC(65536); a.SKIP('LT'); a.ST('t3'); a.LD('t3')
    a.CALL('SIN360'); a.ST('cth')
    a.IN('DXM'); a.MULI(-2); a.ST('xp2'); a.LD('px'); a.MULI(4); a.ST('px4')
    for i in range(NST):
        cx, cy, R, asp, ang = STONES[i]
        ax, ay, dr, ph = ORBIT[i]
        bq, sq, sa = SHAPES[i]
        # presence
        if RAMP[i] is None:
            a.LDC(32768)
        else:
            p0, p1 = RAMP[i]
            a.LD('ap'); a.SUBC(p0); a.MULC(int(round(32768 * 1024 / (p1 - p0)))); a.SHR(10); a.clamp0(32768, 't0')
        a.ST('pa')
        # effective radius (Q2 h) = R * 8 * swell (* the small stone's own growth);
        # Rp = pa (Reff + zr) / 32768 - zr  (absent: -zr = -(Zq + 32 virtual px))
        a.LDC(R * 8); a.MUL('sw'); a.SHR(15)
        if i == 2:
            a.MUL('ss'); a.SHR(15)
        a.ADD('zr'); a.MUL('pa'); a.SHR(15); a.SUB('zr'); a.OUT('RP%d' % i)
        # creep: the stone's angle = +-th + phase; (ox, oy) = (ax sin, ay cos) of it, as the field's (sin, cos)
        # of th rotated by the stone's constant phase: ox = (s A1 + c A2) / 32768, oy = (s B1 + c B2) / 32768
        A1, A2, B1, B2 = orbit_k(i)
        a.LD('sth'); a.MULC(A1); a.ST('t0'); a.LD('cth'); a.MULC(A2); a.ADD('t0'); a.SHR(13); a.ST('ox')   # x 4
        a.LD('sth'); a.MULC(B1); a.ST('t0'); a.LD('cth'); a.MULC(B2); a.ADD('t0'); a.SHR(13); a.ST('oy')
        # dx0 = x_pre - cx (Q1 h, x_pre = -dxm h), cy (Q1 h from the top)
        a.LDC((cx - 960) * 4); a.ADD('px4'); a.ADD('ox'); a.ST('t0'); a.LD('xp2'); a.SUB('t0'); a.ST('dx%d' % i)
        a.LDC(cy * 4); a.ADD('py4'); a.ADD('oy'); a.ST('cy%d' % i)

    # ---- the ring phase (rings stream out of the stones), the camera gains (Osc: 2 x the swerve)
    a.LD('pr20'); a.SHR(4); a.ST('t0'); a.LDI(0); a.SUB('t0'); a.OUT('PR')
    a.LD('a6'); a.MULI(GDMAX); a.SHR(16); a.SKIP('NSRC'); a.MULI(2)
    a.OUT('GD')
    a.LD('a6'); a.MULI(KDMAX); a.SHR(16); a.ST('kd'); a.OUT('KD')
    a.IN('LM'); a.MUL('kd'); a.ST('t0'); a.LDI(0); a.SUB('t0'); a.OUT('ET0')
    a.OUT('T0')
    # line 0 (the hardware's line counter was cleared in the zone)
    a.JMP('LINE')
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field and per-line arithmetic; ryoanji.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


_INV_IN = {v: k for k, v in INS.items()}
_INV_OUT = {v: k for k, v in OUTS.items()}
_FLAGC = {1: 'GLIDE', 2: 'WAVES', 3: 'FINE', 4: 'SRC', 5: 'INK'}


def emulate(inp, flags, rf=None, pc0=0, max_instr=200000):
    """inp: dict over INS names (K1.. raw knobs, XS, YS, WC, LM, DXM, VY); flags: GLIDE, WAVES, FINE, SRC.
    rf: the register file (list of 256 ints, updated in place; None = the power-up file).  pc0: 0 = the
    per-field program, 1 = the per-line program.  Returns (outs dict by OUTS name, rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = pc0; lr = 0; cnt = 0; adr = 0
    outs = {}
    clocks = 1
    for _ in range(max_instr):
        w = UCODE[pc]; op = w >> 12; arg = w & 0xFFF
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
            acc = _sx(acc, 18) * _sx(b, 18)
            clocks += 17
        elif op == 8:
            rf[arg & 255] = acc & 0xFFFFFFFF
        elif op == 9:
            n = arg & 15
            if n == INS['ROM']: acc = FT[adr]
            elif n == INS['CNT']: acc = cnt
            else: acc = inp[_INV_IN[n]] & 0xFFFF
        elif op == 10:
            n = arg & 31
            if n == 0: adr = acc & 1023
            outs[_INV_OUT[n]] = acc
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags[_FLAGC[c]])
            if arg & 8: t = not t
            if t: npc = pc + 2
        elif op == 13:
            npc = arg & 1023
        elif op == 14:
            lr = pc + 1; npc = arg & 1023
        else:
            if arg == 0: npc = lr
            elif arg == 1: break
            else:
                cnt = 0
                while (acc >> 5) != 0:
                    acc >>= 1; cnt += 1
                clocks += cnt
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return outs, rf, clocks


# ---------------------------------------------------------------------------------------------------------
# package
# ---------------------------------------------------------------------------------------------------------
def vhd_hex(name, depth, width, vals):
    hexw = (width + 3) // 4
    mask = (1 << (hexw * 4)) - 1
    lines = ["    type %s is array (0 to %d) of std_logic_vector(%d downto 0);" % ("t_" + name.lower(), depth - 1, hexw * 4 - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % (hexw, v & mask) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    assert len(UCODE) <= 1024, len(UCODE)
    assert max(FT) <= 65535
    uc = UCODE + [0xF001] * (1024 - len(UCODE))
    parts = ["-- Generated by ryoanji.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package ryoanji_pkg is",
             vhd_hex("C_RY_FT", 1024, 16, FT),
             vhd_hex("C_RY_UC", 1024, 16, uc),
             vhd_hex("C_RY_RFI", 256, 32, RF_INIT)]
    # two stones share a square-root unit (alternate pixels): stones 0 + 1, 2 + 3 (512 entries: the odd-pixel
    # stone in the upper half)
    parts.append(vhd_hex("C_RY_SQP0", 512, 16, SQ[0] + SQ[1]))
    parts.append(vhd_hex("C_RY_SQP1", 512, 16, SQ[2] + SQ[3]))
    parts.append(vhd_hex("C_RY_WAV", 256, 16, WAV))
    parts += ["end package ryoanji_pkg;", ""]
    with open(os.path.join(HERE, "ryoanji_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
