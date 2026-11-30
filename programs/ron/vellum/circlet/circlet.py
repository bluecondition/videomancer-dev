#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CIRCLET v0.3.0 (Vellum) - build hook.  Writes circlet_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).  The integer model (.vellum_work/rb_circlet/imodel3.py) imports this file and runs the
same microprogram through emulate(), so the per-field arithmetic has one source.

The engine and the per-pixel circles are Vellum limacon's (24 -> 22 circle slots); only the per-field program
changed: it places the circles of a circles-in-circles packing (k = 3 or 2 equal children in every circle) at the
current phase of an endless one-generation zoom.

Package contents (block-RAM ROMs):
  C_CL_TAB  512 x 16   0 .. 255 round(32768 * 2^(i/256)); 256 .. 511 a quarter sine round(32768 sin(pi/2 j/256))
  C_CL_UC   2048 x 16  the per-field microprogram (PROGRAM below)
  C_CL_RFI  256 x 32   the register file at power-up (knob holds and glides at the TOML defaults, constants)
  C_CL_BKI  256 x 32   the circle-constant banks at power-up (every circle skipped)

Geometry (packing frame: the unit parent P at 0, never drawn):
  child j of a circle (centre z, radius s, frame turn T) at z + s c0 T rho^j, radius s r  (c0 = 1 - r,
  rho = e^(i 2 pi / k)); every child frame is turned by phi = pi + alpha against its parent (alpha = P12 SPIN),
  m = r e^(i phi).  The zoom target p* = c0 / (1 - m) is the fixed point of "enter child 0" (f(z) = c0 + m z).
  Screen (virtual 1080 px): X = Ps + A (z - p*), A = R0 Z^t u e^(-i phi t), Z = 1 / r, u = i w / |w| (w = 1 - m:
  P's centre sits straight above p*), R0 = the least radius with every screen corner inside P at t = 0 (so at
  t = 1 the target child covers the screen and the set one generation down replaces the set seamlessly).
  Drawn (k = 3): the 3 children (gen 1), their 9 children (gen 2), and the 9 grandchildren of the target child
  (gen 3, "newborns"); k = 2: 2 + 4 + 8 + the 8 great-grandchildren of the target child.  21 / 22 circles.
  Newborns: Bold Grey = full radius, their tone rises out of their parent's over the period; Ink / Fine = the
  radius grows from 0 (1 - (1 - t)^2).
  Tone: count c of circles over a pixel; the engine writes a 5-entry luma table LV[c] per field (ramp / 6-cycle /
  parity / rings) and the pixel path interpolates it by the summed coverage.

Bank words per circle slot (as limacon): 0 F00 (line 0, pixel -2), 1 KC' (line end, pass 1), 2 D0 | EM (bits
31 .. 27: e(3:2), m(1), skip(0)), 3 P2 (line end, pass 2); slot 24: dY0, A_Y, -, W | f0 << 16; slot 25: LV0 | LV1 << 16,
LV2 | LV3 << 16, LV4 | fine << 12.
F (units of 1/4 virtual px^2) = xs^2 (m - mV)^2 + floor(4 hy^2 (j - jV)^2) - lam (m - mV) - mu (j - jV) + G, V = the
pixel-grid point at the screen centre.  The coverage window is F >> (7 + e), e = 0 .. 3 (offset 2^(12 + e)).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def tab_rom():
    e = [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]
    s = [min(int(round(32768 * math.sin(math.pi / 2 * i / 256.0))), 32767) for i in range(256)]
    return e + s


TAB = tab_rom()
DEFAULTS = dict(k1=512, k2=512, k3=512, k5=700, k6=1023, p12=600)
NC = 22                                   # circle slots
MC_OFF = 3                                # the screen centre shows pixel W/2 - MC_OFF (generated avid + filter)
T6 = 6 << 22                              # the zoom phase wraps every 6 generations (the 6-step grey cycle)
CYC6 = [64, 356, 647, 939, 647, 356]      # Shaded: black, dark, light, white, light, dark
KCON = {3: dict(r=30415, c0=35121, lz=72580, rk=438), 2: dict(r=32768, c0=32768, lz=65536, rk=292)}

# ---------------------------------------------------------------------------------------------------------
# micro-assembler (Hardline flute's)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, YS=8, XS=9, W=10, ROM=11, NZ=13, ZERO=15)
CONDS = dict(LT=0, GLIDE=1, SHD=2, INK=3, FINE=4, K2=5, GE=8, NGLIDE=9, NSHD=10, NINK=11, NFINE=12, NK2=13)
OUTS = dict(ADR=0, CI=1, GT=2, EMR=3, B0=4, B1=5, B2=6, B3=7)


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
            def f(r):
                if isinstance(r, int):
                    r = 'C%d' % r if r >= 0 else 'Cm%d' % -r
                    self.reg(r, int(r[1:]) if r[1] != 'm' else -int(r[2:]))
                self.emit(op, self.reg(r))
            return f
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

    # macros ------------------------------------------------------------------------------------------
    def abs_(self, tmp):
        d = self.new()
        self.ST(tmp); self.SKIP('LT'); self.JMP(d); self.LDI(0); self.SUB(tmp)
        self.label(d)

    def ldk(self, v):
        if -2048 <= v <= 2047:
            self.LDI(v)
        else:
            self.LD(v)

    def addk(self, v):
        if -2048 <= v <= 2047:
            self.ADDI(v)
        else:
            self.ADD(v)

    def mulk(self, v):
        if -2048 <= v <= 2047:
            self.MULI(v)
        else:
            self.MUL(v)

    def setr(self, pairs):
        for r, v in pairs:
            self.ldk(v); self.ST(r)

    def iff(self, cond, then, other=None):
        """if SKIP-condition `cond` holds run then() else other()."""
        le, ld = self.new(), self.new()
        self.SKIP(cond); self.JMP(le)
        then()
        if other is not None:
            self.JMP(ld)
        self.label(le)
        if other is not None:
            other()
            self.label(ld)


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    for n, v in (('h1', D['k1']), ('h2', D['k2']), ('h3', D['k3']), ('h5', D['k5']), ('h6', D['k6']),
                 ('hp', D['p12'])):
        a.reg(n, v)
    for n, v in (('a1', D['k1']), ('a2', D['k2']), ('a3', D['k3']), ('a5', D['k5']), ('a6', D['k6']),
                 ('ap', D['p12'])):
        a.reg(n, v * 64)
    a.reg('ph', 0)
    for n, v in (('T24', 1 << 24), ('T6', T6), ('Q22', 1 << 22), ('C131072', 131072), ('C65536', 65536),
                 ('C2_30', 1 << 30), ('C16384', 16384), ('C4096', 4096)):
        a.reg(n, v)

    a.JMP('main')

    # ---- WRAP: ACC mod 2^24 (one turn), for ACC in [-2^24, 2^25)
    a.label('WRAP')
    a.ST('t'); a.SKIP('LT'); a.JMP('wrhi'); a.ADD('T24'); a.RET()
    a.label('wrhi')
    a.SUB('T24'); a.SKIP('GE'); a.ADD('T24'); a.RET()

    # ---- WRAP6: ACC mod 6 generations (6 * 2^22), for ACC in [-T6, 2 T6)
    a.label('WRAP6')
    a.ST('t'); a.SKIP('LT'); a.JMP('w6hi'); a.ADD('T6'); a.RET()
    a.label('w6hi')
    a.SUB('T6'); a.SKIP('GE'); a.ADD('T6'); a.RET()

    # ---- SINQ: ACC = 32768 sin(2 pi phi / 2^24), phi in ACC (0 .. 2^24 - 1): quarter table, 14-bit interpolation
    a.label('SINQ')
    a.ST('ssp'); a.SHR(22); a.ST('sq'); a.LD('ssp'); a.SHR(14); a.ST('sa10')
    a.LD('sq'); a.MULI(256); a.ST('x0'); a.LD('sa10'); a.SUB('x0'); a.ST('saa')
    a.LD('sa10'); a.MULI(128); a.MULI(128); a.ST('x0'); a.LD('ssp'); a.SUB('x0'); a.ST('sfr')
    a.LD('sq'); a.SHR(1); a.ST('sqh'); a.MULI(2); a.ST('x0'); a.LD('sq'); a.SUB('x0')
    a.SUBI(1); a.SKIP('GE'); a.JMP('sev')
    a.LD('sfr'); a.SUBI(1); a.SKIP('LT'); a.JMP('snz')
    a.LDI(256); a.SUB('saa'); a.ST('sa2'); a.LDI(0); a.ST('sf2'); a.JMP('slk')
    a.label('snz')
    a.LDI(255); a.SUB('saa'); a.ST('sa2'); a.LD('C16384'); a.SUB('sfr'); a.ST('sf2'); a.JMP('slk')
    a.label('sev')
    a.LD('saa'); a.ST('sa2'); a.LD('sfr'); a.ST('sf2')
    a.label('slk')
    a.LD('sa2'); a.ADDI(256); a.OUT('ADR'); a.IN('ROM'); a.ST('ss0')
    a.LD('sa2'); a.ADDI(257); a.OUT('ADR'); a.IN('ROM'); a.SUB('ss0'); a.ST('x0')
    a.LD('sf2'); a.MUL('x0'); a.SHR(14); a.ADD('ss0'); a.ST('x0')
    a.LD('sqh'); a.SUBI(1); a.SKIP('GE'); a.JMP('spos')
    a.LDI(0); a.SUB('x0'); a.RET()
    a.label('spos')
    a.LD('x0'); a.RET()

    # ---- EXPI: ACC = 32768 * 2^(L / 2^17), L in ACC (0 .. 2^18 - 1), table interpolated over 9 bits
    a.label('EXPI')
    a.ST('exl'); a.SUB('C131072'); a.SKIP('GE'); a.JMP('exlo')
    a.ST('exf'); a.LDI(1); a.ST('exo'); a.JMP('exm')
    a.label('exlo')
    a.LD('exl'); a.ST('exf'); a.LDI(0); a.ST('exo')
    a.label('exm')
    a.LD('exf'); a.SHR(9); a.ST('exi'); a.MULI(512); a.ST('x0'); a.LD('exf'); a.SUB('x0'); a.ST('exs')
    a.LD('exi'); a.OUT('ADR'); a.IN('ROM'); a.ST('ex0')
    a.LD('exi'); a.SUBI(255); a.SKIP('LT'); a.JMP('ex255')
    a.LD('exi'); a.ADDI(1); a.OUT('ADR'); a.IN('ROM'); a.JMP('exd')
    a.label('ex255')
    a.LD('C65536')
    a.label('exd')
    a.SUB('ex0'); a.ST('x0'); a.LD('exs'); a.MUL('x0'); a.SHR(9); a.ADD('ex0'); a.ST('exe')
    a.LD('exo'); a.SUBI(1); a.SKIP('GE'); a.JMP('exr')
    a.LD('exe'); a.ADD('exe'); a.RET()
    a.label('exr')
    a.LD('exe'); a.RET()

    # ---- SQRT: ACC = floor(sqrt(ACC)), 0 <= ACC < 2^31 (restoring, 16 steps)
    a.label('SQRT')
    a.ST('sqx'); a.LDI(0); a.ST('sqr'); a.LD('C2_30'); a.ST('sqb')
    a.label('sql')
    a.LD('sqr'); a.ADD('sqb'); a.ST('sqt'); a.LD('sqx'); a.SUB('sqt'); a.SKIP('GE'); a.JMP('sqn')
    a.ST('sqx'); a.LD('sqr'); a.SHR(1); a.ADD('sqb'); a.ST('sqr'); a.JMP('sqs')
    a.label('sqn')
    a.LD('sqr'); a.SHR(1); a.ST('sqr')
    a.label('sqs')
    a.LD('sqb'); a.SHR(2); a.ST('sqb'); a.SUBI(1); a.SKIP('LT'); a.JMP('sql')
    a.LD('sqr'); a.RET()

    # ---- DIV: ACC = floor(dvn / d) with dvd = d 2^B, dvb = 2^B set by the caller (restoring)
    a.label('DIV')
    a.LDI(0); a.ST('dvq')
    a.label('dvl')
    a.LD('dvn'); a.SUB('dvd'); a.SKIP('GE'); a.JMP('dvn_'); a.ST('dvn'); a.LD('dvq'); a.ADD('dvb'); a.ST('dvq')
    a.label('dvn_')
    a.LD('dvd'); a.SHR(1); a.ST('dvd'); a.LD('dvb'); a.SHR(1); a.ST('dvb'); a.SUBI(1); a.SKIP('LT'); a.JMP('dvl')
    a.LD('dvq'); a.RET()

    # ---- HG: hold (kin -> hc, a knob has to move 2 counts) and glide (hc -> ac, Q6, 1/16 of the gap per field,
    #      never under half a count, landing exactly; Glide Off: the held value)
    a.label('HG')
    hu, hk = a.new(), a.new()
    a.LD('kin'); a.SUB('hc'); a.ADDI(1); a.SKIP('GE'); a.JMP(hu); a.SUBI(3); a.SKIP('GE'); a.JMP(hk)
    a.label(hu); a.LD('kin'); a.ST('hc')
    a.label(hk)
    gsn, gad = a.new(), a.new()
    a.LD('hc'); a.MULI(64); a.ST('tg'); a.SKIP('GLIDE'); a.JMP(gsn)
    a.SUB('ac'); a.ST('gd'); a.abs_('x0'); a.SUBI(33); a.SKIP('GE'); a.JMP(gsn)
    a.LD('gd'); a.SHR(4); a.ST('gs')
    a.abs_('x0'); a.SUBI(32); a.SKIP('LT'); a.JMP(gad)
    a.LDI(32); a.ST('gs'); a.LD('gd'); a.SKIP('LT'); a.JMP(gad); a.LDI(-32); a.ST('gs')
    a.label(gad)
    a.LD('ac'); a.ADD('gs'); a.ST('ac'); a.RET()
    a.label(gsn)
    a.LD('tg'); a.ST('ac'); a.RET()

    # ---- ROT: (rtx, rty) *= rho (k = 3: e^(i 120 deg), 0.866 = 28378 / 2^15; k = 2: -1)
    a.label('ROT')
    a.SKIP('K2'); a.JMP('rot3')
    a.LDI(0); a.SUB('rtx'); a.ST('rtx'); a.LDI(0); a.SUB('rty'); a.ST('rty'); a.RET()
    a.label('rot3')
    a.LD('rtx'); a.MUL(28378); a.SHR(15); a.ST('rta')
    a.LD('rty'); a.MUL(28378); a.SHR(15); a.ST('rtb')
    a.LD('rtx'); a.SHR(1); a.ST('rtc'); a.LD('rty'); a.SHR(1); a.ST('rtd')
    a.LDI(0); a.SUB('rtc'); a.SUB('rtb'); a.ST('rtx')
    a.LD('rta'); a.SUB('rtd'); a.ST('rty'); a.RET()

    # ---- EMIT: one circle (ecx, ecy: centre, Q4 virtual px from the screen centre; erd: radius, Q4) into bank
    #      slot ci (then ci + 1).  Skipped if the radius is under 4 px or the circle misses the screen.
    a.label('EMIT')
    a.LD('ci'); a.OUT('CI'); a.ADDI(1); a.ST('ci')
    a.LD('erd'); a.SUBI(64); a.SKIP('GE'); a.JMP('eskip')
    a.LD('ecx'); a.abs_('x0'); a.SUB('erd'); a.addk(-(964 * 16)); a.SKIP('LT'); a.JMP('eskip')
    a.LD('ecy'); a.abs_('x0'); a.SUB('erd'); a.addk(-(544 * 16)); a.SKIP('LT'); a.JMP('eskip')
    # exact: skip when the screen rectangle's nearest point is farther than r + 2 px (Q2 squares)
    a.LD('ecx'); a.abs_('x0'); a.addk(-(960 * 16)); a.SKIP('GE'); a.LDI(0); a.SHR(2); a.ST('x0'); a.MUL('x0'); a.ST('x1')
    a.LD('ecy'); a.abs_('x0'); a.addk(-(540 * 16)); a.SKIP('GE'); a.LDI(0); a.SHR(2); a.ST('x0'); a.MUL('x0'); a.ADD('x1')
    a.ST('x1'); a.LD('erd'); a.SHR(2); a.ADDI(8); a.ST('x0'); a.MUL('x0'); a.ST('x2')
    a.LD('x1'); a.SUB('x2'); a.SKIP('LT'); a.JMP('eskip')
    # quantize: a = round(ux mx / 16), b = round(uy my / 16); g (Q4) = a gxm, b gym; lam = a kx; mu = b ky
    a.LD('ecx'); a.ADD('dx'); a.MUL('mx'); a.ADDI(8); a.SHR(4); a.ST('qa'); a.MUL('gxm'); a.ST('gx')
    a.LD('qa'); a.MUL('kx'); a.ST('lam')
    a.LD('ecy'); a.ADD('dy'); a.MUL('my'); a.ADDI(8); a.SHR(4); a.ST('qb'); a.MUL('gym'); a.ST('gy')
    a.LD('qb'); a.MUL('ky'); a.ST('mu')
    # r2 (Q8), G = gx^2 / 64 + gy^2 / 64 - r2 / 64  (1/4 px^2)
    a.LD('erd'); a.MUL('erd'); a.ST('r2')
    a.LD('gx'); a.MUL('gx'); a.SHR(6); a.ST('x0'); a.LD('gy'); a.MUL('gy'); a.SHR(6); a.ADD('x0'); a.ST('x0')
    a.LD('r2'); a.SHR(6); a.ST('x1'); a.LD('x0'); a.SUB('x1'); a.ST('G')
    # edge scale: T = (r2 >> 14) xs^2 = (r xs / 8)^2; L = floor(log2 T); L even (2a): window >> (a + 1), x 3/4;
    # L odd: >> (a + 2); window shift = 7 + e, e clamped to 0 .. 3
    a.LD('r2'); a.SHR(14); a.MUL('xs2'); a.ST('x0'); a.LDI(-1); a.ST('L')
    a.label('lzl')
    a.LD('x0'); a.SUBI(1); a.SKIP('GE'); a.JMP('lzd'); a.LD('L'); a.ADDI(1); a.ST('L'); a.LD('x0'); a.SHR(1)
    a.ST('x0'); a.JMP('lzl')
    a.label('lzd')
    a.LD('L'); a.SHR(1); a.ST('x1'); a.MULI(2); a.ST('x0'); a.LD('L'); a.SUB('x0'); a.ST('x2')
    a.SUBI(1); a.SKIP('LT'); a.JMP('lodd')
    a.LD('x1'); a.SUBI(6); a.ST('ee'); a.LDI(1); a.ST('mm'); a.JMP('lcl')
    a.label('lodd')
    a.LD('x1'); a.SUBI(5); a.ST('ee'); a.LDI(0); a.ST('mm')
    a.label('lcl')
    lc1, lc2 = a.new(), a.new()
    a.LD('ee'); a.SKIP('LT'); a.JMP(lc1); a.LDI(0); a.ST('ee'); a.ST('mm')
    a.label(lc1)
    a.LD('ee'); a.SUBI(4); a.SKIP('GE'); a.JMP(lc2); a.LDI(3); a.ST('ee'); a.LDI(0); a.ST('mm')
    a.label(lc2)
    a.LD('mm'); a.ADD('mm'); a.ST('x0'); a.LD('ee'); a.MULI(4); a.ADD('x0'); a.OUT('EMR')
    # F00 = S00 + lam mV2 + mu jV + G + 2^(12 + e)
    a.LD('C4096'); a.ST('x1'); a.LD('ee'); a.ST('x3')
    a.label('ofl')
    a.LD('x3'); a.SUBI(1); a.SKIP('GE'); a.JMP('ofd'); a.ST('x3'); a.LD('x1'); a.ADD('x1'); a.ST('x1'); a.JMP('ofl')
    a.label('ofd')
    a.LD('lam'); a.MUL('mV2'); a.ST('x0'); a.LD('mu'); a.MUL('jV'); a.ADD('x0'); a.ADD('G'); a.ADD('x1'); a.ADD('S00')
    a.OUT('B0')
    # KC' = A1 + lam (W + 5) - mu;  P2 = A2 - lam (W + 5) + mu;  D0 = D0x - lam
    a.LD('lam'); a.MUL('W5'); a.ST('x5'); a.ADD('A1'); a.SUB('mu'); a.OUT('B1')
    a.LD('A2'); a.SUB('x5'); a.ADD('mu'); a.OUT('B3')
    a.LD('D0x'); a.SUB('lam'); a.OUT('B2')
    a.RET()
    a.label('eskip')
    a.LDI(0); a.OUT('B0'); a.OUT('B1'); a.OUT('B3'); a.LDI(1); a.OUT('EMR'); a.LDI(0); a.OUT('B2'); a.RET()

    # ---- CYC: ACC = CYC6[ACC], ACC in 0 .. 11
    a.label('CYC')
    a.ST('cyi'); a.SUBI(6); a.SKIP('LT'); a.ST('cyi')
    for i in range(5):
        nx = a.new()
        a.LD('cyi'); a.SUBI(i + 1); a.SKIP('LT'); a.JMP(nx); a.LDI(CYC6[i]); a.RET()
        a.label(nx)
    a.LDI(CYC6[5]); a.RET()

    # ======================================================================================================
    a.label('main')
    # ---- knob holds and glides (Q6): K1, K2, K3, K6, P12 as values; K5 the Drift speed (1/8, landing exactly)
    for inp, h, acc in (('K1', 'h1', 'a1'), ('K2', 'h2', 'a2'), ('K3', 'h3', 'a3'), ('K6', 'h6', 'a6'),
                        ('P12', 'hp', 'ap')):
        a.IN(inp); a.ST('kin'); a.LD(h); a.ST('hc'); a.LD(acc); a.ST('ac'); a.CALL('HG')
        a.LD('hc'); a.ST(h); a.LD('ac'); a.ST(acc)
    u5, k5 = a.new(), a.new()
    a.IN('K5'); a.SUB('h5'); a.ADDI(1); a.SKIP('GE'); a.JMP(u5); a.SUBI(3); a.SKIP('GE'); a.JMP(k5)
    a.label(u5); a.IN('K5'); a.ST('h5')
    a.label(k5)
    sn, ad, dn = a.new(), a.new(), a.new()
    a.LD('h5'); a.MULI(64); a.ST('tg'); a.SKIP('GLIDE'); a.JMP(sn)
    a.SUB('a5'); a.ST('gd'); a.abs_('x0'); a.SUBI(9); a.SKIP('GE'); a.JMP(sn)
    a.LD('gd'); a.SHR(3); a.ST('gs'); a.LD('a5'); a.ADD('gs'); a.ST('a5'); a.JMP(dn)
    a.label(sn)
    a.LD('tg'); a.ST('a5')
    a.label(dn)

    # ---- mode values (limacon's).  xs = x step in half virtual px (2 / 3 / 4); ys = Q8 virtual lines per line
    a.IN('XS'); a.ST('xs'); a.MUL('xs'); a.ST('xs2')
    l3, l4, ld = a.new(), a.new(), a.new()
    a.LD('xs'); a.SUBI(3); a.SKIP('LT'); a.JMP(l3)
    a.setr((('mx', 8), ('gxm', 2), ('kx', 1), ('rx', 4096))); a.JMP(ld)
    a.label(l3)
    a.LD('xs'); a.SUBI(4); a.SKIP('LT'); a.JMP(l4)
    a.setr((('mx', 4), ('gxm', 4), ('kx', 3), ('rx', 2731))); a.JMP(ld)
    a.label(l4)
    a.setr((('mx', 16), ('gxm', 1), ('kx', 1), ('rx', 2048)))
    a.label(ld)
    a.IN('YS'); a.ST('ys'); a.SHR(1); a.ST('ys2'); a.LD('ys'); a.SHR(4); a.ST('hy16')
    a.LD('ys'); a.SHR(5); a.addk(-8640); a.ST('y0')
    a.LD('ys'); a.SHR(5); a.ST('ky'); a.LDI(1); a.ST('my'); a.LDI(16); a.ST('gym')
    a.label('syl')
    a.LD('my'); a.SUBI(8); a.SKIP('LT'); a.JMP('syd')
    a.LD('ky'); a.SHR(1); a.ST('x0'); a.MULI(2); a.ST('x1'); a.LD('ky'); a.SUB('x1'); a.SUBI(1); a.SKIP('LT')
    a.JMP('syd')
    a.LD('x0'); a.ST('ky'); a.LD('my'); a.ADD('my'); a.ST('my'); a.LD('gym'); a.SHR(1); a.ST('gym'); a.JMP('syl')
    a.label('syd')
    a.LD('hy16'); a.MUL(4096); a.ST('dvd'); a.LD(4096); a.ST('dvb'); a.LD('C65536'); a.ST('dvn'); a.CALL('DIV')
    a.ST('rhy')
    a.IN('W'); a.ST('W'); a.SHR(1); a.SUBI(MC_OFF); a.ST('mc')
    # the grid point V at the screen centre: mV = mc; jV = floor(-y0 / hy16); (dx, dy) = 0 - V (Q4)
    a.LD('mc'); a.ST('mV'); a.LDI(0); a.ST('dx')
    a.LDI(0); a.SUB('y0'); a.ST('x1'); a.MUL('rhy'); a.SHR(16); a.ST('jV')
    a.MUL('hy16'); a.ST('x0'); a.LD('x1'); a.SUB('x0'); a.ST('dy')

    # ---- k: zone 0 = 2 children, 1 = 3
    a.IN('NZ'); a.ST('nz')
    a.SKIP('K2'); a.JMP('k3set')
    c = KCON[2]; a.setr((('kk', 2), ('rr', c['r']), ('c0', c['c0']), ('lz', c['lz']), ('rk', c['rk']))); a.JMP('kdone')
    a.label('k3set')
    c = KCON[3]; a.setr((('kk', 3), ('rr', c['r']), ('c0', c['c0']), ('lz', c['lz']), ('rk', c['rk'])))
    a.label('kdone')

    # ---- spin: alpha (Q24 turns) = (P12 - 512) * 60 deg / 512, an 8-count detent at the centre
    a.LD('ap'); a.SHR(6); a.SUBI(512); a.ST('pv'); a.abs_('x0'); a.SUBI(9); a.SKIP('LT'); a.JMP('spd')
    a.LDI(0); a.ST('pv')
    a.label('spd')
    a.LD('pv'); a.MUL(5461); a.ST('alf')
    # m = r e^(i (pi + alpha)) = -r (cos alpha, sin alpha)  (Q16)
    a.LD('alf'); a.ADD(1 << 22); a.CALL('WRAP'); a.CALL('SINQ'); a.MUL('rr'); a.SHR(15); a.ST('x0')
    a.LDI(0); a.SUB('x0'); a.ST('mr')
    a.LD('alf'); a.CALL('WRAP'); a.CALL('SINQ'); a.MUL('rr'); a.SHR(15); a.ST('x0')
    a.LDI(0); a.SUB('x0'); a.ST('mi')
    # w = 1 - m; |w| (Q14) = sqrt(|w|^2 in Q28); inv = 2^29 / |w|_Q14 (Q15 of 1/|w|)
    a.LD('C65536'); a.SUB('mr'); a.ST('wx')
    a.SHR(2); a.ST('x0'); a.MUL('x0'); a.ST('x1'); a.LD('mi'); a.SHR(2); a.ST('x0'); a.MUL('x0'); a.ADD('x1')
    a.CALL('SQRT'); a.ST('wn')
    a.MUL(65536); a.ST('dvd'); a.LD('C65536'); a.ST('dvb'); a.LD(1 << 29); a.ST('dvn'); a.CALL('DIV'); a.ST('inv')
    # beta = |p*| = c0 / |w| (Q16); u = i w / |w| = (mi, wx) / |w| (Q15)
    a.LD('c0'); a.MUL('inv'); a.SHR(15); a.ST('beta')
    a.LD('mi'); a.MUL('inv'); a.SHR(16); a.ST('ux')
    a.LD('wx'); a.MUL('inv'); a.SHR(16); a.ST('uy')

    # ---- pan: the zoom target on screen, +-384 x +-216 virtual px (Q4)
    a.LD('a1'); a.SHR(6); a.SUBI(512); a.MULI(12); a.ST('psx')
    a.LD('a2'); a.SHR(6); a.SUBI(512); a.MULI(27); a.SHR(2); a.ST('psy')
    # ---- R0 (Q4): the least radius putting every screen corner inside P (P's centre beta R0 above p*):
    #      R(a) = (ay beta + sqrt((ay beta)^2 + q |a|^2)) / q, q = 1 - beta^2, over ax = 960 + |px|, ay = +-540 - py
    a.LD('beta'); a.MUL('beta'); a.SHR(17); a.ST('x0'); a.LD(1 << 15); a.SUB('x0'); a.ST('qq')      # q (Q15)
    a.MUL(65536); a.ST('dvd'); a.LD('C65536'); a.ST('dvb'); a.LD(1 << 30); a.ST('dvn'); a.CALL('DIV')
    a.ST('iq')                                                                                     # 1/q (Q15)
    a.LD('psx'); a.abs_('x0'); a.addk(960 * 16); a.ST('cax')
    a.LDI(0); a.ST('R0')
    for sgn in (1, -1):
        a.LD(540 * 16 * sgn); a.SUB('psy'); a.ST('cay')
        a.MUL('beta'); a.SHR(16); a.ST('cab')                                                     # ay beta (Q4)
        a.LD('cax'); a.SHR(2); a.ST('x0'); a.MUL('x0'); a.ST('x1')
        a.LD('cay'); a.SHR(2); a.ST('x0'); a.MUL('x0'); a.ADD('x1'); a.ST('x1')                 # |a|^2 (Q4)
        a.SHR(9); a.MUL('qq'); a.SHR(6); a.ST('x1')                                              # q |a|^2 (Q4)
        a.LD('cab'); a.SHR(2); a.ST('x0'); a.MUL('x0'); a.ADD('x1')                             # + (ay beta)^2
        a.CALL('SQRT'); a.MULI(4); a.ADD('cab'); a.MUL('iq'); a.SHR(15); a.ST('x0')              # R (Q4)
        a.SUB('R0'); a.SKIP('LT'); a.LD('x0'); a.SKIP('LT'); a.ST('R0')
    # margin: + 1/32 + 16 px (also covers the camera's shrink of the target child's rim at t = 1)
    a.LD('R0'); a.SHR(5); a.ADD('R0'); a.ADDI(256); a.ST('R0')

    # ---- the camera's table gain: Gt = (R0px^2 >> 12) K6 >> 10 * 81 / 8  (white at 100 %: ~0.28 R0^2 px^2, capped
    #      by the 8191 table limit), at most 16383
    a.LD('R0'); a.SHR(4); a.ST('x0'); a.MUL('x0'); a.SHR(12); a.ST('x0'); a.LD('a6'); a.SHR(6); a.MUL('x0')
    a.SHR(10); a.MULI(81); a.SHR(3); a.ST('x0'); a.addk(-16383); a.SKIP('LT'); a.LD(16383); a.SKIP('GE'); a.LD('x0')
    a.OUT('GT')

    # ---- Drift: |v| < 24 still; else 2^(-12 + ls / 64) generations per field, ls = 1.047 (|v| - 24) (top 2^-4);
    #      the phase ph (Q22 per generation) wraps every 6 generations
    a.LD('a5'); a.SHR(6); a.SUBI(512); a.ST('v'); a.abs_('x0'); a.SUBI(24); a.SKIP('GE'); a.JMP('still')
    a.ST('u'); a.SHR(5); a.ST('x0'); a.LD('u'); a.SHR(6); a.ADD('x0'); a.ADD('u'); a.ST('ls')
    a.SHR(6); a.ST('kk2'); a.MULI(64); a.ST('x0'); a.LD('ls'); a.SUB('x0'); a.MULI(4); a.OUT('ADR'); a.IN('ROM')
    a.SHR(5); a.ST('w')
    a.label('dl')
    a.LD('kk2'); a.SUBI(1); a.SKIP('GE'); a.JMP('dd'); a.ST('kk2'); a.LD('w'); a.ADD('w'); a.ST('w'); a.JMP('dl')
    a.label('dd')
    a.LD('v'); a.SKIP('LT'); a.JMP('vpos')
    a.LD('ph'); a.SUB('w'); a.CALL('WRAP6'); a.ST('ph'); a.JMP('still')
    a.label('vpos')
    a.LD('ph'); a.ADD('w'); a.CALL('WRAP6'); a.ST('ph')
    a.label('still')
    # ---- tau = ph + K3 (one generation over the knob's travel); n = generation index 0 .. 5, t (Q22)
    a.LD('a3'); a.MULI(64); a.ADD('ph'); a.CALL('WRAP6'); a.ST('tt'); a.LDI(0); a.ST('nn')
    a.label('tnl')
    a.LD('tt'); a.SUB('Q22'); a.SKIP('GE'); a.JMP('tnd'); a.ST('tt'); a.LD('nn'); a.ADDI(1); a.ST('nn'); a.JMP('tnl')
    a.label('tnd')
    a.LD('tt'); a.SHR(5); a.ST('t17'); a.LD('tt'); a.SHR(10); a.ST('t12')

    # ---- |A| = R0 Z^t (Q4): Z^t = 2^(t log2 Z)
    a.LD('t17'); a.MUL('lz'); a.SHR(16); a.CALL('EXPI'); a.MUL('R0'); a.SHR(15); a.ST('AA')
    # ---- the turn: omega = -(1/2 + alpha) t (turns, Q24)
    a.LD('alf'); a.ADD(1 << 23); a.SHR(7); a.MUL('t17'); a.SHR(10); a.ST('x0'); a.LDI(0); a.SUB('x0')
    a.ADD('T24'); a.CALL('WRAP'); a.ST('om')
    a.ADD(1 << 22); a.CALL('WRAP'); a.CALL('SINQ'); a.ST('co')
    a.LD('om'); a.CALL('SINQ'); a.ST('so')
    # e = u e^(i omega) (Q15)
    a.LD('ux'); a.MUL('co'); a.ST('x0'); a.LD('uy'); a.MUL('so'); a.ST('x1'); a.LD('x0'); a.SUB('x1'); a.SHR(15)
    a.ST('ex')
    a.LD('ux'); a.MUL('so'); a.ST('x0'); a.LD('uy'); a.MUL('co'); a.ADD('x0'); a.SHR(15); a.ST('ey')
    # P0 = Ps + |A| beta (so, -co): P's centre (Q4)
    a.LD('AA'); a.MUL('beta'); a.SHR(16); a.ST('x2')
    a.MUL('so'); a.SHR(15); a.ADD('psx'); a.ST('P0x')
    a.LD('x2'); a.MUL('co'); a.SHR(15); a.ST('x0'); a.LD('psy'); a.SUB('x0'); a.ST('P0y')
    # V1 = |A| c0 e;  V(g+1) = V(g) m;  rad1 = |A| r, rad(g+1) = rad(g) r
    a.LD('AA'); a.MUL('c0'); a.SHR(16); a.ST('x2')
    a.MUL('ex'); a.SHR(15); a.ST('V1x'); a.LD('x2'); a.MUL('ey'); a.SHR(15); a.ST('V1y')
    for g in (2, 3, 4):
        p, q = 'V%d' % (g - 1), 'V%d' % g
        a.LD(p + 'x'); a.MUL('mr'); a.ST('x0'); a.LD(p + 'y'); a.MUL('mi'); a.ST('x1'); a.LD('x0'); a.SUB('x1')
        a.SHR(16); a.ST(q + 'x')
        a.LD(p + 'x'); a.MUL('mi'); a.ST('x0'); a.LD(p + 'y'); a.MUL('mr'); a.ADD('x0'); a.SHR(16); a.ST(q + 'y')
    a.LD('AA'); a.MUL('rr'); a.SHR(16); a.ST('rad1')
    for g in (2, 3, 4):
        a.LD('rad%d' % (g - 1)); a.MUL('rr'); a.SHR(16); a.ST('rad%d' % g)
    # newborn radius: Bold Grey full; Ink or Fine grows by 1 - (1 - t)^2
    a.LD('rad3'); a.ST('radn3'); a.LD('rad4'); a.ST('radn4')
    gro, gdn = a.new(), a.new()
    a.SKIP('NINK'); a.JMP(gro); a.SKIP('NFINE'); a.JMP(gro); a.JMP(gdn)
    a.label(gro)
    a.LD('C4096'); a.SUB('t12'); a.ST('x0'); a.MUL('x0'); a.SHR(12); a.ST('x0'); a.LD('C4096'); a.SUB('x0')
    a.ST('gf')                                                                                     # Q12
    a.LD('rad3'); a.MUL('gf'); a.SHR(12); a.ST('radn3'); a.LD('rad4'); a.MUL('gf'); a.SHR(12); a.ST('radn4')
    a.label(gdn)

    # ---- shared words (slot 24): line-y DDA and the bank's width (limacon's)
    a.LD('mV'); a.ADDI(2); a.ST('mV2'); a.MUL('xs'); a.ST('x0'); a.MUL('x0'); a.ST('S00')
    a.LD('mV'); a.ADD('mV'); a.ADDI(3); a.MUL('xs2'); a.ST('x0'); a.LDI(0); a.SUB('x0'); a.ST('D0x')
    a.LD('W'); a.ADDI(4); a.ST('W4'); a.MUL('D0x'); a.ST('x0')
    a.LD('W4'); a.MUL('xs2'); a.ST('x1'); a.LD('W'); a.ADDI(3); a.MUL('x1'); a.ADD('x0'); a.ST('x0')
    a.LDI(0); a.SUB('x0'); a.ST('KCx')
    a.LD('W'); a.ADDI(5); a.ST('W5')
    a.LD('x1'); a.ADD('x1'); a.ST('x0'); a.LD('KCx'); a.SUB('D0x'); a.SUB('x0'); a.ST('A1')
    a.LD('D0x'); a.SUB('KCx'); a.ST('A2')
    a.LD('ys2'); a.MUL('jV'); a.ST('x0'); a.SHR(11); a.ST('vh'); a.MUL(2048); a.ST('x1'); a.LD('x0'); a.SUB('x1')
    a.ST('vl'); a.MUL('vl'); a.ST('x2'); a.SHR(12); a.ST('x3'); a.MUL(4096); a.ST('x1'); a.LD('x2'); a.SUB('x1')
    a.ST('f0')
    a.LD('vh'); a.MUL('vh'); a.MULI(1024); a.ST('x1'); a.LD('vh'); a.MUL('vl'); a.ADD('x1'); a.ADD('x3')
    a.ADD('S00'); a.ST('S00')
    a.LDI(1); a.SUB('jV'); a.SUB('jV'); a.MUL('ys2'); a.ST('x0'); a.SHR(11); a.ST('x1'); a.MUL(2048); a.ST('x2')
    a.LD('x0'); a.SUB('x2'); a.MUL('ys2'); a.ST('x2'); a.LD('x1'); a.MUL('ys2')
    for _ in range(11):
        a.ST('x3'); a.ADD('x3')
    a.ADD('x2'); a.ST('dY0')
    a.LDI(24); a.OUT('CI'); a.LD('dY0'); a.OUT('B0')
    a.LD('ys2'); a.MUL('ys2'); a.ST('x0'); a.ADD('x0'); a.OUT('B1')
    a.LD('f0'); a.MUL(65536); a.ADD('W'); a.OUT('B3')

    # ---- the tone table LV[0 .. 4] (slot 25), by mode.  sf (Q12) = clamp(8 t - 7, 0, 1): the cyclic laws' gap tone
    #      cross-fades into the next generation's over the last eighth of the period (the camera can shrink the
    #      target child's rim into view at the wrap)
    a.LD('t12'); a.addk(-3584); a.SKIP('GE'); a.LDI(0); a.MULI(8); a.ST('sf')
    def lv_store(c):
        a.ST('lv%d' % c)

    def fine():
        def fink():
            for c, v in enumerate((64, 939, 64, 939, 64)):
                a.ldk(v); lv_store(c)
            a.iff('SHD', lambda: [x for c in range(5) for x in (a.LDI(1003), a.SUB('lv%d' % c), lv_store(c))])
        def fgrey():
            a.iff('SHD', lambda: [x for c, v in enumerate((283, 939, 939, 939, 939)) for x in (a.ldk(v), lv_store(c))],
                  lambda: [x for c, v in enumerate((64, 939, 939, 939, 939)) for x in (a.ldk(v), lv_store(c))])
        a.iff('INK', fink, fgrey)

    def bold():
        def ink():
            # LV[c] = parity of c + n (+1 when Shaded): white if odd
            a.LD('nn'); a.SKIP('NSHD'); a.ADDI(1); a.ST('x2')
            for c in range(5):
                a.LD('x2'); a.ADDI(c); a.ST('x0'); a.SHR(1); a.MULI(2); a.ST('x1'); a.LD('x0'); a.SUB('x1')
                a.MULI(875); a.ADDI(64); lv_store(c)
            a.LD('lv1'); a.SUB('lv0'); a.MUL('sf'); a.SHR(12); a.ADD('lv0'); lv_store(0)
        def grey():
            def shaded():
                # LV[c] = CYC6[(c + n) mod 6], the newborns' LV[D] rises from CYC6[D - 1 + n] to CYC6[D + n]
                for c in range(5):
                    a.LD('nn'); a.ADDI(c); a.CALL('CYC'); lv_store(c)
                a.LD('lv1'); a.SUB('lv0'); a.MUL('sf'); a.SHR(12); a.ADD('lv0'); lv_store(0)
                def fade(D_):
                    a.LD('lv%d' % D_); a.SUB('lv%d' % (D_ - 1)); a.MUL('t12'); a.SHR(12); a.ADD('lv%d' % (D_ - 1))
                    lv_store(D_)
                a.iff('K2', lambda: fade(4), lambda: fade(3))
            def ramp():
                # LV[c] = 64 + clamp((c - t) rk, 0, 875): k = 3 black .. white over 2 steps, k = 2 over 3
                for c in range(5):
                    l0, l1 = a.new(), a.new()
                    a.LD(c * 4096); a.SUB('t12'); a.MUL('rk'); a.SHR(12); a.SKIP('GE'); a.LDI(0); a.ST('x0')
                    a.addk(-875); a.SKIP('LT'); a.LDI(0); a.addk(875 + 64); lv_store(c)
            a.iff('SHD', shaded, ramp)
        a.iff('INK', ink, grey)

    a.iff('FINE', fine, bold)
    a.LDI(25); a.OUT('CI')
    a.LD('lv1'); a.MUL(65536); a.ADD('lv0'); a.OUT('B0')
    a.LD('lv3'); a.MUL(65536); a.ADD('lv2'); a.OUT('B1')
    a.LD('lv4'); a.SKIP('NFINE'); a.addk(4096); a.OUT('B2')
    # slot 26: the steps DV[c] = LV[c + 1] - LV[c] (11-bit two's complement fields)
    a.LDI(26); a.OUT('CI')
    for c in range(4):
        a.LD('lv%d' % (c + 1)); a.SUB('lv%d' % c); a.ST('dv%d' % c)
    for w_, (lo, hi) in enumerate(((0, 1), (2, 3))):
        a.LD('dv%d' % lo); a.SKIP('GE'); a.ADD(2048); a.ST('x0')
        a.LD('dv%d' % hi); a.MUL(65536); a.ADD('x0'); a.OUT('B0' if w_ == 0 else 'B1')

    # ---- the circles
    a.LDI(0); a.ST('ci')

    def gen(fixed, varying, rad):
        depth = len(varying)

        def body(lv):
            if lv == depth:
                for ax in 'xy':
                    a.LD(fixed[0] + ax)
                    for f in fixed[1:]:
                        a.ADD(f + ax)
                    for v in varying:
                        a.ADD('c' + v + ax)
                    a.ST('ec' + ax)
                a.LD(rad); a.ST('erd'); a.CALL('EMIT')
                return
            v = varying[lv]
            a.LD(v + 'x'); a.ST('c' + v + 'x'); a.LD(v + 'y'); a.ST('c' + v + 'y'); a.LDI(0); a.ST('n' + v)
            top = a.new(); a.label(top)
            body(lv + 1)
            a.LD('c' + v + 'x'); a.ST('rtx'); a.LD('c' + v + 'y'); a.ST('rty'); a.CALL('ROT')
            a.LD('rtx'); a.ST('c' + v + 'x'); a.LD('rty'); a.ST('c' + v + 'y')
            a.LD('n' + v); a.ADDI(1); a.ST('n' + v); a.SUB('kk'); a.SKIP('GE'); a.JMP(top)
        body(0)

    gen(['P0'], ['V1'], 'rad1'); gen(['P0'], ['V1', 'V2'], 'rad2')
    a.SKIP('K2'); a.JMP('em3')
    gen(['P0'], ['V1', 'V2', 'V3'], 'rad3'); gen(['P0', 'V1'], ['V2', 'V3', 'V4'], 'radn4')
    a.JMP('emd')
    a.label('em3')
    gen(['P0', 'V1'], ['V2', 'V3'], 'radn3')
    a.label('emd')
    # remaining slots: skipped
    a.label('rsl')
    a.LD('ci'); a.SUBI(NC); a.SKIP('LT'); a.JMP('rsd')
    a.LD('ci'); a.OUT('CI'); a.ADDI(1); a.ST('ci'); a.CALL('eskip'); a.JMP('rsl')
    a.label('rsd')
    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field arithmetic; circlet.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def emulate(inp, flags, rf=None, max_instr=600000, check=False):
    """inp: dict over INS names (K1.. raw knobs, YS, XS, W, NZ); flags: GLIDE, SHD, INK, FINE (0/1).
    rf: the register file (list of 256 ints, updated in place; None = the power-up file).
    Returns (bank: dict (ci, sel) -> 32-bit word, outs: dict, rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = 0; lr = 0; adr = 0; ci = 0; em = 0
    bank = {}
    outs = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}
    fl = {1: flags['GLIDE'], 2: flags['SHD'], 3: flags['INK'], 4: flags['FINE'], 5: int(inp['NZ'] == 0)}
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
            if check:
                assert -(1 << 17) <= acc < (1 << 17) and -(1 << 17) <= b < (1 << 17), (pc, acc, b)
            acc = _sx(acc, 18) * _sx(b, 18)
            clocks += 17
        elif op == 8:
            if check:
                assert -(1 << 31) <= acc < (1 << 31), (pc, acc)
            rf[arg & 255] = acc & 0xFFFFFFFF
        elif op == 9:
            n = arg & 15
            if n == INS['ROM']: acc = TAB[adr]
            elif n in (12, 14, 15): acc = 0
            else: acc = inp[inv[n]]
        elif op == 10:
            n = arg & 15
            if n == OUTS['ADR']: adr = acc & 511
            elif n == OUTS['CI']: ci = acc & 31
            elif n == OUTS['GT']: outs['GT'] = acc & 0x3FFF
            elif n == OUTS['EMR']: em = acc & 31
            elif 4 <= n <= 7:
                sel = n - 4
                if sel == 2:
                    word = (em << 27) | (acc & 0x7FFFFFF)
                else:
                    word = acc & 0xFFFFFFFF
                bank[(ci, sel)] = word
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(fl.get(c, flags['GLIDE']))
            if arg & 8: t = not t
            if t: npc = pc + 2
        elif op == 13:
            npc = arg & 2047
        elif op == 14:
            lr = pc + 1; npc = arg & 2047
        else:
            if arg == 0: npc = lr
            elif arg == 1: break
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return bank, outs, rf, clocks


def bank_init():
    """256 x 32: two banks of (32 slots x 4 words); every circle skipped (EM skip bit), W = 0, LV = black."""
    out = [0] * 256
    for b in range(2):
        for c in range(32):
            out[b * 128 + c * 4 + 2] = 1 << 27
        out[b * 128 + 25 * 4 + 0] = 64 | (64 << 16)
        out[b * 128 + 25 * 4 + 1] = 64 | (64 << 16)
        out[b * 128 + 25 * 4 + 2] = (1 << 27) | 64
    return out


def vhd_table(name, depth, width, vals, typ="unsigned"):
    digits = (width + 3) // 4
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    mask = (1 << width) - 1
    if width % 4 == 0:
        items = ['x"%0*X"' % (digits, v & mask) for v in vals]
    else:
        items = ['"' + format(v & mask, "0%db" % width) + '"' for v in vals]
    per = 16 if width % 4 == 0 else 8
    for i in range(0, len(items), per):
        lines.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    assert len(UCODE) <= 2048, len(UCODE)
    uc = UCODE + [0xF001] * (2048 - len(UCODE))
    parts = ["-- Generated by circlet.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package circlet_pkg is",
             vhd_table("C_CL_TAB", 512, 16, TAB),
             vhd_table("C_CL_UC", 2048, 16, uc, "std_logic_vector"),
             vhd_table("C_CL_RFI", 256, 32, RF_INIT, "std_logic_vector"),
             vhd_table("C_CL_BKI", 256, 32, bank_init(), "std_logic_vector"),
             "end package circlet_pkg;", ""]
    with open(os.path.join(HERE, "circlet_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
