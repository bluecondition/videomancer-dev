#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
REULEAUX v0.1.0 (Vellum) - build hook.  Writes reuleaux_pkg.vhd next to this file (pure python: the builder runs
it with the system python3).  The integer model (.vellum_work/rb_reuleaux/imodel.py) imports this file and runs
the same microprogram through emulate(), so the per-field and per-line arithmetic has one source.

The engine is Hardline flute's / Vellum corolla's: a 37-bit accumulator, a 256 x 32-bit register file in block
RAM, one adder, a serial 18 x 18 signed multiplier and a serial right shift; micro-op = 4-bit opcode + 12-bit
operand; three clocks per op, a multiply 20, a shift 2 + n.  Address 0 is started at every vblank-zone start
(the per-field program, which ends by computing line 0); address 1 is started by the line loader once per line
(the per-line routine: the NEXT line's row values).  The per-line routine leaves its results in register-file
words 0 .. 9; the loader copies them into the pixel path's row registers in the line's blanking.

Geometry (see reuleaux.vhd): x in h (half virtual px), y in Q8 virtual px, edge distances E in 1/16 px.
A Reuleaux triangle of width w = r s rolls in a w-square centred on its cell (centroid c(phi) = w ccx(phi),
w ccx(phi + 30 deg)); its edge distance is E = G (w^2 - R^2 - |p|^2) + min(P, -P/2 - |Q|) with
P = 2GR p.e(phi + 90), Q = G sqrt3 R p.e(phi), G = 1 / (2 w px).  Its interior (the rim band, K4 Nest) is E > b.

Package contents (block-RAM ROMs):
  C_RX_FT    1024 x 16  the engine's tables (see the layout below)
  C_RX_UC    1024 x 16  the microprogram
  C_RX_RFI   256 x 32   the register file at power-up (holds and glides at the TOML defaults, constants)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

DEFAULTS = dict(k1=512, k2=512, k3=440, k4=420, k5=670, k6=1023, p12=716)


def r_q15(p):
    """width / cell (Q15) by the P12 glide (Q6 0 .. 65472): 0.55 .. 1.0 rising, a detent at 1.0, 1.0 .. 1.4."""
    if p < 44521:
        return 18022 + ((p * 21706) >> 16)
    if p < 47140:
        return 32768
    return 32768 + (((p - 47140) * 46858) >> 16)


def support(phi, theta):
    """support function of a unit-width Reuleaux triangle (centroid 0) turned by phi, direction theta"""
    R = 1.0 / math.sqrt(3.0)
    d = (theta - (phi + math.pi / 6)) % (2 * math.pi / 3)
    dv = abs(d - math.pi / 3)
    da = min(d, 2 * math.pi / 3 - d)
    return R * math.cos(dv) if dv <= math.pi / 6 else 1.0 - R * math.cos(da)


def ccx(phi):
    """centroid x / width while rolling in the unit square (screen axes, y down)"""
    return (support(phi, math.pi) - support(phi, 0.0)) / 2


# ---------------------------------------------------------------------------------------------------------
# the engine's table ROM
# ---------------------------------------------------------------------------------------------------------
SINB, EXPB, INVRB, CCXB, KXSB, CPB, P2B = 0, 257, 513, 770, 899, 904, 909
CCX_OFF = 4096
FT = [int(round(32768 * math.sin(i * math.pi / 512.0))) for i in range(257)]
FT += [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]
FT += [int(round(16384 * 32768.0 / r_q15(min(i * 256, 65472)))) for i in range(257)]
FT += [CCX_OFF + int(round(32768 * ccx(math.radians(60.0 * i / 128)))) for i in range(129)]
FT += [0, 0] + [int(round(32768.0 / x)) for x in (2, 3, 4)]                     # KXS[xs] = 32768 / xs
FT += [0, 0] + [int(round(16 / math.sqrt(3) * 4096.0 / x)) for x in (2, 3, 4)]  # CP[xs]  = (16/sqrt3) 4096 / xs
FT += [1 << k for k in range(10)]
assert len(FT) == 919, len(FT)
FT += [0] * (1024 - len(FT))

# ---------------------------------------------------------------------------------------------------------
# micro-assembler (flute's / corolla's)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, P12=7, XS=8, YS=9, ROM=11, CNT=12, LM=13, DXM=14)
CONDS = dict(LT=0, GLIDE=1, WAVE=2, FINE=3, GE=8, NGLIDE=9, NWAVE=10, NFINE=11)
OUTS = dict(ADR=0, U0=1, SH=2, IP=3, WP=4, P0=5, IQ=6, WQ=7, Q0=8, IC=9, WC=10, C0=11, BIN=12,
            APS=18, AQS=19, C2S=20, GT=21, HW=22, CG=23, CT0=24, CDO=25, RDY=27, UHI=28)
# the per-line results: register-file words 0 .. 6 (the loader's order)
LINE_REGS = ['L_P0', 'L_P2', 'L_Q0', 'L_Q2', 'L_K0', 'L_K2', 'L_FL']
LINE_ENTRY = 1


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

    def MULC(self, v):
        if -2048 <= v <= 2047:
            self.MULI(v)
        else:
            self.emit("MUL", self.const(v))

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

    def neg(self, tmp):
        self.ST(tmp); self.LDI(0); self.SUB(tmp)

    def minc(self, src, cap, dst):
        """dst = min(src, cap) (cap a constant)"""
        d, c = self.new(), self.new()
        self.LD(src); self.SUBC(cap); self.SKIP('LT'); self.JMP(c); self.LD(src); self.JMP(d)
        self.label(c); self.LDC(cap)
        self.label(d); self.ST(dst)

    def max0(self):
        """acc = max(acc, 0)"""
        d = self.new()
        self.SKIP('LT'); self.JMP(d); self.LDI(0)
        self.label(d)


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    for n in LINE_REGS:
        a.reg(n)
    for n, k in (('h1', 'k1'), ('h2', 'k2'), ('h3', 'k3'), ('h4', 'k4'), ('h6', 'k6'), ('hp', 'p12')):
        a.reg(n, D[k])
    for n, k in (('a1', 'k1'), ('a2', 'k2'), ('a3', 'k3'), ('a4', 'k4'), ('a6', 'k6'), ('ap', 'p12')):
        a.reg(n, D[k] * 64)
    for n, k in (('h164', 'k1'), ('h264', 'k2'), ('h364', 'k3'), ('h464', 'k4'), ('h664', 'k6'), ('hp64', 'p12')):
        a.reg(n, D[k] * 64)
    a.reg('vgs', (D['k5'] - 512) * 64)
    a.reg('th', 174763)                   # power-up phase: 20 degrees (an asymmetric pose)

    a.JMP('main')                          # 0: the per-field program
    a.JMP('lstep')                         # 1: the per-line routine (LINE_ENTRY)

    # ---- INTERP: ACC = T[ix] + ((T[ix + 1] - T[ix]) * fx >> 8)        (fx: 8 fraction bits)
    a.label('INTERP')
    a.LD('ix'); a.OUT('ADR'); a.IN('ROM'); a.ST('v0'); a.LD('ix'); a.ADDI(1); a.OUT('ADR'); a.IN('ROM')
    a.SUB('v0'); a.ST('dv'); a.LD('fx'); a.MUL('dv'); a.SHR(8); a.ADD('v0'); a.RET()

    # ---- SINE: ACC = 32768 sin(ang * 90 / 32768 degrees), ang = ACC in 0 .. 32768
    a.label('SINE')
    a.ST('t5'); a.SHR(7); a.ST('ix'); a.MULI(128); a.ST('t4'); a.LD('t5'); a.SUB('t4'); a.MULI(2); a.ST('fx')
    a.LD('ix'); a.ADDI(SINB); a.ST('ix'); a.JMP('INTERP')

    # ---- CCXI: ACC = CCX_OFF + 32768 ccx(t), t = ACC in 0 .. 32767 (Q15 of 60 degrees)
    a.label('CCXI')
    a.ST('t5'); a.SHR(8); a.ST('ix'); a.MULI(256); a.ST('t4'); a.LD('t5'); a.SUB('t4'); a.ST('fx')
    a.LD('ix'); a.ADDI(CCXB); a.ST('ix'); a.JMP('INTERP')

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

    # ---- LEMIT: the row values of the line whose cell-relative y is v (Q8 v-px) and row parity rp
    #      (no nested calls: the engine has one link register)
    a.label('LEMIT')
    vp, vd = a.new(), a.new()
    a.LD('v'); a.SKIP('LT'); a.JMP(vp); a.ADD('sy'); a.ST('v2'); a.JMP(vd)
    a.label(vp); a.SUB('sy'); a.ST('v2')
    a.label(vd)
    # Wave: rows alternate a point reflection (+60 degrees of phase); the reflected row's y is negated
    rdone, rodd = a.new(), a.new()
    a.LD('v'); a.ST('Y0'); a.LD('v2'); a.ST('Y2')
    a.SKIP('WAVE'); a.JMP(rdone)
    a.LD('rp'); a.SUBI(1); a.SKIP('LT'); a.JMP(rodd)
    a.LDI(0); a.SUB('v2'); a.ST('Y2'); a.JMP(rdone)
    a.label(rodd); a.LDI(0); a.SUB('v'); a.ST('Y0')
    a.label(rdone)
    # the body-frame forms' row parts (Q12 E/h x Q7 h = Q19 E)
    a.LD('bP'); a.MUL('Y0'); a.SHR(19); a.SUB('KcP'); a.ST('L_P0')
    a.LD('bP'); a.MUL('Y2'); a.SHR(19); a.SUB('KcP'); a.ST('L_P2')
    a.LD('bQ'); a.MUL('Y0'); a.SHR(19); a.SUB('KcQ'); a.ST('L_Q0')
    a.LD('bQ'); a.MUL('Y2'); a.SHR(19); a.SUB('KcQ'); a.ST('L_Q2')
    # G (y - cy)^2: t = (y - cy) / 2 (Q6 h), (t^2 >> 16) G >> 16 = E
    a.LD('Y0'); a.SUB('cyy'); a.SHR(1); a.ST('t0'); a.MUL('t0'); a.SHR(16); a.MUL('Gq'); a.SHR(16); a.ST('t1')
    a.LD('Gk'); a.SUB('t1'); a.ST('L_K0')
    a.LD('Y2'); a.SUB('cyy'); a.SHR(1); a.ST('t0'); a.MUL('t0'); a.SHR(16); a.MUL('Gq'); a.SHR(16); a.ST('t1')
    a.LD('Gk'); a.SUB('t1'); a.ST('L_K2')
    a.LD('rp'); a.ST('L_FL')
    a.RET()

    # ---- the per-line routine: step to the next line, wrap into the cell, emit
    a.label('lstep')
    lnw = a.new()
    a.IN('YS'); a.ADD('v'); a.ST('v'); a.SUB('hiy'); a.SKIP('GE'); a.JMP(lnw)
    a.LD('v'); a.SUB('sy'); a.ST('v'); a.LDI(1); a.SUB('rp'); a.ST('rp')
    a.label(lnw)
    a.CALL('LEMIT'); a.OUT('RDY'); a.HALT()

    a.label('main')
    # ---- knob holds (a knob has to move by 2 counts) and glides (Q6): 1/16 of the gap per field, never
    #      slower than one count, landing exactly; S7 Off = this field's held value, no easing.  Unrolled per
    #      channel; h64 = 64 h is refreshed only when the hold moves.
    for inp, h, acc in (('K1', 'h1', 'a1'), ('K2', 'h2', 'a2'), ('K3', 'h3', 'a3'), ('K4', 'h4', 'a4'),
                        ('K6', 'h6', 'a6'), ('P12', 'hp', 'ap')):
        h64 = h + '64'
        take, keep, snap, big, pos, add, done = (a.new() for _ in range(7))
        a.IN(inp); a.ST('raw'); a.SUB(h); a.ADDI(1); a.SKIP('GE'); a.JMP(take); a.SUBI(3); a.SKIP('GE'); a.JMP(keep)
        a.label(take); a.LD('raw'); a.ST(h); a.MULI(64); a.ST(h64)
        a.label(keep)
        a.LD(h64); a.SKIP('GLIDE'); a.JMP(snap)
        a.SUB(acc); a.ST('td'); a.abs_('t0'); a.SUBI(65); a.SKIP('GE'); a.JMP(snap)
        a.SUBI(959); a.SKIP('LT'); a.JMP(big)
        a.LD('td'); a.SKIP('LT'); a.JMP(pos); a.LDI(-64); a.JMP(add)
        a.label(pos); a.LDI(64)
        a.label(add); a.ADD(acc); a.ST(acc); a.JMP(done)
        a.label(big); a.LD('td'); a.SHR(4); a.ADD(acc); a.ST(acc); a.JMP(done)
        a.label(snap); a.LD(h64); a.ST(acc)
        a.label(done)

    # ---- DRIFT (Hypnos v1.1.0 SPEED): glide 1/8 (Off: this field's knob), |v| < 24 still, else
    #      2^-12 .. 2^-3 of the 120-degree cycle per field (top capped one octave below Hypnos), exponential
    vs, vz, vn, sdone, tdone = a.new(), a.new(), a.new(), a.new(), a.new()
    a.IN('K5'); a.SUBI(512); a.MULI(64); a.ST('t0'); a.SKIP('GLIDE'); a.JMP(vs)
    a.SUB('vgs'); a.SHR(3); a.ADD('vgs'); a.ST('t0')
    a.label(vs); a.LD('t0'); a.ST('vgs')
    a.SHR(6); a.ST('sv'); a.abs_('t0'); a.SUBI(24); a.SKIP('GE'); a.JMP(vz)
    a.ST('su'); a.SHR(2); a.ST('t0'); a.LD('su'); a.SHR(4); a.ADD('t0'); a.ADD('su'); a.ST('sls')
    a.SHR(6); a.ST('soc'); a.MULI(64); a.ST('t0'); a.LD('sls'); a.SUB('t0'); a.MULI(4); a.rom(EXPB)
    a.SHR(7); a.ST('smt')
    a.LD('soc'); a.rom(P2B); a.MUL('smt'); a.ST('stp')
    a.minc('stp', 131072, 'stp')
    a.JMP(sdone)
    a.label(vz); a.LDI(0); a.ST('stp')
    a.label(sdone)
    a.LDC(1 << 20); a.ST('per')
    a.LD('sv'); a.SKIP('LT'); a.JMP(vn)
    a.LD('th'); a.SUB('stp'); a.CALL('WRAP'); a.ST('th'); a.JMP(tdone)
    a.label(vn)
    a.LD('th'); a.ADD('stp'); a.CALL('WRAP'); a.ST('th')
    a.label(tdone)

    # ---- SCALE: oct = Scale * 742 / 65536 (Q8 octaves above 64 v-px); s_h = 128 2^(oct/256) (h);
    #      invs = 2^23 / s_h = 65536 2^(-oct/256)
    m0, m1 = a.new(), a.new()
    a.LD('a3'); a.MULI(742); a.SHR(16); a.ST('oct'); a.SHR(8); a.ST('shp'); a.MULI(256); a.ST('t0')
    a.LD('oct'); a.SUB('t0'); a.ST('frac'); a.rom(EXPB); a.ST('e1')
    a.LD('shp'); a.rom(P2B); a.MUL('e1'); a.SHR(8); a.ST('sh'); a.OUT('SH')
    a.LD('shp'); a.ST('shn')
    a.LD('frac'); a.SUBI(1); a.SKIP('GE'); a.JMP(m0)
    a.LDI(256); a.SUB('frac'); a.rom(EXPB); a.JMP(m1)
    a.label(m0); a.LDC(65536)
    a.label(m1); a.CALL('SHN'); a.ST('invs')

    # ---- WIDTH: r (Q15) by P12 with the detent; 1/r (Q14) interpolated; w4 = w in Q4 h
    b0, b1, b2 = a.new(), a.new(), a.new()
    a.LD('ap'); a.SUBC(44521); a.SKIP('GE'); a.JMP(b0)
    a.SUBC(47140 - 44521); a.SKIP('GE'); a.JMP(b1)
    a.MULC(46858); a.SHR(16); a.ADDC(32768); a.JMP(b2)
    a.label(b1); a.LDC(32768); a.JMP(b2)
    a.label(b0); a.LD('ap'); a.MULC(21706); a.SHR(16); a.ADDC(18022)
    a.label(b2); a.ST('r')
    a.LD('ap'); a.SHR(8); a.ST('ix'); a.MULI(256); a.ST('t0'); a.LD('ap'); a.SUB('t0'); a.ST('fx')
    a.LD('ix'); a.ADDI(INVRB); a.ST('ix'); a.CALL('INTERP'); a.ST('invr')
    a.LD('r'); a.MUL('sh'); a.SHR(11); a.ST('w4')
    # G = 1 / (2 w px) in E per h^2, Q20:  Gq = invs invr >> 14 (= 2^23 / w_h) / xs
    a.IN('XS'); a.ST('xs'); a.ADDI(KXSB); a.OUT('ADR'); a.IN('ROM'); a.ST('kxs')
    a.LD('xs'); a.ADDI(CPB); a.OUT('ADR'); a.IN('ROM'); a.ST('cp')
    a.LD('invs'); a.MUL('invr'); a.SHR(14); a.MUL('kxs'); a.SHR(15); a.ST('Gq'); a.OUT('GT')

    a.LDI(0); a.ST('t1')
    # Fine: half line width 8 max(4, s_h / 40) / xs (E); the line is about s / 40 wide, never under 2 v-px
    a.LD('sh'); a.MULC(6554); a.SHR(15); a.ST('t0')
    hd = a.new()
    a.SUBI(32); a.SKIP('LT'); a.JMP(hd); a.LDI(32); a.ST('t0')
    a.label(hd); a.LD('t0'); a.MUL('kxs'); a.SHR(15); a.ADD('t1'); a.OUT('HW')

    # ---- ANGLE: th (Q20 of 120 deg) -> ang (Q15 of 90 deg); sin, cos (Q15)
    q2, scd = a.new(), a.new()
    a.LD('th'); a.SHR(4); a.ST('th16'); a.MULC(21845); a.SHR(15); a.ST('ang')
    a.SUBC(32768); a.SKIP('LT'); a.JMP(q2)
    a.LD('ang'); a.CALL('SINE'); a.ST('sn'); a.LDC(32768); a.SUB('ang'); a.CALL('SINE'); a.ST('cs')
    a.JMP(scd)
    a.label(q2)
    a.ST('t6'); a.CALL('SINE'); a.neg('t7'); a.ST('cs')
    a.LDC(32768); a.SUB('t6'); a.CALL('SINE'); a.ST('sn')
    a.label(scd)

    # ---- CENTRE PATH: cx / w = ccx(phi), cy / w = ccx(phi + 30); ccx(t + 60) = -ccx(t)
    for src, dst in (('th16', 'ccx'), ('t2', 'ccy')):
        if src == 't2':
            a.LD('th16'); a.ADDC(16384); a.ST('t2'); a.SUBC(65536); a.SKIP('LT'); a.ST('t2')
        p1, pd = a.new(), a.new()
        a.LDI(0); a.ST('cneg'); a.LD(src); a.SUBC(32768); a.SKIP('GE'); a.JMP(p1)
        a.ST(src + 'x'); a.LDI(1); a.ST('cneg'); a.LD(src + 'x'); a.JMP(pd)
        a.label(p1); a.LD(src)
        a.label(pd); a.CALL('CCXI'); a.SUBC(CCX_OFF); a.ST(dst)
        nn = a.new()
        a.LD('cneg'); a.SUBI(1); a.SKIP('GE'); a.JMP(nn); a.LDI(0); a.SUB(dst); a.ST(dst)
        a.label(nn)
    a.LD('ccx'); a.MUL('w4'); a.SHR(15); a.ST('cxh')                              # Q4 h
    a.LD('ccy'); a.MUL('w4'); a.SHR(15); a.ST('cyh')
    a.LD('cyh'); a.MULI(8); a.ST('cyy')                                           # Q7 h (y units)

    # ---- COEFFICIENTS (Q12 E per h)
    a.LD('cp'); a.MUL('sn'); a.SHR(15); a.neg('t0'); a.ST('aP')
    a.LD('cp'); a.MUL('cs'); a.SHR(15); a.ST('bP')
    a.LD('kxs'); a.MUL('cs'); a.SHR(15); a.ST('aQ')
    a.LD('kxs'); a.MUL('sn'); a.SHR(15); a.ST('bQ')
    a.LD('kxs'); a.MUL('ccx'); a.SHR(14); a.ST('c2')
    # the centroid's share of the forms: KcP = aP cx + bP cy (E)
    a.LD('aP'); a.MUL('cxh'); a.ST('t0'); a.LD('bP'); a.MUL('cyh'); a.ADD('t0'); a.SHR(16); a.ST('KcP')
    a.LD('aQ'); a.MUL('cxh'); a.ST('t0'); a.LD('bQ'); a.MUL('cyh'); a.ADD('t0'); a.SHR(16); a.ST('KcQ')
    # Gk = G (w^2 - R^2) - G cx^2 = w4 / (3 xs) - 8 ccx^2 w_h / xs
    a.LD('w4'); a.MUL('kxs'); a.SHR(13); a.MULC(10923); a.SHR(17); a.ST('Gw')
    a.LD('ccx'); a.MUL('ccx'); a.SHR(15); a.MUL('kxs'); a.SHR(7); a.MUL('w4'); a.SHR(24); a.ST('t0')
    a.LD('Gw'); a.SUB('t0'); a.ST('Gk')
    # NEST: the rim band.  The interior (a second film) is where E exceeds b = (1 - 0.9 Nest) G (w^2 - R^2):
    # Nest 0 = no interior, 100 % = an interior of about 0.9 of the shape (a thin rim)
    a.LD('a4'); a.MULC(58982); a.SHR(16); a.ST('t0'); a.LDC(65536); a.SUB('t0'); a.MUL('Gw'); a.SHR(16)
    a.OUT('BIN')

    # ---- THE BEAM: pixel 0 (left edge -DXM h) less the pan (+-1.5 cells), brought into its cell
    a.LD('a1'); a.SUBC(32736); a.MUL('sh'); a.SHR(15); a.ST('t1'); a.SHR(1); a.ADD('t1'); a.ST('panx')
    a.IN('DXM'); a.ADD('panx'); a.neg('t0'); a.ST('ux')
    a.LD('sh'); a.SHR(1); a.ST('hs'); a.LD('sh'); a.SUB('hs'); a.ST('hi')
    a.LDI(0); a.ST('par')
    ul, ud = a.new(), a.new()
    a.label(ul)
    a.LD('ux'); a.ADD('hs'); a.SKIP('LT'); a.JMP(ud)
    a.LD('ux'); a.ADD('sh'); a.ST('ux'); a.LDI(1); a.SUB('par'); a.ST('par'); a.JMP(ul)
    a.label(ud)
    a.LD('par'); a.MULC(4096); a.ST('t0'); a.LD('ux'); a.ADDC(2048); a.ADD('t0'); a.OUT('U0')
    a.LD('hi'); a.SUB('xs'); a.OUT('UHI')
    # DDA steps: inc = c xs, wrap = c (xs - s_h), start = c u0; the neighbour offsets c s_h
    a.LD('xs'); a.SUB('sh'); a.ST('xw')
    for c, oi, ow, o0 in (('aP', 'IP', 'WP', 'P0'), ('aQ', 'IQ', 'WQ', 'Q0'), ('c2', 'IC', 'WC', 'C0')):
        a.LD(c); a.MUL('xs'); a.OUT(oi)
        a.LD(c); a.MUL('xw'); a.OUT(ow)
        a.LD(c); a.MUL('ux'); a.OUT(o0)
    a.LD('aP'); a.MUL('sh'); a.OUT('APS')
    a.LD('aQ'); a.MUL('sh'); a.OUT('AQS')
    a.LD('c2'); a.MUL('sh'); a.OUT('C2S')

    # ---- CAMERA: delta(L) = clamp((L - Lm) g, -2048, dmax_o) (E), g = 1.05 s / 255 counts x K6 (Q8);
    #      the shapes may swell until they reach the next cell but one (the four-cell neighbourhood)
    a.LD('a6'); a.MUL('sh'); a.SHR(16); a.MUL('kxs'); a.SHR(12); a.MULC(2158); a.SHR(10); a.ST('g'); a.OUT('CG')
    a.LD('w4'); a.MULC(21430); a.SHR(15); a.ST('t0'); a.LD('sh'); a.MULI(16); a.SUB('t0'); a.SUBI(128)
    a.max0(); a.MUL('kxs'); a.SHR(15); a.OUT('CDO')
    a.IN('LM'); a.MUL('g'); a.neg('t0'); a.OUT('CT0')

    # ---- LINE 0: its top edge (-540 v-px, Q8) less the pan, brought into its cell
    a.LD('a2'); a.SUBC(32736); a.MUL('sh'); a.SHR(15); a.ST('t1'); a.SHR(1); a.ADD('t1'); a.MULI(128); a.ST('t0')
    a.LDC(-138240); a.SUB('t0'); a.ST('v')
    a.LD('sh'); a.MULI(128); a.ST('sy'); a.LD('hs'); a.MULI(128); a.ST('hsy'); a.LD('sy'); a.SUB('hsy'); a.ST('hiy')
    a.LDI(0); a.ST('rp')
    vl, vd2 = a.new(), a.new()
    a.label(vl)
    a.LD('v'); a.ADD('hsy'); a.SKIP('LT'); a.JMP(vd2)
    a.LD('v'); a.ADD('sy'); a.ST('v'); a.LDI(1); a.SUB('rp'); a.ST('rp'); a.JMP(vl)
    a.label(vd2)
    a.CALL('LEMIT'); a.OUT('RDY'); a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF
for _i, _n in enumerate(LINE_REGS):
    assert _ASM.regs[_n] == _i


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field and per-line arithmetic; reuleaux.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


CHECK = True


def emulate(inp, flags, rf=None, pc=0, max_instr=100000):
    """inp: dict over INS names (K1.. raw knobs, XS, YS, LM, DXM); flags: GLIDE, WAVE, FINE.
    rf: the register file (list of 256 ints, updated in place; None = the power-up file).
    Returns (outs dict by OUTS name, rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; lr = 0; cnt = 0; adr = 0
    outs = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}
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
            if CHECK:
                assert -131072 <= acc < 131072, ("MUL acc overflow", pc, acc)
                assert -131072 <= b < 131072, ("MUL operand overflow", pc, b)
            acc = _sx(acc, 18) * _sx(b, 18)
            clocks += 17
        elif op == 8:
            rf[arg & 255] = acc & 0xFFFFFFFF
            if CHECK:
                assert -(1 << 31) <= acc < (1 << 31), ("ST overflow", pc, acc)
        elif op == 9:
            n = arg & 15
            if n == INS['ROM']: acc = FT[adr]
            elif n == INS['CNT']: acc = cnt
            else: acc = inp[inv[n]] & 0xFFFF
        elif op == 10:
            n = arg & 31
            if n == 0: adr = acc & 1023
            outs[n] = acc
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags[{1: 'GLIDE', 2: 'WAVE', 3: 'FINE'}[c]])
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
    inv_o = {v: k for k, v in OUTS.items()}
    return {inv_o[k]: v for k, v in outs.items()}, rf, clocks


def line_regs(rf):
    return [_sx(rf[i], 32) for i in range(len(LINE_REGS))]


# ---------------------------------------------------------------------------------------------------------
# package writer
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
    assert max(FT) <= 65535 and min(FT) >= 0
    uc = UCODE + [0xF001] * (1024 - len(UCODE))
    parts = ["-- Generated by reuleaux.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package reuleaux_pkg is",
             vhd_hex("C_RX_FT", 1024, 16, FT),
             vhd_hex("C_RX_UC", 1024, 16, uc),
             vhd_hex("C_RX_RFI", 256, 32, RF_INIT),
             "end package reuleaux_pkg;", ""]
    with open(os.path.join(HERE, "reuleaux_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
