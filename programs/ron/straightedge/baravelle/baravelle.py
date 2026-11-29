#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
BARAVELLE v0.1.0 (Straightedge) - build hook.  Writes baravelle_pkg.vhd next to this file (pure python: the
builder runs it with the system python3).  The integer model (.straightedge_work/rb_baravelle/imodel.py) imports
this file and runs the same microprogram through emulate(), so the per-field arithmetic has one source.

Package contents (block-RAM ROMs):
  C_BV_TAB  512 x 16   the engine's table: [256 .. 320] 2^(i/64), Q14 (the zoom's scale); [336 .. 465]
                       sin(i x 90 / 128 deg), Q15 (130 entries); everything else 0
  C_BV_UC   512 x 16   the per-field microprogram (PROGRAM below)
  C_BV_RFI  256 x 32   the engine's register file at power-up (knob holds and glides at the TOML defaults,
                       the zoom phase, the Arms step, constants)

The per-field engine is Hardline flute's (as in Straightedge windrose / splinter): a 37-bit accumulator, a
256 x 32-bit register file, one adder, a serial 18 x 18 signed multiplier (ACC(17:0) x operand) and a serial right
shift; micro-op = 4-bit opcode + 12-bit operand.  It is started at every vblank zone start ("no avid for 1024
clocks"), runs about 2.6 k clocks (well inside the shortest real vblank and the image tester's 8-line one) and
writes the pixel path's per-field registers directly with OUT (all of them before the field's first line):
  U0 V0      the beam (u, v) at pixel 0 of line 0, px Q15 (square 0's frame)
  DUL DVL    its step per field line;  CS SN  its step per pixel (cos, sin of the frame angle, Q15)
  MR ER      the eye radius rho = 2^(lr / 4096): mantissa (Q14) and exponent
  NTH NEY    the Whirl's turn-over ring and the eye ring;  CNT4  the ring label offset mod 4
  ZONE       Arms (K4: 1 / 2 / All, 8-count hysteresis, both ends reachable);  GAIN  the camera gain
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def sqr_rom():
    rom = [0] * 512
    for i in range(65):
        rom[256 + i] = int(round(16384 * 2 ** (i / 64.0)))
    for i in range(130):
        rom[336 + i] = min(65535, int(round(32768 * math.sin(min(i, 128) * math.pi / 256))))
    return rom


TAB = sqr_rom()
DEFAULTS = dict(k1=512, k2=512, k3=512, k4=512, k5=680, k6=1023, p12=0)

# ---------------------------------------------------------------------------------------------------------
# micro-assembler (Hardline flute's)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, YSTP=8, NLKX=9, ROM=11, W=12, H=13, ZERO=15)
CONDS = dict(LT=0, GLIDE=1, GE=8, NGLIDE=9)
OUTS = dict(ADR=0, U0=1, V0=2, DUL=3, DVL=4, CS=5, SN=6, MR=7, ER=8, NTH=9, NEY=10, CNT4=11, ZONE=12, GAIN=13)
# the width each live register takes from the accumulator (signed slices)
OUTW = dict(U0=28, V0=28, DUL=28, DVL=28, CS=17, SN=17, MR=15, ER=6, NTH=8, NEY=8, CNT4=2, ZONE=2, GAIN=8)
UNSIGNED = ('MR', 'CNT4', 'ZONE', 'GAIN')
UC_DEPTH = 512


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

    def abs_(self, tmp):
        d = self.new()
        self.ST(tmp); self.SKIP('LT'); self.JMP(d); self.LDI(0); self.SUB(tmp)
        self.label(d)

    def const(self, v):
        n = 'C%d' % v if v >= 0 else 'CM%d' % (-v)
        self.reg(n, v)
        return n


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    # state that lives across fields (power-up = the TOML defaults)
    for n, v in (('h1', D['k1']), ('h2', D['k2']), ('h3', D['k3']), ('h5', D['k5']), ('h6', D['k6']),
                 ('hp', D['p12'])):
        a.reg(n, v)
    for n, v in (('a1', D['k1']), ('a2', D['k2']), ('a3', D['k3']), ('a5', D['k5']), ('a6', D['k6']),
                 ('ap', D['p12'])):
        a.reg(n, v * 64)
    a.reg('tot', 0)                                # zoom phase: ring count mod 4 x 2^20 + the fraction (Q20)
    a.reg('zn', 1)                                 # Arms step (1 = "2")
    C = a.const

    a.JMP('main')

    # ---- HG: hold (a knob has to move 2 counts; 0 and 1023 always register) and glide (Q6): Glide On 1/16 of
    #      the gap per field, never under half a count, landing exactly; Off: the held value.
    #      kin = the knob, hh = its hold, aa = its glide; gsh / gmn / gsn = shift, minimum step, snap
    a.label('HG')
    a.LD('kin'); a.SUB('hh'); a.ADDI(1); a.SKIP('GE'); a.JMP('hgu'); a.SUBI(3); a.SKIP('GE'); a.JMP('hge')
    a.JMP('hgu')
    a.label('hge')
    a.LD('kin'); a.SUBI(1); a.SKIP('GE'); a.JMP('hgu'); a.SUBI(1022); a.SKIP('GE'); a.JMP('hgk')
    a.label('hgu')
    a.LD('kin'); a.ST('hh')
    a.label('hgk')
    a.LD('hh'); a.MULI(64); a.ST('tg'); a.SKIP('GLIDE'); a.JMP('hsn')
    a.SUB('aa'); a.ST('gd'); a.abs_('x0'); a.SUBI(32 + 1); a.SKIP('GE'); a.JMP('hsn')
    a.LD('gd'); a.SHR(4); a.ST('gs')
    a.abs_('x0'); a.SUBI(32); a.SKIP('LT'); a.JMP('had')
    a.LDI(32); a.ST('gs'); a.LD('gd'); a.SKIP('LT'); a.JMP('had'); a.LDI(-32); a.ST('gs')
    a.label('had')
    a.LD('aa'); a.ADD('gs'); a.ST('aa'); a.RET()
    a.label('hsn')
    a.LD('tg'); a.ST('aa'); a.RET()

    # ---- SIN: ACC = sin table interpolated at r (0 .. 65536 = 90 deg), Q15
    a.label('SIN')
    a.LD('r'); a.SHR(9); a.ST('si'); a.MULI(512); a.ST('x0'); a.LD('r'); a.SUB('x0'); a.ST('fr')
    a.LD('si'); a.ADDI(336); a.OUT('ADR'); a.IN('ROM'); a.ST('s0')
    a.LD('si'); a.ADDI(337); a.OUT('ADR'); a.IN('ROM'); a.SUB('s0'); a.MUL('fr'); a.SHR(9); a.ADD('s0')
    a.RET()

    a.label('main')
    for inp, h, acc in (('K1', 'h1', 'a1'), ('K2', 'h2', 'a2'), ('K3', 'h3', 'a3'), ('K6', 'h6', 'a6'),
                        ('P12', 'hp', 'ap')):
        a.IN(inp); a.ST('kin'); a.LD(h); a.ST('hh'); a.LD(acc); a.ST('aa'); a.CALL('HG')
        a.LD('hh'); a.ST(h); a.LD('aa'); a.ST(acc)
    # K5 (the Drift speed): hold, then 1/8 of the gap, landing exactly (snap within 1/8 count)
    u, k = a.new(), a.new()
    a.IN('K5'); a.SUB('h5'); a.ADDI(1); a.SKIP('GE'); a.JMP(u); a.SUBI(3); a.SKIP('GE'); a.JMP(k)
    a.label(u); a.IN('K5'); a.ST('h5')
    a.label(k)
    sn, ad = a.new(), a.new()
    a.LD('h5'); a.MULI(64); a.ST('tg'); a.SKIP('GLIDE'); a.JMP(sn)
    a.SUB('a5'); a.ST('gd'); a.abs_('x0'); a.SUBI(8 + 1); a.SKIP('GE'); a.JMP(sn)
    a.LD('gd'); a.SHR(3); a.ADD('a5'); a.ST('a5'); a.JMP(ad)
    a.label(sn)
    a.LD('tg'); a.ST('a5')
    a.label(ad)

    # ---- ARMS (K4): z = 3 k / 1024; a new step is taken only 8 counts inside it (the outer steps also from
    #      the ends: lo(z) + 8 = 341 z + 9 for z >= 1, hi(z) - 8 = 341 z + 333 for z <= 1)
    a.IN('K4'); a.ST('k4'); a.MULI(3); a.SHR(10); a.ST('z'); a.MULI(341); a.ST('zt')
    a.LD('z'); a.SUB('zn'); a.SKIP('LT'); a.JMP('zge'); a.JMP('zck')
    a.label('zge')
    a.SUBI(1); a.SKIP('GE'); a.JMP('zdn')
    a.label('zck')
    a.LD('z'); a.SUBI(1); a.SKIP('GE'); a.JMP('zA')
    a.LD('k4'); a.SUB('zt'); a.SUBI(9); a.SKIP('GE'); a.JMP('zdn')
    a.label('zA')
    a.LD('z'); a.SUBI(2); a.SKIP('LT'); a.JMP('zB')
    a.LD('k4'); a.SUB('zt'); a.SUBI(334); a.SKIP('LT'); a.JMP('zdn')
    a.label('zB')
    a.LD('z'); a.ST('zn')
    a.label('zdn')
    a.LD('zn'); a.OUT('ZONE')

    # ---- DRIFT (K5): v = K5 - 512; |v| < 24 still, else 2^(-11 + ls / 64) ring per field, ls = (|v| - 24) x 0.83
    #      (top 1/16 ring per field); up = in (the squares grow).  tot wraps mod 4 rings: seamless.
    a.LD('a5'); a.SHR(6); a.SUBI(512); a.ST('v'); a.abs_('x0'); a.SUBI(24); a.SKIP('GE'); a.JMP('still')
    a.ST('u'); a.SHR(3); a.ST('x0'); a.LD('u'); a.SUB('x0'); a.ST('ls')
    a.LD('u'); a.SHR(5); a.ST('x0'); a.LD('ls'); a.SUB('x0'); a.ST('ls')
    a.LD('u'); a.SHR(6); a.ST('x0'); a.LD('ls'); a.SUB('x0'); a.ST('ls')
    a.SHR(6); a.ST('kk'); a.MULI(64); a.ST('x0'); a.LD('ls'); a.SUB('x0'); a.ADDI(256); a.OUT('ADR'); a.IN('ROM')
    a.SHR(5); a.ST('w')
    a.label('dl')
    a.LD('kk'); a.SUBI(1); a.SKIP('GE'); a.JMP('dd'); a.ST('kk'); a.LD('w'); a.ADD('w'); a.ST('w'); a.JMP('dl')
    a.label('dd')
    a.LD('v'); a.SKIP('LT'); a.JMP('dpos')
    a.LD('tot'); a.SUB('w'); a.SKIP('LT'); a.JMP('dst'); a.ADD(C(1 << 22)); a.JMP('dst')
    a.label('dpos')
    a.LD('tot'); a.ADD('w'); a.SUB(C(1 << 22)); a.SKIP('LT'); a.JMP('dst'); a.ADD(C(1 << 22))
    a.label('dst')
    a.ST('tot')
    a.label('still')

    # ---- SCALE (K3): +-3 rings of zoom on top of the drift; whole rings relabel (cnt4), the fraction cf zooms
    a.LD('a3'); a.SUB(C(32768)); a.MULI(96); a.ADD('tot'); a.ST('ct')
    a.SHR(20); a.ST('x0'); a.SHR(2); a.MULI(4); a.ST('x1'); a.LD('x0'); a.SUB('x1'); a.OUT('CNT4')
    a.LD('x0'); a.MULI(1024); a.MULI(1024); a.ST('x1'); a.LD('ct'); a.SUB('x1'); a.ST('cf')

    # ---- the eye: lr = log2 of square 0's inradius (px, Q12) = 10 + cf / 2 + log2 kx; rho = 2^lr -> mr, er
    a.LD('cf'); a.SHR(9); a.ADD(C(40960)); a.ST('lr'); a.IN('NLKX'); a.ST('x0'); a.LD('lr'); a.SUB('x0'); a.ST('lr')
    a.SHR(12); a.OUT('ER')
    a.LD('lr'); a.SHR(6); a.ST('x0'); a.SHR(6); a.MULI(64); a.ST('x1'); a.LD('x0'); a.SUB('x1'); a.ST('i6')
    a.LD('x0'); a.MULI(64); a.ST('x1'); a.LD('lr'); a.SUB('x1'); a.ST('f6')
    a.LD('i6'); a.ADDI(256); a.OUT('ADR'); a.IN('ROM'); a.ST('m0')
    a.LD('i6'); a.ADDI(257); a.OUT('ADR'); a.IN('ROM'); a.SUB('m0'); a.MUL('f6'); a.SHR(6); a.ADD('m0'); a.OUT('MR')

    # ---- WHIRL (P12): the turn-over ring N >= 2 (log2 rho - log2 R_P), log2 R_P = 4 + P x 7.5 / 1023;
    #      the eye ring; the spin 0 .. 45 deg over the slider (the zoom turns the frame -45 deg per ring)
    a.LD('ap'); a.MULI(30); a.SHR(6); a.ST('x0'); a.LD('lr'); a.SUB(C(16384)); a.SUB('x0'); a.SHR(11); a.OUT('NTH')
    a.LD('lr'); a.SUB(C(13742)); a.SHR(11); a.OUT('NEY')
    a.LD('cf'); a.SHR(5); a.ST('x0'); a.LD('ap'); a.SHR(1); a.SUB('x0'); a.SKIP('LT'); a.JMP('thp')
    a.ADD(C(1 << 18))
    a.label('thp')
    a.ST('th')
    a.SHR(16); a.ST('qd'); a.MULI(1024); a.MULI(64); a.ST('x0'); a.LD('th'); a.SUB('x0'); a.ST('r'); a.ST('rs')
    a.CALL('SIN'); a.ST('sS')
    a.LD(C(65536)); a.SUB('rs'); a.ST('r'); a.CALL('SIN'); a.ST('sC')
    a.LD('qd'); a.SUBI(1); a.SKIP('GE'); a.JMP('q0'); a.SUBI(1); a.SKIP('GE'); a.JMP('q1')
    a.SUBI(1); a.SKIP('GE'); a.JMP('q2')
    a.LDI(0); a.SUB('sC'); a.ST('sn'); a.LD('sS'); a.ST('cs'); a.JMP('qx')
    a.label('q0')
    a.LD('sS'); a.ST('sn'); a.LD('sC'); a.ST('cs'); a.JMP('qx')
    a.label('q1')
    a.LD('sC'); a.ST('sn'); a.LDI(0); a.SUB('sS'); a.ST('cs'); a.JMP('qx')
    a.label('q2')
    a.LDI(0); a.SUB('sS'); a.ST('sn'); a.LDI(0); a.SUB('sC'); a.ST('cs')
    a.label('qx')
    a.LD('sn'); a.OUT('SN'); a.LD('cs'); a.OUT('CS')

    # ---- the centre (Q4 px / field lines): W / 2 + vx 1.5 W / 1024, H / 2 - vy 1.5 H / 1024, with a soft
    #      14-count detent at the knob's centre (no jump)
    a.JMP('sfx')
    a.label('SOFT')                                # ACC = the glided knob (Q6) -> its offset past the detent
    a.SUB(C(32768)); a.ST('sd'); a.abs_('x0'); a.SUBI(896); a.SKIP('GE'); a.JMP('sfz')
    a.ST('x1'); a.LD('sd'); a.SKIP('LT'); a.JMP('sfp'); a.LDI(0); a.SUB('x1'); a.RET()
    a.label('sfp')
    a.LD('x1'); a.RET()
    a.label('sfz')
    a.LDI(0); a.RET()
    a.label('sfx')
    a.LD('a1'); a.CALL('SOFT'); a.ST('vx')
    a.LD('a2'); a.CALL('SOFT'); a.ST('vy')
    a.IN('W'); a.ST('wx'); a.SHR(1); a.ST('x0'); a.LD('wx'); a.ADD('x0'); a.ST('w15')
    a.LD('vx'); a.MUL('w15'); a.SHR(12); a.ST('x2'); a.LD('x0'); a.MULI(16); a.ADD('x2'); a.ST('cx')
    a.IN('H'); a.ST('hy'); a.SHR(1); a.ST('x0'); a.LD('hy'); a.ADD('x0'); a.ST('h15')
    a.LDI(0); a.SUB('vy'); a.MUL('h15'); a.SHR(12); a.ST('x2'); a.LD('x0'); a.MULI(16); a.ADD('x2')
    a.ST('cy')
    # ---- the beam: u = (x - cx) cos + (y - cy) sin, v = -(x - cx) sin + (y - cy) cos (px Q15; y in px =
    #      line x ystp / 256)
    a.IN('YSTP'); a.ST('ys')
    a.LD('cy'); a.MUL('ys'); a.SHR(8); a.ST('cyp')
    a.LD('cs'); a.MUL('cx'); a.ST('t0'); a.LD('sn'); a.MUL('cyp'); a.ADD('t0'); a.SHR(4); a.ST('t0')
    a.LDI(0); a.SUB('t0'); a.OUT('U0')
    a.LD('sn'); a.MUL('cx'); a.ST('t0'); a.LD('cs'); a.MUL('cyp'); a.ST('t1'); a.LD('t0'); a.SUB('t1'); a.SHR(4)
    a.OUT('V0')
    a.LD('sn'); a.MUL('ys'); a.SHR(8); a.OUT('DUL')
    a.LD('cs'); a.MUL('ys'); a.SHR(8); a.OUT('DVL')

    # ---- CAMERA (K6): gain = K6 x 13 / 64
    a.LD('a6'); a.MULI(13); a.SHR(12); a.OUT('GAIN')
    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field arithmetic; baravelle.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def emulate(inp, flags, rf=None, max_instr=20000, check=False):
    """inp: dict over INS names (K1 .. P12 raw knobs, YSTP, NLKX, W, H); flags: GLIDE.
    rf: the register file (list of 256 ints, updated in place; None = the power-up file).
    Returns (outputs: dict OUT name -> the live register's value (its signed slice), rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = 0; lr = 0; adr = 0
    out = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}
    outn = {v: k for k, v in OUTS.items()}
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
            elif n == INS['ZERO']: acc = 0
            else: acc = inp[inv[n]]
        elif op == 10:
            n = outn[arg & 15]
            if n == 'ADR': adr = acc & 511
            elif n in UNSIGNED:
                if check:
                    assert 0 <= acc < (1 << OUTW[n]), (n, acc)
                out[n] = acc & ((1 << OUTW[n]) - 1)
            else:
                if check:
                    assert -(1 << (OUTW[n] - 1)) <= acc < (1 << (OUTW[n] - 1)), (n, acc)
                out[n] = _sx(acc, OUTW[n])
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags['GLIDE'])
            if arg & 8: t = not t
            if t: npc = pc + 2
        elif op == 13:
            npc = arg & 1023
        elif op == 14:
            lr = pc + 1; npc = arg & 1023
        else:
            if arg == 0: npc = lr
            elif arg == 1: break
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return out, rf, clocks


def vhd_table(name, depth, width, vals, typ="unsigned"):
    digits = (width + 3) // 4
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    mask = (1 << width) - 1
    items = ['x"%0*X"' % (digits, v & mask) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    assert len(UCODE) <= UC_DEPTH, len(UCODE)
    uc = UCODE + [0xF001] * (UC_DEPTH - len(UCODE))
    parts = ["-- Copyright (C) 2026 czartroniks", "-- SPDX-License-Identifier: GPL-3.0-only",
             "-- baravelle_pkg.vhd: GENERATED by baravelle.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package baravelle_pkg is",
             vhd_table("C_BV_TAB", 512, 16, TAB),
             vhd_table("C_BV_UC", UC_DEPTH, 16, uc, "std_logic_vector"),
             vhd_table("C_BV_RFI", 256, 32, RF_INIT, "std_logic_vector"),
             "end package baravelle_pkg;", ""]
    with open(os.path.join(HERE, "baravelle_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
