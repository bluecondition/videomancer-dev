#!/usr/bin/env python3
"""Assembler, emulator and table writer for xyb_land.vhd, the engine of the X-Y landscapes (Outrun XYZ, Neonscape XYZ).

The machine is Bishop II's (programs/ron/bishop2/gen/b2asm.py) with other ports.  24-bit data, 256 registers, 512 or
1024 words of program; drawn art lies at the end of the same store.

  [31:27] op   [26:19] dst   [18:11] srcA   [10:3] srcB   [2:0] i3

  LDI          imm19 = [18:0] (sign-extended)
  JMP JNZ JZ   target = [9:0]        JLT JGE   target = [25:19] & [2:0]
  JAL          dst <= the next word's address, target = [9:0], [14:11] = 11      JR   to srcA's value
  DJNZ         dst <= srcA - 1; jump unless that is 0
  SHR SHL      shift = [6:3]         MRD       product >> 0, 11, 5, 8 for [1:0] = 0 .. 3
  MUL          signed 12 x 12        CTL       select = [14:11]
  OUT          port = [22:19]
  VTX          [0] x <= srcA, [1] y <= srcB, [2] store the vertex, go on to the next one
  LDM          field [2:0] of the word at srcA + srcB: 0 art x, 1 art y, 2 art number, 3 camera cell, 4 state
  STS          state[ value of srcB (8:0) ] <= srcA (7:0)
  WAIT         parks until the next field

An art word: [9:0] x, [19:10] y (both signed), [31:20] a number of its own, 0 .. 4095.
"""
OPS = {'NOP': 0, 'MOV': 1, 'ADD': 2, 'SUB': 3, 'SHR': 4, 'SHL': 5, 'AND': 6, 'LDI': 7, 'MUL': 8, 'MRD': 9, 'SIN': 11,
       'CTL': 12, 'OUT': 13, 'LDM': 14, 'MIN': 15, 'MAX': 16, 'JMP': 17, 'JNZ': 18, 'JLT': 19, 'JGE': 20, 'WAIT': 21,
       'STS': 22, 'JR': 23, 'VTX': 24, 'DJNZ': 25, 'JZ': 26, 'JAL': 27}
INV = {v: k for k, v in OPS.items()}
CTLR = {'k1': 0, 'k2': 1, 'k3': 2, 'k4': 3, 'k5': 4, 'k6': 5, 'sw': 6, 'p12': 7, 'tick': 8, 'camh': 9, 'caml': 10}
PORTS = {'va': 0, 'lev': 1, 'vz': 3, 'axis': 4, 'flags': 5, 'light': 6, 'crange': 7, 'sheen': 8, 'shade': 9, 'layers': 10}
LDMF = {'ax': 0, 'ay': 1, 'af': 2, 'cam': 3, 'st': 4}
M24 = 0xFFFFFF
NV = 1024                                       # vertex store


def s24(x):
    x &= M24
    return x - 0x1000000 if x & 0x800000 else x


def sx(x, n):
    x &= (1 << n) - 1
    return x - (1 << n) if x >> (n - 1) else x


def art_word(x=0, y=0, f=0):
    assert -512 <= x < 512 and -512 <= y < 512 and 0 <= f < 4096, (x, y, f)
    return x & 1023 | (y & 1023) << 10 | f << 20


class Const:
    """a constant; it gets a register when an instruction needs one (a move loads it from the program word instead)"""
    def __init__(self, v): self.v = v


class Asm:
    def __init__(self, bits=9, art=()):
        self.code = []; self.labels = {}; self.regs = {}; self.init = {}; self.nreg = 0; self.consts = {}; self._n = 0
        self.size = 1 << bits; self.bits = bits; self.art = list(art); self.a0 = self.size - len(self.art)      # the art's first word

    def reg(self, name, init=0):
        assert name not in self.regs, name
        self.regs[name] = self.nreg; self.init[self.nreg] = init & M24; self.nreg += 1
        assert self.nreg <= 256, 'register file full'
        return self.regs[name]

    def k(self, v):
        return Const(v)

    def r(self, x):
        if isinstance(x, int): return x
        if isinstance(x, Const):
            v = x.v
            if v not in self.consts: self.consts[v] = self.reg('k_%d' % v if v >= 0 else 'k_m%d' % -v, v)
            return self.consts[v]
        if x not in self.regs: self.reg(x)
        return self.regs[x]

    def label(self, name):
        assert name not in self.labels, name
        self.labels[name] = len(self.code)

    def newl(self):
        self._n += 1; return '__l%d' % self._n

    def e(self, op, dst=0, a=0, b=0, imm=0):
        assert op in OPS, op
        self.code.append([op, self.r(dst), self.r(a), self.r(b), imm])

    def mov(s, d, a):
        if isinstance(a, Const) and -(1 << 18) <= a.v < (1 << 18): s.e('LDI', d, imm=a.v)
        else: s.e('MOV', d, a)
    def add(s, d, a, b): s.e('ADD', d, a, b)
    def sub(s, d, a, b): s.e('SUB', d, a, b)
    def shr(s, d, a, n):
        while n > 15: s.e('SHR', d, a, imm=15); a = d; n -= 15
        s.e('SHR', d, a, imm=n)
    def shl(s, d, a, n): s.e('SHL', d, a, imm=n)
    def andr(s, d, a, b): s.e('AND', d, a, b)
    def ldi(s, d, v): s.e('LDI', d, imm=v)
    def mul(s, a, b): s.e('MUL', 0, a, b)
    def mulf(s, d, a, b, n=0):                                   # d = (a * b) >> n
        s.mul(a, b); s.e('MRD', d, imm={0: 0, 11: 1, 5: 2, 8: 3}.get(n, 0))
        if n not in (0, 11, 5, 8): s.shr(d, d, n)
    def sin(s, d, a): s.e('SIN', d, a)
    def ctl(s, d, name): s.e('CTL', d, imm=CTLR[name])
    def out(s, port, a): s.e('OUT', 0, a, imm=PORTS[port])
    def ldm(s, d, a, f, b=Const(0)): s.e('LDM', d, a, b, imm=LDMF[f])
    def sts(s, a, idx): s.e('STS', 0, a, idx)
    def mn(s, d, a, b): s.e('MIN', d, a, b)
    def mx(s, d, a, b): s.e('MAX', d, a, b)
    def jmp(s, l): s.e('JMP', imm=l)
    def jnz(s, a, l): s.e('JNZ', 0, a, imm=l)
    def jlt(s, a, b, l): s.e('JLT', 0, a, b, imm=l)
    def jge(s, a, b, l): s.e('JGE', 0, a, b, imm=l)
    def jr(s, a): s.e('JR', 0, a)
    def wait(s): s.e('WAIT')
    def neg(s, d, a): s.sub(d, s.k(0), a)
    def jz(s, a, l): s.e('JZ', 0, a, imm=l)
    def djnz(s, d, l): s.e('DJNZ', d, d, imm=l)
    def lev(s, z): s.out('lev', z)                               # the level of the vertices to come
    def xy(s, x, y): s.e('VTX', 0, x, y, imm=3)                  # its place only
    def pt(s, x, y): s.e('VTX', 0, x, y, imm=7)                  # a vertex
    def ptx(s, x): s.e('VTX', 0, x, imm=5)                       # the same y
    def pty(s, y): s.e('VTX', 0, 0, y, imm=6)                    # the same x
    def end(s): s.out('vz', s.k(0))                              # a dark one: the stroke ends
    def call(s, sub, ret='rd'): s.e('JAL', ret, imm=sub)         # ret = the register sub returns through

    def words(self):
        out = []; top = self.size - 1
        for op, dst, a, b, imm in self.code:
            if isinstance(imm, str):
                assert imm in self.labels, 'undefined label ' + imm
                imm = self.labels[imm]
            w = OPS[op] << 27
            if op in ('JLT', 'JGE'): w |= (imm >> 3) << 19 | a << 11 | b << 3 | (imm & 7)
            elif op in ('JMP', 'JNZ', 'JZ', 'JAL', 'DJNZ'):
                if op in ('DJNZ', 'JAL'): w |= dst << 19
                w |= (11 if op == 'JAL' else a) << 11 | imm                    # JAL: the link is one of CTL's inputs
            elif op == 'LDI':
                assert -(1 << 18) <= imm < (1 << 18), imm
                w |= dst << 19 | (imm & 0x7FFFF)
            elif op in ('SHR', 'SHL'):
                assert 0 <= imm < 16
                w |= dst << 19 | a << 11 | imm << 3
            elif op == 'MRD': w |= dst << 19 | imm
            elif op == 'OUT': w |= imm << 19 | a << 11
            elif op == 'CTL': w |= dst << 19 | imm << 11
            elif op in ('LDM', 'VTX'): w |= dst << 19 | a << 11 | b << 3 | imm
            else: w |= dst << 19 | a << 11 | b << 3
            out.append(w)
        assert len(out) <= self.a0, 'program %d words + art %d > %d' % (len(out), len(self.art), self.size)
        self.used = len(out)
        return out + [0] * (self.a0 - len(out)) + self.art

    def rf_init(self):
        return [self.init.get(i, 0) for i in range(256)]


def qsin():
    import math
    return [int(round(2047 * math.sin((i + 0.5) * 2 * math.pi / 1024))) for i in range(256)]


class Emu:
    """the instruction set, not the pipeline, with a clock count that follows the RTL"""
    def __init__(self, asm, ctl, cam):
        self.w = asm.words(); self.asm = asm; self.m = asm.size - 1
        self.rf = asm.rf_init(); self.q = qsin()
        self.ctl = ctl; self.cam = cam                          # dict name -> int or callable; cam(cell address) -> 0..15
        self.st = [0] * 512; self.vtx = [(0, 0, 0)] * NV; self.va = 0; self.vx = self.vy = self.vz = 0; self.ports = {}; self.wrote = set()
        self.pc = 0; self.prod = 0; self.warn = {}; self.prof = None

    def reg(self, n): return s24(self.rf[self.asm.regs[n]])

    def sin(self, a):
        a &= 1023; i = a & 255
        if a & 256: i = 255 - i
        return -self.q[i] if a & 512 else self.q[i]

    def store(self): self.vtx[self.va] = (self.vx, self.vy, self.vz); self.wrote.add(self.va); self.va = (self.va + 1) & 1023

    def field(self, limit=200000):
        clk = 0; rn = {v: k for k, v in CTLR.items()}; rf = self.rf; m = self.m; art = self.asm.a0
        for _ in range(limit):
            pc = self.pc; assert pc < art, 'ran into the art'; w = self.w[pc]; op = INV.get(w >> 27, 'NOP'); c0 = clk
            dst = w >> 19 & 255; A = s24(rf[w >> 11 & 255]); B = s24(rf[w >> 3 & 255]); i3 = w & 7
            self.pc = (pc + 1) & m; clk += 4; r = None
            if op == 'WAIT': return clk
            elif op == 'MOV': r = A
            elif op == 'ADD': r = A + B
            elif op == 'SUB': r = A - B
            elif op == 'SHR': n = w >> 3 & 15; r = A >> n; clk += n
            elif op == 'SHL': n = w >> 3 & 15; r = A << n; clk += n
            elif op == 'AND': r = A & B
            elif op == 'LDI': r = sx(w, 19)
            elif op == 'MUL':
                if not (-2048 <= A < 2048 and -2048 <= B < 2048): self.warn[pc] = ('MUL', A, B)
                self.prod = sx(A, 12) * sx(B, 12)
            elif op == 'MRD': r = self.prod >> (0, 11, 5, 8)[w & 3]; clk += 2
            elif op == 'STS':
                if not 0 <= A < 256: self.warn[pc] = ('STS', A, B)
                self.st[B & 511] = A & 255
            elif op == 'SIN': r = self.sin(A); clk += 4
            elif op == 'CTL': v = self.ctl.get(rn[w >> 11 & 15], 0); r = v() if callable(v) else v
            elif op == 'OUT':
                p = dst & 15
                if p == 0: self.va = A & 1023
                elif p in (1, 3):
                    if not 0 <= A < 32: self.warn[pc] = ('LEV', A, 0)
                    self.vz = A & 31
                    if p == 3: self.store()
                else: self.ports[p] = A
            elif op == 'VTX':
                if i3 & 1: self.vx = max(0, min(16383, A))
                if i3 & 2: self.vy = max(0, min(8191, B))
                if i3 & 4: self.store()
            elif op == 'LDM':
                clk += 4
                A = s24(A + B)
                if i3 < 3:
                    if not art <= A <= m: self.warn[pc] = ('ART', A, 0)
                    v = self.w[A & m]; r = sx(v, 10) if i3 == 0 else sx(v >> 10, 10) if i3 == 1 else v >> 20
                elif i3 == 3:
                    if not 0 <= A < 2048: self.warn[pc] = ('CAM', A, 0)
                    r = self.cam(A & 2047); clk += 2
                else: r = self.st[A & 511]
            elif op == 'MIN': r = min(A, B); clk += 1
            elif op == 'MAX': r = max(A, B); clk += 1
            elif op == 'JMP': self.pc = w & m; clk += 1
            elif op == 'JNZ':
                if A: self.pc = w & m; clk += 1
            elif op in ('JLT', 'JGE'):
                if (A < B) == (op == 'JLT'): self.pc = ((w >> 19 & 127) << 3 | i3) & m; clk += 1
            elif op == 'JZ':
                if not A: self.pc = w & m; clk += 1
            elif op == 'DJNZ':
                r = A - 1
                if A <= 0: self.warn[pc] = ('DJNZ', A, 0)
                if A not in (0, 1): self.pc = w & m; clk += 1
            elif op == 'JAL': r = pc + 1; self.pc = w & m; clk += 1
            elif op == 'JR': self.pc = A & m; clk += 1
            if self.prof is not None: self.prof[pc] = self.prof.get(pc, 0) + clk - c0
            if r is not None:
                if not -(1 << 23) <= r < (1 << 23) and op != 'SHL': self.warn[pc] = (op, r)
                rf[dst] = r & M24
        raise RuntimeError('no WAIT (pc %d)' % self.pc)


def run_word(start, stride, edges, group, alt=0, light=0, mode=0, rd=0, wr=0, wre=0):
    """stride: +1, -1, +32, -32 as 0 .. 3; alt: every second edge is left out; mode (with a mesh): 0 none, 1 row, 2 lane,
    3 behind the mesh; rd (without): 1 behind layer 1, 2 the sky; wr, wre: the layer written"""
    assert 0 <= start < NV and 1 <= edges <= 64 and 0 <= group < 16
    return start | stride << 10 | (edges - 1) << 12 | group << 18 | alt << 22 | light << 23 | mode << 24 | rd << 26 | wr << 28 | wre << 30


def package(path, note, asm, runs, consts):
    def arr(name, tname, vals, digits, per):
        rows = ["        " + ", ".join('x"%0*X"' % (digits, v & ((1 << 4 * digits) - 1)) for v in vals[i:i + per]) for i in range(0, len(vals), per)]
        return ("    type %s is array (0 to %d) of std_logic_vector(%d downto 0);\n    constant %s : %s := (\n%s );\n"
                % (tname, len(vals) - 1, 4 * digits - 1, name, tname, ",\n".join(rows)))
    w = asm.words(); assert len(runs) <= 256
    s = ["-- Copyright (C) 2026 czartroniks", "-- SPDX-License-Identifier: GPL-3.0-only", "--"] + ["-- " + l for l in note] + [
         "", "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "", "package land_pkg is"]
    s += ["    constant %-9s : %s := %s;%s" % c for c in consts]
    s += ["    constant C_PCB     : integer := %d;    -- the program store holds 2 to the power of this" % asm.bits,
          "    constant C_NRUN    : integer := %d;    -- runs of vertices in the run table" % len(runs), ""]
    s += [arr("C_UCODE", "t_c_ucode", w, 8, 6), arr("C_RFINIT", "t_c_rfinit", asm.rf_init(), 6, 8),
          arr("C_RUNS", "t_c_runs", list(runs) + [0] * (256 - len(runs)), 8, 6),
          arr("C_QSIN", "t_c_qsin", qsin(), 3, 12), "end package land_pkg;\n"]
    open(path, "w").write("\n".join(s))
    print("wrote", path, "- program", asm.used, "words + art", len(asm.art), "of", asm.size, ", registers", asm.nreg, "of 256, runs", len(runs))
