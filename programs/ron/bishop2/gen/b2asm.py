#!/usr/bin/env python3
"""Bishop II engine assembler.  24-bit datapath, 256 registers, 512 words of code.

  [31:27] op   [26:19] dst   [18:11] srcA   [10:3] srcB   [2:0] i3

  LDI          imm19 = [18:0] (sign-extended)
  JMP JNZ      target = [8:0]
  JLT JGE      target = [24:19] & [2:0]
  SHR SHL      shift = [6:3]
  MRD          [0] set = product >> 11
  CTL          select = [14:11]
  OUT          port = [26:19]
  LDM          [2:0]: 0 morph dx, 1 morph dy, 2 base x, 3 base y, 4 base z; the address is srcA's value
  STX          rf[ value of srcB (7:0) ] <= srcA
  WAIT         parks until the vertex transform has run
"""
OPS = {'NOP': 0, 'MOV': 1, 'ADD': 2, 'SUB': 3, 'SHR': 4, 'SHL': 5, 'AND': 6, 'LDI': 7, 'MUL': 8, 'MRD': 9, 'STX': 10,
       'SIN': 11, 'CTL': 12, 'OUT': 13, 'LDM': 14, 'MIN': 15, 'MAX': 16, 'JMP': 17, 'JNZ': 18, 'JLT': 19, 'JGE': 20,
       'WAIT': 21, 'JR': 23}
INV = {v: k for k, v in OPS.items()}
CTLR = {'k1': 0, 'k2': 1, 'k3': 2, 'k4': 3, 'k5': 4, 'k6': 5, 'sw': 6, 'p12': 7, 'cls': 8, 'rand': 9,
        'camx': 10, 'camy': 11, 'cams': 12}
PORTS = {'col0': 0, 'col1': 1, 'col2': 2, 'col3': 3, 'flags': 4, 'cx': 5, 'cy': 6}
LDMF = {'mdx': 0, 'mdy': 1, 'bx': 2, 'by': 3, 'bz': 4}


class Asm:
    def __init__(self):
        self.code = []; self.labels = {}; self.fix = []
        self.regs = {}; self.init = {}; self.nreg = 0; self.consts = {}; self._n = 0
        self.blocks = {}

    # ---- registers
    def reg(self, name, init=0):
        assert name not in self.regs, name
        self.regs[name] = self.nreg; self.init[self.nreg] = init & 0xFFFFFF; self.nreg += 1
        assert self.nreg <= 256, 'register file full'
        return self.regs[name]

    def block(self, name, n, init=None):
        """n consecutive registers; returns the first index"""
        b = self.nreg; self.blocks[name] = (b, n)
        for i in range(n):
            self.init[b + i] = (init[i] if init else 0) & 0xFFFFFF
        self.nreg += n
        assert self.nreg <= 256, 'register file full'
        return b

    def alias(self, new, old):
        """a second name for a register whose value is dead by then"""
        assert new not in self.regs, new
        self.regs[new] = self.r(old)

    def k(self, v):
        """a constant register holding v (never written)"""
        if v not in self.consts:
            self.consts[v] = self.reg('k_%d' % v if v >= 0 else 'k_m%d' % -v, v)
        return self.consts[v]

    def r(self, x):
        if isinstance(x, int): return x
        if x not in self.regs: self.reg(x)
        return self.regs[x]

    # ---- code
    def label(self, name):
        assert name not in self.labels, name
        self.labels[name] = len(self.code)

    def newl(self):
        self._n += 1; return '__l%d' % self._n

    def e(self, op, dst=0, a=0, b=0, imm=0):
        assert op in OPS, op
        self.code.append([op, self.r(dst), self.r(a), self.r(b), imm]); return len(self.code) - 1

    # convenience
    def mov(s, d, a): s.e('MOV', d, a)
    def add(s, d, a, b): s.e('ADD', d, a, b)
    def sub(s, d, a, b): s.e('SUB', d, a, b)
    def shr(s, d, a, n):
        while n > 15: s.e('SHR', d, a, imm=15); a = d; n -= 15
        s.e('SHR', d, a, imm=n)
    def shl(s, d, a, n):
        while n > 15: s.e('SHL', d, a, imm=15); a = d; n -= 15
        s.e('SHL', d, a, imm=n)
    def andr(s, d, a, b): s.e('AND', d, a, b)
    def ldi(s, d, v): s.e('LDI', d, imm=v)
    def mul(s, a, b): s.e('MUL', 0, a, b)
    def mrd(s, d, sh=0): s.e('MRD', d, imm=1 if sh else 0)
    def mulq(s, d, a, b):                 # d = (a * b) >> 11
        s.mul(a, b); s.mrd(d, 1)
    def mulf(s, d, a, b):                 # d = a * b (24 bits)
        s.mul(a, b); s.mrd(d, 0)
    def stx(s, a, idx): s.e('STX', 0, a, idx)
    def sin(s, d, a): s.e('SIN', d, a)
    def ctl(s, d, name): s.e('CTL', d, imm=CTLR[name])
    def out(s, port, a): s.e('OUT', 0, a, imm=PORTS[port])
    def ldm(s, d, a, f): s.e('LDM', d, a, imm=LDMF[f])
    def mn(s, d, a, b): s.e('MIN', d, a, b)
    def mx(s, d, a, b): s.e('MAX', d, a, b)
    def jmp(s, l): s.e('JMP', imm=l)
    def jnz(s, a, l): s.e('JNZ', 0, a, imm=l)
    def jlt(s, a, b, l): s.e('JLT', 0, a, b, imm=l)
    def jge(s, a, b, l): s.e('JGE', 0, a, b, imm=l)
    def jr(s, a): s.e('JR', 0, a)
    def wait(s): s.e('WAIT')
    def neg(s, d, a): s.sub(d, s.k(0), a)
    def call(s, sub, ret):                # ret = a register for the return address
        l = s.newl()
        s.e('LDI', ret, imm=l); s.jmp(sub); s.label(l)

    def words(self):
        out = []
        for i, (op, dst, a, b, imm) in enumerate(self.code):
            if isinstance(imm, str):
                assert imm in self.labels, 'undefined label ' + imm
                imm = self.labels[imm]
            o = OPS[op]; w = o << 27
            assert 0 <= dst < 256 and 0 <= a < 256 and 0 <= b < 256
            if op in ('JLT', 'JGE'):
                assert 0 <= imm < 512
                w |= (imm >> 3) << 19 | a << 11 | b << 3 | (imm & 7)
            elif op in ('JMP', 'JNZ'):
                assert 0 <= imm < 512
                w |= a << 11 | imm
            elif op == 'LDI':
                assert -(1 << 18) <= imm < (1 << 18), imm
                w |= dst << 19 | (imm & 0x7FFFF)
            elif op in ('SHR', 'SHL'):
                assert 0 <= imm < 16
                w |= dst << 19 | a << 11 | imm << 3
            elif op == 'MRD':
                w |= dst << 19 | (1 if imm else 0)
            elif op == 'OUT':
                w |= imm << 19 | a << 11
            elif op == 'CTL':
                w |= dst << 19 | imm << 11
            elif op == 'LDM':
                w |= dst << 19 | a << 11 | imm
            else:
                w |= dst << 19 | a << 11 | b << 3
            out.append(w)
        assert len(out) <= 512, 'program %d words > 512' % len(out)
        return out

    def rf_init(self):
        return [self.init.get(i, 0) for i in range(256)]
