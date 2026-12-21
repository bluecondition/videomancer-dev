#!/usr/bin/env python3
"""Emulator of the Bishop II engine (the instruction set, not its pipeline) with a clock count that follows the RTL."""
from b2asm import OPS, INV
M24 = 0xFFFFFF

def s24(x):
    x &= M24
    return x - 0x1000000 if x & 0x800000 else x

def sx(x, n):
    x &= (1 << n) - 1
    return x - (1 << n) if x >> (n - 1) else x


class Emu:
    def __init__(self, words, rf_init, qsin, morph, base, ctl):
        self.w = list(words) + [0] * (512 - len(words))
        self.rf = [v & M24 for v in rf_init]
        self.qsin, self.morph, self.base = qsin, morph, base
        self.ctl = ctl                     # dict index -> int or callable
        self.ports = {}
        self.pc = 0; self.prod = 0; self.clk = 0
        self.ovf = {}

    def sin(self, a):
        a &= 1023; i = a & 255
        if a & 256: i = 255 - i
        v = self.qsin[i]
        return -v if a & 512 else v

    def run(self, limit=400000):
        """from the instruction after a WAIT (or 0 at power-up) to the next WAIT; returns the clocks spent"""
        c0 = self.clk
        for _ in range(limit):
            w = self.w[self.pc]
            op = w >> 27; dst = w >> 19 & 255; ra = w >> 11 & 255; rb = w >> 3 & 255; i3 = w & 7
            name = INV.get(op, 'NOP')
            A = s24(self.rf[ra]); B = s24(self.rf[rb])
            self.pc = (self.pc + 1) & 511
            self.clk += 4
            r = None
            if name == 'WAIT':
                return self.clk - c0
            elif name == 'MOV': r = A
            elif name == 'ADD': r = A + B
            elif name == 'SUB': r = A - B
            elif name == 'SHR': n = w >> 3 & 15; r = A >> n; self.clk += n
            elif name == 'SHL': n = w >> 3 & 15; r = A << n; self.clk += n
            elif name == 'AND': r = A & B
            elif name == 'LDI': r = sx(w, 19)
            elif name == 'MUL': self.prod = sx(A, 12) * sx(B, 12)
            elif name == 'MRD': r = (self.prod >> 11) if (w & 1) else self.prod; self.clk += 2
            elif name == 'STX': self.rf[B & 255] = A & M24
            elif name == 'SIN': r = self.sin(A); self.clk += 4
            elif name == 'CTL':
                v = self.ctl.get(w >> 11 & 15, 0); r = v() if callable(v) else v
            elif name == 'OUT': self.ports[dst] = A & M24
            elif name == 'LDM':
                self.clk += 4
                if i3 == 0: r = sx(self.morph[A & 511], 8)
                elif i3 == 1: r = sx(self.morph[A & 511] >> 8, 8)
                elif i3 == 2: r = sx(self.base[A & 255], 10)
                elif i3 == 3: r = sx(self.base[A & 255] >> 10, 10)
                else: r = sx(self.base[A & 255] >> 20, 10)
            elif name == 'MIN': r = A if A < B else B; self.clk += 1
            elif name == 'MAX': r = B if A < B else A; self.clk += 1
            elif name == 'JMP': self.pc = w & 511; self.clk += 1
            elif name == 'JNZ':
                if A != 0: self.pc = w & 511; self.clk += 1
            elif name == 'JLT':
                if A < B: self.pc = (w >> 19 & 63) << 3 | i3; self.clk += 1
            elif name == 'JGE':
                if A >= B: self.pc = (w >> 19 & 63) << 3 | i3; self.clk += 1
            elif name == 'JR': self.pc = A & 511; self.clk += 1
            if r is not None:
                if not (-(1 << 23) <= r < (1 << 23)): self.ovf[self.pc - 1] = r
                self.rf[dst] = r & M24
        raise RuntimeError('no WAIT after %d steps (pc %d)' % (limit, self.pc))
