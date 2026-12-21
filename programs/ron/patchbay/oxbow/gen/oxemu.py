#!/usr/bin/env python3
"""Emulator of the Oxbow engine (the instruction set, not its pipeline) with a clock count that follows the RTL."""
from oxasm import OPS, INV, NWORDS
M24 = 0xFFFFFF

def s24(x):
    x &= M24
    return x - 0x1000000 if x & 0x800000 else x

def sx(x, n):
    x &= (1 << n) - 1
    return x - (1 << n) if x >> (n - 1) else x


class Emu:
    def __init__(self, words, rf_init, qsin, xram, cstore, ctl):
        self.w = list(words) + [0] * (NWORDS - len(words))
        self.rf = [v & M24 for v in rf_init]
        self.qsin = qsin
        self.xram = list(xram)             # 0 .. 511 the river's points, 512 .. 767 the work RAM (24 bits)
        self.cs = cstore                   # the course store (written in place, 16 bits)
        self.ctl = ctl                     # dict index -> int or callable
        self.ports = {}
        self.pc = 0; self.prod = 0; self.clk = 0; self.mrdy = 0
        self.ovf = {}

    def sin(self, a):
        a &= 1023; i = a & 255
        if a & 256: i = 255 - i
        v = self.qsin[i]
        return -v if a & 512 else v

    def run(self, limit=400000):
        """from the instruction after a WAIT (or 0 at power-up) to the next WAIT; returns the clocks spent"""
        c0 = self.clk
        prof = getattr(self, 'prof', None)
        log = getattr(self, 'log', None)                 # a list: ('C', addr, value) / ('O', port, value) appended
        for _ in range(limit):
            if prof is not None: pc0 = self.pc; ck0 = self.clk
            w = self.w[self.pc]
            op = w >> 27; dst = w >> 19 & 255; ra = w >> 11 & 255; rb = w >> 3 & 255; i3 = w & 7
            name = INV.get(op, 'NOP')
            A = s24(self.rf[ra]); B = s24(self.rf[rb])
            self.pc = (self.pc + 1) % NWORDS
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
            elif name == 'MUL':                 # 12 x 24, six nibbles: ready 9 clocks after its execute
                self.prod = sx(A, 12) * B + (1024 if w & 1 else 0); self.mrdy = self.clk + 9
            elif name == 'MRD':
                if self.clk < self.mrdy: self.clk = self.mrdy
                r = (self.prod >> 11) if (w & 1) else self.prod
            elif name == 'STX': self.rf[B & 255] = A & M24
            elif name == 'SIN': r = self.sin(A); self.clk += 4
            elif name == 'CTL':
                v = self.ctl.get(w >> 11 & 15, 0); r = v() if callable(v) else v
            elif name == 'OUT':
                self.ports[dst] = A & M24
                if log is not None: log.append(('O', dst, A & M24))
            elif name == 'XLD':
                self.clk += 4
                a = A & 1023
                r = s24(self.xram[a if a < 512 else 512 + (a & 255)])
            elif name == 'XST':
                a = B & 1023
                self.xram[a if a < 512 else 512 + (a & 255)] = A & M24
            elif name == 'CSW':
                self.cs[B & 1023] = A & 0xFFFF
                if log is not None: log.append(('C', B & 1023, A & 0xFFFF))
            elif name == 'MIN': r = A if A < B else B; self.clk += 1
            elif name == 'MAX': r = B if A < B else A; self.clk += 1
            elif name == 'ABS': r = A - B if B < 0 else B
            elif name == 'JMP': self.pc = w & 1023; self.clk += 1
            elif name == 'JNZ':
                if A != 0: self.pc = w & 1023; self.clk += 1
            elif name == 'JLT':
                if A < B: self.pc = (w >> 19 & 127) << 3 | i3; self.clk += 1
            elif name == 'JGE':
                if A >= B: self.pc = (w >> 19 & 127) << 3 | i3; self.clk += 1
            elif name == 'JR': self.pc = A & 1023; self.clk += 1
            if r is not None:
                if not (-(1 << 23) <= r < (1 << 23)): self.ovf[self.pc - 1] = r
                self.rf[dst] = r & M24
            if prof is not None: prof[pc0] = prof.get(pc0, 0) + self.clk - ck0
        raise RuntimeError('no WAIT after %d steps (pc %d)' % (limit, self.pc))
