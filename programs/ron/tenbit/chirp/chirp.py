# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""Chirp build hook: writes chirp_pkg.vhd (pixel ROMs, the per-field engine's microprogram, function table and
register-file image). Also the single source of the per-field arithmetic: emulate() runs the microprogram exactly
as chirp.vhd's engine does, and the integer model imports this file."""
import math, os

HERE = os.path.dirname(os.path.abspath(__file__))
TAU = 2 * math.pi
LENS_C = 1.0

# =================================================================================================================
# pixel ROMs
# =================================================================================================================
def rom_log2t():                     # 256 x 12: log2(1 + i/256) Q12
    return [round(math.log2(1 + i / 256) * 4096) for i in range(256)]


def rom_ls():                        # 16 x 5: mean slope of rom_log2t per 16-entry group (per 1/256 step)
    out = []
    for j in range(16):
        d = [(math.log2(1 + (i + 1) / 256) - math.log2(1 + i / 256)) * 4096 for i in range(16 * j, 16 * j + 16)]
        out.append(round(sum(d) / 16))
    return out


def rom_gt():
    """u = i/32 octave: g = 0.5 log2(1 + 4^-u) Q11 (<= 2047), its drop per step (5 bits), theta = atan(2^-u) in
    2^-14 turn (<= 2047), its drop per step (5 bits)."""
    g = lambda u: 0.5 * math.log2(1 + 4.0 ** (-u))
    t = lambda u: math.atan(2.0 ** (-u)) / TAU
    out = []
    for i in range(256):
        g0, g1 = min(2047, round(g(i / 32) * 2048)), min(2047, round(g((i + 1) / 32) * 2048))
        t0, t1 = min(2047, round(t(i / 32) * 16384)), min(2047, round(t((i + 1) / 32) * 16384))
        out.append((g0, min(31, g0 - g1), t0, min(31, t0 - t1)))
    return out


def lens_fn(x):
    D = 1.0 / (4 ** x + LENS_C ** 2)
    return D


def rom_lens():
    """x = (i - 128)/32 octave = log2(r / theta). -LA (LA = log2(r D / theta)) in 1/32 octave (8 bits); AA boost
    LM = log2 max(1, |1 - D|, |1 - D - r D'|) in 1/2 octave (4 bits)."""
    out = []
    for i in range(256):
        x = (i - 128) / 32
        D = lens_fn(x)
        la = x + math.log2(D)
        dD = (lens_fn(x + 1e-4) - lens_fn(x - 1e-4)) / 2e-4 / math.log(2)        # r D'(r) = dD / dln r
        m = max(1.0, abs(1 - D), abs(1 - D - dD))
        out.append((min(255, max(0, round(-la * 32))), min(15, round(math.log2(m) * 2))))
    return out


def rom_psi():
    """psi index (1/256 turn): sign(cos), |cos|^1.6 x 127 (7), -log2|sin| in 1/16 octave (7, <= 127), sign(sin)"""
    out = []
    for i in range(256):
        a = (i + 0.5) / 256 * TAU
        c, s = math.cos(a), math.sin(a)
        sh = min(127, round(abs(c) ** 1.6 * 127))
        ls = min(127, round(-math.log2(max(abs(s), 1e-9)) * 16))
        out.append(((1 if c < 0 else 0) << 15) | (sh << 8) | (ls << 1) | (1 if s < 0 else 0))
    return out


def rom_phi():
    """phi index: -log2|cos| (7), -log2|sin| (7) in 1/16 octave, sign cos, sign sin"""
    out = []
    for i in range(256):
        a = (i + 0.5) / 256 * TAU
        c, s = math.cos(a), math.sin(a)
        lc = min(127, round(-math.log2(max(abs(c), 1e-9)) * 16))
        ls = min(127, round(-math.log2(max(abs(s), 1e-9)) * 16))
        out.append((lc << 9) | (ls << 2) | ((1 if c < 0 else 0) << 1) | (1 if s < 0 else 0))
    return out


def smooth(e0, e1, x):
    t = min(1.0, max(0.0, (x - e0) / (e1 - e0)))
    return t * t * (3 - 2 * t)


def rom_aa():
    """address = lg (4 bits: log2 grad from -4 octaves in 1/4) & dl (6 bits: log2 d_px from -4 in 1/8);
    coverage of a 2.2-px line faded to its mean where the lines crowd under ~3 px."""
    out = []
    for lg in range(16):
        g = 2 ** (-4 + lg / 4)
        spacing = 1 / g
        fade = smooth(2.5, 6.0, spacing)
        mean = min(1, 2.2 / spacing)
        for dl in range(64):
            d = 2 ** ((dl - 32) / 8)
            cov = min(1, max(0, 1.6 - d))
            out.append(round((cov * fade + mean * (1 - fade)) * 15))
    return out


PALETTES = {
    "ember": dict(pos=((0.50, 0.05, 0.14), (1.0, 0.58, 0.14), (1.0, 0.90, 0.62)),
                  neg=((0.10, 0.07, 0.48), (0.04, 0.58, 0.88), (0.72, 0.95, 1.0)),
                  zero=(0.012, 0.014, 0.03), line=(0.80, 0.84, 0.90), scope=(0.55, 0.95, 0.80)),
    "aurora": dict(pos=((0.30, 0.04, 0.42), (0.80, 0.36, 0.92), (0.98, 0.80, 1.0)),
                   neg=((0.02, 0.22, 0.20), (0.20, 0.88, 0.50), (0.80, 1.0, 0.80)),
                   zero=(0.012, 0.02, 0.022), line=(0.86, 0.90, 0.84), scope=(1.0, 0.85, 0.45)),
}


def strain_rgb(a, f, side, pal):
    p = PALETTES[pal]
    lo, hi, hot = p["pos" if side == 0 else "neg"]
    out = []
    for c in range(3):
        base = lo[c] * (1 - f) + hi[c] * f
        v = base * min(1, a / 0.75) + (hot[c] - base) * min(1, max(0, (a - 0.75) / 0.25)) * f
        v += p["zero"][c] * (1 - min(1, a * 3))
        out.append(min(1.0, max(0.0, v)))
    return out


def rgb_hw10(rgb):
    """rgb 0..1 -> (y10, u10 = Cr, v10 = Cb): the hardware register convention"""
    r, g, b = rgb
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (min(1023, max(64, round(64 + y * 876))), min(1023, max(0, round(512 + cr * 896))),
            min(1023, max(0, round(512 + cb * 896))))


def rom_pal():
    """(S7 Aurora, side -, f 3 bits, a 4 bits) -> Y U V, 8 bits each (x 4 + 2 for Y; x 4 for U, V)"""
    out = []
    for pal in ("ember", "aurora"):
        for side in range(2):
            for f in range(8):
                for a in range(16):
                    out.append(hw8(rgb_hw10(strain_rgb(a / 15 * 1.05, f / 7, side, pal))))
    return out


def lut_expm():                      # 64 x 7: 2^(i/64) x 128 - 128
    return [min(127, round(2 ** (i / 64) * 128) - 128) for i in range(64)]


def lut_slant():                     # 64 x 5: S(v) = 0.5 log2(1 + 4^v), v = (i - 32)/8 octave, in 1/4 octave
    return [min(31, round(0.5 * math.log2(1 + 4 ** ((i - 32) / 8)) * 4)) for i in range(64)]


def lut_ring():                      # 128 x 8: (d - R) = (i - 32)/16 px -> shadow coverage 4 | ring 4
    out = []
    for i in range(128):
        d = (i - 32) / 16
        sh = min(1, max(0, 0.5 - d))
        ring = math.exp(-((d - 1.5) / 1.6) ** 2) + 0.35 * math.exp(-((d - 3.2) / 1.2) ** 2)
        out.append((round(sh * 15) << 4) | min(15, round(ring * 15)))
    return out


def lut_star():                      # 128 x 4: a neutron star (index (d^2 - R^2) / (R vx), R ~ 8 real px): disc + halo
    def halo(x):
        q = math.sqrt(max(0.0, 1 + x / 8))
        return 0.8 * math.exp(-q / 0.9) + 0.25 * math.exp(-q / 3), q
    out = []
    for i in range(128):
        hv, q = halo(i - 32)
        disc = min(1.0, max(0.0, 8 * (1 - q) + 0.5))
        v = disc + max(0.0, hv - halo(95)[0])
        out.append(min(15, round(min(1.0, v) * 15)))
    return out


def lut_ring32():                    # 32 x 8: lut_ring at the centres of four-entry bins (index (h_ts + 32) >> 2)
    out = []
    for j in range(32):
        d = (4 * j + 1.5 - 32) / 16
        sh = min(1, max(0, 0.5 - d))
        ring = math.exp(-((d - 1.5) / 1.6) ** 2) + 0.35 * math.exp(-((d - 3.2) / 1.2) ** 2)
        out.append((round(sh * 15) << 4) | min(15, round(ring * 15)))
    return out


def lut_star32():                    # 32 x 4: lut_star at the centres of four-entry bins
    def halo(x):
        q = math.sqrt(max(0.0, 1 + x / 8))
        return 0.8 * math.exp(-q / 0.9) + 0.25 * math.exp(-q / 3), q
    out = []
    for j in range(32):
        hv, q = halo(4 * j + 1.5 - 32)
        disc = min(1.0, max(0.0, 8 * (1 - q) + 0.5))
        v = disc + max(0.0, hv - halo(95)[0])
        out.append(min(15, round(min(1.0, v) * 15)))
    return out


def lut_hcol():                      # the photon ring's colour, a neutron star's: Y U V 10 bits (mix targets)
    out = []
    for rgb in ([c * 0.85 for c in (1.0, 0.90, 0.72)], [1.0, 0.93, 0.85]):
        y, u, v = rgb_hw10(rgb)
        out.append((y << 20) | (u << 10) | v)
    return out


def lut_slope32():                   # 32 x 4: the scope trace's slope correction 1 / sqrt(1 + s^2), s = i / 8, x 8
    return [min(8, round(8 / math.sqrt(1 + (i / 8) ** 2))) for i in range(32)]


def lut_light():                     # 32 x 5: cos(2 pi i/32) signed (x 15)
    return [round(math.cos(TAU * i / 32) * 15) & 31 for i in range(32)]


def lut_bgs():                       # 32 x 5: sin(2 pi (i + 0.5)/32) signed (x 15): shading's sin psi
    return [round(math.sin(TAU * (i + 0.5) / 32) * 15) & 31 for i in range(32)]


def lut_benv():                      # 32 x 12: Background beat cos(2 pi (i + 0.5)/32): sign | |c| x 16 (5) | -log2 |c|
    out = []                         # in 1/16 octave (6)
    for i in range(32):
        cs = math.cos(TAU * (i + 0.5) / 32)
        c = abs(cs)
        out.append(((1 if cs < 0 else 0) << 11) | (min(16, round(c * 16)) << 6)
                   | min(63, round(-math.log2(max(c, 1e-9)) * 16)))
    return out


def lut_mean():                      # 16 x 4: the AA ROM's coverage far from any line (the crowded mean)
    aa = rom_aa()
    return [aa[lg * 64 + 63] for lg in range(16)]


def lut_ff():                        # 16 x 5: far-edge fade, smoothstep over den 0.02 f .. 0.10 f, 0 .. 16
    return [16 if i == 15 else round(16 * smooth(0.0, 1.0, (i + 0.5) / 15.5)) for i in range(16)]


def _yuv_delta(rgb):
    """an additive light (rgb 0..1) as signed (dY, dU = Cr, dV = Cb) codes"""
    r, g, b = rgb
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return round(y * 876), round((r - y) / 1.402 * 896), round((b - y) / 1.772 * 896)


def _pack_d(d, w=11):                # three signed deltas, w bits each
    m = (1 << w) - 1
    return ((d[0] & m) << (2 * w)) | ((d[1] & m) << w) | (d[2] & m)


def ydim(y):                         # the output's luma 13/16 toward black (white ~775), folded into the colour tables
    d = max(0, y - 64)
    return y - (d >> 3) - (d >> 4)


def hw8(c):                           # (Y, U, V) 10-bit codes -> 24-bit Y U V 8-bit codes (as the palette stores them)
    y, u, v = c
    return (min(255, ydim(y) >> 2) << 16) | (min(255, (u + 2) >> 2) << 8) | min(255, (v + 2) >> 2)


def lut_lk():                        # 16 x 5: the grid line's brightness under Tint, x 16: 0.30 + 0.70 min(1, 1.4 a)
    return [round(16 * (0.30 + 0.70 * min(1.0, 1.4 * a4 / 15 * 1.05))) for a4 in range(16)]


def lut_col8():
    """24-bit mix targets: line (S7 x 2), scope (x 2), zero ground (x 2), photon ring, neutron star"""
    line = [hw8(rgb_hw10(PALETTES[p]["line"])) for p in ("ember", "aurora")]
    scope = [hw8(rgb_hw10(PALETTES[p]["scope"])) for p in ("ember", "aurora")]
    zero = [hw8(zero_hw10(p)) for p in ("ember", "aurora")]
    hc = lut_hcol()
    hcol = [hw8((c >> 20, (c >> 10) & 1023, c & 1023)) for c in hc]
    return line, scope, zero, hcol


def lut_linec():
    """(S7, a4) -> the grid line colour (tint on): line x (0.30 + 0.70 min(1, 1.4 |h|)), Y U V 10 bits"""
    out = []
    for pal in ("ember", "aurora"):
        lc = PALETTES[pal]["line"]
        for a4 in range(16):
            k = 0.30 + 0.70 * min(1.0, 1.4 * a4 / 15 * 1.05)
            y, u, v = rgb_hw10([c * k for c in lc])
            out.append((y << 20) | (u << 10) | v)
    return out


GLOW_COL = ((1.0, 0.80, 0.55), (0.95, 0.32, 0.12))          # flux glow and the merger flash; the kilonova


def lut_glow():                      # (kilonova, fl3) -> additive light, 3 x 11 bits signed
    return [_pack_d(_yuv_delta([c * 0.9 * f / 7 for c in GLOW_COL[k]])) for k in range(2) for f in range(8)]


def lut_ringc():                     # ring 0..15 -> the photon ring's light; star 0..15 -> a neutron star's
    ring = [_pack_d(_yuv_delta([c * 0.85 * i / 15 for c in (1.0, 0.90, 0.72)])) for i in range(16)]
    star = [_pack_d(_yuv_delta([c * i / 15 for c in (1.0, 0.93, 0.85)])) for i in range(16)]
    return ring + star


def lut_slope():                     # 64 x 5: the scope trace's slope correction 1 / sqrt(1 + s^2), s = i / 16, x 16
    return [min(16, round(16 / math.sqrt(1 + (i / 16) ** 2))) for i in range(64)]


def lut_trace():                     # 64 x 8: trace coverage (2.4 px) | glow exp(-d / 6), d = i / 4 real px
    out = []
    for i in range(64):
        d = i / 4
        out.append((round(15 * min(1, max(0, 1.7 - d))) << 4) | round(15 * math.exp(-d / 6)))
    return out


def lut_tracew():                    # 64 x 4: the trace's mix weight: max(coverage, 3/8 of its glow outside the line)
    out = []
    for v in lut_trace():
        tc, tg = v >> 4, v & 15
        out.append(max(tc, ((((tg * (15 - tc)) >> 4) * 3) >> 3)))
    return out


def lut_scope():                     # (S7) -> scope colour Y U V, line colour x 0.077 (graticule), x 0.18 (ticks),
    out = []                         # scope glow x 0.35 x g/15 (g = 0..15): 3 x 11-bit deltas
    for pal in ("ember", "aurora"):
        p = PALETTES[pal]
        y, u, v = rgb_hw10(p["scope"])
        out.append(((y << 20) | (u << 10) | v, _pack_d(_yuv_delta([c * 0.077 for c in p["line"]])),
                    _pack_d(_yuv_delta([c * 0.18 for c in p["line"]])),
                    [_pack_d(_yuv_delta([c * 0.35 * g / 15 for c in p["scope"]])) for g in range(16)]))
    return out


def zero_hw10(pal):
    return rgb_hw10(PALETTES[pal]["zero"])


# =================================================================================================================
# per-field engine: micro-assembler, function table, microprogram, emulator
# =================================================================================================================
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, DIV=6, MULI=7, ST=8, IN=9, OUT=10, MIN=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
# DIV r: acc = floor(acc / rf[r]) (17-step restoring division; acc >= 0, (acc >> 17) < rf[r] < 2^17; the
# result's bits 36 .. 17 are cleared).
# SPC sub-ops (arg 11..8): 0 return, 1 halt (parks: re-executed, interruptible), 2 normalise (to 2^15 ..
# 2^16 - 1), 3 max(acc, 0), 4 negate, 5 shift right arithmetic by arg 4..0, 6 return from the line routine.
# Line interrupt: when the frame or line request is up and no routine is running, the engine takes it in front
# of the next LD, LDI, IN or HALT (the accumulator is dead there): it pushes that instruction's address and
# jumps to FRAME or LINE (no other call inside the routine; the field program may nest 3 deep).
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, MODE=8, DT=9, W=10, VX=11, VY=12, ROM=13, CNT=14,
           RI=17, SWP=18, NF=19)
CONDS = dict(LT=0, EQ=1, GE=8, NE=9)
OUTS = dict(ADR=0, RX=39, RRDY=40, TG=1, TD=2, TH=3, TL=4, TF=5, TW=6, SC=7,
            N16=8, DEN0=9, DDEN=10, B0=11, DB=12, ROFF=13, OSX8=14, OSY8=15, CSL=16, CAMK=17, BGK=18,
            HSEL=19, HW=20, HD=21, HE=22, HY=23, HR=24, HS=25,
            FLG=31, OBX=37, OBY=38)
# register-file slots: per-field outputs at 192 + n (the second hole's HW .. HS at 212 + n), the line
# record at 240 .. 251 (written by the line routine, read by the pixel side's copy in hblank)
REC = dict(AYN=240, DXN=241, DYR=242, Y=243, X0=244, XG0=245, BS=246, DYH0=247, DYH1=248, BAND=249, FADE=250,
           OAY=251)
RESERVED = set(range(240, 252)) | {192 + n for n in list(range(8, 19)) + list(range(20, 26)) + [31, 37, 38]} \
    | {212 + n for n in range(20, 26)}


# per-field outputs -> register-file slot (192 + n; the second hole's HW .. HS + 20)
OUT_SLOTS = {nm: 192 + n for nm, n in OUTS.items() if 8 <= n <= 18 or 31 <= n <= 38}
OUT_SLOTS.update({nm + "0": 192 + OUTS[nm] for nm in ("HW", "HD", "HE", "HY", "HR", "HS")})
OUT_SLOTS.update({nm + "1": 212 + OUTS[nm] for nm in ("HW", "HD", "HE", "HY", "HR", "HS")})



class Asm:
    def __init__(self):
        self.code, self.labels, self.regs, self.init, self.nl = [], {}, {}, {}, 0

    def reg(self, name, init=0):
        if name not in self.regs:
            used = set(self.regs.values())
            free = [i for i in range(256) if i not in RESERVED and i not in used]
            assert free, name
            self.regs[name] = free[0]
            self.init[name] = init
        elif init:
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
        if op in ("LD", "ADD", "SUB", "MUL", "ST", "MIN", "DIV"):
            return lambda r: self.emit(op, self.reg(r))
        if op == "SUBI":
            return lambda i: getattr(self, "ADDK")(-i)
        if op in ("LDI", "ADDI", "MULI"):
            def f(i):
                if -2048 <= i <= 2047:
                    self.emit(op, i & 0xFFF)
                else:
                    assert op != "MULI" or -131072 <= i <= 131071, (op, i)
                    self.emit(op[:-1] if op != "LDI" else "LD", self.reg(("k%d" % i) if i >= 0 else ("kn%d" % -i), i))
            return f
        if op == "IN":
            return lambda n: self.emit(op, INS[n])
        if op == "MULK":
            def f(v):
                if -2048 <= v <= 2047:
                    self.emit("MULI", v & 0xFFF)
                else:
                    assert -131072 <= v <= 131071, v
                    self.emit("MUL", self.reg(("k%d" % v) if v >= 0 else ("kn%d" % -v), v))
            return f
        if op in ("LDK", "ADDK", "SUBK"):
            def f(v):
                if -2048 <= v <= 2047:
                    if op == "SUBK":
                        if -2048 <= -v <= 2047:
                            self.emit("ADDI", -v & 0xFFF)
                        else:
                            self.emit("SUB", self.reg(("k%d" % v) if v >= 0 else ("kn%d" % -v), v))
                        return
                    self.emit({"LDK": "LDI", "ADDK": "ADDI"}[op], v & 0xFFF)
                else:
                    self.emit({"LDK": "LD", "ADDK": "ADD", "SUBK": "SUB"}[op],
                              self.reg(("k%d" % v) if v >= 0 else ("kn%d" % -v), v))
            return f
        if op == "OUT":
            return lambda n: self.emit(op, OUTS[n])
        if op == "SHR":
            def f(n):
                assert 1 <= n <= 31
                self.emit("SPC", 0x500 | n)
            return f
        if op == "MINK":
            return lambda v: self.emit("MIN", self.reg(("k%d" % v) if v >= 0 else ("kn%d" % -v), v))
        if op == "MAX0":
            return lambda: self.emit("SPC", 0x300)
        if op == "NEG":
            return lambda: self.emit("SPC", 0x400)
        if op == "SKIP":
            return lambda c: self.emit(op, CONDS[c])
        if op in ("JMP", "CALL"):
            return lambda l: self.emit(op, l)
        if op == "RET":
            return lambda: self.emit("SPC", 0)
        if op == "RETI":
            return lambda: self.emit("SPC", 0x600)
        if op == "HALT":
            return lambda: self.emit("SPC", 0x100)
        if op == "NORM":
            return lambda: self.emit("SPC", 0x200)
        raise AttributeError(op)

    def words(self):
        out = []
        for op, arg in self.code:
            if isinstance(arg, str):
                arg = self.labels[arg]
            out.append((OPC[op] << 12) | (arg & 0xFFF))
        return out

    # macros
    def clamp0(self):                          # acc = max(acc, 0)
        self.SKIP('GE'); self.LDI(0)

    def mul_const(self, k):                    # acc *= k (k up to 2047 x 2047)
        if -2048 <= k <= 2047:
            self.MULI(k)
        else:
            a, b = k, 1
            for d in (2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2):
                if k % d == 0 and -2048 <= k // d <= 2047:
                    a, b = k // d, d
                    break
            self.MULI(a); self.MULI(b)


# physics (chirp.py concept prototype)
OMEGA_PEAK, QNM_W, QNM_T, W0, TS = 0.18, 0.53, 12.0, 0.36, 6.0
X_M = 5.0 * (8 * OMEGA_PEAK) ** (-8.0 / 3.0)
G_M = (X_M / 5.0) ** 0.625


def P_of_u(u):
    return ((X_M + u) / 5.0) ** 0.625 - G_M


def Om_of_u(u):
    return 0.125 * (5.0 / (X_M + u)) ** 0.375


def ringdown_turns(te):
    gw = QNM_W * te - (QNM_W - W0) * TS * (1 - math.exp(-te / TS))
    return gw / TAU


# function table layout (256 x 16, unsigned): log2 and exp2 over 32 steps an octave, a quarter sine over 16,
# log P(u) over quarter octaves, log Omega(u) over octaves, the ringdown phase, the envelope over half octaves
FT_LOGT, FT_EXPT, FT_P2, FT_SINT, FT_LPU, FT_LOU, FT_PRD, FT_ENV, FT_NEAR = 0, 33, 66, 82, 99, 164, 181, 210, 227


def build_ft():
    ft = [0] * 256
    for i in range(33):
        ft[FT_LOGT + i] = round(math.log2(1 + i / 32) * 32768)
        ft[FT_EXPT + i] = round(2 ** (i / 32) * 16384)
    for i in range(17):
        ft[FT_SINT + i] = min(32767, round(math.sin(i / 16 * math.pi / 2) * 32767))
    for i in range(65):
        lu = -5 + i / 4                                   # log2 u grid
        ft[FT_LPU + i] = round((math.log2(P_of_u(2 ** lu)) + 8) * 2048)
    for i in range(17):
        ft[FT_LOU + i] = round((math.log2(Om_of_u(2 ** (-5 + i))) + 8) * 4096)
    for k in range(16):
        ft[FT_P2 + k] = 1 << k
    for i in range(29):
        ft[FT_PRD + i] = round(ringdown_turns(i * 5.0) * 2048)
    for i in range(17):
        r = 2 ** (4 + i / 2)
        env = 0.22 + 0.78 * (260.0 / (r + 260.0)) ** 0.9
        ft[FT_ENV + i] = round(-math.log2(env) * 4096)
    for i in range(21):
        rho = 2 ** (-6 + i / 2)
        ft[FT_NEAR + i] = min(65535, round(-math.log2(1 - math.exp(-2 * rho)) * 4096))
    assert max(ft) < 65536 and min(ft) >= 0
    return ft


FT = build_ft()
Q12 = 4096
LOG2_PI = round(math.log2(math.pi) * Q12)
LOG2_OP = round(math.log2(OMEGA_PEAK) * Q12)          # log2 Omega_peak, Q12
F_LINE = 1242                                          # floor focal length, virtual px (1.15 x 1080)
CY_V = 432                                             # system centre row, virtual px (0.40 x 1080)


LOG2_57 = round(math.log2(57.6) * Q12)
C_RS = 612 * 16                                        # scope span (M, Q4)
MODES = ("Binary", "Neutron stars", "Extreme mass ratio", "Triple", "Lab", "Background", "Precessing", "Flyby")


def PROGRAM():
    a = Asm()
    L = a.label
    for nm, v in (('c32k', 32768), ('c16k', 16384), ('c64k', 65536), ('c4096', 4096)):
        a.reg(nm, v)
    a.regs['k16384'] = a.regs['c16k']; a.init['k16384'] = 16384          # (the K forms share the constants)
    a.regs['k65536'] = a.regs['c64k']; a.init['k65536'] = 65536
    # power-up glides at the TOML defaults (Q6)
    for nm, v in (('g2', 0), ('g3', 588), ('g4', 512), ('g5', 708), ('g6', 1023), ('gp', 512)):
        a.reg(nm, v * 64)
    a.reg('lt', -2400)

    def clamp(lo, hi):
        if lo == 0:
            a.MAX0(); a.MINK(hi)
        else:
            a.SUBK(lo); a.MAX0(); a.MINK(hi - lo); a.ADDK(lo)

    def neg(r):                                # acc = -acc
        a.NEG()

    a.JMP('main')
    # ---- INTERP: acc = x >= 0, a Q9 index into the table at tb: T[i] + ((T[i+1] - T[i]) frac) >> 9
    # ---- LOG2: acc = x > 0 -> log2 x (Q12)
    L('LOG2')
    a.NORM(); a.SUB('c32k'); a.SHR(1); a.ADDK(FT_LOGT * 512); a.OUT('RX'); a.IN('RI')
    a.SHR(3); a.ST('t3'); a.IN('CNT'); a.MUL('c4096'); a.ADD('t3'); a.SUB('c4096'); a.RET()
    # ---- EXP2: acc = L (Q12) -> 2^(L / 4096 + 16), L / 4096 in [-16, 14)
    L('EXP2')
    a.ADD('c64k'); a.MAX0(); a.ST('t3'); a.SHR(12); a.ST('t4'); a.MUL('c4096'); a.ST('t5')
    a.LD('t3'); a.SUB('t5'); a.MULI(4); a.ADDK(FT_EXPT * 512); a.OUT('RX'); a.IN('RI'); a.ST('t3')
    a.LD('t4'); a.SUBI(14); a.SKIP('GE'); a.JMP('EXN')
    a.MINK(15); a.ADDI(FT_P2); a.OUT('ADR'); a.IN('ROM'); a.MUL('t3'); a.RET()
    L('EXN')
    a.ADDI(15 + FT_P2); a.OUT('ADR'); a.IN('ROM'); a.MUL('t3'); a.SHR(15); a.RET()
    # ---- SIN / COS: acc = angle (Q16 turns, any) -> x 32767
    L('COS'); a.ADD('c16k')
    L('SIN')
    a.ST('t3'); a.SHR(16); a.MUL('c64k'); a.ST('t4'); a.LD('t3'); a.SUB('t4'); a.SUB('c32k'); a.ST('t5')
    a.SKIP('LT'); a.JMP('S1'); a.LDI(0); a.SUB('t5')
    L('S1')
    a.ST('t4'); a.SUB('c16k'); a.SKIP('GE'); a.JMP('S2'); a.LD('c32k'); a.SUB('t4'); a.ST('t4')
    L('S2')
    a.LD('t4'); a.SHR(1); a.ADDK(FT_SINT * 512); a.OUT('RX'); a.IN('RI'); a.ST('t4')
    a.LD('t5'); a.SKIP('LT'); a.JMP('S3'); a.LD('t4'); a.RET()
    L('S3'); a.LDI(0); a.SUB('t4'); a.RET()
    # ---- smoothstep: acc = s (Q16, clamped 0..65536 by the caller) -> s^2 (3 - 2 s) (Q16); t6 t7
    L('SMOOTH')
    a.SHR(1); a.ST('t6'); a.MUL('t6'); a.SHR(14); a.ST('t7')            # s^2
    a.LD('t6'); a.MULI(-4); a.ADDK(196608); a.SHR(1); a.ST('t6'); a.LD('t7'); a.SHR(1); a.MUL('t6'); a.SHR(14)
    a.RET()
    # ---- WAVE: te (Q4 M) -> wg (2 Phi / 2 pi, Q16 turns), wa (log2 A), wo (log2 Omega) (Q12)
    L('WAVE')
    a.LD('mode'); a.SUBI(2); a.SKIP('NE'); a.JMP('W_EMRI'); a.SUBI(5); a.SKIP('NE'); a.JMP('W_FLY')
    a.LD('te'); a.SKIP('LT'); a.JMP('W_RD')
    a.LDI(0); a.SUB('te'); a.MUL('eta'); a.CALL('LOG2'); a.SUBK(61440); a.SHR(1); clamp(0, 32767)
    a.ST('xu'); a.ADDK(FT_LPU * 512); a.OUT('RX'); a.IN('RI')
    a.MULI(2); a.SUB('c32k'); a.SUB('leta'); a.SUBK(LOG2_PI); a.CALL('EXP2'); neg('wg'); a.ST('wg')
    a.LD('xu'); a.SHR(2); a.ADDK(FT_LOU * 512); a.OUT('RX'); a.IN('RI'); a.SUB('c32k'); a.ST('wo')
    a.SUBK(LOG2_OP); a.MULK(2731); a.SHR(12); a.ST('wa'); a.RET()
    L('W_RD')
    a.MULI(205); a.SHR(4); clamp(0, 56 * 512 - 1); a.SHR(1); a.ADDK(FT_PRD * 512); a.OUT('RX')
    a.IN('RI'); a.MULI(32); a.ST('wg'); a.LD('te'); a.MULI(-31); a.ST('wa'); a.LDK(LOG2_OP); a.ST('wo')
    a.RET()
    # Extreme mass ratio: a zoom-whirl orbit (period 372 M): a whirl of wc turns round periapsis, 0.7 turn
    # on the zoom out and back; amplitude and frequency peak in the whirl
    L('W_EMRI')
    a.LD('te'); a.MULI(11); a.ST('t8'); a.SHR(16); a.ST('wn'); a.MUL('c64k'); a.ST('t9'); a.LD('t8')
    a.SUB('t9'); a.ST('wx'); a.SUBK(28836); a.MULI(533); a.SHR(6); clamp(0, 65536); a.ST('ws'); a.CALL('SMOOTH')
    a.MUL('wc'); a.SHR(8); a.ST('t8')                                     # wc B (Q16 turns; wc Q8)
    a.LD('wx'); a.MULI(179); a.SHR(8); a.ADD('t8'); a.ST('t8')             # + 0.7 x
    a.LD('wc'); a.ADDI(179); a.MUL('wn'); a.MULI(256); a.ADD('t8'); a.ST('t9'); a.ADD('t9'); a.ST('wg')
    a.LD('ws'); a.SHR(1); a.ST('t8'); a.MUL('t8'); a.SHR(14); a.ST('t8'); a.LD('ws'); a.SUB('t8')
    a.MULI(4); a.ST('wb')                                                 # bump = 4 s (1 - s)
    a.MULI(225); a.SHR(8); a.ADDK(7864); a.CALL('LOG2'); a.SUBK(65536); a.ST('wa')
    a.LD('c64k'); a.SUB('wb'); a.MULI(3); a.SHR(4); neg('wo'); a.ADDK(LOG2_OP); a.ST('wo'); a.RET()
    # Flyby: one pass (closest at te = 0, x = te / 24 M): the GW phase sweeps one turn and stays
    # (the memory), amplitude 1 / (1 + x^2) + 0.35 S
    L('W_FLY')
    a.LD('te'); a.MULI(11); clamp(-8192, 8192); a.ST('wx'); a.ADDK(8192); a.MULI(4); a.CALL('SMOOTH')
    a.ST('wg'); a.MULK(22938); a.SHR(16); a.ST('t8')                     # 0.35 S (Q16)
    a.LD('wx'); a.SHR(1); a.ST('t9'); a.MUL('t9'); a.SHR(6); a.ADD('c64k'); a.CALL('LOG2'); a.SUBK(65536)
    a.ST('t9'); a.LDI(0); a.SUB('t9'); a.CALL('EXP2'); a.ADD('t8')                        # Q16
    a.CALL('LOG2'); a.SUBK(65536); a.ST('wa'); a.LDK(LOG2_OP - 4096); a.ST('wo'); a.RET()

    # ---- HOLE: hR (log2 radius, Q12 px), hc / hs, hn (1: opposite side), hmx (log2 mass) -> the selected
    # hole's screen circle and window; hon = 3 (Flyby): hx / hy from the straight passage instead
    L('HOLE')
    a.LD('hon'); a.SUBI(3); a.SKIP('NE'); a.JMP('hl_fly')
    a.LD('hR'); a.SUBK(12 * 4096); a.CALL('EXP2'); a.ST('hR')                   # Q4 px
    a.MUL('hc'); a.SHR(15); a.ST('hx'); a.LD('hR'); a.MUL('hs'); a.SHR(15); a.ST('hy'); a.JMP('hl_n')
    L('hl_fly'); a.LD('tn'); a.MULI(2); a.ST('hx'); a.LD('p'); a.MULI(-120); a.SHR(6); a.ADDK(2560); a.ST('hy')
    L('hl_n')
    a.LD('hn'); a.SKIP('NE'); a.JMP('hl_p'); a.LD('hx'); a.NEG(); a.ST('hx'); a.LD('hy'); a.NEG(); a.ST('hy')
    L('hl_p')
    # projection: den = y ca + F (Q4), sc = F / den, sx = x sc, sy = -y sa sc
    a.LD('hy'); a.MUL('ca'); a.SHR(14); a.ADDK(F_LINE * 16); a.CALL('LOG2'); a.ST('x')
    a.LDK(round((math.log2(F_LINE * 16) + 14 - 16) * Q12)); a.SUB('x'); a.ST('lsc'); a.CALL('EXP2'); a.ST('sc')
    a.LD('hx'); a.MUL('sc'); a.SHR(17); a.ADDK(1920); a.ST('hxh')                 # half-virtual
    a.LD('hy'); a.MUL('sa'); a.SHR(14); a.MUL('sc'); a.SHR(17); neg('x'); a.ADDK(864); a.OUT('HY'); a.ST('y')
    # radius (half-virtual): 2.6 x 9 x m x s_M x sc x 2, at least hrmin
    a.LD('lrk'); a.ADD('hmx'); a.ADD('lsc'); a.SUBK(14 * 4096); a.CALL('EXP2'); a.SUB('hrmin'); a.SKIP('GE')
    a.LDI(0); a.ADD('hrmin'); a.ST('x'); a.MUL('x'); a.ST('z')                          # z = R^2
    # ring index shift sh: 2^sh ~ R_h / 4 (+ 3 for stars); HS: sh, bit 4 on, bit 5 star
    a.IN('VX'); a.MUL('x'); a.CALL('LOG2'); a.SUBK(3 * 4096 - 2048); a.SHR(12); clamp(0, 7); a.ADD('hsk')
    a.ST('lsc'); a.ADD('hst'); a.OUT('HS')
    # the pixel DDA counts t = d^2 - R^2 in 2^-7 index units (index = t >> sh): its scale P2 = 2^(7 - sh);
    # the window's half-width w = sqrt(R^2 + 256 2^sh) + 2 (half-virtual): t >= 256 index units where it starts
    a.LDI(-9); a.SUB('lsc'); a.MUL('c4096'); a.CALL('EXP2'); a.ST('sc')                  # sc = P2
    a.LD('c32k'); a.DIV('sc'); a.ADD('z'); a.CALL('LOG2'); a.SHR(1); a.SUBK(65536); a.CALL('EXP2'); a.ADDI(2)
    a.ST('y')
    # window start (real px); dx there = y (half-virtual); the line routine's y^2 - R^2; the DDA's first step
    # (2 vx y + vx^2) P2 and its second difference 2 vx^2 P2
    a.IN('VX'); a.SUBI(3); a.MAX0(); a.MULK(480); a.ST('x0h')
    a.LD('hxh'); a.SUB('x0h'); a.SUB('y'); a.MAX0(); a.MUL('ivx'); a.SHR(16); a.ST('x'); a.OUT('HW')
    a.IN('VX'); a.MUL('x'); a.ADD('x0h'); a.SUB('hxh'); a.ADDK(4000); a.MAX0(); a.SUBK(4000); a.MINK(400)
    a.ST('y'); a.MUL('y'); a.SUB('z'); a.NEG(); a.MINK(131071); a.NEG(); a.OUT('HR')           # >= -131071
    a.IN('VX'); a.ST('z'); a.MUL('z'); a.ST('x'); a.MULI(2); a.MUL('sc'); a.OUT('HD')
    a.LD('z'); a.MULI(2); a.MUL('y'); a.ADD('x'); a.MUL('sc'); a.OUT('HE')
    a.RET()

    # ================================================================================== line routines
    # FRAME (requested at each zone): the new floor constants if the last run finished (lk_done), the line state
    # at line -2, two passes (lines -1, 0).  LINE (requested after each line's record is read): one pass.
    # They use only their own registers, no CALL, no NORM / RX / ADR; each ends with RRDY and RETI.
    stage = (('N16', 'lk_n16'), ('DEN0', 'lk_den0'), ('DDEN', 'lk_dden'), ('B0', 'lk_b0'), ('DB', 'lk_db'),
             ('OSX8', 'lk_osx8'), ('OSY8', 'lk_osy8'), ('BGK', 'lk_bgk'), ('HY0', 'lk_hy0'), ('HR0', 'lk_hr0'),
             ('HY1', 'lk_hy1'), ('HR1', 'lk_hr1'), ('OBY', 'lk_oby'))
    def E(op, slot):
        a.emit(op, REC[slot])

    L('FRAME')
    a.IN('SWP'); a.SKIP('NE'); a.JMP('fr_init')
    for slot, r in stage:
        a.emit('LD', OUT_SLOTS[slot]); a.ST(r)
    a.IN('VX'); a.ADDI(-4); a.SKIP('NE'); a.JMP('fr_sd'); a.LDK(-960); a.JMP('fr_k')
    L('fr_sd'); a.LDK(-720)
    L('fr_k'); a.ST('lk_kcx'); a.MULI(16); a.ST('lk_kcx16')
    a.IN('VX'); a.ST('lk_vx'); a.MULI(16); a.ST('lk_vx16')
    # the horizons' DDA scales P2 = (2 vx^2 P2) / (2 vx^2)
    a.LD('lk_vx'); a.MUL('lk_vx'); a.MULI(2); a.ST('lk_p21')
    a.emit('LD', OUT_SLOTS['HD0']); a.DIV('lk_p21'); a.ST('lk_p20')
    a.emit('LD', OUT_SLOTS['HD1']); a.DIV('lk_p21'); a.ST('lk_p21')
    # T's range tests: T >= 2^17 iff N >> 17 >= d (or the sky, d < 397); T >= 2^21 iff N >> 21 >= d; the far
    # form divides N >> 4
    a.LD('lk_n16'); a.SHR(17); a.ADDI(-396); a.MAX0(); a.ADDI(396); a.ST('lk_n16h')
    a.LD('lk_n16'); a.SHR(21); a.ST('lk_n16w')
    a.LD('lk_n16'); a.SHR(4); a.ST('lk_n16s')
    L('fr_init')
    a.LD('lk_den0'); a.ST('ln_den'); a.LD('lk_b0'); a.ST('ln_b')
    a.IN('VY'); a.MULI(-2); a.ST('ln_vq'); a.LDK(-1024); a.ST('ln_l16')
    a.LDI(2); a.ST('ln_np'); a.JMP('ln_top')
    L('LINE')
    a.LDI(1); a.ST('ln_np')
    L('ln_top')
    # (the record's own slots serve as scratch until each is written: the copy has read them all by now)
    a.LD('ln_den'); a.ADD('lk_dden'); a.ST('ln_den'); a.SHR(8); a.ST('ln_d')
    a.LD('ln_b'); a.ADD('lk_db'); a.ST('ln_b'); a.SHR(7); E('ST', 'Y')                    # B >> 7
    a.IN('VY'); a.ADD('ln_vq'); a.ST('ln_vq')
    a.LD('ln_l16'); a.ADDK(512); a.ST('ln_l16')
    # T = 16 N / (den >> 8): near (T < 2^17, exact) or far (T' = T >> 4, the products' constants x 16); T
    # saturates at 2^21 and in the sky (den >> 8 < 397). XG0 = -cx T (the grid's unoffset X at the first pixel;
    # the pixel side keeps bits 19 .. 0); X0 = XG0 - OSX 256; DXN = T vx / 2 (the X step per real pixel);
    # Y = (T (B >> 7)) >> 5 (Q20 cells, unoffset; the far form clamped to +-2^30)
    a.LD('lk_n16h'); a.SUB('ln_d'); a.SKIP('LT'); a.JMP('ln_far')
    a.LD('lk_n16'); a.DIV('ln_d'); a.ST('ln_tq')
    a.MUL('lk_kcx'); E('ST', 'XG0'); a.SUB('lk_osx8'); E('ST', 'X0'); E('ST', 'BS')
    a.LD('ln_tq'); a.MUL('lk_vx'); a.SHR(1); E('ST', 'DXN')
    a.LD('ln_tq'); E('MUL', 'Y'); a.SHR(5); a.JMP('ln_yd')
    L('ln_far')
    a.LD('ln_d'); a.ADDI(-397); a.SKIP('GE'); a.JMP('ln_sat')
    a.LD('lk_n16w'); a.SUB('ln_d'); a.SKIP('LT'); a.JMP('ln_sat')
    a.LD('lk_n16s'); a.DIV('ln_d'); a.JMP('ln_tf')
    L('ln_sat'); a.LDK(131071)
    L('ln_tf'); a.ST('ln_tq')
    a.MUL('lk_kcx16'); E('ST', 'XG0'); a.SUB('lk_osx8'); E('ST', 'X0'); E('ST', 'BS')
    a.LD('ln_tq'); a.MUL('lk_vx16'); a.SHR(1); E('ST', 'DXN')
    a.LD('ln_tq'); E('MUL', 'Y'); a.SHR(1); a.MINK(1 << 30); a.NEG(); a.MINK(1 << 30); a.NEG()
    L('ln_yd'); E('ST', 'Y')
    # dY = |Y - Y_prev| >> 2 (at most 2^22 - 1)
    a.SUB('ln_yp'); a.SKIP('GE'); a.NEG(); a.SHR(2); a.MINK(4194303); E('ST', 'DYR')
    E('LD', 'Y'); a.ST('ln_yp')
    # Y_rel = Y - OSY 256; the Background wave's start 4 (X0 + Y_rel) + BGK (mod 2^24); |Y_rel| >> 12, its
    # sign at bit 30
    a.SUB('lk_osy8'); E('ST', 'AYN'); E('ADD', 'BS'); E('ST', 'BS'); E('ADD', 'BS'); E('ST', 'BS'); E('ADD', 'BS')
    a.ADD('lk_bgk'); E('ST', 'BS')
    E('LD', 'AYN'); a.SKIP('LT'); a.JMP('ln_y0')
    a.NEG(); a.SHR(12); a.ADDK(1 << 30); a.JMP('ln_y1')
    L('ln_y0'); a.SHR(12)
    L('ln_y1'); E('ST', 'AYN')
    # the horizons' DDA start values: t0 = y^2 + min(dy^2, 131071) - R^2 at the window's first pixel, dy =
    # min(|vq >> 7 - hy|, 363) (half-virtual), x P2 (2^-7 index units), on while -2^18 <= t0 P2 < 2^18 (bits
    # 19, 18 equal); off: 2^18
    a.LD('ln_vq'); a.SHR(7); E('ST', 'FADE')                                  # (FADE: scratch until written)
    for k in (0, 1):
        sl = 'DYH%d' % k
        E('LD', 'FADE'); a.SUB('lk_hy%d' % k); a.SKIP('GE'); a.NEG(); a.MINK(363); E('ST', sl)
        E('MUL', sl); a.MINK(131071); a.ADD('lk_hr%d' % k); E('ST', sl)
        a.SUBK(131071); a.SKIP('LT'); a.JMP('ln_ho%d' % k)
        E('LD', sl); a.MUL('lk_p2%d' % k); E('ST', sl); a.SUBK(262144); a.SKIP('GE'); a.JMP('ln_hs%d' % k)
        L('ln_ho%d' % k); a.LDK(262144); E('ST', sl)
        L('ln_hs%d' % k)
    # the Osc blob: |y - OBY| x 128 (half-virtual; the camera takes bits 17 .. 8, the half distance)
    a.LD('ln_vq'); a.SUB('lk_oby'); a.SKIP('GE'); a.NEG(); E('ST', 'OAY')
    # the scope band (virtual rows 907 .. 1064, 16-row edges): bq 0 .. 4 (bits 2 .. 0), on (bit 3), the
    # graticule row 977 (bit 4), the line x 16 (bits 19 .. 5)
    a.LD('ln_vq'); a.SUBK(907 * 256); a.SKIP('GE'); a.JMP('ln_nb')
    a.LD('ln_vq'); a.SHR(8); a.ADDI(-907); E('ST', 'BAND'); a.LDI(1064 - 907); E('SUB', 'BAND'); E('MIN', 'BAND')
    a.MAX0(); a.MINK(16); a.SHR(2); a.ST('ln_bq')
    a.LDI(0); E('ST', 'FADE'); E('LD', 'BAND'); a.SKIP('GE'); a.JMP('ln_b1'); a.LDI(8); E('ST', 'FADE')
    L('ln_b1')
    a.LD('ln_bq'); a.SKIP('NE'); a.JMP('ln_b2')
    a.IN('VY'); a.SHR(1); a.ADD('ln_vq'); a.SUBK(977 * 256); a.SKIP('GE'); a.JMP('ln_b2'); a.ST('ln_t')
    a.IN('VY'); a.SUB('ln_t'); a.SKIP('GE'); a.JMP('ln_b2'); E('LD', 'FADE'); a.ADDI(16); E('ST', 'FADE')
    L('ln_b2')
    E('LD', 'FADE'); a.ADD('ln_bq'); a.ADD('ln_l16'); E('ST', 'BAND')
    # the fade: in the band (always near: no far fade there) 16 dimmed by the band's edge, 16 (8 - bq) / 8
    a.LD('ln_bq'); a.SKIP('NE'); a.JMP('ln_fd')
    a.LDI(16); a.SUB('ln_bq'); a.SUB('ln_bq'); a.JMP('ln_f1')
    L('ln_nb'); a.LD('ln_l16'); E('ST', 'BAND')
    # the far fade 0 .. 16 (linear over den >> 8 = 499 .. 1810)
    L('ln_fd'); a.LD('ln_d'); a.ADDI(-499); a.MAX0(); a.MULI(25); a.SHR(11); a.MINK(16)
    L('ln_f1'); E('ST', 'FADE')
    a.LD('ln_np'); a.ADDI(-1); a.ST('ln_np'); a.SKIP('EQ'); a.JMP('ln_top')
    a.OUT('RRDY'); a.RETI()

    # ================================================================================== per field
    L('main')
    for kn, g in (('K2', 'g2'), ('K3', 'g3'), ('K4', 'g4'), ('K5', 'g5'), ('K6', 'g6'), ('P12', 'gp')):
        a.IN(kn); a.MULI(64); a.SUB(g); a.SHR(3); a.ADD(g); a.ST(g)
    a.IN('MODE'); a.ST('mode')
    a.IN('VX'); a.ST('ivx'); a.LD('c64k'); a.DIV('ivx'); a.ST('ivx')                  # 65536 / VX
    a.IN('VY'); a.ST('ivy'); a.LD('c64k'); a.MULI(256); a.DIV('ivy'); a.ST('ivy')     # 2^24 / VY
    a.IN('NF'); a.ST('dt')
    a.IN('DT'); a.MUL('dt'); a.ST('dt')                                 # the time step x the fields of the last run
    a.MULI(9); a.SHR(6); a.ADD('tm'); a.SUBK(59520); a.SKIP('GE'); a.ADDK(59520); a.ST('tm')   # free M clock (Q4)
    a.LD('gp'); a.SHR(6); a.ST('p')
    # ---- stage: t_now (Q4 M)
    a.LD('mode'); a.SUBI(2); a.SKIP('NE'); a.JMP('st_free'); a.SUBI(5); a.SKIP('NE'); a.JMP('st_fly')
    a.LD('p'); a.SUBI(941); a.SKIP('GE'); a.JMP('st_insp')
    a.ST('x'); a.LD('p'); a.SUBI(1016); a.SKIP('GE'); a.JMP('st_rd')
    a.LD('dt'); a.MULI(9); a.SHR(6); a.ADD('lt'); a.ST('lt'); a.SUBI(2080); a.SKIP('GE'); a.JMP('st_l1')
    a.LDK(-2400); a.ST('lt')
    L('st_l1'); a.LD('lt'); a.ST('tn'); a.JMP('st_done')
    L('st_rd'); a.LDK(-2400); a.ST('lt'); a.LD('x'); a.MULI(27); a.ST('tn'); a.JMP('st_done')
    L('st_insp'); a.LDK(-2400); a.ST('lt')
    a.LDK(942); a.SUB('p'); a.MULI(37); a.ADDK(12288 - 49152); a.CALL('EXP2'); neg('x'); a.ST('tn')
    a.JMP('st_done')
    L('st_free'); a.LD('tm'); a.ST('tn'); a.JMP('st_done')
    L('st_fly'); a.LD('tm'); a.SUBK(5600); a.SKIP('GE'); a.JMP('st_f1'); a.SUBK(5600); a.SKIP('GE'); a.JMP('st_f2')
    a.JMP('st_fly')
    L('st_f1'); a.ADDK(5600 - 2800); a.ST('tn'); a.JMP('st_done')       # -175 .. +175 M every 10 s
    L('st_f2'); a.ADDK(2800); a.ST('tn')
    L('st_done')
    # ---- masses: lQ = log2 (m_heavy / m_light), 1 .. 10 (EMRI 22)
    a.LD('g2'); a.SHR(6); a.MULI(13); a.ST('lq')
    a.LD('mode'); a.SUBI(2); a.SKIP('EQ'); a.JMP('m1'); a.LDK(18265); a.ST('lq')
    L('m1')
    a.LD('lq'); a.CALL('EXP2'); a.ADD('c64k'); a.CALL('LOG2'); a.SUBK(65536); a.ST('l1q')
    a.LD('lq'); a.SUB('l1q'); a.ST('lm1'); a.ADD('lq'); a.ST('x'); a.LDI(0); a.SUB('l1q'); a.ST('lm2')
    a.ADD('lm1'); a.ST('leta'); a.CALL('EXP2'); a.ST('eta')
    # 0.5 log2 (m1^2 + m2^2) for the combined lens
    a.LD('lq'); a.MULI(2); a.CALL('EXP2'); a.ADD('c64k'); a.CALL('LOG2'); a.SUBK(65536); a.SUB('l1q')
    a.SUB('l1q'); a.SHR(1); a.ST('lmc')
    # ---- zoom: s_M = 1.8 plane px per M (EMRI 0.55 x)
    a.LDK(round(math.log2(1.8) * Q12)); a.ST('lsm')
    a.LD('mode'); a.SUBI(2); a.SKIP('EQ'); a.JMP('z1'); a.LDK(round(math.log2(1.8 * 0.55) * Q12)); a.ST('lsm')
    L('z1')
    # whirl count (EMRI) 1.5 .. 4 turns (Q8)
    a.LD('p'); a.MULI(640); a.SHR(10); a.ADDI(384); a.ST('wc')
    # ---- now
    a.LD('tn'); a.ST('te'); a.CALL('WAVE'); a.LD('wg'); a.ST('gnow'); a.LD('wa'); a.ST('lan')
    a.LD('wo'); a.ST('lon'); a.LD('wb'); a.ST('bnow')
    # Lab: a far source with a long wavelength (600 plane px): s_M = 600 Omega / pi
    a.LD('mode'); a.SUBI(4); a.SKIP('EQ'); a.JMP('z2'); a.LDK(round(math.log2(600) * Q12) - LOG2_PI)
    a.ADD('lon'); a.ST('lsm')
    L('z2')
    a.LDI(0); a.ST('post'); a.LD('tn'); a.SKIP('GE'); a.JMP('po1'); a.LD('mode'); a.SUBI(2); a.SKIP('NE')
    a.JMP('po1'); a.SUBI(5); a.SKIP('NE'); a.JMP('po1'); a.LDI(1); a.ST('post')
    a.LDK(round(math.log2(0.95) * Q12)); a.ST('lmc')
    L('po1')
    a.LD('lsm'); a.ADDK(LOG2_PI); a.SUB('lon'); a.ST('llam')             # log2 lambda_now (plane px)
    a.LD('lan'); a.CALL('EXP2'); a.MULK(29491); a.SHR(16); a.ADDK(36045); a.CALL('LOG2'); a.SUBK(65536)
    a.ST('csh')                                                            # log2 (0.55 + 0.45 A_now)
    a.LD('mode'); a.SUBI(2); a.SKIP('NE'); a.JMP('ef'); a.SUBI(5); a.SKIP('NE'); a.JMP('ef'); a.JMP('ef2')
    L('ef'); a.LDK(round(math.log2(0.35) * Q12)); a.ST('lan'); a.LDI(0); a.ST('csh')
    L('ef2')
    # Neutron stars after the merger: the debris reach (1.25 (60 + 3 t) px)
    a.LD('tn'); a.MAX0(); a.ST('x'); a.MULI(3); a.SHR(4); a.ADDI(60); a.MULI(5); a.SHR(2)
    a.CALL('LOG2'); a.ST('lrd')
    # running orbital phase (Q16 turns): Omega_now x 6071 per 60 Hz field (one turn a second at the peak)
    a.LD('lon'); a.ADDK(round(math.log2(6071) * Q12)); a.CALL('EXP2'); a.SHR(16); a.MUL('dt'); a.SHR(6)
    a.ADD('fr0'); a.ST('fr0')
    a.LD('mode'); a.SUBI(2); a.SKIP('NE'); a.JMP('gz'); a.SUBI(5); a.SKIP('NE'); a.JMP('gz')
    a.LD('fr0'); a.ADD('fr0'); a.SUB('gnow'); a.JMP('gs')
    L('gz'); a.LDI(0)
    L('gs'); a.ST('goff')
    # ---- view: tilt (Q16 turns) = 90 deg - K5 x 78 deg + a +-2.5 deg wobble (Lab: straight down)
    a.LD('tm'); a.MULI(5); a.CALL('SIN'); a.MULK(455); a.SHR(15); a.ST('x')
    a.LD('g5'); a.SHR(6); a.MULI(14); a.SUB('x'); a.ST('x'); a.LD('c16k'); a.SUB('x'); a.MIN('c16k'); a.ST('x')
    a.LD('mode'); a.SUBI(4); a.SKIP('EQ'); a.JMP('v1'); a.LD('c16k'); a.ST('x')
    L('v1')
    a.LD('x'); a.CALL('SIN'); a.SHR(1); a.ST('sa'); a.LD('x'); a.CALL('COS'); a.SHR(1); a.ADDI(1); a.ST('ca')
    a.LD('sa'); a.CALL('LOG2'); a.SUBK(14 * 4096); a.ST('lsa')
    # ---- pitch: log2 p = log2 160 - K3 x 3.74 octaves (Lab 150 px)
    a.LD('g3'); a.SHR(6); a.MULI(15); a.ST('x'); a.LDK(round(math.log2(160) * Q12)); a.SUB('x'); a.ST('lp')
    a.LD('mode'); a.SUBI(4); a.SKIP('EQ'); a.JMP('p1'); a.LDK(round(math.log2(150) * Q12)); a.ST('lp')
    L('p1')
    # ---- strain: log2 (22 strain), strain = K4 / 512
    a.LD('g4'); a.SHR(6); a.ADDI(1); a.CALL('LOG2'); a.ADDK(round((math.log2(22) - 9) * Q12)); a.ST('lstr')
    # ---- line engine
    a.LDK(round((math.log2(F_LINE) + 8) * Q12)); a.ADD('lsa'); a.SUB('lp'); a.CALL('EXP2'); a.OUT('N16')
    # den and B at line -2 (the line engine adds a step before each line: a priming pass for line -1, then 0)
    a.IN('VY'); a.MUL('ca'); a.SHR(10); a.OUT('DDEN'); a.ST('y')
    a.LD('ca'); a.MULK(-CY_V); a.ST('x'); a.LD('sa'); a.MULK(F_LINE); a.ADD('x'); a.SHR(2); a.SUB('y'); a.SUB('y')
    a.OUT('DEN0')
    a.IN('VY'); a.CALL('LOG2'); a.SUBK(12 * 4096); a.SUB('lsa'); a.CALL('EXP2'); neg('x'); a.OUT('DB'); a.ST('y')
    a.LDK(round((math.log2(CY_V) - 4) * Q12)); a.SUB('lsa'); a.CALL('EXP2'); a.SUB('y'); a.SUB('y'); a.OUT('B0')
    a.LD('lp'); a.SHR(1); a.SUBK(24576); a.OUT('ROFF')
    # CSL carries the slant index's +32 (x 512): si = clip((L_X + CSL) >> 9, 0, 63)
    a.LD('ca'); a.CALL('LOG2'); a.ADD('lp'); a.SUB('lsa'); a.SUBK(round((14 + math.log2(F_LINE) + 8) * Q12) - 16384)
    a.OUT('CSL')
    # ---- holes (plane px Q4 -> screen half-virtual): separation = Omega^-2/3 x 7 x s_M
    a.LD('lon'); a.MULK(-2731); a.SHR(12); a.ADD('lsm'); a.ADDK(round(math.log2(7) * Q12)); a.ST('lsep')
    a.LD('fr0'); a.CALL('COS'); a.ST('hc'); a.LD('fr0'); a.CALL('SIN'); a.ST('hs')
    a.LDI(2); a.ST('hon'); a.LDI(1); a.ST('hng'); a.LDI(20); a.ST('hrmin')
    a.LD('lm1'); a.ST('hm1'); a.LD('lm2'); a.ST('hm2')
    a.LD('lsep'); a.ADD('lm2'); a.ST('hr1'); a.LD('lsep'); a.ADD('lm1'); a.ST('hr2')
    a.LD('mode'); a.SUBI(2); a.SKIP('NE'); a.JMP('ho_emri'); a.SUBI(1); a.SKIP('NE'); a.JMP('ho_tri')
    a.SUBI(1); a.SKIP('NE'); a.JMP('ho_lab'); a.SUBI(3); a.SKIP('NE'); a.JMP('ho_fly')
    a.LD('post'); a.SKIP('NE'); a.JMP('ho_go')
    a.LDI(1); a.ST('hon'); a.LDK(-30000); a.ST('hr1'); a.LDK(round(math.log2(0.95) * Q12)); a.ST('hm1')
    a.JMP('ho_go')
    L('ho_emri')                                                        # big hole + the small body
    a.LD('bnow'); a.MULI(-333); a.SHR(16); a.ADDK(416); a.CALL('LOG2'); a.ST('hr2')
    a.LD('gnow'); a.SHR(1); a.ST('x'); a.CALL('COS'); a.ST('hc'); a.LD('x'); a.CALL('SIN'); a.ST('hs')
    a.LDI(32); a.ST('hrmin'); a.JMP('ho_one')
    L('ho_tri')                                                         # third body + the inner pair as one
    a.LDK(round(math.log2(260) * Q12)); a.ST('hr2')
    a.LD('tm'); a.MULI(3); a.ST('x'); a.CALL('COS'); a.ST('hc'); a.LD('x'); a.CALL('SIN'); a.ST('hs')
    L('ho_one'); a.LDK(-30000); a.ST('hr1'); a.LDI(0); a.ST('hm1'); a.ST('hng'); a.LDI(0); a.SUB('c64k')
    a.ST('hm2'); a.JMP('ho_go')
    L('ho_lab'); a.LDI(0); a.ST('hon'); a.JMP('ho_go')
    L('ho_fly'); a.LDI(3); a.ST('hon')                                  # two holes passing on straight lines
    L('ho_go')
    a.LDK(round(math.log2(2.6 * 9 * 2) * Q12)); a.ADD('lsm'); a.ST('lrk'); a.LDI(16); a.ST('hst'); a.LDI(0); a.ST('hsk')
    a.LD('mode'); a.SUBI(1); a.SKIP('EQ'); a.JMP('ho_h1'); a.LD('lrk'); a.SUBK(round(-math.log2(0.55) * Q12))
    a.ST('lrk'); a.LDI(16 + 32); a.ST('hst'); a.LDI(3); a.ST('hsk')
    L('ho_h1')
    a.LDI(0); a.OUT('HSEL'); a.LD('hon'); a.SKIP('NE'); a.JMP('ho_x1')
    a.LD('hr1'); a.ST('hR'); a.LD('hm1'); a.ST('hmx'); a.LDI(0); a.ST('hn'); a.CALL('HOLE')
    a.LDI(1); a.OUT('HSEL'); a.LD('hon'); a.SUBI(2); a.SKIP('GE'); a.JMP('ho_x2')
    a.LD('hr2'); a.ST('hR'); a.LD('hm2'); a.ST('hmx'); a.LD('hng'); a.ST('hn'); a.CALL('HOLE'); a.JMP('ho_x3')
    L('ho_x1'); a.LDI(0); a.OUT('HS'); a.LDI(1); a.OUT('HSEL')
    L('ho_x2'); a.LDI(0); a.OUT('HS')
    L('ho_x3')
    # flags: bit 0 lens, 1 rings forced (Lab), 2 background wave, 3 kilonova glow
    a.LD('mode'); a.SUBI(1); a.SKIP('NE'); a.JMP('fl_ns'); a.SUBI(3); a.SKIP('NE'); a.JMP('fl_lab')
    a.SUBI(1); a.SKIP('NE'); a.JMP('fl_bg'); a.LDI(1); a.JMP('fl_o')
    L('fl_ns'); a.LDI(8); a.JMP('fl_o')
    L('fl_lab'); a.LDI(2); a.JMP('fl_o')
    L('fl_bg'); a.LDI(5)
    L('fl_o'); a.OUT('FLG')
    a.LD('g6'); a.SHR(6); a.MULI(8); a.OUT('CAMK')
    # background wave: its phase at the system centre, x 256 (the line routine adds 4 (X0 + Y))
    a.LD('tm'); a.MULK(10240); a.OUT('BGK')
    # origin offset (cells, Q12): Triple = the pair's place, Lab = a far source
    a.LD('lp'); neg('x'); a.CALL('EXP2'); a.ST('ip')                    # 1 / p (Q16)
    a.LD('mode'); a.SUBI(3); a.SKIP('NE'); a.JMP('os_tri'); a.SUBI(1); a.SKIP('NE'); a.JMP('os_lab')
    a.LDI(0); a.ST('x'); a.ST('y'); a.JMP('os_o')
    L('os_tri'); a.LD('hx'); a.MUL('ip'); a.SHR(8); a.ST('x'); a.LD('hy'); a.MUL('ip'); a.SHR(8); a.ST('y')
    a.JMP('os_o')
    L('os_lab'); a.LDK(-1500 * 16); a.MUL('ip'); a.SHR(8); a.ST('x'); a.LDK(-500 * 16); a.MUL('ip')
    a.SHR(8); a.ST('y')
    L('os_o'); a.LD('x'); a.MULI(256); a.OUT('OSX8'); a.LD('y'); a.MULI(256); a.OUT('OSY8')
    # the Osc blob (half-virtual centre): OBX = x0h - x (the line's first pixel relative to it; x0h 480 at SD),
    # OBY = 128 y (the line routine puts |y_line - y| x 128 in the record)
    a.IN('VX'); a.SUBI(3); a.MAX0(); a.MULK(480); a.ST('y')
    a.LD('tm'); a.MULI(2); a.CALL('SIN'); a.MULK(1400); a.SHR(15); a.ADDK(1920); a.ST('x'); a.LD('y'); a.SUB('x')
    a.OUT('OBX')
    a.LD('tm'); a.MULI(3); a.CALL('SIN'); a.MULK(700); a.SHR(15); a.ADDK(1100); a.MULI(128); a.OUT('OBY')

    # ================================================================================== scope
    # (first: a single bank, written before the band is drawn) W / 8 + 2 entries, one per 8 px: the waveform over the last 612 M (zoom: EMRI 1 / 0.55), oldest left
    a.IN('W'); a.SHR(3); a.ADDI(2); a.ST('ns')
    a.LDK(round(math.log2(C_RS * 8 * 16) * Q12)); a.ST('x'); a.IN('W'); a.SUBI(1); a.CALL('LOG2')
    neg('y'); a.ADD('x'); a.SUBK(16 * 4096); a.ST('x')
    a.LD('mode'); a.SUBI(2); a.SKIP('EQ'); a.JMP('sc1'); a.LD('x'); a.ADDK(round(-math.log2(0.55) * Q12))
    a.ST('x')
    L('sc1'); a.LD('x'); a.CALL('EXP2'); a.ST('dte')                    # Q8 M per entry
    a.LD('mode'); a.SUBI(2); a.SKIP('EQ'); a.JMP('sc2'); a.LDK(round(C_RS / 0.55 * 16)); a.JMP('sc3')
    L('sc2'); a.LDK(C_RS * 16)
    L('sc3'); neg('x'); a.ST('x'); a.LD('tn'); a.MULI(16); a.ADD('x'); a.ST('tq')   # Q8 M
    a.LDI(0); a.ST('j')
    L('sl')
    a.LD('tq'); a.SHR(4); a.ST('te'); a.CALL('WAVE')
    a.LD('wg'); a.ADD('goff'); a.CALL('COS'); a.ST('x'); a.LD('wa'); a.CALL('EXP2'); a.SHR(2); a.MUL('x')
    a.ST('t6'); a.LD('t6')                                   # (interrupt points: the line routine may run here)
    a.SHR(15); a.MULI(864); a.SHR(14); a.ST('t6'); a.LD('t6')
    # y (1/8 line) in bits 13 .. 0; the slope class of the segment from the last sample (bits 15 .. 14): the
    # pixel side scales the trace's vertical distance by 1, 1/2, 1/4, 1/8 for |dy| < 77, < 179, < 384 (1/8 line
    # per 8 px: slopes 1.2, 2.8, 6)
    neg('x'); a.ADDK(977 * 16); a.MUL('ivy'); a.SHR(17); a.ST('t6')
    a.SUB('yp'); a.SKIP('GE'); a.NEG()
    a.SUBI(77); a.SKIP('LT'); a.JMP('sc_c1'); a.LDI(0); a.JMP('sc_cw')
    L('sc_c1'); a.SUBI(102); a.SKIP('LT'); a.JMP('sc_c2'); a.LD('c16k'); a.JMP('sc_cw')
    L('sc_c2'); a.SUBI(205); a.SKIP('LT'); a.JMP('sc_c3'); a.LD('c32k'); a.JMP('sc_cw')
    L('sc_c3'); a.LD('c32k'); a.ADD('c16k')
    L('sc_cw'); a.ADD('t6'); a.OUT('SC'); a.LD('t6'); a.ST('yp')
    a.LD('tq'); a.ADD('dte'); a.ST('tq')
    a.LD('j'); a.ADDI(1); a.ST('j'); a.SUB('ns'); a.SKIP('GE'); a.JMP('sl')
    # ================================================================================== radius table
    # entry k at r = 2^(4 + k / 16) plane px, with dG = G[k-1] - G[k] (the pixel reads entry k + 1 and
    # interpolates back); the k = 0 entry's dG is that of the field's previous last entry (unused)
    a.LDI(0); a.ST('k')
    L('tl')
    a.LD('k'); a.MULI(256); a.ADD('c16k'); a.ST('lr'); a.SUB('lsm'); a.SUBK(12 * 4096); a.CALL('EXP2')
    a.ST('x'); a.LD('tn'); a.SUB('x'); a.ST('te'); a.CALL('WAVE')
    a.LD('wg'); a.ADD('goff'); a.ST('g')
    # -log2 near (Q12) at rho = r / lambda_now
    a.LD('lr'); a.SUB('llam'); a.ADDK(24576); a.SHR(2); clamp(0, 20 * 512 - 1); a.ADDK(FT_NEAR * 512)
    a.OUT('RX'); a.IN('RI'); a.ST('lnr')
    a.LD('mode'); a.SUBI(4); a.SKIP('NE'); a.JMP('tl_lab')
    a.LD('post'); a.SKIP('EQ'); a.JMP('tl_post')
    a.LD('wa'); a.SUB('lan'); a.MINK(2779); a.MULK(2458); a.SHR(12)
    a.ADD('csh'); a.JMP('tl_sh')
    L('tl_post'); a.LD('wa'); a.MULK(1843); a.SHR(12)
    L('tl_sh'); a.SUB('lnr'); a.ST('lsh')
    a.LD('mode'); a.SUBI(6); a.SKIP('EQ'); a.JMP('tl_env')                # Precessing: a beat in time
    a.LD('te'); a.MULI(14); a.CALL('COS'); a.MULK(29491); a.SHR(15); a.ADDK(36045); a.CALL('LOG2')
    a.SUBK(65536); a.ADD('lsh'); a.ST('lsh')
    L('tl_env')
    a.LD('k'); a.MULI(64); a.ADDK(FT_ENV * 512); a.OUT('RX'); a.IN('RI'); a.ST('lev'); a.JMP('tl_h')
    L('tl_lab'); a.LD('csh'); a.SUBK(1000); a.ST('lsh'); a.LDI(0); a.ST('lev'); a.ST('lnr')
    L('tl_h')
    a.LD('lsh'); a.SUB('lev'); a.ADDK(LOG2_57 - 16 * 4096); a.CALL('EXP2'); a.SUBI(127); a.SKIP('LT')
    a.LDI(0); a.ADDI(127); a.ST('h7')
    a.LD('lsh'); a.ADD('lstr'); a.SUB('lp'); a.SHR(8); a.ADDI(88); clamp(0, 127); a.ST('lp7')
    a.LD('wo'); a.ADDK(26138); a.MAX0(); a.MULI(7); a.ADDK(8192); a.SHR(14); a.MINK(7); a.ST('f3')
    # (the flux glow, the merger flash and the kilonova's glow are cut: no light field in the table word)
    # Neutron stars after the merger: the debris spiral (phase linear in log r) inside the kilonova's reach
    a.LD('mode'); a.SUBI(1); a.SKIP('EQ'); a.JMP('tl_w'); a.LD('post'); a.SKIP('NE'); a.JMP('tl_w')
    a.LD('lr'); a.SUB('lrd'); a.SKIP('LT'); a.JMP('tl_w')
    a.LD('lr'); a.SUBK(21800); a.MULI(-8); a.ADD('fr0'); a.ADD('fr0'); a.ST('g'); a.LDI(0); a.ST('lp7')
    a.LDI(7); a.ST('f3')
    a.LD('lr'); a.SUBK(round(math.log2(18) * Q12)); a.MULI(5); a.SHR(4); clamp(0, 2047)   # rise 18 .. 55
    a.ST('y'); a.LD('lrd'); a.SUB('lr'); a.MULI(7); a.SHR(4); clamp(0, 2047); a.MUL('y'); a.SHR(15); a.ST('h7')
    L('tl_w')
    a.LD('pg'); a.SUB('g'); a.SHR(4); clamp(0, 16383); a.OUT('TD'); a.LD('g'); a.ST('pg'); a.OUT('TG')
    a.LD('h7'); a.OUT('TH'); a.LD('lp7'); a.OUT('TL'); a.LD('f3'); a.OUT('TF'); a.OUT('TW')
    a.LD('k'); a.ADDI(1); a.ST('k'); a.SUBI(128); a.SKIP('GE'); a.JMP('tl')

    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# =================================================================================================================
# emulator: chirp.vhd's engine, step for step
# =================================================================================================================
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


class Overflow(Exception):
    pass


def emulate(inp, rf=None, check=True, max_instr=400000, pc0=0, trace=None):
    """inp: dict over INS names (16-bit unsigned values). rf: the register file (list of 256, updated in place;
    None = power-up). pc0: the start address (a line routine runs until its RETI). trace: a list that gets
    (clocks, pc, stack depth) at every interruptible instruction. Returns (outs: dict name -> last value,
    table: list of 128 x 48-bit words, scope: list, rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = pc0; stack = []; cnt = 0; adr = 0; hsel = 0
    outs = {}
    tw = {}
    table, scope = [], []
    clocks = 1
    inv_o = {v: k for k, v in OUTS.items()}
    inv_i = {v: k for k, v in INS.items()}
    for _ in range(max_instr):
        w = UCODE[pc]; op = w >> 12; arg = w & 0xFFF
        npc = pc + 1
        if trace is not None and (op in (0, 4, 9) or (op == 15 and arg >> 8 == 1)):
            trace.append((clocks, pc, len(stack)))
        clocks += 3
        if op in (0, 1, 2, 3):
            b = _sx(rf[arg & 255], 32)
        elif op in (4, 5, 6, 7):
            b = _sx(arg, 12)
        if op in (0, 4):
            acc = b
        elif op in (1, 5):
            acc = _sx(acc + b, 37)
        elif op == 2:
            acc = _sx(acc - b, 37)
        elif op == 6:
            d = rf[arg & 255] & 0x1FFFF
            if check and not (acc >= 0 and 0 < d and (acc >> 17) < d):
                raise Overflow("DIV at pc %d: %d / %d" % (pc, acc, d))
            a_ = acc
            for _ in range(17):
                t_ = a_ - (d << 16)
                a_ = ((t_ << 1) | 1) if t_ >= 0 else (a_ << 1)
            acc = a_ & 0x1FFFF
            clocks += 33
        elif op in (3, 7):
            if check and not (-131072 <= acc < 131072 and -131072 <= b < 131072):
                raise Overflow("MUL operands at pc %d: %d x %d" % (pc, acc, b))
            acc = _sx(acc, 18) * _sx(b, 18)
            clocks += 17
        elif op == 8:
            if check and not (-2 ** 31 <= acc < 2 ** 31) and (arg & 255) not in WRAP_OK:
                raise Overflow("ST at pc %d: %d" % (pc, acc))
            rf[arg & 255] = acc & 0xFFFFFFFF
        elif op == 9:
            n = arg & 31
            if inv_i[n] == 'ROM':
                acc = FT[adr]
            elif inv_i[n] == 'CNT':
                acc = cnt + 16
            elif inv_i[n] == 'RI':
                acc = ri
                clocks += max(0, rx_ready - clocks)
            else:
                acc = inp[inv_i[n]] & 0xFFFF
        elif op == 10:
            nm = inv_o[arg & 63]
            if nm == 'ADR':
                adr = acc & 255
            elif nm == 'RX':
                ia, fr = (acc >> 9) & 255, acc & 511
                t0, t1 = FT[ia], FT[(ia + 1) & 255]
                ri = t0 + (((t1 - t0) * fr) >> 9)
                rx_ready = clocks + 14
            elif nm == 'TW':
                tw['TW'] = acc
                table.append(((tw['TG'] >> 7) & 511) << 23 | ((tw['TD'] >> 6) & 255) << 15 | ((tw['TH'] >> 2) & 31) << 10
                             | (tw['TL'] & 127) << 3 | (tw['TF'] & 7))
            elif nm == 'SC':
                scope.append(acc & 0xFFFF)
            elif nm == 'RRDY':
                outs['RRDY'] = outs.get('RRDY', 0) + 1
            elif nm in ('TG', 'TD', 'TH', 'TL', 'TF'):
                tw[nm] = acc
            elif nm == 'HSEL':
                hsel = acc & 1
            elif nm in ('HW', 'HD', 'HE', 'HY', 'HR', 'HS'):
                outs[nm + str(hsel)] = acc
            outs[nm] = acc
        elif op == 11:
            b = _sx(rf[arg & 255], 32)
            if acc >= b:
                acc = b
            clocks += 2
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else (acc == 0)
            if arg & 8:
                t = not t
            if t:
                npc = pc + 2
        elif op == 13:
            npc = arg & 4095
        elif op == 14:
            stack.append(pc + 1)
            assert len(stack) <= 2, "call stack overflow at %d (an interrupt needs the third entry)" % pc
            npc = arg & 4095
        else:
            sub = arg >> 8
            if sub == 0:
                npc = stack.pop()
            elif sub == 6:
                break
            elif sub == 1:
                break
            elif sub == 3:
                acc = max(acc, 0)
            elif sub == 4:
                acc = _sx(-acc, 37)
            elif sub == 5:
                acc >>= (arg & 31)
                clocks += (arg & 31) - 1
            else:
                cnt = 0
                assert acc > 0, "NORM of %d at pc %d" % (acc, pc)
                while acc >= 65536:
                    acc >>= 1; cnt += 1; clocks += 1
                while acc < 32768:
                    acc <<= 1; cnt -= 1; clocks += 1
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return outs, table, scope, rf, clocks


PC_LINE = _ASM.labels['LINE']
WRAP_OK = {REC['BS']}      # phases mod 2^24: their 32-bit wrap is harmless
PC_FRAME = _ASM.labels['FRAME']


def line_records(inp, rf, lines, check=True):
    """run FRAME (on rf, in place) then LINE for lines 1 .. lines - 1; returns the records [line 0 ..] (dicts
    over REC names, 32-bit values as stored) and the clocks of each routine run"""
    recs, clks = [], []
    for i in range(lines):
        _, _, _, _, c = emulate(inp, rf, check, 100000, PC_FRAME if i == 0 else PC_LINE)
        recs.append({k: rf[a] for k, a in REC.items()})
        clks.append(c)
    return recs, clks


def timing_check(inp, timing, fields=4, check=True):
    """run the field program with the hardware's line interrupts: a frame request at each zone, a line request
    one line after each record is read (le_c 58; read at le_c 48 of the next line). Returns (fields per run,
    worst slack in clocks before a record is read, max stack depth)."""
    vx, vy, w, dt, H, il = TIMING[timing]
    lclk = {0: 858, 4: 858, 8: 864, 12: 864, 5: 1650, 6: 1650, 14: 1650}.get(timing, 2200)
    if timing in (1, 2, 10):
        lclk = 2200 if timing != 1 else 2640
    nl = int(round(lclk * ({0: 262.5, 4: 525, 8: 312.5, 12: 625, 5: 750, 6: 750, 14: 750, 1: 562.5, 2: 562.5,
                            10: 562.5}.get(timing, 1125))))
    act0 = nl - lclk * H - lclk * 8            # the first active line's start (vblank first)
    tr = []
    o, tab, sc, rf, c = emulate(inp, None, check, trace=tr)
    run = c
    # the line routine's length (worst over a field)
    rf2 = list(RF_INIT)
    for nm, slot in OUT_SLOTS.items():
        if nm in o:
            rf2[slot] = o[nm] & 0xFFFFFFFF
    _, clks = line_records(inp, rf2, H, check)
    lmax = max(clks[1:]); fmax = clks[0]
    # gaps between interruptible instructions in the field program
    gaps = [b[0] - a[0] for a, b in zip(tr, tr[1:])]
    gmax = max(gaps) if gaps else 0
    depth = max(t[2] for t in tr)
    # each line: the request comes ~ (lclk - 10) clocks before the next read; the routine starts within gmax
    slack = (lclk - 10) - gmax - lmax
    # the field program's share of the engine during the active picture
    busy = sum(clks[1:]) + fmax
    per = nl - busy
    fields = (run + fmax + per - 1) // per
    return dict(run=run, line=lmax, frame=fmax, gap=gmax, slack=slack, depth=depth, fields_per_run=fields)


TIMING = {   # timing ID -> (VX, VY, W, DT, H lines per field, interlaced)
    0: (4, 1138, 720, 64, 240, 1), 4: (4, 576, 720, 64, 480, 0), 8: (4, 960, 720, 77, 288, 1),
    12: (4, 480, 720, 77, 576, 0), 5: (3, 384, 1280, 77, 720, 0), 6: (3, 384, 1280, 64, 720, 0),
    14: (3, 384, 1280, 64, 720, 0), 1: (2, 512, 1920, 77, 540, 1), 2: (2, 512, 1920, 64, 540, 1),
    10: (2, 512, 1920, 64, 540, 1), 3: (2, 256, 1920, 160, 1080, 0), 7: (2, 256, 1920, 128, 1080, 0),
    9: (2, 256, 1920, 160, 1080, 0), 11: (2, 256, 1920, 154, 1080, 0), 13: (2, 256, 1920, 128, 1080, 0),
    15: (2, 256, 1920, 64, 1080, 0)}


def inputs(knobs, timing=15, mode=0, sw=0):
    vx, vy, w, dt, _, _ = TIMING[timing]
    d = dict(knobs)
    d.update(MODE=mode, SW=sw, DT=dt, W=w, VX=vx, VY=vy, SWP=1, NF=1)
    return d


def vhd_table(name, depth, width, vals):
    hexw = (width + 3) // 4
    mask = (1 << width) - 1
    lines = ["    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (name.lower(), depth - 1, width - 1),
             "    constant %s : t_%s := (" % (name, name.lower())]
    if width % 4 == 0:
        items = ['x"%0*X"' % (hexw, v & mask) for v in vals]
    else:
        items = ['"%s"' % format(v & mask, "0%db" % width) for v in vals]
    per = 16 if width % 4 == 0 else 8
    for i in range(0, len(items), per):
        lines.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def rf_image():
    """the register file at configuration: the program's registers, and the output slots holding a default
    HD run's outputs (so the first field after load already has a floor)"""
    rf = list(RF_INIT)
    o, _, _, _, _ = emulate(inputs(dict(K1=0, K2=0, K3=588, K4=512, K5=708, K6=1023, P12=512), 15, 0, 0b01100),
                            list(RF_INIT))
    for nm, slot in OUT_SLOTS.items():
        if nm in o:
            rf[slot] = o[nm] & 0xFFFFFFFF
    return rf


def main():
    assert len(UCODE) <= 1536, len(UCODE)
    uc = UCODE + [0xF100] * (1536 - len(UCODE))
    c8 = lut_col8()
    parts = ["-- Copyright (C) 2026 czartroniks", "-- SPDX-License-Identifier: GPL-3.0-only",
             "-- Generated by chirp.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package chirp_pkg is",
             vhd_table("C_LOG2T", 256, 12, rom_log2t()),
             vhd_table("C_LS", 16, 5, rom_ls()),
             vhd_table("C_GT", 256, 32, [(g << 21) | (gs << 16) | (t << 5) | ts for g, gs, t, ts in rom_gt()]),
             vhd_table("C_PSI", 256, 16, rom_psi()),
             vhd_table("C_AA", 1024, 4, rom_aa()),
             vhd_table("C_MEAN", 16, 4, lut_mean()),
             vhd_table("C_PALT", 512, 24, rom_pal()),
             vhd_table("C_LK", 16, 5, lut_lk()),
             vhd_table("C_EXPM", 16, 7, lut_expm()[::4]),
             vhd_table("C_SLANT", 64, 5, lut_slant()),
             vhd_table("C_RING", 32, 8, lut_ring32()),
             vhd_table("C_STAR", 32, 4, lut_star32()),
             vhd_table("C_HCOL8", 2, 24, c8[3]),
             vhd_table("C_BENV", 32, 12, lut_benv()),
             vhd_table("C_TRACEW", 64, 4, lut_tracew()),
             vhd_table("C_LINE8", 2, 24, c8[0]),
             vhd_table("C_SCOL8", 2, 24, c8[1]),
             vhd_table("C_ZERO8", 2, 24, c8[2]),
             vhd_table("C_FT", 256, 16, FT),
             vhd_table("C_UC0", 1024, 16, uc[:1024]),
             vhd_table("C_UC1", 512, 16, uc[1024:]),
             "    constant C_PC_LINE  : natural := %d;" % PC_LINE,
             "    constant C_PC_FRAME : natural := %d;" % PC_FRAME,
             vhd_table("C_RFI", 256, 32, rf_image()),
             "end package chirp_pkg;", ""]
    with open(os.path.join(HERE, "chirp_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
