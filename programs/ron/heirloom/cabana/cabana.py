#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CABANA v0.3.0 - build hook.  Writes cabana_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  imodel.py (.heirloom_work/rb_cabana) imports the same numbers, tables and field program.

Fitted to the photo WIN_20220311_00_56_10 (1600 x 1200 = the centre 1440 x 1080 of the virtual 1920 x 1080 canvas,
canvas x = 240 + 0.9 photo x; see .heirloom_work/rb_cabana/notes.md).

  stripes  ONE cyan / orange oscillator in tiers.  Comb tier above the first seam: straight teeth (period 72.6 px)
           under an arch envelope with soft tips.  Below each seam the phase restarts and fans:
             phi = smax(phiL, phiR, w = 1.2 cycles),  phiL = (x - xL) fL (1 - kL E),  phiR = (x - xR - sR E) fR
             E(d) = gP (0.6288 d + 57.13 (1 - (1 - min(d, 120) / 120)^2)) + S-curve (P12 above 50 %)
           (two-oscillator smooth max, rms 6.1 px against 30 traced drape stripes, 11.7 px on the lower tier)
  wash     max of three soft fields (a rounded-rect frame ring, a rounded-rect block with a cyan lean, a wavy
           haze band at the top) x the S10 Wash gain (v0.3.0: Photo = the old K4 knob at 512, Rings = at 1023),
           through a lerped 16-level pastel palette (eighths)
  camera   geometry only (v0.2.0): a smooth copy of the picture (8-px cells, 16-line and 2 x 32-px poles, read
           ahead) warps the x-driven elements (slew-limited column skip / repeat), holds each comb tooth's height
           and swells the orange fraction; no tone
  pillar   a black-to-grey ramp with a per-line bulging edge
  seams    dotted lines, 5 rows

Package contents:
  integer constants C_CB_*
  C_CB_EXP2    256 x 16  round(32768 * 2^(i/256))
  C_CB_KNEE    256 x 16  smooth-max knee of the stripe phases: (w - |d|)^2 / 4w in Q10 cycles, |d| = (i + .5) / 128
  C_CB_COMB    512 x 16  comb tip table, index s7 * 256 + clamp(t + 8, 0, 255) (t = px below the tooth tip):
                         hw8 | alpha_orange << 8 | glow << 12
  C_CB_BOB     256 x 8   round(127 sin(2 pi i / 256)), signed
  C_CB_PROFF   512 x 8   frame ring level (eighths) over rho (Q7)
  C_CB_PROFB   512 x 8   block level (eighths) over rho (Q7)
  C_CB_PAL     256 x 32  wash palette (candy * 128 + level * 8 + eighth): Y | U << 10 | V << 20 (hardware u = Cr)
  C_CB_INK     128 x 32  inks (candy * 64 + ink * 8 + glow): cyan, orange, teal, red, seam white, seam dark
                         (candy = K5 Palette step 1 since v0.3.0; it was the S10 switch)
  C_KPAL       512 x 16  K5 Palette steps 2..9 (v0.3.0, uniform Heirloom controls): the shared kpal_snippet,
                         post13 = True (cabana scales luma 13/16 after the palette stage)
  C_CB_UC      256 x 57  field program, then the line program from C_CB_LPC;  C_CB_RF0 256 x 16 the register file
"""
import os
import math

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ palettes (RGB)
WASH = [(244, 192, 236), (245, 214, 145), (243, 239, 80), (231, 250, 32), (152, 253, 0), (40, 254, 4),
        (3, 254, 114), (20, 245, 253), (225, 250, 250), (200, 235, 252), (190, 212, 252), (200, 200, 250),
        (215, 195, 248), (228, 192, 245), (238, 192, 240), (242, 192, 238)]
CANDY = [(190, 245, 215), (225, 248, 190), (250, 245, 150), (252, 232, 110), (252, 210, 90), (250, 185, 120),
         (248, 165, 160), (240, 175, 215), (250, 250, 250), (215, 245, 240), (170, 238, 225), (150, 235, 205),
         (165, 240, 200), (175, 243, 205), (182, 244, 210), (186, 245, 212)]
# inks: (base, dark partner); shades 8 base, 9..15 base -> white (the glow); 0..7 (dark partner) were the v0.1.0
# camera tone's and are gone
INKS = [((23, 242, 252), (8, 70, 120)), ((251, 153, 24), (110, 40, 8)), ((20, 200, 215), (5, 70, 90)),
        ((200, 40, 60), (80, 10, 20)), ((250, 250, 240), (150, 150, 140)), ((70, 60, 80), (20, 15, 25)),
        ((0, 0, 0), (0, 0, 0)), ((0, 0, 0), (0, 0, 0))]
CANDY_INKS = [((250, 250, 250), (120, 110, 170)), ((232, 40, 170), (90, 10, 70)), ((150, 60, 220), (50, 20, 90)),
              ((235, 30, 60), (90, 10, 20)), ((255, 255, 250), (150, 150, 140)), ((90, 70, 100), (25, 15, 30)),
              ((0, 0, 0), (0, 0, 0)), ((0, 0, 0), (0, 0, 0))]

# ------------------------------------------------------------------ geometry (canvas px; see notes.md)
W_KNEE = 1.2          # stripe smooth-max knee (cycles)
COMB_DUTY = 115       # 0.45 x 256: orange fraction of the comb
COMB_CC = 185         # cyan centre (fr8)
COMB_HW = 71          # cyan half-width at full length (fr8)
TIP_R = 22.0          # round tip: half-width = sqrt(t / 22)
TIP_P = 120.0         # pennant: linear over 120 px
FADE_O = 45.0         # orange fades in over 45 px below the tips
GLOW = 40.0           # cyan tips glow white over 40 px

CONST = dict(
    SEAMH=5,          # seam rows (virtual lines)
    TAU2=120,         # E ease length (px)
    YPT=130, YPB=960,  # pillar bulge: top below YPT, bottom below YPB
    X0M_HD=240, X0M_SD=0,
    LMIN=92, LMAX=905,   # pillar luma clamp (luma10)
    # camera (v0.2.0: geometry only).  M = |L - mean| x KB (table), L = the smooth cell luma
    BV=4,             # vertical one-pole per cell: 1/2^BV per line (16 lines)
    BH=5,             # two horizontal one-poles on the pixel side: 1/2^BH per px (2 x 32 px)
    CRA=8,            # pixel-side read-ahead of the cell store (cells of 8 px; compensates the two poles' lag)
    CSW=6,            # warp target (h = half virtual px) = +-M >> CSW
    CTWM=248,         # warp target clamp (h)
    CST=7,            # tooth height (virtual lines) = +-M >> CST, held per tooth
    CTF=16,           # tooth floor: a tooth at least CTF lines tall never shrinks below CTF
    CSD=7,            # orange fraction (fr8) = du +- min(M >> CSD, 255)
    CDLO=24, CDHI=232,  # orange fraction clamp (fr8)
)


def exp2_rom():
    return [round(32768 * 2 ** (i / 256)) for i in range(256)]


def knee_rom():
    out = []
    for i in range(256):
        d = (i + 0.5) / 128.0
        k = (W_KNEE - d) ** 2 / (4 * W_KNEE) if d < W_KNEE else 0.0
        out.append(round(k * 1024))
    return out


def comb_rom():
    out = []
    for s7 in (0, 1):
        for i in range(256):
            t = i - 8
            if t <= 0:
                hw = 0
            elif s7:
                hw = round(min(t / TIP_P, 1.0) * COMB_HW) if t < TIP_P else 255
            else:
                hw = round(math.sqrt(t / TIP_R) * COMB_HW) if t < TIP_R else 255
            a = max(0, min(8, round((t + 6) / FADE_O * 8)))
            g = max(0, min(7, round((1 - t / GLOW) * 7))) if t >= 0 else 7
            out.append(hw | (a << 8) | (g << 12))
    return out


def bob_rom():
    return [round(127 * math.sin(2 * math.pi * i / 256)) & 255 for i in range(256)]


def prof_f(rho):
    """frame ring level over rho (levels)"""
    if rho < 1:
        return max(2.6, 5 - (1 - rho) * 9.0)
    return max(0.0, 5 - (rho - 1) * 8.5)


def prof_b(rho):
    if rho < 1:
        return 5.0
    return max(0.0, 5 - (rho - 1) * 11.0)


def prof_rom(f):
    return [max(0, min(63, round(8 * f((i + 0.5) / 128.0)))) for i in range(512)]


def _hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return round(64 + y * 876), round(512 + cr * 896), round(512 + cb * 896)


def pal_rom():
    out = []
    for P in (WASH, CANDY):
        for f in range(128):
            n, fr = f >> 3, f & 7
            a, b = P[n], P[(n + 1) & 15]
            rgb = [a[i] + (b[i] - a[i]) * fr / 8.0 for i in range(3)]
            y, u, v = _hw10(rgb)
            out.append(y | (u << 10) | (v << 20))
    return out


def ink_rom():
    out = []
    for P in (INKS, CANDY_INKS):
        for base, dark in P:
            for s in range(8, 16):
                if s <= 8:
                    t = s / 8.0
                    rgb = [dark[i] + (base[i] - dark[i]) * t for i in range(3)]
                else:
                    t = (s - 8) / 8.0
                    rgb = [base[i] + (255 - base[i]) * t for i in range(3)]
                y, u, v = _hw10(rgb)
                out.append(y | (u << 10) | (v << 20))
    return out


def vhd_table(name, depth, width, vals):
    lines = ['    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);' % (name.lower(), depth - 1, width - 1),
             '    constant %s : t_%s := (' % (name, name.lower())]
    body = []
    for v in vals:
        body.append('x"%0*X"' % ((width + 3) // 4, v & ((1 << width) - 1)) if width % 4 == 0 else
                    '"%s"' % format(v & ((1 << width) - 1), '0%db' % width))
    for i in range(0, len(body), 8):
        lines.append('        ' + ', '.join(body[i:i + 8]) + (',' if i + 8 < len(body) else ''))
    lines.append('    );')
    return '\n'.join(lines)


# --- K5 Palette (Heirloom uniform controls, 2026-12) -------------------------------------------------------------
# Master copy: .heirloom_work/uniformity/palette/kpal_snippet.py.  Paste it into a program's build hook unchanged
# (the program folder stays self-contained) and emit kpal_vhdl(post13) into its package.
#
# K5 has 10 steps (2026-12-14: Ocean and Gold added as steps 9 and 10): 0 Photo, 1 the program's own second
# palette, 2..9 recolour the finished picture from eight of the Kinetic set's shared palettes
# (.kinetic_work/tools/kpalette.py).  Each palette gives two ramps sorted by luma: ground -> A -> accent and
# ground -> B -> accent; the ramp whose middle colour is the warmer (higher Cr) serves pixels whose U register
# (= Cr on the hardware) is >= 512, the other the rest, so areas that differ only in hue stay apart.
# Address = slot (3 bits) & warm (1) & band (5); slot = step mod 8 (steps 2..7 in slots 2..7, steps 8 and 9 in
# the slots 0 and 1 that Photo and the own palette never read); band = 1.25 (Y - 64) / 32, the lightest colour
# from band 27.  Word = Y / 16 (6 bits) & U / 32 (5) & V / 32 (5): neutral chroma 512 = 16 x 32 exactly.
# post13: the program scales luma 13/16 toward black after this point (store the palette's luma as is); else
# store it pre-scaled so the colours come out the same.
KPAL = [  # label, ground, A, B, accent (sRGB) -- in knob order, steps 2..9
    ("Vega",   "#0B1E5B", "#1BB5E8", "#D81E8C", "#F5D90A"),
    ("Ultra",  "#0D0221", "#7B2CBF", "#E0AAFF", "#3CF2C0"),
    ("Moss",   "#0F2A1D", "#7FB069", "#E6F0A3", "#F18F01"),
    ("Mint",   "#F7F3E9", "#2EC4B6", "#FF6B6B", "#1D3557"),
    ("Terra",  "#2B1A12", "#C8553D", "#F2D0A4", "#588B8B"),
    ("Ember",  "#1A0A00", "#FF4500", "#FFB347", "#8C1C13"),
    ("Ocean",  "#03045E", "#0096C7", "#90E0EF", "#F4F1DE"),
    ("Gold",   "#0A0A0A", "#D4A017", "#F6E7B0", "#7A5C00"),
]
KPAL_TOP = 27


def kpal_hw10(h):
    """sRGB hex -> (y, u = Cr, v = Cb) 10-bit, BT.601, Y = 64 + 876 y (the hardware convention)."""
    h = h.lstrip("#")
    r, g, b = [int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return (64 + y * 876, 512 + (r - y) / 1.402 * 896, 512 + (b - y) / 1.772 * 896)


def kpal_ramp(i, post13):
    """64 words of palette i: warm (1 bit) & band (5 bits)."""
    words = [0] * 64
    g, a, b, acc = [kpal_hw10(x) for x in KPAL[i][1:]]
    if a[1] < b[1]:
        a, b = b, a
    for warm, mid in ((1, a), (0, b)):
        st = sorted([g, mid, acc], key=lambda c: c[0])
        for band in range(32):
            t = 2.0 * min(1.0, band / float(KPAL_TOP))
            k = 0 if t < 1.0 else 1
            f = t - k
            y, cu, cv = [st[k][j] + (st[k + 1][j] - st[k][j]) * f for j in range(3)]
            if not post13:
                y = 64 + (y - 64) * 13.0 / 16.0
            qy = max(0, min(63, int(round(y / 16.0))))
            qu = max(0, min(31, int(round(cu / 32.0))))
            qv = max(0, min(31, int(round(cv / 32.0))))
            words[(warm << 5) | band] = (qy << 10) | (qu << 5) | qv
    return words


def kpal_words(post13):
    """512 words: palette i (step i + 2) in slot (i + 2) mod 8."""
    words = [0] * 512
    for i in range(len(KPAL)):
        s = (i + 2) % 8
        words[s << 6:(s + 1) << 6] = kpal_ramp(i, post13)
    return words


def kpal_vhdl(post13):
    """VHDL lines for the package: type t_kpal and constant C_KPAL (512 x 16)."""
    w = kpal_words(post13)
    lines = ['    -- K5 Palette steps 3..10 (%s): slot (step mod 8) & warm & band -> Y/16, U/32, V/32'
             % ', '.join(p[0] for p in KPAL),
             '    type t_kpal is array (0 to 511) of std_logic_vector(15 downto 0);',
             '    constant C_KPAL : t_kpal := (']
    for r in range(0, 512, 12):
        row = ', '.join('x"%04X"' % v for v in w[r:r + 12])
        lines.append('        ' + row + (',' if r + 12 < 512 else ''))
    lines.append('    );')
    return lines
# --- end K5 Palette ------------------------------------------------------------------------------------------------


# ------------------------------------------------------------------ the machine (field + line programs)
# One instruction: res = post(K +- (|A| x B) >> sh), the sign of A folded into the +-: A from the register file (or a
# load source), read signed (S), unsigned (U) or as |A| (ABS); B and K from the register file (16-bit words; B
# unsigned, K signed); the product shift truncates toward zero (sign-magnitude); a 34-bit result; optional
# write-back of the low 16 bits and an output register (a slice of res).  k = CHAIN: K is the previous
# instruction's full result.  EXP: res = EXP2[e & 255] >> (3 - (e >> 8)); DIV: res = floor(2^sh / A) (written back).
# cond: 0 always, 1 only on a stripe tier (not comb), 2 only on the comb tier, 3 comb or Tent.  pa / pb / pk: the
# operand address bit 0 is xor-ed with the tier parity (A / B pairs at even / odd addresses).
# The field program runs at each field start; the line program (from LPC) at each line start, for the next line.
# cabana.vhd p_fm implements exactly this: radix-4 multiply (8 clocks), shifts of 4 or 1 bit per clock.
OP_MAC, OP_LDM, OP_EXP, OP_DIV = 0, 1, 2, 3
AM_S, AM_U, AM_ABS = 0, 1, 2
CHAIN = 255
POST_LIM = {2: 15, 3: 255, 4: 1023, 5: 511, 6: 4095, 7: 40960}
C_ALL, C_NC, C_C, C_CS = 0, 1, 2, 3
# load sources (v0.3.0: 'K4' = the S10 Wash setting 512 / 1023, 'K5' = the K4 Motion knob; names kept for imodel)
LD_SRC = ['K1', 'K2', 'K3', 'K4', 'K5', 'K6', 'P12', 'FC', 'SUM', 'RC', 'XS', 'SD', 'OSC', 'Y', 'S8']
OUTS = ['NONE', 'GLIDE', 'Y1', 'ENV0', 'D0', 'DD', 'UF0', 'UFS', 'UB0', 'UBS', 'HZX', 'G4', 'K6',
        'MEAN', 'OFF', 'TCR', 'BAMP', 'PSI',
        'HT8', 'QC', 'D', 'PHR0', 'DDLR', 'FRP', 'DLR0', 'DU', 'HO', 'HC', 'XE', 'VYF', 'VYB', 'HZS', 'XEP', 'LS4',
        'STP4']
GLIDE_INIT = dict(G1=512 * 8, G2=512 * 8, G3=512 * 8, G4=512 * 8, G5=358 * 8, G6=1023 * 8, GP=512 * 8)
INC = [27, 37, 44, 57, 64, 78, 98, 105]          # LFO phase steps per field (x 2^-16 cycles): 40 .. 10 s at 60 Hz
# LFO (name, extra shift of the K5 depth): z = +-(K5 >> ex) at full swing
LFOS = [('FIG', 0), ('SWAY', 2), ('LEAN', 2), ('SEAM', 3), ('HAZE', 0), ('PIL', 0), ('BOB', 0), ('PAL', 0)]
WRAP_OK = {'PH', 'PHC0', 'PHCT', 'PHCS', 'DPH', 'L_R'}   # registers read back as a 16-bit wrap on purpose

# fitted fan parameters (tier A = odd tiers = the drape, B = even tiers = the lower drape); see notes.md
FAN = dict(
    FR0A=790, FL0A=355, FR0B=624, FL0B=340, FC0=903,     # 65536 / period (virtual px)
    XRA4=2164, XRB4=3288, XLA=526, XLB=451, XC0=663,     # right / left / comb pattern origins (px, xR in Q2)
    SIGA=256, SIGB=102, KAPA=0, KAPB=213,               # sR (Q8), kL (KE15 = (E2 KAP) >> 4)
    DU0A=92, DUSA=31, DU0B=102, DUSB=-34,               # duty (Q8) = DU0 + (d DUS) >> 9
    XE0A=1302, XEKA=150, XE0B=1530, XEKB=26,            # drape right envelope = XE0 + (E2 XEK) >> 10
    V12=2576, A2=229, C20=16641,                        # E2 = (V12 d) >> 10 + A2 - (C20 u^2) >> 20
    S0=1600,                                            # S-curve amplitude (Q2 px) at P12 100 %
)
# tier-parity register pairs (A at an even address, B next); constants among them carry their values
PAIRS = [('GPA', 'GPB'), ('SIGA', 'SIGB'), ('XRQA', 'XRQB'), ('FRVA', 'FRVB'), ('KAPA', 'KAPB'), ('FLPA', 'FLPB'),
         ('FLPQA', 'FLPQB'), ('FRPA', 'FRPB'), ('FLVA', 'FLVB'), ('FLVQA', 'FLVQB'), ('XLXA', 'XLXB'),
         ('DUSA', 'DUSB'), ('DU0A', 'DU0B'), ('XEKA', 'XEKB'), ('XE0A', 'XE0B')]
PAIR_INIT = {k: FAN[k] for k in ('SIGA', 'SIGB', 'KAPA', 'KAPB', 'DUSA', 'DUSB', 'DU0A', 'DU0B', 'XEKA', 'XEKB',
                                 'XE0A', 'XE0B')}


class Asm:
    def __init__(self):
        self.addr = {}        # name -> RF address (constants are '#<value>')
        self.init = {}        # address -> initial word
        self.prog = []
        self.n = 0
        self._a(None, 0)      # address 0 = constant 0 (also 'no write')
        self.n = 2            # pairs start at 2
        for a, b in PAIRS:
            for nm in (a, b):
                self.addr[nm] = self.n
                self.init[self.n] = PAIR_INIT.get(nm, 0) & 0xFFFF
                self.n += 1

    def _a(self, name, val=None):
        key = name if name is not None else '#0'
        if key not in self.addr:
            assert self.n < CHAIN, 'register file full'
            self.addr[key] = self.n
            self.init[self.n] = (val or 0) & 0xFFFF
            self.n += 1
        return self.addr[key]

    def opnd(self, x):
        if x is None or (isinstance(x, int) and x == 0):
            return 0
        if isinstance(x, tuple):
            a = self.opnd(x[0])
            assert a % 2 == 0 and self.addr[x[1]] == a + 1, x
            return a
        if isinstance(x, int):
            assert -32768 <= x <= 65535, x
            return self._a('#%d' % x, x)
        if x == 'CHAIN':
            return CHAIN
        return self._a(x, GLIDE_INIT.get(x, 0))

    def ins(self, op, d, a, b=0, k=0, sh=0, am=AM_S, ng=0, nm=0, post=0, o=None, cond=C_ALL):
        aa = LD_SRC.index(a) if op == OP_LDM else self.opnd(a)
        self.prog.append(dict(op=op, a=aa, b=self.opnd(b), k=self.opnd(k), d=self.opnd(d) if d else 0, sh=sh,
                              am=am, ng=ng, nm=nm, post=post, o=OUTS.index(o) if o else 0, cond=cond,
                              pa=int(isinstance(a, tuple)), pb=int(isinstance(b, tuple)),
                              pk=int(isinstance(k, tuple)), names=(d, a, b, k)))

    def mac(self, d, a, b, **kw):
        self.ins(OP_MAC, d, a, b, **kw)

    def add(self, d, a, **kw):
        self.ins(OP_MAC, d, a, nm=1, **kw)

    def ldm(self, d, src, b=None, **kw):
        if b is None:
            self.ins(OP_LDM, d, src, nm=1, **kw)
        else:
            self.ins(OP_LDM, d, src, b, **kw)

    def exp(self, d, a, raw=0, o=None):
        self.ins(OP_EXP, d, a, nm=raw, o=o)

    def div(self, d, a, n, o=None):
        self.ins(OP_DIV, d, a, sh=n, am=AM_U, o=o)


def field_asm():
    """the field program (glides, LFO bank, every per-field constant), then the line program (LPC = its start)"""
    F = FAN
    A = Asm()
    for g in GLIDE_INIT:
        A.opnd(g)
    # knob glide (Q3): g -= (g - 8 knob) >> 3
    # (v0.3.0: load source 'K4' is the S10 Wash setting, 512 / 1023, taken without a glide so the switch flips
    # at once; load source 'K5' is the K4 Motion knob.  cabana.vhd p_fm ST_LA maps them.)
    for g, src in (('G1', 'K1'), ('G2', 'K2'), ('G3', 'K3'), ('G5', 'K5'), ('G6', 'K6'), ('GP', 'P12')):
        A.ldm('GT', src, b=8, ng=1, k=g)
        A.add(g, 'GT', sh=3, ng=1, k=g, o='GLIDE')
    # LFO bank: phase = FC x INC (16-bit wrap), parabolic sine (32767 - |q|) q >> 13, depth x K5 (Q3)
    A.ldm('FC', 'FC')
    for i, (name, ex) in enumerate(LFOS):
        A.mac('PH', 'FC', INC[i], am=AM_U)
        A.add('PM', 'PH', am=AM_ABS, ng=1, k=32767, post=1)
        A.mac('SP', 'PH', 'PM', sh=13)
        A.mac(name, 'SP', 'G5', sh=18 + ex)
    # figure-8 partner: twice the frame phase
    A.mac('PH', 'FC', 2 * INC[0], am=AM_U)
    A.add('PM', 'PH', am=AM_ABS, ng=1, k=32767, post=1)
    A.mac('SP', 'PH', 'PM', sh=13)
    A.mac('FIG2', 'SP', 'G5', sh=18)
    A.mac(None, 'FC', 4 * INC[6], am=AM_U, sh=8, o='PSI')      # tooth wave phase (4 passes per bob cycle)
    A.add(None, 'BOB', sh=5, o='BAMP')
    A.add(None, 'PAL', sh=6, o='OFF')
    A.add(None, 'PAL', sh=2, o='TCR')
    # knob domain + LFO, clamped
    A.add('GP8', 'GP', sh=3)
    A.add('PEA', 'SWAY', k='GP8', post=4)
    A.add('PEB', 'LEAN', ng=1, k='GP8', post=4)
    A.add('K2E', 'G2', sh=3, k='SEAM', post=4)
    A.add('K3E', 'G3', sh=3)
    A.ldm('K4E', 'K4')
    A.mac(None, 'K4E', 'K4E', am=AM_U, sh=12, o='G4')
    # K1: g1 = 2^((k1 - 512) / 256), Q12
    A.add('E1', 'G1', sh=3, k=-512)
    A.exp('GG1', 'E1')
    # tiers: s = (k2 - 512) / 512; y1 = 414 - 283 s + 123 s^2; T = 521 - 391 s^2
    A.add('S2', 'K2E', k=-512)
    A.add('AS2', 'S2', am=AM_ABS)
    A.mac('SQ', 'AS2', 'AS2', am=AM_U, sh=9)
    A.mac('Y1', 'S2', 283, sh=9, ng=1, k=414)
    A.mac('Y1', 'SQ', 123, sh=9, k='Y1', o='Y1')
    A.add('Y1M8', 'Y1', k=-8)
    A.mac('T', 'SQ', 391, sh=9, ng=1, k=521)
    A.div('INVQ', 'T', 20)
    A.add('INVT', 'INVQ', k=1)
    A.mac('INVT21', 'INVT', 21, am=AM_U, sh=4)
    A.add('YR', 'Y1', ng=1, k=1068)
    A.mac('QMAX', 'YR', 'INVT', sh=20)
    A.add('NQMAX', 'QMAX', ng=1)
    # P12: gP = p - max(p - 1, 0) / 2 (Q8), S-curve amplitude S0 max(p - 1, 0)^2
    for t in 'AB':
        A.add('P8', 'PE' + t, sh=1)
        A.add('XP', 'P8', k=-256, post=1)
        A.add('GP' + t, 'XP', sh=1, ng=1, k='P8')
        if t == 'A':
            A.mac('XA2', 'XP', 'XP', am=AM_U)
            A.mac('SAMP', 'XA2', F['S0'], am=AM_U, sh=16)
    # frequencies (Q16 cycles per virtual px / per pixel); the left ones' 8192 floor (FLF = 8192 + FLF')
    A.ldm('XS', 'XS')
    for nm, base in (('RA', 'FR0A'), ('LA', 'FL0A'), ('RB', 'FR0B'), ('LB', 'FL0B'), ('C', 'FC0')):
        A.mac('F%sV' % nm[0] + nm[1:] if nm != 'C' else 'FCV', 'GG1', F[base], am=AM_U, sh=12)
    for nm in ('RA', 'LA', 'RB', 'LB'):
        A.mac('F%sP' % nm[0] + nm[1:], 'F%sV' % nm[0] + nm[1:], 'XS', am=AM_U, sh=1)
    A.mac('FCP', 'FCV', 'XS', am=AM_U, sh=1)
    for t in 'AB':
        A.add('FLPQ' + t, 'FLP' + t, sh=2)
        A.add('FLVQ' + t, 'FLV' + t, sh=2)
    # pattern origins relative to pixel 0 (S8 Tent: the right pattern starts mirrored)
    A.ldm('X0', 'SD', b=240)
    A.ldm('S8V', 'S8')
    A.ldm('W2Q', 'SD', b=1920, ng=1, k=7680)
    for t in 'AB':
        A.mac('XRQ' + t, 'X0', 4, ng=1, k=F['XR%s4' % t])
        A.mac('XRQ' + t, 'S8V', 'W2Q', ng=1, k='XRQ' + t)
    A.add('XLXA', 'X0', ng=1, k=F['XLA'])
    A.add('XLXB', 'X0', ng=1, k=F['XLB'])
    A.add('DXC', 'X0', ng=1, k=F['XC0'])
    A.mac('PHC0', 'DXC', 'FCV', sh=6, ng=1)                    # comb phase at pixel 0 (Q10, mod 64 cycles)
    A.add('DXC', 'X0', k=F['XC0'] - 1920)
    A.mac('PHCT', 'DXC', 'FCV', sh=6, ng=1)                    # ... mirrored (S8 Tent)
    A.add('DPH', 'PHCT', ng=1, k='PHC0')                       # (PHC0 - PHCT, the wrap)
    A.mac('PHCS', 'S8V', 'DPH', am=AM_U, ng=1, k='PHC0')       # S8 ? PHCT : PHC0 (mod 2^16)
    # comb arch: env = HF + H3 (1 - ((x - 951) / 378)^2) as a second-order DDA (ENV0 Q12, D0 / DD Q20)
    A.add('K3P', 'K3E', k=50)
    A.mac('HY', 'Y1', 'K3P', am=AM_U, sh=4)
    A.mac('H3', 'HY', 60, am=AM_U, sh=12)
    A.add('HFK', 'K3E', ng=1, k=512, post=1)
    A.mac('HF', 'HFK', 100, am=AM_U, sh=10)
    A.mac('HG', 'H3', 1879, am=AM_U, sh=5)                    # H3 / Wd^2 x 2^23
    A.add('DX', 'X0', k=-951)
    A.add('ADX', 'DX', am=AM_ABS)
    A.mac('DX2', 'ADX', 'ADX', am=AM_U, sh=5)
    A.add('HH', 'HF', k='H3')
    A.mac(None, 'HH', 4096, am=AM_U)
    A.mac(None, 'HG', 'DX2', am=AM_U, sh=6, ng=1, k='CHAIN', o='ENV0')
    A.mac('XSQ', 'XS', 'XS', am=AM_U)
    A.mac('XS4', 'XS', 4, am=AM_U)
    A.mac('W1', 'DX', 'XS4', k='XSQ')
    A.mac(None, 'W1', 'HG', sh=5, ng=1, o='D0')
    A.mac(None, 'HG', 'XSQ', am=AM_U, sh=4, ng=1, o='DD')
    # blobs: frame centre on a figure-8, block against it (Osc: twice the drift)
    A.ldm('OSCM', 'OSC', b=1, k=1)
    A.mac('ZF', 'FIG', 'OSCM')
    A.mac('ZF2', 'FIG2', 'OSCM')
    A.mac('CFX', 'ZF', 150, sh=10, k=1455)
    A.mac('NCFY', 'ZF2', 80, sh=10, ng=1, k=-550)              # -(frame centre y)
    A.mac('CBX', 'ZF', 90, sh=10, ng=1, k=610)
    A.mac('NCBY', 'ZF2', 60, sh=10, k=-290)                    # -(block centre y)
    A.add('DXF', 'CFX', ng=1, k='X0')
    A.mac(None, 'DXF', 364, o='UF0')
    A.mac(None, 'XS', 182, am=AM_U, o='UFS')
    A.add('DXF', 'CBX', ng=1, k='X0')
    A.mac(None, 'DXF', 468, o='UB0')
    A.mac(None, 'XS', 234, am=AM_U, o='UBS')
    # haze band (Q8 eighths at pixel 0 of line 0), drifting
    A.mac('HZ0', 'X0', 7, am=AM_U, k=1370)
    A.mac('HZ0', 'HAZE', 3150, sh=10, k='HZ0')
    A.mac(None, 'XS', 57, am=AM_U, o='HZX')
    # pillar edge / bulge breathe; grey ramp (Q4 grey): LS4 = LS40 - (LSK q8) >> 8, STP4 = STP0 + (STK q8) >> 8
    A.mac('XP0', 'PIL', 40, sh=10, k=402)
    A.mac('XPQ', 'PIL', 60, sh=10, k=190)
    A.add('W240', 'X0', ng=1, k=240)
    A.mac('LSK', 'W240', 1411, am=AM_U, sh=4)
    A.mac('LS40', 'W240', 543, am=AM_U, sh=4, ng=1, k=1683)
    A.mac('STP0', 'XS', 543, am=AM_U, sh=5)
    A.mac('STK', 'XS', 1411, am=AM_U, sh=5)
    # camera gain KB = (K6 + K6^2 / 1023) x 9 / 128 (the (K6 + K6^2) / 2 law, 0..143), field mean of the camera luma
    A.add('KN6', 'G6', sh=3)
    A.mac('KQ6', 'KN6', 'KN6', am=AM_U, sh=10)
    A.add('KS6', 'KQ6', k='KN6')
    A.mac(None, 'KS6', 9, am=AM_U, sh=7, o='K6')
    A.ldm('RC', 'RC')
    A.ldm(None, 'SUM', b='RC', sh=20, post=3, o='MEAN')
    A.lpc = len(A.prog)
    line_asm(A)
    return A


def line_asm(A):
    """the line program: the next line's tier, slide, phases, duties, envelopes, blob rows and pillar edge
    (L_* registers are its temporaries)"""
    F = FAN
    U, NC, C, CS = AM_U, C_NC, C_C, C_CS
    # tier: q = min(floor(yy / T), QMAX), d = yy - T q (comb above the first seam: HT8 > -8)
    A.ldm('L_HT8', 'Y', ng=1, k='Y1M8', o='HT8')
    A.add('L_YYP', 'L_HT8', ng=1, k=-8, post=1)
    A.mac('L_Q', 'INVT', 'L_YYP', am=U, sh=20)
    A.add('L_X', 'L_Q', k='NQMAX', post=1)
    A.add('L_QC', 'L_X', ng=1, k='L_Q', o='QC')
    A.mac('L_D', 'T', 'L_QC', am=U, ng=1, k='L_YYP', o='D')
    # slide E(d) = gP E0 + S-curve
    A.add('L_U', 'L_D', ng=1, k=CONST['TAU2'], post=1, cond=NC)
    A.mac('L_U2', 'L_U', 'L_U', am=U, cond=NC)
    A.mac('L_E1', 'L_D', F['V12'], am=U, sh=10, k=F['A2'], cond=NC)
    A.mac('L_E0', 'L_U2', F['C20'], am=U, sh=20, ng=1, k='L_E1', cond=NC)
    A.mac('L_R', 'L_D', 'INVT', am=U, sh=4, cond=NC)
    A.add('L_PM', 'L_R', am=AM_ABS, ng=1, k=32767, post=1, cond=NC)
    A.mac('L_SP', 'L_R', 'L_PM', sh=13, cond=NC)
    A.mac('L_ST', 'L_SP', 'SAMP', sh=15, cond=NC)
    A.mac('L_E', 'L_E0', ('GPA', 'GPB'), sh=8, k='L_ST', cond=NC)
    # right / left phases at pixel 0, step difference
    A.mac('L_B10', 'L_E', ('SIGA', 'SIGB'), sh=8, k=('XRQA', 'XRQB'), cond=NC)
    A.mac(None, 'L_B10', ('FRVA', 'FRVB'), sh=2, ng=1, o='PHR0', cond=NC)
    A.mac('L_FLF', 'L_E', ('KAPA', 'KAPB'), sh=4, ng=1, k=24576, post=7, cond=NC)
    A.mac(None, 'L_FLF', ('FLPA', 'FLPB'), am=U, sh=15, k=('FLPQA', 'FLPQB'), cond=NC)
    A.add(None, ('FRPA', 'FRPB'), ng=1, k='CHAIN', o='DDLR', cond=NC)
    A.add(None, ('FRPA', 'FRPB'), o='FRP', cond=NC)
    A.mac('L_FLV', 'L_FLF', ('FLVA', 'FLVB'), am=U, sh=15, k=('FLVQA', 'FLVQB'), cond=NC)
    A.mac(None, 'L_FLV', ('XLXA', 'XLXB'), ng=1, cond=NC)
    A.mac(None, 'L_B10', ('FRVA', 'FRVB'), sh=2, k='CHAIN', o='DLR0', cond=NC)
    # duty, pennant half-widths, right envelope
    A.mac('L_DU', ('DUSA', 'DUSB'), 'L_D', sh=9, k=('DU0A', 'DU0B'), post=3, o='DU', cond=NC)
    A.mac('L_MQ', 'INVT21', 'L_D', am=U, sh=5, ng=1, k=32767, post=1, cond=NC)
    A.mac('L_HO', 'L_MQ', 'L_DU', am=U, sh=16, o='HO', cond=NC)
    A.add('L_MQ8', 'L_MQ', sh=8, cond=NC)
    A.add(None, 'L_HO', ng=1, k='L_MQ8', o='HC', cond=NC)
    A.mac(None, 'L_E', ('XEKA', 'XEKB'), sh=10, k=('XE0A', 'XE0B'), post=6, o='XE', cond=NC)
    # blob rows, haze
    A.ldm('L_DYF', 'Y', k='NCFY')
    A.mac(None, 'L_DYF', 148, am=AM_ABS, sh=8, post=5, o='VYF')
    A.ldm('L_DYB', 'Y', k='NCBY')
    A.mac(None, 'L_DYB', 193, am=AM_ABS, sh=8, post=5, o='VYB')
    A.ldm(None, 'Y', b=79, ng=1, k='HZ0', o='HZS')
    # pillar bulge q8 (top below YPT, bottom below YPB), edge, grey ramp
    A.ldm('L_TQ1', 'Y', b=1311, sh=8, ng=1, k=666, post=1)
    A.ldm('L_TQ2', 'Y', b=366, sh=8, k=-1373, post=1)
    A.add('L_TQ', 'L_TQ1', k='L_TQ2', post=3)
    A.mac('L_Q8', 'L_TQ', 'L_TQ', am=U, sh=8)
    A.mac(None, 'XPQ', 'L_Q8', am=U, sh=8, k='XP0', o='XEP')
    A.mac(None, 'LSK', 'L_Q8', am=U, sh=8, ng=1, k='LS40', o='LS4')
    A.mac(None, 'STK', 'L_Q8', am=U, sh=8, k='STP0', o='STP4')
    # comb tier: straight bars at the comb phase; Tent / comb: no slow pattern
    A.mac(None, 'PHCS', 64, am=U, o='PHR0', cond=C)
    A.add(None, 'FCP', o='FRP', cond=C)
    A.add(None, COMB_DUTY, o='DU', cond=C)
    A.add(None, 4095, o='XE', cond=C)
    A.mac(None, 8192, 64, am=U, ng=1, o='DLR0', cond=CS)
    A.add(None, 0, o='DDLR', cond=CS)


def ins_clocks(i, sh=None):
    """clocks of one instruction in cabana.vhd p_fm: DEC RB RK LA LB, the unit (MUL 8 / EXP 3 / DIV sh + 1),
    SHF (sh >> 2) + (sh & 3) + 1, ADD, (P1 P2), WR"""
    post = 2 if i['post'] else 0
    s = i['sh'] if sh is None else sh
    if i['op'] == OP_DIV:
        return 5 + i['sh'] + 1 + 1
    shf = (s >> 2) + (s & 3) + 1
    if i['op'] == OP_EXP:
        return 5 + 3 + shf + 1 + post + 1
    return 5 + (0 if i['nm'] else 8) + shf + 1 + post + 1


def _cond_ok(c, comb, s8):
    return c == C_ALL or (c == C_NC and not comb) or (c == C_C and comb) or (c == C_CS and (comb or s8))


def run_prog(A, rf, ld, start, stop, snap=False, check=False, true=None, line=False, s8=0):
    """run instructions [start, stop) on the register file rf (16-bit words, modified in place).  Returns
    (outputs by OUTS name, clocks, flags).  Line mode: cond / parity / the HT8, QC, D flags."""
    name_of = {i: k for k, i in A.addr.items()}
    outs = {}
    clocks = 0
    prev = 0
    E2 = exp2_rom()
    comb = 0; par = 0; seam = 0
    for ins in A.prog[start:stop]:
        if line and not _cond_ok(ins['cond'], comb, s8):
            clocks += 2
            continue
        op, b, sh = ins['op'], ins['b'], ins['sh']
        a = ins['a'] ^ (par if ins['pa'] else 0)
        b = b ^ (par if ins['pb'] else 0)
        k = ins['k'] if ins['k'] == CHAIN else ins['k'] ^ (par if ins['pk'] else 0)
        if snap and OUTS[ins['o']] == 'GLIDE':
            sh = 0

        def rd(adr, how):
            raw = rf[adr]
            v = _s16(raw) if how == 's' else raw if how == 'u' else abs(_s16(raw))
            if check and true is not None and name_of[adr] not in WRAP_OK:
                tv = true[adr] if how != 'a' else abs(true[adr])
                assert v == tv, ('read', name_of[adr], how, v, tv, ins['names'])
            return v
        esh = None
        if op == OP_DIV:
            dd = rf[a]; r = 1; q = 0
            for _ in range(sh):
                r2 = (r & 0xFFFF) << 1
                if r2 >= dd:
                    r = r2 - dd; q = ((q << 1) | 1) & 0xFFFFFF
                else:
                    r = r2; q = (q << 1) & 0xFFFFFF
            res = q
        else:
            neg = ins['ng']
            if op == OP_EXP:
                e = rd(a, 's')
                assert -1024 <= e <= 1023, e
                man = E2[e & 255]
                esh = 0 if ins['nm'] else 3 - (e >> 8)
                P = man >> esh
            else:
                if op == OP_LDM:
                    Av = ld[LD_SRC[a]]
                    assert 0 <= Av < 65536
                else:
                    Av = rd(a, 'sua'[ins['am']])
                if Av < 0:
                    neg ^= 1
                mag = abs(Av)
                P = (mag if ins['nm'] else mag * rd(b, 'u')) >> sh
            K = prev if ins['k'] == CHAIN else rd(k, 's')
            res = K - P if neg else K + P
        assert -(1 << 33) <= res < (1 << 33), (res, ins['names'])
        if ins['post'] == 1:
            res = max(res, 0)
        elif ins['post'] >= 2:
            res = min(max(res, 0), POST_LIM[ins['post']])
        if ins['d']:
            rf[ins['d']] = res & 0xFFFF
            if true is not None:
                true[ins['d']] = res
        prev = res
        o = OUTS[ins['o']]
        if o not in ('NONE', 'GLIDE'):
            outs[o] = res
        if o == 'HT8':
            comb = int(res >= -7)
        elif o == 'QC':
            par = res & 1
        elif o == 'D':
            seam = int((not comb) and res < CONST['SEAMH'])
        clocks += ins_clocks(ins, esh if op == OP_EXP else sh)
    return outs, clocks, dict(comb=comb, par=par, seam=seam)


def field_run(ld, snap=True, check=True, A=None):
    """run the field program; ld = load sources (LD_SRC names).  Returns (outputs by OUTS name, register values by
    name, clocks, the register file as 16-bit words).  snap: the glide jumps (the sim copy's C_SNAP)."""
    A = A or field_asm()
    rf = [A.init.get(i, 0) for i in range(256)]
    true = {i: (_s16(rf[i]) if not k.startswith('#') else int(k[1:])) for k, i in A.addr.items()}
    for nm, v in PAIR_INIT.items():
        true[A.addr[nm]] = v
    outs, clocks, _ = run_prog(A, rf, ld, 0, A.lpc, snap=snap, check=check, true=true)
    vals = {k: true[i] for k, i in A.addr.items() if not k.startswith('#')}
    return outs, vals, clocks, rf


def line_run(A, rf, y, ld, s8):
    """the line program for virtual line y (rf: the field program's register file, a copy is used)"""
    rf = list(rf)
    l2 = dict(ld, Y=y, S8=s8)
    outs, clocks, fl = run_prog(A, rf, l2, A.lpc, len(A.prog), line=True, s8=s8)
    outs.update(fl)
    outs['clocks'] = clocks
    return outs


def uc_words(A):
    out = []
    for i in A.prog:
        w = (i['op'] | (i['a'] << 2) | (i['b'] << 10) | (i['k'] << 18) | (i['d'] << 26) | (i['sh'] << 34)
             | (i['am'] << 39) | (i['ng'] << 41) | (i['nm'] << 42) | (i['post'] << 43) | (i['o'] << 46)
             | (i['cond'] << 52) | (i['pa'] << 54) | (i['pb'] << 55) | (i['pk'] << 56))
        out.append(w)
    return out


def _s16(v):
    v &= 0xFFFF
    return v - 65536 if v >= 32768 else v


def main():
    parts = ['-- generated by cabana.py: do not edit',
             'library ieee;', 'use ieee.std_logic_1164.all;', 'use ieee.numeric_std.all;', '',
             'package cabana_pkg is']
    for k, v in CONST.items():
        parts.append('    constant C_CB_%s : integer := %d;' % (k, v))
    for k in ('COMB_DUTY', 'COMB_CC'):
        parts.append('    constant C_CB_%s : integer := %d;' % (k, globals()[k]))
    parts.append(vhd_table('C_CB_EXP2', 256, 16, exp2_rom()))
    parts.append(vhd_table('C_CB_KNEE', 256, 16, knee_rom()))
    parts.append(vhd_table('C_CB_COMB', 512, 16, comb_rom()))
    parts.append(vhd_table('C_CB_BOB', 256, 8, bob_rom()))
    parts.append(vhd_table('C_CB_PROFF', 512, 8, prof_rom(prof_f)))
    parts.append(vhd_table('C_CB_PROFB', 512, 8, prof_rom(prof_b)))
    parts.append(vhd_table('C_CB_PAL', 256, 32, pal_rom()))
    parts.append(vhd_table('C_CB_INK', 128, 32, ink_rom()))
    parts.extend(kpal_vhdl(True))   # K5 Palette steps 2..9 (cabana scales luma 13/16 after the palette stage)
    A = field_asm()
    parts.append('    constant C_CB_UCN : integer := %d;' % len(A.prog))
    for i, o in enumerate(OUTS):
        parts.append('    constant C_CB_O_%s : integer := %d;' % (o, i))
    parts.append(vhd_table('C_CB_RF0', 256, 16, [A.init.get(i, 0) for i in range(256)]))
    w = uc_words(A)
    parts.append(vhd_table('C_CB_UC', 256, 57, w + [0] * (256 - len(w))))
    parts.append('    constant C_CB_LPC : integer := %d;' % A.lpc)
    parts.append('    function f_cb_kb7(d : unsigned(5 downto 0)) return unsigned;')
    parts.append('end package cabana_pkg;')
    parts.append('')
    parts.append('library ieee;')
    parts.append('use ieee.std_logic_1164.all;')
    parts.append('use ieee.numeric_std.all;')
    parts.append('package body cabana_pkg is')
    parts.append('    -- blob knee (Q7): round((45 - d)^2 / 180) for d < 45 (logic, not a ROM)')
    parts.append('    function f_cb_kb7(d : unsigned(5 downto 0)) return unsigned is')
    parts.append('    begin')
    parts.append('        case to_integer(d) is')
    kb = [round((45 - d) ** 2 / 180.0) if d < 45 else 0 for d in range(64)]
    for val in sorted(set(kb)):
        ds = [str(d) for d in range(64) if kb[d] == val]
        if val == 0:
            continue
        parts.append('            when %s => return to_unsigned(%d, 4);' % (' | '.join(ds), val))
    parts.append('            when others => return to_unsigned(0, 4);')
    parts.append('        end case;')
    parts.append('    end function;')
    parts.append('end package body cabana_pkg;')
    with open(os.path.join(HERE, "cabana_pkg.vhd"), "w") as f:
        f.write("\n".join(parts) + "\n")


if __name__ == "__main__":
    main()
