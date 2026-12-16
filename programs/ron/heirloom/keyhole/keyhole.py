#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
KEYHOLE v0.3.0 - build hook.  Writes keyhole_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  imodel.py (.heirloom_work/rb_keyhole) imports the same numbers and tables.

Fitted to the photo WIN_20220410_15_16_18 (1600 x 1200 = the centre 1440 x 1080 of the virtual 1920 x 1080 canvas,
canvas x = 240 + 0.9 photo x; see .heirloom_work/rb_keyhole/notes.md).  The picture is one scalar field read
through a palette, with four grey / striped elements on top:

  field   f = gd (R - 481.3 s) + camera bend,  R = sqrt(dx^2 + (dy / 2)^2) about (948.4 + sway, 1080 + 359.1 s)
          (concentric ellipses: least-squares fit to six traced band edges, rms 18 px), read through a warp
          f -> palette phase (anchors at the fitted edges 89.5, 212.3, 313.0, 377.9, 425.8 px, then 93.1 px per
          cycle).  Below f = 89.5 the salmon core and its orange / olive rim ramp.
  window  a bell-shaped key, half-width W(t) (33-point table), grey with slats
  camera  (v0.2.0) geometry only: the smooth camera signal bends the band field and the dome / shelf edges and
          modulates the window width and slat spacing per line and each tooth's length (held per tooth)
  teeth   zebra strands (22 px stripes) below the window, per-column hashed lengths, tapered tips, grown in
  dome    a white circle cap with grey bars at the lower left (the photo's coral strands were cut for fit)
  shelves bar stacks (18 lines per bar) at the lower corners, |x - 951| > 495, y >= 927

Package contents:
  integer constants C_KH_*       (see CONST below)
  C_KH_EXP2   256 x 16  round(32768 * 2^(i/256))
  C_KH_SQRT  1024 x 16  root | (slope - 8) << 12 : root = round(128 sqrt(M)), slope = round(64 (sqrt(64 M + 64) -
                        sqrt(64 M))), so 16 sqrt(64 M + d) ~= root + (d * slope) >> 8
  C_KH_WARP  1024 x 8   f = i - 64 px -> palette index (0..127 generic phase, 128..190 core / rim ramp)
  C_KH_DELTA  256 x 8   (128 used, padded so it maps to block RAM) equalising shift of the generic phase, sign | magnitude (bit 7 = negative):
                        q' = q +- (alpha * |delta|) >> 4
  C_KH_PAL    512 x 32  palette (s10 * 256 + index): Y | U << 10 | V << 20 (hardware convention u = Cr)
                        0..127 generic cycle, 128..190 ramp, 191 coral, 192..255 shelves (8 bars x 8)
  C_KH_WTAB   256 x 16  0..32: window half-width W (Q1 px, 10 bits) | dW << 10 (6-bit signed)
                        64..96: window base luma B (luma10 / 2, 9 bits) | dB << 9 (7-bit signed)
  C_KH_HASHL  256 x 8   tooth length (lines / 2 before the K3 scale) of tooth column c: LCL[tooth_hash(c) >> 5]
  C_KH_KQ      32 x 6   (v0.3.0) K5 shared steps: the band cycle's palette index q >> 2 -> warm (bit 5) & band (4..0)
  C_KH_KR      16 x 6   the core / rim ramp (index - 128) >> 2 -> warm & band
  C_KH_KS       8 x 6   the shelf bars -> warm & band
  C_KPAL      512 x 16  the shared K5 palette table (kpal_snippet, post13: the output scales luma 13/16 after it)
"""
import os
import math

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ photo palettes (RGB, outward phase 0..1)
GEN = [(0.00, (205, 100, 10)), (0.045, (150, 75, 10)), (0.06, (55, 50, 15)), (0.105, (35, 70, 10)),
       (0.12, (10, 120, 5)), (0.26, (5, 146, 8)), (0.385, (0, 140, 40)), (0.40, (2, 134, 102)),
       (0.445, (0, 118, 190)), (0.46, (0, 112, 242)), (0.60, (0, 88, 250)), (0.725, (12, 60, 252)),
       (0.74, (78, 10, 250)), (0.79, (120, 10, 245)), (0.80, (205, 10, 235)), (0.845, (215, 12, 150)),
       (0.86, (232, 20, 22)), (0.95, (215, 25, 15)), (1.00, (205, 100, 10))]
RAMP = [(-48, (255, 98, 92)), (-36, (255, 100, 80)), (-10, (255, 118, 32)), (0, (252, 127, 10)),
        (12, (228, 138, 1)), (24, (192, 150, 0)), (42, (140, 145, 25)), (60, (100, 128, 15)),
        (75, (50, 130, 4)), (89.5, (10, 120, 5))]
SHELF = [(164, 43, 1), (225, 0, 30), (155, 1, 254), (1, 79, 255), (1, 147, 254), (0, 230, 0), (205, 145, 1),
         (254, 98, 90)]
CORAL = (255, 98, 92)
NEON_GEN = [(0.00, (255, 40, 170)), (0.05, (120, 10, 80)), (0.06, (0, 0, 0)), (0.11, (0, 0, 0)),
            (0.12, (150, 255, 0)), (0.385, (120, 230, 0)), (0.40, (0, 0, 0)), (0.455, (0, 0, 0)),
            (0.46, (0, 235, 255)), (0.725, (0, 200, 255)), (0.74, (0, 0, 0)), (0.795, (0, 0, 0)),
            (0.80, (255, 40, 200)), (0.95, (255, 0, 120)), (1.00, (255, 40, 170))]
NEON_RAMP = [(-48, (0, 0, 0)), (-12, (0, 0, 0)), (0, (255, 40, 170)), (30, (255, 40, 170)), (50, (40, 0, 30)),
             (70, (0, 0, 0)), (82, (0, 0, 0)), (89.5, (150, 255, 0))]
NEON_SHELF = [(255, 40, 170), (0, 0, 0), (0, 235, 255), (0, 0, 0), (150, 255, 0), (0, 0, 0), (255, 0, 120),
              (0, 0, 0)]
NEON_CORAL = (0, 235, 255)
# band boundaries of the generic cycle (phase): Or, Dk, Gr, Tl, Bl, Vi, Mg, Rd
BOUNDS = [0.0, 0.06, 0.12, 0.40, 0.46, 0.74, 0.80, 0.86, 1.0]

# ------------------------------------------------------------------ field warp (look/cfit.py anchors)
WA = [89.5, 212.3, 313.0, 377.9, 425.8]
WP = [0.12, 0.40, 0.74, 1.40, 1.74]
OUTER = 93.1
RAMP_LO, RAMP_HI = -48.0, 89.5

# window half-width profile (canvas px at s2 = 1) and base luma (8-bit) over t = (y - top) / height
WPROF = [(0.0, 122), (0.06, 134), (0.28, 138), (0.34, 150), (0.40, 178), (0.46, 198), (0.53, 212), (0.62, 224),
         (0.72, 233), (0.84, 243), (0.92, 252), (1.0, 258)]
BPROF = [(0.0, 62), (0.38, 66), (0.50, 120), (0.90, 172), (1.0, 168)]

LCL = [0, 22, 48, 70, 92, 112, 132, 156]          # tooth length classes (px at K3 = 50 %)

CONST = dict(
    AX=1897,        # arch axis, h (2 x 948.4)
    CY0=17280,      # 16 x 1080: arch centre y (Q4 lines) = CY0 + (CYS x s) >> 12
    CYS=5745,       # 16 x 359.1
    RHO=1925,       # 4 x 481.3: gd s rho0 in quarter px = (gs x RHO) >> 12
    C9=640,        # S9 offset c = 320 s px = (C9 x s) >> 12 h
    TOP2=2160,      # window top (half-lines) = TOP2 - (2100 x sw) >> 12
    TOPS=2100,
    HGT=1038,       # window height (half-lines) = (HGT x s2sw) >> 12
    WX=960,         # window x = 960 + ((drift - 2) x sw) >> 12
    WBH=516,        # window bottom half-width (h): hwb_h = (WBH x s2sw) >> 12   (2 x 258)
    T4A=1100, T4B=278,   # dome top (px, s = 1) = 1100 - (278 x k4e) >> 9 ; rd = 1029 - t4 / 2
    DCX=383,        # dome centre x = 960 - (383 x s) >> 12 (577.5 at s = 1)
    CTOP=105,       # coral top = dome top + (105 x s) >> 12
    CRX=1843,       # coral right limit = dcx + (rd' x 1843) >> 12  (0.45 rd)
    DBK=1425,       # 65536 / 46: dome bar period 46 lines (x s)
    DBO=111150,     # 78 x 1425: bar phase offset
    DBW=21375,      # 15 x 1425: bar width
    DB95=95,        # bars start 95 s below the dome top
    SHY=927,        # shelf top line
    SHX=1902,       # shelf centre (h)
    SHE=990,        # shelf half gap (h) = 2 x 495
    SPG=1820,       # shelf bar phase per line, eighths of a bar: (gd x 1820) >> 12 Q12 (18 lines per bar)
    YT=849, YB=198,  # teeth zebra luma
    YD=875, YDB=579,  # dome white / bar luma
    SL1=137, SL2=75,  # slat darkening
    SO1=57016,      # slat phase offsets (0.87, 0.5): the window's top, t = 0.42 and bottom sit mid-gap
    SO2=32768,
    SHN=153,        # frame bottom - shelf top (lines)
    FB=212,         # S7 Banded: the linear cycle replaces the warp below f = 212 px (core, rim and the wide green)
    # camera (v0.2.1): one sharp one-sided signal, dark below the last field's mean: stored S = min(max((256 mean - m1)
    # >> 2, 0), CAMD) (units of 4 v), slew-limited (x per cell, y per line); bend = (a kb) >> 7 quarter px of f, push
    # P = 2 min((a kp) >> 9, 255) h, a = h2 >> 5 (the stream's second horizontal pole)
    CAMB=25400,     # bend scale (x gd): kb = 2L (gd CAMB >> 15) >> 16 (99 at 100 %, gd 1: the peak bend 92 px)
    CAMP=286,       # push scale: kp = 2L x 286 >> 12 (142 at 100 %: the peak push 132 px)
    CAMD=3840,      # saturation: 60 luma below the mean (units of 4 v)
    CBX=4439,       # x slew per cell (q xs 4439) >> 16: 0.42 px of bend per virtual px
    CBP=10569,      # y slew per line, falling (pinch): (q ((ys 10569) >> 8)) >> 19: 0.5 px per virtual line
    CAMA=415,       # stream read-ahead 1 + A, A = 3 + (2L (6 - xs) x 415) >> 18 cells (half the x ramp of D + the h-poles' lag)
    PMAX=511,       # |P| clamp (h)
    FLW=16,         # window half-width floor (h) under the camera push
    FLD=16,         # dome half-width floor (h)
    FLT=16,         # tooth length floor (lines at K3 50 %); teeth never exceed 254
    # slat swell (duty) from the latched window push P: q = P clamped to -PD .. PU, the slat threshold moves by q << 8
    # phase units, so the slats grow / thin at their lower end and never reach the region boundaries (window top /
    # neck-body / bottom), which sit mid-gap; PD keeps every slat at 6 lines or more
    SL1T=11469, PU1=93, PD1=25,      # neck slats: ph1 < 11469 (14 of 80 lines)
    SL2T=19418, PU2=45, PD2=18,      # body slats: ph2 < 19418 (8 of 27 lines)
)


def exp2_rom():
    return [round(32768 * 2 ** (i / 256)) for i in range(256)]


def sqrt_rom():
    out = []
    for M in range(1024):
        root = min(4095, round(128 * math.sqrt(M)))
        sl = round(64 * (math.sqrt(64 * M + 64) - math.sqrt(64 * M)))
        sl = min(16, max(8, sl))
        out.append(root | ((sl - 8) << 12))
    return out


def warp_phase(f):
    """photo phase (cycles) of the field value f (canvas px from the core edge), f >= WA[0]"""
    xs, ys = WA, WP
    d = [(ys[i + 1] - ys[i]) / (xs[i + 1] - xs[i]) for i in range(len(xs) - 1)]
    m = [0.0] * len(xs)
    m[0] = d[0]; m[-1] = 1.0 / OUTER
    for i in range(1, len(xs) - 1):
        m[i] = 2.0 / (1.0 / d[i - 1] + 1.0 / d[i])
    if f >= xs[-1]:
        return ys[-1] + (f - xs[-1]) / OUTER
    k = 0
    while k < len(xs) - 2 and f >= xs[k + 1]:
        k += 1
    h = xs[k + 1] - xs[k]; t = (f - xs[k]) / h
    h00 = 2 * t ** 3 - 3 * t ** 2 + 1; h10 = t ** 3 - 2 * t ** 2 + t; h01 = -2 * t ** 3 + 3 * t ** 2; h11 = t ** 3 - t ** 2
    return h00 * ys[k] + h10 * h * m[k] + h01 * ys[k + 1] + h11 * h * m[k + 1]


def warp_rom():
    out = []
    for i in range(1024):
        f = i - 64 + 0.5
        if f < RAMP_LO:
            out.append(128)
        elif f < RAMP_HI:
            out.append(128 + min(62, int((f - RAMP_LO) * 63 / (RAMP_HI - RAMP_LO))))
        else:
            out.append(int(math.floor(128 * (warp_phase(f) % 1.0))) & 127)
    return out


def lin_k():
    """phase constants of the linear phase lin = (f4 + f4 >> 2 + f4 >> 3) >> 2 (1.375 per px): Kc continues the
    warp at f = 960, Kb continues it inward from f = 212 (S7 Banded)"""
    def lin(f4):
        return (f4 + (f4 >> 2) + (f4 >> 3)) >> 2
    kc = (int(math.floor(128 * (warp_phase(960.0) % 1.0))) - lin(3840)) & 127
    kb = (int(math.floor(128 * (warp_phase(212.0) % 1.0))) - lin(848)) & 127
    return kc, kb


def delta_rom():
    """q' = q + delta: maps EQUAL-width bands (16 phases each) onto the photo's band boundaries"""
    B = [b * 128 for b in BOUNDS]
    out = []
    for q in range(128):
        b = q >> 4
        e = B[b] + (q + 0.5 - 16 * b) * (B[b + 1] - B[b]) / 16.0
        out.append(int(round(e - (q + 0.5))))
    return out


def _interp(stops, t):
    for i in range(len(stops) - 1):
        a, ca = stops[i]; b, cb = stops[i + 1]
        if t <= b:
            u = 0.0 if b == a else (t - a) / (b - a)
            return [ca[j] + (cb[j] - ca[j]) * u for j in range(3)]
    return list(stops[-1][1])


def _hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return round(64 + y * 876), round(512 + cr * 896), round(512 + cb * 896)


def pal_rom():
    out = []
    for gen, ramp, shelf, coral in ((GEN, RAMP, SHELF, CORAL), (NEON_GEN, NEON_RAMP, NEON_SHELF, NEON_CORAL)):
        cols = []
        for q in range(128):
            cols.append(_interp(gen, (q + 0.5) / 128))
        for r in range(63):
            cols.append(_interp(ramp, RAMP_LO + (r + 0.5) * (RAMP_HI - RAMP_LO) / 63))
        cols.append(list(coral))
        for sp in range(64):
            cols.append(list(shelf[sp >> 3]))
        for c in cols:
            y, u, v = _hw10(c)
            out.append(y | (u << 10) | (v << 20))
    return out


def wtab_rom():
    def prof(tab, t):
        for i in range(len(tab) - 1):
            a, va = tab[i]; b, vb = tab[i + 1]
            if t <= b:
                return va + (vb - va) * (t - a) / (b - a)
        return tab[-1][1]
    W = [round(2 * prof(WPROF, i / 32)) for i in range(34)]
    Bv = [round((64 + prof(BPROF, min(1.0, i / 32)) * 876 / 255) / 2) for i in range(34)]
    out = [0] * 256
    for i in range(33):
        dw = W[i + 1] - W[i] if i < 32 else 0
        db = Bv[i + 1] - Bv[i] if i < 32 else 0
        assert -32 <= dw < 32 and -64 <= db < 64, (i, dw, db)
        out[i] = W[i] | ((dw & 63) << 10)
        out[64 + i] = Bv[i] | ((db & 127) << 9)
    return out


def tooth_hash(c):
    """per-column hash (8 bits) of the tooth column index c (0..255); the length class is its TOP 3 bits (the low
    bits repeat every 8 columns: only the carries mix)"""
    h = (c * 37 + 0x5A) & 255
    h = (h ^ ((h << 3) & 255)) & 255
    return (h + ((c << 5) & 255) + 11) & 255


# ------------------------------------------------------------------ K5 shared steps (v0.3.0): keyed on the index
# The shared steps 2..9 read C_KPAL (slot & warm & band) with a code taken from the program's own palette index, not
# from the output luma: the photo's bands sit at nearly one luma (green, teal, blue, magenta and red all at Y 0.31 -
# 0.36), so a luma recolour would wash the arch into two tones.  Each photo band gets its own place on the shared
# ramps (dark ground .. A / B .. light), in the photo's order, with steps inside the wide green and blue bands; the
# core is the lightest colour, its rim runs down the warm ramp to the green band's level; plain greys (S8 Mono) take
# their luma on the warm ramp, as in yolk.  W = warm ramp (bit 5), C = cool.
def _w(b):
    return 32 | b


def _c(b):
    return b


KQ = ([_w(26), _w(24)] + [_w(4), _w(3)]                                   # orange 0..7, dark olive 8..15
      + [_c(b) for b in (9, 10, 11, 12, 13, 13, 14, 14, 14)]                # green 16..51
      + [_c(22), _c(22)]                                                    # teal 52..59
      + [_c(b) for b in (12, 11, 10, 9, 8, 8, 7, 6, 6)]                     # blue 60..95
      + [_w(7), _w(8)] + [_w(13), _w(14)]                                   # violet 96..103, magenta 104..111
      + [_w(18), _w(19), _w(19), _w(20)])                                   # red 112..127
KR = [_w(b) for b in (31, 31, 30, 28, 26, 26, 24, 21, 18, 15, 12, 9, 6, 4)] + [_c(5), _c(8)]   # core .. green
KS = [_w(6), _w(15), _w(10), _c(7), _c(20), _c(13), _w(25), _w(30)]       # dark red, red, violet, blue, azure,
#                                                                          green, orange, salmon
assert len(KQ) == 32 and len(KR) == 16 and len(KS) == 8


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


# ------------------------------------------------------------------ field machine (vblank register machine)
# One instruction: res = post(K +- (A x B) >> sh), A from the register file (or a load source), B and K from the
# register file (16-bit words), floor shifts, a 34-bit result; optional write-back of the low 16 bits and an output
# register (a slice of res).  EXP: res = EXP2[e & 255] >> (3 - (e >> 8)) (nm: the raw mantissa); DIV: res =
# floor(2^sh / A) (restoring, 24-bit quotient).  The VHDL machine (keyhole.vhd p_fm) implements exactly this.
OP_MAC, OP_LDM, OP_EXP, OP_DIV = 0, 1, 2, 3
AM_S, AM_U, AM_ABS = 0, 1, 2
POST_LIM = {2: 15, 3: 255, 4: 1023, 5: 1024, 6: 4096, 7: 63}
LD_SRC = ['K1', 'K2', 'K3', 'K4', 'K5', 'K6', 'P12', 'FC', 'SUM', 'RC', 'XS', 'SD', 'C9K', 'YS']
OUTS = ['NONE', 'GLIDE', 'OFF', 'OFFM8', 'ALPHA', 'MM', 'D0', 'DD', 'DDJ', 'AXC2', 'SLH', 'SRH', 'CRHO', 'CPH0',
        'COL0', 'KP', 'KB', 'MEAN', 'ZF', 'CY4', 'A', 'TOP2', 'WB2', 'DCY', 'DTOP', 'INVH', 'INVT',
        'HON', 'TON', 'S2SW', 'WXH', 'HWBH', 'SL1K', 'SL2K', 'DCXH', 'RD2', 'CDB', 'DB95', 'SPG', 'NB',
        'BX', 'BYP', 'BYS', 'AB']
GLIDE_INIT = dict(G1=512 * 8, G2=512 * 8, G3=512 * 8, G4=512 * 8, G5=358 * 8, G6=1023 * 8, GP=512 * 8)
INC = [27, 37, 44, 57, 64, 78, 98, 105]          # LFO phase steps per field (x 2^-16 cycles)
LFOS = [('OFFV', 6), ('SWAY', 2), ('OP', 3), ('OK2', 2), ('DRIFT', 3), ('DRIP', 3), ('OK4', 2), ('SLIDE', 3)]
WRAP_OK = {'PH'}                                  # registers read back as a 16-bit wrap on purpose


class Asm:
    def __init__(self):
        self.addr = {}        # name -> RF address (constants are '#<value>')
        self.init = {}        # address -> initial word
        self.prog = []
        self._a(None, 0)      # address 0 = constant 0 (also 'no write')

    def _a(self, name, val=None):
        key = name if name is not None else '#0'
        if key not in self.addr:
            n = len(self.addr)
            assert n < 128, 'register file full'
            self.addr[key] = n
            self.init[n] = (val or 0) & 0xFFFF
        return self.addr[key]

    def opnd(self, x):
        if x is None or (isinstance(x, int) and x == 0):
            return 0
        if isinstance(x, int):
            assert -32768 <= x <= 65535, x
            return self._a('#%d' % x, x)
        return self._a(x, GLIDE_INIT.get(x, 0))

    def ins(self, op, d, a, b=0, k=0, sh=0, am=AM_S, ng=0, nm=0, post=0, o=None):
        aa = LD_SRC.index(a) if op == OP_LDM else self.opnd(a)
        self.prog.append(dict(op=op, a=aa, b=self.opnd(b), k=self.opnd(k), d=self.opnd(d) if d else 0, sh=sh,
                              am=am, ng=ng, nm=nm, post=post, o=OUTS.index(o) if o else 0,
                              names=(d, a, b, k)))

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

    def div(self, a, n, o=None, d=None):
        self.ins(OP_DIV, d, a, sh=n, am=AM_U, o=o)


def field_asm():
    """the field program: glide, LFO bank, every per-field constant of the arch, window, teeth, dome, shelves and
    camera (the same integer arithmetic as the float design; .heirloom_work/rb_keyhole/imodel.py runs it through
    field_run)"""
    C = all_consts()
    A = Asm()
    for g in GLIDE_INIT:
        A.opnd(g)
    # knob glide (Q3): g -= (g - 8 knob) >> 3 (floor: settles with g >> 3 = knob)
    for g, src in (('G1', 'K1'), ('G2', 'K2'), ('G3', 'K3'), ('G4', 'K4'), ('G5', 'K5'), ('G6', 'K6'), ('GP', 'P12')):
        A.ldm('GT', src, b=8, ng=1, k=g)
        A.add(g, 'GT', sh=3, ng=1, k=g, o='GLIDE')
    # LFO bank: q = phase (signed 16), parabolic sine q (32767 - |q|) >> 13, depth x K5 (Q3)
    A.ldm('FC', 'FC')
    for i, (name, ex) in enumerate(LFOS):
        A.mac('PH', 'FC', INC[i], am=AM_U)
        A.add('PM', 'PH', am=AM_ABS, ng=1, k=32767, post=1)
        A.mac('SP', 'PH', 'PM', sh=13)
        A.mac(name, 'SP', 'G5', sh=18 + ex, o='OFF' if i == 0 else None)
    A.add(None, 'OFFV', k=-8, o='OFFM8')
    # knob + LFO, clamped
    A.add('PE', 'GP', sh=3, k='OP', post=4)
    A.add('K2E', 'G2', sh=3, k='OK2', post=4)
    A.add('K3E', 'G3', sh=3, k='DRIP', post=4)
    A.add('K4E', 'G4', sh=3, k='OK4', post=4)
    # exponents: es = e - (13 max(e, 0)) >> 5 (P12 above 50 % at 19/32 slope), eg = e1 - max(e1, 0) >> 2
    A.add('E', 'PE', k=-512)
    A.add('EP', 'E', post=1)
    A.mac('ES', 'EP', 13, sh=5, ng=1, k='E')
    A.add('E1', 'G1', sh=3, k=-512)
    A.add('EP', 'E1', post=1)
    A.add('EG', 'EP', sh=2, ng=1, k='E1')
    A.add(None, 'E1', sh=4, k=-8, post=2, o='ALPHA')
    A.add('PM', 'ES', k='EG')
    A.add('SP', 'ES', ng=1)
    A.exp('S', 'ES')
    A.exp('GD', 'EG')
    A.exp('MM', 'EG', raw=1, o='MM')
    A.exp('GS', 'PM')
    A.exp('INVS', 'SP')
    # arch: T = G2 (dx^2 + 2 c |dx| + dy^2) as a second-order DDA
    A.mac('G2', 'MM', 'MM', am=AM_U, sh=16)
    A.mac(None, 'S', C['CYS'], sh=12, k=C['CY0'], o='CY4')
    A.mac(None, 'GS', C['RHO'], sh=12, o='CRHO')
    A.ldm('C9', 'C9K', b='S', sh=12)
    A.ldm('XS', 'XS')
    A.ldm('X0', 'SD', b=480)
    A.add('AX', 'SWAY', k=C['AX'])
    A.add('ADX', 'X0', ng=1, k='AX')
    A.mac('PM', 'C9', 2, k='ADX')
    A.mac('SP', 'ADX', 'G2', sh=12)
    A.mac(None, 'SP', 'PM', am=AM_U, o='A')                       # c_A = res << 4
    A.add('PM', 'C9', k='ADX')
    A.mac('SP', 'PM', 2, ng=1, k='XS')
    A.mac('PM', 'SP', 'XS')
    A.mac(None, 'PM', 'G2', sh=8, o='D0')
    A.mac('XSQ', 'XS', 'XS')
    A.mac(None, 'XSQ', 'G2', sh=7, o='DD')
    A.mac('SP', 'XS', 2)
    A.mac('PM', 'C9', 'SP', k='XSQ')
    A.mac(None, 'PM', 'G2', sh=7, o='DDJ')
    A.mac(None, 'XS', 2, ng=1, k='AX', o='AXC2')
    A.mac(None, 'SLIDE', 2, ng=1, k=C['SHX'] - C['SHE'], o='SLH')
    A.mac(None, 'SLIDE', 2, k=C['SHX'] + C['SHE'], o='SRH')
    # window
    A.add('SW', 'S', post=6)
    A.mac('S2SW', 'K2E', 'SW', sh=9, o='S2SW')
    A.mac('TOP2', 'SW', C['TOPS'], sh=12, ng=1, k=C['TOP2'], o='TOP2')
    A.mac('HGT2', 'S2SW', C['HGT'], sh=12)
    A.add(None, 'HGT2', k=-17, o='HON')
    A.div('HGT2', 24, o='INVH')
    A.add(None, 'HGT2', k='TOP2', o='WB2')
    A.add('GT', 'DRIFT', k=-2)
    A.mac('WXV', 'GT', 'SW', sh=12, k=C['WX'], o='WXH')          # c_wxh = res << 1
    A.mac(None, 'S2SW', C['WBH'], sh=12, o='HWBH')
    A.add('CL', 'S2SW', k=-1024, post=5)
    A.mac(None, 'CL', C['SL1'], sh=10, o='SL1K')
    A.add('CL', 'S2SW', k=-2048, post=5)
    A.mac(None, 'CL', C['SL2'], sh=10, o='SL2K')
    # teeth lengths
    A.mac('K3SQ', 'K3E', 'K3E', sh=4)
    A.mac('PM', 'K3SQ', 'K3SQ', am=AM_U, sh=16)
    A.mac('S3SW', 'PM', 'SW', am=AM_U, sh=12)
    A.add(None, 'S3SW', am=AM_U, k=-2, o='TON')
    A.div('S3SW', 20, o='INVT')
    # dome
    A.mac('T4', 'K4E', C['T4B'], sh=9, ng=1, k=C['T4A'])
    A.add('PM', 'T4', sh=1, ng=1, k=1029)
    A.add('SP', 'T4', sh=1, k=-51)
    A.mac('RDS', 'PM', 'S', sh=12)
    A.mac('DCY', 'SP', 'S', sh=12, k=1080, o='DCY')
    A.mac('GT', 'S', C['DCX'], sh=12, ng=1, k=960)
    A.mac(None, 'GT', 2, o='DCXH')
    A.add(None, 'RDS', ng=1, k='DCY', o='DTOP')
    A.mac(None, 'RDS', 'RDS', o='RD2')                            # c_rd2 = res << 2
    A.mac(None, 'INVS', C['DBK'], sh=12, o='CDB')
    A.mac(None, 'S', C['DB95'], sh=12, o='DB95')
    # shelves, camera
    A.mac('SPG', 'GD', C['SPG'], sh=12, o='SPG')
    A.mac(None, 'SPG', C['SHN'], sh=15, o='NB')
    # camera law (K + K^2 / 1024) / 2 (as 2L, 0..2045): bend gain kb = 2L x gd x CAMB >> 31 (f units, follows the
    # band density), push gain kp = 2L x CAMP >> 12, both clamped to 8 bits; the slews follow 1 / kb (fixed in px of
    # bend): q = 2^21 / max(2L, 160), x per cell = (q xs CBX) >> 16, y per line falling = (q ((ys CBP) >> 8)) >> 19, rising
    # 9/16 of that (units of 4 v); the stream reads 4 + (2L (6 - xs) CAMA) >> 18 cells ahead (6 - xs: about 24 / xs)
    A.add('KN6', 'G6', sh=3)
    A.mac('Q6', 'KN6', 'KN6', sh=10)
    A.add('L6', 'Q6', k='KN6')
    A.mac('GB', 'GD', C['CAMB'], sh=15)
    A.mac(None, 'L6', 'GB', sh=16, post=3, o='KB')
    A.mac(None, 'L6', C['CAMP'], sh=12, post=3, o='KP')
    A.add('GT', 'L6', ng=1, k=160, post=1)
    A.add('GT', 'GT', k='L6')
    A.div('GT', 21, d='Q6')
    A.mac('GT', 'XS', C['CBX'])
    A.mac(None, 'Q6', 'GT', sh=16, o='BX')
    A.ldm('GT', 'YS', b=C['CBP'], sh=8)
    A.mac('GT', 'Q6', 'GT', sh=19, o='BYP')
    A.add('Q6', 'GT', sh=4)
    A.add(None, 'GT', sh=1, k='Q6', o='BYS')
    A.add('GT', 'XS', ng=1, k=6)
    A.mac('Q6', 'L6', 'GT')
    A.mac(None, 'Q6', C['CAMA'], sh=18, k=4, post=7, o='AB')
    A.ldm('RC', 'RC')
    A.ldm(None, 'SUM', b='RC', sh=20, post=3, o='MEAN')
    # zebra phase at (x0, line 0) = (x0 + 176 + drip) mod 44; tooth column / phase at pixel 0 = (x0 + 6144 - wxh)
    # div / mod 96 (reciprocal products, exact over the ranges: field_run checks)
    A.add('N', 'X0', k=176)
    A.add('N', 'DRIP', k='N')
    A.mac('Q', 'N', 23832, sh=20)
    A.mac(None, 'Q', 44, ng=1, k='N', o='ZF')
    A.add('N', 'X0', k=6144)
    A.mac('N', 'WXV', 2, ng=1, k='N')
    A.mac('Q', 'N', 10923, sh=20, o='COL0')
    A.mac(None, 'Q', 96, ng=1, k='N', o='CPH0')
    return A


def _s16(v):
    v &= 0xFFFF
    return v - 65536 if v >= 32768 else v


def ins_clocks(i, sh=None):
    """clocks of one instruction in keyhole.vhd p_fm (DEC RB RK LA LB, then the unit, ADD, (P1 P2), WR)"""
    post = 2 if i['post'] else 0
    if i['op'] == OP_DIV:
        return 5 + i['sh'] + 1 + 1
    if i['op'] == OP_EXP:
        return 5 + 3 + (sh or 0) + 1 + 1 + post + 1
    return 5 + (0 if i['nm'] else 16) + (i['sh'] if sh is None else sh) + 1 + 1 + post + 1


def field_run(ld, snap=True, check=True, A=None):
    """run the field program; ld = load sources (LD_SRC names).  Returns (outputs by OUTS name, register values by
    name, clocks).  snap: the glide jumps (the sim copy's C_SNAP)."""
    A = A or field_asm()
    rf = [A.init.get(i, 0) for i in range(128)]
    true = {i: (_s16(v) if not k.startswith('#') else int(k[1:])) for k, i in A.addr.items() for v in [rf[i]]}
    name_of = {i: k for k, i in A.addr.items()}
    outs = {}
    clocks = 0
    E2 = exp2_rom()
    for ins in A.prog:
        op, a, b, k, sh = ins['op'], ins['a'], ins['b'], ins['k'], ins['sh']
        if snap and OUTS[ins['o']] == 'GLIDE':
            sh = 0

        def rd(adr, how):
            raw = rf[adr]
            v = _s16(raw) if how == 's' else raw if how == 'u' else abs(_s16(raw))
            if check and name_of[adr] not in WRAP_OK:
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
            P = q
        elif op == OP_EXP:
            e = rd(a, 's')
            assert -1024 <= e <= 1023, e
            octv = e >> 8
            man = E2[e & 255]
            esh = 0 if ins['nm'] else 3 - octv
            P = man >> esh
        else:
            if op == OP_LDM:
                Av = ld[LD_SRC[a]]
                assert 0 <= Av < 65536
            else:
                Av = rd(a, 'sua'[ins['am']])
            P = Av if ins['nm'] else Av * rd(b, 'u')
            P >>= sh
        K = rd(k, 's')
        res = K - P if ins['ng'] else K + P
        assert -(1 << 33) <= res < (1 << 33), (res, ins['names'])
        if ins['post'] == 1:
            res = max(res, 0)
        elif ins['post'] >= 2:
            res = min(max(res, 0), POST_LIM[ins['post']])
        if ins['d']:
            rf[ins['d']] = res & 0xFFFF
            true[ins['d']] = res
        o = OUTS[ins['o']]
        if o not in ('NONE', 'GLIDE'):
            outs[o] = res
            if o == 'MM':
                outs['KK'] = octv
        clocks += ins_clocks(ins, esh if op == OP_EXP else sh)
    vals = {k: true[i] for k, i in A.addr.items() if not k.startswith('#')}
    return outs, vals, clocks


def uc_words(A):
    out = []
    for i in A.prog:
        w = (i['op'] | (i['a'] << 2) | (i['b'] << 9) | (i['k'] << 16) | (i['d'] << 23) | (i['sh'] << 30)
             | (i['am'] << 35) | (i['ng'] << 37) | (i['nm'] << 38) | (i['post'] << 39) | (i['o'] << 42))
        out.append(w)
    return out


def all_consts():
    c = dict(CONST)
    c['KC'], c['KB'] = lin_k()
    return c


def main():
    parts = ['-- generated by keyhole.py: do not edit',
             'library ieee;', 'use ieee.std_logic_1164.all;', '',
             'package keyhole_pkg is']
    for k, v in all_consts().items():
        parts.append('    constant C_KH_%s : integer := %d;' % (k, v))
    parts.append(vhd_table('C_KH_EXP2', 256, 16, exp2_rom()))
    parts.append(vhd_table('C_KH_SQRT', 1024, 16, sqrt_rom()))
    parts.append(vhd_table('C_KH_WARP', 1024, 8, warp_rom()))
    parts.append(vhd_table('C_KH_DELTA', 256, 8, [(128 | -d) if d < 0 else d for d in delta_rom()] + [0] * 128))
    parts.append(vhd_table('C_KH_PAL', 512, 32, pal_rom()))
    parts.append(vhd_table('C_KH_WTAB', 256, 16, wtab_rom()))
    parts.append(vhd_table('C_KH_HASHL', 256, 8, [LCL[tooth_hash(c) >> 5] for c in range(256)]))
    parts.append(vhd_table('C_KH_KQ', 32, 6, KQ))
    parts.append(vhd_table('C_KH_KR', 16, 6, KR))
    parts.append(vhd_table('C_KH_KS', 8, 6, KS))
    parts.extend(kpal_vhdl(True))
    A = field_asm()
    parts.append('    constant C_KH_UCN : integer := %d;' % len(A.prog))
    for i, o in enumerate(OUTS):
        parts.append('    constant C_KH_O_%s : integer := %d;' % (o, i))
    parts.append(vhd_table('C_KH_RF0', 128, 16, [A.init.get(i, 0) for i in range(128)]))
    w = uc_words(A)
    parts.append(vhd_table('C_KH_UC', 256, 48, w + [0] * (256 - len(w))))
    parts.append('end package keyhole_pkg;')
    with open(os.path.join(HERE, "keyhole_pkg.vhd"), "w") as f:
        f.write("\n".join(parts) + "\n")


if __name__ == "__main__":
    main()
