#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
WORLDLINE v0.1.0 - build hook.  Writes worldline_pkg.vhd next to this file (pure python, no numpy: the builder runs
it with the system python3).  The integer model (.tenbit_work/rb_worldline/imodel.py) imports the same tables.

Package contents:
  C_WL_PAL   512 x 32   palette {Y, U, V, 00}: index = palette (S10) x 256 + sign x 128 + level (|u| in 1/128ths)
  C_WL_MROM  256 x 32   per-mode constants: word 16 t + j, t = the timing ID (registers_in(8)), j = MROM_KEYS
  C_WL_HANN  32 x 10    the rising half of the drive pulse (sin^2), the falling half mirrored
  C_WL_BUMP  256 x 8    the lens profile 255 exp(-rho), rho = i / 64
  C_WL_EXP2  64 x 16    32768 x 2^(i / 64)
  C_WL_SIN   64 x 8     127 sin(2 pi i / 256), quarter wave (i = 0 .. 63)
  C_WL_AMP   64 x 8     the emitter amplitude for n emitters, 256 x 0.5 n^-0.35, n = 1 + i / 4
  C_WL_INV   64 x 9     the medium tint's 1 / c2g: 255 x 64 x 1024 / (16 i + 8)^2, capped
  C_WL_EMIT  32 x 32    the emitter table: word 16 m + r (m = 0 Open, 1 Mirror; r = rank left to right):
                        {k (4), base (16, fraction of the width, Q16), drift sign (1), drift LFO index (4)}
  C_WL_K     the ground colour (blank)
Colours are in the hardware convention (U register = Cr, V register = Cb).  Luma is pre-scaled 16/13 for the
shell's 13/16 output scale (capped at 940).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PHI = 0.6180339887498949

# ---------------------------------------------------------------- colour
SONAR = dict(ground=(3, 8, 22), crest=(0, 190, 255), trough=(255, 135, 10), hot=(255, 250, 238))
LOOM = dict(ground=(232, 224, 206), crest=(205, 18, 70), trough=(10, 80, 170), hot=(40, 12, 50))
# medium tint per palette: (dY, dCr, dCb) at full tint (added after the palette, luma pre-scaled)
TINT_RGB = {0: (10, 46, 70), 1: (-40, -36, -20)}


def rgb_to_hw10f(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def prescale(yuv):
    """the output luma scale toward black (13/16 of the excursion, the HD HDMI bar fix) folded into the palette"""
    y, u, v = yuv
    y2 = 64 + (y - 64) * 13.0 / 16.0
    y2 = int(round(min(777, max(64, y2))))
    return (y2, int(round(min(1023, max(0, u)))), int(round(min(1023, max(0, v)))))


def word(yuv):
    y, u, v = yuv
    return (y << 22) | (u << 12) | (v << 2)


def _smooth(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3 - 2 * x)


def pal_rgb(s10, sgn, lvl, cont=0):
    """level lvl (0 .. 63) = |u| in 1/80ths (|u| = 0.8 at level 64)"""
    pal = SONAR if s10 == 0 else LOOM
    a = (lvl + 0.5) / 64.0 * 0.8
    G = pal['ground']
    C = pal['crest' if sgn == 0 else 'trough']
    H = pal['hot']
    if cont == 0:
        glow = min(1.0, a / 0.42) ** 0.8
        core = _smooth((a - 0.21) / 0.06)
        hh = _smooth((a - 0.55) / 0.25)
        col = [G[i] + (C[i] * 0.5 - G[i]) * glow * (1 - core) for i in range(3)]
        col = [col[i] + (C[i] - col[i]) * core for i in range(3)]
        col = [col[i] + (H[i] - col[i]) * hh for i in range(3)]
    else:
        # iso-amplitude lines every 0.11 of |u| (about 0.045 wide), the bands between them faintly filled
        ph = a / 0.11
        d = abs(ph - round(ph)) * 0.11
        line = min(1.0, max(0.0, 1.0 - (d - 0.017) / 0.012)) if round(ph) >= 1 else 0.0
        band = min(1.0, max(0.0, math.floor(ph) / 6.0))
        fk = (0.10 + 0.25 * band) if a > 0.06 else 0.0
        fill = [G[i] + (C[i] - G[i]) * fk for i in range(3)]
        hk = _smooth((a - 0.5) / 0.3)
        lc = [C[i] + (H[i] - C[i]) * hk for i in range(3)]
        col = [fill[i] + (lc[i] - fill[i]) * line for i in range(3)]
    return [min(255.0, max(0.0, c)) for c in col]


def palette():
    """512 words: index = S10 x 256 + S8 x 128 + sign x 64 + level"""
    out = []
    for s10 in (0, 1):
        for cont in (0, 1):
            for sgn in (0, 1):
                for lvl in range(64):
                    out.append(word(prescale(rgb_to_hw10f(pal_rgb(s10, sgn, lvl, cont)))))
    return out


def tint_consts(s10):
    """(dY prescaled, dU, dV) x 256 at full tint, relative to the ground"""
    G = (SONAR if s10 == 0 else LOOM)['ground']
    T = TINT_RGB[s10]
    a = prescale(rgb_to_hw10f(G))
    b = rgb_to_hw10f(tuple(min(255, max(0, G[i] + T[i])) for i in range(3)))
    b = (64 + (b[0] - 64) * 16.0 / 13.0, b[1], b[2])
    return tuple(int(round((b[i] - a[i]))) for i in range(3))


def ground_word(s10=0):
    return word(prescale(rgb_to_hw10f((SONAR if s10 == 0 else LOOM)['ground'])))


# ---------------------------------------------------------------- per-mode constants
def mode_class(tid):
    """(name, s (vlines per row), k (virtual cells per cell), cell DDA increment (Q16 per px), x0 (virtual cells),
    lines per field)"""
    if tid == 0:
        return '480i', 1138 / 256.0, 1138 / 256.0, 14744, 120, 240
    if tid == 4:
        return '480p', 2.25, 2.25, 29127, 120, 480
    if tid == 8:
        return '576i', 3.75, 3.75, 17476, 120, 288
    if tid == 12:
        return '576p', 1.875, 2.0, 32768, 120, 576
    if tid in (5, 6, 14):
        return '720p', 1.5, 1.5, 32768, 0, 720
    if tid in (1, 2, 10):
        return '1080i', 2.0, 2.0, 16384, 0, 540
    return '1080p', 1.0, 1.0, 32768, 0, 1080


INV_R = 65536.0 / 380.0      # lens radius 380 vpx


def mode_consts(tid):
    nm, s, k, inc, x0, lines = mode_class(tid)
    sd = x0 != 0
    width = 720 if sd else (1280 if nm == '720p' else 1920)
    ncells = -(-width * inc // 65536)
    spwc = {'1080p': 0}.get(nm, 2 if nm in ('480i', '576i') else 1)
    return dict(
        INC=inc,
        S8=int(round(s * 256)),
        K8=int(round(k * 256)),
        KINV=int(round(65536 / k)),
        X016=16 * x0,
        GS=int(round(328 * s)),                                    # decay: g16 = k4sq x GS >> 10
        DQS=int(round(s * (1 << 24) / 260.0)),                      # dq24 = EXP2 x DQS >> (15 - ei)
        X0=x0,
        HW=2 if k <= 2.0 else 3,                                    # cavity mirror half-width (virtual cells)
        SPWC=spwc,
        R=int(round((1 << 24) / ((width // 8) * lines))),           # camera mean: 2^24 / cells per field
        VSH={'480i': 4, '576i': 4, '480p': 5, '576p': 5, '1080i': 5}.get(nm, 6),
        NC=ncells,
        XR=480 - x0,
        WM1=width - 1,
        PAD=0,
    )


MROM_KEYS = ["INC", "S8", "K8", "KINV", "X016", "GS", "DQS", "X0", "HW", "SPWC", "R", "VSH", "NC", "XR", "WM1", "PAD"]


def mrom():
    out = []
    for t in range(16):
        mc = mode_consts(t)
        for j in range(16):
            out.append(mc[MROM_KEYS[j]] & 0xFFFFFFFF)
    return out


# ---------------------------------------------------------------- small tables
def hann():
    return [int(round(1023 * math.sin(math.pi * (i + 0.5) / 64) ** 2)) for i in range(32)]


def bump():
    """255 exp(-(4 i / 380)^2): the lens / horizon profile, index = distance in units of 4 virtual px (lines)"""
    return [int(round(255 * math.exp(-(4.0 * i / 380.0) ** 2))) if i < 255 else 0 for i in range(256)]


def exp2():
    return [int(round(32768 * 2 ** (i / 64.0))) for i in range(64)]


def sin_q():
    return [int(round(127 * math.sin(2 * math.pi * i / 256.0))) for i in range(64)]


def amp():
    return [min(255, int(round(420 * 0.5 * (1 + i / 4.0) ** -0.35))) for i in range(64)]


def inv():
    out = []
    for i in range(64):
        c = (16 * i + 8) / 1024.0
        out.append(min(511, int(round(255 * 64 / max(1e-6, c * c * 1024) * 1.0))))
    return out


def _hash01(i):
    i = (i * 0x9E3779B1 + 0x7F4A7C15) & 0xFFFFFFFF
    i ^= i >> 15
    i = (i * 0x2C1B3C6D) & 0xFFFFFFFF
    i ^= i >> 12
    return (i & 0xFFFF) / 65536.0


def emitters_static():
    """per layout L = S7 (0 Mirror: mirror pairs about the centre, 1 Open: golden-ratio positions): the 16 emitters
    sorted left to right: (k, base Q16 of the width, drift sign, drift LFO index)"""
    out = []
    for L in (0, 1):
        em = []
        for k in range(16):
            if L == 0:
                j = (k + 1) // 2
                d = ((j * PHI) % 1.0) * 0.48 if j else 0.0
                base = 0.5 + (d if k % 2 == 0 else -d)
                sg = 0 if k % 2 == 0 else 1
                li = j
            else:
                base = (0.5 + k * PHI) % 1.0
                sg = 0
                li = k
            em.append((base, k, sg, li))
        em.sort()
        for base, k, sg, li in em:
            out.append((k, int(round(base * 65536)) & 0xFFFF, sg, li))
    return out


def emit_rom():
    return [(k << 28) | (b << 12) | (sg << 11) | (li << 4) for (k, b, sg, li) in emitters_static()]


# per-emitter drift LFO: rate (per field, Q16 turns) and phase (Q16); per emitter k: drive phase offset (Q8 periods)
def drift_rate(li):
    return int(round(65536 / ((20 + 20 * _hash01(li + 77)) * 60)))


def drift_phase(li):
    return int(round(65536 * _hash01(li + 5))) & 0xFFFF


def drive_phase(L, k):
    j = (k + 1) // 2 if L == 0 else k
    return int(round(256 * ((j * PHI * 0.5) % 1.0))) & 0xFF


def tint_rom():
    """64 x 24: (loom, med5) -> {dY (9, signed, luma pre-scaled), dU (8, signed), dV (7, signed)} at tint med5 / 31"""
    out = []
    for s10 in (0, 1):
        T = tint_consts(s10)
        for m in range(32):
            f = m / 31.0
            dy, du, dv = [int(round(T[i] * f)) for i in range(3)]
            dy = max(-256, min(255, dy)); du = max(-128, min(127, du)); dv = max(-64, min(63, dv))
            out.append(((dy & 511) << 15) | ((du & 255) << 7) | (dv & 127))
    return out


def glass():
    """256 x 2: the Glass stripe level of stripe index i"""
    out = []
    for i in range(256):
        h = (i * 157 + 91) & 255
        h ^= h >> 3
        out.append(h & 3)
    return out


def srom():
    """the sequencer ROM (256 x 16, block RAM): 0 EXP2 (64), 64 HANN (32), 96 SIN quarter (64), 160 AMP (64),
    224 PHK (32: 16 L + k)"""
    out = exp2() + hann() + sin_q() + amp() + [drive_phase(L, k) for L in (0, 1) for k in range(16)]
    assert len(out) == 256
    return out


def vhd_table(name, typ, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['to_unsigned(%d, %d)' % (v, width) for v in vals] if typ == 'unsigned' else \
        ['x"%0*X"' % ((width + 3) // 4, v) for v in vals]
    per = 8 if typ == 'unsigned' else 16
    for i in range(0, len(items), per):
        lines.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    rates = [drift_rate(i) for i in range(16)]
    phs = [drift_phase(i) for i in range(16)]
    dph = [drive_phase(L, k) for L in (0, 1) for k in range(16)]
    parts = ["-- Generated by worldline.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package worldline_pkg is",
             vhd_table("C_WL_PAL", "std_logic_vector", 512, 32, palette()),
             vhd_table("C_WL_MROM", "std_logic_vector", 256, 32, mrom()),
             vhd_table("C_WL_SROM", "std_logic_vector", 256, 16, srom()),
             vhd_table("C_WL_EMIT", "std_logic_vector", 32, 32, emit_rom()),
             vhd_table("C_WL_GL", "unsigned", 256, 2, glass()),
             vhd_table("C_WL_EK", "unsigned", 32, 4, [e[0] for e in emitters_static()]),
             vhd_table("C_WL_HANN", "unsigned", 32, 10, hann()),
             vhd_table("C_WL_BUMP", "unsigned", 256, 8, bump()),
             vhd_table("C_WL_EXP2", "unsigned", 64, 16, exp2()),
             vhd_table("C_WL_SIN", "unsigned", 64, 7, sin_q()),
             vhd_table("C_WL_AMP", "unsigned", 64, 8, amp()),
             vhd_table("C_WL_RATE", "unsigned", 16, 8, rates),
             vhd_table("C_WL_DPH", "unsigned", 16, 16, phs),
             vhd_table("C_WL_PHK", "unsigned", 32, 8, dph),
             '    constant C_WL_K0 : std_logic_vector(31 downto 0) := x"%08X";' % ground_word(0),
             '    constant C_WL_K1 : std_logic_vector(31 downto 0) := x"%08X";' % ground_word(1),
             "end package worldline_pkg;", ""]
    with open(os.path.join(HERE, "worldline_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
