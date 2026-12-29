#!/usr/bin/env python3
"""Generate warpfield_rom_pkg.vhd: star-kernel ROMs, tone curve, shimmer
palette, nebula texture and the zoom exp2 table.

The star (v1.2.0, after Ron's reference shader, an "Art of Code" starfield;
the same star as starfield v3.2.0):
    light(x, y) = (G / d  +  rays  +  diagonal rays) * window(d)
    rays          = ray  * max(0, 1 - |x * y| / c1)          (long thin arms)
    diagonal rays = diag * max(0, 1 - |x^2 - y^2| / 2 / c2)  (the 45 deg set)
A 1/d glow has a needle-sharp core and a long faint skirt, so a star is a
point of light and not a disc; G is the radius of full light.

Weights are stored as 255 * sqrt(light / HDR), HDR = 16 times full light:
fine steps in the faint skirts, and headroom, so a star dimmed by twinkle,
fade or Size keeps a hot point in the middle. The tone ROM turns the
composited weight into luma + chroma scale.

Kernel ROM, one per shell, 1024 x 8 = {code(|dy|)(5b), code(|dx|)(5b)}.
Distances are in eighths of a scaled unit, 0..63 (reach 8 units; a cell is
32 units = 256 steps); on screen a step is 1/8 px at the far end of the
zoom and 1 px at the near end, so a star grows eightfold as it comes.
    code: 0..15 exact, 16..31 in twos, 32..63 in fours
|d| is a one's complement, so the star's centre lies between two steps and
a distance m stands for m + 1/2. Each shell has its own LOOK; the shells
rotate through all depths, so the looks mix.

Cell-safe: offsets lie in the middle half of a cell and the reach is a
quarter, because the neighbouring cell draws only its own star.

EXP2 table: 256 x 13-bit, exp2n[p] = round(4096 * 2^(-p/256)): one octave
of the per-pixel coordinate step; the sequencer shifts it by the octave
(three octaves per cycle: cells 32 -> 256 px).

Usage: python3 gen_kernels.py   (writes warpfield_rom_pkg.vhd next to itself)
"""

import math
import os

NUM_LAYERS = 6
HDR = 16.0
REACH = 64


def P(G, ray=0.0, diag=0.0, c1=6.0, c2=6.0):
    return dict(G=G, ray=ray, diag=diag, c1=c1, c2=c2)


# one look per shell (shell 5 is the one left when Layers = 1)
LOOKS = [
    P(11.0, 0.5, 0, 40),
    P(13.0, 1.6, 0, 50),
    P(16.0),
    P(12.0, 2.0, 0.6, 50, 36),
    P(9.0, 1.2, 0, 40),
    P(15.0, 2.2, 0.8, 60, 40),
]
CODE_LO = list(range(16)) + [16 + 2 * i for i in range(8)] + [32 + 4 * i for i in range(8)] + [64]

# Tone curve: light below 1 is coloured light (luma TONE_KNEE at 1, chroma
# in proportion, so a halo fades to black instead of staying a flat colour
# disc); from 1 to TONE_HOT it burns out to white at luma 768.
TONE_KNEE = 0.42
TONE_HOT = 6.0
TONE_RANGE = 704       # 768 - 64

# Shimmer palette ROM: {shim_phase(4b), palette(3b), entry(2b)} -> U,V.
# Entries are authored as sRGB hues and converted with BT.601
# (U = 512 + 896*Cr, V = 512 + 896*Cb -- the hardware's U/V-swapped
# convention, verified on a scope: red = U 960 / V 360), then scaled to a
# chroma magnitude.  Every palette has three DISTINCT hues (no same-hue
# saturation ladders -- they read as one colour) and its own white tint.
# Palette 7 is B&W (decoded in VHDL; entries here are white).
def _hue(rgb, mag):
    r, g, b = (c / 255.0 for c in rgb)
    cr = 0.5 * r - 0.4187 * g - 0.0813 * b
    cb = -0.1687 * r - 0.3313 * g + 0.5 * b
    n = math.hypot(cr, cb)
    if n == 0:
        return (512, 512)
    cr, cb = cr / n * mag, cb / n * mag
    return (int(round(512 + cr)), int(round(512 + cb)))

# Each entry: (sRGB hue, chroma magnitude, luma dim) -- dim 0 = x1,
# 1 = x15/16, 2 = x7/8, 3 = x3/4 of the stored weight (= 7/8, 3/4, 9/16 of
# the light), applied to the brightness operand.
W = ((255, 255, 255), 0, 0)
PALETTES = [
    # Silver -- white, silver, blue, ice blue
    [W, ((200, 210, 255), 45, 2), ((40, 80, 255), 330, 0), ((130, 180, 255), 180, 1)],
    # Candle -- white with some yellow / orange
    [W, ((255, 240, 190), 60, 0), ((255, 220, 40), 280, 0), ((255, 140, 20), 320, 0)],
    # Twilight -- blue / purple / pink (lavender-white sparkle)
    [((220, 210, 255), 90, 0), ((40, 70, 255), 330, 0), ((140, 40, 255), 320, 0), ((255, 70, 180), 300, 0)],
    # Neon -- green and magenta only
    [((40, 255, 80), 340, 0), ((255, 0, 255), 360, 0), ((120, 255, 140), 160, 1), ((255, 90, 230), 250, 0)],
    # Ember -- red / pink / orange (peach-white sparkle)
    [((255, 225, 205), 90, 0), ((255, 20, 20), 340, 0), ((255, 70, 150), 300, 0), ((255, 130, 0), 320, 0)],
    # Honey -- all yellow hues: yellow, gold, pale yellow, deep amber
    [((255, 250, 220), 110, 0), ((255, 230, 0), 300, 0), ((255, 180, 0), 290, 1), ((230, 150, 0), 320, 2)],
    # Rainbow -- white, red, green, blue (wide shimmer swing)
    [W, ((255, 0, 0), 340, 0), ((0, 255, 0), 340, 0), ((0, 0, 255), 340, 0)],
    # B&W (VHDL forces neutral chroma)
    [W, W, W, W],
]
SHIM_STEPS = 16
SHIM_AMP_DEG = [8.0, 10.0, 20.0, 15.0, 15.0, 10.0, 45.0, 0.0]

# Nebula texture: 64x64 tileable 3-octave value noise (same as starfield).
NEB_SIZE = 64
NEB_SEED = 0x5EED
NEB_MAX = 200


def smoothstep(a, b, x):
    t = min(1.0, max(0.0, (x - a) / (b - a)))
    return t * t * (3.0 - 2.0 * t)


def light(x, y, reach, p):
    d = math.hypot(x, y)
    v = p["G"] / max(d, 0.5)
    v += p["ray"] * max(0.0, 1.0 - abs(x * y) / p["c1"])
    v += (p["diag"] * max(0.0, 1.0 - abs(x * x - y * y) / 2.0 / p["c2"])
          * smoothstep(reach * 0.55, reach * 0.2, d))
    return v * smoothstep(reach - 0.1, (reach - 0.1) * 0.25, d)


def encode(v):
    q = int(round(255.0 * math.sqrt(min(v, HDR) / HDR)))
    return 0 if q < 3 else q


def build_kernel(layer):
    p = LOOKS[layer]
    rom = []
    for b in range(32):
        for a in range(32):
            # each entry is the mean over its address cell
            v = [light(x + 0.5, y + 0.5, REACH, p)
                 for x in range(CODE_LO[a], CODE_LO[a + 1])
                 for y in range(CODE_LO[b], CODE_LO[b + 1])]
            rom.append(encode(sum(v) / len(v)))
    # cell-safe: nothing may be lit at the reach itself
    assert all(encode(light(REACH, y + 0.5, REACH, p)) == 0 for y in range(REACH))
    return rom


def build_tone():
    """256 x 16: {luma 64..768 (10b), chroma scale 0..63 (6b)}."""
    rom = []
    for w in range(256):
        t = HDR * (w / 255.0) ** 2
        if t < 1.0:
            y, c = TONE_KNEE * t, t
        else:
            u = min(1.0, (t - 1.0) / (TONE_HOT - 1.0))
            y, c = TONE_KNEE + (1.0 - TONE_KNEE) * u ** 0.7, (1.0 - u) ** 1.2
        rom.append((64 + int(round(TONE_RANGE * y)), int(round(63 * c))))
    return rom


def build_shimpal():
    rom = []
    for step in range(SHIM_STEPS):
        for pal in range(8):
            amp = math.radians(SHIM_AMP_DEG[pal])
            theta = amp * math.sin(2.0 * math.pi * step / SHIM_STEPS)
            c, s = math.cos(theta), math.sin(theta)
            for entry in range(4):
                rgb, mag, _dim = PALETTES[pal][entry]
                u0, v0 = _hue(rgb, mag)
                du, dv = u0 - 512, v0 - 512
                u = 512 + du * c - dv * s
                v = 512 + du * s + dv * c
                u = max(64, min(960, int(round(u))))
                v = max(64, min(960, int(round(v))))
                rom.append((u, v))
    return rom


def _lattice(period, seed):
    state = seed & 0xFFFFFFFF
    vals = []
    for _ in range(period * period):
        state = (state * 1103515245 + 12345) & 0xFFFFFFFF
        vals.append((state >> 16) / 65535.0)
    return vals


def _value_noise(x, y, period, lat):
    def smooth(t):
        return t * t * (3.0 - 2.0 * t)
    x = x * period / NEB_SIZE
    y = y * period / NEB_SIZE
    x0, y0 = int(x) % period, int(y) % period
    x1, y1 = (x0 + 1) % period, (y0 + 1) % period
    fx, fy = smooth(x - int(x)), smooth(y - int(y))
    v00 = lat[y0 * period + x0]
    v10 = lat[y0 * period + x1]
    v01 = lat[y1 * period + x0]
    v11 = lat[y1 * period + x1]
    top = v00 + (v10 - v00) * fx
    bot = v01 + (v11 - v01) * fx
    return top + (bot - top) * fy


def build_nebula():
    octaves = [(2, 1.0), (4, 0.55), (8, 0.30), (16, 0.12)]
    lats = [(_lattice(p, NEB_SEED + i * 977), p) for i, (p, _) in enumerate(octaves)]
    raw = []
    for y in range(NEB_SIZE):
        for x in range(NEB_SIZE):
            v = 0.0
            for (lat, p), (_, amp) in zip(lats, octaves):
                v += amp * _value_noise(x, y, p, lat)
            raw.append(v / sum(a for _, a in octaves))
    shaped = [max(0.0, (v - 0.44) / 0.56) ** 1.6 for v in raw]
    out = []
    for y in range(NEB_SIZE):
        for x in range(NEB_SIZE):
            acc = 0.0
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    w = 4 if (dx == 0 and dy == 0) else (2 if dx == 0 or dy == 0 else 1)
                    acc += w * shaped[((y + dy) % NEB_SIZE) * NEB_SIZE
                                      + ((x + dx) % NEB_SIZE)]
            out.append(min(255, int(round(acc / 16.0 * NEB_MAX))))
    return out


def build_exp2():
    return [int(round(4096.0 * 2.0 ** (-p / 256.0))) for p in range(256)]


def emit_vhdl(path):
    lines = []
    lines.append("-- Auto-generated by gen_kernels.py -- DO NOT EDIT BY HAND")
    lines.append("-- Star-kernel ROMs {code(|dy|)(5b), code(|dx|)(5b)} -> weight, tone")
    lines.append("-- curve, shimmer palette, nebula texture, and the zoom exp2 table.")
    lines.append("library ieee;")
    lines.append("use ieee.std_logic_1164.all;")
    lines.append("")
    lines.append("package warpfield_rom_pkg is")
    lines.append("")
    lines.append("    type t_kern_rom is array (0 to 1023) of std_logic_vector(7 downto 0);")
    lines.append("")
    # separately-named constants (GHDL EBR-merge crash workaround)
    for layer in range(NUM_LAYERS):
        rom = build_kernel(layer)
        lines.append(f"    constant C_KERNEL_L{layer} : t_kern_rom := (")
        for base in range(0, 1024, 16):
            chunk = ", ".join(f'x"{v:02X}"' for v in rom[base:base + 16])
            sep = "," if base + 16 < 1024 else ""
            lines.append(f"        {chunk}{sep}")
        lines.append("    );")
        lines.append("")
    lines.append("    -- Tone curve: stored weight -> luma 64..768 (15:6) & chroma")
    lines.append("    -- scale 0..63 (5:0)")
    lines.append("    type t_tone_rom is array (0 to 255) of std_logic_vector(15 downto 0);")
    lines.append("    constant C_TONE : t_tone_rom := (")
    tone = build_tone()
    for base in range(0, 256, 8):
        chunk = ", ".join(f'x"{(y << 6) | c:04X}"' for y, c in tone[base:base + 8])
        sep = "," if base + 8 < 256 else ""
        lines.append(f"        {chunk}{sep}")
    lines.append("    );")
    lines.append("")
    lines.append("    -- Shimmer palette: {shim_phase(4b), palette(3b), entry(2b)}")
    lines.append("    -- -> U(19:10) & V(9:0) as SIGNED offsets from neutral, hardware")
    lines.append("    -- U/V convention.")
    lines.append("    type t_shim_rom is array (0 to 511) of std_logic_vector(19 downto 0);")
    lines.append("    constant C_SHIMPAL : t_shim_rom := (")
    shim = build_shimpal()
    for base in range(0, 512, 4):
        chunk = ", ".join(f'x"{(((u - 512) & 1023) << 10) | ((v - 512) & 1023):05X}"' for u, v in shim[base:base + 4])
        sep = "," if base + 4 < 512 else ""
        lines.append(f"        {chunk}{sep}")
    lines.append("    );")
    lines.append("")
    lines.append("    -- Per-entry luma dim {palette(3b), entry(2b)} -> 0 = x1, 1 = x15/16,")
    lines.append("    -- 2 = x7/8, 3 = x3/4 of the stored weight")
    lines.append("    type t_dim_rom is array (0 to 31) of std_logic_vector(1 downto 0);")
    lines.append("    constant C_PALDIM : t_dim_rom := (")
    dims = [f'"{PALETTES[pal][e][2]:02b}"' for pal in range(8) for e in range(4)]
    for base in range(0, 32, 8):
        sep = "," if base + 8 < 32 else ""
        lines.append("        " + ", ".join(dims[base:base + 8]) + sep)
    lines.append("    );")
    lines.append("")
    lines.append("    -- Nebula texture: 64x64 tileable FBM wisps, address {y(5:0), x(5:0)}")
    lines.append("    type t_neb_rom is array (0 to 4095) of std_logic_vector(7 downto 0);")
    lines.append("    constant C_NEBULA : t_neb_rom := (")
    neb = build_nebula()
    for base in range(0, 4096, 16):
        chunk = ", ".join(f'x"{v:02X}"' for v in neb[base:base + 16])
        sep = "," if base + 16 < 4096 else ""
        lines.append(f"        {chunk}{sep}")
    lines.append("    );")
    lines.append("")
    lines.append("    -- Zoom step table: exp2n[p] = round(4096 * 2^(-p/256)), 4.12 fixed")
    lines.append("    type t_exp_rom is array (0 to 255) of std_logic_vector(12 downto 0);")
    lines.append("    constant C_EXP2 : t_exp_rom := (")
    exp2 = build_exp2()
    for base in range(0, 256, 8):
        chunk = ", ".join(f'"{v:013b}"' for v in exp2[base:base + 8])
        sep = "," if base + 8 < 256 else ""
        lines.append(f"        {chunk}{sep}")
    lines.append("    );")
    lines.append("")
    lines.append("end package warpfield_rom_pkg;")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"wrote {path}")


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    emit_vhdl(os.path.join(here, "warpfield_rom_pkg.vhd"))
