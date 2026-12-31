#!/usr/bin/env python3
"""Generate starfield_rom_pkg.vhd: per-layer star-kernel ROMs, tone curve,
shimmer palette, palette luma dims, nebula texture and the P12 speed curve.

The star (v3.2.0, after Ron's reference shader, an "Art of Code" starfield):
    light(x, y) = (G / d  +  rays  +  diagonal rays) * window(d)
    rays          = ray  * max(0, 1 - |x * y| / c1)          (long thin arms)
    diagonal rays = diag * max(0, 1 - |x^2 - y^2| / 2 / c2)  (the 45 deg set)
A 1/d glow has a needle-sharp core and a long faint skirt, so a star is a
point of light and not a disc; G (pixels) is the radius of full light.

Weights are stored as 255 * sqrt(light / HDR), HDR = 16 times full light:
the square root gives the faint skirts fine steps, and the headroom keeps
a hot point in the middle of a star that twinkle, fade or Glow has dimmed.
The tone ROM turns the composited weight into luma + chroma scale.

Kernel ROM layout, one ROM per layer, cells double from layer to layer:
    0, 1  16 px cells, reach  4:  256 = {level(2b), shape(2b), |dy|(2b), |dx|(2b)}
    2, 3  32 px cells, reach  8:  256 = {shape(2b), |dy|(3b), |dx|(3b)}
    4, 5  64 px cells, reach 16: 1024 = {shape(2b), |dy|(4b), |dx|(4b)}
    6    128 px cells, reach 32: 1024 = {shape(1b), major(5b), minor code(4b)}
    7    256 px cells, reach 64: 1024 = {shape(1b), major code(5b), minor code(4b)}
Layers 0..3 have 512 entries: a second page (top address bit) holds the small
stars of Luma Mode, in cells a quarter as wide (4, 4, 8, 8 px; see FINE), with
the same fields: |dx|, |dy| reach over the whole small cell.
major / minor = max / min of |dx|, |dy| (the star is symmetric about its
diagonals). The codes are exact near the core and coarser further out:
    major code: 0..15 exact, 16..31 in twos, 32..63 in fours
    minor code: exact while major < 16, else MINOR_LO (fine by the arm)
Layers 2..7 take the glow level as a gain on the twinkle/fade envelope
(LEVEL_GAIN / 16, in VHDL); layers 0, 1 have it in the ROM.

Cell-safe (warpfield's HW-confirmed fix): a star's kernel is zero before it
reaches its cell edge, because the neighbouring cell draws only its own
star. Offsets lie in the middle half of a cell, the reach is a quarter.
(Not so the small stars: they are cut at their cell's edge, which does not
show at 4 and 8 px.)

SPEED table: 256 x 16-bit, the P12 slider's speed curve in 1/64 px/frame
(front layer): a slow-drift floor at 0, quadratic up to ~40 px/frame.

Usage: python3 gen_kernels.py   (writes starfield_rom_pkg.vhd next to itself)
"""

import math
import os

NUM_LAYERS = 8
HDR = 16.0
LEVEL_GAIN = [8, 12, 14, 16]      # /16 on the stored (square-root) weight


def P(G, ray=0.0, diag=0.0, c1=6.0, c2=6.0):
    return dict(G=G, ray=ray, diag=diag, c1=c1, c2=c2)


# reach, depth fade (on the stored weight), one star per shape page
LAYERS = [
    dict(reach=4, fade=0.60, pages=[P(1.3), P(1.0), P(1.6), P(1.2, 0.5, 0, 1.2)]),
    dict(reach=4, fade=0.72, pages=[P(1.5), P(1.1), P(1.9), P(1.4, 0.6, 0, 1.2)]),
    dict(reach=8, fade=0.80, pages=[P(2.2), P(1.5), P(2.0, 0.9, 0, 2.5), P(3.0)]),
    dict(reach=8, fade=0.90, pages=[P(2.8), P(1.9), P(2.6, 1.1, 0, 3.0), P(3.8)]),
    dict(reach=16, fade=0.95, pages=[P(4.0), P(2.8), P(4.0, 1.3, 0.4, 8, 6), P(5.5, 0.6, 0, 8)]),
    dict(reach=16, fade=1.00, pages=[P(5.0), P(3.4), P(5.0, 1.6, 0.5, 10, 7), P(7.0, 0.9, 0, 10)]),
    dict(reach=32, fade=1.00, pages=[P(8.0, 1.8, 0.5, 24, 14), P(11.0, 0.9, 0, 20)]),
    dict(reach=64, fade=1.00, pages=[P(15.0, 2.2, 0.8, 60, 40), P(20.0, 1.4, 0, 70)]),
]
# lower bound of each minor code when major >= 16 (must match f_minor in VHDL)
MINOR_LO = [0, 1, 2, 3, 4, 6, 8, 10, 12, 16, 20, 24, 32, 40, 48, 56, 64]
MAJOR_LO = list(range(16)) + [16 + 2 * i for i in range(8)] + [32 + 4 * i for i in range(8)] + [64]

# Tone curve: light below 1 is coloured light (luma TONE_KNEE at 1, chroma
# in proportion, so a halo fades to black instead of staying a flat colour
# disc); from 1 to TONE_HOT it burns out to white at luma 768.
TONE_KNEE = 0.42
TONE_HOT = 6.0
TONE_RANGE = 704       # 768 - 64

# Shimmer palette ROM: {shim_phase(4b), palette(3b), entry(2b)} -> U,V.
# Warpfield's HW-approved set (2026-10-07). Entries are authored as sRGB
# hues and converted with BT.601 (U = 512 + 896*Cr, V = 512 + 896*Cb --
# the hardware's U/V-swapped convention, verified on a scope: red =
# U 960 / V 360), then scaled to a chroma magnitude. Palette 7 is B&W
# (decoded in VHDL; entries here are white).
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

# P12 speed curve (front layer, 1/64 px/frame): floor at slider 0 so the
# field never stops (Direction/Depth stay live), quadratic to the top.
SPEED_FLOOR = 16       # 0.25 px/frame
SPEED_MAX = 2560       # 40 px/frame

# Nebula texture: 64x64 tileable 3-octave value noise, wisp-shaped and
# pre-blurred (it is nearest-sampled at 4x stretch on hardware, so the
# blur is what keeps texel blocks invisible).
NEB_SIZE = 64
NEB_SEED = 0x5EED
NEB_MAX = 200          # peak texture value (weight domain, pre-scale)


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


# Luma Mode's small stars: layers 0..3 in cells a quarter as wide (4 and 8
# units), a second page of their ROMs. A star lies anywhere in its cell and
# is cut at the cell's edge (at this size nobody sees it).
FINE = [
    dict(size=4, fade=1.6, pages=[P(1.0), P(0.7), P(1.4), P(0.9)]),
    dict(size=4, fade=1.6, pages=[P(1.0), P(0.7), P(1.4), P(0.9)]),
    dict(size=8, fade=1.5, pages=[P(2.0, 0.5, 0, 1.5), P(1.4), P(2.4, 0.8, 0, 2.0), P(1.8)]),
    dict(size=8, fade=1.5, pages=[P(2.0, 0.5, 0, 1.5), P(1.4), P(2.4, 0.8, 0, 2.0), P(1.8)]),
]


def build_fine(layer):
    spec = FINE[layer]
    size, g = spec["size"], spec["fade"] ** 2
    rom = []
    for lg in (LEVEL_GAIN if size == 4 else [16]):
        for p in spec["pages"]:
            for ady in range(size):
                for adx in range(size):
                    rom.append(encode(light(adx, ady, size, p) * g * (lg / 16.0) ** 2))
    assert len(rom) == 256
    return rom


def build_kernel(layer):
    spec = LAYERS[layer]
    reach, g = spec["reach"], spec["fade"] ** 2
    rom = []
    if reach == 4:
        for lg in LEVEL_GAIN:
            for p in spec["pages"]:
                for ady in range(4):
                    for adx in range(4):
                        rom.append(encode(light(adx, ady, reach, p) * g * (lg / 16.0) ** 2))
    elif reach <= 16:
        for p in spec["pages"]:
            for ady in range(reach):
                for adx in range(reach):
                    rom.append(encode(light(adx, ady, reach, p) * g))
    else:
        # octant ROM: each entry is the mean over its address cell
        major = list(range(33)) if reach == 32 else MAJOR_LO
        for p in spec["pages"]:
            for a in range(32):
                for b in range(16):
                    exact = major[a] < 16
                    lo = b if exact else MINOR_LO[b]
                    hi = b + 1 if exact else MINOR_LO[b + 1]
                    v = [light(x, y, reach, p) for x in range(major[a], major[a + 1])
                         for y in range(lo, hi) if y <= x]
                    rom.append(encode(sum(v) / len(v) * g) if v else 0)
    # cell-safe: nothing may be lit at the reach itself
    assert all(encode(light(reach, y, reach, p) * g) == 0
               for p in spec["pages"] for y in range(reach))
    assert len(rom) in (256, 1024), len(rom)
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
    """512-entry shimmer palette: sinusoidal hue orbit around each base."""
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
    """Random values on a period x period lattice (deterministic LCG)."""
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
    """64x64 tileable FBM wisps, gamma-shaped, 3x3 blurred, 0..NEB_MAX."""
    octaves = [(2, 1.0), (4, 0.55), (8, 0.30), (16, 0.12)]
    lats = [(_lattice(p, NEB_SEED + i * 977), p) for i, (p, _) in enumerate(octaves)]
    raw = []
    for y in range(NEB_SIZE):
        for x in range(NEB_SIZE):
            v = 0.0
            for (lat, p), (_, amp) in zip(lats, octaves):
                v += amp * _value_noise(x, y, p, lat)
            raw.append(v / sum(a for _, a in octaves))
    # wisp shaping: push midtones down so cloud cores stand out
    shaped = [max(0.0, (v - 0.44) / 0.56) ** 1.6 for v in raw]
    # 3x3 blur (wrapping)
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


def build_speed():
    return [int(round(SPEED_FLOOR + (SPEED_MAX - SPEED_FLOOR) * (k / 255.0) ** 2))
            for k in range(256)]


def emit_vhdl(path):
    lines = []
    lines.append("-- Auto-generated by gen_kernels.py -- DO NOT EDIT BY HAND")
    lines.append("-- Per-layer star-kernel ROMs (address layouts: see gen_kernels.py),")
    lines.append("-- tone curve, shimmer palette, palette luma dims, nebula texture,")
    lines.append("-- P12 speed curve.")
    lines.append("library ieee;")
    lines.append("use ieee.std_logic_1164.all;")
    lines.append("")
    lines.append("package starfield_rom_pkg is")
    lines.append("")
    lines.append("    type t_kern_rom is array (0 to 511) of std_logic_vector(7 downto 0);")
    lines.append("    type t_kern_big_rom is array (0 to 1023) of std_logic_vector(7 downto 0);")
    lines.append("")
    # One separately-named constant per layer: GHDL synthesis crashes
    # (netlists-memories.adb internal error) if the 8 parallel reads come
    # from a single array-of-arrays constant -- it tries to merge them
    # into one 8192-deep ROM. Distinct constants infer 8 independent EBR
    # ROMs cleanly (same pattern as inferno's C_PAL).
    for layer in range(NUM_LAYERS):
        rom = build_kernel(layer)
        big = len(rom) == 1024
        if not big:
            rom = rom + build_fine(layer)
        lines.append(f"    -- layer {layer}: {LAYERS[layer]['reach'] * 4} px cells, "
                     f"reach {LAYERS[layer]['reach']} px")
        lines.append(f"    constant C_KERNEL_L{layer} : "
                     f"{'t_kern_big_rom' if big else 't_kern_rom'} := (")
        n = len(rom)
        for base in range(0, n, 16):
            chunk = ", ".join(f'x"{v:02X}"' for v in rom[base:base + 16])
            sep = "," if base + 16 < n else ""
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
    lines.append("    -- P12 speed curve: front-layer speed in 1/64 px/frame, floor")
    lines.append(f"    -- {SPEED_FLOOR} at slider 0, quadratic to {SPEED_MAX} at the top")
    lines.append("    type t_speed_rom is array (0 to 255) of std_logic_vector(15 downto 0);")
    lines.append("    constant C_SPEED : t_speed_rom := (")
    spd = build_speed()
    for base in range(0, 256, 8):
        chunk = ", ".join(f'x"{v:04X}"' for v in spd[base:base + 8])
        sep = "," if base + 8 < 256 else ""
        lines.append(f"        {chunk}{sep}")
    lines.append("    );")
    lines.append("")
    lines.append("end package starfield_rom_pkg;")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"wrote {path}")


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    emit_vhdl(os.path.join(here, "starfield_rom_pkg.vhd"))
