# CGA Diag: S11 Smooth (filter before the block decision), diagnostic copy of CGA v2.0.9

Built 2026-12-04 to test kikuchi's "filter, then quantise" on a classic pixelation program. It loads beside
CGA (`com.czartroniks.cga_diag`, "CGA Diag"), so the two can be A/B'd on hardware. Everything except switch 11
is the original CGA v2.0.9.

## What changed

- **S11 Smooth** (was Snow; Snow is tied Off). Default **On**.
  - **Off**: the original picture, bit for bit (same 7-clock latency, same output path).
  - **On**: each block is still judged on the first line of its block row, but the pixels it averages come
    from a column filter instead of raw video:
    - Y is summed over 2-px columns and U/V over 4-px columns.
    - Each column is eased **down** the screen by a one-pole, `state += (new - state) >> k` per line.
    - k is chosen so the pole reaches about one block row: 2^k <= lines per row (1080p: 4x and CGA k=2,
      8x k=3, 16x k=4).
    - When a row is under 3 lines tall (V 2x everywhere, and some short SD / 720p rows), k = 0 and the
      original raw path is used.
  - So a block is judged from about a block row of lines instead of 2-16 pixels of a single line.
  - Cost: two new block RAMs (1024x12 for Y, 512x24 for U/V; 6 EBR, 24 of 32 in all) and about +640 LC.
  - The state is loaded from the field's first line, which itself is decided raw. Nothing ramps in at the top,
    and chroma never starts at 0.
- **S7 Stability**, the dither, the palettes, the scanlines and the output path are untouched.
- Flipping S11 re-seeds the Stability grids, like any other decision-side control.
- **Presets**: Snowstorm is now **"Smooth Test"**: the same settings with the snow gone, S11 Smooth On and
  S7 Stability **Off**, so it shows the filter alone. The other four presets now have S11 = 1 (Smooth On). In
  CGA their S11 = 0 meant "no snow"; left at 0 they would have silently switched Smooth off.

## What Ron should look at

1. **Flicker on a live camera.** Load "Smooth Test", then flip S11 Off/On at CGA, 8x and 16x. With On, far
   fewer blocks should flash between two colours at tone borders. The model says 2.5x fewer at CGA, about
   3x at 8x and about 4.5x at 16x (table below).
2. **What it costs.**
   - The picture **moves down** a little when S11 goes On: about 0.6-0.75 of a block row for a typical edge.
   - A hard dark-to-bright horizontal edge gets a soft step of 1-1.5 block rows in an in-between colour,
     and tone shapes get a bit taller and blobbier.
   - Horizontal luma detail is kept: 2x blocks keep their 2-px luma resolution. Chroma (Nearest mode
     only) is resolved at 4 px.
3. **S7 Stability with and without Smooth.** Ron's hunch that S7 "never did much" is right for the default
   settings. See below.

## Flicker, from an integer model of the decision path

% of blocks whose stored colour changes from one frame to the next. Noise is independent Gaussian on Y, U
and V. The 1080p model uses the TOML defaults for Contrast and Color, Ink Black and Intensity High. The
values are means over bear and selfie, sigma 1 and 3 (8-bit units), and Cyn/Mag Nearest, Cyn/Mag Luma and
Composite. The per-case table is in `.inkdiag_work/cga/flicker_table.txt`.

| Size | Mode | Dither | A original, S7 Off | B original, S7 On | C Smooth, S7 Off | D Smooth + S7 On | A/C |
|---|---|---|---|---|---|---|---|
| CGA (6x5 / 3x5) | Cyn/Mag Nearest | 0 | 3.45 | 1.05 | 1.30 | 0.28 | x2.7 |
| CGA (6x5 / 3x5) | Cyn/Mag Luma | 0 | 2.54 | 0.40 | 1.17 | 0.11 | x2.2 |
| CGA (6x5 / 3x5) | Composite | 0 | 0.88 | 0.30 | 0.33 | 0.07 | x2.7 |
| CGA (6x5 / 3x5) | Cyn/Mag Nearest | 50 % | 3.17 | 3.10 | 1.11 | 1.05 | x2.8 |
| CGA (6x5 / 3x5) | Cyn/Mag Luma | 50 % | 2.27 | 2.01 | 0.89 | 0.73 | x2.5 |
| CGA (6x5 / 3x5) | Composite | 50 % | 0.98 | 0.95 | 0.35 | 0.33 | x2.8 |
| 8x (8x8) | Cyn/Mag Nearest | 0 | 2.38 | 0.56 | 0.77 | 0.11 | x3.1 |
| 8x (8x8) | Cyn/Mag Luma | 0 | 1.92 | 0.21 | 0.61 | 0.01 | x3.2 |
| 8x (8x8) | Composite | 0 | 0.48 | 0.10 | 0.14 | 0.00 | x3.5 |
| 8x (8x8) | Cyn/Mag Nearest | 50 % | 2.09 | 1.97 | 0.66 | 0.60 | x3.2 |
| 8x (8x8) | Cyn/Mag Luma | 50 % | 1.63 | 1.21 | 0.51 | 0.33 | x3.2 |
| 8x (8x8) | Composite | 50 % | 0.51 | 0.39 | 0.17 | 0.11 | x3.0 |
| 16x (16x16) | Cyn/Mag Nearest | 0 | 1.66 | 0.02 | 0.43 | 0.00 | x3.9 |
| 16x (16x16) | Cyn/Mag Luma | 0 | 1.42 | 0.00 | 0.33 | 0.00 | x4.3 |
| 16x (16x16) | Composite | 0 | 0.33 | 0.00 | 0.06 | 0.00 | x5.2 |
| 16x (16x16) | Cyn/Mag Nearest | 50 % | 1.50 | 1.16 | 0.37 | 0.26 | x4.1 |
| 16x (16x16) | Cyn/Mag Luma | 50 % | 1.25 | 0.01 | 0.24 | 0.00 | x5.1 |
| 16x (16x16) | Composite | 50 % | 0.43 | 0.00 | 0.08 | 0.00 | x5.4 |

### Why S7 Stability does little at the defaults

- **Dither on** (CGA's TOML default is 66 %): S7 is a luma **value snap**. Each 16x16 tile stores one
  luma level, and a block snaps to it only within +-24 codes. This only works at 16x16, where one block
  owns a tile. At CGA size, 12 blocks share a tile (4 at 8x), and they snap to whatever the tile's last
  block stored. A block on a tone border is rarely within 24 codes of that, so the snap misses the very
  blocks that flash. It engages on 40-60 % of blocks, almost all in flat areas.
  - Result: x1.0-1.1 at CGA and x1.1-1.35 at 8x.
  - In Nearest colour mode it is x1.0-1.3 even at 16x: the snap is luma-only, and the noise that flips
    blocks is chroma (5x chroma gain at Color 100 %).
- **Dither off**: S7 is **decision hysteresis**, and it does work: x4 at CGA, x6 at 8x, near-total at 16x.
  But at CGA and 8x the shared tile also posterises. In Luma mode a block keeps the tile's stored colour
  until it is 96 codes past the zone border (224 codes for an immediate switch). Against the noise-free
  picture, 19-28 % of blocks show the wrong colour with S7 On (Luma mode), against about 1 % with it Off.
- Smooth is independent of tiles and of the colour space. It works the same with dither on or off, and on
  chroma as well as luma. With dither off, Smooth plus S7 multiply.

## Build

v2.0.9 diag, 2026-12-04, router2, all six configs pass (post-route, the builder's last "Max frequency" line):

| Config | Seed | Fmax (MHz) | Fmin | LC | EBR |
|---|---|---|---|---|---|
| HD Analog | 2 (seed 1 stalled router2, as for the original) | 87.54 | 74.25 | 6048/7680 (79 %) | 24/32 |
| SD Analog | 1 | 88.12 | 27 | 6052/7680 | 24/32 |
| HD HDMI | 1 | 85.48 | 74.25 | 6060/7680 | 24/32 |
| SD HDMI | 1 | 79.13 | 27 | 6052/7680 | 24/32 |
| HD Dual | 1 | 82.74 | 74.25 | 6089/7680 | 24/32 |
| SD Dual | 1 | 83.88 | 27 | 6056/7680 | 24/32 |

- Against the original: 5412 LC and 18 EBR become about 6050 LC and 24 EBR.
- `emulate_transparency` count is unchanged at 2; the new RAMs map as "don't care on collision".
- Checks:
  - GHDL elaboration is clean.
  - Two 1080p decimation-1 sims (bear; Cyn/Mag Nearest; 2x by 8x; S7 Off; Dither 0) match the integer
    model on 0 of 129,600 blocks at zero offset: Off against the original model, On against the Smooth
    model.
  - Off and On differ from each other on 16,235 blocks.
  - So there is no column shift or row drift, and Off is the original.

`out/rev_b/ron/cga_diag.vmprog`.

## Files

- Model, table, stills and flicker maps: `.inkdiag_work/cga/`, with `model.py`, `table.py`,
  `flicker_table.txt`, `stills/`, `flickmaps/`, `stab_why.log` and `offset.log`.
- Sims (1080p, decimation 1, bear, Cyn/Mag Nearest, 2x x 8x): `.inkdiag_work/cga/sim/`.
