# Lamella — summary

## v1.1.1, 2026-12-31: Copper is copper

- Ron saw Copper blue on the hardware ("yes at 0 the palette looks blue", then "make it really copper"). The palette table is already in the output's colour order, but the output swapped U and V on every line whose HSYNC-to-picture distance is even, which is all of them in every HD format (only 480i was right). The swap (`out_swap`) is now for the stored camera colour (S7 Source) only.
- Checked at 1080p30, 720p60 and 480i: the same mean colours per palette in every format; Source unchanged. The power-up picture turns from blue to copper, Ice is blue, Brass is yellow-orange, Chrome a little cooler. Presets keep their values and change colour with their palette.
- Stock build 8/8 on seed 33: HD Analog 92.14, HD HDMI 104.74, HD Dual 94.89, HD Standalone 95.39 MHz.

## v1.1.0, 2026-12-31: approved changes of the published-set review

- **Depth works over its whole travel** (p_seq steps 9 to 11): the slider is a share of the strongest lens the tile size allows, Sv = depth x min(192, cpt/16) and Sh = depth x min(128, cpc/16), instead of a product that was cut off afterwards. The default moved from 512 to 694 (68 %; the display now reads 0 to 100 %): the vertical lens is exactly the old one, the horizontal one a little stronger (86 against 73). 0 % and 100 % look as before.
- **The wall stands still** (p_ctrl): K1 to K4 are held (`kh`) and follow only a change of 4 counts or more, or a reading within 4 counts of an end; they load unconditionally until the first field. Checked with 3 counts (nothing moves) and 5 (moves).
- **K6 at the bottom is Copper**: the default is the first metal, so the label-index decode is gone; positions 0 to 3 used to jump to Ice, Brass and Chrome.
- **Edges**: the first and last pixel are their own neighbours in the [1 2 1] (x5 stays outside the line, d7 loads the first pixel).
- Five new presets: Tall Slats, Glass Bricks, Inside Out, Loose Tiles, Night Plate. Between them they use every palette, Source, Concave, Shuffle and Negative.
- Size: HD Analog 6,756 LC, 23 RAM; 98.8 MHz on the program's seed 33, 101.8 / 105.1 on 1 / 2.

The picture re-rendered as a wall of glossy metal tiles (after a reference
still of stair-stepped, lensed chrome slats reflecting a copper / lime /
steel landscape). The incoming frame is averaged into a coarse store and
every output pixel is redrawn from it: leaning columns of rounded tiles,
each a small convex lens (magnified middle, ~1.4 tiles crushed into the
rim), a bright rim line and a dark groove, adjacent columns staggered so the
image steps diagonally across the wall. Tone goes through a metal palette;
dark tiles carry a brushed grain.

Build (stock LZX flow on core 1.0.3, seed 33, 8 of 8): MHz HD Analog 98.76, SD Analog 92.79, HD HDMI 103.25, SD HDMI 91.96, HD Dual 97.55, SD Dual 97.46, HD Standalone 89.69, SD Standalone 89.99; HD HDMI HSYNC -1.95 ns.

## Status

- v0.1.0 built 2026-10-16, NOT flashed. Look calibrated against the reference
  with `tools/proto.py` (float look-proto, not bit-accurate; `--emit` writes
  the ROM tables).

## Controls

| Control | Function |
|---------|----------|
| K1 Columns | 3 .. 16 tile columns across |
| K2 Rows | 2 .. 12 tiles over the height |
| K3 Stair | bipolar stagger per column (up to ±½ tile), content steps with it |
| K4 Lean | bipolar column slant (up to one column over the height) |
| K5 Gloss | rim highlight / groove strength, 0 .. 2× |
| K6 Palette | Copper (reference) / Ice / Brass / Chrome |
| S7 Colour | Palette (tone → palette chroma) / Source (stored chroma) |
| S8 Shape | Convex / Concave (lens sign) |
| S9 Shuffle | hashed per-column stagger on top of the stair |
| S10 Brushed | hashed horizontal grain in the dark tones |
| S11 Negative | |
| P12 Depth | lens strength, 0 .. the strongest this tile size allows (flat tiles .. hard rim crush + centre zoom) |

## Architecture

- **Store**: 64x64 luma (8 bit) + 32x32 chroma (U4 V4), two banks
  ping-ponged by field parity; each grid split into 4 sub-banks by
  (col parity, row parity) so one registered read per sub-bank gives all four
  bilinear taps (feedback's layout, `no_rw_check` on all 8). 20 EBR + 1
  profile ROM + 2 palette ROM = 23 EBR.
- **Write**: input at k=1, one-pole IIR along the line (k=4 wide / 3 narrow,
  chroma +1), captured by a 64-cell DDA; luma rows on the row's middle line,
  chroma rows on the even→odd luma-row line. Chroma stored canonical (swap
  by the capture line's hsync→avid parity, swap back by `line_par` at output).
- **Geometry** (per pixel, Q16 DDAs): column phase `ca` (lean per line), store
  x; per line: tile row phase, store y. Tile phase = row phase + stair·c
  (8×9 multiply) + hashed stagger; content y += stairC·c. Local (lx, ly) →
  distance from the tile centre with a corner-rounding term
  (`d8 + eex²/4`, eex = excess past 7/8 of the half width) → profile ROM
  {delta (signed Q8 tiles), highlight}. Lens: `dv = delta × Sv`, `du = hd ×
  Sh` (operands split hi/lo nibbles, one stage each), sign per tile half,
  added to the store coordinates (wrap mod 64 cells).
- **Per-frame sequencer** (vblank, ~250 clocks): 16×16 serial multiplier +
  23/12 serial divider: `kxc = 2^22/W`, `kyc = 2^22/H`, `cpc = 2^18/ncol`,
  `cpt = 2^18/ntile`, then dcx, dry, dcy, stairC, Sv (clamped 24 cells/tile),
  Sh (16 cells/column).
- **Tone**: negative → grain (hash of {column, tile, ly}: `ly·157 xor
  rotl(c·45 + t·90, 5)`, ×1.0625, xor-fold; spot-checked |corr| ≤ 0.05 on
  all axes) scaled by darkness → contrast ×1.5 about 120 → palette address
  `pal & tone(7..1)` (512×16 EBR) → Y = 64 + 3·tone (+ highlight × gloss ×
  5/16, lower rim halved), clamp 64..800 → parity swap → blanking gate →
  [1 2 1]/4 on Y/U/V (HD HDMI bar conditioning, built in from the start).
- Latency C_LAT = 40 (38 stages + 2 pad), identical in all modes; the output
  is drawn from the store only, no live video carried through the pipe.

## Build

Standalone yosys (program only): 3309 LUT4, 1128 carry, ~3180 FF, 23 EBR,
`emulate_transparency` 0.

v0.1.0, 2026-10-16, builder default router2, all six on seed 1:

| Config    | Fmax (MHz) | LC          | Seed |
|-----------|-----------:|------------:|-----:|
| HD Analog | 90.37      | 6929 (90%)  | 1    |
| SD Analog | 95.27      | 6929        | 1    |
| HD HDMI   | 83.82      | 6933        | 1    |
| SD HDMI   | 91.51      | 6927        | 1    |
| HD Dual   | 76.60      | 6934        | 1    |
| SD Dual   | 85.49      | 6940        | 1    |

23/32 EBR. HD Dual is the tight one (2.3 MHz over Fmin); if a rebuild misses
there, measure the seed spread first.

## v0.1.1: stock LZX SDK rebuild (2026-12-05)

- Latency 40 clocks, already a multiple of 4: `processing_delay_clks` and `C_PROCESSING_DELAY_CLKS` declared (the stock LZX SDK requires them); no logic change.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 97.48 / 100.34 / 105.24 / 83.89 MHz (analog / HDMI / dual / standalone), max 6,830 LC. Not yet flashed on the new core.
