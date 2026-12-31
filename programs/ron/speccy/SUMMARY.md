# SPECCY — ZX Spectrum re-render (v1.1.1)

**Status: HW-iterating.** Flashed 2026-11-17: Ron said "it looks good" and had the defaults captured from
the device (Level 265, Colour 413, Camera 822, Clash Off; the other controls as built). The presets were
rebalanced around those defaults in v1.1.0. Timing-closed on all six configs, GHDL-rendered at SD / 720p / 1080p.

## What it does
Redraws incoming video as a ZX Spectrum loading screen, after the castle reference picture
(`.speccy_work/reference.png`, a true 256x192 Spectrum screen: 8 colours, 53 % black, 24 % blue, 764 of
768 cells holding one or two colours):

- chunky square pixels on a grid sized to the screen height;
- the machine's eight saturated colours (plus the non-BRIGHT set on a switch);
- ordered-dither textures: Bayer, horizontal streaks, diagonal hatch, stipple;
- the attribute rule: every 8x8-pixel cell holds only two colours, which is where the blocky colour clash
  comes from;
- Night tones (black -> blue -> yellow, no white), the reference picture's palette;
- a tape-loading border on a switch.

## How it works
1. **Sample** (the CGA / C64 scheme, HW-proven there): on the first video line of each pixel row, every
   pixel averages its first 2^k input pixels.
2. **Quantize**: camera gain, chroma gain, YCbCr -> RGB by shift-adds, then one bit per channel against
   the Level threshold plus the dither offset of that pixel. Night lowers the blue threshold by 220 codes
   and turns white into yellow. The 3-bit colour goes to a per-column line buffer.
3. **Attributes**: the 3-bit colours are counted per cell: eight 7-bit counts per cell column in block
   RAM, added to once per sample line (this line's eight pixels are counted in registers first, then one
   pipelined read-modify-write per cell). After each sample line a scanner (one colour per clock) keeps the
   two largest counts and writes them to the attribute map. The map has two banks, swapped per field, so
   the picture always reads last field's finished map.
4. **Display**: each pixel shows whichever of its cell's two colours is nearer to its own colour. The
   distance is `(colour xor candidate)` read as a number, which weights G, R, B as 4, 2, 1 (the Spectrum's
   own colour numbering), so it never ties.
5. Palette (white 768, chroma nominal, non-bright = 3/4), [1 2 1]/4 smoothing on Y / U / V (the HD HDMI
   bar guard, built in), blanking gate. Latency 11 + 1 pad = 12 clocks in every mode.

Chroma: internals are BT.601. The hardware's U/V swap is applied once at the input mux and once at the
palette output, and flipped on any line whose hsync->avid parity differs from the usual one.

## Controls
| | | |
|---|---|---|
| K1 | Size | Fine 4 / **ZX 6** / Big 8 / Chunky 12 / Huge 16 (virtual 1080-line units; cells are 8x8 pixels) |
| K2 | Pattern | Bayer / Streak (horizontal dashes) / Hatch (diagonals) / Stipple (hashed grain) |
| K3 | Level | threshold: up = more ink, down = more black |
| K4 | Colour | chroma gain before the cut, 0 (tones only) .. 4x |
| K5 | Hue | channel order: RGB / GBR / BRG / RBG / BGR / GRB |
| K6 | Camera | source gain, 0 = black, 100 % = 1.5x (default) |
| S7 | Clash | On = two colours per cell / Off = free 8 colours per pixel |
| S8 | Bright | All / Auto (a cell drops to the dim set unless half its lit pixels are bright: 142 codes above the Level threshold) |
| S9 | Night | blue shadows, yellow highlights, no white |
| S10 | Border | Off / Load: a 4:3 window with tape stripes (red / cyan pilot, blue / yellow data) |
| S11 | Source | Video / Osc (drifting triangle lattices) |
| P12 | Dither | depth, from flat poster shapes with dithered edges to full-range dither |

## v1.1.1, 2026-12-31 (Ron: "make them roll")
- **S10 Load, pilot tone**: the red / cyan bands roll up the screen, 9 virtual lines per thirtieth of a second, in every format. They
  stood still because the roll was skipped once the stripe counter was below one step at the top of the picture. The place of the first
  stripe is now kept on its own (`s_rl_cnt`, `s_rl_tog` in `p_trk`), stepped once per field over the stripe's end, and loaded into the line
  counter, so the number of lines a source sends no longer moves the bands (at 480i it would). Measured on the picture, virtual lines per
  field: 1080p30 9.0, 1080p24 11.25, 720p60 4.5, 480i 4.5, 576i 5.6, 1080i 4.5.
- The blue / yellow data bands flicker as before. Everything without the Load border: d = 0.
- 4,742 cells, 13 RAM, 93.1 MHz (HD Analog, seed 1). Latency check PASS, 12.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 93.07, SD Analog 92.23, HD HDMI 97.12, SD HDMI 92.43, HD Dual 86.95, SD Dual 93.07, HD Standalone 91.42, SD Standalone 87.34; HD HDMI HSYNC -1.57 ns.

## v1.1.0, 2026-12-31 (approved changes of the published-set review)
- **Presets** (`speccy.toml`): Level 290-360, Colour 250-550 (Mono Hatch 0),
  Camera 822 as in the defaults; size, pattern, hue, switches and Dither kept.
  Castle Night got Colour 250 rather than 400+: with less chroma the mid tones
  go blue instead of red. Mean luma on the faces clip 300 -> 147 (Castle Night),
  319 -> 174 (Poster Flat); power-up 174.
- **S8 Auto** (`s_thrh` in `p_ctl`, P8 in `p_col`): bright = 142 codes above the
  Level threshold instead of a fixed 580. The same at Level 50 %; at the default
  Level mean luma falls 256 -> 221 (street), 175 -> 158 (faces) when it is
  switched on; before, 255 -> 251 and 174 -> 169.
- **Osc jump**: the animation clock `s_ft` counts eighths in 14 bits (2048
  thirtieths of a second); the half-speed term `o_pc` now runs through a whole
  turn before it wraps, so nothing jumps every 1024 fields.
- **Same speed**: `s_spd` eighths per field (4 / 5 / 8 / 10) steps the Osc drift
  and the pilot / data change of the Load border, `s_roll` the pilot stripes.
  1080p30 as before; the random data stripes stay new in every picture.
- **Right edge** (stage 7 of `p_disp`): the palette register holds the line's
  last pixel for one clock, so the smoothing no longer mixes it with the unused
  column behind it. The left edge was right already.
- **Knob bottom**: K1 takes raw 0..4 as a label index only until it has moved
  (`s_k1_live`); K2 and K5 default to their first choice, so their index decodes
  are gone.
Seen, not changed (not approved): the red / cyan pilot stripes roll for a few
  fields and then stand still, because the roll is skipped once `s_ld_cnt` is
  below one roll step at the top of the field. Published behaviour.
- 4700 cells, 13 block RAMs (HD Analog, stock core); routed 91.6 MHz on seed 1,
  95.9 on seed 2. Latency 12 unchanged. 1080p30 power-up, Osc, Load border and
  Bright Auto at Level 50 % identical to v1.0.0 except the last pixel column.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 91.63, SD Analog 97.31, HD HDMI 88.97, SD HDMI 97.58, HD Dual 91.22, SD Dual 89.37, HD Standalone 95.97, SD Standalone 87.77; HD HDMI HSYNC -2.65 ns.

## Build (2026-11-16, router2, all seed 1)
HD Analog 86.7 MHz, HD HDMI 91.2, HD Dual 81.2; SD 82.4 / 84.5 / 87.3. 5060 LC (66 %), 13 / 32 RAM
(attribute banks 8, cell counts 4, line buffer 1).
The first cut had an 11x10 chroma multiplier whose operand net was the critical path (75.1 MHz on HD
Analog); chroma / 4 times a 7-bit gain fixed it.

## Resolution
- 1080p: ZX pixels are 6x6, cells 48x48 (320x180 pixels; the real machine is 256x192).
- 720p: 4x4 exactly; the same picture.
- SD: 3 px wide, 240x180 pixels on the 4:3 screen. **A pixel row is 1.35 field lines at 480i, so rows
  alternate one and two lines** and the dither rows are uneven. Fine (4) is under one field line a row:
  some rows are never sampled. Big and up are regular.
- Border Load crops the picture to the window; it does not shrink it.

## Still to confirm on hardware
Ron has seen it at HD and liked it; none of these were reported on specifically: hue (Night should give blue shadows and yellow highlights, not red /
cyan), bars on HD HDMI with Fine + Bayer, and whether the knob at rest flickers a size or pattern zone.

## Files
`speccy.vhd`, `speccy.toml`. Work files (prototype `proto.py`, reference, renders): `.speccy_work/`.
