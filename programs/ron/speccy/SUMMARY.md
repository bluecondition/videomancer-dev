# SPECCY — ZX Spectrum re-render (v0.1.0)

**Status: HW-iterating.** Flashed 2026-11-17: Ron said "it looks good" and had the defaults captured from
the device (Level 265, Colour 413, Camera 822, Clash Off; the other controls as built). Presets are still
hand-written placeholders. Timing-closed on all six configs, GHDL-rendered at SD / 720p / 1080p.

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
| S8 | Bright | All / Auto (a cell drops to the dim set unless half its lit pixels are bright) |
| S9 | Night | blue shadows, yellow highlights, no white |
| S10 | Border | Off / Load: a 4:3 window with tape stripes (red / cyan pilot, blue / yellow data) |
| S11 | Source | Video / Osc (drifting triangle lattices) |
| P12 | Dither | depth, from flat poster shapes with dithered edges to full-range dither |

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
