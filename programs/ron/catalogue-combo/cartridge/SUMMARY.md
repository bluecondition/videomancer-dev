# Cartridge — summary

Catalogue combo #15 (seed 20260914): cartoon / cel shading (ink outlines + flat
luma bands) + retro palette quantization. v0.1.0 (2026-09-10) was flashed and
liked ("cartridge is good", 2026-09-11). v0.2.0 is the first finalizing pass,
built from a review of v0.1.0 on 2026-10-12.

## v1.1.1, 2026-12-31: Ron's answers on the question page

- **Handheld with big pixels**: K3 = 900, 160 pixels across, as on the real handheld (was 2-px cells). TOML only.

## v1.1.0, 2026-12-31 (approved changes of the published-set review)

- **inking-floods**: P12 is the pen alone now, eight sizes (`C_TAP_*`, `C_EXT_*`: lines 2, 4 .. 16 px at 1080p), and the threshold never falls
  under P12 / 32 (at most 20): a bold pen asks for a real edge. On the noisy clip at K1 25 the mean brightness now rises with the slider
  (285, 394, 561, 552, 550 at P12 0, 300, 600, 800, 1023); before it fell to a flat dark field from 60 % up.
- **presets-lost-look**: Handheld, Fantasy, Red Goggles and Colour Ink hold the values they were made for (K3 Width's 2-px pen is P12 130
  with K1 a little higher for the same threshold; Handheld K5 600 -> 350, because K5 now breaks the four shades into dots; Red Goggles K6
  350, it was very dark). Comic Strip keeps its look: K1 70 / P12 200 give the same ink as 90 / 500 did, and K2 Off with K5 774 is the
  closest to its old colours (S8 used to be Palette First there).
- **clean-lines**: S8 = Lines, Raw (default) or Clean. Clean (p_tone, after Prism): 8-px cell sums, a one-pole down the picture in two
  256 x 16 stores, two across that read ahead by their own delay; ink where the tone crosses a K2 band edge (Off: six bands), a pen wide,
  blended by quarter-pixel distance, K1 = the slope a line needs. The bands always come before the palette now.
- **dither-invisible**: K5 also dithers the brightness before the band ROM, one K2 band wide (K2 Off: a fifth of the range). K5 0 is
  unchanged.
- **console-pixels**: K3 = Pixels, Fine or 480 / 240 / 160 across (4 / 8 / 12 px at 1080p, 3 / 5 / 8 at 720p, 2 / 4 / 6 at SD). Averages and held
  cells live in the existing line RAM; ink runs along cells, Clean draws where a band edge lies between a cell and its left or upper
  neighbour (four bands with K2 Off), dither steps per cell.
- HD Analog 6778 cells (was 4052), 24 RAM, 91.3 MHz (seed 1), 94.9 (seed 2); HD Dual 86.0 / 90.7, HD HDMI 94.5, HD Standalone 96.0 / 92.6. SD Dual
  packed with 28 of 32 RAM. Latency unchanged (40). With K5 0, K3 Fine, S8 Raw and P12 0 the 1080p30 picture is identical to v1.0.1 (four
  scenes); at power-up only the dither dots are new. 480i, 1080i, 720p and 1080p show the same pixels and lines.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 91.34, SD Analog 95.56, HD HDMI 94.54, SD HDMI 90.76, HD Dual 85.95, SD Dual 95.94, HD Standalone 96.01, SD Standalone 94.42; HD HDMI HSYNC -0.40 ns.

## Controls (v0.2.0)

| Control | Does |
|---|---|
| K1 Edge | ink threshold (lower = more ink); the whole travel is live |
| K2 Levels | luma bands: Off / 10 / 8 / 6 / 5 / 4 / 3 / 2, spread over black..white |
| K3 Width | ink weight 1 / 2 / 4 / 8 px → lines 2 / 4 / 8 / 16 px, in both directions |
| K4 Palette | Gameboy, Virtual Boy, CGA, ZX Spectrum, Apple II, C64, EGA, Pico-8 |
| K5 Dither | 4×4 Bayer dither before the quantizer (2-px cells in HD) |
| K6 Range | luma gain into the bands and palette, 0–400% (100% = unity) |
| S7 Ink | Black / Tinted (darkest palette luma carrying the fill's hue) |
| S8 Order | Bands First (bands, then palette) / Palette First (palette, then its luma banded) |
| S9 Edges | Ink / Original colour |
| S10 Luma | from the palette / from the cel bands (palette hue only) |
| S11 Invert | luma inverted (black ↔ white) before the bands and palette |
| P12 Inking | takes the threshold down to ¼ and adds up to 3 weight steps |

## v0.2.0 changes (from the v0.1.0 review)

Bugs:
- Labelled-default trap: the firmware loads a labelled default as its label
  index, so v0.1 opened on Gameboy / 8 bit / 1 px instead of EGA / 4 bit /
  2 px. Small values are now honoured as an index until each knob first reads
  a real position (infrared's guard).
- The Levels decode didn't match the label zones (5 labels split 1024 evenly,
  the code split it 1/2/2/2/1 of 8ths). Levels now has 8 labels: a
  power-of-2 decode that matches exactly.
- Levels 8 / 6 / 4 bit did nothing in the default order: the quantizer LUT
  only reads Y4 Cr3 Cb3. The posterize also ORed in a half-step bit, which
  raised neutral chroma by +2..+128 codes (grey got a colour cast) and lifted
  black. Levels is now luma bands spread evenly over black..white from a ROM
  (`C_POST`). Chroma is no longer posterized, so greys stay neutral.
- The CGA palette was full range: black at code 0 (below black level), white
  at 1020, chroma about 14% hot. All palettes are now generated in studio
  range by `tools/gen_tables.py`. Gameboy, C64 and EGA come out within ±1 code
  of v0.1.
- The LUT cells were not centred: a neutral grey was looked up as Cr/Cb
  576/576 and black as Y 96, so greys could pick a tinted entry. The cells are
  now centred on 64k (luma) and 128k (chroma), so black and neutral are cell
  centres.
- The picture was 8 px left of its syncs: video latency was 24, syncs 16. The
  last 8 columns showed the source's blanking through the palette. Video and
  syncs now share one latency.
- Ink bars down both frame sides: the edge taps read blanking at the line
  ends. Horizontal edges now need both taps inside the line.

Hardware contracts:
- Generated avid (damier / aurora / infrared parity-locked start, field-latched
  width). Cartridge draws its own palette colour, so the aurora rule applies.
- HD HDMI bar fix (damier v0.4.4): [1 2 1] on Y/U/V plus luma scaled to white
  ~775, before the gate. Ink lines and dither are full-swing pixel edges that
  move with the video.
- Raw video is no longer carried ~20 FFs deep for S9 Original. The picture
  now comes out of the line RAM.
- Controls are latched in vertical blanking (avid absent for 2048 clocks), so a
  knob can't tear the ink counter mid-frame. Nothing is keyed to vsync edges.

Look / controls:
- **Vertical ink**: horizontal lines in the picture now get outlined. v0.1
  only had a horizontal gradient. The picture is shown one line late. A
  2048×32 line RAM holds {row y−1 Y8 Cr6 Cb6, row y−2 Y8, ink counter 4}. The
  vertical gradient |Y(y) − Y(y−2)| marks the two rows straddling an edge. A
  per-column counter extends that ink downward so a horizontal line is as
  thick as a vertical one: 2 / 4 / 8 / 16 rows, with 1 row above the edge and
  the rest below. The first output row is black, because it would show the
  line before the frame.
- K1 Edge: the threshold is now 2..105 (8-bit luma) over the full knob. v0.1
  ran 0..1023 against gradients that top out near 876, so the top half of the
  knob showed no ink. P12 now scales the threshold (down to ¼) instead of
  subtracting from it, so the slider acts the same at any K1. The default
  moved 120 → 280 to keep about the same ink as v0.1's default.
- K4: 8 palettes (was 4). The monochrome handhelds (Gameboy, Virtual Boy) are
  matched on luma alone, with the shades spread evenly. The Virtual Boy's
  brightest red is darker than mid grey, so a nearest-colour match would send
  highlights to black.
- K5: Bayer cells are 2 px × 2 rows in HD (1-px dither at 1080p reads as flat
  colour, and the bar fix's [1 2 1] would erase it). SD keeps 1-px cells,
  keyed on frame rows so the two fields interleave a proper 4×4 pattern.
- K6 Range is displayed 0–400%, so its unity default reads 100% (was 25%).
  Range now comes before the bands, so it also moves S10's cel luma.
- S7 relabelled Black / Tinted (behaviour kept: darkest palette luma with the
  fill's chroma). v0.1 called it "Palette", but the darkest entry is black in
  6 of the 8 palettes, so that reading would make the switch dead.
- S11 Invert maps 16 ↔ 235 (v0.1's bitwise NOT sent black to super-white).

## v0.2.2 (2026-10-18): resolution scaling

- **K3 Width follows the screen height.** The ink weight was in pixels and
  field lines, so at 720p the ink was 1.5x heavier relative to the picture.
  At SD it was worse: the downward extension counted 16 FIELD lines (~7% of
  the height), which made long drips under every edge, and horizontal ink was
  ~2x thicker than vertical. The taps and the extension now come from
  per-mode tables (timing ID). At 720p they are 2/3 of 1080p's: lines 2 / 2 /
  6 / 10 px. At SD, vertical edges mark one field line and the lines are
  1 / 1 / 2 / 4 field lines by 2 / 2 / 4 / 8 px. The thinnest weight is the
  edge kernel's 2-px floor everywhere, so at 720p and SD "1 px" and "2 px"
  look the same. The labels are px at 1080p.
- **SD dither used only 2 of the 4 Bayer rows.** The rows were keyed on
  field_n, which the hardware ties high. They now step every field line, so
  SD gets all 16 dither levels.
- 1080p is bit-identical (pixel diff 0). The six tap spacings are picked a
  clock early (the same samples, one tap upstream), so the subtract keeps its
  stage. +~60 LUT standalone.

Build (v0.2.2, router2, all seed 1): HD Analog 96.51, HD HDMI 88.64, HD Dual
88.10 MHz; SD Analog 90.93, SD HDMI 83.36, SD Dual 83.37 MHz. 4,384–4,393 LC
(57%), 22/32 EBR.

## Build

`./build_combo.sh cartridge` → `out/rev_b/ron/catalogue-combo/cartridge.vmprog`.
Tables: `python3 tools/gen_tables.py` rewrites the block between the GENERATED
TABLES markers in cartridge.vhd.

v0.2.0 build (2026-10-12): all 6 configs pass on seed 1 (router2 default).
HD Analog 87.0, HD HDMI 93.8, HD Dual 94.3 MHz; SD Analog 101.5, SD HDMI 101.6,
SD Dual 88.0 MHz. About 4,240 LC (55%), 22/32 EBR (16 of them the line RAM; the rest are
the LUT and the palette and band ROMs). Latency 33 clocks in all modes. v0.1.0
was 78–96 MHz HD at 3,589 LC and 1 EBR (its palette ROMs sat in logic).

HW status: v0.2.0 not flashed yet.

Presets: hand-written (Default, Handheld, Comic Strip, Colour Ink, Red
Goggles, Fantasy). The v0.1 three were remapped onto the 8-palette knob
(Handheld = Gameboy, Comic Strip = EGA, Colour Ink = C64). Recapture them with
capture_preset.sh.
