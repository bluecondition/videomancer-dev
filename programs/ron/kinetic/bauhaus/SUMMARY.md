# Bauhaus (Kinetic)

## v1.1.1, 2027-01-01: named settings

- K5 Colour has 16 named settings (Ink, Paper, Bauhaus, Vega, Outrun, Ultra, Ocean, Ice, Moss, Citrus, Terra, Ember, Gold, Candy, Mint, Plum) instead of the numbers 1 to 16; it starts on Bauhaus as before. The colours, their order and the presets are unchanged.
- At program load the firmware writes the start label as its number, not a knob position; the program takes the register that way until it first reads a position (16 or more). The knob's zones and their 8-count hold are as they were.

Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 90.91, SD Analog 90.53, HD HDMI 80.55, SD HDMI 87.32, HD Dual 80.10, SD Dual 82.65, HD Standalone 77.56, SD Standalone 82.34; HD HDMI HSYNC -0.53 ns. HD Analog 7196 cells, 27 block RAM.

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **K6 Camera, bottom half** (`bauhaus.vhd`, p_ctrl, zc 52 .. 54): below K6 512 the cell threshold is c_t = 125 + (512 - k) x 3/32
  (171 at k = 8) instead of 13 + (1023 - k) x 7/32 (237 at 0), so the brightest cells turn into the picture from the
  first few percent. From 512 up nothing changed (125 there on both lines); k < 8 sets 255 = the poster alone. Street clip,
  old against new (10-bit codes): K6 32 d 10.6, 128 d 10.7, 256 d 11.9, 384 d 13.7, 512 / 756 / 1023 d 0. On the faces clip
  each of 32, 128, 256, 384, 512 shows more cells than the one before. Sequencer only, the pixel path is untouched.
- **Preset Shape Halftone**: K1 0 (was 250), K4 1023 (was 512): small tiles at full contrast, bright places go solid and the
  subject can be followed (street d 242, faces d 168). The other presets keep K4 512.
- **Same speed in every format** (s_rk, s_ospd): the wave's rate constant and the Osc drift are stepped in eighths of the 1080p30 step
  (60 fields/s 4, 50 5, 30 8, 24 / 25 10). 1080p30 is unchanged; 720p60 and SD ran twice as fast before.
- Done before this pass: HSYNC / VSYNC wait four clocks (latency 48), the Osc counter has 11 bits (14 now), all presets store twelve controls.
- Regression: power-up and all presets at their published register values d = 0.00 (720p); power-up d = 0 at 1080p30 and 480i too.
- **Two changes for the build only** (pictures d 0.00): c_off (zc 45 .. 48) is summed from unsigned terms, because the old signed
  c6_e put one net on two pins of a LUT and HD Dual hung in the router on seed 2 (the 1.0.0 code had it too); the start of
  the blend table fill is decoded one clock ahead (t_go), it was the slowest path everywhere (HD Analog seed 2: 73.5 -> 85.8 MHz).
- Size: 7,175 cells, 27 RAM (HD Analog); 7,289 cells, 28 RAM (HD Dual). Fmax on seeds 2 (the TOML's) / 3 / 4: HD Analog
  85.8 / 81.6 / 81.9 MHz, HD HDMI 87.7 / 90.7 / 92.6, HD Dual 81.2 / 81.5 / 86.7, HD Standalone 78.0 / 80.1 / 80.1.
  Latency check PASS, 48.
- Motion stepped once per field: c_ph (wave phase, zc 20) and s_ot (Osc lattice drift), both by the eighths above.
- Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 85.83, SD Analog 85.71, HD HDMI 87.67, SD HDMI 91.67, HD Dual 81.17, SD Dual 76.73, HD Standalone 77.96, SD Standalone 77.94; HD HDMI HSYNC -0.52 ns.

**v0.2.0 (2026-11-23): K4 Rate -> Contrast** (see the last section). Flash `out/rev_b/ron/kinetic/bauhaus.vmprog`.
v0.1.3 sources + vmprog kept in `.heirloom_work/rb_bauhaus/*.v0.1.3`. (Older build notes are kept below.)

## What it draws

A grid of shape tiles, after Bauhaus geometric posters and the generative "shape tile" grids that descend from
them: every cell holds one primitive in two flat palette colours (a cell colour and a figure colour). At the
defaults (Bauhaus palette, about 14 x 8 cells, full-bleed) it is a cream / red / blue / yellow poster of quarter
discs, quarter targets, half discs, discs, donuts, dots, triangles, half rectangles, bars, diamonds and squares.
A diagonal wave travels through the grid: where it passes, a figure shrinks to nothing, is swapped for another
(new motif, orientation and colours) and grows back, so the poster re-rolls in bands, never with a pop.

Figures (all = one anchor in the figure box + one radius):
- curved: quarter disc (4 corners), quarter target (ring + core, 4 corners), half disc (4 edges), and centred
  disc / donut / dot / target;
- straight: diagonal half (4 corners), half rectangle (4 edges), bar (across / down, thin / thick), and centred
  diamond / square.
Half the cells take the palette's ground as their cell colour, the rest A, B or the accent; the figure is always
a different colour.

## Element and state

- Element: a cell of pitch P; a cell boundary sits on the screen centre, so Scale zooms about the centre.
- State: its generation, a fixed-point number (10 fraction bits).
- theta = Spread x index - phase. Linear: index = column + row (a diagonal sweep). Radial: index = max + min / 2
  of (|column|, |row|) (an octagonal ripple from the centre). Layout = Mirrored uses |column|, |row| for the
  wave as well, so the motion stays four-fold symmetric (Linear then gives diamonds from the centre).
- state = 1/2 + Shuffle x wave(theta); wave = sine, or Snap (the first sixteenth of the sine stretched over the
  quarter cycle: 75 % dwell, quick eased flips).
- hash(column, row, floor(state)) picks curved / straight (against Mix), the motif, its orientation and the two
  colours. The hash is four add-and-xorshift rounds on 18 bits; its output bits were checked on a 64 x 64 x 16
  grid: bit means 0.499 .. 0.503, worst bit-pair correlation between neighbours 0.034 (rows), 0.010 (columns),
  0.012 (diagonals), 0.011 (successive generations); equal neighbouring motifs 6.5 % / 6.2 % (ideal 6.25 %).
- Figure size = min(1, 4 x distance of frac(state) from the re-roll): full for the middle half of a generation,
  shrinking to nothing at the swap.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | Scale | cell pitch 38 .. 332 virtual lines, exponential, glided (default 135: 14 x 8 cells) |
| K2 | Shape | figure inset: 0 % = full-bleed (default) .. 100 % = figures at 40 % of the cell with margins of the cell colour |
| K3 | Mix | share of straight motifs, 0 (all curved) .. 16 sixteenths (all straight); default 5/16 |
| K4 | Contrast | v0.2.0 (was Rate, now fixed at 640 = about 19 s per wave cycle): the camera halftone's contrast about the middle level, x 0.25 (0 %) .. x 1 (50 %, default: the v0.1.0 linear mapping) .. x 5 (100 % = the v0.1.3 default look), one octave per knob quarter, glided |
| K5 | Colour | the 16 shared palettes with hysteresis (ground, A, B, accent: all four are used as cell and figure colours). Was K6 until v0.1.1 |
| K6 | Camera | camera / Osc strength, default 100 % (v0.2.0): the luma threshold that hands cells from the poster to the halftone, brightest first. 0 % = the poster alone, 100 % = every cell above black; v1.1.0: flatter line below 50 %, so the brightest cells come in from the first few percent |
| S7 | Wave | Smooth / Snap (the grid dwells, then re-rolls in bursts) |
| S8 | Field | Linear (diagonal sweep) / Radial (octagonal ripple from the centre) |
| S9 | Gutters | Off / On: ground-colour lines between the cells, 4 px + 1/8 of the cell wide |
| S10 | Layout | Random / Mirrored (four-fold mirrored composition, figures and wave) |
| S11 | Source | Video / Osc |
| P12 | SHUFFLE | the headline: how many generations the wave spans, square law, glided. 0 % = a still poster whose figures only breathe (+-0.44 generation, never a re-roll) .. 32 % (default) = each cell re-rolls about twice per half cycle .. 100 % = +-4.4 generations, the whole grid re-rolling in waves |

Depth is the headline, so it sits on P12 and K3 became Mix (the spec's rule for this program).
Presets: Poster (defaults), Mirror Quilt, Flip Board, Slot Machine, Shape Halftone, Diamond Drift.

## Video

`program_type = "processing"`. The picture's luma picks the motif by coverage, so the picture shows as a
halftone of shapes:
- luma (>> 2, less 16) is smeared along x (1/16 one-pole) and HELD per cell: one sample per cell per line at
  mid-cell runs through a 1/8 filter down the lines in a block-RAM word per cell column, and a cell row uses
  the filter value of the line before the row (the field's first line: the smear at the cell start). Every
  cell is rigid: one level per cell, no per-line edges.
- level = held x 5 / 64 (0 .. 15) at K6 Camera = 25 % (v0.1.1: see "K6 camera pass"). Level 0 (black, under about 6 % luma) leaves the hash poster untouched, so
  with a black input or nothing plugged in the wave alone runs. Levels 1 .. 13 replace the cell with a disc
  (or a square, by Mix) on the ground colour that grows with the level: dot at the centre (3 sizes) -> quarter
  at a corner (3 sizes) -> half at an edge (3 sizes) -> full at the centre (3 sizes) -> the whole box. The
  orientation and the figure colour (A, B or accent) still come from the hash, and the figure still shrinks
  and swaps with the wave.
- On the light-ground palettes (Paper, Bauhaus, Candy, Mint) the level is inverted, so bright picture areas
  always show more of the lighter colour.
- Source = Osc substitutes the shell's drifting 640 x 540 triangle lattice at full swing at the same point:
  diamonds of graded dots / quarters / halves / full tiles drift across the poster.
The picture does not colour the cells (no Face switch here: both own switches are spent on Gutters and Layout).

## Engine

Chassis from louver.vhd ([A] timing / zone / glides / sequencer, [B] generated avid, [F] output conditioning);
[C], [D], [E] are this program's.

- Per field (vblank zone, "no avid for 1024 clocks"): glides (K1, P12), one 24-step serial multiplier in 10
  slots (pitch exponent, spread^2, cells per line, first pixel, first line, spread x first column / row,
  shuffle^2, rate), 2^-e and the pitch through the 2^(i/256) ROM, the wave phase step, and the blend table
  T(colour a, colour b, coverage 0 .. 8) = 144 words refilled by adders straight from the palette ROM.
- Per line: the row accumulator (cells, Q20), Spread x row by one adder at each row crossing, the three |dy|
  anchor distances, the box and gutter y distances, the row's phase terms.
- Per pixel (35 stages): column accumulator -> Spread x |column| -> Linear / Radial combine -> quarter-wave
  sine ROM -> Shuffle x wave (gated sums) -> state -> hash (4 stages) and size x box -> motif decode -> |dx|,
  |dy| -> two square ROMs + an R^2 / log2 R ROM -> edge function (disc, ring, core, diamond, rectangle) ->
  x (8 - k) / 8 and a two-step shift by the scale exponent (quarter octaves: cell px / 2R) -> coverage in
  eighths -> clipped to the figure box, gutter coverage (two small gated-sum multiplies by the cell size) ->
  blend table -> output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16 as two resynced 8-sums, luma [1 2 1]/4
  delayed to the same group delay, luma 13/16 toward black) -> blanking gate.
- One latency in every mode: C_LAT = 42 = processing_delay_clks. Generated avid (parity-locked start), virtual
  1080-line coordinates from the timing ID (SD shows the centre 4:3). Colours in the hardware convention
  (U register = Cr); chroma is carried at 8 bits up to the output filter.
- No per-pixel multiplier wider than 8 x 10 bits, no square root, no divider; every block RAM has no_rw_check
  (0 emulate_transparency in a standalone yosys run of the first RTL; the RAMs did not change after it).

## Status

**Shipped vmprog: the ROUTER1 rebuild of 2026-11-14** (same sources). Post-route Fmax: HD Analog 75.39 MHz; SD Analog 81.93 MHz; HD HDMI 80.37 MHz; SD HDMI 78.77 MHz; HD Dual 76.16 MHz; SD Dual 72.86 MHz. Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh kinetic bauhaus`. The router2 figures below are the first build, kept for the record; it was timing-marginal.


- Built 2026-11-14 through the shared queue with router2 (the builder default); rebuild with
  `./build_set.sh kinetic bauhaus`. Never flashed.

| Config | Seed | Post-route Fmax | LC |
|---|---|---|---|
| HD Analog | **4** (seed 1 stalled the router, 2 and 3 missed) | 78.17 MHz | 6722 |
| SD Analog | 1 | 75.84 MHz | 6723 |
| HD HDMI | **3** (1 and 2 missed) | 74.34 MHz | 6728 |
| SD HDMI | 1 | 61.90 MHz | 6724 |
| HD Dual | **3** (1 and 2 missed) | 80.43 MHz | 6731 |
| SD Dual | **2** (seed 1 stalled the router) | 70.36 MHz | 6718 |

- HD needs 74.25 MHz, SD 27. 6,731 LC at most (88 %), 23 of 32 block RAMs.
- **Timing is seed-marginal on HD**: HD HDMI passes by 0.09 MHz. This is the second build. The first build
  (sources and vmprog kept in `.kinetic_work/rb_bauhaus/build1_backup/`) closed HD Analog 78.04 (seed 1),
  HD HDMI 81.11 (seed 1), HD Dual 76.98 (seed 2) at 6,701 LC; the only RTL difference is the rectangle
  coverage rule in stage 31 (four compares after the 4-way shift instead of two) plus one ROM word, added to
  remove a one-row seam (see below). If a rebuild misses, the fix is to register the stage-31 shift first and
  do the clamp in a stage of its own (latency + 1), or try router1; the critical path was not profiled.
- The two router "stalls" were ended by hand, not by the builder's 900 s timeout: the seed-1 router sat at
  `overused=2` (HD Analog, 7 min) and `overused=4` (SD Dual, 3 min; a normal run takes under 2), so its make
  was killed and the builder went on to the next seed.
- GHDL render = integer model, black input, pixel diff 0, on the RTL as built:
  - 720p60 640 x 360 window, defaults: 0 of 228,960;
  - 720p60 640 x 360 window, Mix 900, Shape 200, Gutters On: 0 of 228,960.
- The same, on the first build's RTL (before the rectangle rule changed; the model was changed with it):
  - 720p60 full frame (1280 x 720), defaults: 0 of 918,720;
  - 720p60 640 x 360 window, Snap + Radial + Gutters + Mirrored, Shape 400, Mix 800, Spread 600, Rate 900,
    Vega: 0 of 228,960;
  - NTSC (480i, 720 x 243, both fields), a sim-only copy with the glides bypassed, Scale 300, Shuffle 800,
    Shape 300, Gutters On, Rate at centre: 0 of 173,988 on each field.
  The full 720p frame, NTSC and the Snap / Radial / Mirrored combination were NOT re-rendered after the change.
- The GHDL frame is the model's shifted 4 columns right with 4 blank columns at the left (the generated avid
  starts 4 clocks after the source's); the geometry is offset to match, so the grid's centre sits on the
  screen centre.
- Source = Osc and Video = selfie.jpg were rendered in GHDL (640 x 360 window): the same picture as the model
  with some cells one halftone level apart (7 % / 9 % of pixels differ on the first build's renders): the
  model does not reproduce the hold's exact sample phase (pipeline offset of the smear, the lattice's drift
  count).
- Rasters rendered in GHDL: 720p60 and NTSC 480i. No 1080i and no 1080p frame was rendered (time). The integer
  model draws the same picture at 1080p, 720p, 480p and NTSC (the centre 4:3 on SD): `modes_model.png`.
- Scale and Shuffle were simulated at two values each (defaults; 300 / 800 in the glide-bypassed copy); the
  glide itself is louver's code and was not exercised in a sim.
- Single-row check on the model (1-row-tall hard runs, 5 phases each): defaults 17 px, Gutters 4, Shape 600 2,
  Scale 0 % 11, Scale 100 % 11, Shuffle 100 % 15, Mirrored + Radial 22, Mix 100 % 43 (see the deviations).
- Renders: `.kinetic_work/rb_bauhaus/cmp_final.png`, `sheet.png` (control sheet, model), `strip.png` (motion, model).

## Cut / deviations

- Radial uses the octagonal cell metric max + min / 2, not a true distance.
- The concentric quarter rings are one ring (R/2 .. R) plus a core (R/4), radii in powers of two, not three
  equal bands.
- The "bar" shrinks along its length as well as its width while it re-rolls (so it can never become a
  1-px-tall full-width line).
- Source: level 0 keeps the hash poster instead of drawing the smallest dot, so black picture areas show the
  poster (needed so a black input is not a dead field of dots). Source-driven changes of a cell's level are
  immediate (no shrink-swap-grow, no hysteresis): a cell sitting on a level threshold can flip with camera
  noise. The held luma is taken just above each cell row (about 8 lines of filter), not at the cell centre.
- The halftone is coarse at the default Scale (14 x 8 cells); the Shape Halftone preset uses small cells.
- Edge softness is quantised: the coverage scale is rounded to quarter octaves (ramp width within about +-9 %
  of one pixel), and the box / gutter edges use the x pixel size, so on SD (non-square virtual pixels) the
  horizontal edges are slightly softer or harder than the vertical ones.
- Only Scale and Shuffle are glided; Shape, Mix and Spread read the knob directly.
- Cell edges with Shape = 0 and Gutters Off are hard (pixel-snapped), not anti-aliased: the figure box clip
  and the rectangles' own edges ramp on the OUTSIDE (full coverage at the edge), which at full-bleed belongs
  to the next cell. Ramping inside left a one-row lighter seam where a full-size bar or half rectangle met a
  neighbour of its own colour (42-px runs at the defaults); that is what the second build fixed. Rectangles
  are therefore half a pixel larger per side than their nominal size.
- Known thin features that remain: (a) while a rectangle shrinks or grows, its end passes within a pixel of
  the cell edge for a frame or two, a one-row gap up to half a cell wide (the 43-px run at Mix 100 %);
  (b) where a disc is tangent to its cell edge and the neighbour has the disc's colour, the wedge between
  them is one row tall over about 2 sqrt(2R) px (17 px at the defaults, more at large Scale).
- The picture's 8 filter columns at the left / right edge blend into the ground colour (louver's chassis).

## K6 camera pass (2026-11-15)

v0.1.1. Ron: K6 is the camera strength in every program, default 50 %.

- **K6 Camera** (0 .. 100 %, default 512) sets how strongly the picture (or the Osc lattice, which goes through
  the same path) drives the shape halftone. The held cell luma `held` (0 .. 239) becomes the level by
  `level = (held x g - off) / 256`, clamped to 0 .. 15, with `g = 5 k / 64` (k = the glided knob, 0 .. 79):
  - 0 .. 25 %: a plain gain (off = 0). 0 % = level 0 everywhere = exactly the black-input poster; the halftone
    fades in from the brightest cells; **25 % (k 256, g 20) = v0.1.0 exactly** (held x 5 / 64).
  - past 25 %: a contrast about the middle level (level 7 at held 90, about 41 % luma): off = (g - 20) x 90, and
    every cell that v0.1.0 would draw (held >= 13) keeps level 1 or more, so the shadows stay halftone and do
    not fall back to the poster. **50 % = contrast x 2** (the default), **100 % = x 4**: darker cells go to the
    full box, brighter ones to the dot (on the light palettes, inverted as before), a near two-tone halftone.
  - A plain 2 x gain was tried first and rejected: on the default (light) palette it pushed every mid-grey cell
    to the smallest dot, washing the frame out to the cream ground (selfie render). The contrast law keeps
    both ends.
- K6 is decoded per field in the vblank zone (states 40 .. 48: glide 1/8 of the gap per field with a +-4
  deadband, the gain, the offset by shift-adds). The pixel side is `held x g` as gated sums over three
  stages, the offset subtract and the level clamp: five single-op stages running while `k_held` is steady
  (it is latched at the cell start and read 10 clocks later), so no latency change (still 42).
- **Frozen**: K5 Spread at 354 (its default: a phase step of 0.06 cycle per cell, square law). It was the weakest
  knob: in a still it only re-phases which cells re-roll (sheet.png K5 row); it mainly shapes the motion.
- **K6's old function, Colour (all 16 palettes), moved to K5.** Presets: their Colour values moved to K5;
  Mirror Quilt (Spread 420) and Slot Machine (Spread 150) lose their own Spread.
- Renders (GHDL, 720p60 at decimation 2, selfie.jpg, glide-bypassed copy): `.kinetic_work/rb_bauhaus/k6sheet.png`
  (K6 0 / 256 / 512 / 1023 and Osc at 512). K6 0 = the poster; 256 = the v0.1.0 halftone; 512 and 1023 = more
  full boxes and small dots.
- **Build v0.1.1** (2026-11-15, `.kinetic_work/tools/k6build.sh kinetic bauhaus`): **router1, every config on
  seed 1**. Post-route Fmax: HD Analog 80.10 MHz, HD HDMI 83.04, HD Dual 80.58 (worst HD 80.10, up from
  v0.1.0's 75.39); SD Analog 80.85, SD HDMI 75.45, SD Dual 75.00. 7,058 .. 7,075 / 7,680 LC (92 %, v0.1.0
  6,731), 23 / 32 EBR (unchanged). Log `.kinetic_work/rb_bauhaus/build_v0.1.1.log`.


## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 now loads at 100 % (initial_value 1023, set with the version bump), and on bend / element programs the camera is 25 % stronger at the top of the knob (here x 1.25 at every position, 0 stays 0).

- **Element-type**: K6 sizes each cell's figure by the held camera luma (the shape halftone), so it got the +25 %.
- Change (per-field decode, state 44): the gain c_cg = 25 k / 256 (was 5 k / 64), 0 .. 99 (was 0 .. 79). The contrast
  knee now follows the gain (c_cg >= 20, about 20 % of the knob instead of 25 %), so the law stays continuous and still
  pivots on level 7 (held 90); 100 % = contrast x 5 (was x 4), 50 % = x 2.5. Widths checked: c_off <= 79 x 90 = 7,110
  (13 bits), held x c_cg <= 23,661 (15 bits), the level clamp unchanged. Pixel path and latency unchanged.
- Look: `.kinetic_work/rb_bauhaus/k6b/k6b_cmp.png` (GHDL, bear, 720p60 / 4, K1 = 0 for more cells, K6 glide snapped in
  scratch copies): the same poster; some mid-grey cells move one step further toward the full box or the dot.
- Build (2026-11-15, `.kinetic_work/tools/k6build.sh kinetic bauhaus`): **router1, every config on seed 1**. Post-route Fmax HD Analog 75.25, SD Analog 66.92, HD HDMI 84.74, SD HDMI 76.73, HD Dual 79.54, SD Dual 76.52 MHz (worst HD 75.25); 7,080 / 7,680 LC (92.2 %). Not flashed.

## v0.1.3: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`N - x` as `x - N`) while the GHDL
simulator computes it correctly, so every render showed the intended picture and the hardware did not (CLAUDE.md
VHDL traps; audit in `.heirloom_work/ghdl_sub_check/`). Rewritten as `to_signed(N, w) - x` / `-x + N`:

- **line 531** (none): Integer cell index of the first pixel, negated (= +ceil of the half-width in cells), as the
  multiplier operand for Spread x first column (slot 5). On hardware it was: v_i = +floor(c_x0). Because c_x0 itself
  is also reversed (line 639: +X instead of -X), this gives the first column of the HW's shifted grid, and line
  641's second reversal makes c_si0 = +spread*first column. Net: consistent with the shifted origin, no visible
  effect of its own.
- **line 534** (none): Negated integer row of the first line, operand for Spread x first row (slot 6). On hardware
  it was: Same as 531 for rows: cancels with 642 and tracks the shifted origin from 640. No visible effect of its
  own.
- **line 639** (major): First pixel's x in cells = -(c_du x (W/2 - 4)), so x = 0 (a cell boundary) sits on the
  screen centre: Scale zooms about the centre, Mirrored layout mirrors about the centre column, Radial ripples from
  the centre. On hardware it was: c_x0 = +X, so the column accumulator runs X .. ~3X: the cell origin lands about
  half a screen to the LEFT of the left edge (and, with 640, half a screen above the top). On screen: K1 Scale zooms
  about that off-screen top-left point (the grid flows toward/away from the upper-left instead of breathing about
  the centre); …
- **line 640** (major): First line's y in cells = -(c_dv x half height): row 0 on the screen centre. On hardware it
  was: c_y0 = +Y: rows run Y .. 3Y, the origin sits about half a screen above the top edge. Vertical half of the 639
  problem (zoom pivot, Mirrored has no top/bottom symmetry, Radial centre off-screen).
- **line 641** (none): Spread x first column = -(c_s x v_i), seeds the per-line Spread-x-column accumulator q2_si.
  On hardware it was: c_si0 = +(c_s x v_i); with v_i also reversed (531) this equals spread x the HW's (positive)
  first column, so the wave term matches the shifted grid. No visible effect of its own.
- **line 642** (none): Spread x first row, seeds the row term. On hardware it was: Cancels with 534 (see 641). No
  visible effect of its own.
- **line 891** (none): Spread x |row| for Mirrored / Radial: negate the (negative) spread term on rows above the
  centre. On hardware it was: Would leave the term negative (no abs) on negative rows. On HW today rows are never
  negative (origin moved above the top by 640), so this branch is never taken: no visible effect now. LATENT: if
  639/640 are fixed without this, Radial and Mirrored break on the top half (wave phase wrong above the centre).
- **line 949** (none): Spread x |column| for Mirrored / Radial (negate on columns left of the centre). On hardware
  it was: Only reached on HW at the smallest Scale where columns wrap past 63; there q3_t is already positive (q2_si
  does not wrap), so the missing negation happens to keep the wave continuous. Otherwise never taken: no visible
  effect now. LATENT: once 639 is fixed, Radial/Mirrored break on the left half.
- **line 1190** (visible): Outside-the-figure-box distance |v_fb| (1..127, 1/1024 cell) for the box clip s_cb = 8 -
  ob*kq/64: a one-pixel anti-aliased edge where a figure is clipped by the box. On hardware it was: q22_ob = 128 -
  |v_fb|: just outside the box the clip jumps straight to 0 (no AA), then about 1/8 cell (127/1024) outside the box
  the coverage ramps back up to full for ~1 px and cuts hard. Wherever a figure overflows its box (quarter discs,
  half discs, bars...), a thin ghost echo line of the figure appears in the …

**Build** v0.1.3, router1: HD Analog 78.46, SD Analog 72.87, HD HDMI 76.17 (builder seed, replaced: see HD skew), SD HDMI 81.11, HD Dual 76.16, SD Dual
74.83. 7243-7258 / 7680 LC, 23 / 32 EBR; all six seed 1. iceunpack OK. Not simulated, not flashed.
**HD skew**: NO WINDOW SEED (this netlist places HSYNC low) in r1 s1-200 + r2 s1-100 (router2 deterministic on re-route, misses timing): HD
HDMI router1 s90 (+1.74 / <= -0.42, 74.42 MHz; data 0.18 short, thin timing, cf. tartan); spare router1 s183 (+0.86 /
<= -0.98, 81.47 MHz). A full builder rebuild re-routes seed 1: re-install the seeds with
`.heirloom_work/skew_tools/install.sh` afterwards. If HD HDMI shows thin flashing lines or noise, try the spare
(sub-window HSYNC but clean data and timing), then report which one is clean.

## v0.2.0: K4 Rate -> Contrast (2026-11-23)

Ron (after flashing v0.1.3): replace K4 Rate with a Contrast control to dial in the camera better.

- **K4 Contrast** takes over the contrast law that K6 carried since the camera pass: level = (held x g - off) / 256 with
  off = (g - 20) x 90, pivoting on level 7 at held 90 (about 41 % luma). The old K6 glide (1/8 per field, +-4 deadband)
  now reads K4. g = b + m u / 256 over four knob quarters (u = k mod 256), one octave each, linear inside:
  0 % x 0.25 (g 5), 25 % x 0.5, **50 % x 1 (default, g 20 = the v0.1.0 linear luma -> level mapping)**, 75 % x 2,
  100 % x 5 (g 99). Below 50 % off goes negative: everything drifts toward the middle-size figure (a flat halftone).
  One adder (60u = 64u - 4u by an inverted operand + carry-in). c_off is now signed (14 bits).
- **K6 Camera** stays the strength (default 100 %), now as the threshold that hands cells from the poster to the
  halftone: held < c_t keeps the hash poster, every other cell takes a level >= 1 at K4's contrast.
  c_t = 13 + (1023 - k) x 7/32 = 237 (0 %: the poster alone) .. 13 (100 %: every cell above black, v0.1.3's rule).
  The halftone fades in from the brightest cells. +-4 deadband, latched unconditionally on the first field.
- The floor (held >= 13 -> level >= 1) now applies at every contrast, and black (held < 13) always keeps the poster,
  so a black input still shows the wave poster at any K4.
- Checked in Python at RTL widths: g monotone 5 .. 99; **K4 50 % + K6 100 % = v0.1.0's levels exactly; K4 100 % +
  K6 100 % = v0.1.3's default levels exactly** (turn K4 to the top for the old look).
- **Rate is fixed at 640** (the old default, `C_KFIX_4`): about 19 s per wave cycle at 60 Hz, always forward. The
  Flip Board (Rate 720) and Slot Machine (Rate 800) presets lose their faster waves and take the default contrast.
- Pixel path: the level decision compares k_held with c_t instead of the constant 13; same stages, latency 42.
- Not simulated (build + hardware check).

**Build v0.2.0** (2026-11-23, `NEXTPNR_ROUTER="--router router1" ./build_set.sh kinetic bauhaus`): **router1, all six
seed 1**. Post-route Fmax: HD Analog 75.20 MHz, SD Analog 73.81, HD HDMI 77.57, SD HDMI 78.45, HD Dual 79.02, SD Dual
82.27. 7,291 .. 7,302 / 7,680 LC (95.1 %, v0.1.3 7,258), 23 / 32 EBR. iceunpack OK on all six. Log
`.heirloom_work/rb_bauhaus/build_v0.2.0.log`. Not flashed.
**HD skew** (`QUICK=1 .heirloom_work/skew_tools/screen.sh bauhaus`, r1 + r2 s1-40): the builder's HD HDMI router1 s1 sat
outside the window (hs -1.15 / data <= -1.20). Unlike v0.1.3, this netlist has window seeds: **shipped HD HDMI router1
s21 (+1.64 / <= -0.64, 81.10 MHz)**; spare router1 s11 (+1.14 / <= -1.07, 78.49 MHz) at
`.heirloom_work/rb_bauhaus/skew/bauhaus_v020_spare_hd_hdmi_router1_s11.vmprog`. Also in the window: router2 s21
(+2.19 / -0.73), router1 s22 (+1.00 / -1.38). HD Analog r1 s1 (+1.05 / <= -0.67) and HD Dual r1 s1 (-2.17 / <= -1.15)
kept. A full builder rebuild re-routes seed 1: re-install with `.heirloom_work/skew_tools/install.sh bauhaus router1 21`.
v0.1.3's screen data is in `.heirloom_work/rb_bauhaus/skew_v013/`. If HD HDMI shows thin flashing lines, try the spare.

## v0.2.1: per-cell hysteresis on the camera (2026-12-05)

Ron (on hardware, after capturing new defaults: K1 0, K2 195, K3 34, K4 1023, K5 179, K6 756): "a lot of noise as
random squares keep rapidly changing".

- **Cause.** A cell's halftone level comes from its held luma, and at K4 100 % (contrast x 5) one level is only about
  2.6 held units (about 1 % luma); K1 0 gives the most cells (about 50 x 28). The held value itself wobbles by a unit
  or so from field to field: the per-column line filter is 8-bit with a / 8 step, so it has a dead zone of 7 units and
  moves on noise (a Python model at the RTL widths: the held value changes on about half the fields on a still
  picture with mild noise). Every cell near a level boundary, or near K6's poster / halftone threshold, therefore
  flipped figure every field. The deviation was noted in v0.1.0 ("no hysteresis") but harmless at x 1.
- **Fix.** A block RAM `dd` (2048 x 8, 4 EBR, no_rw_check) keeps the held value each cell used last field, addressed
  by row (l_y mod 32) and column (q2_i mod 64; at the smallest Scale the grid is at most about 29 x 51). On a cell
  row's first line the new value replaces last field's only when it differs by more than 3 (C_HYSP / C_HYSN);
  otherwise the cell keeps last field's value, and the later lines of the row carry it down through `hl` as before.
  Two stages (s_cs(5) difference, s_cs(6) choice) taken from the four spare before the level is read at s_cs(14):
  latency still 42. Real picture changes of more than about 1 % luma pass at once; K4 / K6 act at once (they apply
  after the hold).
- The filter's 7-unit dead zone (a content-dependent offset) is NOT changed, so the look is unchanged; giving the
  filter fraction bits (+1 EBR) would make the levels more accurate but shift them, so it waits for Ron.
- yosys: 27 / 32 SB_RAM40_4K (was 23), 0 emulate_transparency. Not simulated (build + hardware check).

**Build v0.2.1** (2026-12-05, `NEXTPNR_ROUTER="--router router1" ./build_set.sh kinetic bauhaus`): **router1, all six
seed 1**. Post-route Fmax: HD Analog 79.04 MHz, SD Analog 81.55, HD HDMI 76.07, SD HDMI 70.21, HD Dual 78.32, SD Dual
76.86. 7,363 .. 7,373 / 7,680 LC (96.0 %, v0.2.0 7,302), 27 / 32 EBR. Log `.heirloom_work/rb_bauhaus/build_v0.2.1.log`.
v0.2.0's skew screen data moved to `.heirloom_work/rb_bauhaus/skew_v020/` (its spare vmprog with it).
**HD HDMI placement:** Ron saw the hsync lines on HD HDMI with the builder's router1 seed 1 (HSYNC -0.48 / data <= -1.09),
while hexbloom v0.1.3 seed 1 (+0.67 / <= -0.69) was clean, and earlier bauhaus builds in the window (v0.2.0 r1 s21 +1.64 /
-0.64) showed none. Router1 s1-200 + router2 s1-57: nothing strictly in the window (data <= -0.6); **shipped HD HDMI router1
s163 (+1.66 / <= -0.57, 81.13 MHz)**, the closest to v0.2.0's clean s21. Spare: router1 s114 (+0.71 / <= -0.65, 82.41 MHz,
like hexbloom's clean placement) at `.heirloom_work/rb_bauhaus/skew/bauhaus_v021_spare_hd_hdmi_router1_s114.vmprog`. HD
Analog / HD Dual stay on the builder's seed 1. Bins of s1 / s114 / s163 in `.heirloom_work/rb_bauhaus/skew/keep/`; a full
builder rebuild re-routes seed 1, so re-install with `.heirloom_work/skew_tools/install.sh bauhaus router1 163`.

## v0.2.2: stock LZX SDK rebuild (2026-12-05)

- Latency 42 -> 44 clocks: 2 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 2): HD Fmax 82.92 / 81.41 / 76.82 / 77.43 MHz (analog / HDMI / dual / standalone), max 7,290 LC. Not yet flashed on the new core.
