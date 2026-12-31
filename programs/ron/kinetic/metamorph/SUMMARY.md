# Metamorph (Kinetic)

## v1.1.1, 2026-12-31: Ron's answers on the question page

- **Ink: eyes and inner lines black and white again** (stages 26, 27): on palette 0 (`s_ink`) the detail is an XOR blend with the tile, black on white and white
  on black, as in v1.0.x; only the outline takes the accent. Every other palette keeps its third colour (Gold d = 0.00). Same latency.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 89.81, SD Analog 91.07, HD HDMI 98.33, SD HDMI 81.09, HD Dual 99.50, SD Dual 87.07, HD Standalone 92.49, SD Standalone 81.14; HD HDMI HSYNC -1.15 ns.

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **K2 Shape glides** (`metamorph.vhd`, zc 38 and p_shape): 64 mixing steps between neighbouring shapes instead of 8. One adder,
  s = s / 4 + op, from the fraction's lowest bit pair up; the sum runs into the next entry's first two phases (still 8 clocks an entry, zc
  40 .. 2090). The rounding is half a step (+ 64), so raw 341, 682 and 1023 stand exactly on a main shape, also within the glide's rest
  band. K2 341 -> 420, 480p, still wave: the old picture stood still for up to 11 fields and then jumped (change 8.7), the new one moves
  by 1 to 2 every field.
- **Eyes and echo lines in the palette's colour B** (S10; stages 26 .. 28, p_blend): the detail left the parity blend; the outline or the
  detail, whichever covers more, takes its share out of the tile colour. The table tc has two banks (accent, B), filled one after the
  other from the same registers (palette load at zc 512 and again at 640, fills at 600 and 728). In all 16 palettes, Ink and Paper
  included (grey there): seen against both tile colours in every one. S10 Off is bit for bit the same.
- **Preset Jigsaw Pond**: K3 400, K6 256, P12 300 (were 800, 1023, 500): interlocking pieces with short knobs, no crossing spikes.
- **SD camera** (p_src, s_lsh): the line store moves by 1/8 of the gap per line in 480i / 576i, 1/16 in 480p / 576p, 1/32 in HD as before.
- **Top edge** (s_fl): the field's first line is loaded into the store instead of blended, so the bottom of the last picture no longer
  shows in the top of the next (480p, two stills that differ only at the bottom: the top 5 % of the rows differed by 75 of 255, now 0).
- **Same speed in every format** (1080p30 is the reference, unchanged): s_ospd / s_rk (p_ctrl) = eighths of the 1080p30 step per
  field from the timing ID, 4 at 60 fields, 5 at 50, 8 at 30, 10 at 24 / 25; the wave takes it through product 9, the Osc lattice through
  s_ot. 720p60 after 40 fields = the old picture after 20 (d = 0.01).
- Preset Init first (the defaults). Latency 48 (moved centrally), Osc counter wrap (centrally).
- Checks, 1080p30, black source, S10 Off, published registers: power-up and presets d = 0.00, Deep Interlock 0.88 (its K2 400 lies
  between two shapes and is now drawn there). With a camera and S10 On all change by the items above (street: 53 .. 70; Day and Night 2.2,
  Jigsaw Pond's old values 2.8: the top edge alone). Latency check PASS, 48.
- Size 6,969 cells (7,148 before), 23 RAM (HD Analog). Fmax HD Analog 102.2 MHz (seed 1), 88.5 (seed 2).
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 102.20, SD Analog 84.38, HD HDMI 99.24, SD HDMI 96.88, HD Dual 99.58, SD Dual 79.33, HD Standalone 88.21, SD Standalone 83.55; HD HDMI HSYNC -1.22 ns.

**v0.1.1 built 2026-11-15 (K6 camera pass), not flashed.** Flash `out/rev_b/ron/kinetic/metamorph.vmprog`.

## What it draws

M. C. Escher's "Metamorphosis II", "Sky and Water I" and "Day and Night": a checkerboard whose edges deform by
degrees until the squares are interlocking figures. The default frame (Ink palette) is a Metamorphosis strip:
plain squares in a band at the left of centre, their edges bending more and more toward the right until the
tiles are hooked, bird-like creatures that lock into each other, each with an inner echo contour and an eye.
The band of squares travels across the picture (about 7.5 s per cycle at the default Rate), so every tile is
squared and released in turn.

## Element and state

Element: a tile. State: the morph amount A, a continuous field that the wave carries across the picture.

    X' = X + A f(Y)        Y' = Y - A f(X)        colour = parity(floor X') xor parity(floor Y')
    A  = Morph + Depth * wave(theta) + source      (signed; a negative A turns the tiles the other way)
    theta = Spread * X + phase                     Field = Linear
          = Spread * (|X| + |Y|) + phase - 1/4     Field = Radial (diamond rings; the centre starts as squares)

X, Y are in tiles from the screen centre; f is the edge profile, one tile long, so the tiles always
tessellate whatever A does. Using -f for the second family makes the two edge families turn each tile like a
pinwheel instead of shearing it, which is what makes the figures interlock. A = 0 is a checkerboard.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | Scale | tile pitch, 64 .. 430 virtual px, exponential, glided (default 166 px: 11.5 tiles across) |
| K2 | Shape | the edge profile, morphing in 64 steps a shape through four ROM profiles: S-curve > bird hook (default) > zigzag (pinwheel crosses) > jigsaw knob (stars) |
| K3 | Depth | the wave's swing of A, square law, 0 .. 1/2 tile (default 0.17) |
| K4 | Rate | wave travel, bipolar, centre = still; exponential, 2 min per cycle just off the deadband to 1 cycle per second, in every format |
| K5 | Colour | the 16 shared Kinetic palettes (ground + A; the accent on the outline, B on the detail), with hysteresis (K6 before v0.1.1) |
| K6 | Camera | the camera's strength (0 .. 100 %, default 50 %): 0 = none (the black-input picture), 25 % = v0.1.0's fixed gain, 50 % = 2 x, 100 % = 3 x. Scales Source = Osc too. Glided. (Spread, K5 before v0.1.1, is fixed at 420: one metamorphosis across the screen) |
| S7 | Wave | Smooth (sine) / Snap (2.5 x the sine, clipped: zones of squares and zones of creatures with quick eased flips, about 74 % dwell) |
| S8 | Field | Linear (the metamorphosis sweeps across) / Radial (diamond rings from the screen centre) |
| S9 | Outline | Off / On: an accent-colour line on every tile edge (4 virtual px at 1080p, 2 real px at 720p and SD) |
| S10 | Detail | Off / On (default On): an echo contour and an eye inside every tile, drawn in the palette's colour B, in the tile's own deformed coordinates so they bend with it |
| S11 | Source | Video / Osc |
| P12 | MORPH | the headline: base A, 0 .. 0.44 tile. 0 % = a checkerboard (the wave only rocks the edges a little both ways), 34 % default, 100 % = deep interlock: every tile a hooked figure, the wave pushing them to the edge of folding |

## Video

`program_type = "processing"`. The picture's luma is the second modulator and adds to the same state A:
luma -> 32-pixel box -> vertical IIR in a line store (riley's source field, but with a 12-bit state moving
1/32 per line instead of 8 bits and 1/8) -> square law
(320 l^2 >> 16, up to 0.46 tile at white, about 0.1 tile at mid grey, in v0.1.0; since v0.1.1 the K6 Camera
gain scales the 320, see "K6 camera pass" below). The tiles deform where the picture is
bright. With riley's 1/8 store the field stepped several codes from line to line in textured picture areas
and every steep edge came out ragged (in the model and in GHDL); with the 1/32 store the edges are clean
curves again (GHDL render with selfie.jpg in cmp_final.png). With a
black input the offset is zero and the wave alone runs. Source = Osc substitutes the shell's drifting
640 x 540 triangle lattice at the same point at full swing (up to 0.47 tile), so diamonds of deeper
interlock drift across.

## Engine

- **Per field** (vblank zone, "no avid for 1024 clocks"): the knob glides (K1, K2, K3, K5, P12), one serial
  16-step multiplier in 15 slots (pitch through a 2^(i/256) ROM, spread, depth, rate, the DDA start values and
  steps), the wave phase step, and four table refills: the blended edge profile (256 points, two neighbouring
  ROM profiles mixed in eighths, 8 clocks per entry, zone clocks 40 .. 2088), Depth x wave magnitude
  (256 entries by accumulation), the source square law (256 entries by second differences), and two colour
  tables of 9 steps each (ground -> A, and the accent's share). The line DDAs are reset at zone clock 2200.
- **Per line**: two DDAs stepped once (Y in tiles, theta along y), one lookup of f(Y) in the shape table and
  its difference from the line above (the vertical gradient of the X' family). No per-line multiplier.
- **Per pixel** (35 stages + output): two beam DDAs (theta along x, X) -> quarter-wave sine ROM (Snap: x 2.5,
  clipped) -> Depth table -> A = base +- wave + source, clamped to +-1 tile -> f(X) from the shape table ->
  A f(X) and A f(Y) (two 10 x 10 signed multipliers, each as hi / lo partial products) -> X', Y' -> gradients
  (finite difference along the line; |A| x |df| down the screen) -> each family's distance to its nearest
  edge in 1/8 pixels WITHOUT a divider (leading-one of the gradient, a 4-entry reciprocal, a 6-bit window of
  the distance) -> soft parity bits (9 levels) and outline coverage -> XOR blend of the two families ->
  XOR blend with the detail coverage (echo ring + diamond eye, same distance method) -> the outline's share
  -> the two colour tables, summed -> output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16 as two resynced
  8-sums, luma [1 2 1]/4 at the same group delay, luma 13/16 toward black) -> blanking gate.
- Generated avid (the shell's parity-locked start), one latency (42) in every mode, virtual 1080-line
  coordinates from the timing ID (SD shows the centre 4:3). Colours in the hardware convention (U = Cr).

## Status

- v0.1.0 built 2026-11-14 with router2 (the builder default). Not flashed.
- Post-route Fmax: **HD Analog 76.06 MHz (seed 2**; seed 1 missed), HD HDMI 81.95 (seed 1), HD Dual 90.07
  (seed 1), SD Analog 60.65 (seed 1), SD HDMI 70.96 (seed 1), SD Dual 87.21 (seed 1). HD needs 74.25, SD 27.
- 7,087 .. 7,106 / 7,680 LC (92.5 %, at the set's budget), 23 / 32 EBR. Standalone yosys of the previous
  revision: no `emulate_transparency`, no carry self-adds (dupin: none).
- Rebuild: `./build_set.sh kinetic metamorph`.
- This is the third build of the evening. The first lost its SD HDMI run to a router2 stall (2 overused
  wires on seed 1; killing that run by hand makes the builder fail the whole build, so let its timeout do
  it). The second completed (HD HDMI only 75.12 MHz) but its camera render had ragged edges, so the source
  store was changed (see Video) and the program rebuilt; that last build is the vmprog.
- Model = RTL (GHDL, black input), all pixel diffs 0:
  - 720p60 decimation 1, defaults (Ink): 0 of 918,720 (rendered on the second build's RTL; the final RTL
    differs only in the source store, which is all zero with a black input, and its own render is the next line);
  - 720p60 decimation 2 (the top-left quarter), defaults, final RTL: 0 of 228,960;
  - 720p60 decimation 2, Radial + Snap + Outline + reverse Rate + Bauhaus, captured 5 fields in (so the
    motion is checked too), second build's RTL: 0 of 228,960;
  - NTSC decimation 1, defaults, second build's RTL: 0 of 173,988 on each of the two fields (720 x 243).
  The GHDL frame is the model's shifted 4 columns right with 4 blank columns at the left (the generated
  avid), as in riley.
- With a camera picture (selfie.jpg) or Source = Osc the RTL differs from the model in about 7 % of pixels:
  the model's source side (lattice phase, the store's history from the previous field) is riley's
  approximation; the geometry path is the same. Judged by eye instead: the final RTL's 720p60 render with
  selfie.jpg is the last panel of cmp_final.png (clean edges at 4x zoom); the Osc panel there is from the
  second build's RTL (the 1/8 store), the final RTL was not rendered with Osc.
- Rasters rendered in GHDL: 720p60 and NTSC (SD). 1080i / 1080p were NOT rendered (the integer model has
  the modes, no RTL frame was compared).
- Not sim-checked: any knob away from its default (the glides start at the defaults, so a knob sweep needs a
  sim-only copy); the K1 / K2 / K3 / K5 / P12 ranges are from the integer model's control sheet only.
- Renders: `.kinetic_work/rb_metamorph/cmp_final.png`, `sheet.png` (control sheet), `strip.png` (motion);
  sheet and strip are from the integer model.

Things to look at on hardware: SD, where a 64-px tile is only 14 field lines tall, so at Scale under about
25 % the echo contour and eye crowd the tile (Detail Off reads better there); high Morph + high Depth + Osc
together push A to the clamp (1 tile) and the tiles fold into slivers; the camera response lags the picture
by about 30 lines (the heavier vertical smoothing).

## K6 camera pass (2026-11-15)

- **K6 = Camera**, 0 .. 100 %, default 50 % (512). It scales the source's offset to A: the per-field source
  table (G l^2 >> 16, G = 320 in v0.1.0) is refilled with G from the glided K6 value k (shared glide, 1/8 of
  the gap per field, +-4 deadband): **G = 1.25 k up to 50 %, then 320 + 0.625 k**. 0 % = G 0 (exactly the
  black-input picture); 25 % = 320 (v0.1.0's strength); 50 % = 640 (2 x: white bends a tile 0.9 of a tile,
  mid grey 0.23); 100 % = 958 (3 x). The table word went from 8 to 9 bits (clamped at 511 = 1 tile), the
  accumulator to 27 bits. No pixel-path multiply: the gain lives in the table fill (zone clocks 222 .. 480).
  Source = Osc goes through the same table, so K6 scales it too (Osc keeps its full-swing lattice).
- GHDL renders (720p60, decimation 2, selfie.jpg, glide started at the K6 value in a sim-only copy):
  `.kinetic_work/rb_metamorph/k6sheet.png`. 2 x stays clean (bold hooked figures in the bright areas, smooth
  edges); 4 x frayed the edges into per-line steps and folded tiles into slivers (`k6_1023_4x.png`), so the top
  is 3 x: a melting-Escher climax with the figures still reading. Osc at 50 % folds the tiles hard where the
  lattice peaks (its usual full swing doubled).
- **K5 Spread is fixed at 420** (its default: one metamorphosis across the screen); K6's old function,
  **Colour (all 16 palettes), moved to K5** (with its hysteresis). Spread was the weakest knob on the control
  sheet (Rate is the only speed control). The presets' Spread values (300 .. 640) are gone; their palettes
  moved to K5.
- Build v0.1.1 (`.kinetic_work/tools/k6build.sh`): **router1, every config on seed 1**. HD Analog 98.35 MHz,
  HD HDMI 90.44, HD Dual 99.10, SD Analog 92.59, SD HDMI 94.82, SD Dual 100.07. 7,164 .. 7,186 / 7,680 LC
  (93.6 %), 23 / 32 EBR.

## Cut / deviations

- **Radial is diamond rings (|X| + |Y|), not circles**, and it does not pin the rim to creatures: a per-pixel
  radius or r^2 field with its own second-order DDAs and per-line multiplier was 2,900 LC in the first RTL
  (the whole design 8,742 LC, 114 % of the chip). The centre starts each cycle as squares (the Radial phase
  is offset a quarter cycle), and the rings then radiate.
- **Anti-aliasing is 9 levels with an approximate reciprocal** (the transition width is within about 12 % of
  one pixel) instead of 17 levels from true dividers: three dividers cost about 730 LC.
- The eye is a diamond (L1 metric), not round. The outline width is fixed in real pixels per video mode.
- The spec's P12 = 0 "plain checkerboard" holds exactly only with Depth at 0: with Depth up, the wave rocks
  the edges both ways around square (A goes negative), so Depth stays visible at every Morph setting.
- The source adds luma^2, not luma, so mid greys bend the tiles only a little and highlights a lot.
- The source line store differs from riley's chassis: 16-bit words (12-bit state), 1/32 per line.
- The beam DDAs count down, so the tiling is the mirror image of the first prototype's (same figures).
- `field_n` is passed through one register (the core ties it high on every input), as in riley.

## K6 top +25 % and default 100 % (2026-11-15)

v0.1.2. Ron, after the fern / kiln K6 = 100 % renders: a slightly stronger camera effect at the top of the knob.
The orchestrator set the K6 default to 100 % (1023) and bumped the version; this pass changed the logic.

- Classification: **element** (K6 scales the source's offset to A, which bends the tile edges: it re-shapes
  the drawing, it never shows the camera image).
- Change: the per-field source-table gain G is x1.25 at every knob position (a new zone clock, zc 223, between
  the G decode at 222 and the fill at 224: c_wg += c_wg >> 2): 25 % = 400, 50 % = 800 (2.5 x v0.1.0), 100 % =
  1,197 (3.75 x; was 958 = 3 x). G fits its 11 bits; the fill's G l^2 sum (77.8 M < 2^27) and its 2 G step
  (614 k < 2^20) fit; the table word still clamps at 511 (1 tile). No pixel-path change.
- Look (GHDL, bear.png, 720p60 / 4, glides bypassed in the scratch copies): `.kinetic_work/rb_metamorph/k6b/
  k6b_cmp.png`. The same figures, bent further in the bright areas. No wrap or new artifacts.
- Doubt: the K6 camera pass found 4 x frayed the edges into per-line steps; 3.75 x is close to that, though the
  bear render at 3.75 x still reads clean.
- Build (`.kinetic_work/tools/k6build.sh kinetic metamorph`): router1, every config on seed 1. Post-route Fmax
  HD Analog 90.94, HD HDMI 93.55, HD Dual 91.45, SD Analog 85.34, SD HDMI 84.85, SD Dual 96.29 MHz (worst HD
  90.94). 7,214 LC at most (93.9 %), 23 / 32 block RAMs. vmprog: out/rev_b/ron/kinetic/metamorph.vmprog. Not
  flashed.

## v0.1.3: stock LZX SDK rebuild (2026-12-05)

- Latency 42 -> 44 clocks: 2 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 89.03 / 97.01 / 86.92 / 91.34 MHz (analog / HDMI / dual / standalone), max 7,148 LC. Not yet flashed on the new core.
