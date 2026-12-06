# Poincare — hyperbolic (2,4,6) tilings folded per pixel, shrinking without end to a glowing rim

**v0.1.0 built 2026-11-26, NOT flashed.** Tenbit set. `out/rev_b/ron/tenbit/poincare.vmprog`, router2. Four
configs closed on seed 1; SD HDMI and HD Dual closed on seed 2 (see Status). Every pixel is lifted to a Lorentz vector and folded into the fundamental triangle of the (2,4,6)
reflection group by exact integer reflections. The tiling is drawn from that folded point, not overlaid.

## The machine
- **Per field (vblank engine).** A microcoded engine (48-bit accumulator, one serial 48 x 24 shift-add multiplier,
  a 256 x 48 block-RAM register file with initialised constants, a 1024 x 16 microcode ROM, 991 words used) runs in
  the background through the field. It:
  - glides the knobs: 1/8 of the gap per field, with a 4-count deadband against pot noise;
  - runs three LFOs: drift 21 s, sway 47 s, hue 8 s;
  - evaluates the knob laws (exp2 and sin/cos by Taylor series, a Newton reciprocal, normalised cosh/sinh);
  - builds the lift matrix: zoom, turn, the boost along the travel axis, disc or upper half-plane;
  - computes the 20 start values of four second-order DDAs per timing class (virtual-1080 coordinates);
  - computes the draw values: line half-width, generator G, per-family line offsets, hue phase.
  It commits all of these at the vblank zone, with a watchdog restart.
- **Per line (line engine).** Advances the four DDA seeds by second differences (SEED += E, E += EV2) in the
  register file. Loads the DDAs without muxes (Q and D are reset and filled through their own adders). After a
  commit it reads the draw values and rewrites the eight product tables, T[k] = (k c + 128) >> 8.
- **Per pixel (26 stages).**
  1. The DDAs give the lifted, boosted point V = (x, y, tt) (Lorentz form x^2 + y^2 - 3 tt^2) and w = 1 - r^2.
  2. Six single-stage fold steps reflect V into the triangle O = (0,0,1), M = (1,0,1), P = (1,1,1). Each step
     takes |x| and, if x > tt, the reflection (x, tt) -> (3tt - 2x, 2tt - x), alternating x and y. A D4 sort
     follows. Three mirror parities are counted on the way.
  3. Draw: the three Wythoff edge forms through G. The products g x t are 2 T[hi] + T[lo] >> 7 from block-RAM
     tables. The mirror Modes use the mirror lines themselves. Then come region, parity, the distance to the
     nearest edge and anti-aliased coverage (about 2 px ramp).
  4. Colour: the fill by tile type and parity (or one fill) plus the camera light. The line is blended by
     coverage; its colour is the Woodcut ink, or Aurora hue rings by log8 t' - log8 |w| (the hyperbolic distance
     from the view centre).
  5. The rim glow: g = max(|w| glow, fold-depth glow, unconverged). It is a 16-step luma blend and a three-level
     chroma choice toward the glow colour. With Halo, the outside of the disc is a dark field with a glow halo.
- **Stored.** Register file 3 EBR, microcode 4, product tables 8, hue ROM 2. One side ring (log8 t' + camera),
  one late ring (|w| byte, flags, depth glow), the avid ring, the sync ring and the camera cell store take one EBR
  each. 22 / 32 EBR.

## What it draws
- **Default: Truncated, Aurora, Parity fill, Disc.** A Poincare disc about 1,170 virtual px across. It slightly
  overfills the height, so the top and bottom of the rim are cut. In the centre, an octagon sits between four
  square-ended bars. Rings of octagons and squares shrink toward a pale glowing rim.
- **Fills and lines.** Fills are teal, near-black, plum and navy by tile type and parity. The lines run through
  hue rings that step outward with hyperbolic distance.
- **Outside the disc.** The Mirror setting shows the mirrored world (the lift of the inverted point), with huge
  tiles in the corners.
- **Motion.** The viewpoint drifts toward and away from the rim (+-0.2 of travel, 21 s). The tiling sways +-5
  degrees (47 s), and the hue rings cycle (8 s). Tiles stream toward and out of the rim; at the defaults the motion
  is slow.

## Controls
| Control | What it does |
|---|---|
| K1 Mode | Squares (P: 6.8.8 -> 4.8.8-ish), Hexagons (O: 4.12.12), Truncated (4.12.12 -> 4.8.12), Rectified (M: 4.6.4.6 -> 4.4.6.4), Rhombitri (4.4.6.4 along the b mirror), Omni (4.8.12 through the interior), Rhombi (the c and a mirrors: rhombi), Triangles (all three mirrors: the (2,4,6) triangles). Equal eighths, stepped, end-safe |
| K2 Turn | 0 .. 45 degrees, plus the 1 .. 11 degree sway. Half-plane: slides the tiling along the horizon (up to R/2) |
| K3 Radius | disc radius 300 .. 1,530 virtual px (log). 0 = a small disc in a sea of mirror tiles, 100 % = the centre tiles fill the screen |
| K4 Line | line half-width 2.2 .. 11.2 px (square law). 100 % = fat neon lines that swallow the small tiles |
| K5 Morph | moves the Wythoff generator along the Mode's path: tile shapes change continuously (squares open into octagons, and so on). Rhombi: the b mirror thins while a and c thicken. Triangles: a and b thin |
| K6 Camera | camera strength, 0 .. 100 % (default 100 %): light in the tiles and extra weight in the lines. 0 = the black-input picture |
| S7 Model | Disc / Half-plane (the upper half-plane: the horizon is a glowing line low in the frame, with arches of tiles above it) |
| S8 Fill | Lines (one dark fill, only the hue-ringed edges) / Parity (tiles coloured by type and parity) |
| S9 Outside | Mirror (the mirrored world outside the disc) / Halo (a dark field with a soft glow halo round the disc) |
| S10 Palette | Woodcut (cream paper, navy / ochre / red fills, black ink lines, warm white rim) / Aurora (dark teal / plum / navy fills, hue-ring lines, pale blue rim) |
| S11 Source | Video / Osc |
| P12 Travel | the viewpoint's boost along the axis, 0 .. 1.5 (Half-plane: half), plus the drift. 0 % = centred; 100 % = the disc's near side swells into huge tiles while the far rim crowds into a broad glowing crescent |

**Presets:** Poincare (defaults), Circle Limit (Triangles, Woodcut), Neon Net (Rectified, fat lines, Lines fill),
Horizon (Squares, Half-plane, travel 70 %), Halo Omni (Omni, small disc, Halo), Woodcut Hex (Hexagons, Woodcut,
morph, travel 40 %), Deep Travel (big radius, morph, travel 100 %), Rhombi Rings (Rhombi, turned, Halo).

## Video
- **Path.** Camera luma (Y >> 2) - 16 is boxed into 8-px cells, slewed down the screen through a 12-bit cell store,
  then slewed twice along the line, and multiplied by K6 (5 bits, glided by the engine). Only then is it used.
- **Where it enters.** It enters the draw at two places: as light added to the tile fills and as extra line
  half-width.
  - Aurora fills brighten and cool: Y + 2 l (up to +510), U - l/8, V + l/4.
  - Woodcut fills darken toward the red ink: Y - 3/4 l, U + l/4, V - l/8.
  - The fills cannot leave range, so there are no clamps (asserted in poincare.py).
  - Lines thicken by up to about 6 px.
  - At K6 100 % the bear's head and ears read as a dark shape in the Aurora tiles (camera.png).
- **Clean edges.** The geometry itself is never moved per pixel, so every edge stays clean.
- **Osc.** The shell's drifting 640 x 540 virtual-px triangle lattice replaces the camera at 2x the level, not the
  shell's 3x: with the doubled light, 3x washed the Aurora tiles to pale cyan.

## Engine
- **Latency.** C_LAT 26 in every Mode and switch state: stage 1 fold entry; stages 2 .. 7 fold steps; 8 sort (and
  |w|); 9 .. 16 draw; 17 .. 23 colour and black off the generated avid; 24 .. 25 the [1 2 1]/4 FIR on Y, U and V;
  26 luma 13/16 and the blanking gate.
- **Word widths.**
  - The fold runs at 22 bits: px / 256, +-8,192 px, with an overflow flag.
  - The draw runs at 14-bit quarter px. The forms are 20 bits; the coverage terms saturate at 127.
  - DDAs: X' and T' keep D and A at 48 bits (LSB 2^-32 px) and Q at 36 bits (Q += D >> 12). Y' is first order
    (D 37 bits, Q 31 bits). W keeps D and A at 38 bits and Q at 30 bits.
- **Multipliers.** None per pixel: the four products are table lookups. The engine has one serial multiplier.
- **Contracts.** Generated avid, one latency, virtual-1080 coordinates (per-timing-class constants), the hardware
  colour convention, a blanking gate, and drawn luma capped by the shell's 13/16 scale (white 775).
- **Verified (GHDL, decimation 1, black input, K1 = 292, the power-up "Truncated").** Every check below is
  bit-exact with the integer model `imodel.py` (0 differing pixels):
  - the 720p60 defaults frame of the built RTL;
  - both 480i fields;
  - both 1080i fields;
  - a capture 30 fields later (28 % of its pixels differ from the first: the motion);
  - the 1080p defaults frame (hd_default.png).
  The Osc and camera renders come from the revision before the build. The two differ only in a re-timed engine
  register; the built RTL's defaults frame is byte-identical to that revision's.
  Thin-line check on the model (defaults, P12 0 / 100 %, every Mode, every switch, K3 / K4 ends, Half-plane at
  P12 100 %): 0 single-row runs of 24 px or more.

## Resolution
- **Same picture at every resolution.** All geometry runs in virtual-1080 coordinates (per-timing-class DDA
  constants), so 720p and 1080p show the same picture.
- **Interlaced sources.** Each 480i or 1080i field is a complete picture at its own line count (240 or 540
  lines), and both fields are bit-exact with the model. field_n is tied high on hardware, so both fields draw the
  same picture.
- **SD (4:3).** SD shows the centre 1,440 virtual px of the width. The disc (about 1,170 px at the defaults) still
  fits, but the mirror-world tiles at the left and right edges are cut.
- **Line widths** are in virtual px, so they keep their size relative to the picture height.
- **Rim at SD.** Rim detail is coarser at SD: fewer pixels per small tile before the glow takes over.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI pin-skew screen: the built placement (router2 seed 1) is inside the window (HSYNC +1.73 ns, data <= -1.25 ns); kept.
- **Build.** v0.1.0, 2026-11-26, `./build_set.sh tenbit poincare` (router2, through build_queue.sh). Post-route Fmax
  (the last "Max frequency" line per config):
  - HD Analog 83.62 MHz, seed 1;
  - HD HDMI 77.49 MHz, seed 1;
  - HD Dual 81.75 MHz, **seed 2** (seed 1 missed timing);
  - SD Analog 77.32 MHz, seed 1;
  - SD HDMI 83.77 MHz, **seed 2** (seed 1 stalled the router and timed out);
  - SD Dual 77.88 MHz, seed 1.
- **Resources.** 7,122 - 7,144 / 7,680 LC (93.0 %), 22 / 32 EBR. iceunpack OK x6.
- **HD HDMI margin.** 4.4 %. No pin-skew screen was run (the orchestrator re-places it).
- **Timing fixes during the build.** Before closing, three paths were re-timed:
  - the engine adder's operand and controls are now registered a cycle ahead;
  - the colour stage picks its base (fill / dark field / glow) a stage before its adders, so no constant-forced
    register breaks a carry chain;
  - router2 full-design P&R before the build gave 77 - 81 MHz over three seeds.
- **Pre-build checks.** `scan.py` prints "# 0 files, 0 sites". The TOML pre-check passes.
- **Not flashed.** Presets are hand-written.

## Cut / deviations
- **Fold depth.** 6 Rx / Ry steps instead of the spec's 8 - 9 rounds; the unconverged pixels join a wider rim glow
  instead.
  - 5 steps were tried: unconverged blobs bulged out of the rim at the ideal vertices.
  - 22-bit fold words were kept: at 20 bits, near-rim tiles moved by up to 2.5 px.
- **Camera.** It does not move the generator per pixel (spec cut-order item 4). It drives the fill light and the
  line weight instead.
- **Circles Mode cut** (spec cut #1). Omni (a generator through the triangle's interior) takes its place.
- **Travel.** Capped at a boost of 1.5 (+0.2 drift); Half-plane gets half. K3 starts at 300 px, not 220.
- **Mirror Modes.** The line widths per family are approximate: the c-mirror scale is 1.0 instead of 1.22 and the
  a-mirror's 0.875.
- **Colour.** The rim glow's chroma is a three-level choice (tile / halfway / glow). The luma keeps a 16-step
  blend.
- **Camera light and Osc.** The camera light was doubled at the end so the subject reads at K6 100 %, and Osc then
  went from 3x to 2x the camera level. The Osc picture is still pale but keeps its dark lattice regions.
- **Output.** Output conditioning is [1 2 1]/4 on Y, U and V (approved shell slimming) instead of the shell's two
  9-tap boxes.
- **Glide.** The knob glide moved into the microcode. Its deadband is asymmetric (-4 / +3 counts), so a knob can
  rest up to 4 counts from its reading.

## v0.1.1: stock LZX SDK rebuild (2026-12-05)

- Latency 26 -> 28 clocks: 2 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 81.10 / 79.35 / 77.47 / 80.06 MHz (analog / HDMI / dual / standalone), max 7,071 LC. Not yet flashed on the new core.
