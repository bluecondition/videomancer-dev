# Labyrinth (Hardline)

**v1.1.0, 2026-12-31** (changes Ron approved on the review page; built centrally, not flashed yet; where the text
below differs it describes 1.0.0)

- **fine-negative**: Fine inverts after the threshold, so in Fine Fill the Balance and camera terms are now mirrored
  before it (labyrinth.vhd, slot 134 `z_bn xor (s_fine and not s_con)`; the camera table falls instead of rising,
  `tt_dn`). Bright parts stay white, K4 runs the same way in Bold and Fine. Black input with K4 at the centre: the
  same picture bit for bit.
- **contour-breaks-maze**: in Contour the threshold stays at T0 (`s_tse`) and the camera table carries a wall-width
  factor in eighths instead: 8 = the wall as drawn, 2 .. 20 in Bold (bright = thick), 3 .. 31 in Fine (dark = thick,
  twice the slope), gain independent of Growth. The factor multiplies half-width x |grad| by gated shifts in the new stage
  16; the later stages moved down by one and coverage + luma became one six-input table (stage 23), so the latency
  is unchanged. Black input or K6 0: factor 8, bit for bit the old walls. Faces read at K3 220 and 420.
- **top-edge**: on the first line of a field the cell store takes the plain cell mean instead of the slewed one, and the
  pixel side the cell just finished (`l_first`). `carry.py`: 33 rows before, 1 now.
- **same-speed**: the drift step and the Osc lattice in eighths of a 1080p30 field (`s_ospd` 4 / 5 / 8 / 10 at 60 / 50 / 30 /
  24-25 fields a second; slots 71, 72). 1080p30 as before, 720p60 and SD half as fast as in 1.0.0.
- **init-preset**: "Init" = the power-up settings, first; the six others keep their values.
- Checks: 1080p30 black: power-up, all presets and three Fine / Contour settings d = 0 against 1.0.0; faces: d = 1.6
  (the first lines) except Fingerprint and Maze (the wall item). Latency 32 = declared. 6,806 cells, 22 block RAMs, HD
  Analog 81.6 MHz on seed 1 (seed 2: 74.7).
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 81.61, SD Analog 77.70, HD HDMI 80.78, SD HDMI 88.85, HD Dual 91.25, SD Dual 79.61, HD Standalone 83.13, SD Standalone 76.91; HD HDMI HSYNC -0.07 ns.

**v0.1.0 built 2026-11-29, not flashed.** Flash `out/rev_b/ron/hardline/labyrinth.vmprog`.

## What it draws

Turing patterns (Alan Turing, "The Chemical Basis of Morphogenesis", 1952): the labyrinth stripes of a zebra, a
fingerprint, brain coral, and their spotted cousins. Crisp black and white stripes of even width fill the screen,
curving, branching, ending and reconnecting; with a black input and no hand on a control the maze flows slowly
(about 0.03 cycle of phase per second per wave). U = V = 512 on every pixel.

    F   = sum_j a_j cos(K n_j . (p - c) + phi_j)     eight plane waves of ONE wavelength (a narrow-band field)
    T   = sigma (Balance [+ 0.56 in Fine Fill]) + gain x sigma x (mean luma - luma), clamped to +-1.4 sigma
    Fill: white where F > T;  Contour: walls of constant width along F = T;  Fine: black on white
    AA  = 1/2 + (F - T) / |grad (F - T)|, finite differences per real pixel (previous pixel, the line above)

The Free directions are three PAIRS about the 0 / 60 / 120 degree triad (0, 9; 60, 71; 120, 128) plus two singles
(47, 163), with fixed random phases. An evenly spread irregular set read as rosettes (rings around dots) in the
float prototype; pairs a few degrees apart make beat envelopes, so locally one orientation wins and the field
reads as runs of parallel meandering stripes with branches, ends and some spot clusters (`notes.md`, proto p1..p4).

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | X | pans the field, +-2048 virtual px (new territory: the field is quasi-periodic). Glided |
| K2 | Y | the same vertically (up = the field moves up). Glided |
| K3 | Period | wavelength 32 .. 256 virtual px, exponential (default 341 = 64 px, about 17 stripe pairs per screen height). Glided |
| K4 | Balance | the threshold, +-1.25 sigma: 0 % black spots on white (leopard), centre the equal labyrinth (default), 100 % white spots on black. Glided |
| K5 | Drift | bipolar, centre = still (+-24 counts): the eight phases drift at eight related rates (1, -0.81, 0.66, -1.17, 0.93, -0.57, 1.29, -0.74), so the maze morphs and reconnects in place; 2^-13 .. 2^-5 cycle per field, each phase wrapping exactly. Default 660 (+29 %): 0.0005 cycle per field. Glide On eases the speed 1/8 per field |
| K6 | Camera | (mean luma - luma) moves the threshold: a Turing-pattern halftone. Default 100 %. Glided |
| S7 | Glide | Off = the value read at this field start, no easing. On (default): X, Y, Period, Balance, Camera, Growth ease 1/16 of the gap per field (never slower than 1/8 count, landing exactly), the Drift speed 1/8 |
| S8 | Order | Free (default, the irregular pairs) / Crystal: directions 90 + j x 180 / N degrees (N = the waves present; quasi-crystal rosettes in black and white; at Growth 0 % horizontal stripes instead of vertical) |
| S9 | Edge | Fill (default) / Contour: only the zero lines, as walls 0.18 of the wavelength wide (a maze) |
| S10 | Weight | Bold (default: white on black, equal) / Fine: black on white: thinner black stripes (T moved +0.56 sigma), or with Contour thin black lines 3 px wide (a fingerprint) |
| S11 | Source | Video (default) / Osc |
| P12 | GROWTH | how many waves are present, faded in one after another (continuous): 0 % one (straight stripes), 25 % two (a wavy checker of blobs), 50 % three (hexagonal spots and honeycomb, the classic Turing hex), 100 % (default) all eight: the full labyrinth. Glided |

Every knob has a +-1-count hold against pot jitter (the two ends always get through). No stepped knobs. Every
control changes the picture at Growth 0 % too (`sheet.png` bottom rows): Crystal turns the single wave by 90
degrees, Contour draws its zero lines, Fine inverts, Balance sets the duty, the camera makes a line-screen halftone.

## Camera

`program_type = "processing"`. The camera is never shown. Luma ((Y >> 2) - 16) is averaged over 8-pixel cells,
slewed down the screen (one pole, 1/8 per line, one 12-bit state per cell in a block RAM) and across (two one-pole
filters, 1/8 per pixel). A reference, the field's mean cell, is tracked by feedback (ref += sum(cell - ref) >> k
per field, 2^k >= the cells in a field, so it converges in 1 .. 3 fields without overshoot). The threshold gets
gain x sigma x (ref - luma) through a per-field table (512 entries, clamped to +-1.4 sigma): dark areas go black
with white dots, bright areas white with black dots, the labyrinth runs between. Black input: the reference is 0
and so is the term, exactly (as is K6 0 %).

- 25 %: up to 1.7 sigma over the full luma range: a gentle swelling of black or white areas.
- 50 %: 3.4 sigma.
- 100 % (default): 6.8 sigma: the subject reads as a halftone. On bear.png (`camera.png`, model; `rtl_bear.png`,
  GHDL): both ears, the dark head and body on a white ground, the light muzzle with the dark nose and the eyes.
  At Growth 0 % the same picture becomes a line-screen engraving.
- Source = Osc substitutes the shell's drifting 640 x 540 triangle lattice at the same point at twice the
  camera gain: large drifting diamonds, alternately white with black dots and black with white dots.

A plain luma term (bright only) left the bear's dark fur as plain labyrinth (only a silhouette), and 1/32-per-line
slews smeared the face; the mean reference and the 1/8 slews fixed both (proto p5 .. p7).

## Engine

- **Per field** (vblank zone, "no avid for 1024 clocks", about 3,140 clocks): hold + glide of seven channels; a
  preamble on ONE serial 16-step multiplier (cycles per pixel and per line, |Balance| x sigma, the camera gain, the
  contour wall, the pan centre, the Crystal angle step) with sigma(growth), 2^(i/256) and the Free tables from one
  ROM, the Drift decode (Hypnos), the AA scale (from the line step's octave) and the camera mean; then per wave
  (256 clocks each) its direction, cos / sin (quarter-wave ROM, 4096 points per turn), the per-pixel step, the
  per-line step, the seed (the phase at the pre-pixel of line 0: x / y offset of the pan centre, the drift
  accumulator, the Free phase), written to a 32-word register file in block RAM; the threshold and contour
  tables are filled by accumulation alongside; then the 8 wave tables (half a cycle, 512 x 8, scaled by the
  growth fade).
- **Per line**: the 8 phase accumulators (Q18) are reloaded from the register file through one bus and the seeds
  advanced by their per-line steps (quasi's line engine; no per-line multiplier).
- **Per pixel** (stages 2 .. 23, latency 28 in every mode): 8 accumulators -> 8 table reads -> signs -> sum ->
  E = F + 4 - T (camera table) -> 2-tap box -> E >> sh -> |grad| = max + min / 2 of the previous-pixel and
  line-above differences (half-resolution store, 8 bits modulo; halved in interlaced modes) -> Fill: E + |grad| / 2,
  Contour: hw x |grad| (table) + |grad| / 2 - |E| -> 4-step divider (17 coverage levels) -> Fine inversion ->
  luma 64 + 55 cov -> [1 2 1]/4 -> 13/16 toward black (white 779) -> blanking gate.
- Chassis: the Kinetic riley shell as stripped in hardline/kagome ([A] timing-ID virtual-1080 steps, generated avid
  with the parity-locked start, sync delay; [B] hold + glide; [D] Osc with the dazzle line-0 fix; the luma half of
  the output conditioning), quasi's wave engine (register file, line engine, wave tables) and separatrix's camera
  cells. `field_n` passes through one register.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 27 (HSYNC +1.41 ns, data <= -1.01 ns, 86.73 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh labyrinth router2 27 hd_hdmi. Screen data: .heirloom_work/rb_labyrinth/skew/.

- Built 2026-11-29 through the shared queue with **router1, every config on seed 1**. Not flashed.
- Post-route Fmax (the last report per clock): HD Analog 90.67 MHz, HD HDMI 88.68, HD Dual 87.56 (HD needs
  74.25); SD Analog 84.40, SD HDMI 87.24, SD Dual 88.10. 6,724 .. 6,738 / 7,680 LC (87.7 %), 22 / 32 EBR (8 wave
  tables, 2 register file, 2 line store, 1 luma cells, 4 sine ROM, 2 table ROM, 2 threshold table, 1 contour
  table). All six bitstreams pass iceunpack. Log `.hardline_work/rb_labyrinth/build_v0.1.0.log`.
- Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh hardline labyrinth`.
- dupin (router1 self-add check): 0. Standalone yosys: 3,913 LUT, 0 `emulate_transparency`.
- **Model = RTL** (GHDL captures diffed against `imodel.py`; the capture is the model's shifted 4 columns right
  with 4 blank columns, the shell's generated-avid start):
  - 720p60 decimation 1, black input, every control at its TOML default incl. Glide On (`rtl_default.png`, on the
    final built sources): **0 of 918,720** (the frame sits at 3 drift steps).
  - NTSC decimation 1, defaults: field 1 and field 2 each **0 of 173,988** at drift steps 5 and 6 (consecutive
    fields: the motion pair; 8,661 pixels change between them), with waves 6 and 7 one drift step behind (`ss=6`
    in the model): the tester's first vertical blanking is cut short before the sequencer reaches wave 6 (quasi
    saw the same). Real blanking (about 14,500 clocks at NTSC) is ~4 x the ~3,140 clocks the zone needs. The NTSC
    field is the same picture as the centre 4:3 of 720p (98 % of sampled pixels agree in black / white,
    `ntsc_vs_720.png`).
  - 1080i59.94 decimation 2 (the top-left quarter), defaults: both fields **0 of 258,120** (drift steps 5, 6).
  - 720p timing at decimation 2, Drift still: 0 of 228,960 (first RTL, before the fit cuts).
  - Source = Osc and bear.png at K6 100 % (720p decimation 1): 6.2 % and 8.3 % of pixels differ from the model,
    whose camera path is approximate (cell alignment against the pixel path, the tester's RGB-to-luma
    conversion and resampling, the mean's start-up history are not reproduced); checked by eye: both renders show
    the intended structure (`cmp_final.png`, `bear_cmp.png`).
  - No knob other than the defaults, Drift still and Osc was rendered in GHDL (the glides need a bypass); the
    control sheet is from the model.
- Renders in `.hardline_work/rb_labyrinth/`: `cmp_final.png`, `rtl_default.png`, `rtl_osc.png`, `rtl_bear.png`,
  `rtl_ntsc.png`, `rtl_ntsc_field1/2.png`, `rtl_1080i.png` (GHDL); `sheet.png`, `strip.png`, `motion.png`, `camera.png`
  (integer model); `thincheck.txt` (no single-row hard runs >= 24 px in nine settings, incl. P12 0 / 100 %).

## Cut / deviations

- **Free directions are clustered in pairs** (not an evenly irregular set): the even set read as rosettes.
- **Crystal adds 90 degrees** to every direction so that S8 stays a visible flip at Growth 0 % (one wave).
- **Fine** is black on white: in Fill the black stripes are thinner (T + 0.56 sigma, about a third black), in Contour
  thin black lines (1.5 px half-width in every mode, so a horizontal line is never a single row at 720p).
- **Contour walls** are 0.18 of the wavelength wide (Bold), measured with the local gradient, so their width is even.
- **The camera's reference is the field mean** (by feedback), not mid-grey: black input still gives exactly the clean
  figure, and dark subjects go black, bright ones white. A per-field median tracker was tried first; its fixed
  steps converged slowly at SD and could limit-cycle at 1080p, so it was replaced before the final build.
- **Osc is at 2 x the camera gain** (the brief's 2 .. 4 x); at that gain the diamonds already saturate to dotted
  black / white, so more would only shrink the labyrinth bands between them.
- **Fit cuts (no visible loss)**: camera threshold and contour width by per-field block-RAM tables instead of two
  pixel multipliers; the mean by feedback instead of a divider; Q18 phase accumulators; sequencer scratch merged.
- **Drift tops out at 2^-5 cycle per field** (about 2 cycles per second per wave): the maze boils; faster would strobe.
- **SD and interlaced**: the same picture (SD = the centre 4:3, the same stripe count top to bottom). In interlaced
  modes the vertical gradient term is halved so walls and lines keep their width in virtual px; horizontal edges
  there get a 2-field-line ramp. Fine lines are 3 px in every mode (3 virtual px at 1080p, 4.5 at 720p, 6 at SD).
  The camera's slews are per pixel / per line, so the camera is softer at SD (8-px cells are 16 virtual px there).
