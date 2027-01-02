# Slinky (Kinetic)

## v1.1.1, 2027-01-01: named settings

- K2 Colour has 16 named settings (Ink, Paper, Bauhaus, Vega, Outrun, Ultra, Ocean, Ice, Moss, Citrus, Terra, Ember, Gold, Candy, Mint, Plum) instead of the numbers 1 to 16; it starts on Outrun as before. The colours, their order and the presets are unchanged.
- At program load the firmware writes the start label as its number, not a knob position; the program takes the register that way until it first reads a position (16 or more). The knob's zones and their 8-count hold are as they were.

Build (stock LZX flow on core 1.0.3, seed 16, 8 of 8): MHz HD Analog 87.46, SD Analog 91.70, HD HDMI 93.00, SD HDMI 94.32, HD Dual 83.91, SD Dual 90.99, HD Standalone 82.96, SD Standalone 85.19; HD HDMI HSYNC +1.13 ns. HD Analog 6981 cells, 17 block RAM.

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **K6 above 25 %** (`slinky.vhd`, p_ctrl s_cx / s_ck / s_cgs / s_coff, p_fill): the picture's gain now rises only from 0.6 to 1.16 of its own
  contrast (was 2.5), and the copies give up a share k = 0 .. 0.66 of their own luma (over black) instead of a constant offset that
  the colour table cut off at black (that one fades out: 48 at 25 %, 1 at 100 %). The share is one serial 7-step multiply per copy in the table fill (f_kc, f_kk, f_kp; 21 clocks
  per copy instead of 13, done by zone clock 383). Up to raw 259 the copies are bit for bit as before. The gain needs 7 bits, so the
  source multiply is 9 x 7.
- **The camera shows dimly in the ground** (p_sel, stage 8): the picture's share is the coverage in eighths, but never less than 2/8 (1/8 when
  the ground's luma is 512 or more: Paper, Bauhaus, Candy, Mint), at K6's gain. My reading of the open question: behind the tube at all
  times, outlines included. K6 0 % keeps the flat ground. The luma filter's outer columns are their own neighbours now (p_out), else
  the ground's first and last column would be darker.
- **Preset Horn is Ring Chain now**: K1 900, K3 900, K5 620, Orbit, P12 1023.
- **Same speed in every format** (1080p30 is the reference, unchanged): s_rk (the path's rate) and s_ospd (Osc lattice, s_ot in eighths) =
  4/8 of the 1080p30 step at 60 fields, 5/8 at 50, 10/8 at 24 / 25. K4 runs from 2 min per cycle to 1 cycle per second.
- Preset Init first (the defaults). Latency 20 (moved centrally), Osc counter wrap (centrally).
- The fill's zone clocks are decoded one clock ahead (f_z22 .. f_z110): with them inline the new multiply gave 74.7 MHz on seed 16.
- Checks: black source, 1080p30: K6 0 and 25 %, all kept presets d = 0.00. Power-up at K6 100 %: a colour channel at its top in 28 % of the
  copies' area (street and faces; 58 and 66 % before); black input, 720p: the copies stand at a third of their colour's luma. 720p60 after
  25 and 41 fields = the old picture after 13 and 21 (d = 0.00). Latency check PASS, 20.
- Size 6,996 cells, 17 RAM (HD Analog); HD Dual 7,094. Fmax HD Analog 82.1 MHz (seed 16, the TOML's), 90.1 (seed 1), 96.4 (seed 2); HD Dual
  91.8 (seed 16) and 84.4 (seed 1).

v0.1.0 built 2026-11-14, all six configs, not flashed. v0.1.1 (2026-11-15): the K6 camera pass (K6 = Camera,
Colour moved to K2, Shape fixed), built, not flashed; see "K6 camera pass".

Build (stock LZX flow on core 1.0.3, seed 16, 8 of 8): MHz HD Analog 82.08, SD Analog 92.38, HD HDMI 82.93, SD HDMI 82.84, HD Dual 91.81, SD Dual 92.38, HD Standalone 82.10, SD Standalone 76.27; HD HDMI HSYNC -0.90 ns.

## What it draws

One shape followed by a train of graded copies along a swinging path, so the train reads as an extruded,
coiling tube. The art it comes from: motion-graphics echo tubes and the Slinky. At the defaults (Outrun
palette) about eleven overlapping discs, amber at the head through cyan to pink at the tail, each ringed in
the dark ground colour, crawl round a figure-eight like a caterpillar; the newest copy fades in at the tail.

## Element and state

- Element: copy j = 0 .. 12 (13 copies; the head is j = 0 and is drawn on top).
- State: its centre = path(phase - Spread x j). path = (Ax sin a, Ay sin b), Ay = Ax / 2.
  - Swing: a = theta, b = 2 theta (a figure-eight). Orbit: a = theta + 1/4 cycle, b = theta (an ellipse).
  - Snap: theta dwells on 8 stations per cycle for 75 % of the time and eases (half-cosine) to the next, so
    the head hops and each copy follows one Spread later.
- Size: R_j = R0 + j x dR (Shape), the tail between R0 / 2 and 2 R0.
- Colour: the grade runs accent (head) -> B -> A -> halfway to the ground (tail) over the 13 copies.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | Scale | head radius 32 .. 255 virtual px, exponential, glided (default 112) |
| K2 | Colour | the 16 shared palettes with hysteresis: ground = background and outlines, accent / B / A = the grade. Was K6 until v0.1.1; Shape (the taper) is now fixed at its default cone (380) |
| K3 | Depth | how far the path swings: 0 .. 900 px across, half that down (0 = all copies on the centre) |
| K4 | Rate | bipolar, centre = still (+-8 deadband); 2 min per cycle .. 1 cycle per second in every format, exponential |
| K5 | Spread | phase step per copy 0 .. 1/8 cycle, square law: a tight tube .. separate echoes (at the top the 13 copies fold onto 8 places) |
| K6 | Camera | camera (and Osc) strength 0 .. 100 %, default 100 %: the picture inside the copies and dimly in the ground; law above 25 %: see v1.1.0 |
| S7 | Wave | Smooth / Snap (hops between 8 stations) |
| S8 | Field | Swing (figure-eight) / Orbit (ellipse) |
| S9 | Form | Ring / Square (rounded corners) |
| S10 | Body | Solid (filled, occluding, outlined) / Wire (outlines alone, see-through) |
| S11 | Source | Video / Osc |
| P12 | Extrude | 1 .. 13 copies, glided; the newest copy fades in in eighths |

Presets: Slinky (defaults), Coil, Wire Tunnel, Hop Squares, Echo Windows, Ring Chain (was Horn). Init comes first.

## K6 camera pass (2026-11-15)

v0.1.1. Ron's set-wide rule: K6 = camera strength, 0 .. 100 %, default 50 %.

- **K6 Camera** (new): the gain on the luma added inside the copies (and on the Osc, which keeps its ~2x over the
  camera). Glided as a third channel of the shared glide (1/8 of the gap per field, +-4 code deadband);
  gain = (glide - 32) / 32 = about K6 / 4 - 1, 64 = 1, so the glide's resting band at 0 % gives exactly 0.
  One 9 x 8 multiply (s_vg = s_v9 x gain / 64) in its own stage ahead of the source delay ring, written one ring
  slot nearer so the delay is unchanged; 11 bits through the coverage stage.
- **Law**: gain g = K6 / 256: 0 % = 0 (exactly the black-input picture), 25 % = 1 (the v0.1.0 strength: half the
  luma added), 50 % = 2, 100 % = about 4. Above 25 % the extra gain is centred on half-scale luma 192 (Y 448): the
  colour-table fill lowers each copy's fill luma by (g - 1) x 192 x coverage (s_coff = 3 (gain - 64), per field,
  floor at black), so the copies keep the v0.1.0 mean brightness and the camera gains contrast instead.
  A plain linear 2x / 4x washed the copies out (55 % / 84 % of copy pixels clipped a channel; at 100 % flat pastel
  discs with the camera gone). With the offset, the camera part's spread inside the copies is 13 / 21 / 31 codes
  (8-bit) at 25 / 50 / 100 % with the same mean and no white pixels.
- **Looks** (selfie.jpg, 720p decimation 2, `.kinetic_work/rb_slinky/k6sheet.png`): 25 % the shipped faint
  camera texture in the copies; 50 % the camera (the laptop, keyboard) clearly drawn inside every copy in its grade
  colour; 100 % high-contrast camera windows, dark shadows to bright highlights, still the graded tube; Osc at 50 %
  a soft lattice shading over pastel copies (as v0.1.0's Osc).
- **K2 Shape frozen** at its default 380 (a slight cone, the tail about 0.87 of the head; constant C_KFIX_2): the weakest
  knob on the sheet (0 and 380 nearly the same picture). **K6's old function, Colour** (the 16 palettes, hysteresis,
  default 288 = Outrun), **moved to K2**. Presets: their Colour values moved to K2; their Shape values are gone
  (Coil 512, Wire Tunnel 60, Hop Squares 400, Echo Windows 512, Horn 1023), so Horn no longer flares and Wire Tunnel
  is less of a cone.
- **Build** (router1 through the K6 queue, 2026-11-15): all six configs on seed 1; HD Analog 79.83, HD HDMI
  82.70, HD Dual 87.55 MHz (worst HD 79.83); SD 86.15 / 88.53 / 80.77 MHz; 7,225 / 7,680 LC (94.1 %), 17 / 32 block
  RAMs. Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh kinetic slinky`. v0.1.0 was a router2 build
  (seeds 2 / 1 / 1 / 1 / 2 / 1); v0.1.1 is router1.
- Unsure on hardware: 94.1 % LC is at the set's routing ceiling (it closed with 5 MHz of HD margin, but a later
  change would need logic removed). The camera's centre (192) suits an average picture; a very dark camera at
  100 % pulls the copies toward black, a very bright one toward white.

## Video

- The picture does not move the geometry. It lights the copies: at K6 = 25 % (the v0.1.0 strength) half the
  incoming luma (less black) is added to
  the colour of every drawn copy, times that pixel's coverage, so each copy is a window onto the camera tinted by
  its grade colour (the chroma stays the grade's). In Wire the outlines carry it.
- Black input: nothing is added and the plain graded tube runs.
- Source = Osc: a two-axis triangle lattice (640 x 540 virtual px) drifting diagonally replaces the luma at
  full scale (about twice the camera's level).
- K6 Camera scales both (see "K6 camera pass" below).

## Engine

Sections in slinky.vhd, marked [A] .. [F] (chassis lifted from louver):

- [A] Timing ID -> virtual-1080 steps; vblank zone (no avid for 1024 clocks); source width; glides on Scale and
  Extrude; a per-field sequencer with one 14-step serial multiplier (products 16 clocks apart), then a per-copy
  loop of 90 clocks: phase, snap easing and two path sines from the quarter-wave ROM, centre, radius, and the
  line engine's start values, written to a 256 x 32 block RAM.
- [B] Generated avid (parity-locked start 3 / 4 clocks after the source's, field-latched width).
- [C] Source luma or the Osc lattice, through a block-RAM delay ring.
- [D] The copies. Per pixel and copy: f = x^2 - L, with L = 2 x cx - cx^2 + H2 + M one 23-bit linear accumulator
  per copy against a shared x^2 (second differences), tested in units of 8 px^2: outer hit f < 0, inner hit
  f + T + 2M < 0. H2 comes per copy and line from a line engine (13 clocks per copy during the active line):
  E = R^2 - dy^2 stepped by second differences; Ring H2 = E; Square H2 = R^2 on the body rows and
  R^2 - T + E on the cap rows (the rounded corners). After every line the start value and the x step of each
  copy go through the copy's step register into its accumulator (2 clocks per copy, 30 clocks of hblank).
- [E] Priority: the lowest-numbered hit and the one below it (carry-chain lowest-set-bit), the winner's two
  7-bit coverage windows muxed out; coverage in eighths by a per-field power-of-two shift (ramp = M = 2^n >
  the largest radius, so 1 .. 2 px on the largest copy, up to 4 px on the smallest of a full cone). Colour =
  T(copy, coverage), a 512-word table refilled every field from the grade ROM: ground + (grade - ground) x
  coverage / 8. Solid: on the top copy's rim the copy below shows through; inside, the fill by the inner
  coverage (the outline is the ground colour). Wire: min(outer, 8 - inner) of the top outline.
- [F] Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 as two 8-sums with the per-line resync, luma [1 2 1]/4
  delayed to the chroma's group delay, luma 13/16 toward black, blanking gate.

One latency in every mode: C_LAT = 16 = processing_delay_clks; 9 pixel stages + 4 output stages + 4 px of filter
delay. Per field: all knob-derived constants, the copies' centres and radii, the colour table, the phase step.
Per line: every copy's H2 and start value. Per pixel: 13 accumulators, 26 tests, priority, table read.
Luma is 10 bits, chroma 8 bits until the output filter. Block-RAM data gets a fabric register before
arithmetic; no RAM reads the address it is writing (no_rw_check on all of them).

## Status

- Built with router2 through `./build_set.sh kinetic slinky` (rebuild command), 2026-11-14.

| Config | Seed | Post-route Fmax | LC |
|---|---|---|---|
| HD Analog | 2 | 77.66 MHz | 6966 |
| SD Analog | 1 | 80.97 MHz | 6957 |
| HD HDMI | 1 | 84.16 MHz | 6957 |
| SD HDMI | 1 | 74.37 MHz | 6961 |
| HD Dual | 2 | 76.01 MHz | 6965 |
| SD Dual | 1 | 81.20 MHz | 6960 |

- 6,966 LC (90.7 %), 17 of 32 block RAMs. Never flashed. HD Analog and HD Dual missed on seed 1 and closed on
  seed 2 (record: seeds 2 / 1 / 1 / 1 / 2 / 1), so the HD margin is seed-dependent.
- GHDL render = integer model (.kinetic_work/rb_slinky/imodel.py), 0 mismatching pixels in every frame compared:
  - 720p decimation 1 (1280 x 720), defaults, black input;
  - 720p decimation 2 (640 x 360, the top-centre quarter of the picture): defaults; Snap + Orbit + Square + Wire
    with a flare, a large Scale, reverse Rate and a fractional copy count; Solid + Square + Orbit at a small Scale
    with all 13 copies; Source = Osc at the defaults (the lattice included).
  - Every capture matches the model at phase step 2, so the phase advances per field as modelled (motion).
  - With selfie.jpg the render was viewed, not diffed: the picture shows inside the copies, edges stay clean.
  - NTSC decimation 1 (720 x 243 per field) and 1080i decimation 2 (960 x 270 per field), defaults, black input:
    both fields of each, at consecutive phase steps.
- Rasters rendered: 720p (full and decimation 2), NTSC, 1080i (decimation 2). 1080p was not rendered. NTSC shows
  the same train, round on a 4:3 screen, with the path 3/4 as wide.

## Cut / deviations

- 13 copies, not the spec's "up to 24". One copy costs about 143 logic cells (23-bit accumulator, 23-bit step
  register, two 20-bit tests, its share of the priority mux) and the first RTL with 24 was 114 % of the chip.
- The colour grade runs head = accent -> B -> A -> halfway to the ground at the tail (the spec lists it from the
  ground up; the head on top needed the strongest colour). In Solid the outline is the ground colour, so over
  the background a copy shows as its fill and the outline appears where copies overlap.
- The outline width is one shared T = 3/32 Rmax^2 + 4 Rmax in r^2 units, so it is about R/21 + 2 px on the largest
  copy and up to twice that on the smallest (thicker lines on small copies).
- The anti-aliasing ramp is one power of two per field (not a per-copy reciprocal): 1 .. 2 px on the largest
  copy, up to 4 px on the smallest copy of a full cone or flare. Centres move in whole virtual pixels.
- Square: straight sides are anti-aliased; the top and bottom edges are whole-line (no vertical AA), the outer
  corners are rounded by a short arc and the inner corners are square. On SD the top and bottom outline of a
  small square can be a single field line.
- Field = Swing / Orbit is one figure-eight and one ellipse (no pendulum or rose-curve variants).
- Video does not bend the geometry here: it lights the copies (added luma, the grade's chroma). Osc adds the
  lattice's luma only.
- K3 Depth at 0 and K5 Spread at 0 both stack every copy on one place (one shape visible, the taper hidden
  under the head unless Shape is a flare).
- Only Scale and Extrude are glided; the path phase is 12 bits per cycle (about 1.4 px steps at full Depth).
- SD shows the centre 4:3 of the 1920-wide canvas; the path's width is reduced to 3/4 there so the train stays
  on screen.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 now loads at 100 % (initial_value 1023, set with the version bump), and on bend / element programs the camera is 25 % stronger at the top of the knob (here x 1.25 at every position, 0 stays 0).

- **Element-type** (borderline; the set brief counts all Kinetic programs as element-type): K6 recolours the drawn
  copies by the camera luma (a window onto the camera inside every copy, contrast about luma 192).
- Change (quasi-static): s_cgs = 1.25 s_cg / 2 in units of 1/32 (<= 158; the 9 x 8 multiply is unchanged); s_vg widened
  to 12 bits (<= 2,365) through the delay-ring word, the coverage product (r8_vp, 12 bits) and the luma sum (13 bits,
  the clamp at 1023 unchanged); the fill offset follows the gain, (g - 1) x 192 = 6 s_cgs - 192 (<= 756). Gain at 100 %
  = 4.94 (was 3.97). Latency unchanged.
- Look: `.kinetic_work/rb_slinky/k6b/k6b_cmp.png` (GHDL, bear, 720p60 / 4, glide snapped): the same picture with a
  stronger camera inside the copy, but the copy also brightens overall (on the bear 35 % of the copy's pixels reach
  white, was 25 %): that copy's fill was already floored at black, so the larger offset cannot subtract. A darker
  camera or a lighter grade colour keeps closer to the intended contrast.
- Build (2026-11-15, `.kinetic_work/tools/k6build.sh kinetic slinky`): **router1, seed 1 except HD HDMI seed 2**. Post-route Fmax HD Analog 84.93, SD Analog 78.49, HD HDMI 75.68, SD HDMI 83.88, HD Dual 75.46, SD Dual 86.99 MHz (worst HD 75.46); 7,232 / 7,680 LC (94.2 %). Not flashed.

## v0.1.3: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`16 - v` as `v - 16`); the simulator is
right, so every render above showed the intended picture, but the v0.1.2 bitstreams did not. Fixed (each
rewritten as `to_signed(N, 16) - x`, same operands and width, the value the simulator always computed):
- lines 604 / 605 / 606 `c_dx0` (sequencer state 169, the three x-step branches SD 4 / 720p 3 / 1080 2): the start
  slope of the shared x^2 DDA, D0 = s^2 - 2 xh s, which feeds every copy's disc test (x - centre)^2.
On hardware v0.1.2 (never flashed) would have built D0 with the 2 xh s term's sign flipped: x_sq climbed from
xh^2, passed 2^22 after ~66 px and wrapped ~8 times across a 1080 line (~5.5 at 720p), so every copy's disc test
was garbage and the copies came out as curved vertical stripe bands at every setting, in all six configs.
v0.1.3 draws the designed train of shapes along the swinging path. No TOML remaps (group 1). Nothing left as-is
(no other audited site in this program). `scan.py` lists no site. Backups (v0.1.2 vhd / toml / vmprog):
.heirloom_work/rb_slinky/.

Build (2026-11-21, shared queue, router1): HD Analog 79.31 (seed 1), SD Analog 84.93 (seed 1), HD HDMI 88.04
(seed 1), SD HDMI 79.29 (seed 1), **HD Dual 83.34 on seed 2** (seed 1 missed), SD Dual 85.49 (seed 1) MHz;
7,196-7,207 / 7,680 LC (93.8 %), 17 / 32 EBR; all six pass iceunpack.

HD HDMI skew: the builder's HD HDMI router1 s1 was +1.38 / <= -0.57 (closest data bit 0.03 ns outside the
window). Screened HD HDMI router1 + router2 seeds 1-40 (76 routed, 4 router2 timeouts, 63 timing-clean, 7 in the
window). Installed **HD HDMI router1 s21 (+1.66 / <= -0.82, 82.95 MHz)**. HD Analog router1 s1 had data <= +1.26:
installed **HD Analog router1 s14 (-1.25 / <= -0.62, 85.24 MHz)** (s1-16 screened; the only other data <= -0.6
seed, s6, put HSYNC at +0.14). HD Dual router1 s2 (-1.85 / <= -0.73) kept. So the shipped seeds are HD Analog
r1 s14, HD HDMI r1 s21, HD Dual r1 s2, SD configs r1 s1. Spare: HD HDMI router2 s26 (+1.64 / <= -0.88, 79.85 MHz),
.heirloom_work/rb_slinky/skew/slinky_v013_spare_hd_hdmi_router2_s26.vmprog. Replaced bins kept in
.heirloom_work/rb_slinky/skew/. Shipped vmprog: out/rev_b/ron/kinetic/slinky.vmprog (v0.1.3). Not flashed.
