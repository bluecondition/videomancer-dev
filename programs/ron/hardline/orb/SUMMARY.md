# Orb (Hardline)

**v0.1.0 built 2026-11-29, not flashed.** Flash `out/rev_b/ron/hardline/orb.vmprog`.

## What it draws

Victor Vasarely's striped spheres (the "Vega" studies) and "Zebra" (1937): one large ball that exists only because
its black and white stripes curve against a ground of straight stripes at a counter angle. There is no outline:
the ball is cut by parallel planes spaced (almost) evenly over its SURFACE, so its stripes curve round it and crowd
toward the limb in every position, and they stream over it (Drift) as if it turned about a tilted axis. Black and
white only; U = V = 512 on every pixel.

The default frame: a ball 0.8 of the screen height, slightly left of centre, rolled 60 %: bands sweeping round it
toward a small target (the stripe pole) near the lower limb, on a ground of steep straight stripes leaning the
other way, all streaming slowly. P12 rolls the stripe planes through 210 degrees: 0 % a bull's-eye facing you,
about 45 % latitude bands crowding at top and bottom (a globe), 100 % the target from the far side, tilted 30
degrees toward the upper limb with a crescent of crowded stripes below.

    unit sphere p = (X, Y, Z), Z = sqrt(1 - X^2 - Y^2); plane normal n = cos(th) z + sin(th) e (roll axis at 22 deg)
    u = n . p;  ball phase = K F(u) + drift + camera,  F(u) = asin(k u) / asin(k), k = 0.985,  K = (pi/2) R / lambda
    ground phase = (x cos b + y sin b) / lambda - drift / 3 + camera

F = asin spaces the stripes evenly over the surface (a globe's latitudes): with plain parallel planes (F(u) = u,
the spec's formula) the 50 % print is a disc of straight bands and the poles become zone-plate blobs (proto
p_modes.png). k = 0.985 keeps a tiny dot at the pole instead of the true asin's singularity, which no table can
hold.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | X | the ball's centre, +-1101 virtual px: at either end even the smallest ball still shows a sliver at the edge, so Roll and Size stay visible. Default 468 (-9 %): slightly left of centre, as the spec composes it; 512 = the screen centre |
| K2 | Y | the ball's centre, +-703 virtual px (the same rule). Default 512 |
| K3 | Period | the stripe spacing, ball and ground together: 32 .. 256 virtual px, exponential. Default 280 (56 px) |
| K4 | Size | the ball's radius, 216 .. 1403 virtual px (0.2 .. 1.3 screen heights), exponential. Default 380 (432 px: 0.8 screen height across) |
| K5 | Drift | bipolar (Hypnos decode): +-24 counts at the centre = still, else 2^-11 .. 2^-3.2 cycle per field, exponential. The ball's stripes stream along the plane normal; the ground slides the other way at a third of the rate; both wrap exactly. Default 690 (+35 %): 0.16 stripe per second (one stripe passes every 6 s) |
| K6 | Camera | the luma bends both phases (7 cycles at full white at 100 %) and widens the white stripe (up to 0.38 cycle: an engraving's tone). Default 1023; 0 = the black-input picture exactly |
| S7 | Glide | On (default): X, Y, Period, Size, Camera and Roll ease 1/16 of the gap per field (never under a count, landing exactly), the Drift speed 1/8; +-1-count hold. Off: this field's held values, no easing |
| S8 | Ground | Stripes (default) / Black (the ball alone) |
| S9 | Angle | Counter (default: the ground stripes at -28 deg against the ball's bands) / With (the ground stripes lie along the ball's band direction: the ball dissolves into the ground and shows only where its stripes curve, Zebra's trick) |
| S10 | Weight | Bold (equal bands) / Fine (white lines of 1/6 duty on black) |
| S11 | Source | Video (default) / Osc |
| P12 | Roll | the stripe planes' roll, 0 .. 210 deg (0 bull's-eye, ~45 % globe, 100 % far-side target tilted 30 deg). Default 614 (60 %) |

## Camera

`program_type = "processing"`. The camera is never shown. Its luma (6 bits) x the gain -> a 48-virtual-px box
(48 / 32 / 24 pixels at 1080 / 720p / SD) -> a vertical one-pole IIR in a half-resolution line store (32 / 48 / 35
virtual lines). The result c0 (cycles) is added to the ball's and the ground's phase, 7 cycles at full white at
100 % (3.5 at 50 %, 1.75 at 25 %), and the same field widens the white stripe: W = base + min(c0 / 32, 768 / 4096
cycle), so bright areas read as thick white lines, dark as the plain 50 % bands (a tonal engraving).

On bear.png (`camera.png`, integer model): 25 % is a gentle swerve; 100 % puts the head on the ball and the ground
as contour loops (ears, eyes and muzzle) with the dark fur as a darker mass of thinner white lines; every edge is a
clean curve. Phase alone (any gain) left only a contour relief (proto p_camvar.png), so the tone was added.

Source = Osc substitutes the shell's drifting 640 x 540 virtual-px triangle lattice at the same point, at half the
camera's full-white level (3.5 cycles; at full level it smears into folds): the stripes zig-zag in a slowly
drifting diamond lattice.

## Engine

- **The engine** (replaces the shell's per-field sequencer and line engine): a microcoded unit, one serial
  multiplier (24 x 16), one adder, a 64 x 32 register file in block RAM, the microcode in block RAM (orb.py
  `PROGRAM`, 46 steps: each `RF[d] = C +- (|A| |B| >> sh)`). Per field (zone clock 64 on; about 2,100 clocks with the two line runs) it
  computes the octaves, 1/lambda, R, 1/R (2^(i/256) ROM), the roll angle's sin / cos (quarter-wave ROM), the plane
  normal, the plane-height steps, c / R normalised for multiplier 1, K, the limb ramp, the ground steps, the drift
  steps and the camera gain; then it runs the line program twice (lines -1, 0), and once at every line start
  (about 280 clocks; the SD line is 858): y' and y'^2, Q = R^2 - y'^2, and the hand-over of the plane height and the ground phase.
  The integer model interprets the same microcode table.
- **Per pixel** (latency 52 in every mode): x'^2 by second differences, t = Q - x'^2 (inside when t > 0); sqrt(t)
  by leading-one normalise, a 1024-entry ROM and a 3-bit interpolation; multiplier 1 (c / R x sqrt, 10 x 12,
  three partial products) and a log shifter -> u = the plane-height DDA + c Z; F(u) (512-entry ROM, 5-bit
  interpolation); multiplier 2 (K x F, 12 x 12) -> the ball phase; + drift + camera. One AA path: the ball's phase
  inside, the ground's outside; the footprint from the horizontal difference and a line store of that phase (each
  used only across pixels of the same class), 1 / footprint ROM AA (17 levels), fade to grey under 4-px periods; the
  limb blends the AA'd ball over the hard ground (or black) by a shift-only ramp from t (about 1 px); luma; [1 2 1];
  13/16 toward black (white 776); blanking gate. Chroma constant 512.
- Chassis: the Kinetic riley shell via hardline/guilloche (timing-ID virtual-1080 steps, generated avid with the
  parity-locked start, glides, source field with the dazzle line-0 Osc fix, luma conditioning).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI pin-skew screen: NO placement in the +1.0..+2.3 ns window was found (NONE router1 s1 hs +0.68 data -0.59); the builder's placement is shipped. See .setwave3_work/skew/orb_rank.txt.
- **Pin-skew re-screen (orchestrator, 2026-11-29, after acceptance).** A wider HD HDMI screen (router1 + router2 seeds 1-80, 159 routes) found in-window placements; installed router2 seed 61 (HSYNC +1.35 ns, data <= -1.84 ns, 76.33 MHz) and repacked the vmprog. It was the only in-window seed; HD HDMI timing margin is now 2.1 MHz. Re-run .heirloom_work/skew_tools/install.sh orb router2 61 hd_hdmi after a plain rebuild (it gives the builder's placement again). Screen data: .heirloom_work/rb_orb/skew/ (screen.txt, xrank.txt).

- Built 2026-11-29 through the shared queue with **router1**, every config on **seed 1**. Not flashed.
- Post-route Fmax (builder, routed; each config passed on its first seed): HD Analog 84.53 MHz, HD HDMI 84.28,
  HD Dual 84.53 (HD needs 74.25); SD Analog 77.59, SD HDMI 80.39, SD Dual 76.03. Six bitstreams pass iceunpack.
  (The build before the last X / Y change, same netlist but two microcode constants: 82.34 / 78.84 / 80.39 HD,
  also seed 1.)
- 7,095 .. 7,123 / 7,680 LC (92.4 .. 92.7 %), 26 / 32 EBR (register file 2, microcode 2, sqrt 4, F 4, line store
  6, camera 5, EXP 1, SIN 1, delay ring 1). Standalone yosys 4,159 LUT + 2,820 FF, no `emulate_transparency`;
  dupin: 0 duplicate-input cells; scan.py: 0 sites.
- Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh hardline orb`. Router2 was not tried.
- Model = RTL (GHDL captures diffed against `imodel.py`, which interprets the same microcode and mirrors the
  pixel path's widths, ROMs and stages), pixel diff 0 on every render compared. With the final build: 720p60
  decimation 1 (921,600 px) at the power-up defaults with Glide On and Drift 690 (= `rtl_default.png`, the model
  at 3 fields of drift); 720p60 / 2 with X 200 / Y 800 (the final X / Y scale); Source = Osc at 720p60 / 1.
  With the build before the X / Y change (only two microcode constants and the K1 default differ, X then +-1536
  virtual px): 720p60 / 1 with Drift still and with bear.png at K6 100 % (the model fed the tester's own stimulus
  luma); NTSC decimation 1, both fields (the same picture as the centre 4:3 of 720p, `ntsc_vs_720p.png`);
  1080i59.94 decimation 2, both fields; Drift +100 % at 720p60 / 2 after 3 and after 5 fields (`motion_rtl.png`:
  the travel and its direction equal the model's; the drift steps once per field).
- Renders in `.hardline_work/rb_orb/`: `rtl_default.png`, `cmp_final.png` (model | RTL | RTL Osc | RTL bear),
  `sheet.png`, `strip.png`, `camera.png`, `motion.png` (model: default Drift 60 fields apart, and both ends),
  `motion_rtl.png`, `ntsc_vs_720p.png`; thin-line check (`thincheck.py`): no 1-row hard runs of 24 px or more at
  the default, P12 0 / 50 / 100 %, Period 0, Fine, With, Size 100 %.

## Cut / deviations

- **Pair (S9) and Rings (S8) cut for fit**, in the spec's cut order: the first RTL with both was about 11,000 LC.
  S8 is Stripes / Black (the spec's third ground), S9 became Angle (Counter / With, see Controls). The vertical AA
  term (the last item in the cut order) is kept.
- **F(u) = soft asin instead of the spec's plain planes** (see What it draws): the spec's 50 % print ("latitude
  bands crowding at top and bottom") needs it.
- **X / Y reach just past the screen edge**, not 2 screens: a ball that leaves the frame would make Roll, Size
  and Weight-on-the-ball invisible (the controls rule); at the ends the smallest ball still shows a sliver.
- **Roll runs to 210 degrees**: 0 % facing, ~45 % edge-on, 100 % far side tilted 30 degrees (the spec's three
  prints; edge-on lands at 43 %, not 50 %).
- **The camera also widens the white stripes** (tone) besides bending the phase, for a recognisable bear; Osc runs
  at half the camera's full-white level, not 2-4 x (it smears).
- **One AA path**: in the 1-px limb band the ground under the ball edge is drawn unantialiased (hard), weighted by
  the limb coverage.
- **Precision**: at the extreme corner (Size 100 % with Period 0 %, K = 64) the AA near the stripe pole shows slight
  terracing (model zoom3.png); everywhere else the edges are clean. K is clamped at 64 (Q6.6).
- **SD**: the same picture (the centre 4:3 of the 1920-wide canvas, `ntsc_vs_720p.png`); a 480i field line is 4.4
  virtual px, so the limb and the pole dot are coarser.
- Not verified on hardware: anything.
