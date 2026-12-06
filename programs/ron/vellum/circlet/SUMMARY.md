# Circlet (Vellum)

**v0.3.0 built 2026-11-29, not flashed.** Flash `out/rev_b/ron/vellum/circlet.vmprog`.

## What it draws

Circles in circles (Leibniz's packing, the recursive figure of k equal circles inside a circle, each holding k
more; the Apollonian gasket's simpler cousin), on an endless spiralling zoom.  Three tangent children of radius
r = 0.4641 sit in every circle (Children 2: two of radius 1/2); every child's frame is turned 180 deg + SPIN
against its parent, and the zoom dives into one child about the fixed point of "enter child 0", so after one
generation (a scale of Z = 1 / r = 2.155 and a turn of 180 deg + SPIN) the picture is the same one generation down.

Each field the engine draws the circles visible at the zoom phase t, as explicit circles: the 3 children of the
current parent, their 9 children, and the 9 grandchildren of the target child (Children 2: 2 + 4 + 8 + 8).  The
parent is never drawn: it is chosen (per field, from the pan and the spin) just large enough to contain the whole
screen at t = 0, so at t = 1 the target child covers the screen and every circle that leaves the set is off
screen.  Tone = the number of circles over a pixel, through a 5-entry luma table the engine writes per field:

    Gaps Black (default)  a ramp that slides with t: the gaps between the outer children are black, every
                          generation is a step lighter towards the zoom target, the outer generation darkens into
                          the gaps as it leaves and the newest generation rises out of white (its circles are at
                          full size from the start, white inside white parents, and appear as the parents darken).
    Gaps Shaded           v2's 6-step grey cycle by generation (black, dark, light, white, light, dark); the newest
                          generation's grey rises from its parent's over the period.
    Ink                   black / white by the parity of the count (the newest generation grows from radius 0).
    Fine                  every circle a ring (white on black, or on dark grey when Shaded).

The default frame (Children 3, Spin +17 %, Scale 50 %) is black curved gaps, a dark-grey outer generation, light-grey
children and white grandchildren, all tangent, filling the screen.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | X | the zoom target on screen, +-384 virtual px (the parent grows to keep the screen inside it) |
| K2 | Y | the zoom target, +-216 virtual px |
| K3 | Scale | the zoom position within one generation (0 and 100 % are the same picture one generation apart; Shaded and Ink shift their tones by one step) |
| K4 | Children | 2 / 3 (stepped, hysteresis, both ends reachable from power-up); default 3 |
| K5 | Drift | the zoom speed, bipolar (Hypnos law): +-24 counts still, else 2^-12 .. 2^-4 generations per field, inward above the centre; default 700 (about 11 s per generation) |
| K6 | Camera | box-filtered luma^2 added to every circle's F: the circles shrink away from the light (default 100 %) |
| S7 | Glide | On (default): X, Y, Scale, Camera and Spin ease 1/16 of the gap per field (at least half a count, landing exactly), the Drift speed 1/8; a knob must move 2 counts to register.  Off: no easing |
| S8 | Gaps | Black (the sliding ramp) / Shaded (the 6-step grey cycle) |
| S9 | Tone | Grey / Ink (parity) |
| S10 | Weight | Bold (discs) / Fine (each circle a ring of about 2 px) |
| S11 | Source | Video (default) / Osc (1/4 of the shell's drifting triangle lattice: the circles buckle) |
| P12 | Spin | the turn of every child frame beyond 180 deg: -60 deg (0 %) .. 0 (centre, 8-count detent) .. +60 deg (100 %); the zoom turns (180 deg + Spin) per generation, so 120 .. 240 deg per generation; at the ends the children line up with their parents, at the centre they are turned 180 deg |

## Motion

One per-field accumulator: the zoom phase (Q22 per generation), wrapping exactly every 6 generations (the Shaded
cycle's period); t = its fraction plus K3's offset.  Speed: Hypnos's bipolar decode, +-24 counts still, then
2^(ls/64 - 12) generations per field, ls = 1.047 (|v| - 24): 2^-12 (68 s per generation at 60 Hz) just past the dead
zone to 2^-4 (16 fields per generation) at the ends; above the centre zooms in.  Drift at the centre is the only
still state.  The wrap is seamless: rendered by the integer model just below and at the wrap, the frames differ by
at most a 0.2 px edge shift (mean 0.07 .. 0.54 luma codes) in every mode, with and without the camera.  The
displayed field uses the engine run started at the previous zone start (one field of lag).

## Camera

Luma -> per-field table T(l) = Gt l^2 (white at 100 % takes about 0.28 R0^2 px^2 off every circle's r^2, R0 = the
parent's radius; capped by the 8191 table limit)
-> 64-px box (1080; 32 at 720p and SD) -> vertical one-pole in a half-resolution line store -> added to every
circle's F, as limacon.  Bright areas carve the circles away (the smaller ones first), dark areas keep the packing:
bear.png at 100 % shows the head, ears, eyes and snout carved through the circles (clearest in Ink), 50 % clear bends,
25 % a gentle swerve of the edges.  6x limacon's gain: at limacon's gain the bear was not recognisable, at 10x and
more the circles vanished.  A black input or K6 = 0 is exactly the clean figure.  Osc: 1/4 of the drifting
640 x 540 lattice through the same table (3/4, limacon's level, smeared the discs into blobs at this gain).

## Engine

- Per field: Hardline flute's microcoded engine as in limacon (37-bit accumulator, 256 x 32 register file in block
  RAM, one adder, serial 18 x 18 multiplier, serial shift), started at every vblank zone start; the program and its
  emulator are circlet.py (1,898 of 2,048 words).  It does the knob holds and glides, m = r e^(i (pi + Spin)),
  |1 - m| (restoring square root), 1 / |1 - m| (restoring division), the zoom target p* and the parent's base
  orientation (its centre straight above p*), R0 (the least radius putting every screen corner inside the parent,
  two corners, square root + division), the camera gain (out at ~7.9 k clocks, the table filled by ~8.2 k), the
  drift, Z^t (the exp table interpolated over 9 bits, log2 Z in Q16 so the wrap is exact), the turn (sine table),
  the generation vectors V1 = A c0, V(g+1) = V(g) m and radii, then nested loops over the children (rotations by
  120 deg in a subroutine) that emit every circle with limacon's per-circle code (quantized centre, slopes, line-0
  value, line-end constants, edge class; circles off screen or under 4 px skipped by an exact disc-vs-screen test),
  and the tone table LV[0..4] with its steps.  ~35-37 k clocks per field (a field is >= 225 k).
- Per pixel, 22 circles in parallel (limacon's DDAs: F += D, D += bus), coverage window F >> (7 + e), e = 0 .. 3 by
  the circle's radius class (x 3/4 on half octaves); sum -> S = min(sum, 64) -> luma = LV[S / 16] + DV[S / 16] (S mod 16)
  / 16 in three adds -> luma [1 2 1] / 4 -> 13/16 toward black (white 775) -> blanking gate.  U = V = 512.
- Shell: limacon's (riley / eclipse: timing-ID virtual-1080 steps, vblank zone, generated avid); one latency (25)
  in every mode; SD shows the centre 4:3.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 22 (HSYNC +1.27 ns, data <= -0.92 ns, 83.93 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh circlet router2 22 hd_hdmi. Screen data: .heirloom_work/rb_circlet/skew/.

- v0.3.0 built 2026-11-29 through the shared queue with the default router (router2), every config on seed 1.
  Not flashed.
- Post-route Fmax (the builder's routed report per config): HD Analog 81.87 MHz, HD HDMI 79.99, HD Dual 89.35
  (HD needs 74.25); SD Analog 81.71, SD HDMI 88.95, SD Dual 80.86.  All six bitstreams pass iceunpack.
- 6,748 .. 6,763 / 7,680 LC (88 %), 20 / 32 EBR (limacon: 6,880, 23).  No `emulate_transparency`.  dupin was not run
  (router2 closed); run ~/czartroniks_port/tools/dupin.py on the synth json before any router1 rebuild.
- Rebuild: `./build_set.sh vellum circlet`.
- Model = RTL (GHDL), pixel diff 0 on every render made (the GHDL frame is the model's shifted 4 columns right):
  - 720p60 decimation 1 (918,720 px): the defaults with a black input (Glide Off, Drift still); Source = Osc (the
    lattice at the phase of the third zone start); bear.png at Camera 100 % (the model fed the tester's own luma);
    the power-up defaults with Glide On and Drift 700 (= rtl_default.png, model zone count 1).
  - 720p60 decimation 2: the defaults; Children at 0 (k = 2, reached from the power-up k = 3) and at 1023 (k = 3);
    the power-up defaults 4 fields apart (zone counts 1 and 5: the zoom's travel and direction match; 103,437 pixels
    changed, motion_rtl.png).
  - NTSC decimation 1: both fields (720 x 243 each), the same picture (the centre 4:3).
  - 1080i59.94 decimation 2: both fields (960 x 270 each).
- Integer model checks: the generation wrap is seamless in every mode, with and without the camera (frames just
  below and at the wrap differ by at most a 0.2 px edge shift); a 1,452-run knob x mode sweep of the microprogram
  at the RTL's widths (18-bit multiplies, 32-bit registers, every drawn circle's F within 27 bits at all four
  screen corners plus the camera's maximum: worst 57.3 M of 67.1 M); no single-row hard lines (Bold, Ink, Shaded,
  Fine; default, Spin 0 / 100 %); engine run <= ~37 k clocks per field, camera table filled by ~8.2 k clocks.
- `imodel3.py` (work dir) mirrors the RTL section by section and runs the microprogram through circlet.py's
  emulator.  Renders in `.vellum_work/rb_circlet/`: `cmp_final.png`, `rtl_default.png`, `sheet.png`, `strip.png`,
  `motion.png`, `motion_rtl.png`, `camera.png`.
- Not sure of on hardware: nothing on this chassis has been flashed (limacon is unflashed too; the generated avid /
  zone / width logic is the heirloom shell's, hardware-validated).  The picture is large sharp luma edges in steady
  motion; the [1 2 1] + 13/16 conditioning is built in against the HD HDMI bars (Ink at a fast Drift is the hardest
  frame if bars appear).  The zoom's speed at the default (about 11 s per generation) and the strength of the
  camera at 100 % are judgement calls to confirm on the monitor.

## Cut / deviations

- Two earlier designs did not fit the chip: v0.1 (a scanline renderer: a breadth-first disc tree per line feeding a
  chord unit) and v0.2 (a per-pixel per-level recursion: two squarers, a sector test and an AA window per level;
  12,786 LC by the addendum formula at 5 levels, 8,840 at 2; on this chassis the formula reads ~1,400 high, so 5
  levels were still ~11 k).  v0.3 reuses limacon's engine and per-pixel circles and moves all the geometry into the
  per-field program.  The v0.2 sources are kept in .vellum_work/rb_circlet/v2_src/ (v0.1 as circlet_v1.*).
- Spin: a straight zoom (no turn) does not exist with a zoom target inside the child (a pure scaling that maps the
  child onto its parent has its centre at their tangent point), so the zoom always turns; Spin is the extra turn
  beyond the 180 deg base (v2's turned children).  The picture turns 120 .. 240 deg per generation.
- Newborns in Bold Grey are at full size from the start and fade in by tone (no polka-dot phase); in Ink and Fine
  they grow from radius 0 (Ink stays pure black and white; Fine rings must appear gradually).
- The parent's size is forced by the pan and the spin (the screen must lie inside it at t = 0), so K3 Scale is the
  zoom position within one generation, not a free size.
- Fine with a bright camera: the outer ring segment that the camera pulls inside the screen corners near the end of a
  generation disappears at the wrap (the Bold tone laws cross-fade over the last eighth of the period to cover the
  same case).
- Coverage windows: 4 positions (s = 7 .. 10) as limacon's, two octaves up: circles under ~180 virtual px radius at
  1080 (~120 at 720p) get slightly softer edges (the newborns growing in Ink / Fine), the largest outer circles at
  SD slightly sharper ones (about 0.5 px).
- Fine rings: clamp(28 - |H|) instead of limacon's 24 (no single-row runs at the tops of large rings).
- The addendum's LC formula (1,440 + LUT + 0.71 FF) predicts 8,102 for circlet but also 8,323 for limacon, which
  built at 6,880: on this chassis it is ~1,440 high.  The real count came from a full-top synth + nextpnr pack.

## v0.3.1: stock LZX SDK rebuild (2026-12-05)

- Latency 25 -> 28 clocks: 3 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 94.80 / 97.12 / 81.26 / 98.79 MHz (analog / HDMI / dual / standalone), max 6,713 LC. Not yet flashed on the new core.
