# LENSING (Hardline, wave 3)

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **A clean black disc in place of the grey middle** (`lensing.vhd`: s_kbt at sequencer state 225, s17_kb, ksr to stage 41, s42_c): black where
  the lens term passes 1/4 cycle per 720p pixel (checks 2 px wide there); Fine 0.46 octave of radius sooner, about 1/8 cycle, because its lines
  are a quarter as wide. The pixel's size is taken out of the threshold, so the disc has the same size on screen in every format: 137 virtual px
  across at the defaults (91 px at 720p), 380 at P12 100 % (Horseshoe), 830 with K3 at 100 % too. At SD the last checks before the rim are 1.5 px wide.
  The test now uses all bits of dL (it used 1/64 octave), so the rim does not step while Mass or Period glide. The old "flat at kbig" in the width chain is gone.
  The rim has no anti-aliasing of its own: it lies on 2-pixel checks, where none can be seen.
- **Bands swell and shrink evenly** (s25_au, s25_av, s26_pu, s26_pv): each family's phase moves by half its duty change before it enters the C line
  (Bold a / 2 and -|a| / 2, Fine a / 8 both); s26_u, s26_v stay as they were for the line widths. No latency change.
- **S9 is called Lens** (Normal / Negative); P12 keeps Mass.
- **Centre click of X, Y and Shear without a jump** (s_rn, s_raw, s_rc in p_frame): outside the click its 14 counts are taken off, before the knob hold.
  525 is still the centre, 526 moves the mass by nothing, 527 by one count (before: 14 counts at once). The defaults and presets that were off centre moved 14 counts outward, so
  their pictures stay. The ends lose 2.7 % of their travel (the mass stops 26 virtual px inside the frame edge). Drift has no click of its own any more: its still zone (24 counts) covers it.
- **Top edge** (s_top): the field's first line stores the picture's own value, so the bottom of the last picture no longer reaches the top (76 rows before, now 0).
- **Same speed in every format** (1080p30 is the reference): the Drift mantissa is x 4 or x 5 and its shift one more for the slow formats (s_sp8 = 4, 5, 8, 10 eighths);
  s_spd and s_anim carry one more fraction bit; the Osc counter s_ot counts eighths. 720p60 after 60 fields shows what the old version showed after 30, within half a field (0.06 px).
- Preset Init first (the defaults).
- Old against new, black input, 1080p30: power-up and every preset the same outside the disc, but for single codes at some check edges (the one's complement of |a| / 2).
- Size 6,971 cells, 21 RAM (HD Analog). Fmax HD Analog 84.7 MHz (seed 54, the TOML's), 86.1 (seed 1). Latency check PASS, 56.
- Build (stock LZX flow on core 1.0.3, seed 54, 8 of 8): MHz HD Analog 84.73, SD Analog 87.43, HD HDMI 89.29, SD HDMI 90.65, HD Dual 88.98, SD Dual 87.70, HD Standalone 88.07, SD Standalone 92.95; HD HDMI HSYNC -1.60 ns.

**v0.1.0 built 2026-11-29, not flashed.** All six configs on router1, seed 1; HD timing closed (75.99 .. 85.24 MHz); 7,111 .. 7,131 / 7,680 LC (93 %), 21 EBR.

## What it draws

A full-screen black-and-white checkerboard seen through an invisible point mass: gravitational lensing.
Art reference: Einstein rings (the "Cosmic Horseshoe"), the lensed-checkerboard figures of general-relativity
textbooks; for S9 Negative, the negative-mass ("wormhole") lens of Cramer et al. (1995).

    source = image - deflection,  k = E^2 / r^2  (r from the mass, E = the Einstein radius)
    u = (n - W/2)(1 + g)/P - x k/P        v = (dy + cy - H/2)(1 - g)/P - y k/P     (cycles of the period P)
    Checker = band(u) XOR band(v)

- Far from the mass the checker is barely bent; near it the cells stretch round into a ring of long arcs (the
  Einstein ring, r = E); inside the ring lies a second, inverted and shrunken image of the whole checker, its
  cells running down into a flat grey eye. The checker is fixed to the screen, so moving the mass slides the
  lens over it.
- Drift slides the checker diagonally behind the lens; the lensed images stream round the ring.
- Shear stretches the cells into bricks one way or the other and pulls the ring out of round.
- Default frame: Checker, Normal mass, E = 270 virtual px (a ring half a screen high) a little left of and
  above centre, period 93 virtual px, slight shear, the checker drifting.
- Every edge is anti-aliased over one pixel; cells finer than about 2 px fade to flat grey.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | X | the mass, +-1/2 screen width (the centre reaches the frame edge); detent at the centre. Default 470 |
| K2 | Y | the mass, +-1/2 screen height; detent. Default 490 |
| K3 | Period | the checker period, 360 -> 22.5 virtual px, exponential (clockwise = finer). Default 500 (93 px) |
| K4 | Shear | external shear g = (K4 - 512) / 1024 (+-0.5), detent; clockwise = cells narrower and taller. Default 560 (slight) |
| K5 | Drift | bipolar (Hypnos v1.1.0 Speed): centre +-24 counts still; up = the checker slides toward the lower right; exponential 2^-12 .. 2^-2 period per field; wraps exactly one period. Display -100 .. 100 %. Default 680 (0.0019 period per field, about 9 s a period at 60 Hz) |
| K6 | Camera | AC-coupled duty from the camera (see Camera); 0 = the clean figure. Default 100 % |
| S7 | Glide | On: X, Y, Period, Shear, Drift's speed, Camera and Mass ease 1/16 of the gap per field, never slower than half a count, landing exactly. Off: no easing (the value latched this field). Glide eases the drift SPEED, never the phase. Default On |
| S8 | Target | Checker / Stripes (band(u) alone: lensed vertical bars). Default Checker |
| S9 | Mass | Normal (the Einstein ring and the inverted image) / Negative (the deflection reversed: no ring, the checker pours into a vanishing funnel). Default Normal |
| S10 | Weight | Bold (equal bands) / Fine (1/8-duty lines: a lensed net). Default Bold |
| S11 | Source | Video / Osc (a slow drifting triangle wave, 640 virtual px, in the camera's place at twice its gain). Default Video |
| P12 | Mass | the Einstein radius E: 30 virtual px (a dimple; shear and X / Y still visible) .. 270 px at 50 % .. 800 px at 100 % (the ring wider than the screen is tall, the inverted image filling the frame, the arcs sweeping the edges). Default 50 % |

Every knob has a +-1-count hold against pot jitter (latched unconditionally on the first field). No stepped knobs.

## Motion

K5 drives one per-field phase accumulator (Q20, one cycle = one period, wraps without a seam), added to both
u and v before the band compare, so the checker slides diagonally; in Stripes the bars slide sideways. Hypnos
shape: dead zone +-24 counts round the centre, exponential 2^-12 .. 2^-2 period per field (0.246 at both ends).
Glide eases the speed, never the phase; only Drift at the centre stops the motion.

## Camera

The camera is never shown and never bends a line: it sets the bands' DUTY (their thresholds). The spec's phase
add was built first in the prototype and shredded the checker into confetti with the bear unrecognisable;
a gradient refraction and a plain (DC) duty map failed too (a bright scene washed the picture white).
- luma x K6 (a gain table refilled per field) -> horizontal one-pole (1/8 per px) -> vertical 1/16 IIR on
  every 8th column -> per sample: level minus the FIELD MEAN, clamped to +-0.42 cycle -> one-pole (1/4 per
  px) to pixel rate = a. The mean is the previous field's sum of the IIR samples times a per-mode reciprocal
  of their count.
- Bold: the u bands' duty 1/2 + a, the v bands' 1/2 - |a|: brighter than the mean, the white cells grow until
  only thin black slivers remain; darker, both shrink to a thin white net on black. Fine: 1/8 + a/4.
- Gain 2.0 x (luma - mean) at 100 %, 1.0 at 50 %, 0.5 at 25 %. A black or uniform input, or K6 0, gives
  exactly the clean figure.
- bear.png at K6 100 %: the bear's head and shoulders read as a dark net on a white ground with both ears;
  the face's features are lost under the lens (it sits on the face at the default X) and to the cell size.
  25 % is a gentle tone shift, 50 % shows the silhouette.
- Osc: a triangle wave across the screen (vertical bands of white and dark net) drifting sideways, at twice
  the camera gain, AC-coupled the same way.

## Engine

Hypnos v1.1.0 polar chassis by way of hardline streamline (timing-ID virtual-1080 steps, generated avid, the
log2 r engine, box-filter AA, output conditioning); the source field after kinetic riley. No per-pixel
multiplier wider than 8 x 5; no divide, square root or CORDIC.

- Per field (vblank sequencer, started by the guarded vsync edge): the knob ring; log2 P (Q8) and 1/P from a
  2^(j/256) table; the mass centre (serial multiplier); (1 + g)/P and (1 - g)/P as two serial products (the
  shear about the screen centre); u at pixel -2 and the v line offset; log2 E; the drift decode and
  accumulator; the camera gain and its table refill; the camera mean (one serial product).
- Per line: v far field = |dy| (1 - g)/P on the serial multiplier, the accumulator starting at the offset.
- Per pixel, 47 stages, latency 49 clocks in every mode: S1-S15 log2|x|, log2|y|, log2 r; S16-S24 dL =
  log2 r - log2 E, the two exp2 terms x k/P and y k/P (interpolated, mod 4 cycles), kbig (the eye); S25 u, v
  (Negative mass flips the deflection's sign); S26-S28 the horizontal differences and the two gradient norms
  |grad u| = |du| + |dv|, |grad v| = |dv| + |2/P - du| (the lens map is a gradient map, so du/dy = dv/dx, and
  its trace is exactly 2/P for either sign of mass and any shear: the vertical terms come for free);
  S29-S33 Hypnos's width chain per family; S34-S39 its one-pixel box filter per family with the per-pixel
  duty; S40-S41 the weave (a + b - 2ab or a + b - ab in 17 levels); S43-S47 luma 64 .. 940, [1 2 1]/4, 13/16
  toward black (white about 776), blanking gate. U = V = 512 on every pixel.
- 21 EBR: table ROMs (log2 value + slope x 2 ports, log2 r value + slope, exp2 value + slope x 2 ports, the
  sequencer's 2^(j/256)), delay lines (log2 hi / lo, flags, phases + duty, syncs), gain table, IIR store.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router1 seed 23 (HSYNC +1.65 ns, data <= -0.85 ns, 88.51 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh lensing router1 23 hd_hdmi. Screen data: .heirloom_work/rb_lensing/skew/.

- v0.1.0 (2026-11-29 07:28): router1 (`NEXTPNR_ROUTER="--router router1"`), all six configs on seed 1 (no other
  seeds). Post-route Fmax (builder, routed): HD Analog 83.84, HD HDMI 85.24, HD Dual 75.99 MHz (Fmin 74.25;
  HD Dual has only a 2.3 % margin); SD Analog 80.98, SD HDMI 86.27, SD Dual 89.85 MHz (Fmin 27).
  7,111 .. 7,131 / 7,680 LC (93 %, about 110 over the ~7,000 target, under the 7,250 ceiling), 21 / 32 EBR.
  Six bitstreams pass iceunpack; no `emulate_transparency`; dupin.py: no duplicate-input cells (standalone
  synthesis); scan.py: 0 sites.
- vmprog: `out/rev_b/ron/hardline/lensing.vmprog` (built from these sources).
- An earlier build with one shared AA width (the smear at the ring's axis points) came to 7,204 .. 7,221 LC
  and closed at HD 77.18 .. 87.00 MHz on router1 seed 1; superseded.

Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh hardline lensing`

Verification (GHDL image tester against the integer model .hardline_work/rb_lensing/imodel.py; the capture
sits 4 columns right of the model: the generated avid):
- 720p decimation 1 (1280 x 720), black input, every control at its power-up default (Glide On, Drift 680
  moving; rtl_default.png): 0 of 918,720 pixels differ (2 fields of travel).
- 720p decimation 1, Source Osc: 0 of 918,720. bear.png as the camera at K6 100 %: 0 of 918,720.
- NTSC 480i decimation 1 (a 720 x 243 field): 0 of 173,988; shown 4:3 it is the centre 4:3 of the 720p frame
  with the mass and the ring in the same place (cmp_ntsc.png). At SD the grey eye is larger and its rim
  slightly notched: the field lines are about 2.2 x coarser than the per-pixel AA assumes.
- 1080i59.94 decimation 2 (960 x 270 field): 0 of 258,120.
- 640 x 360 (720p decimation 2), Glide Off, the default still: 0 of 228,960.
- Motion (640 x 360, Glide Off, Drift 680): after 2 and after 14 fields, 0 differing pixels each against the
  model with exactly that travel (rtl_motion.png). Model: Drift up moves the checker right and down (7 .. 8 px
  per second at 720p at 680), Drift down up and left.
- No 1-row hard horizontal runs of 24 px or more in the RTL default frame or the model's default, P12 0 / 100 %,
  Stripes, Fine, Negative, Shear max; chroma 512 on every pixel; luma 64 .. 777.
- Not simulated: the 1080p raster, a glide in motion (the tester's knobs are static), knob changes mid-run,
  hardware. No stepped knobs, so no stepped-knob end renders.

## Cut / deviations

- Binary lens (the spec's first cut): not built; it did not fit (streamline-sized engine at 94 %).
- Rings (the spec's second cut) -> S8 Stripes. A bull's-eye needs |(u, v)|: a two-piece octagon norm showed
  visible facets, a real hypot did not fit, and concentric squares (built, exact, they looked deliberate) cost
  ~285 LC with 24-bit phases.
- S9 is Mass: Normal / Negative, not the spec's fallback "Inside: Image / Black". The black shadow was built
  (~200 LC with its anti-aliased edge) and replaced: negative mass is nearly free and a stronger look flip.
- Camera: duty (threshold), AC-coupled, not the spec's phase add (see Camera). The addendum allows threshold.
- X / Y reach +-1/2 screen (the mass on the frame edge), not 2 screens: off frame the picture is a plain
  checker. SD shows the centre 4:3 of the 16:9 picture (travel is in virtual px, so the mass can sit off
  the 4:3 frame at the knob ends).
- E max 800 virtual px (the spec: a ring wider than the screen is tall): at 1150 px the grey eye filled most
  of the frame.
- Shear is applied about the screen centre, not the mass: identical cells and ring, only a constant shift of
  the checker when the mass moves with shear on.
- Fine duty 1/8 (spec: about 1/6) so the camera duty is a bit flip, not an adder (lines >= 2.8 virtual px
  at the finest period).
- The camera mean uses a per-mode reciprocal of the sample count (exact on real rasters); decimated sims see
  a low mean, which the model mirrors.
- Duty changes grow each band from its left edge (no per-pixel centring): cells shift slightly as they grow.
- A one-width (shared) AA version was built first (v3, 7,204 .. 7,221 LC): it smeared the edges where the
  ring crosses the axes; v0.1.0 has the per-family widths.

## v0.1.1: stock LZX SDK rebuild (2026-12-05)

- Latency 49 -> 52 clocks: 3 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 83.89 / 84.48 / 83.24 / 90.42 MHz (analog / HDMI / dual / standalone), max 7,075 LC. Not yet flashed on the new core.
