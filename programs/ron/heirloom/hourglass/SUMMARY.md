# Hourglass — a rainbow lens pair pinching through an hourglass of yellow glow

**v0.2.0 (2026-12-15): uniform Heirloom controls (batch 1), not flashed.** Ron approved each item on 2026-12-15.
| Was (v0.1.3) | Now (v0.2.0) |
|---|---|
| K1 Waist | **K1 Flare** (name only: it grows the end lenses) |
| K2 Bulbs | **K2 Lenses** (name only: it sets the lens count) |
| S8 Palette Photo / Ice | **K5 Palette**, 10 steps: Photo / Ice / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold (default Photo) |
| K5 Colour (both colourisers slid +-307 px) | **S8 Lens Photo / Rainbow**: the old knob's offset at 512 (0) / at ~262 (-150 px: the rainbow stage moves into the big lenses); instant, default Photo |
| S11 Source default Video | **default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits (the lattice lurched every 256 fields) | 11 bits (2048 x 128 and 2048 x 96 are whole lattice periods; same drift speed) |

- **K5 Palette** is yolk's: `s_k5p` = knob x 10 (shift-add, registered every clock), step = bits 13..10, taken an
  eighth of a step inside the zone, ends excepted; step 1 sets the old Ice swap (`s_pal`), steps 2..9 recolour the
  finished picture from `C_KPAL` (512 x 16, 2 EBR, the `kpal_snippet` pasted unchanged into `hourglass.py`,
  post13 = True) in a 4-clock stage after the pixel path's stage 19, black off the generated avid, before the output
  boxes. The old K5 glide channel is a no-op slot (the other channels keep their timing).
- **Router1 self-add** (sequencer slot 30, the K2 exponent): `floor(3 (k2 - 512) / 4)` was a sign-extended x + 2x.
  It is now `floor(3 k2 / 4) - 384`, the triple on the unsigned knob (bit-identical, checked for all 1024 values).
  The old K5 path's `z_t2` (a second sign-extended shift-add) went with the knob. dupin: 3 duplicate-input LUTs -> 1.
  The one left is not on Ron's list: stage 6 `p6_xa <= shift_right(p5_x, 3) + shift_right(p5_x, 4)` on the signed X
  (the sign net on both inputs of the top bits).
- **Presets:** Ice Twins S8 Palette Ice -> K5 154 (Ice). Rising K5 Colour 680 -> S8 Lens Photo (nearer 512 than 262;
  its +101 px colouriser shift is gone). The others set neither and keep Photo / Photo.
- **Latency 24 -> 28** in every mode (sync ring read 25 back, box gates and output gate +4); `processing_delay_clks = 28`.
- **Cost** (standalone synthesis, v0.1.3 -> v0.2.0): LUT 3,165 -> 3,062 (-103), CARRY 1,330 -> 1,264 (-66),
  DFF 2,052 -> 2,140 (+88), RAM 21 -> 23. `emulate_transparency` 1 -> 1 (the line buffer, read-before-write by design).
- **Build** (stock flow, router1, 8 configs, all seed 1): HD Analog 99.71 / HD HDMI 97.65 / HD Dual 89.68 /
  HD Standalone 99.21 MHz, SD Analog 96.46 / SD HDMI 96.14 / SD Dual 93.37 / SD Standalone 94.14; 5,373-5,628 LC
  (70-73 %), 23 EBR on HD Analog (27 on SD Dual). iceunpack OK x8; config binary matches a fresh converter run.
  vmprog `out/rev_b/ron/heirloom/hourglass.vmprog`; v0.1.3 archived in
  `out/rev_b/ron/_archive/heirloom_2026-12-15/hourglass_v0.1.3.vmprog`.

**v0.1.0 built 2026-11-04, NOT flashed.** Heirloom from the video clips (phase 3), made from the still
`photos/vid/WIN_20230618_20_23_10_t0p5.png` (clip WIN_20230618_20_23_10, frame 9 at 0.528 s; the 11 s clip is one
patch scrolling with a 2.37 s period, and clip 20_24_23 repeats it). Two lenses on olive-black: a top lens cut by
the frame top (black core, blue ring, two tilted magenta/yellow stripe pairs, a cyan/green tip) and a bottom lens
(rainbow rings round a yellow-green core), pinched apart at the waist and wrapped in a soft yellow halo. Presets
are hand-written placeholders.

## Reading of the photo (measured)
Working files: `.heirloom_work/rb_hourglass/` (`notes.md`; `wprof.py` / `kymo.py` = per-row key edges over all
317 clip frames; `fitW5.py` = the wave fit; `tabbuild.py` = the colour tables; `proto.py` / `proto2.py` = the float
proto; `imodel.py` = the integer model).
- **Background** olive-black (17, 15, 4), 47 % of the frame (hw Y 113, U 519, V 491).
- **The key.** |x − c| < W(y), axis c = 993 in the capture. Top lens W = 600..613 at y 0..30, tip (W = 0) at
  y 327; bottom-lens tip at 527, widest 510 at y 760..810, a neck of 208 at the bottom edge. The gap 327..527 has
  W < 0 (about −70 at y 440, read from the halo). The tips are pointed with concave flanks.
- **W(y, t)** = S(y) + A(y) sin(2π(y/750 − t/2.37) + π/2), in virtual lines and seconds, with t = 0 at the still.
  - S = 106.9 + 366.7|u| + 80.9u² − 144.9|u|³ (the hourglass: a rounded vertical triangle), u = (y − 530)/540.
  - A = 219 + 44(1 − |u|).
  - Fitted on all 317 frames' edge profiles, still-weighted: rms 27.6 px. The rest is a slow 23-px wobble
    (λ 800, T 3.84 s) plus edge-detection noise; the wobble is not modelled.
  - Per-row check: the phase slope is −0.48°/line (λ = 750) over the whole height.
- **Halo** (outside the key, e = |x − c| − W): G = 17 + 185(1 − e/260)^1.6, R = 0.87 G, B 5..13. It fills the gap as
  a soft column.
- **Blue ring.** B is a bump of the depth D9 = W − 0.9|X|: 0 below 0, peak 247 at D9 220..250, 0 above ~400.
  It explains 98 % of B's variance over the clip.
- **R and G.**
  - Thin stripe pairs (magenta + yellow) tilt down to the right at 0.065 line/px, at the lens shoulders.
  - A lens whose peak W passes 490..575 fills with broad rainbow rings (magenta / violet / dark / yellow-green
    core): the bottom lens in the still. Green/cyan fills the tips and necks.
  - The 1-D fields tried fit poorly (≤ 0.62 of the variance). As tables:
    - R = T1[E = W + 0.2X, page], 0.83 of the variance;
    - G = T1[E, page] + T2[D9, page], 0.85;
    - page = |y − 520|/35.
- **Capture artefacts** (not modelled):
  - a horizontal seam at y 775 inside the bottom lens, and short smears at the bulb shoulders, where the camera
    caught two moments of the fast pattern in one frame;
  - 3–6 px softness and a thin dark line at the key edge. The edge line *is* drawn, as a 3-px half-intensity rim.
- Float proto: 15.3 mean |RGB| against the still. RTL default frame: 17.8 (16.0 with the axis offset removed).

## Motion in the clip
- Everything scrolls **down**: the wave moves 750 lines per 2.37 s, which is **317 virtual lines/s**. The hourglass
  profile stays put. So lenses swell at the top, pinch off at the waist (the gap opens and closes), and re-form
  below.
- The cycle runs hourglass-with-blue-bulb → lens pair → rainbow top lens → hourglass.
- The whole picture repeats every 2.36 s, colours included: frame-difference minima at 2.36, 4.72 and 7.07 s.
  - The rainbow appears in a lens while its peak W passes about 500: the bottom lens at 0.4–0.8 s, the top lens at
    1.2–1.6 s.
  - The R/G/B tables reproduce this colour cycling as the lens moves through the pages.
- No knob moves in the 11 s.
- The program advances the wave phase per field by the measured rate. K4 = 700 gives 317 lines/s down at 59.94 Hz.
- The proto renders at t − 0.5 / + 0.5 / + 1.0 / + 1.5 s match the m-frames (`cmp_motion.png`).

## What it does
1. **Per line**, the engine computes the NEXT line's values:
   - |u| from the line;
   - the profile P from a ROM, then S = 107 + kW·P;
   - A = (219 + 44(1 − |u|))·gA;
   - the wave phase θ0 + y·inc into a quarter-sine ROM, then W = S + A sin θ;
   - the colour page |y − 520|/35.
2. **Per pixel**:
   - X = x − 960, with an optional Twin fold. Add the camera term to W.
   - Form E = W + 0.203 X, D9 = W − 0.906 |X| and D = W − |X|.
   - Inside (D > 0): R = T1r, G = T1g + T2g − 80, B = T2b. Both tables are indexed by field bin × page, with a 2×2
     ordered dither between neighbouring bins and pages. Pixels with D ≤ 3 are halved (the edge line).
   - Outside: the halo, GLOW[e × scale] coloured (0.87, 1, 1/32), optionally cut into rings.
   - Ice palette swaps R and B.
3. **Output**: RGB → hardware YUV by chalice's matrix (luma pre-scaled 16/13, capped 940), then the shell's two
   [1 2 2 2 2 2 2 2 1]/16 boxes and 13/16 luma. Drawn whites come out at about 777.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Waist | The hourglass profile's depth (kW ×0 .. ×2, photo 512). 0 = a straight chain of equal lenses down the frame; 1023 = a steep vase with huge top/bottom lenses |
| K2 Bulbs | The wave's wavelength (×2.8 .. ×0.35, photo 512). 0 = one long vase; 1023 = about 5 stacked lenses |
| K3 Glow | The halo's width (×0.25 .. ×4, photo 512). 0 = a thin rim; 1023 = yellow haze over the whole background |
| K4 Speed | Bipolar scroll rate (±8 deadband at 512). 700 = the clip (317 lines/s down); 1023 ≈ 2.8× down; 0 ≈ 2.8× up |
| K5 Colour | Slides both colourisers through the lens (±307 px of field, photo 512). Stripes, rainbow rings and the blue ring move. 0 = green lenses with a cyan core; 1023 = black lenses with green rims |
| K6 Camera | How far the picture (or the Osc) pushes the lens edges and colours. 0 .. 31/16 px per luma step; default 384 = 179 px per full luma |
| S7 Mirror | The wave mirrored about the waist: two equal lenses meet in the middle, scrolling outward |
| S8 Palette | Photo / Ice: red and blue swapped, giving a cyan halo, red ring and cyan stripes |
| S9 Twin | Two half-width hourglasses side by side |
| S10 Halo | Glow / Rings: the halo cut into concentric contour rings, which follow K3 |
| S11 Source | Video / Osc |
| P12 Pinch | The wave's amplitude gA, 0.12 .. 2.0. 0 % = a calm glowing vase (just the hourglass, a gentle ripple); 479 = the photo; 100 % = deep lenses with wide black gaps, a big black-cored lens |

## Video
- **Video mode (the default).** The camera's luma, as (Y >> 2) − 16 from a one-line buffer, times K6, is added to
  W before the key and both colourisers.
  - The lens edges bulge round bright parts of the picture, and the rings and stripes bend through it.
  - A black input gives exactly the still's patch: the RTL black-input render equals the integer model.
- **Osc mode.** The shell's drifting 640 × 540 virtual-px triangle lattice feeds the same path, made zero-mean
  (−120), so the lenses wobble ±90 px at the default K6. At the default the bottom lens grows a dark eye and diamond
  flanks: an unmistakable flip.

## Engine
- **Vblank-zone sequencer.** A shared 7-channel glide (1/8 of the gap per field), then exp2-ROM knob curves for K2
  and K3. Three products on one serial shift-add multiplier: inc = 22370 · 2^(0.75(k2 − 512)/256), the glow scale
  252 · 2^((512 − k3)/256), and the speed (k4 − 512 ∓ 8) · 657. Then the field's wave phase, and the per-dither-phase
  table offsets (zc 30–101).
- **Line engine.** Kicked at each g_start (and at zc 1300 for line 0), it finishes the next line in 79 clocks, so it
  fits SD's 858-clock line. It uses shift-add constants and four serial products (kW·P, Ab·gA, y·inc, A·sin).
- **Pixel path, 19 stages.**
  - 2 X; 3 |X|; 4 Twin fold, camera luma; 5 U, camera × gain.
  - 6–8 the field sums; 9 dithered offsets, the inside / edge flags, the halo distance.
  - 10 clamped indices, glow scale partials; 11 ROM addresses.
  - 12–13 EBR + copy; 14 G sum, halo rings; 15 clamp, halo red.
  - 16 mux, edge, palette; 17–19 matrix.
  - Then boxes 20–23, luma 24, gate 25. **C_LAT 24.**
- **Block RAM: 21 EBR.**
  - line buffer 2048 × 8 (4);
  - T1 and T2, 1024 × 16 (8);
  - quarter-sine + profile 512 × 16 (2);
  - glow 512 × 8 (1);
  - exp2 256 × 16 (1);
  - output-box rings 4 × 256 × 16 (4);
  - sync ring 256 × 4 (1).

  The rings carry `no_rw_check`.
- **Contracts.**
  - generated avid;
  - one latency (24) in every mode;
  - virtual 1080-line coordinates;
  - the Y/U/V boxes and 13/16 luma before the gate;
  - the running sums snap to neutral off the avid (resync);
  - colours in the hardware convention (U = Cr);
  - the engine starts per line and per field (no free-running microcode).
- **Verified** with GHDL at 720p60, decimation 1, default knobs:
  - Black-input Video: the RTL equals `imodel.py` (0.40 mean |RGB| once the 12-px output-filter shift is
    aligned).
  - Osc: matches the model's Osc lattice.
  - Two warm-up frames later the RTL equals the model 2 fields on (0.41 mean |RGB|), and the lenses have moved
    down. The motion is right.
  - Video with selfie.jpg: the camera bends the lenses and halo.
- **Bug found by the GHDL render and fixed before the build:** the field multiplier's 20-bit multiplicand
  overflowed while shifting (garbage wave rate and glow scale).

## Status
- **v0.1.0 built 2026-11-04 through the shared queue, router2 (builder default).** NOT flashed.
- Post-route Fmax (seed):
  - HD Analog 90.60 (1); HD HDMI **83.54 (seed 2: seed 1 stalled the router at the 900 s timeout)**;
    HD Dual 92.36 (1);
  - SD Analog 90.83 (1); SD HDMI 77.23 (1); SD Dual 85.89 (1) MHz.
- 5,648–5,661 / 7,680 LC (74 %), 21 / 32 EBR. iceunpack OK ×6; the packed config carries the new labels and
  presets.
- Output: `out/rev_b/ron/heirloom/hourglass.vmprog`.
- Rebuild: `MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh hourglass` (or `./build_heirloom.sh hourglass`).
  HD HDMI needs seed 2. If router2 stalls again, try `NEXTPNR_ROUTER="--router router1"`.

## Deviations from the photo
- **Colour tables.** The interior colours are binned means over the clip, so the still's crisp rings and stripes
  come out softer and slightly pastel.
  - The top-lens stripe pairs read orange/lavender rather than saturated magenta/yellow.
  - The bottom lens's ring order (magenta, violet, dark ring, yellow-green core) is there but blurred.
- **Axis.** It is centred (960); the capture has it at 993.
- **The 23-px slow wobble** (λ 800, T 3.84 s) is not modelled, so the period is a pure 2.37 s.
- **50 Hz modes** scroll 17 % slower: the phase advances per field.
- **Brightness.** The halo peaks at ~650 output luma (the still's brightest glow reads ~810), because of the shell's
  luma cap and 13/16 scale.
- **Capture artefacts.** The still's seam and smears are not drawn. Its whitish haze above the bottom lens tip is
  not drawn either.
- **Resolutions.**
  - 720p shows the same geometry as 1080p.
  - SD shows the centre 4:3 (±720 virtual px). The lenses (±613) fit, but the outer halo is cut at the sides.
  - Dither and edge widths are in output pixels, so SD is slightly coarser.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 384 -> 512 (v0.1.1). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.


## K6 top +25 % and default 100 % (2026-11-15)

Ron (2026-11-15): the camera effect at K6 = 100 % 25 % stronger; K6 default 100 % (initial 1023, v0.1.2).
- **Classification: bend.** K6 adds camera luma (or the Osc lattice) to W, so the lens edges bulge and the rings
  bend round the picture.
- **Change.** The camera gain is ×1.25 at every K6 position: `c_g6 = (s_g6/64 + s_g6/256) / 4` (6 bits, 0 .. 39,
  was 0 .. 31: top ×1.26), in the existing sequencer slot 96. The camera product is widened to 15 bits (239 × 39);
  W + camera still fits 13 bits.
- **Look check** (bear, 720p60 / 4, K6 1023, glide bypassed in scratch copies): `.heirloom_work/rb_hourglass/k6b/k6b_cmp.png`:
  the same picture with the lens regions pushed further; no wrap.
- **Build:** router1; HD Analog s1 95.49, SD Analog s1 94.54, HD HDMI s1 97.01, SD HDMI s1 96.85, HD Dual s1 94.63, SD Dual s3 97.05 MHz; worst HD 94.63 MHz; 5686-5707 / 7680 LC; SD Dual seed 3. vmprog: out/rev_b/ron/heirloom/hourglass.vmprog.

## v0.1.3: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`512 - v` comes out as `v - 512`). The
simulator is correct, so every render showed the intended picture; only the hardware differed.
- **Sites fixed:**
  - line 433 (sequencer slot 53, K3 Glow): `v_d := 512 - k3` -> `to_signed(512, 12) - ...`, the exponent of the glow
    index scale `c_gs = 252 * 2^((512 - k3) / 256)` (and its `z_sh` shift code).
  - line 452 (slot 74, K4 Speed left of the deadband): `-8 - v_d` -> `to_signed(-8, 12) - v_d`, the magnitude of the
    upward scroll step `c_dth`.
- **What changes on hardware:**
  - K3 Glow ran backwards: 0 gave the yellow haze over everything and 1023 the thin rim. Now 0 = a thin rim
    (scale x4) and 1023 = haze over the whole background (x1/4), as designed. The default 512 looks the same.
  - K4 Speed left of centre was broken. Just past the deadband the scroll jumped to ~0.55x the clip speed upward,
    slowed as the knob went further left, stopped at ~405, then jumped to ~8.9x (~2800 lines/s) at 404. Now it
    ramps smoothly from stopped at the deadband to 2.8x the clip speed upward at K4 = 0. The right half (downward)
    and the default are unchanged.
- **Remaps:** none (never flashed).
- **Left as-is:** nothing else listed by the audit.
- **Build:** router1. HD Analog **s2** 97.51 (seed 1 stalled the router at the 900 s timeout under a load of ~45),
  SD Analog s1 101.46, HD HDMI s1 96.14, SD HDMI s1 97.05, HD Dual s1 101.75, SD Dual s1 94.86 MHz (worst HD 96.14
  builder; the installed HD HDMI below is 85.73); 5,695-5,724 / 7,680 LC, 21 / 32 EBR. iceunpack OK x6.
- **HD HDMI skew:** the builder's router1 s1 sat at **-2.74** / data <= -1.89 (negative). Screen hd_hdmi r1 + r2
  s1-100: 168 routed, 166 timing-clean, 48 routes hung. The hangs were router1 frozen on its remaining-arcs count
  and router2 stuck at overused = 2. dupin finds no CARRY I0==I1, and the 3 duplicate-input LUTs are also in the
  v0.1.2 netlist. Only one seed landed in the window. Installed **router2 s63 (+1.56 / <= -0.78, 85.73 MHz)**.
  The spare is router2 s84 (+0.81 / <= -1.47, 90.93 MHz), **below the window** (none other qualified):
  `.heirloom_work/rb_hourglass/skew/hourglass_v013_spare_hd_hdmi_router2_s84.vmprog`. HD Analog r1 s2 (+0.94 /
  <= -0.75) and HD Dual r1 s1 (-1.83 / <= -1.08) kept. Not flashed.
