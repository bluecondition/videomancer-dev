# Coronet — a hot-pink crown over a bell skirt, a grey four-point star, a yellow diamond and rainbow fishbone on orange

**v0.3.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron 2026-12-15, no per-program review):
the set's standard plus the draft's moves, decided by the BRIEF's bulk rules.
| Was (v0.2.0) | Now (v0.3.0) |
|---|---|
| S10 Palette Photo / Night | **K5 Palette**, 10 steps: Photo / Night / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Motion (LFO-bank depth, default 358) | **K4 Motion**: same law, range and default. Name kept: it is a depth (amplitude of the seven fixed-period LFOs), not a speed, as on steeple / chicane (the draft keeps it too). No Ron note on K4 / K5 in this SUMMARY; the set's "K5 = Motion" was his 12-04 OK |
| K4 Skirt (knob, default 512) | **S10 Skirt Bell / Fingers**: Bell = the knob's default 512 (the photo's bell), Fingers = 1000 (the notches open into long fingers; the old Fingers preset's value). An instant flip: the value goes whole into the held skirt slot (`s_g4`) through the knob-hold rotation. LFO 2 still sways the skirt at both settings. Not a pair: no other knob shares its law; not folded: nothing else sweeps the skirt |
| S11 Source default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits (the lattice lurched every 256 fields) | **9 bits**. Coronet's lattice is not the brief's `shift_left(.., 7)` form: the starts are 2 ot in x (lattice period 1024) and 256 ot in y (period 2^17), so 512 fields are one whole period of both and every field steps by the same 2 / 256 (checked numerically; 11 bits would behave the same). Same drift speed; `s_ot` has no other use |

K1, K2, K3, K6 (Camera, already 100 %), S7, S8, S9 and P12 are unchanged.

- **Palette steps 2..9:** yolk's stage unchanged. `C_KPAL` (512 x 16, 2 EBR) from the `kpal_snippet` pasted unchanged
  into `coronet.py`, emitted with `post13 = False` (no 13/16 luma scale after this point; the luma cap 776 sits
  before it). Coronet's colours are class ROMs, a star-colour ROM, a diamond colouriser and alpha blends, not one
  indexed palette, so the shared steps recolour the finished picture (step & warm (U >= 512) & 1.25 (Y - 64) / 32
  tone band). Stages 16..19 (address, table, fabric copy, select; black off the generated avid) sit between stage 15
  (roll bar, luma cap, gate) and the output box, which now reads the palette stage (box ring, chroma sums, luma
  delay and its blank-history `s_bah` all moved to the palette output).
- **K5 decode** as yolk: `s_k5p` = knob x 10 (shift-add, registered), step = bits 13..10, a new step taken an eighth
  of a step inside it, both ends excepted. Default index 0 (Photo), so no load-time rule is needed. Night and the
  shared-step flag follow the step one clock after the field-start latch (in the blank), so the same field already
  uses them (the ground colour is computed at zone clock 41).
- **Presets:** Night Crown: S10 Night -> **K5 154** (step 1's centre). Seven Points: K5 Motion 500 -> **K4 500**.
  Fingers: K4 Skirt 1000 -> **S10 Fingers** (exact), K5 Motion 600 -> **K4 600**. Tulip: K4 300 -> **Bell**
  (nearest of 512 / 1000; its skirt is now the photo's, a little longer than before). Flat Base: K4 0 -> **Bell**
  (its flat base is gone; it keeps K1 300 / P12 380). Photo and Window set none of these. Flood already sets
  S11 Osc; every other preset now loads on Osc.
- **Latency 16 -> 20** in every mode (`C_LAT` 16 -> 20 for the syncs and the generated avid; `processing_delay_clks` 20).
- **Cost** (standalone synthesis against HEAD): LUT 3,777 -> 3,823 (+46), DFF 3,115 -> 3,265 (+150), CARRY 1,577
  -> 1,599 (+22), RAM 22 -> 24; `emulate_transparency` 0; dupin 0.
- **Build** (stock flow, router1, 8 configs, **`[firmware] seed = 2`**, no fallback seed needed): HD Analog 78.36 /
  HD HDMI 84.33 / HD Dual 80.35 / HD Standalone 81.12 MHz; SD Analog 69.92 / SD HDMI 82.21 / SD Dual 80.92 /
  SD Standalone 79.19 MHz (SD Fmin 27); 6,676-6,922 LC (87-90 %; HD 6,676-6,797), 24 EBR on HD Analog (28 on SD
  Dual). iceunpack OK x8; `program_config.bin` identical to a fresh converter run.
  - Seed 1 (log `builds/coronet_seed1.log`) left HD Dual at 74.12 MHz, 0.13 short: the vblank sequencer's
    result-store enable (`s_zone` -> slot / phase decode -> `c_eD` CEN), 2.3 ns logic + 11.2 ns routing, i.e.
    placement, not depth. Seed 2 routed all four HD configs faster than seed 1, so it is pinned in the TOML.
  - **HD HDMI line-risk reading (seed 2, once, no sweep):** 84.33 MHz | HDMI HSYNC -0.37 ns, data -2.73..-1.02 ns
    (analog side HSYNC +0.71). **Outside the +1.0..+2.3 ns window** (data is fine): watch for lines on HD HDMI.
  - The v0.2.0 hand-installed HD placements (HD HDMI router1 seed 2, HD Analog seed 3, HD Dual seed 5; the install
    lines below) belong to the old netlist and are gone; the reading above overwrote
    `.heirloom_work/rb_coronet/skew/out/hd_hdmi_router1_s2.*`.
  - vmprog `out/rev_b/ron/heirloom/coronet.vmprog` (614,821 bytes); v0.2.0 archived as
    `out/rev_b/ron/_archive/heirloom_2026-12-15/coronet_v0.2.0.vmprog`.

**v0.2.0 (Heirloom photo set 2, program 4; camera rework 2026-12-05): built, timing-closed, NOT flashed.** The
camera now only bends the drawing; the picture itself is never shown (v0.1.0, 2026-12-04, shaded the pink with it).
Redraws
photos/WIN_20220225_23_32_13_Pro.jpg (1600 x 1200, 4:3) as the centre 1440 x 1080 of the 1920 x 1080 canvas
(X = 240 + 0.9 px, Y = 0.9 py). The ground, the crown's outer fins and the star's arms continue into the side
margins. Presets are hand-written placeholders. Design: programs/ron/heirloom/PLAN2.md, section 1.
Working files: .heirloom_work/rb_coronet/.

## Reading of the photo (photo px)
- **Centre.** Crown x 779.5 (symmetric fit, L/R mismatch 7 px); star / diamond 787-790. Compromise x 783,
  axis y 595 (canvas 945, 536).
- **Crown.** Height above the axis:
  - dome flat at 528 out to a = 190, then 683 - 0.0035 a^2 down to the notch (170 at a = 389);
  - steep rise 390 -> 430 (7.3 lines/px);
  - fin 464 - 0.0056 (a - 445)^2, cut at the axis near a = 717.
  A plain wrap of the dome parabola misses the fin by 68 lines, so each segment restarts its own parabola
  (hard sync) and the rise is slew-limited.
- **Skirt.** One comparator: pink where h(a) > T(b), T = min(92 + 5.38 b, 561 - 1.742 b). Wedge rms 7.8 px;
  the teardrops' inner edge within about 6 px. The sides go vertical at |dx| 752.
- **Star.** Grey (89,95,90), concave. Upper tip at b 495; the core reaches further above the axis than below
  (half-heights 83 / 47 at |dx| 400). Fit: soft key on (1 - beta)(sqrt(a/A) + sqrt(b/B)) + beta (a/A + b/B),
  with A 684, B 468 above / 360 below, beta 0.40 (canvas px).
- **Diamond.** Core (192,192,0) |dx| < 88; rim (199,133,60) at 160; olive (139,145,76) at 190; grey by 280.
  Rim 124 above, about 170 below.
- **Fishbone.** A full hue wheel, 60-line period (54 on the canvas), V-shaped. Fills the lower arm to y 1062,
  plus two wing spots and a faint centre column above.
- **Grain.** Pink (235,34,104) with red-orange (225,80,60) blobs 11-13 px x 7-9 lines. Warm share 2 % (dome,
  bottom) to 14-32 % (fins, upper skirt). Below y 900 it turns into a vertical comb, period 11.4 px.
- **Ground.** Orange (253,128,6) with sparse yellow flecks; a yellow-green top bar (rows 0-22) with a
  dark-green glitch block.

## What it does
- Everything is a function of a = |x - xc| and b = |y - yc|.
- **Per field.** A vblank generator fills a 1024-entry table along a:
  - the crown profile h(a): segments, cap 475, 9-line rise slew, window, and a window sink (Fin: the segment the
    window cuts is lowered so it meets the window at the fins' end level; a new point rises in as a round top);
  - the star curve GT(u) = sqrt u + beta (u - sqrt u).
- **Per line.** The skirt threshold T(b), the star and diamond y terms, the fishbone phase, the grain ramp.
- **Per pixel.**
  - Pink = h(a') + push > T(b), with light rims on the steep edges and dark rims elsewhere; a' = (a + q) / 2 is the
    camera-warped fold coordinate (q = 0 with black input).
  - Star alpha from GT(a) + GT(b).
  - Diamond through a colouriser ROM on a/w + b/h.
  - Fishbone bars on (b + 0.7 a) / 54, a hue per bar and per 32-px bead, shown inside the star.
  - Grain: two-octave value noise against a |y| ramp, comb below the seam.
- **Output.** Chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4, luma cap 776, blanking gate.

## Elements
| # | Element | Here | Controls |
|---|---|---|---|
| 1 | Crown (dome + fins) | hard-synced parabola segments under a fold gain; rims | P12 S7 K5 K6 |
| 2 | Skirt (bell + teardrop notches) | tent threshold of b against h(a) | K4 K5 K6 |
| 3 | Star | soft astroid key (sqrt / linear blend) | K1 S9 K5 K6 |
| 4 | Diamond | colouriser on a/w + b/h, olive glow above, orange below | K2 K5 K6 |
| 5 | Fishbone | V bars on b + 0.7 a, hue wheel, gated by the star | K3 K5 K6 |
| 6 | Grain and comb | value noise against a \|y\| ramp; comb below the seam | S8 K5 |
| 7 | Ground and flecks | orange, hashed flecks | S10 K5 |
| 8 | Top bar | roll bar | K5 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Star | Star reach and pinch: 0 % a small soft diamond, 50 % the photo's astroid, 100 % thin arms off-screen |
| K2 | Diamond | Diamond size: 0 % gone, 50 % the photo, 100 % fills the star's body |
| K3 | Fishbone | How far the bars flood: 0 % none, 50 % the photo's V and wing spots, 100 % the whole star interior |
| K4 | Skirt | Skirt length: 0 % a flat base, 50 % the photo's bell, 100 % the notches open into long fingers |
| K5 | Motion | Depth of the 7-LFO bank, default 35 %. 0 = still, with the top bar at the top as in the photo |
| K6 | Camera | Geometry only, gain (K6 + K6^2) / 2, default 100 %. A smooth copy of the picture bends the fold coordinate radially (bright pulls the drawing in, dark pushes it out; it pinches, never folds) and pushes the crown and skirt edges (dark raises them). Peak 14 / 34 / 93 virtual px at 25 / 50 / 100 %. 0 = black-input picture |
| S7 | Points Fin/Petal | Petal: every segment, dome included, a symmetric pointed petal 1.25x as tall, no cap (a tulip) |
| S8 | Grain Split/Comb | Comb everywhere in the pink, plus fleck-yellow comb lines across the orange ground |
| S9 | Star Solid/Window | The star becomes a black window holding a contour map of the camera signal (bands in the diamond core's grey; the Osc lattice in Osc). Fishbone and diamond keep their luma, chroma neutral |
| S10 | Palette Photo/Night | Night: deep-blue ground, cyan crown; star, diamond and fishbone re-inked |
| S11 | Source Video/Osc | Osc: a 512-px triangle lattice drifting per field drives the same bend and push |
| P12 | Crown | Crown fold gain: 0 % one low dome, 50 % the photo's dome and two fins, 100 % a seven-point crown reaching the top. Points rise in at the sides as round tops (Fin) |

Switch strength (pixels changed by more than 8 at the defaults): S7 28.7 %, S8 45.3 %, S9 20.9 %,
S10 99.9 %, S11 26.5 %.

**Presets:** Photo, Seven Points, Tulip, Night Crown, Flat Base, Fingers, Window, Flood.

## Motion
- Parabolic-sine LFOs, phase 0 at power-up (the first frame is the photo).
- Added in the knob domain, clamped. Periods at 59.94 fields/s. Depth = K5 (+-89 counts at 35 %, +-255 at 100 %).

| LFO | Target | Period | At K5 358 | At K5 1023 |
|---|---|---|---|---|
| 0 | Crown fold gain (P12 domain) | 40.5 s | +-44 counts | +-127 counts |
| 1 | Ground hue, fleck density, grain seam, grain drift, fishbone hue | 28.8 s | seam +-44 lines, hue +-5 | seam +-127 lines, hue +-15 |
| 2 | Crown height (up) and skirt (down, K4 domain) | 24.8 s | height +-6 %, skirt +-89 | height +-19 %, skirt +-255 |
| 4 | Star pinch (K1 domain) | 16.8 s | +-89 | +-255 |
| 5 | Diamond pulse (K2 domain) and hue | 13.8 s | +-89 | +-255 |
| 6 | Fishbone travel | 11.0 s | +-0.35 bar | +-1 bar |
| 7 | Roll bar (20 lines) | 10.3 s | +-378 lines about the top | +-1083 lines (whole frame, wraps) |

LFO 3 (skirt sway) is merged into LFO 2 (negated).

## Video
- **Rule.** The camera only moves geometry. No camera value reaches a colour, a luma, a grain threshold or a blend,
  so the picture itself never shows. A black input gives the v0.1.0 black-input frame bit for bit.
- **Signal.** 8-px luma cells ((Y >> 2) - 16) times the K6 gain (K6^2 + 1024 K6) >> 15 (0 / 10 / 24 / 63 of 63), a
  vertical one-pole at 1/16 per line whose rise is held to ys / 4 per line (the push cannot fold the crown), read
  five cells ahead, two horizontal one-poles at 1/16, minus the last field's mean (about 32 px x 16 lines at 1080p;
  roughly centred horizontally, about 16 lines late). One 16-bit state per cell in a 1-EBR line store.
- **Bend.** The fold coordinate a = |x - xc| becomes a' = (a + q) / 2: q follows the signal (held to +-3 gain half
  px) by at most one pixel step a pixel, so every a-driven element (crown profile, skirt, star, diamond, fishbone)
  bends continuously and never folds. Bright contracts towards the centre, dark expands. Grain, comb and glitch
  are not warped.
- **Push.** The crown and skirt edges move by the signal (held to +-1.5 gain lines; dark raises them).
- **K6 on bear.png.** Peak 14 / 34 / 93 virtual px (push 16 / 37 / 95 lines) at 25 / 50 / 100 %; 13.8 / 19.7 /
  26.4 % of pixels change by > 8. Edges step at most 2 px per line at 25 % (720p). At 100 % the left fin takes the
  bear's left ear lobe and the skirt flanks straighten into cheek lines; the right ear and the head top do not
  trace.
- **S9 Window.** A contour map of the signal (bands of |dm|) in the diamond core's grey inside the star.
- **Osc.** Replaces the camera with a triangle lattice at the same gain (26.5 % of pixels change).

## Engine
- **Vblank sequencer.** One serial multiplier (32-clock slots, shared ones'-complement negation, exponent ROM with
  a serial operand shift). Runs the +-1 knob hold (one comparator, the four held knobs rotated through it), about
  30 field products and the next field's LFO bank.
- **Table generator.** 1026 entries x 4 clocks: profile DDA + window sink + star curve.
- **Line sequencer.** Its own serial multiplier (6 products) + hblank table reads.
- **Pixel path.** 15 stages; stage 2 adds the warp tracker's q to |x|. Class and colour ROMs (star colours 256 x 32,
  crown / ground classes). The chroma box delay is in BRAM with a per-line resync.
- **Contracts.**
  - Generated avid (hsync parity kept).
  - One latency (16).
  - Vblank = no avid for 1024 clocks.
  - Guarded vsync edge; field_n unused.
  - Virtual 1080-line coordinates from the timing ID.
- **Size.** Packed 6,840-6,851 LC / 22 EBR (all six configs).

## Status
- **Build.** v0.2.0, router1, 2026-12-05:
  `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh coronet`

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 84.03 | 3 (installed after the build; the builder's seed 1 gave 84.83) |
  | SD Analog | 83.25 | 1 |
  | HD HDMI | 81.49 | 2 (installed after the build; the builder's seed 1 gave 84.13) |
  | SD HDMI | 74.36 | 1 |
  | HD Dual | 88.13 | 5 (installed after the build; the builder's seed 1 gave 81.49) |
  | SD Dual | 83.69 | 1 |

  - 6,840-6,851 / 7,680 LC (89 %; v0.1.0 was 7,038-7,071), 22 / 32 EBR, iceunpack OK x6.
  - out/rev_b/ron/heirloom/coronet.vmprog. scan.py: # 0 files, 0 sites. dupin: 0.
  - SD HDMI is only 0.11 MHz over the 74.25 MHz build target; the SD clock itself is 13.5 MHz.
- **HD placements (orchestrator, after the build).** Screen of 73 HD HDMI routes (56 timing-clean), 14 HD Analog
  and 12 HD Dual: .heirloom_work/rb_coronet/skew/.
  - HD HDMI ships router1 seed 2 (81.49 MHz; encoder HSYNC-to-clock +1.53 ns, data <= -0.79 ns), inside the usual
    +1.0..+2.3 ns window. The builder's seed 1 sat at +0.20 ns. One other placement was in the window (router2
    seed 34, +1.38 ns, 76.65 MHz).
  - HD Analog ships router1 seed 3 (84.03 MHz; HDMI-side HSYNC -1.42 ns, data <= -0.81 ns); seed 1 had only
    -0.38 ns of data margin.
  - HD Dual ships router1 seed 5 (88.13 MHz; HDMI-side HSYNC -1.59 ns, data <= -0.84 ns); seed 1 had -0.45 ns.
  - A plain rebuild gives seed 1 again: re-run `.heirloom_work/skew_tools/install.sh coronet router1 2 hd_hdmi`,
    `... router1 3 hd_analog` and `... router1 5 hd_dual`.
- **Model check.** imodel.py vs GHDL, 0 px differ (720p decimation 1): default with black input; bear.png at K6
  25 / 50 / 100 %; Osc; S7, S8, S9, S10 and P12 100 % with the bear; K5 100 % at +30 s with the bear; NTSC and
  1080i decimation 2 with the bear, both fields.
- **Regression.** Black input (no camera, or an all-black camera at K6 25 % and 100 %) gives the v0.1.0 frame,
  0 px differ at 720p and 1080p: default, S7-S10, P12 0 / 100 %, K5 100 % at 30 s.
- **History.**
  - v0.1.0 (2026-12-04): first build. The camera shaded the pink (a dithered duotone of the picture) and pushed
    the edges; S9 showed the picture's luma inside the star. Its vmprog is kept in .heirloom_work/p4/v010_vmprogs/.
    In its first build a new crown point entered at the window as a full-height needle 1 px wide; the window sink
    fixed it (sliver table in .heirloom_work/rb_coronet/sliver_table.md).
  - v0.2.0 (2026-12-05): camera rework. The picture's tone is gone from every element; the camera bends the fold
    coordinate and pushes the crown and skirt edges. S9 is a contour map of the same signal.
- **Hardware.** Not flashed.

## Deviations and cuts
- **Grain.** Deterministic hashed value noise: blobs of the right size, not a pixel match. The fine octave and the
  photo's dark stipple are dropped. Comb 180 cycles per width (photo 168-186).
- **Fishbone.** Drawn as clean chevron bars with a hue per bead; bolder and tidier than the photo's fine rainbow
  interference.
- **Shape.**
  - Symmetric about a compromise centre; the photo's crown and star centres differ by up to 7 px.
  - Fins after the first are 0.9 as long and 0.81 as tall as the previous one.
  - The dome's curvature is fixed at 0.5625x a fin's, and a petal's at 2.25x.
  - The crown window is 677 + eG / 2.
  - A point entering at the window stays below the axis until the window passes its peak, then rises as a round
    top (Fin only; Petal keeps its wall at the window). At P12 100 % the outermost point is an 82-line bump, not a
    fin cut by the window. The first one or two rows of a new round top can be 10-11 px wide.
  - A sudden P12 jump shows one field with the new point missing (the sink lags one field).
- **Star.** Pinch blends a + b with sqrt a + sqrt b rather than a variable exponent.
- **Camera.** Geometry only (no tone); one signal, gain applied per 8-px cell; no fall limit on the vertical pole.
  The head outline reads only partly (left ear lobe, cheek lines) at 100 %.
- **Controls.**
  - Knob glide is a +-1 hold (no easing).
  - LFO 3 merged into LFO 2.
  - At K5 = 0 the roll bar sits at the top, as in the photo (PLAN2 says hidden).
- **SD.**
  - Shows only the 4:3 photo area, line-doubled fields.
  - Camera smoothing about 2x wider and 4.5x taller (peak displacement the same).
- **720p.** Camera smoothing 1.5x broader (peak displacement the same).
- **Frame rate.** Motion is per field: 5/6 as fast at 50 Hz, about 2.4x slower at 24p / 25p.
- **Colour.** Hues authored in the hardware convention; not yet checked on hardware.
