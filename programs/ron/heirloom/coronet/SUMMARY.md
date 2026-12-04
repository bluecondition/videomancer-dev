# Coronet — a hot-pink crown over a bell skirt, a grey four-point star, a yellow diamond and rainbow fishbone on orange

**v0.1.0 (Heirloom photo set 2, program 4, 2026-12-04): built, timing-closed, NOT flashed.** Redraws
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
  - Pink = h(a) + BEND > T(b), with light rims on the steep edges and dark rims elsewhere.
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
| 3 | Star | soft astroid key (sqrt / linear blend) | K1 S9 K5 |
| 4 | Diamond | colouriser on a/w + b/h, olive glow above, orange below | K2 K5 |
| 5 | Fishbone | V bars on b + 0.7 a, hue wheel, gated by the star | K3 K5 |
| 6 | Grain and comb | value noise against a \|y\| ramp; comb below the seam | S8 K6 K5 |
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
| K6 | Camera | Square law, default 100 %. TONE moves the grain threshold inside the crown and skirt; BEND pushes their edges. 0 = black-input picture |
| S7 | Points Fin/Petal | Petal: every segment, dome included, a symmetric pointed petal 1.25x as tall, no cap (a tulip) |
| S8 | Grain Split/Comb | Comb everywhere in the pink, plus fleck-yellow comb lines across the orange ground |
| S9 | Star Solid/Window | The star becomes a monochrome window on the source (sharp luma; the Osc lattice in Osc). Fishbone and diamond keep their luma, chroma neutral |
| S10 | Palette Photo/Night | Night: deep-blue ground, cyan crown; star, diamond and fishbone re-inked |
| S11 | Source Video/Osc | Osc: a 512-px triangle lattice drifting per field, 2x gain |
| P12 | Crown | Crown fold gain: 0 % one low dome, 50 % the photo's dome and two fins, 100 % a seven-point crown reaching the top. Points rise in at the sides as round tops (Fin) |

Switch strength (pixels changed by more than 8 at the defaults): S7 28.7 %, S8 45.3 %, S9 20.1 %,
S10 99.9 %, S11 43.9 %.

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
- **Cells.** 8-px luma cells ((Y >> 2) - 16), times K6^2 / 64, in a 1-EBR line store.
- **TONE (sharp).** 1/2-per-line vertical + 1/4 horizontal one-pole, minus the last field's mean, x 2. It moves
  the grain threshold inside the pink, so the picture shows as a dithered duotone. On bear.png at 100 % the bear's
  ears and head show in the crown; the face sits behind the star and diamond (S9 Window shows it there).
- **BEND (smooth).** 1/32-per-line vertical + one 1/16 horizontal one-pole (about 40 px x 32 lines), added to h(a):
  - It pushes the crown and skirt edges.
  - Peak horizontal push 40 / 42 / 30 virtual px (fin flanks, skirt side); dome top up to 52 virtual lines.
  - The drawn edges step at most 2 px per line.
- **K6 on bear.png.** 25 % changes 40.8 % of pixels (4.7 % by > 8); 50 % 43.7 % (34.8 %); 100 % 46.7 % (44.2 %).
- **S9 Window.** The sharp luma also shows as grey inside the star.
- **Osc.** Replaces the camera with a triangle lattice at 2x gain.

## Engine
- **Vblank sequencer.** One serial multiplier (32-clock slots, shared ones'-complement negation, exponent ROM with
  a serial operand shift). Runs the +-1 knob hold (one comparator, the four held knobs rotated through it), about
  30 field products and the next field's LFO bank.
- **Table generator.** 1026 entries x 4 clocks: profile DDA + window sink + star curve.
- **Line sequencer.** Its own serial multiplier (6 products) + hblank table reads.
- **Pixel path.** 15 stages. Class and colour ROMs (star colours 256 x 32, crown / ground classes). The chroma box
  delay is in BRAM with a per-line resync.
- **Contracts.**
  - Generated avid (hsync parity kept).
  - One latency (16).
  - Vblank = no avid for 1024 clocks.
  - Guarded vsync edge; field_n unused.
  - Virtual 1080-line coordinates from the timing ID.
- **Size.** Standalone: 3,725 LUT / 3,186 FF / 1,720 CARRY / 23 EBR.

## Status
- **Build.** router1, 2026-12-04:
  `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh coronet`

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 83.02 | 1 |
  | SD Analog | 85.30 | 1 |
  | HD HDMI | 80.73 | 5 (installed after the build; the builder's seed 1 gave 78.55) |
  | SD HDMI | 75.86 | 1 |
  | HD Dual | 88.35 | 1 |
  | SD Dual | 84.03 | 1 |

  - 7,038-7,071 / 7,680 LC (92 %), 23 / 32 EBR, iceunpack OK x6.
  - out/rev_b/ron/heirloom/coronet.vmprog. scan.py: # 0 files, 0 sites. dupin: 0.
  - This design is near the placement limit: the first build (7,130 LC) failed placement legalisation on SD Dual
    seed 1, and the builder does not retry seeds after that failure. If a config fails that way again, rebuild
    it alone at SEED=2 (exact make and repack lines in .heirloom_work/rb_coronet/notes.md, section 9).
- **HD HDMI placement (orchestrator, after the build).** The shipped HD HDMI bitstream is router1 seed 5
  (80.73 MHz; encoder HSYNC-to-clock +2.02 ns, data <= -0.97 ns), inside the usual +1.0..+2.3 ns window, installed
  with `.heirloom_work/skew_tools/install.sh coronet router1 5 hd_hdmi`. The builder's own placement (seed 1,
  78.55 MHz) sat at -1.05 ns. A plain rebuild gives seed 1 again: re-run the install line. Two of 75 routed
  placements were in the window (the other: router1 seed 39, +1.23 ns, 80.91 MHz); screen data:
  .heirloom_work/rb_coronet/skew/.
- **Model check.** imodel.py vs GHDL, 0 px differ:
  - 720p decimation 1: default, P12 0 / 100 %, motion +10 / +30 s, Osc, bear.png K6 25 / 50 / 100 %.
  - Decimation 2: S7, S8, S9, S10.
  - After the window-sink fix: P12 548 + K5 100 % +10 s, 0 px; the default frame is unchanged in the model.
- **Review rework.** In the first build a new crown point entered at the window as a full-height needle 1 px wide
  (at the default Motion and on a P12 sweep). The window sink fixes it: sliver table in
  .heirloom_work/rb_coronet/sliver_table.md.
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
- **Camera.** One horizontal BEND pole; gain applied per 8-px cell. K6 25 % is faint.
- **Controls.**
  - Knob glide is a +-1 hold (no easing).
  - LFO 3 merged into LFO 2.
  - At K5 = 0 the roll bar sits at the top, as in the photo (PLAN2 says hidden).
- **SD.**
  - Shows only the 4:3 photo area, line-doubled fields.
  - Camera TONE / BEND about 2x wider and 4.5x taller.
- **720p.** Camera TONE / BEND 1.5x broader.
- **Frame rate.** Motion is per field: 5/6 as fast at 50 Hz, about 2.4x slower at 24p / 25p.
- **Colour.** Hues authored in the hardware convention; not yet checked on hardware.
