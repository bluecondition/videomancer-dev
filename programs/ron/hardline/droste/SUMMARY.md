# DROSTE (Hardline, wave 3)

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **Camera eases as Twist rises above the middle** (`droste.vhd`, sequencer states 84 and 97): the K6 gain is multiplied by 1/4 + 3/4 min(1, 2 / P),
  P = the copy ratio's log2, on the shared serial multiplier (13 more states in the blanking). Exactly 1 up to P12 50 %, 0.71 at 75 %, 0.55 at 100 %,
  so the wide arms stay joined and faces still push them. Osc uses the same gain.
- **Print Gallery** is now full Twist (P12 1023) with 18 frames a copy (K3 992): dense lines sweep round one deep spiral.
- **Period's bottom is 3 frames** (`s_k3live`): values under 16 are label numbers only until the knob first reads 16 or more.
- **X and Y leave the centre click without a jump** (`s_kc`, states 33 / 34 and 47 / 48): outside the click its width (14) is taken off. Defaults and
  presets moved by the same 14 counts (540 -> 554, 534 -> 548), same picture. The ends lose 2.7 % of their travel.
- **Top edge** (`s_fl`, `s_seen` in p_src): the first line of a field loads the camera cells, so the last picture's bottom no longer bends the frames at the top.
  Two stills with different bottoms: 44 rows differed, now 1 (the first row reads the cells before they are loaded).
- **Same speed in every format** (1080p30 is the reference and is unchanged): `s_rate` = 4 / 5 / 8 / 10 eighths of the 1080p30 step at 60 / 50 / 30 / 24-25 fields;
  the drift phase `s_dacc` and the Osc drift `s_ot` carry three fraction bits more. 720p60 after 2n fields shows what the old version showed after n (d = 0). Times given for 60 Hz further down are now twice as long.
- Preset Init first (the defaults).
- Old against new, 1080p30, black input: power-up and every preset d = 0.00 except Print Gallery (409, asked for). With a picture only the top edge differs, and the
  camera's bend where P12 is above 50 % (Path of Life, Round Whirl, Six Arms).
- Size 6,925 cells, 15 RAM (HD Analog). Fmax HD Analog 83.7 MHz (seed 44, the TOML's), 84.1 (seed 1). Latency check PASS, 48.
- Build (stock LZX flow on core 1.0.3, seed 44, 8 of 8): MHz HD Analog 83.72, SD Analog 87.03, HD HDMI 78.06, SD HDMI 81.33, HD Dual 83.04, SD Dual 87.24, HD Standalone 79.23, SD Standalone 86.21; HD HDMI HSYNC -1.54 ns.

**v0.1.0 built 2026-11-29, not flashed.** All six configs build on router1, seed 1; HD timing closed (84.9 .. 87.2 MHz); 7,007 .. 7,045 / 7,680 LC (91.2 .. 91.7 %), 15 EBR.

## What it draws

The Droste effect on a target of square frames, full screen, black and white. Art reference: M. C. Escher,
"Print Gallery" (1956), as de Smit and Lenstra untwisted it (2003): a picture that contains a smaller copy
of itself, wound into a spiral so that one turn round the centre lands exactly on the next copy.

    lambda = log2(R / 512 virtual px)      R = max(|dx|, |dy|) (Square: the frames) or r (Round)
    u'     = lambda / P + k theta + drift   P = log2 S (P12), theta in turns, k copies per turn (K4)
    v      = frac(u')                       where a pixel sits inside its copy
    phi    = N psi(v) + camera,  psi = (4^v - 1) / 3      N whole frames per copy (K3)
    ink    = frac(phi) < duty;  Checker: XOR 32 rays

- Each copy is the same picture: N square frames whose spacing grows outward (evenly spaced at S = 4), then
  the next, S-times-smaller copy starts inside it. One turn round the centre advances k copies, so the
  frames are square-cornered spirals that whirl into the centre forever; the corners sit on the diagonals.
- Seamless by construction: u' gains exactly k per turn, N is a whole number and psi(0) = 0, psi(1) = 1 exactly
  in the table, so the copy boundary is a band edge.
- Frames thinner than ~2 px fade to flat grey (the centre, and the outer part of each tiny inner copy).
- Default frame: Square, Frames, N = 6, k = 1, S = 4, the centre a little right of and below the middle,
  zooming in (the frames flow out of the centre, a copy every ~13 s at 60 Hz).
- P12 Twist is the headline: S from 1.41 (0 %: tight, nearly concentric frames in many small copies)
  through 4 (50 %) to 32 (100 %: one huge copy per turn, wide square arms sweeping off the frame).

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | X | the centre, +-1.5 screen widths (1 screen past the edge at the ends), detent +-14 counts. Default 540 (+8 % right) |
| K2 | Y | the centre, +-1.5 screen heights, detent. Default 534 (+6 % down) |
| K3 | Period | N, frames per copy: 3 .. 18, 16 steps (hysteresis 8 counts, both ends reachable, first field latches unconditionally). Default 6 |
| K4 | Arms | k, copies per turn: 1 2 3 4 6 (5 steps, same hysteresis). More arms = more square spirals interleaved. Default 1 |
| K5 | Drift | the endless zoom, bipolar (Hypnos decode): centre +-24 counts = still; up = zoom in (frames flow out of the centre), down = out; 2^-12 .. 2^-4 copy per field, exponential; wraps at exactly one copy. Default 680 (+33 %) |
| K6 | Camera | how far the camera luma bends the frames: 0 .. 3 bands at white. Default 100 % |
| S7 | Glide | On: X, Y, Drift speed, Camera and Twist ease 1/16 of the gap per field (the centre never slower than 1 px a field, landing exactly; the first field after power-up snaps). Off: no easing. Default On |
| S8 | Motif | Frames / Checker (the frames XOR 32 straight rays: a whirling spiral checkerboard). Default Frames |
| S9 | Frame | Square / Round (circles: the frames become a hypnotic Droste log spiral). Default Square |
| S10 | Weight | Bold: equal bands. Fine: white lines 1/6 of the period on black, never under 2 px (1 px at SD). Default Bold |
| S11 | Source | Video / Osc (the shell's drifting triangle lattice at 2 x the camera gain). Default Video |
| P12 | Twist | the copy ratio S = 2^P, P = 1.5 * 4^t - 1: 1.41 / 4 / 32 at 0 / 50 / 100 %. Default 50 % |

Every knob has a +-1-count hold against pot jitter. Every control changes the picture at any setting of the
others (P12 0 % still twists slightly; the Drift dead zone is the only still point).

## Motion

K5 drives one per-field accumulator (Q20, one copy = 2^20), stepped once per field on the guarded vsync
edge and added to u' before frac(), so the zoom wraps at exactly one copy and never jumps. Because the map
is a shear of the log-polar plane, the zoom also turns the spiral: the frames whirl outward. Speed range
2^-12 .. 2^-4 copy per field (capped at 1/16 copy per field: under half a frame per field up to N = 8; at
N = 18 the very top of the knob moves ~1 frame per field and strobes); default 1299 / 2^20 copy per field = a copy every ~13 s at 60 Hz. Glide eases the
speed, never the phase.

## Camera

The camera is never shown. Its luma ((Y >> 2) - 16) is averaged over 8-pixel cells, slewed down the screen
(one pole, 1/16 per line at 1080, 1/8 elsewhere; the state lives in a 256-entry block-RAM cell store), then
across by two one-pole filters (same rates), times K6, and added to the frame phase. Bright areas push the
frames outward along the spiral: at 25 % a gentle swerve (0.75 band at white), at 50 % 1.5 bands, at 100 %
3 bands, where the bear's head and ears read as a bulge in the frame pattern (camera.png). Every edge stays a
smooth curve (no per-line jaggies); the textured bright background posterises into soft blobs at 100 %.
The bend sits ~27 px left of the subject (the field is tapped shallow, not delayed); the slews start from
the line's first cell and hold through blanking, so the right edge has no seam. Osc substitutes the
shell's triangle lattice (512 px periods at 1080, 256 px elsewhere, drifting one step a field) at twice the camera gain: a diamond lattice
the frames fold around.

## Engine

Hypnos v1.1.0 polar chassis by way of hardline/blaze: timing-ID virtual-1080 steps, generated avid (parity
lock), centre glide, the log-domain polar engine, the analytic box-filter AA, the camera source field of
separatrix. No divider, square root or CORDIC per pixel.

- Per field (vblank sequencer, started by the guarded vsync edge, runs only in the vblank zone = no avid for
  1024 clocks, ~85 states): the knob ring; K3 / K4 steps; the drift speed (2^x from the psi table:
  4^v = 3 psi + 1, injected into the pixel path's v register while it is idle) and the accumulator; the
  centre (serial multiplier + glide); P = 0.5 + 4.5 psi(P12) (the same injection); 1 / P (serial divider);
  kP (serial multiplier) for log2|alpha|; log2 P (serial normaliser); the AA constant; the camera gain.
- Per pixel, latency 41 clocks in every mode: S1 .. S15 log2 hi, log2 lo -> log2 r, theta (Hypnos);
  S16 lambda; S17-S18 lambda / P (two Booth products) and k theta + drift; S19 v; S20-S23 psi (interpolated
  256-entry table); S24 N psi; S25 + camera; S20-S26 log2 w = log2 N + log2(2/3) - log2 P + log2|alpha| + 2v
  - log2 R_px, widened near Nyquist (knee at an 8-px period, flat grey at 4 px), quantised to a half octave;
  S26-S32 the box filter; S29-S32 unit B for the rays; S33-S35 |tone - ray| (the Checker XOR); S36-S40 luma
  [1 2 1]/4, 11/16 toward black (white 768), blanking gate. U = V = 512 on every pixel.
- 15 EBR: Hypnos's log and polar tables (8), psi value + slope (2), two delay lines (3), the syncs (1), the
  camera cell store (1).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI pin-skew screen: NO placement in the +1.0..+2.3 ns window was found (NONE router1 s1 hs -0.24 data -1.48); the builder's placement is shipped. See .setwave3_work/skew/droste_rank.txt.
- **Pin-skew re-screen (orchestrator, 2026-11-29, after acceptance).** A wider HD HDMI screen (router1 + router2 seeds 1-100, 186 routes) found in-window placements; installed router1 seed 41 (HSYNC +1.09 ns, data <= -0.84 ns, 89.62 MHz) and repacked the vmprog. Re-run .heirloom_work/skew_tools/install.sh droste router1 41 hd_hdmi after a plain rebuild (it gives the builder's placement again). Screen data: .heirloom_work/rb_droste/skew/ (screen.txt, xrank.txt).

- v0.1.0 (2026-11-29 08:06): router1 (`NEXTPNR_ROUTER="--router router1"`), all six configs on seed 1.
  Post-route Fmax (builder, routed): HD Analog 86.72, HD HDMI 87.19, HD Dual 84.86 MHz (Fmin 74.25);
  SD Analog 86.69, SD HDMI 83.82, SD Dual 84.18 MHz (Fmin 27). 7,007 .. 7,045 / 7,680 LC (91.2 .. 91.7 %),
  15 / 32 EBR. Six bitstreams pass iceunpack; no `emulate_transparency`; dupin.py: no duplicate-input
  cells; scan.py: 0 sites. Latency 41 clocks = `processing_delay_clks`.
- vmprog: `out/rev_b/ron/hardline/droste.vmprog` (built from these sources). After the build the TOML was
  corrected (S9 labels Square / Round, processing_delay_clks 41, preset "Round Whirl"; the bitstreams do not
  read the TOML) and the vmprog was repacked around the same six bitstreams with vmprog_pack.py (--no-sign,
  rev_b); a plain rebuild reproduces it.
- Earlier builds this session (superseded): the first shear build closed at 75.5 .. 76.8 MHz HD (HD Analog
  only on seed 4) at 7,158 .. 7,225 LC; the trims and the p_measure fix brought it to the numbers above.

Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh hardline droste`

Verification (GHDL image tester against the integer model `.hardline_work/rb_droste/imodel.py`; the capture
sits 4 columns right of the model, as on Hypnos / blaze):
- 720p60 decimation 1 (1280 x 720), black input, EVERY control at its power-up default (Glide On, Drift 680
  moving, K3 / K4 at their labels' zones): 0 of 918,720 pixels differ (one field: the centre snapped, one
  step of drift). This frame is rtl_default.png.
- 720p decimation 1, S11 Osc: 0 of 918,720. 720p decimation 1, bear.png as the camera, K6 100 %: 0.
- NTSC 480i decimation 1: both 720 x 243 fields 0 of 173,988; shown at 4:3 it is the same picture (square
  frames, the same scale, a 4:3 window; the centre sits at the same fraction of the SD width) - cmp_ntsc.png.
- 1080i59.94 decimation 2: both 960 x 270 fields 0 of 258,120.
- 640 x 360 (720p decimation 2), Glide Off: Checker + bear; K3 at 0 (N 3) and 1023 (N 18); K4 at 0 (k 1)
  and 1023 (k 6): 0 each.
- Motion (640 x 360, default Drift, Glide Off): captures after 1 and after 5 fields each equal the model
  with exactly that many steps of zoom-in travel (0 px); the zoom-out reading differs by 67,646 px
  (rtl_motion.png).
- Not simulated: 1080p, a glide in motion (the tester's knobs are static), knob changes mid-run, hardware.

## Cut / deviations

- **Conformal map cut for the fit (spec cut order #1).** The de Smit-Lenstra conformal map (theta' = theta -
  kappa L, each copy rotated, right angles kept) was written first (RTL and integer model), but a standalone
  synthesis showed the per-pixel kappa L product cost ~400 LUT and the design ~8,000 LC, so it was cut
  before it was simulated. Droste ships the shear: the square frames
  keep sharp corners on the diagonals and wind into square spirals. Its AA uses the conformal-style width
  |alpha| = sqrt(1 + (kP ln2/2pi)^2) for every angle: exact at the sides' centres; at large Twist x Arms the
  edges near the corners can be up to ~2 px soft (never sharper than 1 px).
- **Hexagon cut (cut order #2);** S9 is Square / Round instead (round = log2 r, free in the engine).
- **The frames inside a copy follow the S = 4 picture at every S** (psi = (4^v - 1)/3): exactly evenly
  spaced at the 50 % default; at small S the copies read more clearly than a true linear layout would, at
  32 the frames crowd toward the inner edge of the huge copy. The exact layout needs a per-pixel v * P
  product, an exp and a per-field seam correction (~450 LC).
- **K3 is stepped** (whole frames per copy): a fractional N leaves a hard seam at the copy boundary once the
  camera bends the phase. Range 3 .. 18 (spec 3 .. 16), 16 steps.
- **Camera 3 bands at 100 %** (spec ~2): 2 bands left the bear hard to read.
- **Glide eases the Drift speed at 1/16 per field** (the shared knob ring), not Hypnos's 1/8.
- **Checker = frames XOR 32 straight rays** (the shear's rays; the conformal version spiralled them). The XOR
  is |tone - ray|: exact wherever either edge is solid, a small triangle at the cell corners.
- **Nyquist knee earlier than Hypnos** (flat grey from a 4-px period instead of 2) so no single-row hard lines
  appear: thincheck finds 0 runs at the default, P12 0 / 100 %, Fine, Checker and N 18 at P12 0 %
  (thincheck.txt). The grey centre is a little larger than Hypnos's.
- **The inherited line-width hysteresis** (p_measure) was the HD Analog critical path at 94 %: its +-2
  thresholds are now registered and the latch lands one clock after avid falls (no visible change).
- **Camera line end**: the first RTL read the store a cell ahead and reset the slews in blanking, which put
  a hard vertical seam ~25 px from the right edge whenever the camera or Osc bent the frames; fixed (read the
  current cell, hold through blanking) before the final build.
- The power-up centre snaps on the first field (the chassis glided in from the 1080 centre; at 720p / SD
  the default picture slid in from the lower right).

## v0.1.1: stock LZX SDK rebuild (2026-12-05)

- Latency 41 -> 44 clocks: 3 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 90.88 / 85.75 / 87.80 / 83.98 MHz (analog / HDMI / dual / standalone), max 6,959 LC. Not yet flashed on the new core.
