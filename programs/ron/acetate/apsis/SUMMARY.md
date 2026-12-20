Apsis v0.1.0 (Acetate, concept round 19) -- built 8/8 (seed 1 on every config, no fallback), timing-closed;
RTL = integer model bit for bit (720p default frame 0 px below the sim's fake vblank, 1080p default frame 0 of
2,073,600 px)

WHAT IT DRAWS
Kepler's second law in coloured film. A sun on each side (420 virtual px right of the centre line and its mirror
image, at mid height) and one to four planets on long ellipses round it, the far ends fixed (860 px for the
outermost .. 340 px for the innermost), true Kepler motion (Kepler's equation solved for every point, every field;
the big orbits slow, period 9 s x (Q / 420)^1.5). Each planet drags a fan of its last positions a fixed time apart,
joined to the sun by thin spokes (the planet's own spoke bold) with a pane of film between neighbours: every pane of
a fan sweeps the same area, so the film's depth rule clamp(5600 / area, 0.10, 0.55) colours a whole fan alike, long
slivers far out, short wide wedges as the planet whips round the sun; older panes fade (0.35 + 0.65 fade). Rim rods
join the positions, a bead marks each planet, a gold bead each sun. Join = Next ties each planet's trail to the next
one in with tie rods and a woven band of film (clamp(9000 / area, 0.10, 0.5), half a colour step further in); the
innermost keeps its fan. The two systems cross in the middle. Light: coloured light on black; Gel: films on warm
paper. Power-up = the concept's hero frame (its state at 1.5 s from t = 31.7 s).

CONTROLS
| Control     | What it does                                                                                | Default        |
|-------------|---------------------------------------------------------------------------------------------|----------------|
| K1 Sweep    | how much of the orbit a fan covers: 0.04 .. 0.5 turn of mean anomaly; glided                | 870 (85 %)     |
| K2 Turn     | the ellipses' own swing round the sun, |rate| x (K2 - 1/2) x 0.22 rad/s, bipolar (centre     | 614 (+20 %)    |
|             | holds them)                                                                                 |                |
| K3 Count    | 1 .. 4 planets (round(1 + 3 K3 / 1023)); 32 positions a side shared: 32 / 16 / 10 / 8       | 685 (3)        |
|             | (SD 24 / 12 / 8 / 6)                                                                        |                |
| K4 Colour   | Dusk / Garden / Ember / Ice / Neon / Prism (6 zones, ends included, label-index decode)     | Dusk           |
| K5 Time     | sign x expo(0.06, 4, |d|) x real speed, d = 2 K5 / 1023 - 1: a crawl at the centre,          | 818 (0.74 x)   |
|             | backwards to the left, 4 x at the ends                                                      |                |
| K6 Camera   | how far the light in the picture (or the Osc sway) turns every orbit (0.30 rad x sw)        | 1023 (100 %)   |
| S7 Glide    | On eases Sweep and Plunge (1/16 a field); Off = no easing                                   | On             |
| S8 Join     | Sun (every planet's fan from the sun) / Next (tie rods and woven bands to the next planet)  | Sun            |
| S9 Blend    | Gel (films filter light on warm paper) / Light (coloured light on black)                    | Light          |
| S10 Edge    | Clean / Leaded (a dark keyline on every pane, rod and bead)                                 | Clean          |
| S11 Source  | Video (the camera turns the orbits) / Osc (a 20-s sway, +-0.30 rad)                         | Video          |
| P12 Plunge  | eccentricity e = 0.86 x P12: circles (even pie slices) .. comets that whip round the sun,   | 512 (50 %)     |
|             | far ends fixed; glided                                                                      |                |

CAMERA
Bouquet's measure: per field the share of the picture's light in the outer half (32 px x 16 line grid, threshold
tracking the median) sets AL = 1.5 rad x K6 x (share - 0.5), clipped to +-0.6 rad, eased 1/8 a field; every
orbit turns 0.75 x AL (the left half mirrored, so the halves turn opposite ways). sw = +-1 (0.30 rad) at a share of
0.77 / 0.23; a one-sided light turns up to 0.45 rad. Black input = no turn. Osc: a 20-s sine, AL +-0.4 rad
(+-0.30 rad), x K6. See camera.png (sw = -1 / 0 / +1).

ENGINE
- Vector engine (apsis_ve.vhd = Bouquet's VE, unchanged hardware; microcode assembled and emulated bit for bit by
  apsis.py): 379 / 400 microcode words, 36 / 48 table words, 56 / 64 scalars. Per field: the vblank pass writes
  the shape table (16 words an element) from the positions solved during the previous picture; then glides, the
  rate, the planets' mean anomalies (four accumulators held as Newton forward differences, so a lane's M is one
  polynomial in its planet index and stays continuous through Count changes), the orientations (W0, Wd), the
  camera, and for every lane two Kepler solves (its own position, and its partner: the next planet in for a tied
  lane, its own previous position for every other lane): Newton from E = M, seven rounds, a corrected mid-cell sine
  table, the ellipse rotated and scaled to the timing's real px. Vblank pass 13.5k clocks at HD (32 lanes), 10.6k
  at SD (24 lanes); the motion and solves (~64k HD / ~50k SD) run during the picture.
- Line engine, film path, output: Bouquet's / Cadence's (8 slots an element: rod P15 -> E, rod E -> B, the bead at
  E, film edges E-P15, E-E', E-B, B-B', E-B'; then the pin, now the gold sun bead at the sun). [1 2 1] smoothing on
  Y, U, V and luma 13/16 (bar conditioning), blanking gate, latency 20 in every mode, own avid with the hsync parity
  vote. Cadence's two line-engine fixes kept (first-line kick, last-cell fold).
- Kepler accuracy (t_kep.py): engine vs float with the engine's own parameters <= 0.64 virtual px at e up to 0.86
  (all M, n 1 .. 4, both Joins, 720p / 1080p / SD); vs the ideal spec <= 1.26 px (e quantised 0.06 %, real-px
  scale 683 / 1024). Float Newton from E = M converges in five rounds at e = 0.86.

RTL CHECKS (GHDL image tester on the final sources; the integer model imodel.py is the reference)
- 720p60 dec 1, black input, TOML defaults (rtl_default.png): 0 px against model field 2 from row 4; rows 0-3 are
  blank in the sim only (its fake 8-line vblank, 10.7k clocks, is shorter than the 13.5k vblank pass; real 720p
  vblank ~49k). Later field (warmup 9): 0 px (model field 9). S8 Next: 0 px. S9 Gel + S10 Leaded: 0 px from row 5
  (row 4's keyline sees the sim's blank row above it).
- 1080p29.97 dec 1 (hd_default.png; 100 % crops sims/hd_crop_centre.png, sims/hd_crop_sun.png): 0 of 2,073,600 px.
- NTSC dec 1 (two stacked 240-line fields = model fields 4 and 5): 0 px from row 8 except 104 px of each sun's gold
  bead (rows 118-124). The bead is the last slot of the line pass (~790 clocks after the kick) and the simulator's
  line is 784 clocks (720 + its fake 64-clock hblank), so its deposits land after the bank swap, on the row below;
  modelling exactly that (ntsc_late.py) gives 0 px in both fields. NTSC's real line is 858 clocks.
- Vector engine testbench (vetb.py, GHDL against the emulator): Sun and Next, 1 and 4 planets, Osc, a Video camera,
  K5 / K2 / P12 / K1 at extremes, 720p / 1080p / NTSC: 0 shape-table mismatches in 9 runs (a and d re-run on the
  final microprogram).
- Two bugs found on the way (model renders against the page stills): a rod flatter than 1:32 took a wrapped
  half-width and drew as its whole nib box (a band across the screen at the sun's row); now |s| by its top 18 bits.
  Cadence and Bouquet share that SL routine. And Next mode's untied lanes first took planet n's position.
- Overflow sweep (wrapchk.py): film sums stay < 960 everywhere except one planet + Sweep 0 + Plunge 100 % in Light
  (up to ~200 cells a frame on the centre line, where a bundle of near-coincident spokes crosses its mirror; those
  cells show the ground). Defaults peak at 462, Next with four planets 661.

STATUS
- Stock LZX build (router1, 8 configs), no [firmware] seed (seed 1), every config on its first attempt:
    HD Analog 84.58 MHz   SD Analog 76.97   HD HDMI 84.04   SD HDMI 84.18
    HD Dual   82.72       SD Dual   83.40   HD Standalone 83.01   SD Standalone 81.37
  (the builder's Fmax is the last post-route "Max frequency" line of each config's route)
  LC 6,737 HD Analog / 6,757 HD HDMI / 6,860 HD Dual / 6,696 HD Standalone (SD Dual 6,960, the most);
  EBR 24 on HD Analog (SD Dual 28). vmprog: out/rev_b/ron/acetate/apsis.vmprog.
  Rebuild: ./build_set.sh acetate apsis
- Fit probe (full synthesis + pack-only, HD Analog): 6,737 LC / 24 EBR on the first probe; no restructure.
- dupin: 0 CARRY I0==I1, 0 duplicate-input LUTs (HD Analog netlist); emulate_transparency 0; scan.py 0 files,
  0 sites; TOML pre-check OK.

CUT / DEVIATIONS (nothing on the never-cut list is missing)
- K = floor(32 / n) positions, K - 1 panes a fan (32 / 16 / 10 / 8 positions): the demo drew K + 1 points, one more
  pane a fan; fade runs over j / (K - 1), so the oldest pane is 0.25 as in the demo.
- SD: 24 positions a side (the spec's default plan): K = 24 / 12 / 8 / 6, the 4:3 crop of the same layout; a fan
  has fewer, wider panes than at HD.
- Time at the default: 0.743 x against the demo's 0.746 x (an interpolated 17-entry table).
- Camera: a one-sided light can turn the orbits up to 0.45 rad (sw 1.5) with Bouquet's measure.
- Rendering: Bouquet's 2-px cells (the outermost 2 px of each row show the ground); exactly level rods draw 4.4 px
  thick (the nib box) instead of 2.6; Leaded keylines are thicker than the demo's; the Gel paper is flat.
- The power-up frame carries the concept's Osc turn at 1.5 s (0.136 rad); with Source = Video and black input it
  eases away in the first ~0.3 s.

ON HARDWARE (what to watch)
- SD: the line pass ends ~790 of NTSC's 858 clocks; the sun's gold bead is its last slot, so a bead drawn a line
  low or ragged at SD would mean the pass runs long on hardware (it cannot be simulated: the tester's line is short).
- The gold sun bead is new in this engine (both edges deposited); watch it at every timing.
- One planet + Sweep 0 + Plunge near 100 % in Light: specks of ground where the spoke bundle crosses the centre.
- HD HDMI pin skew at the builder's seed 1 (one route, tools/hdmi_pin_skew.py): HSYNC -0.49 ns, data -3.01 .. -1.53;
  no seed was swept. A negative reading alone has not predicted lines on the stock core, but if thin coloured lines
  flash across the films on HD HDMI, a [firmware] seed is the first thing to try. The HD HDMI capture windows
  (camera colour) were not screened: Source = Video only measures luma, so a chroma flip would not show.
