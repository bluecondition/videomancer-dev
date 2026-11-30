REULEAUX (Vellum)
v0.1.0 built 2026-11-29, not flashed.  Flash out/rev_b/ron/vellum/reuleaux.vmprog.

WHAT IT DRAWS
Franz Reuleaux's kinematic models (1870s, "Kinematics of Machinery") and the Watts square-hole drill: the Reuleaux
triangle, a curve of constant width, turning inside a square while touching all four sides at every moment.
A lattice of square cells fills the screen (about 7 rows at the default Scale). In every cell a Reuleaux triangle
of width w = r s rolls inside the w-square centred on its cell: it turns, and its centroid wanders on the
rounded-square path that keeps all four contacts (exact: the centroid is w (ccx(phi), ccx(phi + 30 deg)) from the
support function; contacts checked to 0.0005 w). Each shape is drawn as a grey film rim with a white interior
(its parallel inset, a second film), on black. Gear (default): alternate cells are mirrored, so neighbours turn
in opposite senses like meshed gears and kiss at the shared walls. Luma only (U = V = 512 on every pixel).
- P12 Width: 0 % = small tops spinning freely with black between (w = 0.55 s); 68 .. 72 % = exactly the cell
  (the drill, a detent; power-up 70 %); 100 % = 1.4 s: every shape sweeps into its neighbours' cells and the
  translucent overlaps weave a lace of curved lenses (rim on rim lighter grey, interior on interior black).
- Grey: tone = triangle(0.6 x sum of shape coverages + 0.4 x sum of interior coverages): rims grey, interiors
  white, overlaps fold into new greys. Ink: black and white, every coverage XORed (anti-aliased triangle).

CONTROLS
K1  X       Lattice pan, +-1.5 cells. Glided. Default centre.
K2  Y       The same, vertically.
K3  Scale   Cell 64 .. 476 virtual px, exponential (default 440 = 151 v-px, about 7 rows). Glided.
K4  Nest    The rim band: 0 = no interior (grey shapes), 100 % = an interior of about 0.9 of the shape (a thin rim).
            Default 420 (interior about half the shape). Glided.
K5  Drift   The turn, bipolar (Hypnos v1.1.0 law): still within 24 counts of the centre, then 2^-12 .. 2^-3 of the
            120-degree cycle per field. Default 670 = 0.19 degree per field (one cycle in about 10 s at 60 Hz).
K6  Camera  The camera swells or shrinks every shape about the field's mean level (default 100 %). See Camera.
S7  Glide   Off: this field's knob values (a +-1-count hold against jitter). On (default): 1/16 of the gap per
            field, never slower than one count, landing exactly; the Drift speed 1/8. The phase is never eased.
S8  Mesh    Gear (checkerboard mirror: neighbours counter-rotate) / Wave (no mirror: everything turns one way and
            alternate rows are point-reflected, i.e. half a cycle apart).
S9  Tone    Grey (films) / Ink (XOR).
S10 Weight  Bold (filled films) / Fine (the outline of every shape and of its interior: a kinematic drawing; line
            about s / 40, never under 2 v-px).
S11 Source  Video / Osc (the shell's drifting triangle lattice through the same camera path).
P12 Width   Headline: w / s 0.55 .. 1.0 (detent 68 .. 72 %) .. 1.4. Glided.

MOTION
One accumulator (Q20 of the 120-degree cycle, the shape's symmetry period: the pose and the centroid path both
repeat every 120 degrees) advanced once per field by the per-field engine at the vblank-zone start ("no avid for
1024 clocks", so serrated vsync cannot step it twice). It wraps modulo exactly one cycle, so the turn never
jumps. Speed: Hypnos's decode (|v| < 24 still; u = |v| - 24, ls = u + u/4 + u/16; mantissa 2^(frac/64) x 2^octave),
2^-12 .. 2^-3 cycle per field: the top is capped one octave below Hypnos (2^-2 = 30 degrees per field strobes a
three-fold shape). Drift below centre turns the other way. In Gear the mirrored cells turn the opposite way; in
Wave all turn one way. Only Drift at centre stops it. Power-up phase 20 degrees (an asymmetric pose).

CAMERA
Luma (or Osc) -> box (64 px at 1080, 32 px at 720p / SD) -> vertical one-pole in a 12-bit line store (about 16 ..
24 virtual lines) -> horizontal one-pole (1/8 per pixel) -> level L (0 .. 255). The field's running mean Lm
(about one field) is latched per field. Every edge distance gets d = clamp((L - Lm) x g, -128 px, reach), with
g = 1.05 cell per full luma swing x K6: brighter than the mean swells every shape (and its interior), darker
shrinks it, until shapes vanish into black. The swell is capped so a shape never reaches past its neighbour cells.
A black input (L = Lm = 0) or K6 0 % is exactly the clean figure. K6 25 %: a gentle swerve of the rims;
50 %: bright areas merge into white, dark areas thin out; 100 %: the subject as a tone map in the mechanism's own
shapes (bear.png: the dark head and shoulders against a bright lace, the lighter muzzle as swollen shapes in the
middle; the ears are only hinted at the default Scale, clearer at smaller Scale). Never shown as a photograph;
every edge stays a clean curve. Osc substitutes the drifting triangle lattice at full swing (big diamonds of
swollen lace and shrunken tops).

ENGINE
- Per field (vblank zone): Hardline flute's / Vellum corolla's microcoded engine (37-bit accumulator, 256 x 32
  register file in block RAM, one adder, serial 18 x 18 multiplier and serial shift; program and emulator in
  reuleaux.py, 910 words). Knob holds and glides, the Drift speed and phase, Scale (2^(i/256) table), the width
  law and 1/r, sin / cos (interpolated quarter sine), the centroid path (interpolated table), the body-frame
  coefficients, the DDA steps (exact integer products), the camera constants. About 4,400 clocks, then line 0.
- Per line: the same engine runs the per-line routine during the current line (about 470 clocks, 12 multiplies):
  the next line's cell-relative y, row parity, and seven row values (the forms' row parts for the own and the
  neighbour row, the row constants G (w^2 - R^2) - G cx^2 - G (y - cy)^2). A loader copies them into the pixel
  path's row registers in the blanking.
- Tables (vblank fills): G i^2 (1024 x 16, two copies), the camera's dilation by level (256 x 16).
- Per pixel (stages 1 .. 15, then 6 of output): beam DDAs (u wrapped into the cell with a one-pixel-ahead wrap
  prediction, c u for three forms) -> neighbour forms c (u - sgn(u) s) -> four cells' P and Q (own, across x,
  across y, diagonal; mirror signs from the parities) -> T = -(P >> 1) - 1 - |Q| -> min(P, T) -> row constant
  less G X^2 (table) -> centroid cross term -> E -> + d and + d - b (rim band) -> coverage (17 levels) -> sums ->
  films -> tone -> luma [1 2 1] / 4 -> 13/16 toward black (white 776) -> blanking gate. No pixel-path multiplier.
- One latency (28) in every mode; generated avid with the shell's parity-locked start; virtual 1080-line
  coordinates (SD shows the centre 4:3 of the canvas).

STATUS
Built 2026-11-29 through the shared queue with router1 (NEXTPNR_ROUTER="--router router1"); every config on seed
1 except HD Dual (seed 1 missed timing, seed 2 passed). Post-route Fmax (the builder's routed figure; HD needs
74.25 MHz, SD 27):
  HD Analog  80.33 MHz  seed 1   6391 LC   23 EBR
  SD Analog  73.99 MHz  seed 1   6398 LC   23 EBR
  HD HDMI    76.54 MHz  seed 1   6394 LC   23 EBR
  SD HDMI    79.79 MHz  seed 1   6392 LC   23 EBR
  HD Dual    75.61 MHz  seed 2   6399 LC   23 EBR
  SD Dual    75.77 MHz  seed 1   6395 LC   23 EBR
LC 6,391 .. 6,399 of 7,680 (83 %); EBR 23 of 32 (microprogram 4, engine tables 4, register file 2, G i^2 tables
2 x 4, camera line store 3, box 1, camera table 1). All six bitstreams pass iceunpack. No emulate_transparency;
dupin: no duplicated carry or LUT inputs. HD margins are thin (HD Dual +1.8 %, HD HDMI +3.1 %).
Rebuild: NEXTPNR_ROUTER="--router router1" ./build_set.sh vellum reuleaux
Model = RTL (GHDL of the built sources against the integer model .vellum_work/rb_reuleaux/imodel.py, which runs
the same microprogram in its emulator): 0 differing pixels on every frame compared:
  720p60 decimation 1 (921,600 px): the power-up defaults with Glide On and Drift 670 moving, black input
  (rtl_default.png, 3 engine runs); Source = Osc (Glide Off, Drift still); bear.png at K6 100 % (Glide Off,
  Drift still; the model fed the tester's own stimulus luma and the RTL's running mean);
  NTSC decimation 1, both fields (720 x 243 each): the defaults (Glide Off, Drift still): the same picture
  (the centre 4:3 of the canvas, 7 rows);
  1080i59.94 decimation 2 (the top-left quarter of the canvas, both fields 960 x 270): the power-up defaults with
  Glide On and Drift 670 moving: field 0 equals the model only at 3 engine runs and field 1 only at 4, so the
  motion advances one step per field at the model's speed and direction (15,980 pixels change between the two
  fields).
No stepped knobs. Not flashed. Hardware doubts: the per-line microcoded routine and its loader are new on
hardware (corolla's engine itself is not flashed either); the camera's left-edge tap carries the previous line's
last value for 3 pixels (a soft 16-px transient of the camera level at the left edge, modelled and harmless).

CUT / DEVIATIONS
- The spec's smaller counter-rotating inner triangle was CUT for fit (spec cut order, first item): the first RTL
  with it estimated about 7,560 LC (two more DDAs with nine 26-bit constants, a fifth form pipeline, its own
  anti-alias scale and camera clamp). K4 Nest now sets each shape's rim band (an inset interior film) as the cut
  order prescribes. Wave mesh kept.
- Wave is a standing alternation, not a travelling ripple: alternate rows are point-reflected (exactly half a
  cycle of phase), all one sense. A true per-cell phase lag needs per-cell coefficient sets in the pixel path
  (about +800 LC).
- Camera target changed from the spec (luma held per cell sets the inner width): at 7 rows a per-cell halftone of
  bear.png was illegible in the prototype; the camera instead dilates every shape per pixel about the field mean
  (gain and slews chosen on bear.png in the integer model).
- Fine / Ink at P12 100 %: where mirrored neighbours' equal-radius arcs cross at a shallow angle near a wall they
  form long thin lenses, occasionally 1 row thick over 24 .. 26 px at 720p; they come and go with the turn.
  The default, P12 0 % and P12 100 % (Grey) have no single-row runs of 24 px or more (thincheck).
- The sim-only NTSC/1080i fake vblank is long enough for the engine; on hardware the engine needs about 5.4k of
  the ~14.5k NTSC vblank clocks.

## Status

- HD HDMI pin-skew screen: NO placement in the +1.0..+2.3 ns window was found (NONE router1 s1 hs +0.20 data -0.36); the builder's placement is shipped. See .setwave3_work/skew/reuleaux_rank.txt.
- **Pin-skew re-screen (orchestrator, 2026-11-29, after acceptance).** A wider HD HDMI screen (router1 + router2 seeds 1-100, 196 routes, 82 timing-clean) still found NO in-window placement. Installed the nearest, router1 seed 78 (HSYNC +0.43 ns, data <= -1.02 ns, 81.15 MHz), which is closer than the builder's +0.20 / -0.36 on both counts, and repacked the vmprog. Re-run .heirloom_work/skew_tools/install.sh reuleaux router1 78 hd_hdmi after a plain rebuild (it gives the builder's placement again). Screen data: .heirloom_work/rb_reuleaux/skew/ (screen.txt, xrank.txt).
