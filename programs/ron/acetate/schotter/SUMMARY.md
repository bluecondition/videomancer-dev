Schotter v0.1.1 (Acetate, concept round 23) -- built 8/8 at seed 1, timing-closed; RTL = integer model bit for bit
(720p default frame: 0 of 921,600 pixels differ). ONE LANE A PANE (30 panes a side at the default).
v0.1.1 (same day): the camera is RELATIVE to the wall's mean light -- brighter panes loosen, darker ones tighten -- so
a camera at the default K6 100 % no longer loosens the whole wall (v0.1.0 did: the signature, P12's travel and Tint
all washed out). Microprogram only; the fabric, the black-input picture and the build's placement are unchanged.

WHAT IT DRAWS
Georg Nees's plotter drawing Schotter (1968) in coloured film. A wall of square panes, mirrored left and right,
each row its own film colour (Dusk: gold at the top through orange, red and pink to violet and blue). The top rows
sit in perfect order. Lower down, each pane is more turned and knocked out of place than the last. Where loose
panes pile up the colour deepens (Gel: densities add). The P12 slider is how far the disorder has reached: 0 = a
clean colour chart, 50 % = the page's still (tidy top, tumbled bottom), 100 % = every pane loose. Loose panes rock
slowly about a fixed rest (each its own three periods, 6 .. 14 s at K5's default); tidy panes never move. Thin dark
keylines on every pane edge (Leaded). Default Size is the spec's 192 px: ten across, six rows (the top and bottom
rows overhang by 36 px). The page's hero still (r23_schotter_5) used 240 px panes: that is Size Medium here.
How: Soliton's film engine with a new microprogram. Each lane is one whole pane: its four corners go into the
lane's shape words E, B, B', E', and Bouquet's diagonal slot E-B' becomes the fourth side E'-B' (one sequencer
constant). Rods, beads and spine are zero.

CONTROLS
| Control      | What it does                                                                                | Default        |
|--------------|---------------------------------------------------------------------------------------------|----------------|
| K1 Size      | Huge 480 px (4 x 3) / Large 320 (6 x 4) / Medium 240 (8 x 5) / Small 192 (10 x 6), stepped, | Small          |
|              | redrawn at once (label-index decode at load, 8-count hysteresis, ends exempt)                |                |
| K2 Turn      | the loose panes' turn, 0 .. 100 deg (glided)                                                 | 532 (52 deg)   |
| K3 Scatter   | the loose panes' slide, 0 .. 1.0 pitch (glided)                                              | 512 (0.5)      |
| K4 Colour    | the film set: Dusk / Garden / Ember / Ice / Neon / Prism                                     | Dusk           |
| K5 Speed     | the rocking's rate, 0.25 .. 4 x (expo, 17-entry table)                                       | 512 (1 x)      |
| K6 Camera    | how far each pane's light against the wall's mean loosens (brighter) or tightens (darker) it | 1023 (100 %)   |
|              | (Video), or the Osc wave does                                                                |                |
| S7 Tint      | On: a pane's film colour moves along the set by that relative light, either way from its row | Off            |
|              | colour (k x lc x the set's length, clamped to the set's ends)                                |                |
| S8 From      | End (tidy at the top, loose at the bottom) / Middle (loose at the centre, tidy at the rim)   | End            |
| S9 Blend     | Gel (film on paper) / Light (light on black)                                                 | Gel            |
| S10 Edge     | Clean / Leaded (keylines)                                                                    | Leaded         |
| S11 Source   | Video (the camera, pane by pane) / Osc (a slow diagonal wave that loosens and tightens, 16 s)| Video          |
| P12 DISORDER | how far the disorder has reached: 0 = clean grid whatever the camera says, 100 % = all loose  | 512 (the still)|
|              | (glided 1/8 a field)                                                                         |                |
Presets: Init, Tidy (P12 0), Rubble (P12 100 %), From Middle, Big Panes, Light Ice (Light), Tint, Neon Wave (Light,
Clean, Osc). Unchanged in v0.1.1 (Tint still needs a camera: with black input lc = 0 and the colours are the rows').

CAMERA (new fabric, p_cams in schotter.vhd)
A sparse sampler sums luma (Y >> 4) into one word pair per pane (sum, count) in one block RAM (128 x 16: two banks by
field). Samples sit on a grid mirror-symmetric about the centre (HD |x| = 16 + 32 n px on lines 8 + 16 n; SD 8 + 16 n
px on lines 4 + 8 n), so a pane and its mirror twin share one sum. The engine writes the grid (pitch in px, row edges,
cols, rows) in the vblank and reads the other bank word by word during its picture-time run. light = (Y - 64) / 876,
eased 1/4 a field. Soliton's single AL measure is removed.
v0.1.1: the engine averages the eased lights of the panes in use (light / 8 summed round the 32 lanes by 31
rotate-adds, x 1 / panes from a 4-entry table: 1/6, 1/12, 1/20, 1/30; the same field, no lag) and uses
lc = light - mean (signed): u = clamp(v + 2 k lc, 0, 1), so t gets GAIN x k x lc with GAIN = 4 (the coordinator
suggested 2; at 2 the bear and the daylight scene gave walls hardly different from the black one, at 4 the dark
bear's body is a tidy block at the bottom centre with tumbled bright sides, and the scene's two dark figures make
tidy columns, while the wall still runs tidy to tumbled). Tint: the film position + 11 k lc (the set's length),
clamped. Osc: light = 0.25 (1 + sin), the same subtraction (p-p 2.0 on t's scale, v0.1.0's one-sided wave 1.0).
A black or flat picture gives lc = 0 everywhere: exactly the designed wall (the black-input RTL frame is v0.1.0's,
0 px). With ten by six panes it reads as texture, not a likeness (the page said so).

ENGINE
- Vector engine (schotter_ve.vhd = Soliton's, renamed, unchanged; microcode assembled and emulated bit for bit by
  schotter.py, the build hook): 325 code words of 400, 60 scalars of 64, 19 table words (RATE, PIT, COLS, ROWS,
  ROWK, RCP). Per field: glides of K2, K3, P12; size tables; Turn / Scatter / sag scales; then per pane: its row and
  column, light (camera words or Osc), the wall's mean and lc, film position (row, + Tint), the looseness, a hashed
  rest pose (R1 .. R3, three periods, three phases, seed 11), three sways, the turn, the centre, cos / sin, four
  corners and slopes (divide + float), the film weights (zero past the wall). Geometry pass ~4.1 k clocks; whole
  field ~42.5 k (Video, 60 Hz; NTSC's field is 225 k).
- Line engine (schotter.vhd): windows of four 4-clock slots (slots 4 .. 7), 32 x 16 = 512 clocks a row + drain;
  lane 31 first, then 0 .. 30; Polage's first-line fix. The keyer's film hash is 8 bits (R ^ rotl(G,3) ^ rotl(B,6));
  a keyline goes in the next cell only when part of the edge lands there.
- Pixel path: Soliton's Gel / Light tables, matrix, keyer, [1 2 1] Y/U/V smoothing, luma 13/16, blanking gate,
  latency 20 in every mode, own parity-locked avid.

RTL CHECKS, v0.1.1 (final sources; whole frames)
- 720p60 black input, TOML defaults: 0 px against v0.1.0's RTL frame (rtl_default.png unchanged) and 0 px against
  the new model.
- S11 Video with bear.png (720p60, 6 warm-up frames, live camera sums, lc non-zero): 0 px against the new model.
- S11 Osc (720p60, 3 warm-up frames): 0 px.
- vetb.py (RTL VE against the emulator, random camera words): 0 shape-table mismatches, equal OUT words, in the same
  4 runs as below.
- Fit probe (pack-only, HD Analog): 6,866 LC, 25 EBR (unchanged: microcode only); emulate_transparency 0; dupin 0.
- The paths of the other v0.1.0 sims below are untouched (black input there: lc = 0, identical by construction).

RTL CHECKS, v0.1.0 (GHDL image tester; the integer model imodel.py is the reference; whole frames)
- 720p60 decimation 1, black input, TOML defaults (rtl_default.png): 0 of 921,600 px differ.
- 720p60, 5 fields later (motion): 0 px. S8 Middle + P12 640: 0 px. S9 Light + S10 Clean + Ice: 0 px.
- 1080p29.97 decimation 1 (hd_default.png; 100 % crops hd_crop_centre.png, hd_crop_outer.png): 0 px.
- NTSC decimation 1: both fields 0 px (the model's fields 4 and 5).
- S11 Video with bear.png (720p60, 6 warm-up frames, so the camera sums are live): 0 px, before and after the timing
  fix below (the sampler, its grid and the engine's camera reads are bit-exact with the model).
- Per-field engine (vetb.py, RTL VE against the emulator): 0 shape-table mismatches and equal OUT words in 4 runs
  (defaults; Osc + Middle + Light + Ice + Huge + K2 / K3 / P12 max; NTSC + Tint + Large + K5 max + K6 600 + Prism;
  1080p24 + Tint + Medium + K5 0 + P12 0, camera words from a seeded table).

STATUS
- v0.1.1 stock build (seed 1 on every config, no fallback; the same Fmax as v0.1.0 to the hundredth on every config:
  the change is block-RAM contents only, so placement and routing came out the same):
    HD Analog 83.89 MHz   SD Analog 81.86   HD HDMI 82.67   SD HDMI 82.15
    HD Dual   78.47       SD Dual   83.02   HD Standalone 80.80   SD Standalone 78.35
  HD Analog 6,866 LC / 25 EBR; SD Dual 7,080 LC / 29 EBR. iceunpack OK on all 8.
  vmprog: out/rev_b/ron/acetate/schotter.vmprog (v0.1.0's kept at .acetate_work/rb_schotter/v010/).
  HD HDMI HSYNC +0.81 ns, data -1.99 .. -0.60 (a fresh hd_hdmi netlist, 6,860 LC, rerouted on seed 1: 82.67 MHz as
  in the build; the same reading as v0.1.0).
- v0.1.0 history follows.
- Fit probe before any image sim (pack-only, HD Analog): 6,864 LC, 25 EBR (gate 7,150 / 26). No restructure, no cut.
- Block RAM (25 on HD Analog): Soliton's 24 (cell buffer 8, shape table 4, microcode + scalars 4, VE register file
  3, CRAM 2, Gel / Light tables 2, keyer line 1) + the camera RAM 1.
- First stock build (seed 1): 7 configs passed, HD Standalone missed at 69.52 MHz. The path was in the new sampler,
  not the engine: avid fall -> c_line + 1 = c_nb -> the row registers' enable (4.24 ns logic / 10.15 ns routing).
  Fix: the avid fall and the two row tests registered a clock ahead (the registers they read change only once a
  line, so the logic is the same; the Video sim still 0 px). Rebuilt, seed 1, no fallback:
    HD Analog 83.89 MHz   SD Analog 81.86   HD HDMI 82.67   SD HDMI 82.15
    HD Dual   78.47       SD Dual   83.02   HD Standalone 80.80   SD Standalone 78.35
  LC 6,866 HD Analog / 6,860 HD HDMI / 6,971 HD Dual / 6,905 HD Standalone; SD Dual 7,080 LC / 29 EBR (the most).
  vmprog: out/rev_b/ron/acetate/schotter.vmprog. iceunpack OK on all 8. No [firmware] seed line.
  HD HDMI pin skew (the same netlist rerouted on seed 1, 82.67 MHz as in the build; tools/hdmi_pin_skew.py): HSYNC
  +0.81 ns, data -1.99 .. -0.60 (Polage shipped at +0.70, Armature +0.62).
  Rebuild: ./build_set.sh acetate schotter
- dupin 0 duplicate-input cells; emulate_transparency 0; scan.py 0 files, 0 sites; TOML pre-check OK (12 parameters,
  8 presets).

CUT / DEVIATIONS
- Looseness: t = clamp(2u + 3s - 2) with u = clamp(v + 0.75 k light) instead of the spec's clamp(u + 2s - 1) with
  1.5 k light. Same ends (P12 0 = clean grid, 100 % = all loose) and the same camera reach, but at 50 % the top rows
  stay tidy and the tumble accelerates down the wall; the spec's form left the middle rows half loose.
- One sway band (6 .. 14 s) for all three sways (each pane still draws its three periods separately): saves scalars.
- Keyer hash widened to 8 bits (the 4-bit hash gave Dusk's first two rows no line between them).
- Nothing from the spec's cut order was needed; Tint and the per-pane camera are in.
- v0.1.1 (the coordinator's fix to the spec): the camera, Tint and the Osc wave act on lc = light - the wall's mean,
  both ways. The camera gain is 4 on t's scale, not the 2 suggested (2 was too weak to see on ordinary pictures);
  Tint moves 11 k lc positions (the set's length); the Osc wave's light is 0.25 (1 + sin) (was 0.33: with the gain
  of 4 and the subtraction its swing on t's scale is 2.0, v0.1.0's was 1.0 one-sided). u is now clamped at 0 too.
  No control, default, label or preset changed.

SD / 720p
Same picture from virtual 1080-line coordinates. 720p is identical. SD shows the 4:3 middle of the wall (7.5 panes
across instead of 10 at the default, as the page said); the SD camera grid is 8 px / 4 lines.

ON HARDWARE (what to watch)
- Camera (v0.1.1): the wall keeps its tidy-to-tumbled look on ordinary pictures; brighter areas loosen and darker
  ones tighten. A high-contrast picture (a bright window in a dark room) can still override the gradient locally at
  K6 100 %: a big dark area makes a fully tidy block even at the bottom (the bear's body in camera.png), a big
  bright one loosens the top rows. A flat or low-contrast picture shows little: that is by design (lc ~ 0).
- The wall's mean follows the picture with the panes' own 1/4-a-field ease; a sudden cut can loosen and tighten
  the wall for a few fields while it settles.
- Look: the 13/16 luma makes the paper greyer than the page's cream; S9 Light is a dark, dull look next to Gel.
- Keylines: horizontal joints 1 px, vertical 2 px, the centre-line joint about twice that (both halves' edges meet);
  near-vertical tilted edges step in 2-px stairs (the cells are 2 px wide).
- The panes rock slowly by design; if it reads as jitter on HDMI, K5 low is the cure.
