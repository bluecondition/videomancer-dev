CAIRO (Straightedge)

v1.1.0, 2026-12-31 (approved changes of the program review)
- TILES KEEP THEIR GREY (cairo.vhd: hl_ram, p_hlram, g_we / g_wa / g_mi, v_h in p_src). The writer keeps its own copy of the last field's
  levels (one bank, 2048 x 4 bits) and leaves a block's level alone until its average lies more than 48 / 256 of a step outside it.
  Still scene with grain (cmp source "noisy"): 0 tiles change in six frames in Grey and in Ink (before: 10 to 25 a frame in Grey). The field
  mean adds up the held levels, so it stands still too. After a cut the level is the plain one or, close to a border, the neighbour.
  no_rw_check on hl_ram is safe: the read address is the column about to end, the write goes to the column that ended four clocks before
  (as st_ram).
- S8 TWO SHOWS AT ANY CAMERA (s10_neg, tone table entries 16 .. 31). The dark family reads the table's negative half: the highest tone less the
  normal one. So the picture is turned about its own mean: where one family goes light the other goes dark and they swap at every
  outline; in Ink every place has one black and one white family. Turning the level itself (15 - level, tried first) turned about the
  middle grey: a picture darker than that made the dark family white nearly everywhere and the weave was lost. Two at Camera 0 is
  unchanged (d 0.00), Four is unchanged. Of the presets only Basketweave uses Two.
- PAN: two cells = one repeat over the knob (MAC slots 34 and 42 idle, the offset 65536 in place of 98304; before: three cells). Both ends of
  X and Y are the same picture. The centre and all presets stay.
- SHORT WAY: X, Y and Rotate glide on the difference modulo one turn (shared glide, step 2).
- SAME SPEED IN EVERY FORMAT (1080p30 is the reference, bit for bit): the drift step is z_spd x 4 or 5 (z_spe, zone clock 45), doubled for 30 and
  24 / 25 frames (clock 46); the breathing follows the same phase. The Osc counter s_ot counts eighths (14 bits).
- Preset MOSAIC: K3 at 0 (the smallest tiles), K4 at 0 degrees. Preset INIT first (the defaults).
- CHECKS (GHDL, new against the published source): black input, 1080p30, by preset name: power-up, Basketweave, Argyle, Woodcut and Lattice
  differ by 0. X and Y at 0 and at 1023 give the same picture but for one knob count. Rotate and X from 1015 to 8 go the short way.
  60 fields at 720p60 = 30 frames at the published rate: the same picture (0.00). Pictures seen at 1080p, 720p and 480i.
- LEFT AT 480i: on a still picture a few tiles on strong edges still change between the two fields (their block averages differ by more
  than the hold; "street", Ink + Two: about 5 tiles, published about 8). A wider hold would calm them and make fades coarser.
- SIZE AND SPEED (HD Analog): 6,936 cells, 15 RAM, 85.93 MHz on seed 8 (the TOML's), 78.43 on seed 1. Latency 28 = processing_delay_clks.

v0.1.0 built 2026-11-29, not flashed.

WHAT IT DRAWS
The Cairo pentagonal tiling (the paving of Cairo's streets, the dual of the snub square tiling) and its continuous
family of type-4 pentagons (two right angles), after Escher's pentagon studies. A square grid of pitch P, turned by
the Rotate angle; every square holds a segment of length s P through its centre (along one axis in even squares,
the other in odd ones) whose ends join the square's corners. Each pentagon is one half-square trapezoid plus the
neighbouring square's triangle; the two pentagons sharing a segment form an elongated hexagon, and the hexagons run
in two perpendicular families like a woven basket. Every s from 0 to 1 tiles the plane exactly: s = 0 squares turned
45 degrees, s = (sqrt 7 - 1) / 3 the equilateral Cairo tiling (the default), s = 1 the rectangle basketweave.
Luma only (U = V = 512). Grey (default): four flat greys, one per pentagon orientation (white, light, mid, dark),
crisp black seams with mitred, exact joints; every edge a straight line, anti-aliased over one pixel.
- Two: the hexagon families in two greys (light / dark): the basket weave reads.
- Ink: white pentagons solid, black pentagons drawn as white outlines (pure black and white).
- Fine: each pentagon's outline (P / 16 wide, at least 3 virtual px) in its grey, a line drawing.

CONTROLS
K1  X        Pan along the paving's own u axis, +-1 cell (both ends the same picture). Glided. Default centre.
K2  Y        The same along v.
K3  Scale    Grid pitch 64 .. 724 virtual px, exponential (default 250 = 24 %: P = 116 px, about 300 pentagons).
K4  Rotate   The paving's angle, a full turn, -180 .. 180 deg (default 546: +12 deg). Glided.
K5  Drift    Bipolar speed (Hypnos law), still within 24 counts of the centre. The paving slides along its diagonal
             and every pentagon's shape breathes. Default 680.
K6  Camera   How strongly the picture steps each pentagon's tone. Default 100 %; 0 % = the clean figure.
S7  Glide    Off: the knobs act this field (a +-1-count hold). On (default): 1/16 of the gap per field on K1 K2 K3 K4
             K6 P12 (Drift speed 1/8), landing exactly.
S8  Colour   Four (a grey per orientation) / Two (the hexagon families in two greys).
S9  Tone     Grey (flat grey steps) / Ink (white pentagons solid, black ones outlined in white).
S10 Weight   Bold (filled pentagons, thin black seams) / Fine (each pentagon's outline in its grey; Ink: only the
             white pentagons' outlines).
S11 Source   Video / Osc (the shell's drifting triangle lattice at twice the camera level).
P12 Form     Headline: the shape s. 0 % squares turned 45 degrees (an argyle of four greys), 50 % the equilateral
             Cairo tiling (a detent of +-16 counts), 100 % the rectangle basketweave. Every value between is a gap-free
             pentagon paving. Glided.

MOTION
One Drift accumulator (20 bits = exactly one period of the paving), stepped once per field in the vblank zone by a
signed speed from K5: zero within 24 counts of the centre, then exponential 2^-11 .. 2^-3 period per 1080p30 frame (capped
one octave below Hypnos's 2^-2, a choice: a quarter period per field would read as strobing on a periodic
paving; at the top the paving moves 1/8 period, about
20 virtual px, per field). The paving slides along its (1, 1) lattice diagonal (up and to the left on screen for Drift right of
centre, at the default Rotate) and wraps at exactly one period (a translation that maps the colouring onto
itself), so it never jumps. From the same phase the shape breathes as a
triangle wave, +-1/16 of s about the Form setting, one breath per period. Default 680: one period every 13.8 s in every format since v1.1.0,
about 12 virtual px a second. Nothing stops it but Drift at the centre.

CAMERA
Luma (or Osc) -> 16-sample box -> a vertical one-pole per 32-vpx block column (1/4 per line; 1/2 at SD) -> a
4-bit level per 32 x 32 virtual-px block (64 x 32 grid, two banks swapped once per field at the zone start; the
bank being read is never the one being written) plus the sum of the centre 32 x 32 blocks (the field mean).
Each pentagon reads ONE block: the one under its anchor, the midpoint of its trapezoid's grid edge, which both
parts of the pentagon compute exactly (the beam tracks each square's centre on the canvas by integer cell steps).
So a pentagon is one flat tone; every edge stays straight and no new edges appear.
Tone T (16 steps) = round((1 - a) B[orientation] + a clamp(7.5 + 2.4 (L - mean), 0, 15)), a = 0.84 K6 min(1,
mean / 4): the orientation greys give way to a contrast-stretched luma only when there is a picture, so a black
(or K6 = 0) input is exactly the clean figure. 25 %: a visible lean of the greys; 50 %: the subject's dark masses
read; 100 %: bear.png is recognisable as a mosaic of Cairo pentagons (the ears, the dark nose and snout, the dark body;
clearer at a smaller Scale). Ink thresholds the same T (black pentagons outlined), Fine shows it as the outlines' greys.
Osc: the shell's 2-D triangle lattice (640 x 540 virtual px, drifting) at twice the camera level: broad light and
dark diamonds of pentagons.

ENGINE
- Per field (vblank zone, "no avid for 1024 clocks", 2,230 zone clocks; well inside the real NTSC vblank): holds and
  glides, the Drift speed and accumulator, then ONE serial MAC (24-bit operand x 22-bit multiplier, 42-bit
  accumulator that can add, subtract or chain) runs 90 slots, decoded by a slot counter from a small table:
  sin / cos of the folded angle (a 257-point table, interpolated), the pixel and line steps (Q12), their w = 1 - s
  pre-scaled copies, the wrap steps and lead offsets, the half pitch vectors, pixel 0 / line 0's lattice coordinate
  (pan and drift turned by the quadrant) reduced into its cell by 64 sign-tested steps, its screen centre, the
  camera mix, the four base tones and the 16-entry tone table.
- The angle is folded to 0 .. 90 degrees so every sign is fixed; the quadrant turns the pan vector, flips the
  parity and rotates the tone labels.
- Per line: a line engine with one shared adder runs 14 two-clock operations (28 clocks): u, v, w u, w v step a
  line, the wrap tests, the wraps (one cell back, the screen centre on by one cell).
- Per pixel (18 stages + 7 of output): lead-and-wrap accumulators Fu, Fv (their signs flag the next pixel's cell
  crossing), w u, w v, the square's centre, the parity -> (u, v) Q4 -> fold and axis swap -> D, E, the segment
  distance -> owner label and anchor side; the centre waits in a block-RAM ring -> inset distance (min over the
  owner's edges) and the anchor's grid block -> two coverages (17 levels) -> grid level -> tone table -> T ->
  grey x coverage -> luma -> [1 2 1] / 4 -> 13/16 toward black (white 777) -> blanking gate. No pixel multiplier.
  Generated avid (parity vote). One latency, 28 clocks, in every mode.
- Virtual-1080 coordinates from the timing ID: the same picture at SD, 720p and 1080p.

STATUS
Built 2026-11-29 with router1, every config on seed 1 (post-route Fmax, LC of 7680, EBR of 32):
  HD Analog  79.55 MHz   7124 LC   13 EBR
  SD Analog  78.17 MHz   7091 LC   13 EBR
  HD HDMI    77.11 MHz   7135 LC   13 EBR
  SD HDMI    79.83 MHz   7092 LC   13 EBR
  HD Dual    84.65 MHz   7098 LC   13 EBR
  SD Dual    77.15 MHz   7120 LC   13 EBR
vmprog: out/rev_b/ron/straightedge/cairo.vmprog. LC is 92.9 % at most (HD HDMI): over the brief's ~7,100, under
the 7,250 ceiling. All six .bin unpack.
Rebuild: NEXTPNR_ROUTER="--router router1" ./build_set.sh straightedge cairo
Timing history: the first netlists missed HD on router1 (69 .. 74 MHz): a single-clock line-engine adder (fixed:
two clocks per operation), then the MAC's operand mux decoded from the slot number (fixed: registered source
indices from a slot counter and a small table). router1 closed all six on seed 1 with no stall (dupin on an
earlier netlist: no duplicated inputs).
Model vs RTL: see VERIFICATION below. Not flashed.

VERIFICATION (GHDL renders against the integer model .straightedge_work/rb_cairo/imodel.py, video
frames diffed against the tester's own stimulus luma)
- 720p / 2 (640 x 360): defaults (Drift still, Glide off) 0 mismatching pixels; Ink + bear.png 0; Osc 0; Two +
  Fine + bear.png with X 200, Y 800, Scale 420, Rotate 900 (+136 deg, quadrant 1), K6 600, Form 850: 0.
- Motion: the default Drift (Glide off) at fields 4 and 10: 0 and 0 (motion_rtl.png).
- 1080i / 2 (both stacked fields): 0.
- Full 720p, decimation 1 (918,720 px each, the built sources): the power-up defaults exactly as the TOML sets them
  (Glide On, Drift 680 moving, black input; rtl_default.png, field 4 of the drift): 0; bear.png at K6 100 %: 0;
  Osc: 0.
- NTSC, decimation 1 (720 x 486, both fields; each field's grid comes from the other field's image lines), bear.png:
  0 and 0. The same picture as HD (the centre 4:3), with the thicker SD seams.
- The 720p / 2 frames above were rendered during the timing work (two logically equivalent restructures followed:
  the two-clock line engine, the slot-counter MAC decode); the motion field-10 frame, 1080i, NTSC and the three full
  720p frames are from the built sources.
- No single-row hard lines (thincheck.py on the model at 720p, NTSC, 1080p): default, Form 0 % and 100 %: none.
  Only corner left: NTSC, Rotate exactly upright, Ink at Form 100 %, in some drift phases (1-field-line outline
  bands; SD fields are line-doubled on hardware).

CUT / DEVIATIONS
- Camera: the spec's tone step is kept, but as a mix (above), not an additive step: an additive step left the bear
  a silhouette (the orientation greys swamped it). Default Scale lowered to 24 % so the bear reads.
- Ink: not an XOR of seams over the fill (tried in the prototype): where a white and a black pentagon meet, the
  two bands met at an un-antialiased switch (zipper edges) and made 1-row bands along horizontal edges. Ink is now
  white pentagons solid, black ones outlined.
- Seams: 2.5 / 3.1 / 5 virtual px half width at 1080p / 720p / SD (about 5 / 4 / 5 px wide); Fine outlines at
  least 3 / 3 / 9 virtual px: SD field lines are 4.4 virtual px tall, so SD seams and outlines are relatively
  thicker (two field lines). SD shows the centre 4:3 of the canvas.
- The slant edges' distance is unnormalised (exact zero sets and seam widths; the anti-alias ramp is up to 1.41x
  sharper on slant edges near Form 0 %).
- Pan K1 / K2 moves along the paving's own axes (they turn with Rotate).
- Breathing kept (first in the cut order), as a single shift (+-1/16 of s).
- Build (stock LZX flow on core 1.0.3, seed 8, 8 of 8): MHz HD Analog 85.93, SD Analog 79.90, HD HDMI 78.21, SD HDMI 85.46, HD Dual 78.77, SD Dual 84.21, HD Standalone 76.53, SD Standalone 82.88; HD HDMI HSYNC +0.30 ns.

## Status

- HD HDMI pin-skew screen: NO placement in the +1.0..+2.3 ns window was found (NONE router1 s1 hs +0.03 data +0.03); the builder's placement is shipped. See .setwave3_work/skew/cairo_rank.txt.
- **Pin-skew re-screen (orchestrator, 2026-11-29, after acceptance).** A wider HD HDMI screen (router1 + router2 seeds 1-100, 195 routes, 98 timing-clean) still found NO in-window placement (seeds with HSYNC in the window all had positive data skew). Installed router1 seed 32 (HSYNC +0.24 ns, data <= -1.31 ns, 80.91 MHz), better than the builder's +0.03 / +0.03 on both counts, and repacked the vmprog. Re-run .heirloom_work/skew_tools/install.sh cairo router1 32 hd_hdmi after a plain rebuild (it gives the builder's placement again). Screen data: .heirloom_work/rb_cairo/skew/ (screen.txt, xrank.txt).
