TRUCHET (Straightedge)
v0.1.0 built 2026-11-29, not flashed. Flash out/rev_b/ron/straightedge/truchet.vmprog.

v1.1.0, 2026-12-31 (approved changes of the published-set review)
- camera-hides-plates: at K6 100 % the plate stays readable under the picture. Stage 18 in truchet.vhd: Grey Bold clamps the dark half of a
  tile to levels 0 .. 5 and the light half to 2 .. 7 (both were 0 .. 7); Ink turns a half over only from 3 steps up (was 1). The gain at
  K6 100 % is 52 (was 74): the old picture at about 70 %, where figure and picture both show. K6 0 = the same picture as before.
  Checked on faces with Nested, Cross, Pinwheel, Chains, P12 100 % and Ink. Fine is only touched by the lower gain.
- same-speed: Drift, the plate change and the Osc source keep their 1080p30 speed in every format (s_rk = 4 / 5 / 8 / 10 eighths by the
  timing ID; z_D has three more fraction bits, the plate change steps by s_rk, s_ot counts eighths). 720p60 and 480i now move half as fast
  as v1.0.0. Glide still counts fields.
- init-preset: Init first (the same values as the preset Truchet).
- HD Analog 6644 cells, 9 RAM, 83.5 MHz (seed 1), 85.6 (seed 2). Latency unchanged (32). With K6 at 0 the 1080p30 picture is identical to
  v1.0.0 at power-up and in the presets; 720p60 and 480i reach the same picture after exactly twice the fields.

WHAT IT DRAWS
Sebastien Truchet, "Memoire sur les combinaisons" (1704): a square cut by its diagonal into a dark and a light
triangle, in four orientations, and his plates of systematic patterns built from it; Dominique Douat's 1722
quarter-split tiles. A full-screen grid of Truchet tiles laid out by one of eight plates, so large bold figures
appear (by default nested diamonds). Waves of tiles turn: in each tile the split line sweeps round the tile's
centre (diagonal, to the axis, to the other diagonal), the triangles pass through trapezoids and rectangles, and
behind each wave the plate has re-formed into the next figure (diamonds -> pinwheels -> inverted diamonds ->
counter-pinwheels). Luma only (U = V = 512 on every pixel); every edge is a straight line at every moment.
- Grey (default): "lit pyramids": the light half of every tile white, the dark half shaded by the quadrant of its
  split angle (black / dark / light / dark), so the nested-diamond plate reads as a relief of pyramids and frames
  lit from the upper left. Ink: the plate in pure black and white.
- Default frame: the Nested plate, about 16 tiles across (tile 120 virtual px), a band of turning tiles crossing
  diagonally between the nested diamonds and the complementary pinwheel figure.

CONTROLS
K1  X        Lattice pan, +-1.5 tiles. Glided. Default centre.
K2  Y        The same, vertically (up = up).
K3  Scale    Tile side 42 .. 120 (default) .. 339 virtual px, exponential (40 .. 16 .. 5.7 tiles across). Glided.
K4  Plate    Nested, Diamond, Zigzag, Chains, Star, Cross, Pinwheel, Windmill (eight 4 x 4 orientation tables;
             stepped, 8-count hysteresis with both ends reachable, latched outright on the first field). A change
             turns every tile from its old to its new orientation the shortest way (+90, +180 or -90 degrees)
             through a sweep that runs from the screen's top left to its bottom right (about 80 fields).
K5  Drift    Bipolar speed of the turning waves (Hypnos law), still within 24 counts of the centre. Default 680.
K6  Camera   Tone-step strength, default 100 %; 0 % = exactly the black-input picture. See Camera.
S7  Glide    Off: the knobs act this field (a +-1-count hold against jitter). On (default): 1/16 of the gap per
             field on K1 K2 K3 K6 P12 (Drift speed 1/8), landing exactly.
S8  Split    Diagonal (Truchet) / Quarter (both diagonals, four triangles in two tones: Douat's hourglasses and
             bowties; the quarter turns swap them).
S9  Tone     Grey (lit pyramids) / Ink (black and white).
S10 Weight   Bold (filled triangles) / Fine (the split lines, T / 16 wide and at least 2 px, white on black; in
             Grey the tile seams at quarter intensity: a zigzag line drawing).
S11 Source   Video / Osc (the shell's drifting 640 x 540 triangle lattice at twice the camera level).
P12 Turn     Headline: every split turns 180 P degrees; each diamond ring of tiles about the screen centre (two
             tiles wide) lags the ring inside it by 90 g(P) degrees, g = min(2P, |2P - 1|). 0 % = the plate as
             drawn; 50 % = every tile a quarter turn on (the complementary figure, uniform); 100 % = the centre
             inverted, ringed outward by the complementary figure, the plate as drawn and the counter figure in
             turn (rings of four Truchet figures, no mid-turn tiles but the wave's). In between, the rings pass
             through mid-turn trapezoids at different rates. Glided. Default 0.

MOTION
One Drift accumulator (23 bits, 2^21 = one wave period = a quarter turn), stepped once per field in the vblank
zone by a signed speed from K5: zero within 24 counts of the centre, then exponential, 2^-12 .. 2^-4 period per
field (the top is 4 fields per tile turn: fast, no strobing; Hypnos's 2^-2 top would snap tiles in one field).
Each tile's wave phase is w = D - 16 n (n = cx + cy, so the fronts are diagonal and travel right and down for
K5 > centre); a tile rests for 3/4 of the period and turns a quarter in the last 1/4, so a band 4 tiles wide
turns while the rest of the plate stands. The turn is (w mod 1024) in units of 1/1024 turn: D wraps exactly at
one full turn, so the motion never jumps. Default 680: one front passes a tile every ~690 fields (11.5 s), a
tile turns in ~3 s and the band crosses a 16-tile screen in ~18 s. Nothing stops the motion but Drift at centre.

CAMERA (changed from the spec)
Luma (or Osc) -> 32-sample box -> a vertical one-pole per 32-vpx block column -> a 4-bit level per 32 x 32
virtual-px block (60 x 32 rows written; 4096 x 4 block RAM, two banks swapped once per field at the zone start,
so the bank being read is never the one being written; one field old) and the field's level sum (the mean).
The anchor is per element: every tile is cut by its own diagonals and medians into eight right triangles
("eighths"); each eighth reads the block at its anchor (tile centre + (T/3, T/6) mirrored into the eighth) and
holds that level for the whole eighth. The level drives a FLAT TONE STEP, relative to the field's mean luma:
step = clamp(round(0.81 K6 (L - mean)), -7 .. 7) levels of 8 (a 16-entry per-field table), and in Grey Bold the
halves are clamped to 0 .. 5 (dark) and 2 .. 7 (light); the
plate's own contrast eases toward mid-grey by c = K6 min(1, mean / 4 levels) (tones 3.5 +- 3.5 (1 - c/2) and
3.5 +- 1.5 (1 - c/2)). Black input (mean 0) or K6 0: no step and no easing = exactly the clean figure.
- Ink: a dark half turns white where step >= 3, a light half black where step <= -3. Fine: the ground fills grey
  (Grey) where the step is positive; Ink Fine turns the ground white with black lines there.
- Every edge stays straight: the only new edges are the eighths' borders (the tile's own diagonals and medians;
  hard edges softened by the output [1 2 1]).
- 25 %: a visible lean (bright areas lift a level or two); 50 %: the subject clearly there; 100 %: bear.png is
  recognisable as a mosaic of triangles (both ears, the head outline, the light muzzle with the dark nose, the
  dark body; clearer at smaller Scale). Spec targets tested on bear.png in the model first: the per-TILE split
  angle (a jumble, not recognisable) and a per-tile tone step (a silhouette only; "lift toward white" washes the
  bright photo out). Hence the per-eighth, mean-relative step with the contrast easing.
- Osc: the shell's 2-D triangle lattice at twice the camera level, saturating: big drifting diamonds of light
  and dark tiles.

ENGINE
- Per field (vblank zone, "no avid for 1024 clocks", about 325 zone clocks; well inside the real SD vblank):
  +-1 holds and glides (five clocks per channel), the Drift speed and accumulator, the Plate zone and its change
  sweep, P12's centre turn and ring step, then a sequencer on ONE serial 18 x 17 multiplier (7 slots): the tile
  side from a 2^(i/256) ROM, T / 3, the screen centre's local coordinates (x, y), pixel 0 / line 0 brought into
  their tiles by 32 conditional steps each (counting the tile index), the camera gain, mean and the 16-entry
  step table, the contrast easing.
- Per line: two clocks. The row's local y, tile row, tile centre and ring distance step by one line, then back
  by one tile where the line crossed a row; the camera block row the same way.
- Per pixel (22 stages + 7 of output): a tile-crossing accumulator (local x, tile index, tile centre, ring
  distance) -> the plate's two orientations (old / new), the wave phase, the change sweep, the ring index ->
  the ring lag (8 x 6 product) -> the split angle (10 bits) -> cos / sin quarter table (block RAM, 6-bit
  values) rotated by the quadrant -> four 11 x 7 products in halves (u c, v s, v c, u s) -> e1, e2 (Q4 virtual
  px) -> the split / quarter distance, the Fine lines' and seams' distances -> coverage (17 levels; 1080 / 720p
  / SD pixel sizes); in parallel the eighth's anchor -> the grid -> the step table -> tones -> 125 x level
  difference x coverage (gated shifts) -> luma -> [1 2 1] / 4 -> 13/16 toward black (white 776) -> blanking
  gate. Generated avid (parity vote). One latency, 28 clocks, in every mode.
- Virtual-1080 coordinates from the timing ID: the same picture at SD, 720p and 1080p.

STATUS
Built 2026-11-29 through the shared queue with router1, every config on seed 1 (post-route Fmax = the builder's
last "Max frequency" line, LC of 7680, EBR of 32):
  HD Analog  89.09 MHz   6869 LC   9 EBR
  SD Analog  78.54 MHz   6871 LC   9 EBR
  HD HDMI    87.88 MHz   6887 LC   9 EBR
  SD HDMI    90.84 MHz   6894 LC   9 EBR
  HD Dual    83.37 MHz   6869 LC   9 EBR
  SD Dual    81.22 MHz   6879 LC   9 EBR
vmprog: out/rev_b/ron/straightedge/truchet.vmprog (all six bitstreams pass iceunpack). LC is 89.4 .. 89.8 %.
No emulate_transparency; dupin: no duplicated inputs. router2 was not tried.
Rebuild: NEXTPNR_ROUTER="--router router1" ./build_set.sh straightedge truchet
Fit: the first RTL packed at 7,137 LC; the same picture at 6,779 after one-adder sequencer forms, line 0 loaded
straight into the line engine, the Fine seams computed late from the already delayed u, and the camera step
table moved from flip-flops into block RAM (read with the grid RAM's own output).
Model vs RTL (GHDL of the built sources against the integer model .straightedge_work/rb_truchet/imodel.py, the
tester's own stimulus as the model's video): 0 mismatching pixels on every frame compared.
Full 720p (decimation 1, 918,720 px each): the power-up defaults (Glide On, Drift moving, black input =
rtl_default.png); Osc and bear.png at K6 100 % with Drift held. 720p / 2: defaults (Drift held); bear.png at K6
100 %; Ink + Turn 100 % + Plate 1023 (Windmill) + bear; Fine + Quarter + Scale 200 + Osc; Fine + Ink + bear with
X 200, Y 800, Scale 800, Camera 400, Turn 700; two motion captures (fields 4 and 10 of the default Drift, Glide
Off: the turning band moves right and down, both exact). Plate at both ends (0 and 1023). 1080i / 2 (Quarter +
bear, both fields): exact. NTSC (720 x 486, decimation 1, bear.png): each field matches the model exactly when
its camera grid is taken from the OTHER field's luma (the grid is one field old and the tester feeds the fields
different lines); the same picture as HD (the centre 4:3).
Not flashed. Hardware doubts: the camera grid / bank swap and the zone-keyed per-field latches are the hinge
shell's (also not yet flashed); the plate-change sweep and the step-table block RAM are new.

CUT / DEVIATIONS
- Camera target changed (see Camera): per-eighth flat tone step relative to the field mean, plus the Grey
  contrast easing, instead of the per-tile split angle / tone step.
- P12 100 %: rings 90 degrees apart (four whole Truchet figures in concentric diamond rings) rather than a ring
  of mid-turn trapezoids: 45-degree rings (rectangles) and a continuous radial lag both rendered as a jumble.
  Mid-turn trapezoid rings appear between 50 and 100 %.
- Tile borders and the eighths' borders are hard edges (the neighbouring tile is not evaluated); the output
  [1 2 1] softens them. Split lines and the Fine lines and seams are anti-aliased.
- Nothing from the spec's cut order was cut (Quarter, 8 plates and the radial P12 lag all kept).
- Scale steps are 2^(1/256) (0.27 %): a slow Scale sweep moves the far tiles in steps of up to 2-3 px.
- Resolution: geometry, rings, the camera grid and the line widths are in virtual-1080 units; SD shows the centre
  4:3 of the canvas (12 tiles across at the default). The box filter is 32 samples in every mode (32 px at 1080p,
  48 virtual px at 720p, 64 at SD), so the camera mosaic is a little softer at SD.
- Build (stock LZX flow on core 1.0.3, seed 10, 8 of 8): MHz HD Analog 87.86, SD Analog 81.61, HD HDMI 89.06, SD HDMI 79.86, HD Dual 76.36, SD Dual 88.51, HD Standalone 81.79, SD Standalone 87.24; HD HDMI HSYNC -0.15 ns.

## Status

- HD HDMI re-placed for the encoder pin skew: router2 seed 35 (HSYNC +1.18 ns, data <= -1.25 ns, 79.59 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh truchet router2 35 hd_hdmi. Screen data: .heirloom_work/rb_truchet/skew/.
