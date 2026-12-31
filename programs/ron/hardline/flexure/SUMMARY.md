# Flexure (Hardline)

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **Compress keeps working above 50 %** (`flexure.py` shape_rows, table C_FX_SHP): shape rows 0 .. 3 (P12 up to 50 %) are unchanged bit for bit; rows 4 .. 6 are now
  ((1 - 0.97 cos u)^p / mean + e) / (1 + e) with p 3, 4.5, 6 and e 0.03, 0.06, 0.08. At 100 % the widest square is about 4 times the mean (was 2.6) and
  about twelve thin lines of 4 px and up stay readable in the fold instead of a grey seam. Cylinder still blends toward the drum (its table row is unchanged, so its top
  half stays mild). Presets Snap Shut (d 172 on black, 1080p30) and Pillow (P12 640, d 108) get bolder.
- **Bright parts keep a small dot** (gt_wd): the camera's gap stops at 3/4 of a dot cell (6143), so a white picture shows the whole checker as small dots (contrast 94, was 2);
  Fine keeps panes a quarter of the square. Below that brightness nothing changes.
- **Fine closes up into a white crease** (beam stage 13): Fine fades to white over squares of 2 .. 1 px (rows an octave sooner) instead of dark grey over 8 .. 4 px. The
  table C_FX_TF is gone. Changes Graph Paper only at the folds (d 12 on black).
- **Same speed in every format** (1080p30 is the reference and is unchanged): `s_rate` = 4 / 5 / 8 / 10 eighths of the 1080p30 step at 60 / 50 / 30 / 24-25 fields, applied
  to the drift step in slot 0 phase 7; the Osc drift `s_ot` counts eighths (14 bits). 720p60 after 2n fields shows what the old version showed after n (d 1.5 / 0.2). Times given for 60 Hz further down are now twice as long.
- Preset Init first (the defaults).
- Old against new, 1080p30, black input: d = 0.00 for power-up, Movement, Drum and Ripple.
- Size 7,044 cells, 11 RAM (HD Analog). Fmax HD Analog 87.1 MHz (seed 1). Latency check PASS, 32.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 87.11, SD Analog 85.14, HD HDMI 85.70, SD HDMI 73.39, HD Dual 88.51, SD Dual 89.20, HD Standalone 86.35, SD Standalone 81.61; HD HDMI HSYNC +0.85 ns.

**v0.1.0 built 2026-11-29, not flashed.** Flash `out/rev_b/ron/hardline/flexure.vmprog`.

## What it draws

Bridget Riley's "Movement in Squares" (1961): a full-screen black and white checkerboard whose columns
narrow, square by square, to slivers along a fold line left of centre and widen again beyond it, so the flat
sheet seems to bend away over an edge. At power-up the fold rolls slowly to the right (one fold period every
13 s), and the squares slide through it as it passes. Black and white only: U = V = 512 on every pixel.

    U(x) = q x + Lq Fdev(phi(x))     column coordinate, checker cycles (q = 1 / (2 Period), Lq = Lambda q)
    phi  = (x - X0) / Lambda - drift fold phase; Fdev = F - phi, F = the integral of the fold density S
    S    = inverse of the sheet map x(u) = integral (1 - A cos u)^p    (Sine; A 0.12 .. 0.97, p 1 .. 2 by P12)
           or the drum u = R asin(x / R) centred on X0                 (Cylinder)
    W(y) = q y (Columns) or the same fold law down the screen (Both)
    pixel = parity(U) xor parity(W), 1-px anti-aliased edges; squares under 2 px fade to their mean grey

p = 1 is the sheet folded over a line, x = u - (A/k) sin(k u); p = 2 is Riley's progressive narrowing. The
spec's formula applied as the screen-to-sheet map would make the squares WIDE at the fold, so flexure uses
it the other way round (sheet to screen), as the spec's description of the picture requires.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | X | the column fold position: +-960 virtual px about the composition point 320 px left of centre (display -100 .. 100 %, default 512) |
| K2 | Y | Columns: pans the rows +-540 virtual px. Both: the row fold position, +-540 px about 180 px below centre |
| K3 | Period | square size 20 .. 320 virtual px, exponential; default 512 = 80 px (13.5 rows) |
| K4 | Folds | folds across the screen width, 0.5 .. 5, exponential; default 308 = one fold |
| K5 | Drift | bipolar (Hypnos speed law): centre +-24 counts = still; 2^-12 .. 2^-3 fold period per field, exponential; up = the fold rolls right. The row fold (Both) rolls at 3/4 of the rate the other way. Each wraps exactly one fold period. Default 680 (+33 %): a fold period every 13 s at 60 Hz |
| K6 | Camera | dot-screen strength, default 100 %. 0 % = the black-input picture exactly |
| S7 | Glide | On (default): X, Y, Period, Folds, Camera and Compress ease 1/16 of the gap per field (never slower than one step, landing exactly), the Drift speed 1/8; +-1-count hold. Off: the value read at this field start, no easing. Glide eases the speed, never the phase |
| S8 | Axes | Columns (default) / Both: the rows fold too, a pillow |
| S9 | Profile | Sine (default): the sheet folds away at X / Cylinder: a drum centred at X, the squares widest there and crushed at its edges half a fold away |
| S10 | Weight | Bold (default): the checker / Fine: only the warped grid lines, white on black, 1/12 of a square and never under 2 px |
| S11 | Source | Video (default) / Osc |
| P12 | Compress | 0 %: a plain checkerboard with a faint ripple (A 0.12, kept so Folds and X stay visible); 50 % (default): the classic Riley fold; 100 %: the squares crushed square by square into a grey seam at every fold, the far side opened into wide slabs (the climax) |

## Camera

`program_type = "processing"`. The camera is never shown and never bends a line: it is a TONE drawn with the
sheet's own squares. Where the picture is bright, every black square breaks into a 4 x 4 screen of dots and
the dots shrink as it gets brighter (white gaps open between them); dark areas keep the plain checker. In
Fine the grid lines thicken instead. A black input, or K6 at 0 %, gives the clean checker exactly.

- Luma (Y >> 2) - 16 -> 8-pixel cells -> a vertical one-pole per cell in a 12-bit line store (1/32 per line
  at 720p / 1080p, 1/16 at 1080i, 1/8 on SD fields; the first line of a field loads it) -> one horizontal
  one-pole (1/16 per pixel, loaded at each line start) -> a 256-entry tone table written each field:
  gap = (luma - 0.35) x 4.2 x K6, saturating near luma 0.7 (dots gone).
- bear.png (`camera.png`, integer model): 25 % is a gentle speckle in the brightest background; 50 % shows
  the head and shoulders as solid checker against a dotted ground; 100 % shows the head, both ears and the
  shoulders as a solid checker silhouette on a dissolved, almost white ground, with dot gradation inside
  the face (muzzle lighter, nose and eyes darker). The silhouette is clearly a bear; the facial features
  are coarse (they sit near the 80-px square size).
- Osc substitutes the shell's drifting 640 x 540 virtual-px triangle lattice through the same table with a
  knee at the lattice's middle: half of each lattice cell keeps solid squares, half dissolves into dots, and
  the pattern drifts.

## Engine

- **Per field** (vblank zone, "no avid for 1024 clocks"): holds and glides (7 channels), then 13 sequencer
  slots of 24 clocks: Drift (exponent ROM, the two accumulators), the tone-table law, the shape row and
  blend; seven exponentials through one serial shifter (q per virtual px / pixel / line, fold frequency per
  pixel / line, checker cycles per fold, fold frequency per virtual px); five products on one radix-4 serial
  multiplier (fold phase at column 0 and at line 0, q x at column 0, q y at line 0, the drum blend). Then the
  fold-table writer, 26 clocks a bin, 130 bins, on the same multiplier: S = blend of two stored shapes,
  T = Lq (C - 1024 e) / 64 (C = running sum of S), the bin density's leading one and 1 / mantissa from the
  leading ones of q and S and a 256-entry mantissa-product ROM, the step E = T(e+1) - T(e) shifted serially.
  About 4,800 clocks from the last active pixel (real NTSC blanking is about 16,700; the tester's fake
  8-line blanking is 5,632 clocks at 720p / 2, so even the decimated sims finish it).
- **Per line**: the line engine advances the row fold phase and q y and sends them through the beam's
  stages 0 .. 6 in the blanking as one extra pixel; that pixel's U is the next line's W (Both) and its bin
  density the row density.
- **Per pixel** (stages 0 .. 15, latency 28 in every mode): fold phase DDA -> bin, mirror, weight -> fold
  table (block RAM + fabric copy) -> weight x step (7 x 14) -> T + step -> U = q x +- (T + step) -> per axis
  the distances to the nearest square edge and dot-cell edge -> one operand per axis -> >> (k - 7) with
  saturation -> x 1/mantissa (7 x 5) = 1/16 px -> the coverage candidates per axis, in parallel -> coverage per axis (dot gaps capped at their own width;
  horizontal gaps at least 2 px tall) -> combine (white cell: the nearer black; black cell / Fine: max) ->
  dot fade / square fade to the mean grey (rows an octave sooner) -> luma 64 + 55 v -> [1 2 1]/4 -> 13/16
  toward black (white 779) -> blanking gate. Chroma constant 512.
- Chassis: the Kinetic riley shell as stripped by hardline/kagome ([A] timing-ID virtual-1080 steps,
  generated avid with the parity-locked start, sync delay; [B] hold + glide; the Osc lattice with the dazzle
  line-0 fix; the luma half of the output conditioning). `field_n` passes through one register.
- Block RAM (11): shape ROM 4, fold table 3, exponent ROM 1, mantissa-product ROM 1, tone table 1, camera
  cell store 1.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI pin-skew screen: NO placement in the +1.0..+2.3 ns window was found (NONE router1 s1 hs +0.94 data -0.70); the builder's placement is shipped. See .setwave3_work/skew/flexure_rank.txt.
- **Pin-skew re-screen (orchestrator, 2026-11-29, after acceptance).** A wider HD HDMI screen (router1 + router2 seeds 1-80, 150 routes) found in-window placements; installed router1 seed 42 (HSYNC +1.44 ns, data <= -1.21 ns, 88.27 MHz) and repacked the vmprog. Re-run .heirloom_work/skew_tools/install.sh flexure router1 42 hd_hdmi after a plain rebuild (it gives the builder's placement again). Screen data: .heirloom_work/rb_flexure/skew/ (screen.txt, xrank.txt).

- Built 2026-11-29 through the shared queue with **router1**, **every config on seed 1**. Not flashed.
- Post-route Fmax (builder, routed): HD Analog 84.93 MHz, HD HDMI 83.72, HD Dual 83.93 (HD needs 74.25);
  SD Analog 90.36, SD HDMI 86.19, SD Dual 82.72. Six bitstreams pass iceunpack.
- 7,139 .. 7,220 / 7,680 LC (93 .. 94 %; HD Dual 7,220, HD HDMI 7,203, HD Analog 7,191), 11 / 32 EBR,
  over the 7,000 target and under the 7,250 ceiling. scan.py: 0 sites.
- Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh hardline flexure`. Router2 was not tried.
- The first build (router1) missed HD Analog on all six seeds (best 63.2 MHz): the per-axis coverage stage
  was 27 logic levels. It is now two stages (parallel candidates, then a selection), the radix-4 multiplier
  keeps 3x in a register, the camera operand and the shift amount are registered a stage early.
- Model = RTL (GHDL captures diffed against `imodel.py`, which mirrors the RTL's widths, ROMs, table writer,
  line engine and camera path; the capture sits 4 columns right of the model), pixel diff 0 on every render
  compared:
  - 720p60 decimation 1 (918,720 pixels): the power-up defaults with Glide On and the default Drift
    (= `rtl_default.png`); Source = Osc; bear.png at K6 100 % (the model fed the tester's own stimulus luma);
  - NTSC decimation 1, both fields (720 x 243 each, one drift step apart): the same picture as the centre
    4:3 of 720p; 1080i59.94 decimation 2, both fields (960 x 270 each);
  - 720p60 / 2: Both + Cylinder + Fine + X 700 / Y 300 / Period 380 / Folds 600 / Drift 200 / P12 900;
    Both + X 100 / Y 900 / Period 0 / Folds 1023 / Drift 1023 / P12 1023; Both + P12 900 + bear at K6 600;
    Fine + Both + P12 700 + bear at K6 800; Cylinder + Drift 300 + bear; Osc; Drift +100 % at fields 3
    and 5 (`motion_rtl.png`: the fold rolls right). There are no stepped knobs.
- Standalone yosys on the final sources: 4,457 LUT + 2,383 FF, 11 RAM, no `emulate_transparency`;
  dupin: 0 duplicate-input cells.
- Renders in `.hardline_work/rb_flexure/`: `rtl_default.png`, `cmp_final.png`, `sheet.png`, `strip.png`,
  `camera.png`, `motion.png` (model: default Drift 60 fields apart, +-100 % 6 fields apart),
  `motion_rtl.png`, `i1080_f1.png` / `ntsc_f1.png` (first field of each).

## Cut / deviations

- **The camera is a tone, not a bend.** The spec's "luma adds to the fold phase" was prototyped first; with
  the fold phase, the checker phase, frequency modulation, XOR bands or a subdivision, bear.png was never
  recognisable (a checker averages to 50 % grey, so only tone reads at this square size) and the fold-phase
  bend through the integral shredded into horizontal tears. The dot screen is the camera the addendum asks
  for (threshold / tone through the figure's own squares).
- **The fold law** is the inverse of the spec's map (see above), and at high P12 it moves from the plain
  sheet fold (p = 1) to Riley's progressive narrowing (p = 2): with p = 1 alone, 100 % was a hairline in an
  otherwise plain checker, not a climax.
- **Cylinder is a drum centred on the fold position** (squares widest at X), so S9 is an unmistakable flip
  against Sine (crushed at X); the drum's crushed edges sit half a fold away.
- **One horizontal camera slew**, not two (fit); the addendum asks for one.
- **Bin densities** come from 4-bit mantissas (anti-aliasing widths and fade points within about 6 %).
- **Rows fade to grey one octave sooner than columns** (squares under 2 .. 4 px tall), so a compressed row
  fold never leaves single-row hard lines; horizontal dot gaps are drawn at least 2 px tall at their own
  total brightness. thincheck (model): 0 single-row runs >= 24 px in 15 cases except bear at K6 50 % (3 runs
  of exactly 24 px, soft dot gaps).
- **SD**: the same picture (the centre 4:3 of the 1920-wide canvas, same squares in virtual px), but a 480i
  field line is 4.4 virtual px, so squares under about 9 px tall and compressed rows fade to grey sooner, and
  the dot screen is coarser. 720p fades 1.5 times sooner than 1080p.
- Not verified on hardware: anything.
