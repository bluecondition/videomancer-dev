# Gable — a fan of pointed cyan chevrons torn into rolling strokes

**v0.2.0 (2026-12-15): uniform Heirloom controls (bulk run), not flashed.** No per-program review: the bulk-run
rules decided each call.
| Was (v0.1.2) | Now (v0.2.0) |
|---|---|
| S9 Colours Red Cyan / Magenta | **K5 Palette**, 10 steps: Photo (= Red Cyan, the still) / **Magenta** (= the old Magenta, the 23_50_10 clip's family; no clash with a shared name) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Tear (knob, captured default 538) | **S9 Tear Torn / Clean**: Torn = the old knob at 538 (Ron's dialled default, tear gain x1.1), Clean = the old knob at 0 (no per-run slips: clean parallelogram strokes, smooth chevron edges). No `pairs.txt` line, so a two-way switch on the draft's slot; Clean rather than the knob's top (x4 staircases) because it is the clearly different look the draft named, the "Clean Roof" preset needs it, and the top was listed under Deviations for thin dark separations. The value goes through the knob's own glide (slot 3, `s_g5`), as herringbone's Bunch |
| K6 Etch | **K6 Camera** (label only; default already 1023) |
| S11 Source default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the lattice no longer lurches every 256 fields; same drift speed (no other use of `s_ot`) |

K1 Fan, K2 Bands, K3 Strokes, K4 Speed (already Speed; no Ron notes make it hand-played), S7 Twin, S8 Flip, S10 Arch
and P12 Pitch are unchanged.

- **Palette steps 2..9** recolour the finished picture: the yolk v0.4.0 block (`C_KPAL` 512 x 16, 2 EBR, from the
  `kpal_snippet` pasted unchanged into `gable.py`, `post13 = True`: the shell's 13/16 comes after), read between the
  compose (stage 26) and the output boxes as stages 27..30 (address, table, fabric copy, select; black off the
  generated avid). Red areas (U >= 512) take each palette's warm ramp, cyan and the white core the cool one. Steps
  0 / 1 select the colour-ROM bank (`s_pal`) as the old switch did. Shared steps recolour the Red Cyan picture.
- **K5 decode** as yolk: `s_k5p` = K5 x 10 (shift-add, registered), step = bits 13..10, a new step taken an eighth of
  a step inside it, both ends excepted. The step-0/1 flag and the shared-on flag follow the NEW step one clock after
  it latches (same field, inside the vblank zone), so no one-field flash of the previous palette. Default index 0
  (Photo), so no load-time special case.
- **Presets:** Spire: K5 Tear 700 -> **S9 Torn**. Clean Roof: K5 Tear 0 -> **S9 Clean**. Shredded: K5 Tear 1023 ->
  **S9 Torn** (nearest; it keeps K3 Strokes 1023, so it still shreds, but its tear drops from x4 to x1.1). Magenta
  Valley: S9 Magenta -> **K5 154** (step 1's centre). The rest set none of these and follow the new defaults (Photo,
  Torn, Camera 100 %, Source Osc); no preset set S11 and there is no Video / Osc pair, so none needed S11 = Video.
- **Latency 32 -> 36** in every mode (`C_LAT` 36 for the syncs and the generated avid, `processing_delay_clks` 36);
  every output-box tap moved 4 later (`s_gav_sr` 23 / 25 -> 27 / 29; the signal names keep their old stage numbers).
- **Cost** (standalone synthesis vs v0.1.2): LUT 3,400 -> 3,465 (+65), DFF 2,954 -> 3,131 (+177), CARRY 1,355 ->
  1,383 (+28), RAM 19 -> 21; `emulate_transparency` 1 -> 1 (the camera line buffer, as before; the table is a ROM).
  dupin on the HD HDMI netlist: 0 duplicate-input cells.
- **Build** (stock flow, router1, 8 configs, every config 65-81 s, so none fell back past seed 1): HD Analog 92.58 /
  HD HDMI 91.28 / HD Dual 84.43 / HD Standalone 83.66 MHz (worst HD 83.66), SD Analog 80.96 / SD HDMI 80.64 /
  SD Dual 82.31 / SD Standalone 88.78 MHz; 6,726-6,970 LC (87.6-90.8 %), 21 EBR on HD Analog (25 on SD Dual).
  iceunpack OK x8; `program_config.bin` identical to a fresh converter run.
- **HD HDMI line-risk record** (seed 1, router1; a record only): `Fmax 91.28 MHz | HDMI hs-clk -0.30 data
  -2.82..-1.06 | analog hs-clk +0.40 data -0.81..+1.06`.
- vmprog `out/rev_b/ron/heirloom/gable.vmprog` (612,032 bytes); v0.1.2 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/gable_v0.1.2.vmprog`.

**v0.1.0 built 2026-11-09, not flashed.** Heirloom (video phase), from the clip `WIN_20230129_23_23_56` at 0.5 s
(`photos/vid/WIN_20230129_23_23_56_t0p5.png`). A gable of nested pointed cyan chevrons on black, apex top centre,
every band torn into short horizontal strokes. Red hairlines cross the top and thicken going down into red flanks
left and right. Low in the gable sits a red / white core, with a dark arch at the bottom centre. In the clip the
stroke pattern rolls down (69 lines/s) while the chevrons stand still. Presets are hand-written placeholders.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_gable/`: `notes.md`, `fit1.py`–`fit3.py`, `prof.py`, `align.py`,
`wfit*.py`, `motion*.py`, `proto.py`, `imodel.py`, `mkpy.py`, `cmpstat.py`, `runstat.py`, `thin2.py`, `sheet.py`.
- **Two channels.** The picture is a red channel and a cyan channel (G = B, B = 0.89 G).
  - Palette (k = 12): black (12,10,6) 28 %; reds (57,10,7) 8.7 %, (107,10,8) 8.0 %, (164,15,14) 4.1 %;
    teal to cyan (10,43,31) .. (14,187,172) 7.9 % .. (13,223,211) 6.6 %; white-pink (147,191,181) 3.8 % where both
    channels are lit.
- **The field: a chevron fan.** `phi = y − (0.62 + 0.00048 y)·|x − 1022|`.
  - This is a V ramp minus an H triangle whose level (a VCA) rises with the V ramp, so the lower chevrons are
    steeper and every chevron arches.
  - Fitted by the correlation ratio of the smoothed channels per field bin: 1.150, against 1.108 for a plain
    chevron and 1.109 for a quadratic.
  - The mirror axis is x = 1022 by flip-correlation (red reads 1034).
- **The colouriser over phi (tear-aligned).**
  - Outer dashed cyan rings at phi −568, −524, −468, −348, −308, −284, −180, −148 and −104.
  - Dark from −84 to 12. The gable rim at 52–92 (lit 0.5), 100–212 (0.35), rim B at 220–300 (0.9), 308–420 (0.5),
    and the inner gable at 428–520 (0.95).
  - The red / white core at 560–960. The dark arch at 960–1000 is another chevron band.
- **Red is a line PWM.** It locks to a 52.6-row stroke period in every 120-px slab (lock 0.35..0.47).
  - The hairlines sit at rows 76, 126, 178, 230, 284 and 334, and grow from 4 to 12 rows going down.
  - Red duty depends on the row as well as phi: 0.10 above y 270, 0.5–0.6 at y 450–780, 0.3 below. So the red key's
    threshold gets a vertical offset vr(y).
- **Red and cyan mix three ways.** They are exclusive for phi < 100 (P(cyan | red) = 0), independent for 100–780,
  and cyan follows red (white streaks) for 780–980.
- **Tear.** Each run of rows gets its own phi offset; left and right halves move together (0.73), so it is a field
  shift, not an x shift.
  - 42 % of rows sit within ±4, and 20 % beyond 20. Runs have a median of 3 rows.
  - There is a systematic dip of −29 near the red gap phase.
- **The texture is set by the field and the stroke phase.** Along constant-phi lines it repeats every 52 rows:
  correlation 0.757, against 0.45–0.5 at other lags.
  - Strokes: horizontal runs with a median of 46 px (rim zone) and 21 px (outer rings), vertical runs with a median of
    7 rows.
  - Edges go 10–90 % in 14 px horizontally and 2–3 rows vertically.
  - The core's streaks have a period of 72–80 px.

## Motion in the clip
- **The chevrons never move.** The axis stays at 1020–1024 for the whole 8.5 s, with no x drift.
- **The stroke pattern rolls down.** The hairline phase moves −2.17 rows per captured frame, about 65–70 rows/s.
  - The whole picture returns to itself every 22.3 captured frames (0.76 s; frame correlation 0.94). That is one
    52.6-row period, so the roll is 69 rows/s.
  - The capture repeats each source frame about 3 times.
- **No knob is turned in this clip.** The alternative still, `WIN_20230129_23_50_10`, 27 min later, shows the same
  family turned elsewhere: round arcs and a magenta / cyan / purple palette. These became S10 Arch and S9 Colours.
- **The program.** At the default Speed (700) the stroke phase steps 1435 / 65536 of a period per field, which is
  69 rows/s at 60 Hz.
  - The integer model at fields 0 / 30 / 60 puts the hairline phase at 23.3 / 4.9 / 39.7 rows, against the clip's
    21.9 / 2.2 / 35.2. That is an advance of 34.2 and 68.9 rows, against 32.9 and 65.8.
  - In GHDL, two captures 6 fields apart moved 4.48 output rows (expected 4.61), and the chevrons stayed put.

## What it does
1. **Field.** Per line, slope m = Pitch + Fan·(y − 540). Per pixel, a DDA gives v = Bands·(y + tear(run) −
   m·|x − 1022|). Round replaces |x| with x²/512 (a second-order DDA), and Twin folds at 542 / 1022 / 1502.
2. **Camera / Osc.** The camera luma (or the Osc lattice), 4-px boxed and times Etch, is added to v.
3. **Colouriser.** It is a ROM of 512 entries, 4 phi units each (wrapping every 2048): cyan threshold Lc and
   intensity Ic, red threshold Lr and intensity Ir, and the mix-mode bits.
4. **Cyan.** A pixel is lit when Lc > N. N is a fixed threshold per (stroke run, 32-unit cell), stratified so each
   cell is lit in the right fraction of runs. Runs hold N over 1–3 cells.
5. **Red.** A soft key (4 levels over 13 / 128): Lr − (W(phase) − vr(y)), times a streak level per (run, cell). W
   is the stroke waveform, with flat extrema 3.2 rows wide.
6. **Mix.** Red over cyan outside the gable, both inside, red forcing white in the deep core.
7. **Softening.** Two one-pole low-passes along the line (α 1/4 each, about the still's 14-px edges), then a vertical
   [1 1]/2 against the previous line.
8. **Colour.** Two colour ROMs give each channel's Y / Cr / Cb contribution, which are summed.
9. **Output.** Chroma through two [1 2 2 2 2 2 2 2 1]/16 boxes, luma through [1 2 1], luma 13/16, then the blanking
   gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Fan | how much the chevrons fan, i.e. the VCA depth k: 0 = an inverted fan (a bell); 344 = parallel straight chevrons; 512 = the still (k 0.00048); 1023 = 4× (an hourglass: V's at the top, steep spires low) |
| K2 Bands | the colouriser's gain, i.e. the number of nested chevron bands: ×0.25 .. ×4 (exponential, the still at 512) |
| K3 Strokes | the depth of the stroke texture (the red line PWM and the cyan brick thresholds): 0 = clean solid bands with no strokes or hairlines; 512 = the still; 1023 = 2× (thin shreds) |
| K4 Speed | bipolar (±8 deadband, square law): the strokes roll down (+) or up (−); 700 = the clip's 69 lines/s (0.76 s per period); full = 540 lines/s. The chevrons stay put |
| K5 Tear | the per-run sync slips of the field (square law): 0 = clean parallelogram strokes; 512 = the still; 1023 = 4×, the bands broken into staircases |
| K6 Etch | how far the camera (or the Osc) bends the chevrons (square law): 600 = 164 rows of field per full luma; 1023 = 478 |
| S7 Twin | One / Two gables side by side |
| S8 Flip | Gable / Valley: the field and the roll flipped top to bottom |
| S9 Colours | Red Cyan (the still) / Magenta: magenta and cyan, the 23_50_10 clip's family |
| S10 Arch | Pointed (the still) / Round: a parabolic arch (a square law in place of the H triangle) |
| S11 Source | Video / Osc |
| P12 Pitch | the roof's slope at mid-height: 0 % = a low wide roof of strata (0.35); 384 (37.5 %) = the still (0.88); 100 % = a needle spire (4.4) |

Glides (1/8 of the gap per field, ±2 deadband) on K1, K2, K3, K5, K6 and P12.

## Video
- **Video mode (the default).** Camera luma, as (Y >> 2) − 16 from a one-line buffer, is box-filtered over 4 px and
  added to the field index.
  - Every chevron band bends around the picture, and the strokes and hairlines follow.
  - At the default Etch (600) the gable stays readable on selfie.jpg (`cmp_final.png`, bottom). The first default,
    450, barely moved it.
  - With no input, Video mode is the still.
- **Osc mode.** A drifting 320 × 270 virtual-px triangle lattice feeds the same path. It is centred on its mean and
  runs at 1.5× the camera's gain.
  - At the default Etch the gable's outline steps into a hexagonal wobble, and every band zigzags.
  - The gable still reads, so the look survives with no input.

## Engine
- **Per-field sequencer (vblank zone).**
  - Seven products on the line engine's serial multiplier, which is idle in the zone: pitch, tear², speed², the roll
    step, etch², the etch gain and the Osc centring.
  - A 256 × 16 exp2 table for Bands, and the fan by shift-add.
  - The fold constants per mode (single / twin × x step).
  - The shared glide.
- **Per-line engine.** It is kicked at each line start and computes the NEXT line in 157 clocks, so it fits SD's
  858-clock line. Nine serial products:
  - the stroke phase p = p0 + 1246·y (Q16), then the row table gives W, tear and run, and the vr table its offset;
  - m = pitch ± |fan|·|y − 540| >> 8, and |D1| = |m|·G;
  - the tear times its gain;
  - the base (y + tear)·G·256;
  - the pointed start A0 = base − D1·fx / 32 and the step S = D1·xs / 32;
  - the round start A0 = base − c·u0² / 32, with D0 = c·|K0|, DD = −2c·xs² and the twin jump J = 3840·c·xs
    (c = D1 >> 10, Q5);
  - the red threshold 64 + (W − 64)·depth / 128 − vr.
- **Beam.** A 28-bit modular DDA: pointed ±S, reversing at the folds, or round A += D >> 5, D += DD. The flags for
  the next step are registered a clock ahead.
- **Pixel path (33 stages, C_LAT 32).**
  1. Beam.
  2–8. Index pipe, line-buffer luma, 4-px box, etch nibble products.
  9. Index + etch.
  10. ROM addresses.
  11. ROM data (EBR). 12. Fabric copy.
  13. Decode, red key distance, brick threshold product.
  14. Keys and levels.
  15. Mix.
  16. Channel levels.
  17–18. Two low-passes.
  17–20. Vertical store (read with the pixel entering 17, written 3 pixels behind, `no_rw_check`).
  21. Vertical average.
  22–24. Colour ROMs. 25. Sums.
  26. Compose.
  27–30. Chroma boxes and luma [1 2 1].
  31. Luma 13/16. 32. Register. 33. Gate.
- **Stores** (19 EBR in the build):

  | Store | Shape |
  |---|---|
  | line buffer (camera luma) | 2048 × 8 |
  | colouriser | 512 × 32 |
  | bricks / streaks | 1024 × 8 |
  | vertical store | 1024 × 14 |
  | colour ROMs (red, cyan) | 2 × 256 × 32 |
  | row table, vr table, exp2 | 64 × 32, 64 × 8, 256 × 16 |

- **Contracts.**
  - Damier's generated avid.
  - One latency, C_LAT 32, in every mode.
  - Virtual 1080-line coordinates (SD shows the centre 4:3).
  - Colours in the hardware convention (U = Cr, V = Cb); `gable.py` writes the colour ROMs.
  - Luma pre-scaled 16/13 and capped at 940.
  - The chroma running sums snap back to neutral after 8 blank samples.
- **Verified.**
  - **GHDL at 720p60, decimation 1, black input, against `imodel.py`:** mean abs RGB 1.34 once the RTL is shifted
    4 px left (it sits 4 px right of its virtual position). Only row 0 differs, because the vertical store holds the
    previous frame's last line there.
  - This sim found a signed-narrowing bug in |y − 540| (rows above y 29 were wrong), fixed before the final build.
  - Osc and camera renders are in `cmp_final.png`.
  - Integer model against the still at 1080p: 4 × 4 region-mean grid within 19.6 levels (mean 7.7). Zone lit
    fractions are within ~0.1 (`cmpstat.py`).
  - `thin2.py` (a row 'on' between 'off' rows or the reverse, runs ≥ 24 px; 720p and 1080p, fields 0 and 23):
    - **0 at the defaults and at P12 100 %.**
    - P12 0 %: 0 at 1080p; 13 soft dark separations (≤ 85 px) at 720p.
    - Also listed under Deviations: Fan 1023 at 720p (up to 12 runs, ≤ 540 px), Strokes 1023 (≤ 10, ≤ 38 px),
      Tear 1023 (≤ 7, ≤ 80 px) and Osc (≤ 8, ≤ 115 px).

## Status
- **v0.1.0 built 2026-11-09 (router2), not flashed.** `out/rev_b/ron/heirloom/gable.vmprog`.

| Config | Seed | Post-route Fmax | LC | EBR |
|---|---|---|---|---|
| HD Analog | 1 | 82.67 MHz | 6870 / 7680 (89.5 %) | 19 / 32 |
| SD Analog | 1 | 78.90 MHz (Fmin 27) | 6836 | 19 |
| HD HDMI | 1 | 76.24 MHz | 6839 | 19 |
| SD HDMI | 1 | 80.62 MHz (Fmin 27) | 6837 | 19 |
| HD Dual | **2** (seed 1 missed) | 83.76 MHz | 6850 | 19 |
| SD Dual | 1 | 85.38 MHz (Fmin 27) | 6850 | 19 |

- iceunpack OK × 6, and the packed config carries the new labels and presets.
- **HD HDMI margin is thin** (76.24 MHz). An earlier build of the same design, before the one-line |y − 540| fix,
  gave 82.88 MHz on seed 1, so this is seed noise.
- **Rebuild:** `MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh gable`. If router2 stalls or misses, prefix
  `NEXTPNR_ROUTER="--router router1"`. dupin was not run, because the synth json is not kept.

## Deviations
- **Texture.** The strokes are a generated equivalent of the still's, not its exact strokes: fixed brick thresholds
  per (run, cell), streak cells and a per-run tear, all exactly periodic with the 52.6-row roll as in the clip.
  - The result is crisper, more regular and more symmetric than the soft camera capture.
  - The red flanks read less dense and less streaky.
  - The core's red / white zigzags are a 72-unit chevron ripple.
- **Asymmetry.** Below y 400 the still's right side is about 10 % wider than the left. The program draws the gable
  symmetric; the global fit preferred symmetry.
- **Red misregistration.** The still's red sits ~12 px right of the cyan; this is not drawn.
- **Cut for the thin-line rule:** the still's long left-edge streaks (a line-start hold), which made 1-row lines.
- **P12 0 %** is a low wide roof (pitch 0.35), not perfectly flat strata. Flat strata cut by the per-run tear made
  long 1-row slivers.
- **Remaining thin lines** at some extreme settings. Fan 1023 makes the top rows' slope cross zero, so flat strata
  there give up to 12 dark separations at 720p. The Osc and P12 0 % at 720p leave short soft ones. All are softened
  by the vertical [1 1]/2.
- **Edges.** The RTL picture sits 4 px right of its virtual position. The first output row is averaged with the
  previous frame's last line.
- **Resolutions.**
  - 720p shows the same picture as 1080p; 720p's vertical softening spans 1.5 virtual rows.
  - **SD shows the centre 4:3**: the gable is in view, but the outer rings and the flanks' outer parts are cropped.
- **Magenta** takes the alternative clip's colour family, but not its round arcs (S10 Arch gives those separately)
  or its green / blue blocks.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 loads at 100 % (initial_value 1023), and bend / element programs get a 25 % stronger camera at the top of the knob.
- **Bend.** K6 Etch adds the camera (or Osc) luma to the field index, so the picture bends the chevrons.
- **Change.** The per-field etch gain is g + g/4 (zone clock 170, straight from the serial product's slices), so ×1.25 at every position. At 100 % that is 598 rows of field per full luma, where it was 478.
  - c_eg ≤ 2558, or 3837 with the Osc's ×1.5, inside its 13 bits. The Osc centring product c_eg × 111 ≤ 426 k stays inside its 20 bits. The etch product ≤ 978 k stays inside its 21 bits.
  - The index wraps mod 2^20 as designed: the colouriser bands are periodic. Latency unchanged.
- **Render.** `.heirloom_work/rb_gable/k6b/k6b_cmp.png` (bear, 720p60 / 2, K6 100 %, glide bypassed in the scratch copies). The same torn strokes, the bands pushed further round the picture. At 100 % both old and new are dominated by the camera.
- **Build** v0.1.1, router1, all six seed 1. HD Analog 90.61, HD HDMI 86.03, HD Dual 85.49 MHz (worst HD 85.49). 6858–6886 / 7680 LC, 19 / 32 EBR. Not flashed.

## v0.1.2: HW-captured defaults (2026-11-19)

Ron dialled the look in on hardware (v0.1.1), captured with `./capture_preset.sh --defaults`:
K1 Fan 527, K2 Bands 657, K3 Strokes 337, K4 Speed 232, K5 Tear 538, P12 Pitch 729 (K6 Etch and S7-S11 unchanged).
The vmprog was repacked from the v0.1.1 bitstreams (only the settings block differs, 187 bytes), so timing, seeds and
LC are as in v0.1.1. Presets are unchanged.
