# Cupola — red pillars rolling up behind two breathing cupolas that cross in yellow X's

**v0.3.0 (2026-12-15): uniform Heirloom controls (bulk run), not flashed.** No per-program review: the bulk-run
rules decided each call.
| Was (v0.2.2) | Now (v0.3.0) |
|---|---|
| K1 Pillars, K3 Rows (the same law, x0.33 .. x3 both), HW defaults 778 / 853 | **K1 Pillars sets both** (the `pairs.txt` REAL pair, yolk pattern): the rows' glide (`s_g3`) reads K1 with the old Rows law, offset by S9. Label kept, as yolk / batwing kept theirs |
| K5 Dome (default 860) | **K3 Dome** (same law, glide and default). The pair freed K3, so Dome stays a knob (the draft had demoted it to an S9 switch) |
| K4 Roll | **K4 Speed** (label only; same law, default 644; no Ron note makes it hand-played) |
| S8 Colours Sunset / Lagoon (default Sunset) | **K5 Palette**, 10 steps: **Photo (= Sunset, default)** / Lagoon / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| K6 Etch | **K6 Camera** (label only; default already 1023) |
| S9 Lattice Single / Double | **S7 Lattice** (the set's symmetry slot, as the draft placed it; unchanged) |
| S7 Flip Off / On | **S8 Flip** (moved; unchanged) |
| (S9 freed) | **S9 Shape Short / Tall (default Short)**: Short puts the rows' exponent 61 / 256 octave above the pillars', the ratio of Ron's HW-dialled K1 778 / K3 853 (exponents 216 / 277), so **the default picture is unchanged** (to the glide's own +-2-count settle). Tall = one octave lower: the rows' step halved, half the rows, pillars twice as tall. The still's equal ratio ("Even") is not offered: only x1.18 from Short, too close to read as a flip |
| S11 Source default Video | **S11 default Osc** (TOML; Osc Bend already set it; no preset pins Video: "Photo" has no "Photo Osc" twin) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the lattice no longer lurches every 256 fields; same drift speed (no other use of `s_ot`) |

S10 Polarity and P12 Cupola are unchanged. Rows over K1 0 / 512 / 778 / 1023, x the still (pillars x0.34 / 1.00 /
1.84 / 3.24): Short x0.40 / 1.24 / 2.16 / 3.72, Tall x0.20 / 0.62 / 1.08 / 1.86. Short's top end is 61 / 256 octave
past the old K3 maximum; the rows' sequencer widths hold it (SD: `z_dr0` max 4232 of 13 bits, `c_dr` 512,072 of 20).
Short is +61 x 32 in the exponent's rounding constant (exact); Tall is a bit-select at zc 170 (`c_dr` = product / 2),
so the rows keep their full step precision and still scale about the centre line. The roll runs in table entries
per field, so tall rows roll faster in lines/s.

- **Palette steps 2..9** recolour the finished picture (the yolk block, luma band + warm side) at stages 21-24,
  between the colour matrix (p20) and the output box; black off the generated avid (it is the box's filter input,
  so the chroma running sums still snap back every blanking; `s_bah` moved to stage 24). Same 512 x 16 `C_KPAL`
  (snippet pasted unchanged into `cupola.py`, `post13 = True`; table identical to batwing's). Lagoon is the old
  switch's job (`s_rot`: RGB rotated before the matrix).
- **K5 decode** as yolk (`s_k5p` = K5 x 10, step = bits 13..10, hysteresis an eighth of a step, both ends excepted).
  The flags (`s_rot`, `s_kpon`) follow the step every clock, so they change in the field it latches. The default
  is index 0 (Photo), so no label-index start-up decode is needed.
- **Presets** (K5 and S9 set explicitly on all eight): Lagoon (old S8 Lagoon) -> **K5 154**; the rest K5 0. Old K5
  Dome -> K3: Arches 700, Bowls 850. Old S9 Lattice -> S7: Hourglass. Old S7 Flip -> S8: Bowls. Old K3 Rows dropped;
  S9 = the ratio nearest each preset's old rows exponent, which is **Short on all eight**: Photo, Arches, Hourglass,
  Bowls, Osc Bend exact (default rows); Lagoon (old K3 700, e 153) Short 277 (Tall 21), rows 124 / 256 octave finer
  than before; Fast Rows (old K3 900, e 315) Short 277, rows 38 / 256 octave coarser; Negative (K1 300 with the
  default rows, e 277) Short -111 (Tall -367): its rows now follow its K1 and are 1.5 octaves taller than before.
- **Latency unchanged, 28** (`processing_delay_clks` and `C_LAT` unchanged): the palette's four stages replaced the
  old gate-in stage (`s_y21`) and three of the four pure pad stages after luma 13/16 (`s_y25`..`s_y27`). The box's
  signals keep their names (`s_u23` is now stage 26, `s_y24` stage 27).
- **router1 duplicate-input shapes**: dupin 0 before and after (nothing to rewrite).
- **Cost** (standalone synthesis vs v0.2.2): LUT 4,029 -> 4,109 (+80), DFF 2,615 -> 2,658 (+43), CARRY
  1,489 -> 1,519 (+30), RAM 22 -> 24; `emulate_transparency` 1 -> 1 (the line buffer, read-before-write by design).
- **Build** (stock flow, router1, 8 configs, `./build_heirloom.sh cupola`, every config on seed 1 at the first
  attempt, 63-82 s each): HD Analog 87.09 / HD HDMI 87.09 / HD Dual 83.91 / HD Standalone 84.31 MHz; SD Analog
  82.01 / SD HDMI 81.75 / SD Dual 81.75 / SD Standalone 80.46 MHz; 6,649-6,871 / 7,680 LC (87-89 %); 24 EBR on HD
  Analog (28 on SD Dual). iceunpack OK x8; a fresh converter run is identical to the packed `program_config.bin`.
- **HD HDMI line-risk reading** (seed 1, same placement as shipped; a record only): `router1 hd_hdmi s1 Fmax 87.09 MHz
  | HDMI hs-clk -1.28 data -2.28..-0.29 | analog hs-clk +1.79 data -0.48..+1.57`.
- v0.2.2's hand-installed HD placements (HD HDMI router2 s22, HD Analog router1 s12) are gone: every config is now
  the builder's seed-1 route.
- Output: `out/rev_b/ron/heirloom/cupola.vmprog`; v0.2.2 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/cupola_v0.2.2.vmprog`.

**v0.1.1 built 2026-11-09, not flashed.** v0.1.1 lowers the camera's etch gain (1/16, was 1/4) and widens its
luma box (8 px, was 4), so the default Etch bends both X's smoothly instead of fraying them line by line. The Osc
keeps its v0.1.0 strength.

Heirloom (video phase), from the clip `WIN_20230907_00_18_59` at 5.5 s (`photos/vid/WIN_20230907_00_18_59_t5p5.png`).
A red and orange field of tall round-bottomed ovals ("pillars"), a dark-green band, a yellow band of circles crossed
by white arcs, and a green floor. Two big cupola cells cross in yellow X's, with magenta domes under a cream top
strip. In the clip the pillar rows roll up and the cupola breathes: the X opens into a V over an inverted V and closes
again. Presets are hand-written placeholders.

## v0.1.1 (2026-11-09, review fix)
- **Camera fraying.**
  - At v0.1.0's default Etch, the camera (selfie.jpg) frayed the right-hand X into ragged per-line jaggies. On
    hardware with a live camera that would read as tearing.
  - The camera's etch term is now 1/16 of the etch product (was 1/4), and its luma box is 8 px (was 4).
  - On the RTL render, the per-line jitter at the X's fell from 2.40 / 1.30 to 0.28 / 0.17 (right / left X). The bend
    is now gentle: a mean change of 3.9 RGB against no camera, down from 14.9.
  - K6 at 1023 still bends the picture strongly.
  - The gain was chosen from a model sweep on selfie.jpg (1/4, 3/16, 1/8, 1/16; 4- and 8-px boxes). Jitter tracked the
    gain, not the box, and 1/8 still frayed the right X.
- **Osc unchanged.** It is now 16x the camera. Its frame is within 0.97 mean RGB of v0.1.0's.
- **Rest unchanged.** The black-input frame is still bit-exact with `imodel.py`.
- **Cost.** +~90 LC (the 8-tap box). HD Fmax is now 79-85 MHz (v0.1.0: 90-97).

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_cupola/` (`notes.md`, `chans.py`, `contours.py`, `vfit.py`, `proto2.py`,
`imodel.py`, `sheet.py`, `thincheck.py`, `cmpfields.py`).
- **It is an RGB patch.** Split into R, G and B, the frame falls apart into three clean grayscale layers
  (`chans.png`):
  - **R: the pillar lattice.** Tall ovals with a period of 325 px (5.9 across, centres at 230 + 325 k), straight
    sides and round bottoms at y ~665. Below them come a dark band (665-775) crossed by thin ">"-shaped lines, a band
    of circles (radius ~88, centred on y ~870), and a dark band with thin arches (950-1080). This is one contour
    family of u1^2 + v(y): tall ovals where the V wave is flat, circles where it dips, zigzag lines where it is high.
  - **G: the cupola lattice.** Big cells with a period of ~940 px (2.04 across). The cusps, where the X's cross,
    are at x 535 and 1475 on row ~515.
    - Above the crossing the X arms are straight (0.53 px per line). Below it they run on until they meet a round
      floor at y 838 at the cell centre.
    - A bright V spike sits in the upper wedge (tip at y ~210), with a dark eye above it.
    - Inside, the cells carry a vertical ramp: G is 244 in the top strip, 95 at y 140, 11 at the crossing row,
      116 at y 760 and 244 below y 840.
    - So the cells are a diamond key (triangle H + triangle V), plus a V ramp, plus a floor bounded by a parabola.
  - **B: the domes.** A band between two parabolas of the distance d from the cell centre: the top edge at
    y = 17 + 5.2e-4 d², and the lower edge (the top of the red dome) at y = 127 + 2.2e-3 d². It fades out beyond
    d ~330 into streaks parallel to the arms. Two thin arcs run along y = 838 - 6.4e-4 d² and 50 lines lower: the
    white stripes. Every measured edge fits its parabola to a few px.
- **Palette** (k = 10, whole still):
  - red (246,19,4) 24.1 %, orange-red (249,61,5) 15.4 %, dark green (33,89,7) 10.6 %;
  - yellow (238,239,10) 10.1 %, green (24,241,20) 8.8 %, brown-orange (161,63,8) 7.8 %;
  - pink-magenta (241,92,212) 6.9 %, cream (224,227,205) 5.5 %, orange (239,138,18) 5.4 %,
    yellow-green (151,224,9) 5.4 %.

  Each colour is a channel sum: red = R, magenta = R + B, yellow = R + G, white = all three, dark green = half G.
- **Edges.** Every channel has the same horizontal step response: a sharp leading edge, an exponential decay to the
  right (tau ~23 px) and a black undershoot after falling edges. That is a horizontal high-boost with a gain of about
  2: the embossed shadows to the right of every line.
- **Texture.** Soft edges (~6-10 px) and faint horizontal line noise. There is no tearing.
- **Fit.**
  - R: a per-row Viterbi fit of v(y) with h = u1² and a binned profile, rms 34.6 on the 8-bit channel. It ships as
    the vR table and the P_R profile.
  - B and G are designed from the measured contours and column profiles. Every separable fit of G stalled at rms
    ~38.
  - Integer model vs still at the defaults: all ten palette colours are present, with shares within 0.4-6 points.
    The mean abs RGB is 31.1 and the 4x4 region means are within 3-23 levels.

## Motion in the clip
- 150 frames from 3.0 to 8.0 s were measured (`fr/`, `kymo.png`, `vshift.py`).
- **The R rows roll up.** The dark band moves from 665-775 (5.5 s) to 600-700 (6.0 s), 560-620 (6.5 s) and 520-560
  (7.0 s): about 120-140 lines/s. Row-mean cross-correlation gives 10-14 lines per 0.1 s from 3.1 to 5.3 s.
- **The cupola breathes.** The X at 5.5 s opens into a V over an inverted V, with a gap of ~80 lines at 6.0 s and
  ~160 at 6.5 s, and closes again by 7.0 s: a cycle of about 3 s. Meanwhile the domes sink (dome top from y 127 to
  ~240-300) and the cream top strip widens to ~110 lines.
- The horizontal structure is static.
- Across the clip Ron moved the vertical levels:
  - 0.5 s: the X pulled apart into a V over an inverted V;
  - 2.0 s: big round cells with blue rings;
  - 10.5 s: the cupola again, with a blue arc band.

  These became P12 (the X level), K5 (dome curvature) and K3 (rows).
- **The program:**
  - At the default Roll (701) the rows table advances 0.95 entries per field: 2.0 lines/field, 120 lines/s at 60 Hz
    (100 at 50 Hz).
  - A triangle LFO (170 fields = 2.8 s at 60 Hz) opens the X by up to ~170 lines, sinks the domes by up to 110 lines
    and widens the cream strip.
  - At power-up the frame is the still.
  - `cmp_motion.png` shows the integer model (bit-exact with the RTL) at +0.5, +1.0 and +1.5 s next to the clip's
    m-frames.

## What it does
1. **Oscillators.** Two horizontal phase accumulators: the pillars (325 px) and the cupolas (940 px), each folded to
   u (0 at a cell centre, maximum at the cusp).
2. **R.** R = P_R(u1² + vR(y)). vR is a 512-entry line table indexed by the rows phase, which is scaled about the
   centre by Rows and rolled by Roll.
3. **G.** G = Gbg(y) + GX(Fd) + GF(t3):
   - Fd = u2 + 0.545 |y - 515| - lev: the diamond, whose 1.0 contour is the X;
   - t3 = y - 838 + 0.137 D2, with D2 = u2² / 256 x Dome: the floor;
   - GX holds the X ridge, the wedge and the V spike, GF the floor's bright band.
4. **B.** B = min(key(y - 17 - 0.109 D2), key(127 - y + 0.469 D2), fade(u2)) + BA(t3) + BX(Fd) gate(y) + top strip:
   the dome band, the white arcs and the cusp streaks.
5. **High-boost.** Per channel, a one-pole low-pass (tau 32 px at 1080, 24 virtual px at 720p, 32 at SD, restarted
   at each line), then out = s + 2 (s - lp), clamped.
6. **Colour.** Colours (RGB rotation) and Polarity, then the BT.601 matrix as three per-channel ROMs. Luma is
   pre-scaled 16/13 and capped at 940.
7. **Output.** Chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 and luma 13/16, then the blanking gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Pillars | the oval columns: x0.33 (2 fat pillars) .. 5.9 across (512, the still) .. x3 (~17 thin) |
| K2 Cupolas | the cupola cells: one giant cell (0) .. 2.04 across (512) .. ~6 narrow cells with X's (1023) |
| K3 Rows | the pillar rows' vertical frequency x0.33 .. x3: long pillars (0) .. the still (512) .. stacked rows of circles and dark bands (1023) |
| K4 Roll | bipolar (+-8 deadband, square law): the rows roll up (+) or down (-); 701 = the clip's 120 lines/s; full = ~15 lines/field |
| K5 Dome | the curvature of the domes, the floor and the white arcs: flat bands (0) .. the still (512) .. deep narrow domes and steep arcs (1023) |
| K6 Etch | how far the camera bends every contour (pillars, X, floor and domes): 0 .. strong (square law); 200 = a gentle, smooth bend; the Osc bends 16x as far |
| S7 Flip | Off (the still) / On: upside down, so the domes hang as bowls and the floor becomes a ceiling |
| S8 Colours | Sunset (the still) / Lagoon: RGB rotated, giving blue domes, a magenta lattice, cyan caps and a red floor |
| S9 Lattice | Single (the still) / Double: the X lattice at twice the density (4 X's), the domes unchanged |
| S10 Polarity | Positive (the still) / Negative: every channel inverted, giving a cyan field, blue X's, green domes and a magenta floor |
| S11 Source | Video / Osc |
| P12 Cupola | the X level (glided): 0 = the X's pulled apart into separate arches (a V at the top, an inverted V at the floor); 507 = the still's crossing; 100 % = the cells pinched into ")(" hourglass windows. The breath LFO rides on top |

## Video
- **Video mode (the default).** Camera luma, as (Y >> 2) - 16 from a one-line buffer, box-filtered over 8 px, is
  multiplied by the Etch gain and scaled 1/16. It is added to three things: the R coordinate, the X coordinate Fd,
  and (/4) the floor and dome coordinates.
  - The pillars, X arms, floor and domes bend gently around the picture, with no per-line fraying at the default
    (`cmp_final.png`, bottom).
  - K6 raises the bend to a strong one.
  - With no input, Video mode is the still.
- **Osc mode.** A drifting 640 x 540 virtual-px triangle lattice, centred on its mean, feeds the same path at 16x the
  camera's gain. At the default Etch the X arms kink into the lattice and the pillars wave.

## Engine
- **Per-field sequencer** (vblank zone):
  - one serial shift-add multiplier (32-bit) with 14 slots, the slot decoded two clocks ahead and the operands
    pre-muxed;
  - the shared glide on K1, K2, K3, K5, K6 and P12.
  - Per field it computes:
    - the two phase steps (K1 / K2, 1/8-octave exponents) and their start phases (fixed at the screen centre);
    - the rows step and its start, scaled about the centre and rolled;
    - Roll² and the roll; the dome gain; Etch²;
    - the X level (P12) and the breath LFO terms.
- **Per-line engine.** It is kicked at each line start and computes the NEXT line in ~7 clocks:
  - the virtual line (1079 - y for Flip) and |y - 515|;
  - the Fd, t3, t1 and t2 line terms and the cream strip;
  - two reads of the line table: the rolled vR and the static Gbg, Bbg and gate.
- **Pixel path (20 stages):**
  1. beam;
  2. folds;
  3. squares, the 8-tap luma box (a balanced adder tree);
  4. dome product, the R and X sums, the etch product;
  5. D2g clamp, etch (camera 1/16, Osc x1), fade;
  6. parabola terms, the coordinates with the etch;
  7. t3 / t1 / t2, the R and X ROM addresses;
  8. floor ROM address, the dome keys;
  9-10. ROM data to fabric, the band minimum;
  11-12. channel sums and clamps;
  13. boost low-pass;
  14. edge;
  15. boost;
  16. Colours / Polarity, matrix addresses;
  17-18. matrix ROM data to fabric;
  19. Y / Cr / Cb sums;
  20. luma 16/13 and clamps.

  Then the shell's output conditioning (stages 21-29).
- **Stores** (22 EBR):

  | Store | Shape | EBR |
  |---|---|---|
  | line table (vR, Gbg, Bbg, gate) | 512 x 32 | 4 |
  | R profile | 512 x 8 | 1 |
  | X profile (Gx, Bx) | 512 x 16 | 2 |
  | floor profile (Gf, Ba) | 512 x 16 | 2 |
  | matrix shares (R, G, B) | 3 x 256 x 32 | 6 |
  | line buffer | 2048 x 8 | 4 |
  | chroma 8-back ring (`no_rw_check`) | 256 x 20 | 2 |
  | C_LAT sync ring (`no_rw_check`) | 256 x 3 | 1 |
- **Contracts:**
  - the generated avid;
  - one latency, C_LAT 28, in every mode;
  - virtual 1080-line coordinates (SD shows the centre 4:3, the same geometry);
  - colours in the hardware convention (U = Cr, V = Cb);
  - the chroma running sums snap back to neutral after 8 blank samples (resync); the boost low-pass restarts at
    every line.
- **Verified:**
  - GHDL at 720p60, decimation 1, black input:
    - the v0.1.1 default frame (`rtl11_black.png`) is **bit-exact with `imodel.py`** (100 % of pixels at fields = 3);
    - in v0.1.0, a second capture 3 fields later was also bit-exact (fields = 6). 49 % of the pixels changed; the rows
      moved 2 virtual lines per field.
  - v0.1.1 Osc and camera frames: `rtl11_osc.png`, `rtl11_cam.png`.
  - `sheet.png` (K6 row on the camera) and `presets.png` are rendered from the model.
  - `thincheck.py`: 0 single-row runs of 24 px or more at the defaults, at P12 0 / 100 %, Rows 0 / 1023, Dome 0 / 1023,
    Flip, Double and Cupolas 1023, at four phases, at 720p and 1080p.
  - `dupin.py` reported 0 duplicate-input cells on v0.1.0's netlist.
- **Bug found by the v0.1.0 sim:** `unsigned(3 bits) + 8` wrapped to 3 bits, so the dome gain was 0 and the domes were
  flat. It is fixed by resizing before the add.

## Status
- **v0.1.1 built 2026-11-09 with ROUTER1; all six configs on seed 1. Not flashed.**
- Post-route Fmax (MHz):

  | Config | Fmax |
  |---|---|
  | HD Analog | 81.80 |
  | SD Analog | 83.96 |
  | HD HDMI | 84.76 |
  | SD HDMI | 84.31 |
  | HD Dual | 79.35 |
  | SD Dual | 84.31 |

- 6,647-6,667 / 7,680 LC (86.8 %), 22 / 32 EBR. iceunpack OK x6. The packed config carries the labels and presets.
- Output: `out/rev_b/ron/heirloom/cupola.vmprog`.
- Rebuild: `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh cupola`.
- v0.1.0 (same day): router1, all seed 1, 89.98-98.39 MHz, 6,563-6,579 LC.
- Presets are hand-written. Capture Ron's looks with `./capture_preset.sh`.

## Deviations
- **G and B are designed, not fitted.**
  - The X arms are straight diamond contours, slightly wider (~50 px) and brighter yellow than the still's softer
    orange arms.
  - The V spike is a filled V rather than the still's narrow spike with an eye.
  - The lower wedge's dark slits are not drawn.
- **One cell centre (x 1005) for G and B.** The still's B centre is 25 px to the right of G's.
- **R is the fitted table.** The pillars, circles and dark bands are in place, but the thin ">"-shaped zigzag lines in
  the dark bands are faint, and the pillar column at each cusp has no special outline.
- **Bottom arcs.** They are thin lavender / cyan arcs; the still's are broader white bands.
- **Rolling.** The rows table is one frame of the still repeated, so it has a seam. As it rolls, the oval region
  reaches the bottom of the frame and turns the floor yellow for a few seconds per cycle. The clip's floor stays
  green with yellow arches.
- **Breath.** The breath is a fixed triangle LFO, not the clip's irregular hand movement.
- **Osc.** The Osc lattice is velvet's (640 x 540 virtual px), not a feature of the clip.
- **Camera.** The default camera bend is deliberately gentle (v0.1.1), about a quarter of v0.1.0's.
- **Resolutions.**
  - 720p matches 1080p.
  - SD shows the centre 4:3: the same two X's, round domes and circles. The boost's shadow is 32 virtual px at 1080
    and SD and 24 at 720p.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 200 -> 512 (v0.1.2). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

- **Ron:** the camera effect at K6 = 100 % 25 % stronger (bend / element programs); the orchestrator set K6's default to 100 % (initial value 1023) and the version to v0.1.3.
- **Classification.** **BEND**: K6 Etch bends every contour (pillars, X, floor, domes) by the camera luma.
- **Change.** The etch gain's constant in the serial product is 146 (was 117), so c_g6 = k6^2 x 146 >> 21 runs 0 .. 72 (was 0 .. 58). c_g6 is 7 bits; the etch product stays within its 15 bits (max 9144). The Osc shares the gain (still 16x the camera). Per-field arithmetic only; the latency is unchanged.
- **Look.** Old against new at K6 = 100 % (bear, 720p / 4, K6 glide bypassed in the scratch copies): `.heirloom_work/rb_cupola/k6b/k6b_cmp.png`. The same picture with a stronger camera bend; no wrap or garbage.
- **Build (v0.1.3):** router1, all six configs on seed 1 (`.kinetic_work/tools/k6build.sh heirloom cupola`). Post-route Fmax: HD Analog 85.72, HD HDMI 85.68, HD Dual 79.74 (worst HD 79.74), SD Analog 83.86, SD HDMI 83.91, SD Dual 82.18 MHz. Up to 6688 / 7680 LC.

## v0.2.0: Ron's preview notes (2026-11-20)

Ron (Heirloom Preview Queue, rework on v0.1.1): "why do the controls seem so stepped/choppy? would be a cooler program
if smoothed out".

**Why.** The four size knobs were turned into exponents in 1/8-octave steps before use, so each had only ~25 distinct
values over its whole travel and the picture jumped 9-12 % at a time. The rolling rows also moved through their line
table in whole entries (~2 virtual lines, more when K3 stretches the rows), so slow rolls ticked.

- **K1 Pillars, K2 Cupolas, K3 Rows:** exponents now in 1/256 octave (26 x 32 / 1024 per count for K1 / K3,
  24 x 32 / 1024 for K2) with a continuous mantissa (256 + f) / 256 in the same serial product and the same octave
  shifts. Every knob count changes the scale (~0.07 % per count). At 512 the exponent is 0, so the default is exact.
  The mantissa is linear within each octave (at most 6 % from a true 2^x mid-octave); it is continuous and monotonic.
- **K5 Dome:** the dome gain is 128 (256 + f) / 256 x 2^s from a 1/256-octave exponent (was (8 + m) / 8, 1/8 octave),
  same range 32 .. 511.
- **Rows motion (K4 Roll, K3 Rows):** the line engine reads the rolled rows table at entries n and n + 1 and lerps
  them by the top 8 bits of the phase fraction (a serial shift-add over 8 idle line-engine clocks, ~40 LC), so the
  pillar rows roll and stretch smoothly at every speed.
- **K4 Roll** now goes through the shared glide (was read raw), so the roll speed eases instead of following pot noise.
- **K6 Etch:** the etch gain has 2 more fraction bits (Q2, 0 .. 291), so the camera bend grows smoothly from zero
  instead of in 1/72 steps; same top end (camera and Osc within 1 %).
- **Unchanged / still stepped:** P12 and the breath move the X level and the domes in whole lines (1 line per step,
  which reads as smooth at 1080). The switches are instant look-flips by design.
- No sim (build-first); the default frame should be identical to v0.1.3 except the rows lerp (the still's row
  table is now sampled between entries as the rows roll).
- **Build** v0.2.0, router1, all six seed 1: HD Analog 80.33, HD HDMI 81.75, HD Dual 79.79 MHz (worst HD 79.79);
  SD 82.18 / 84.96 / 84.71 MHz. 6893–6915 / 7680 LC (90 %, +~210 for the lerp, the finer mantissas, the K4 glide
  channel and the wider etch product), 22 / 32 EBR; iceunpack OK ×6. Not simulated, not flashed.
  v0.1.3's VHDL, TOML and vmprog are in `.heirloom_work/rb_cupola/` (`cupola_v013.*`).

## v0.2.1: HW-captured defaults (2026-11-20)

Ron flashed v0.2.0 (the smoothed controls), dialled the look in and captured it with `./capture_preset.sh --defaults`:
K1 Pillars 778, K2 Cupolas 688, K3 Rows 853, K4 Roll 644, K5 Dome 860, P12 Cupola 330 (K6 Etch and S7-S11
unchanged). The vmprog was repacked from the v0.2.0 bitstreams (only the settings block differs, 201 bytes), so
timing and seeds are as in v0.2.0. Presets are unchanged.

## v0.2.2: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`N - x` becomes `x - N`); the GHDL simulator
is correct, so sims showed the intended picture. Audit list: `.heirloom_work/ghdl_sub_check/fix/lists/cupola.txt`.

**Site fixed:**
- **Line 709, S7 Flip.** The line engine's virtual line is 1079 − y; it is now `to_signed(1079, 13) - v_y`. It had
  built as y − 1079, negative on every line.
- **Was on hardware:** Flip On gave a washed-out cream / aqua screen.
  - The cream top strip covered the whole frame (G clamped, B +191).
  - The pillars showed as white against aqua stripes.
  - There were no domes and no floor.
  - The static G / B table was read unflipped and shifted, and the X diamond had a 512-line sawtooth.
- **Now:** Flip works as designed. The domes hang as bowls, the floor becomes a ceiling and the cream strip moves to
  the bottom.
  - The line geometry under Flip is the unflipped picture mirrored. That includes line 714's behaviour, which is
    part of the approved look.
  - The "Bowls" preset (Flip On) now shows this rather than the washed-out screen.

**Remaps:** none. Flip defaults Off; Ron's captured defaults (v0.2.1) are unaffected.

**Left as-is on purpose** (in Ron's captured default look): line 714 (the X arms' dy) and line 821 (the dome fade).
`scan.py` still lists both.

**Build:** router1, all six on seed 1 (log `.heirloom_work/ghdl_sub_check/fix/logs/cupola.log`).
- Builder Fmax (MHz): HD Analog 82.99, SD Analog 82.18, HD HDMI 81.75, SD HDMI 84.31, HD Dual 82.13, SD Dual 85.68.
- 6,910–6,924 / 7,680 LC (90 %), 22 / 32 EBR. iceunpack OK ×6.
- **Shipped HD placements** (hand-installed, see skew below):
  - HD HDMI router2 s22, 79.83 MHz.
  - HD Analog router1 s12, 82.18 MHz.
  - HD Dual builder s1, 82.13 MHz.
  - Worst shipped HD: 79.83 MHz.

**HD HDMI skew.**
- v0.2.1 shipped the v0.2.0 builder bitstreams (router1 s1 on all six). No pin-skew screen had been run.
- The v0.2.2 builder's HD HDMI router1 s1 sat at **−0.37** / ≤ −1.84, a negative HSYNC, so it could not ship.
- **Screen:** hd_hdmi router1 + router2 seeds 1–40, 75 routed (5 router2 timeouts), 74 timing-clean, 3 in the window.
- **Installed HD HDMI router2 s22: +1.49 / ≤ −0.97, 79.83 MHz.**
- **Spare:** router2 s34 (+1.25 / ≤ −0.72, 81.84 MHz) in
  `.heirloom_work/rb_cupola/skew/cupola_v022_spare_hd_hdmi_router2_s34.vmprog`.
  - Also in the window: router2 s21 (+1.40 / ≤ −0.84, but only 75.40 MHz).
- **HD Analog:** s1 (+1.32 / ≤ −0.19, data too late) → **router1 s12 (−0.40 / ≤ −0.91)**.
- **HD Dual:** s1 (−0.25 / ≤ −0.67) kept.
- **Backups:** the v0.2.1 VHDL, TOML and vmprog are in `.heirloom_work/rb_cupola/cupola_v021.*`.
- **Rebuilding:** a builder rebuild re-routes seed 1. Re-run `install.sh cupola router2 22` and
  `install.sh cupola router1 12 hd_analog` afterwards.
