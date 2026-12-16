# Butterfly — a magenta kaleidoscope of pinched lenses, hearts and nested blue diamonds

**v0.5.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run, no per-program review: the bulk-run
rules decided each call.
| Was (v0.4.0) | Now (v0.5.0) |
|---|---|
| K1 Columns (H rate), K2 Rows (V rate), both x0.25 .. x8, default 512 | **K1 Columns sets both** (the `pairs.txt` REAL pair, yolk pattern): the rows' exponent reads K1's glide with the same law, so the cell keeps the still's shape at every K1; 512 is still the still. Label kept, as yolk / tatter kept theirs. K2's glide channel is gone (the rows use `s_g1`) |
| K5 Rings (default 512) | **K2 Rings** (same law, same glide, same default) |
| S9 Palette Magenta / Ember | **K5 Palette**, 10 steps: Photo (= Magenta) / **Amber** (= the old Ember, renamed so it doesn't clash with the shared Ember at step 7) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| (S9 freed) | **S9 Shape Even / Tall** (default Even): Tall = the rows' rate one octave down (the kyl constant 31987 -> 15994), so the butterflies are twice as tall; the ratio the shared knob gave up stays one flip away |
| K4 Flap | **kept, not renamed Speed**: Ron made it a hand-played wing position in v0.3.0 ("make it a performance control rather than animation"; no LFO since then) |
| K6 Bend | **K6 Camera** (label only; same law, default 1023) |
| S11 Source, default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the Osc lattice no longer lurches every 256 fields; same drift speed (`s_ot` has no other use) |

K3 Hearts, S7 Echo, S8 Mix, S10 Twin (not a plain mirror: the heart field at twice the H rate, so S7 / S10 stay put) and
P12 Wings are unchanged. The Controls table further down predates this pass.
- **K6 (flag: look at it on hardware).** K6 sets the per-field bend gain on the line-buffer value: the smoothed camera
  luma in Video, the drifting Osc lattice in Osc (16x the camera gain, saturating at 255 from K6 ~362). One law, two
  sources, and the only control that bends the picture in Osc, the new default; camera-only would leave it dead in
  Osc, so per the rule-4 exception it keeps the whole job and is only renamed. In Osc it acts on its bottom ~35 % only
  (as before); at the new defaults (Osc, Camera 100 %) the program opens on the strongest Osc ripple.
- **Shared palette steps (2..9), keyed on the index, not on luma.** Butterfly's own palettes span only luma bands
  2..17 of the yolk law (the still's lens interiors would sit between A and the accent, the darks never reach the
  ground), and the design is at 95 % LC, so a 4-clock recolour block (~+150 FF, +4 latency) was the wrong fit. The
  palette index |g| (0..63; the ROM's 64..127 saturate, read as 63) that addresses the Photo / Amber ROM also
  addresses `C_BF_KPAL` (512 x 16, 2 EBR: step slot & |g|), read at the same stages (16 address, 17 EBR, 18 fabric
  copy) and selected in the compose (19). The table comes from the K5 snippet pasted unchanged into `butterfly.py`
  (`KPAL`, `kpal_hw10`: the same luma-sorted ramps, word format and `post13` law as `C_KPAL`; `C_KPAL` itself is not
  emitted): |g| 20 (the Photo palette's darkest entry) = the darkest colour of both ramps; the blue line |g| 0 = the
  cool ramp 3/4 of the way to its middle colour (darker than the lenses, as in the photo; at the full middle Ultra
  and Terra paint bands and lenses one colour); saturated magenta = the top of the warm ramp; t continuous (64
  colours per palette). Off-avid colour (the boxes' snap-back): the palette's black on Photo / Amber as before,
  black on the shared steps.
- **K5 decode** as yolk (`s_k5p` = K5 x 10, step = bits 13..10, an eighth-step hysteresis with both ends excepted).
  The step flags (`s_pal`, `s_kpon`) are set from the new step in the same field it latches. Default is label index 0
  (Photo), so no load-time index rule.
- **Presets.** Photo: **S11 = Video** (a photo-themed preset; it stays the camera-bent still). Echo Ember: S9 Ember ->
  **K5 154** (Amber, step 1's centre; the preset keeps its name, as herringbone's Ember Fan did). Interfere / Small
  Hearts: K5 Rings 700 / 800 -> **K2**. Twin Swarm (K1 664 = x1.85 across): K1 now also sets the rows, so it gets
  **S9 Tall** (rows x0.93, nearest its old x1.0; Even would be x1.85); logged in `presets_to_redial.txt`. The rest
  load on Osc.
- **Latency unchanged: 24** in every mode (`processing_delay_clks = 24`).
- **Hearts offset `c_off` rewritten (bit-exact).** dupin found one duplicate-input LUT (pre-existing in v0.4.0): the
  sign-extended `5 d3` / `3 (p - 512)` terms. Now `(lfb + 4096) - 5 u - 3 p` on zero-extended operands (u = d3 + 512
  by flipping bit 9, lfb + 4096 = offset binary), checked exhaustively (8.46 G cases, 0 mismatches:
  `.heirloom_work/uniformity/rollout/butterfly_work/offcheck.py`). The first build then missed HD Standalone (68.14 MHz;
  HD HDMI 76.58): the critical path was this cone, three adds and the clamp in one zone clock. The one restructure:
  one add per zone clock (339: 5u and 3p; 343, 344: the subtractions; 345: the clamp; all before the line engine
  reads it at zc 600). dupin on the final netlist: 0.
- **Cost** (standalone synthesis against HEAD v0.4.0): LUT 4,052 -> 4,085 (+33), CARRY 1,293 -> 1,318 (+25), DFF
  2,786 -> 2,868 (+82), RAM 20 -> 22. `emulate_transparency` 1 -> 1 (the line buffer, pre-existing; `C_BF_KPAL` is a
  ROM).
- **Build** (stock flow, router1, 8 configs, `./build_heirloom.sh butterfly`): HD Analog 92.36 / HD HDMI 94.63 /
  HD Dual 94.11 / HD Standalone 93.68 MHz; SD Analog 91.05 / SD HDMI 89.87 / SD Dual 79.90 / SD Standalone 87.61 MHz.
  6,978-7,210 / 7,680 LC (91-94 %); 22 EBR on HD Analog (26 on SD Dual). Seed 1 except **HD Standalone: seed 1
  stalled (the core's Standalone self-add), passed on the stock fallback seed 2**. iceunpack OK x8; a fresh converter
  run is identical to the packed `program_config.bin`. vmprog `out/rev_b/ron/heirloom/butterfly.vmprog` (615,374
  bytes); v0.4.0 archived as `out/rev_b/ron/_archive/heirloom_2026-12-15/butterfly_v0.4.0.vmprog`. The v0.4.0 HD HDMI
  / HD Dual skew re-seeds below are superseded: this build ships the builder's seeds.
- **HD HDMI reading** (builder's router1 s1, record only): 94.63 MHz | HDMI hs-clk +0.53, data -1.90..-0.89 | analog
  hs-clk +1.29, data -0.60..+1.06; same as shipped.

**v0.1.1 built 2026-11-10, NOT flashed.** v0.1.1 makes the camera bend the rings smoothly. The default Bend is a
quarter of v0.1.0's, and a vertical + horizontal IIR filter smooths the camera luma. The Osc flip is unchanged.

Heirloom (video clips), from the still `photos/vid/WIN_20231008_20_41_21_t0p5.png` (clip `WIN_20231008_20_41_21`,
8.5 s; triage: "magenta/blue/black kaleido butterfly"). The still is a mirrored lattice:
- big magenta lenses pinched at dark X crossings;
- a blue band bowed over and under each lens;
- a hot-magenta heart above and below every X (tip at the X, notch toward a nested blue diamond);
- blue arcs bracketing the diamonds, and a bow-tie glow between the arcs.

Presets are hand-written placeholders.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_butterfly/`: `notes.md`, `axes.py`, `edges.py`, `palfit1.py`, `tabfit2.py`,
`fproto.py`, `imodel.py`.
- **Lattice.** Mirror axes by flip-correlation:
  - x = 520.5, 990.5 and 1460.5, an H period of 940 px (2.04 across);
  - y = 256.5, 517 and 781, a V period of 524.5 lines (2.06 down).

  The fundamental cell is 470 × 262 px, mirrored four ways. In cell coordinates (u from the X column, v from the
  lens row):
  - the X point is (0, 0);
  - the lens centre is (470, 0);
  - the diamond is (0, 262);
  - the glow is (470, 262).
- **Palette.** One colouriser over a signed level g, symmetric in sign: |g| = 0 is blue (0, 41, 171), 1 is
  black-navy (3, 10, 58), then a red-and-blue ramp up to clipped magenta (255, 0, 255) at |g| ≥ 2.45. It has 26
  entries, measured on the lens columns where the field is known exactly.
- **Lens field F1.** All the lens contours are one pencil of curves through the X point:
  - the lens edge is |v| = 134 sin(π u / 940), to ±2 px;
  - the blue band is the same curve scaled, |v| = 174 sin(π u / 940).

  So F1 = 5.75 ln(v / (174 sin(π u / 940))). Lens edge t = 134, blue band 174, glow edge 224 (symmetric in ln t:
  −0.261 / +0.253). The patch: a rectified H sine and a V triangle into a divider / polar converter.
- **Ring field F2 (hearts, diamonds, arcs).** A ring system around the heart lobes.
  - The best analytic fit, a tilted ellipse about (59 warped px, 119), gets the heart outline to 6.7 % rms and the
    blue ring to 7.8 %. Its far field puts false rings across the lenses.
  - So F2 was measured from the still instead: a 33 × 17-node bilinear table over the cell. It was least-squares
    fitted to the inverted palette where F2 shows, with |F2| inequality constraints where F1 hides it.
- **Composition.** |g| = min(|F1|, |F2|): whichever field is nearer its blue line wins, like a "darker wins" mix of
  two colourised layers. This one rule explains:
  - the chevron where the lens band meets a ")" arc;
  - the diamond, where four heart ring systems meet;
  - the glow: F1's positive side (the bow-tie edge) cut to points by F2's arcs.
- **X arms.** F1's black / blue / black bands squeeze into a wedge that the camera blurred to a 20 px dark-purple
  arm, lighter at the crossing: R 116 at r = 20, 91 at 40, 45 at 80, 5 at 140 px.
- **Detail.**
  - The diamond's blue ring is at 60 px (square, L1).
  - The purple bump on the diamond row (u 130, R 53) is the saddle between a heart and its mirror below.
  - The ")" arcs cross the diamond row at u = 205 and bulge to u = 250.

## Motion in the clip
- **The patch never moved.** The m-frames (−0.5 / +0.5 / +1.0 / +1.5 s) and all eight strip frames differ from the
  still by 0.5–0.9 grey levels (compression noise), with a best shift of 0 px.
  - Frames re-extracted across the whole 8.5 s clip (0.2, 2.5, 4.0, 5.5, 7.0, 8.3 s) differ by 0.55–0.58.
  - No knob was turned, and the clip has no other looks of the patch.
- **What the program does.** At the defaults it holds the still, as the clip did (K4 Flap = 0). Motion comes from:
  - the camera;
  - the Osc in Osc mode: a lattice drifting at 75 px/s;
  - K4, the logical moving part: a wing beat. A triangle LFO (0.53 s per cycle at full, 3.2 s on the Wingbeat
    preset) opens the lenses (t0 × 1.41) while the hearts shrink (+0.8 palette units), then reverses.

## What it does
1. **Coordinates.** Per pixel, a 24-bit H phase; per line, a 24-bit V phase. Both are folded to 15-bit cell
   coordinates u and v, in virtual 1080-line units. The cell scales with K1 / K2.
2. **F1, the lenses.**
   - L = ln v − ln sin(π u / 940) − ln t0, in Q8 natural-log units.
   - ln v comes from a 512-entry ROM, per line. −ln sin comes from a 1024-entry ROM, per pixel.
   - F1 = k1 · L, with k1 = 0.587 G per Q8 at the photo. G units are 26.12 per palette unit.
3. **F2, hearts / diamonds / arcs.**
   - Per line, the line engine lerps the two table rows bracketing v across all 33 columns. It adds the Hearts
     offset, applies the Rings gain, and writes {row, next − row} into a ping-pong block RAM.
   - Per pixel, F2 = row(i) + d(i) · fu.
4. **Camera.** The camera luma is smoothed, then m = luma · gain is added to both fields, so the contours bend
   around the picture. Smoothing:
   - Vertically, a recursive filter on the line-buffer write: f = (previous line's f + new) / 2.
   - Horizontally, a recursive filter on the read: h += (f − h) / 4.

   Osc mode feeds its lattice through the same path at 16× the gain, centred so it bends both ways.
5. **Knot.**
   - r ≈ max + 3/8 min of (u, v) in cell px, and f = 1 − r / 280.
   - The arm level is gl = 1.5 + 0.95 · min(1, r · |F1| / 512); in the RTL, 39 + min(24, r · |F1| >> 9) G.
   - g1 = Ac + f · (gl − Ac), where Ac = min(|F1|, 4.0).
6. **Mix.**
   - Darker: |g| = min(g1, |F2|). Interfere: |g| = |g1 − |F2||.
   - Echo folds |g| with a 128 G (4.9-unit) period, two cycles.
7. **Output.**
   - Palette ROM: two palettes of 128 entries.
   - Y, U and V go through two [1 2 2 2 2 2 2 2 1]/16 boxes (the still's softness and the HD HDMI bar fix).
   - Then luma 13/16 and the blanking gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Columns | the H oscillator: butterflies across, ×0.5 (one giant lens) .. ×1 (2.04, the still, 512) .. ×3 (six across); the cell keeps its shape |
| K2 Rows | the V oscillator: butterfly rows, ×0.5 (tall diamonds, one lens row) .. the still .. ×3 (flat lenses stacked six deep) |
| K3 Hearts | the hearts' size (F2 offset, ±2.5 palette units, ±8 deadband): small lobes wrapped in extra rings (0) .. the still (512) .. hearts swallowing the diamonds, which shrink to dots (1023) |
| K4 Flap | (v0.3.0: performance; v0.4.0: range doubled) the wing position, sine-like curve, 2-stage glide: 0 = folded (lenses x0.50, hearts +1.6 units) .. 512 = the still (±8 deadband) .. 1023 = open (lenses x2.0, hearts −1.6 units); no LFO |
| K5 Rings | band weight of every ring, lens bands and heart rings together (gain on both fields, ×0.54 .. ×2.46): wide soft bands (0) .. the still (512) .. hairlines between flooded magenta (1023) |
| K6 Bend | how far the smoothed camera (or the Osc) bends the rings, square law: 0 .. 217 G per full luma; the default 224 (gain 6/128) bends the bands as clean curves; 600 a strong bend; 1023 shreds the rings into the picture |
| S7 Echo | Off (the still) / On: every magenta field repeats the ring sequence (lens interiors go dark with magenta outlines) |
| S8 Mix | Darker (the still: the field nearer its blue line wins) / Interfere (the difference of the two fields: blue lenses, star-shaped hearts) |
| S9 Palette | Magenta (the still) / Ember (amber fields, teal bands, black) |
| S10 Twin | Off / On: the heart / diamond field at twice the H rate, so hearts and diamonds also sit on the lens columns |
| S11 Source | Video / Osc |
| P12 Wings | lens width (t0 = 35 .. 855, exponential) with heart size (+1.5 .. −1.5 units): 0 % = closed slivers striped by their bands, small hearts in dark spines; 50 % = the still; 100 % = wings flooding the frame, hearts merged into the glow, the X crossings turned into spiky stars |

## Video
- **Video mode (the default).**
  - Camera luma, taken as (Y >> 2) − 16, is smoothed by the two recursive filters (vertical, then horizontal),
    multiplied by the K6 gain and added to both fields. The lens bands and heart rings bend around the picture.
  - With no input, Video mode is exactly the still.
  - At the default Bend (224, gain 6/128) the selfie bends the bands gently. The lens bands, hearts, diamonds and
    arcs stay clean curves, with no per-line tearing.
  - The bend grows with the square of the knob; full Bend shreds the rings into the picture.
- **Osc mode.**
  - The shell's 2-D triangle lattice (640 × 540 virtual px, drifting 75 px/s) feeds the same path at 16× the camera
    gain (98/128 at the default Bend, as in v0.1.0), with its mid level subtracted, so it pushes the contours both
    ways.
  - At the defaults the lenses ripple and the diamonds and glows warp: an unmistakable flip that keeps the patch.
  - Every video control stays live in Osc mode.

## Engine
- **Per-field sequencer (vblank zone).** One serial shift-add multiplier, 16 slots, with operands pre-muxed. A
  shared glide for K1, K2, K3, K5, K6 and P12 (1/8 of the gap per field). An exp2 ROM. Per field it computes:
  - the H phase step and line-start phase, 8 px ahead to cancel the output boxes' delay;
  - the V step and line-0 phase;
  - k1 and the F2 gain;
  - ln t0, from P12 and the flap LFO;
  - the Hearts offset, from K3, P12 and the LFO;
  - the camera gain, the Osc centring and the LFO step.
- **Per-line engine.** Kicked at each line start, and once in the zone for line 0. It computes the NEXT line in
  about 80 clocks, so it fits SD's 858-clock line:
  - fold v, then read ln v and the knot's v distance;
  - read 33 × 2 table nodes and lerp them;
  - add the offset, apply the gain (split 16 × 5 + 16 × 4), clamp, and write the row.
- **Camera write path.** A 4-stage read-modify-write:
  - read the column's vertical-filter state;
  - an EBR read, then a fabric register;
  - f = (state + new) / 2, written to both the line buffer and the state RAM.
- **Pixel path (25 stages, C_LAT 24).**
  1. Fold.
  2. ROM / row RAM addresses.
  3. EBR read.
  4. Fabric register, and the horizontal camera filter.
  5. L, d · fu, knot max / min.
  6. k1 products (split lo / hi) and F2.
  7. F1 sum, and the camera on F2.
  8. The camera on F1.
  9. One's-complement magnitudes.
  10. r · |F1| (split).
  11. Sum, and f.
  12. gl − Ac.
  13. f · (gl − Ac).
  14. g1.
  15. Mix.
  16. Echo and palette address.
  17. Palette EBR.
  18. Fabric register.
  19. Compose.
  20–23. Two boxes.
  24. Luma 13/16.
  25. Gate.
- **Memories (20 EBR).**
  - −ln sin, 1024 × 12 (3).
  - ln v, 512 × 12 (2).
  - F2 table, 1024 × 8 (2).
  - Palettes, 256 × 32 (2).
  - exp2, 256 × 16 (1).
  - Row ping-pong RAM, 256 × 32 (2, `no_rw_check`).
  - Line buffer, 2048 × 8 (4).
  - Vertical-filter state, 2048 × 8 (4, `no_rw_check`).
- **Contracts.**
  - The generated avid.
  - One latency (24) in every mode.
  - The blanking gate.
  - The output running sums snap back to the palette black after 8 blank samples (resync). The camera filters are
    decaying recursive filters, not running sums, so they need no resync.
  - Virtual 1080-line coordinates; SD shows the centre 4:3.
  - Hardware colour convention (U = Cr); luma pre-scaled 16/13.
- **Verified (v0.1.1).**
  - GHDL 720p60, decimation 1, black input: bit-exact with `imodel.py` (mean |ΔRGB| 0.012 at the tester's 4 px
    capture offset).
  - Selfie: matches the model to 0.044 mean |ΔRGB|.
  - Osc: matches to 0.58 (the remainder is the Osc lattice start).
  - Motion (v0.1.0 sim, same motion path): Osc + Flap 1023, frame 2 vs frame 6, changes 66 % of pixels
    (`cmp_motion.png`).
  - The first v0.1.0 sim found two bugs, both fixed:
    - the flap LFO rested at its minimum (now centred);
    - the output boxes' delay is now cancelled in the beam phase.
  - Integer model vs the still at the defaults:
    - mean |ΔRGB| 6.1;
    - all 16 cells of the 4 × 4 region-mean grid within 3.6 levels;
    - magenta / blue / dark shares 43.5 / 23.1 / 20.8 %, against 41.8 / 23.5 / 21.8 % in the still.
  - Single-row line check (`thincheck.py`), 720p and 1080p, at the defaults, P12 0 / 100, Echo, Interfere, Twin,
    Osc, K5 1023 and K3 0: 0 runs of 24 px or more.

## Status
- **v0.1.1 built 2026-11-10 with ROUTER1. NOT flashed.**
  - Build command: `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh butterfly`
    (or `NEXTPNR_ROUTER="--router router1" ./build_heirloom.sh butterfly`).
  - All six configs on seed 1. Post-route Fmax: HD Analog 92.44, SD Analog 85.52, HD HDMI 87.35, SD HDMI 86.55,
    HD Dual 82.60, SD Dual 88.15 MHz.
  - 7026–7046 / 7680 LC (91.5–91.7 %), 20 / 32 EBR. iceunpack OK on all six.
  - Output: `out/rev_b/ron/heirloom/butterfly.vmprog` (451,586 bytes, unsigned).
  - Router2 was not tried.
- v0.1.0 (2026-11-10, replaced, never flashed): router1, all seed 1. HD Analog 96.63, SD Analog 84.51,
  HD HDMI 87.35, SD HDMI 87.35, HD Dual 87.40, SD Dual 87.03 MHz; 6926–6953 LC; 16 EBR. Its default camera Bend
  (448, unsmoothed) tore the right diamond, glow and arcs into per-line streaks.

## Deviations
- **F2 is measured, not modelled.** The heart / diamond / arc field is a 33 × 17 table fitted to the still. It
  reproduces the still and scales with Columns / Rows. It is not an analytic oscillator patch, so Hearts, Rings,
  Wings and Flap act on its level and gain, not on its shape.
- **The X crossings are a modelled blur.** The camera's blur of the pencil is approximated by the knot: a
  constant-width dark arm within 280 px of each X. The crossings come out slightly crisper than the still's soft
  purple knot.
- **Not drawn:**
  - the faint 6 px seam inside each lens on the lens row;
  - the 3–5 px black capture borders;
  - the camera's blue-leading chroma fringe on some magenta edges (B up to 35 above R).
- **Horizontal edges are slightly crisper than the still's**, because the output boxes blur horizontally only.
- **Motion.** The default is still, matching the clip. The flap is a designed addition: the clip shows no knob
  being turned, so no range was learned from it.
- **Camera lag.** The smoothing makes the camera's bend lag the picture by about one line vertically and a few px
  horizontally.
- **Resolutions.** 720p shows the same picture as 1080p. SD shows the centre 4:3 (1440 virtual px): about 1.5
  butterflies across instead of 2.04, at the same size and still round.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 224 -> 512 (v0.1.2). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 loads at 100 % (initial_value 1023), and bend / element programs get a 25 % stronger camera at the top of the knob.
- **Bend.** K6 Bend adds the smoothed camera luma to both ring fields, so the lens bands and heart rings bend around the picture.
- **Change.** The Video bend gain `c_gq` = K6² >> 13 now gets a quarter added (g + g / 4, zone clock 362): max 127 -> 158, ×1.25 at every position. It still fits the 8-bit register; the camera product q5_m (8 × 8) peaks at 40 290 and the bend term q6_m at 314, inside their 16 / 10-bit widths. Latency unchanged.
  - Osc mode is unchanged: its gain (K6² >> 9, 8 bits) already saturates at 255 from K6 ≈ 362 up.
- **Render.** `.heirloom_work/rb_butterfly/k6b/k6b_cmp.png` (bear, 720p60 / 4, K6 100 %, old against new, glide bypassed in the scratch copies). The same picture; the magenta floods a little further over the bent bands.
- **Build** v0.1.3, router1, all six configs seed 1. HD Analog 91.26, HD HDMI 84.56, HD Dual 93.22 MHz (worst HD 84.56). 7032–7059 / 7680 LC, 20 / 32 EBR. Not flashed.

## v0.2.0: Ron's preview notes (2026-11-20)

Ron (Heirloom Preview Queue, rework on v0.1.1): "more range on K1 and K2 on both ends".

- **K1 Columns** (H oscillator): x0.5 .. x1 (512, the still) .. x3 → **x0.25 .. x1 .. x8**. The exponent is now
  d (two octaves down) below the still and d · 385 / 256 (3.0 octaves up) above it (was d / 2 and d · 203 / 256).
  0 = a quarter of a butterfly fills the screen (the lens cell ~3760 virtual px); 1023 = ~16 butterflies across
  (cell ~118 px).
- **K2 Rows** (V oscillator): the same curve, x0.25 .. x1 .. x8: 0 = one lens row taller than four screens;
  1023 = ~16.5 cells down the screen (cell ~66 lines, was ~6 at x3).
- The default (512) is unchanged, bit for bit: the exponent is 0 there in both curves.
- Widths: the exp2 shift range is now −2 .. 3 (kxh = 8924 · 2^e ≤ 71,392, 18 bits; kyl = 31987 · 2^e ≤ 255,896,
  18 bits); c_kstep 19 bits (kxh × 4 at SD ≤ 285,568), c_kys 21 bits (kyl · ys >> 8 ≤ 1.14 M at NTSC). The phases
  are modular 24-bit, so the larger line-start products wrap as designed.
- Caveat: at the top of either knob the cells get small (~118 px / ~33 lines), so the thin rings and fine contours
  inside a cell alias on the pixel grid (the ROM-driven shapes are evaluated per pixel); that is the mesh end of
  the knob, not a fault.
- Preset "Twin Swarm" K1 800 → 664 (the same x1.85 on the new curve). The other presets don't touch K1 / K2.
- **Build** v0.2.0, router1, all six seed 1: HD Analog 95.17, HD HDMI 92.74, HD Dual 84.25 MHz (worst HD 84.25);
  SD 88.05 / 90.62 / 91.72 MHz. 7084–7107 / 7680 LC (+50), 20 / 32 EBR; iceunpack OK ×6. Not simulated, not flashed.
  v0.1.3's VHDL, TOML and vmprog are in `.heirloom_work/rb_butterfly/` (`*_v013.*`).

## v0.3.0: Ron's preview notes (2026-11-21)

Ron (Heirloom Preview Queue): "more range on K1 and K2 on both ends / I don't like the Flap parameter's wave form,
make it a performance control rather than animation and give it a smoother animation". The K1 / K2 range was
v0.2.0 and is unchanged; this pass is the Flap.

- **The old waveform.** K4 set the RATE of a free-running triangle LFO (step = K4² >> 9 per field, 0.53 s per cycle
  at full), which swung the wing position −256 .. +255 and back: linear ramps with hard reversals at both ends (the
  wings snapped from opening to closing). Turning K4 back to 0 froze the wings wherever the phase stood, not at the
  still.
- **K4 Flap is now the wing position (performance control).** The LFO (phase accumulator, triangle, rate product)
  is gone. Bipolar with a ±8 deadband at 512 = the still. With a = |K4 − 512| − 8 (0 .. 504), x = a / 512:
  `pos = ±256 (1.5 x − 0.5 x³)`, a sine-like S-curve (max 8 / 256 off 256 sin(πx/2), zero slope at both ends,
  monotone). The position feeds the same two terms as the old LFO, so the visual range is unchanged:
  - K4 0: wings folded: lens width t0 × 0.71 (L0 −89 Q8), hearts +0.8 palette units (offset −819);
  - K4 256: t0 × 0.79, hearts +0.55; K4 512: the still, exactly; K4 768: t0 × 1.26, hearts −0.55;
  - K4 1023: wings open: t0 × 1.41 (L0 +89), hearts −0.8 (offset +819).
- **Smooth motion.** K4 goes through the shared glide (1/8 of the gap per field, ±2 deadband) TWICE, the second stage
  following the first. A quick flick therefore moves the wings on an S-shaped path: from rest they speed up over
  ~5 fields, then ease in (a full 512 → 1023 flick is 95 % there after ~23 fields, 0.38 s at 60 Hz, and fully
  settled by ~36). A single-stage glide jumped to full speed on the first field (95 % after ~12 fields). The curve and both glide stages are computed in the vblank sequencer
  (slot 14 = a², new slot 16 = (a² >> 8) · a, zone clocks 340 .. 435); the position is used one field later.
- **TOML.** K4 display −100 .. 100, initial_value 0 → 512 (the still; the old 0 also meant "still", so the default
  picture is unchanged). Preset "Wingbeat" (K4 420 = a slow beat) → **"Wings Folded"** (K4 0). The other presets
  inherit 512 = still, as they inherited "no flap" before. No HW-captured defaults existed, so none were touched.
- **Judgement calls.** The 2-stage glide is my addition, for the "smoother animation". It costs some response time
  (95 % after ~0.38 s against ~0.2 s single-stage). The Flap still trades lens area against heart area (lenses open while the
  hearts shrink), which is distinct from P12 Wings (both grow). It is not a second Wings knob.
- **Resolutions.** No geometry change: SD / 720p behave as before (SD shows the centre 4:3).
- **Build** v0.3.0, router1, all six seed 1: HD Analog 86.45, SD Analog 82.94, HD HDMI 80.87, SD HDMI 87.94,
  HD Dual 81.80, SD Dual 81.33 MHz. 7274–7291 / 7680 LC (94.7–94.9 %, +174 over v0.2.0, more than the logic
  suggests; above the ~94 % guide but closed with 6 MHz margin), 20 / 32 EBR. iceunpack OK ×6. Not simulated, not
  flashed. v0.2.0's VHDL, TOML and vmprog are in `.heirloom_work/rb_butterfly/` (`*_v020.*`).
- **HD HDMI skew re-seed** (`.heirloom_work/skew_tools/screen.sh`, 96 timing-clean hd_hdmi placements):
  - HD HDMI: the builder's router1 s1 sat at HSYNC **−1.12** / data ≤ −1.42 (negative = known bad). Installed
    **router2 s32: +2.04 / ≤ −1.12, 83.04 MHz**. Spare with the runner-up router1 s12 (+1.92 / ≤ −0.65,
    86.66 MHz): `.heirloom_work/rb_butterfly/skew_v030/butterfly_v030_spare_hd_hdmi_router1_s12.vmprog`.
  - HD Analog: the builder's s1 had data ≤ −0.30 (fails the ≤ −0.6 rule). Installed **router1 s10: −2.05 /
    ≤ −1.47, 92.79 MHz** (also clean on the analog-encoder columns: −0.73 / ≤ −1.65).
  - HD Dual: kept the builder's s1 (−1.59 / ≤ −0.87, 81.80 MHz).
  - **A full builder rebuild re-routes seed 1 for every config**, which undoes both installs. Re-install them
    (`.heirloom_work/skew_tools/install.sh butterfly router2 32` and `... router1 10 hd_analog`), or re-screen
    after an RTL change. The replaced .bins are in `.heirloom_work/rb_butterfly/skew_v030/*_replaced_*.bin`.

## v0.4.0: Ron's notes after flashing v0.3.0 (2026-11-21)

Ron flashed v0.3.0 (commit ba81a6a) and liked the direction: "more range needed on flap, like maybe 100% in both
directions".

- **K4 Flap range doubled each way.** The wing position (the same S-curve ±256, two-stage glide and 512 = the still
  with a ±8 deadband) now scales the two wing terms twice as hard: the lens L0 term |pos| × 178 >> 8 (was × 89) and
  the hearts offset |pos| × 1638 >> 8 (was × 819).
  - K4 0, folded: lenses **× 0.50** (L0 −178 Q8; was × 0.71), hearts **+1.6** palette units (offset −1638; was +0.8);
  - K4 256: × 0.63, +1.1; K4 512: the still, exactly; K4 768: × 1.60, −1.1;
  - K4 1023, open: lenses **× 2.00** (L0 +178; was × 1.41), hearts **−1.6** (offset +1638).
- **Widths checked.** The slot-11 product ≤ 256 × 178 = 45,568 (the 9-bit slice holds 178). The slot-12 product
  ≤ 256 × 1638 = 419,328 (the 12-bit slice holds 1638). c_l0 = 1321 ± 408 (P12) ± 178 = 735 .. 1907 (13-bit signed).
  ln v − L0 ∈ −2256 .. 690, and q5_l = that + (−ln sin ≤ 1836) ∈ −2256 .. 2526, inside its 13-bit ±4095. The F1
  products ≤ 2526 × 511 = 1.29 M, inside 23 bits. The hearts sum v_s ≤ ±5694 (15-bit) is clamped to ±4095 as before.
  When K3, P12 and K4 all sit at the same extreme, the hearts offset saturates at the clamp, so the last few % of
  travel can stop changing the hearts there (the lens term still moves).
- **Extremes.** With P12 Wings also at an end, t0 now reaches ~18 px (K4 0 + P12 0: hairline slivers) and ~1720 px
  (K4 1023 + P12 1023: the lenses flood the frame, wider than any cell). That is the intended "100 % in both
  directions"; at the defaults (P12 50 %) the ends are lenses × 0.5 and × 2.
- Presets unchanged. "Wings Folded" (K4 0) is now twice as folded. TOML: version only.
- **Resolutions.** No geometry change; SD / 720p as before (SD shows the centre 4:3).
- **Build** v0.4.0, router1, all six seed 1: HD Analog 79.35, SD Analog 81.89, HD HDMI 87.83, SD HDMI 86.66,
  HD Dual 78.43, SD Dual 81.01 MHz. 7286–7309 / 7680 LC (94.9–95.2 %, within ±20 of v0.3.0: only two multiplier
  constants changed), 20 / 32 EBR. iceunpack OK ×6. No trim was needed. Not simulated, not flashed. v0.3.0's VHDL,
  TOML and vmprog are in `.heirloom_work/rb_butterfly/` (`*_v030.*`); v0.3.0's skew screen moved to `skew_v030/`.
- **HD skew re-seed on the new netlist** (99 timing-clean hd_hdmi placements, 9 in the window):
  - HD HDMI: the builder's router1 s1 sat at HSYNC **−0.15** / data ≤ −1.15 (negative = unsafe). Installed
    **router1 s55: +1.64 / ≤ −0.82, 85.27 MHz** (the most positive in the window). Spare with router2 s1 (+1.57 /
    ≤ −0.92, 77.83 MHz): `.heirloom_work/rb_butterfly/skew/butterfly_v040_spare_hd_hdmi_router2_s1.vmprog`.
    The runner-up on the list, router2 s55, is the same placement as s55, at a borderline −0.60, so I passed it over.
  - HD Analog: kept the builder's s1 (−0.85 / ≤ −0.63, 79.35 MHz; just inside the ≤ −0.6 rule).
  - HD Dual: the builder's s1 had data ≤ −0.39 (fails). Installed **router1 s9: −2.23 / ≤ −1.48, 83.13 MHz**.
  - **A full builder rebuild re-routes seed 1 for every config** and undoes both installs. Re-install with
    `.heirloom_work/skew_tools/install.sh butterfly router1 55` and `... router1 9 hd_dual`, or re-screen after an
    RTL change. The replaced .bins are in `.heirloom_work/rb_butterfly/skew/*_replaced_*.bin`.
