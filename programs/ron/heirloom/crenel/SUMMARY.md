# Crenel — hot-pink crenels and camera domes, tiled by a bent oscillator

**v0.7.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron, 2026-12-15: no per-program review;
the calls below follow the BRIEF's bulk-run rules). The set's standard: K4 Speed, K5 Palette, K6 Camera at 100 %,
S11 default Osc. Crenel already had a palette knob, so it keeps its own four palettes on K5 (kiln pattern): no
shared table, no palette stage, no EBR added (23 EBR on HD Analog, 27 on SD Dual, as before).

| Was (v0.6.4) | Now (v0.7.0) |
|---|---|
| K3 Palette: Photo / Ember / Jade / Rust | **K5 Palette**, the same 4 steps and decode (0..3 = the firmware's label index, else the knob's top 2 bits), default Photo (index 0, so no load-time index trap) |
| K5 Ripples (default 512, glided) | **K3 Ripples** (same glide channel, same law) |
| K4 Drift (bipolar per-band drift, default 576) | **K4 Speed** (name only; same law and default. Ron's phase-2 note asked for "more granular" drift, which v0.6.0 delivered as per-band rates; nothing makes it a hand-played control) |
| S7 Swap | **S9 Swap** |
| S9 Mirror | **S7 Mirror** (the mirror-type switch goes to S7) |
| S11 Source, default Video | **S11 Source, default Osc** (TOML) |

K1 Crenels, K2 Dome, K6 Camera (already the camera gain only, default 1023), S8 Outline, S10 Roll and P12 Bend are
unchanged. The Controls table further down predates this pass (slots as listed there are the old ones).
- **Nothing displaced** (draft `lost` = none): a pure re-slot, so no switch, pair or fold-in decision.
- **Osc drift fix: not applicable.** There is no 8-bit `s_ot`; the Osc phase `f_ot` is 16 bits and feeds a
  triangle, not a `shift_left(resize(s_ot, 16), 7)` lattice start.
- **No switch label repeats a palette name** (Ember is crenel's own K5 step).
- **Router1 self-add rewrites (BRIEF bulk rule 6).** dupin found two LUTs with a duplicated input (no CARRY
  I0 == I1), both the kelp shape, a signed value added to its own arithmetic shift, where the sign-extended top bits
  put one net on both adder inputs. Both were rewritten bit-exactly and checked exhaustively
  (`.heirloom_work/uniformity/rollout/crenel_work/dupcheck.py`);
  dupin on the new netlist reports none.
  - Osc phase offset `s_aoff = h + (h >> 2)`, `h = 16383 - ta`: now `u + (u >> 2) - 20480` with `u = not ta`
    (unsigned), the constant as a 4-bit add on the top nibble. Checked over all 32,768 ta.
  - Arch ring radius `dr = (d2m >> 9) + (d2m >> 10)`, clamped to -65 .. 64: now the same sum on offset-binary d2m
    (`S = dr + 768`, unsigned 11 bits), the clamps as compares on `S(10..6)` and the in-range value as `S(6..0)`.
    Checked over all 2^19 d2m.
- **VHDL**: four register reads moved (Palette `registers_in(2)` -> `(4)`, Ripples glide `(4)` -> `(2)`, Mirror bit 2
  -> 0, Swap bit 0 -> 2), the two rewrites above and the header comments. Hook unchanged (pkg regenerates identical).

**Presets** (values moved with their controls): Ember Roll K3 1 (Ember) -> **K5 1**; Jade Mirror K3 2 (Jade) -> **K5
2**, S9 1 -> **S7 1**; Swap Shear S7 1 -> **S9 1**. Photo and Battlements already chose Osc. The other six (Torn
Slashes, Outline Echo, Ember Roll, Jade Mirror, Swap Shear, Ball) now load on **Osc**: none is camera-themed and none
becomes identical to another, so none gets an explicit Video. No look lost in the remap (nothing to redial).

**Latency 24, unchanged** (no palette stage). `processing_delay_clks = 24`.

**Cost** (standalone synthesis, v0.6.4 -> v0.7.0): LUT 4,020 -> 4,010 (-10), CARRY 1,624 -> 1,630 (+6), DFF 2,390 ->
2,388 (-2), RAM 23 -> 23. `emulate_transparency` 0 in both.

**Build** (stock flow, router1, 8 configs, `./build_heirloom.sh crenel`; first stock-flow build of crenel): HD Analog
87.00 / HD HDMI 90.38 / HD Dual 85.80 / HD Standalone 93.25 MHz, SD Analog 90.52 / SD HDMI 90.59 / SD Dual 83.74 /
SD Standalone 85.79 MHz; 6,916-7,130 / 7,680 LC (90-93 %); 23 EBR on HD Analog (27 on SD Dual). Seed 1 except SD
Standalone, which took 378 s: seed 1 hit the 300-s kill (the core's own Standalone self-add) and the stock fallback
seed 2 passed. iceunpack OK x8; a fresh converter run is identical to the packed `program_config.bin`.
The v0.6.4 hand-installed HD seeds (HD HDMI router1 s29, HD Analog s4, HD Dual s12) are gone: the stock builder ships
its own seed-1 routes, per Ron's 12-05 rule.
HD HDMI line-risk reading (record only): router1 hd_hdmi seed 1, Fmax 90.38 MHz | HDMI hs-clk -0.11, data -3.43..-1.45 ns | analog hs-clk +0.15, data -1.02..+0.68 ns (same bitstream as shipped).
Output: `out/rev_b/ron/heirloom/crenel.vmprog`; v0.6.4 archived as
`out/rev_b/ron/_archive/heirloom_2026-12-15/crenel_v0.6.4.vmprog`.

**v0.6.0 (2026-10-31, phase 2): built, NOT flashed.** Heirloom #10, rebuilt from the photo
`photos/WIN_20230223_01_46_41_Pro.jpg` (the v0.1.0 comb-and-emboss sketch was judged too abstract).
Work files, measurements and the full history: `.heirloom_work/rb_crenel/` (`notes.md`).

## Reading of the photo
Held up in a float prototype (`proto.py`, `proto_final.png`) and an integer model that mirrors the
RTL (`imodel4.py`).
- **Tiling.** Every row is one source picture repeated with period T(y), and the phase resets at
  every line start. Feature positions / T agree across both tiles to 0.01 (V centres 527/935 =
  0.564 and 1462/940 = 1.555; arch centres at 52 and 1012). Rectified to tile phase, the two tiles
  differ by a mean |d| of 2–5, against 25–45 shuffled. That is a camera picture squeezed about 2x
  and tiled by a horizontal oscillator.
- **The oscillator is bent (FM).** Autocorrelation per 4 lines: T = 1064 px at line 36, 1023 at
  100, 989 at 140, 962 at 205 (the minimum), 977 at 272. The period then slips in horizontal
  bands: 950 → 928 at 300–411, 1062 → 1020 at 412–477, 935–941 at 478–557, 955 → 975 at 558–645,
  925–950 at 646–790, 1058 → 1029 at 791–852, 990 → 962 at 852–1018, then 924–946.
- **Crenel row (y 38–276), exactly 3 per tile** (period T/3). Averaged over all teeth in crenel
  phase c:
  - the shape: a bar (y 106–198) through teeth (y 42–270). The left edge is a "<" chevron at
    c = 0.535 at the bar centre, 0.64–0.67 at the tooth ends. The right edge is at c = 0.952 with
    rounded outer corners (r 12) and concave fillets into the bar (r 14);
  - a hot-pink ridge (R 210–250) on the left edge, decaying rightwards over about 25 px, with a
    dark undershoot inside the bar;
  - thin pink rims (165,8,128) on the horizontal edges and the right edge;
  - fill purple (86,3,122), hw10 Y 207 U 623 V 671, above y 149, and magenta (110,2,118), hw10
    Y 239 U 686 V 647, below it;
  - outside the teeth: two feedback echoes of the ridge, 24 and 57 px to the left (the far echo is
    stronger near the bar), a dim purple zone between the near echo and the ridge, and a blue glow
    (B +50, about 36 px) on both sides.
- **Below the crenels:**
  - a bright-blue camera dome: a disc arc with its top at y 303, R 458, centred at t 0.03;
  - a slipped row (412–478) carrying the top of a pink V;
  - pink V's at t 0.56, tips at y 557, edges 0.488 → 0.547 and 0.635 → 0.555;
  - camera blocks in the crenel gaps (574–645);
  - "(" arcs, 13 per tile (645–700);
  - staggered dash rows 7 lines tall with a random period of 11–15 per tile (700–790);
  - camera teeth on a navy-blue bar (B 120) (790–852);
  - a soft pink arch ring centred at t 0.04, y 1064, R 172 (crest y 874), cut at t 0.155 (852–948);
  - pink blocks on teeth 1 and 3 with camera in the gaps (948–1018);
  - a dash floor.
- **Palette** (k-means, hw10 in the hardware convention):
  - navy ground (4,9,54..130), Y 107–137, U 470–490, V 593–727;
  - bright blue (3,37,248), Y 239, U 391, V 904;
  - hot pink (193,2,118), Y 312, U 816, V 603;
  - green fringe (11,106,108) / (5,119,76).
  The blue areas run through a periodic colouriser of a soft key (navy → deep blue → blue → cyan
  folds), which draws the photo's concentric ripples on the dome flank and the vertical stripes
  in the blocks.
- **Texture.** The camera rows are torn sideways in runs of lines: about 1 run in 4 is shifted by
  4–26 px.

## What it does
1. **Tile phase.** A 24-bit beam accumulator, `t = phi(band) + x * inc(y)`. inc(y) = 2^24 / T(y)
   comes from a measured 540-entry table (every second line, interpolated). It is FM-scaled about
   the centre (2^24 / 980) by P12 Bend (with a +-12 % LFO). phi(band) is the K4 drift phase times
   the band's own factor, so every band slides at its own rate. The tile parity drives Mirror.
2. **Crenel phase.** `c = frac(k * t)`, k = 1..6 (K1), by shift-add, with the tooth index from the
   carry. The arcs/dash phase is 4c plus a per-line offset (and a sine wobble on the arcs row).
3. **Per band, a pink window:** from the per-line edges (the chevron and fillets from the line ROM,
   the V edges as linear slopes in y), the ridge profile by distance from the left edge (64-entry
   ROM x a per-line amplitude), rims, the bar undershoot, and the fill woven by the source.
4. **Echo lines.** A 1024 x 8 profile ROM (near-bar class x left distance) times the K3 gain.
   The blue glow comes from a 32-entry profile of the outside distance.
5. **Camera unit.** A soft key on a window of t (torn), c (torn) or the arcs phase. It rises over
   2^ashl and falls over 2^ashr phase units (K5 widens both). It is multiplied by the source
   (line buffer: camera luma, or the Osc oscillator) and turned into a colouriser level. The
   arcs/dash rows add a blob envelope round t 0.6.
6. **Arch ring.** `r^2 - R^2` from an EBR squarer of the 10-bit tile-phase offset plus the
   per-line `(y - 1064)^2 - 172^2`, giving a ring-profile level.
7. **Priority** (pink > arch > echo > camera > ground) gives class(3) & level(6) into a colour ROM
   (4 palettes x 8 classes x 64 levels), then the output conditioning and the blanking gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Crenels | the pink "+" crosses: 1–6 per tile (3 = the photo). Every crenel-locked row follows: the blocks, the camera teeth, the pink lower blocks, the arc and dash spacing |
| K2 Dome | the blue camera dome's radius, a true round cap with its top fixed at y 303: R 24 px (a small ball under the crenels) .. 458 (the photo, at 46 %) .. 2068 (a flat band filling the row). Quadratic, so the low end is fine-grained |
| K3 Palette | (was K6, v0.6.2) Photo (fitted) / Ember / Jade / Rust |
| K4 Drift | bipolar, still in the centre (±8): every band slides along the line at its own rate and direction, so the rows shear against each other. Factors: crenel row x1, dome x-1, slip row + V's x2, blocks x-1.5, arcs x3, dashes x-2.5, lower teeth x1.5, arch x-0.5, pink blocks x0.5, floor x-3. At full travel the base rate is about 6 s per tile (the arcs and the floor 2 s) |
| K5 Ripples | the camera blobs' soft-key width: hard flat blobs → wide flanks with many ripple folds |
| K6 Camera | (v0.6.2) the camera's strength: one gain on the source (camera luma or Osc) before the line buffer. 0 % = a black input (the camera areas fall to the navy ground, the pink fills to their black-input weave), 50 % = the photo's camera, 100 % = ×1.44 (brighter, wider blobs, more folds). The feedback echoes (the old K3 Echo) are fixed at its default, 460 |
| S7 Swap | a routing flip: the pink shapes (crenels, V's, pink blocks) and their echoes print the camera through the blue colouriser, and the camera areas (dome, blocks, arcs, dashes, teeth) take the lower pink fill, level by camera level |
| S8 Outline | the pink shapes reduced to their ridges and rims |
| S9 Mirror | every other tile mirrored: crenels and V's meet in chevrons |
| S10 Roll | the band stack rolls up the screen (V-hold lost, 2 lines per field) |
| S11 Source | Video / Osc (default Video) |
| P12 Bend | the oscillator FM depth (0–2.5x of the measured bend): 0 = upright battlements, straight V's, round dome; 40 % = the photo; 100 % = crenels leaning into long slashes and the slipped rows torn apart. The tear amplitude follows (0.25x → 2x); the tears are always on |

Motion at defaults:
- K4 at 576: the bands shear slowly (the crenel row about 52 s per tile, the arcs and floor 17 s); every band starts at phase 0 at power-up, so the first frames are the photo's alignment. Preset 0 "Photo" sets K4 to the centre (still);
- the bend breathes ±12 %;
- the tears are redrawn every 8 fields;
- the Osc source's oscillator walks.
K1, K2, K5, K6 and P12 glide (1/8 of the gap per field); K3, K4 and the switches are latched per
field. Image-tester note: labelled knobs sim at 512 (K3 = Jade), so sims pass
`--set rotary_potentiometer_3=0` for the Photo palette.

## Video
- The camera luma is written into a 2 x 1024-entry line buffer (one whole source line per tile),
  so the camera is tiled across exactly as the photo's picture is, one line late.
- The source feeds every camera area through the same keys and the rippled colouriser, and it
  weaves the pink fills (±4 levels).
- In Video mode the dome, blocks, arcs, dashes and teeth show the camera picture. The crenels, V's
  and arch keep the photo's composition.
- Osc substitutes a bright level dipped by a triangle oscillator (5 per tile), phase-bent by a slow
  vertical triangle. It drifts per field and gives the soft dark lobes the colouriser folds into
  the photo's ripple arcs.
- Every camera-path control (K2, K4, K5, K6, S7, P12) stays live in both modes.

## Engine
- **Field values** (vblank zone):
  - glides on a shared 4-clock-per-channel datapath;
  - K1 → shift-add selects; K2 → the dome diameter 2R = 48 + K2^2 / 256 (on the serial
    multiplier); K3 → echo gain (square-law LUT); K5 → ripple shift; P12 → bend;
  - the bend LFO on the shared serial multiplier;
  - the drift and roll phases, the tear seed and the tear scale.
- **Per-line engine**, kicked at the source avid rise. It computes the NEXT line in 12 slots x 20
  clocks (about 240 clocks, so it fits SD's 858-clock line) on one serial 18 x 11 shift-add
  multiplier:
  - the line ROM reads (inc pair, chevron, ridge gain, dome half-width, arc bow, fillet, dash hash)
    and a sequential band search;
  - the xorshift32 tear run generator;
  - FM bend, the tear offset in t and in c, the V edge slopes, the dash row index and the arch dy^2;
  - the dome (slots 8–10): hw^2 = d (2R - d) on the multiplier, a bit-serial square root (two bits
    per clock), then hw x 68 into tile phase (clamped to the whole tile);
  - the band's drift phase: the field drift phase x the band's factor (slot 9).
  The line record is assembled in the horizontal blanking, 24 clocks after the source avid fall,
  when the line's last pixel has left the pixel path. It is single-buffered; line 0 is computed
  late in the vblank zone.
- **Pixel path, 24 stages:**
  - S1: tile phase / mirror;
  - S2: crenel shift-add, torn phase;
  - S3: crenel / arcs phases and the line-buffer read;
  - S4: window offsets;
  - S5: windows and 8-bit distances;
  - S6: rims, ridge ROM, echo-ROM address, key, squarer address;
  - S7–S8: amplitude, glow, key gain, envelopes;
  - S9–S10: echo level, colouriser level, ring radius;
  - S11: priority;
  - S15–S17: colour ROM and fabric copy;
  - S18–S23: chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1];
  - S24: luma 13/16 and the gate.
- **ROMs** (`crenel.py` → `crenel_pkg.vhd`): colour 3 x 2048 x 8 (12 EBR), line table 1024 x 16
  (4), echo profiles 1024 x 8 (2), squares 256 x 16 (1), line buffer 2048 x 8 (4, no_rw_check),
  for 23 EBR.
- **Contracts:**
  - generated avid (parity-locked start, field-latched width);
  - one 24-clock latency in every mode;
  - virtual-1080 rows and a fixed virtual tile width;
  - output conditioning before the blanking gate;
  - colours in the hardware convention (U = Cr).

## Phase 2 (v0.6.0, 2026-10-31)
Ron's notes (on v0.5.0, before flashing it): change K2 Tiles and K4 Drift to more granular control,
do something else with S7, and give the element-level shapes their own controls where possible.

What changed (control table above):
- **K2 Tiles → Dome.** The global tile scale is gone (the tile period is the measured one). K2 sets
  the dome's radius; the line engine computes the dome's half-width per line from the circle
  (hw = sqrt(d (2R − d))) instead of reading the fitted half-width table. At R 458 it lands within
  2–3 % of the old table.
- **K4 Drift → per-band drift.** The beam starts each line at the band's own phase: the field
  drift phase times a factor per band (one multiply in the line engine). The bands slide against
  each other, and each element group (crenels, dome, V's, blocks, arcs, dashes, teeth, arch,
  pink blocks, floor) moves like its own oscillator.
- **S7 Tear → Swap.** Pink shapes and camera areas exchange roles. The tears stay on, as in the photo.
- **What did not get its own knob.** The V's, the arch ring and the dash / arc rows each have their
  own drift rate, but no size control: all twelve controls are taken. Giving one a knob means
  trading K6 Palette, S8 Outline or S10 Roll; that is Ron's call.
- Defaults: K2 471 reproduces the photo's dome; K4 at the centre is the still photo (preset 0).
  The fitted dome table in the line ROM (800..911) is no longer read.

## K6 camera pass (2026-11-15)
v0.6.2 (Ron's rule: K6 is the camera strength in every Heirloom / Kinetic / Patchbay program, default 50 %).
- **K6 Camera** is one gain g on the source, camera luma or the Osc level, after the source select and before
  the line buffer (stage 4 of the write side: an 8 x 5 multiply, then the clamp at the write). The camera is
  the picture here (the dome, blocks, arcs, dashes and teeth print key x source), so K6 sets how strongly it
  shows, and the pink fills' ±4-level weave follows.
- **Law** (per field from the glided K6, ±4 deadband, 1/8 ease): g = K6 / 32 below 50 %, 16 + (K6 − 512) / 64
  above (g in 1/16, 0 .. 23).
  - 0 %: g = 0, exactly a black input: the camera areas fall to the navy ground.
  - 25 %: g = 0.5, a dim dome.
  - 50 % (default): g = 1, v0.6.1's camera, the photo.
  - 100 %: g = 1.44, a brighter, flatter dome with more of it in the top folds. Kept at 1.44: past it the
    bright parts clamp and the dome loses its camera detail.
- **K6's old function, Palette, moved to K3** (labelled Photo / Ember / Jade / Rust, as before). **K3 Echo was
  frozen at its default, 460** (the weakest knob: 0 and 460 look alike in `sheet_a.png`, only 1023 thickens the
  echoes). Its glide channel now glides K6; the echo gain is the constant C_EGL(460 / 32). The Torn Slashes and
  Outline Echo presets lost their echo values; Ember Roll and Jade Mirror moved their palette to K3.
- Sheet: `.heirloom_work/rb_crenel/k6/k6sheet.png` (selfie, 720p60 / 2: K6 0, 256, 512, 1023, Osc at 512;
  palette Photo). The decimated sim shows only the top half of the picture (the virtual rows come from the
  timing ID), enough for the dome.
- **Build** (router1, `.kinetic_work/tools/k6build.sh`): all six configs seed 1. 7193–7248 / 7680 LC (94 %,
  unchanged: the frozen echo glide paid for the multiply), 23 / 32 EBR. Post-route Fmax: HD Analog 83.49,
  SD Analog 88.84, HD HDMI 86.01, SD HDMI 92.28, HD Dual 89.90, SD Dual 89.73 MHz.
  `out/rev_b/ron/heirloom/crenel.vmprog`. Not flashed.

## Status
- **v0.6.1 built 2026-11-01: output-filter resync fix, NOT flashed.** The output running-sum filters now take neutral input off the generated avid and snap back to neutral once the box is full of blank samples, so a glitched block-RAM / clock sample can no longer leave a permanent wrapped colour offset (fern_diag hardware capture 2026-11-01). Post-route Fmax: HD Analog s1 86.81, SD Analog s1 90.97, HD HDMI s1 87.38, SD HDMI s1 91.22, HD Dual s1 83.28, SD Dual s1 82.21 MHz; 7211-7237 / 7680 LC. Earlier hand-installed HD seeds are gone (new netlist).
- **v0.6.0, 2026-11-01: built, NOT flashed.** Builder: **ROUTER1**
  (`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 ./build_heirloom.sh crenel`). SD Analog,
  SD HDMI and SD Dual closed on seed 1 at 92.55, 91.22 and 84.88 MHz. HD HDMI seed 1 stalled the
  router (dupin: no self-add carries, so routing noise) and seed 2 closed. 7187–7228 / 7680 LC
  (94 %), 23 / 32 EBR.
  - **HD seeds were re-picked from a pin-skew screen** (`.heirloom_work/rb_crenel/skew/screen.txt`,
    `screen2.txt`: HD HDMI router1 s1–40 and router2 s1–24, HD Analog s1–10, HD Dual s1–8), then
    hand-installed and repacked. The builder's picks had HD HDMI s2 at HSYNC −1.54 ns, the kind of
    placement that showed lines on abacus, and HD Analog / HD Dual s1 had data bits at +0.39 / +0.11.

    | Config | Seed | HDMI HSYNC / closest data (ns) | Post-route Fmax |
    |---|---|---|---|
    | HD HDMI | **router2 s17** | +2.00 / ≤ −1.63 | 80.89 MHz |
    | HD Analog | router1 s3 | −1.87 / ≤ −0.90 | 89.55 MHz |
    | HD Dual | router1 s7 | −2.52 / ≤ −1.54 | 84.55 MHz |

    Spare HD HDMI: router1 s34 (+2.04 / ≤ −0.83, 89.90 MHz). All six bitstreams pass iceunpack.
  - A plain rebuild gives the builder seeds. To reproduce the shipped HD bitstreams, run
    `skew/synth.sh <config>`, then `RT=router2 skew/route.sh hd_hdmi 17` (or router1 with
    `hd_analog 3` / `hd_dual 7`). The builder's own seeds re-routed byte-exact. The builder's vmprog
    is `skew/crenel_v060_builder.vmprog`.
- **v0.5.0, 2026-10-21: built, NOT flashed.** **ROUTER1**:
  `NEXTPNR_ROUTER="--router router1" ./build_heirloom.sh crenel`. All six configs are seed 1.
  Post-route Fmax: HD Analog 77.59, HD HDMI 84.03, HD Dual 86.27, SD Analog 79.81, SD HDMI 85.27,
  SD Dual 85.65 MHz. 7048–7066 / 7680 LC (92 %), 23 / 32 EBR. All bitstreams pass iceunpack.
- **router2 stalls on SD Analog** (overused = 2 frozen for >7000 iterations): build with router1.
- **Fit history:**
  - v1: a generic per-line record with two camera units, double-buffered, 9628 LC (125 %).
  - Ablations (standalone yosys + nextpnr --pack-only): the pixel datapath was ~5000 LC.
  - v2: one camera unit, single-buffered record, 8-bit distances, the arcs phase derived from the
    crenel phase: 7933 LC.
  - v3: echo profile ROM, one Osc oscillator, no V shadow, integer K1: 7014 LC.
- **RTL bugs found by diffing the GHDL render against the integer model:**
  - the arch offset was zero-extended;
  - the arch level was folded by a narrowing resize;
  - a dash gain overflowed 4 bits;
  - SD's line-buffer write step left stale entries (a hatch in every camera area).
  The final 720p render matches the model with a per-band mean |d| of 0.1–5 (the arcs row 15: a
  2–3 px offset).

## Deviations from the photo, and why
- The blob-for-blob content inside the blue areas is a real camera picture in the photo. Video
  mode shows the live camera there; Osc only matches the statistics (bright level, soft dark
  lobes, ripple folds), so Osc's camera areas are cleaner and more geometric than the photo's.
- Dropped to fit the HX4K (the first RTL was 125 %):
  - the slipped row's second camera wedge, and the blocks row's dim middle zone;
  - the V's dark shadow through the arch bar;
  - the echo spacing control and its wobble (K3 sets the strength only);
  - the Osc source's second oscillator.
- Not reproduced: the second V's separate pink stroke in the slipped row (that tile is not periodic
  in the photo), and the green specks / red fringe as separate objects (they appear only as
  colouriser folds).
- Resolution: 720p renders the same picture as 1080p. SD 4:3 shows 1.5 tiles across instead of 2;
  the tile width is fixed in virtual units so the arch stays round and the crenels keep their shape.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 now loads at 100 % (initial_value 1023) so the full camera effect shows on load. This is a picture-type program (K6 sets how strongly the camera image itself shows), so its camera range is unchanged (the +25 % top boost went only to bend / element programs). The vmprog was repacked from the same bitstreams (only the settings block differs).

## v0.6.4: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`0 - x` as `+x`), while the GHDL simulator computes it correctly, so every render showed the intended picture and the hardware ran the reversed one.
- **Fixed (1 site):** line 663, `v_sg := -signed(resize(v_pr(19 downto 4), 17))` (was `0 - signed(...)`): the negative slanted pulse edges e_lin0 / e_lin1 = ±dy·slope for band 4 (the slipped row 412–478 carrying the top of a pink V, slopes −839 / −629) and band 5 (the pink V's, left edge +1028, right edge −1395, closing to tips at y 557).
- **On hardware before → now:** every negative edge slope ran positive. The band-4 V-top block leaned right instead of left, and in band 5 the right edge moved right, so the pink V's opened into right-leaning fans widening downward. Now both band-4 edges lean left and the pink V's close to their tips at y 557, as rendered.
- No default or preset remaps (group 1, never flashed). Left as-is (correct): the neighbouring `0 - v_pr(...)` lines (jobs 10, 11, 16) are natural − unsigned, which synthesises correctly.
- **Build** (router1, `.heirloom_work/skew_tools/build_any.sh crenel`): all six configs seed 1. Post-route Fmax: HD Analog 90.94, SD Analog 87.97, HD HDMI 83.28, SD HDMI 90.83, HD Dual 89.61, SD Dual 82.87 MHz (HD values are the builder seeds, all three replaced, see below). 7,219–7,246 / 7,680 LC, 23 / 32 EBR, iceunpack OK ×6.
- **HD skew:** the builder's HD HDMI router1 s1 was **−0.20 / ≤ −1.29** (negative HSYNC, in the danger zone). Screen router1 + router2 s1–40 (50 timing-clean; 15 routes timed out under machine load): 4 in the window. Installed **HD HDMI router1 s29 (+1.17 / ≤ −0.99, 85.92 MHz)**. HD Analog r1 s1 had HDMI data to +0.94 → **router1 s4 (−2.85 / ≤ −1.14, 84.38 MHz)**; HD Dual r1 s1 had data to −0.49 → **router1 s12 (−2.43 / ≤ −1.17, 90.79 MHz)**. Spare HD HDMI router1 s30 (+1.19 / ≤ −0.87, 84.78 MHz): `.heirloom_work/rb_crenel/skew/crenel_v064_spare_hd_hdmi_router1_s30.vmprog`. The builder's .bins are `skew/hd_{hdmi,analog,dual}_replaced_202611212315.bin`.
- **Seeds to record:** shipped HD HDMI = router1 s29, HD Analog = router1 s4, HD Dual = router1 s12 (hand-installed; a plain rebuild gives seed 1).
- The v0.6.0 skew screen, its scripts and `crenel_v060_builder.vmprog` (referenced in Status above) moved to `.heirloom_work/rb_crenel/skew_v060/`.
- `out/rev_b/ron/heirloom/crenel.vmprog` (v0.6.4). Backups of v0.6.3 (vhd, toml, vmprog) in `.heirloom_work/rb_crenel/`. Not flashed.
