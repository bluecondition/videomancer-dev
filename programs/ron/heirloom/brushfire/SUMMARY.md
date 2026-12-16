# Brushfire — crowns of flame over S-curved bands, breathing down and back

**v0.4.0 (2026-12-15): uniform Heirloom controls (bulk run, built 2026-12-16), not flashed.** No per-program review:
the bulk-run rules decided each call.
| Was (v0.3.0) | Now (v0.4.0) |
|---|---|
| S8 Palette Photo / Ice (U and V swapped; default Photo) | **K5 Palette**, 10 steps: **Photo (default)** / Ice / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| K5 Bands (band density x0.25 .. x4, exponential, 512 = the photo; default 633 = x1.39, Ron's 11-21 HW capture) | **S8 Density Fine / Broad (default Fine)**: Fine = the old default 633 (x1.39 the photo); Broad = 313 (x0.58: bands 2.4x wider, the zigzag an octave shallower), the value Ron dialled on hardware for the v0.1.3 capture, so a look he has already chosen once. No pairs.txt line, so a two-way switch (bulk rule 2). Named Density because S7 is already "Bands" (Sweep / Zigzag). Instant (a constant per switch setting, no glide) |
| S11 Source default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the Osc lattice no longer lurches every 256 fields; same drift speed (no other use of `s_ot`) |

K1-K3, K4 Speed, K6 Camera (default 1023), S7 Bands, S9 Flip, S10 Flames and P12 Blaze are unchanged. The program
has no Mirror or Invert, and none was added. The shared glide's K5 slot is a no-op now (the other six channels keep
their schedule).
- **Palette steps 2..9** recolour the finished picture (the yolk block: luma band + warm side, 512 x 16 `C_KPAL`
  pasted unchanged into `brushfire.py` with `post13 = True`, table identical to yolk's). Four clocks between stage 18
  and the stage-19 gate, whose generated-avid gate (now `s_gav_sr(20)`) blacks out the blanking. Ice is the old
  U/V swap at stage 17, now driven by step 1 (`s_ice`): bit-identical to the old S8 Ice.
- **K5 decode** as yolk (`s_k5p` = K5 x 10, step = bits 13..10, hysteresis an eighth of a step, both ends
  excepted); the step flags (`s_ice`, `s_kpon`) follow the NEW step in the field it latches. The default is index 0
  (Photo), so the plain zone decode reads the firmware's load value correctly.
- **Router1 self-add shapes (bulk rule 6).** `dupin.py` reported 2 LUTs with one net on two inputs, both
  sign-extended sums in the per-field sequencer. Rewritten bit-exactly, checked exhaustively (0 mismatches):
  - zc 30, the tile exponent `3 (k1 - 512) >> 2` (x + 2x on a sign-extended x) -> `(3 k1 >> 2) - 384`, unsigned,
    k1 0..1023;
  - zc 132/133, the wobble rate `(z_d >> 1) + (z_d >> 4)` -> `(w >> 1) + (w >> 4) - 288` with w = z_d + 512
    (z_d's bit 9 flipped), z_d -504..503.
  These are the `z_sh` / `z_d1` LUTs the v0.1.x notes suspected for the router1 seed-1 stalls. dupin now 0. Both
  new forms are `signed - integer` or unsigned (no `integer - signed`).
- **Presets.**
  - Ice Lines (old S8 Ice) -> **K5 154**.
  - Zigzag Field: Bands 640 -> **S8 Fine** (633, nearer than 313). S7 Zigzag is the default too, so it now equals the
    default load (logged in `presets_to_redial.txt`). **Photo** gets S11 **Video** so the two stay apart (bulk rule 3);
    that is exactly Photo's v0.3.0 picture.
  - Camera Burn (named for the camera) gets S11 **Video**. The others follow the new Osc default.
- **Latency 24 -> 28** in every mode (`processing_delay_clks = 28`): C_LAT 28, the sync ring read at `rg_wa - 25`,
  box B's input gate `s_gav_sr(22)`, the output gate `s_gav_sr(26)`, the avid `s_gav_sr(27)`.
- **Cost** (standalone synthesis vs v0.3.0): LUT 4,055 -> 4,127 (+72), DFF 2,649 -> 2,792 (+143), CARRY
  1,429 -> 1,461, RAM 23 -> 25; `emulate_transparency` 1 -> 1 (the line buffer, read-before-write by design).
- **Build** (stock flow, router1, 8/8 on seed 1, no fallback): HD Analog 80.76 / HD HDMI 81.20 / HD Dual 88.51 /
  HD Standalone 90.59 MHz; SD Analog 89.68 / SD HDMI 87.80 / SD Dual 71.07 / SD Standalone 91.22. 6,902-7,142 LC
  (89.9-93.0 %). RAMs (nextpnr): HD Analog 25, SD Analog 26, HD HDMI 25, SD HDMI 28, HD Dual 26, **SD Dual 29**, HD
  Standalone 25, SD Standalone 28 (v0.3.0: 23 in synthesis on HD Analog; it never had a stock-flow build).
  iceunpack OK x8, config cmp identical.
- **HD HDMI line-risk record** (router1 s1, the shipped route): 81.20 MHz | HDMI hs-clk -0.81, data -3.59..-1.93 |
  analog hs-clk +0.68, data -1.43..-0.07. Record only.
- The v0.3.0 hand-installed routes (HD Analog router1 s13, HD HDMI router2 s16) are gone: every config is the stock
  builder's seed 1.
- `out/rev_b/ron/heirloom/brushfire.vmprog` (v0.4.0, 652,572 bytes, unsigned); previous in
  `out/rev_b/ron/_archive/heirloom_2026-12-15/brushfire_v0.3.0.vmprog`.

**v0.1.0 built 2026-11-09, NOT flashed.** Heirloom from the video clips (phase 3), made from the still
`photos/vid/WIN_20230820_01_33_09_t0p5.png` (clip WIN_20230820_01_33_09, 9.5 s, frame at 0.5 s; the same patch in
clips 01_32_42 and 01_36_37). Two crowns of flame across the top: red-cored lobes, nested white/yellow arches and
long orange/red streaks, ending in tongues. Red-rimmed chevrons stack down each tile's axis in a pink/purple/brown
zone. Under everything run S-curved bands (white, black hairline, olive, yellow-green, blue) that sweep to the lower
right, crossed by translucent pink diagonals. Presets are hand-written placeholders.

## Reading of the photo (measured)
Working files: `.heirloom_work/rb_brushfire/` (`notes.md`; `pal16_*` = palfit k = 16; `blk.py` / `fitb.py` = the
band field from 12 black-hairline traces; `fl2.py` / `wz.py` = flame bottom and warm-zone profiles; `fview.py` =
field contours over the still; `proto*.py` = float protos; `imodel.py` = the integer model of the RTL).
- **Tiles.** Horizontal period 945 px (row autocorrelation 0.95 at lag 944-945 for rows 0-250), axes at x = 540 and
  1485 (the two axis columns carry identical colour runs). 2.03 tiles across.
- **Lobes.** Red cores at (261, 318), (807, 278), (1203, 315), (1755, 277): sd 74 × 23 px (≈ 300 × 110 px), tilted
  ±13° (tops lean toward the axis), so ≈ ±273 px either side of each axis. Around each core: orange, yellow,
  pinkish-white rings and thin red lines, bunching outward.
- **Arches.** Nested "^" contours with apexes on the axis (y ≈ 100, 130, 165, 190, 230, 260), arm slope ≈ 2.3 near
  the top, white/yellow alternating with a 40-60 px period, then orange and the red rim (axis y 274-305).
- **Flame bottom** (per |x − axis|): 300 at the axis, 362 at 50 px, 444 at 90, 487 at 130 (the big chevron arm),
  tongues between the arm and the lobe, the lobes to ≈ 470; beyond ≈ 300 px (right) / 390 px (left) the bands
  reach the top, and the contours bunch into thin multi-coloured stripes near the tile boundary.
- **Chevrons.** Red-rimmed "^" stripes down the axis below the rim, orange and cyan/grey inside: apexes ≈ 455, 518,
  609, 722, 774, 798, 854, 898, 918, 945, 974, 990, so the spacing accelerates from ≈ 150 px to ≈ 20 px. Arm slope
  1.8 at the top chevron, 1.0-1.4 below. They are opaque only inside the warm zone.
- **Bands.** One field under everything, F_B = u M(v) + N(v) (u = x/1920, v = y/1080), with M = 1 − 3.056v +
  6.188v² − 3.864v³ and N = 0.523v − 0.977v² + 0.559v³. Fit to 12 black-hairline traces with rms 7 px, one hairline
  per 0.0635 of F_B (the 12 fitted levels cluster at that spacing).
  - Cool cycle, left to right: white (wide) → black hairline (15 px, dark-green fringed) → thin white → olive →
    yellow-green → yellow → blue → purple/pink fringe → white. ≈ 240 px wide at the left.
- **Warm zone.** In each tile's central column below the flames (|x − axis| < ≈ 190 px at y 300, 230 at 600,
  120 at 1000), the same bands are drawn warm with the same phases (label purity by band phase):
  - white → pink (216, 171, 170)
  - blue → purple (157, 77, 180)
  - olive → brown (141, 57, 24)
  - yellow-green → orange-brown (189, 95, 7)
- **Pink diagonals.** Translucent (≈ 45 %) "/" and "\" stripes, the chevron family continued, over the lower half.
- **Palette** (palfit shares): band white (214, 217, 227) 14 %, orange (240, 132, 11) 10 %, pink 9 %, red (246, 45,
  5) 9 %, blue (96, 112, 242) 8 %, purple 6 %, orange-brown 6 %, flame yellow (242, 209, 6) vs band yellow (200, 212,
  0), black hairline (47, 53, 47) 3 %.
- **Texture.** Soft horizontal edges and jagged black hairlines. A capture glitch at the far left (x < 70,
  y 230-300) is not modelled.
- Integer model vs still at defaults: mean |RGB| 62. The Cb/Cr means are within 2-3 levels (Cb −38 vs −40, Cr 38
  vs 40). Luma is 11 brighter (153 vs 142) with less contrast (sd 39 vs 49).

## Motion in the clip
- The x structure never moves: the row space-time images stay mirror-symmetric about fixed axes. The vertical
  structure **breathes** on a **5.8 s** cycle.
  - Bottom-sixth cool-band coverage: 0.54 (t 0) → 0.23 (t 3.0) → 0.59 (t 6.0) → 0.26 (t 9.0).
  - Red-lobe centroid (480-scale y): 116 → 88 (t 1.0) → 153 (t 4.3) → 89 (t 6.8) → 162 (t 9.3).
  - At the far phase (t 3.5-4.5) the lobes are tall lens shapes spanning the frame: y_still ≈ (y − 185)/1.7.
- The **bands stream right**: the hairline near x 100 moves 40 px/s and those near x 1000 move 124-196 px/s;
  new bands enter from the left.
- The fine flame streaks flow (diagonal traces in the axis space-time image).
- **In the program:**
  - The breath LFO moves the flame field's vertical ramp, y' = y·S + O with S = 2^(−0.765 h) and
    O = −0.426 h px, h = (w − w0) + Blaze. It starts 0.03 of a cycle after the flame minimum, as the still does.
  - Model frames at +0.5 / +1.0 / +1.5 s swell down like the m-frames (`cmp_motion.png`).
  - Streak flow: 0.5 fine cycle/s, upward. Band drift: 1/6 cycle/s to the right (≈ 32 px/s at the left edge).
  - Band wobble phase: 0.1 cycle/s. All rates scale with K4.

## What it does
1. **Tiles.** A 24-bit tile-phase DDA folds to a_n (0 on the axis, 1023 at the tile boundary).
2. **Flame field.** F = V(y') − B(y')·H(a_n) − G·by(y')·bx(|a_n − c(y')|) + camera.
   - H is the arch ramp: it rises 2.25 px/px from the axis to the lobe column, then falls toward the tile boundary.
   - Above the rim (y' < 300): V = y', B = 1.
   - Below the rim: V = 300 + 350E and B = 1 + 0.65E, with E = e^((y' − 300)/350) − 1. This gives the
     accelerating chevrons with steady arm slopes.
   - The lobe is a separable gaussian bump (sd 150 lines × 42 px), centred at c = 268 px + 0.22·(y' − 300) (tilt).
3. **Key.** Flame where F < 300, a_n is inside the wall half-width, and the fine phase is above the floor ramp
   (y' 470, tongues over 110 lines).
4. **Colour.**
   - The fine phase is F·kS/128 + flow (period 110 px). Seven heat pages (heat = |x − axis| ramp + lobe bump, 2×2
     dithered) hold 64-step fire cycles: white/yellow at the axis, red/orange rings at the lobes, solid red cores.
     F > 252 uses the red rim ramp.
   - Chevrons (period 220 px) are opaque in the warm zone where F ≥ 300.
   - The bands come from a 24-bit DDA on u·M(y) + N(y), read through the cool or warm palette.
   - Pink diagonals ((y' − 1.6a)/210, y' > 560) blend half pink over the cool bands.
5. **Output.** The shell's two [1 2 2 2 2 2 2 2 1]/16 boxes, luma 13/16 and the blanking gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Tiles | Flame tiles across (the horizontal oscillator), 0.72 .. 5.75; 512 = the photo's 2.03. Lobes, arches and chevrons scale with the tile |
| K2 Lobes | The lobe bump's strength G = 420·(k/512)² px. 0 = no lobes (pure nested arches), 512 = the photo, 1023 = huge red lobes |
| K3 Streaks | Density of the fine flame streaks and of the chevrons, ×0.33 .. ×3 (exponential); 512 = the photo's 110 px period |
| K4 Speed | Bipolar (±8 deadband at 512): breath rate, streak flow and band drift together. 708 = the clip (5.8 s breath); 1023 ≈ 1.7×; left = reverse |
| K5 Bands | Band density, ×0.25 .. ×4 (exponential); 512 = the photo |
| K6 Camera | How far the picture (or the Osc) bends the flames and the bands (square law). 320 = 27 px flame / 0.17 band cycle per full luma |
| S7 Bands | Sweep (the photo's S-curved bands) / Zigzag (horizontal bands with a V per tile, the clip 01_32_42 look) |
| S8 Palette | Photo / Ice: U and V swapped, so blue/cyan flames over orange/teal bands |
| S9 Flip | Hang (flames from the top, the photo) / Rise (the flame field flipped: flames rising from the bottom) |
| S10 Flames | Solid (the photo) / Lines: only the red streak lines and rims are drawn, with the bands showing through |
| S11 Source | Video / Osc |
| P12 Blaze | Flame height, the breath's centre (v0.3.0: one straight line, hp = P12·227/256 − 472): 0 = Ron's hardware look (a thin crown, the breath trough on the h clamp), ≈ 52 % = the photo, 100 % = the frame on fire (tall lens flames to the bottom) |

## Video
- **Video mode (the default).** Camera luma ((Y >> 2) − 16, one line buffer) × the K6 gain is added to the flame
  field and, ×256, to the band phase.
  - The flames lick around bright objects and the bands bend around the picture.
  - At the default Camera the composition stays intact.
  - With no input, Video mode is the photo.
- **Osc mode.** The shell's drifting 640 × 540 virtual-px triangle lattice, zero-mean and ×4, feeds the same path:
  slow waves through the bands and flame contours. K6 scales it.

## Engine
- **Per-field sequencer (vblank zone, zc 30..236).**
  - One serial right-shift multiplier (17 × 16). Jobs are selected by a code registered a clock ahead.
  - A shared glide for K1..K6 and P12.
  - An exp2/quarter-sine ROM for the knob curves and the breath cosine.
  - It computes: the tile step and line-start phase, G, kS as mantissa + exponent, the band constants, the
    camera gain, the speed rates, h (breath + Blaze), S and O.
- **Per-line engine.** It is kicked at each line start and computes the NEXT line in ≈ 260 clocks, so it fits SD's
  858-clock line. One serial 22 × 16 multiplier, with job codes registered ahead, computes:
  - the wobble phase and y';
  - the piecewise-linear M and N (5 segments through the fitted cubics) plus the wobble sine;
  - Mk and Nk, the band line start and step (Sweep or Zigzag);
  - the exp position, then V and B;
  - G·by, the lobe centre c, the floor threshold, and the pink diagonal's line term.
- **Pixel path (18 stages to the compose register).**
  1. Fold the tile phase.
  2. H / bx ROM addresses; wall and warm-zone tests; 0.906·a_n.
  3. Camera; pink test.
  4. Camera product; zigzag shift.
  5. B·H in two 5-bit halves; gb·bx; band + zigzag.
  6. Sums; band + camera.
  7. V − B·H.
  8. F.
  9. F × 5-bit kS mantissa; heat.
  10. The streak phase (exponent mux) + flow.
  11. Decisions and the heat page.
  12. Palette addresses.
  13. EBR read, then a fabric register.
  14. Compose; pink mix; Ice; 10-bit; black off the generated avid.
- **Output conditioning** from the shell, with the per-line resync of the running sums.
- **ROMs.**
  - H 512 × 16 (arch ramp + heat_a), BX 512 × 8, FIRE 512 × 24, BAND 256 × 24.
  - SEQ 512 × 16 (exp2 + quarter sine), LN 1024 × 16 (exp2, sine, zone/wall table, lobe gaussian).
  - A 2048 × 8 line buffer, four box rings and a sync ring.
- **Contracts.**
  - Generated avid; one latency (24) in every mode.
  - Virtual 1080-line coordinates (SD shows the centre 1440 px).
  - Hardware colour convention (U = Cr; palettes via `brushfire.py`); luma pre-scaled 16/13 and capped 940.
- **Verified.**
  - GHDL 720p60 at decimation 1 (black input, Osc, selfie camera) matches `imodel.py` in structure, palette and
    texture, within a few px of the model.
  - A later RTL frame moves as the model does: chevrons and bands shift in the same directions by about a pixel per
    field at Speed 1023.

## Status
- **v0.1.0 built 2026-11-09 with ROUTER1, NOT flashed.**
  - Build command: `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh brushfire`
    (or `NEXTPNR_ROUTER="--router router1" ./build_heirloom.sh brushfire`).
  - Output: `out/rev_b/ron/heirloom/brushfire.vmprog` (492,408 bytes, unsigned). iceunpack OK × 6.
- **Fmax (post-route, the builder's last line), seeds.**

  | Config | Seed | Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | 1 | 86.81 | 7,098 |
  | HD HDMI | 1 | 95.66 | 7,109 |
  | HD Dual | **2** (seed 1 stalled router1) | 87.72 | 7,113 |
  | SD Analog | 1 | 93.59 | 7,099 |
  | SD HDMI | 1 | 94.83 | 7,092 |
  | SD Dual | 1 | 88.98 | 7,087 |

  7,087-7,113 / 7,680 LC (92.3-92.6 %), 23 / 32 EBR.
- **Fit and timing history.**
  - v1 put every constant on shift-adds and had two lobe products, two camera products and an a_n × k zigzag
    multiply: 8,540 LC, so placement failed. `netstat.py` (FF/LUT attribution by net name from the synth json)
    found the hogs.
  - The restructure moved the constants onto two narrow right-shift serial multipliers and cut the pixel path to one
    lobe product, one camera product and a shifted zigzag: 7,070 LC.
  - router2 then missed HD Analog on seeds 1-5. A profile gave 60.8 MHz: the line-counter decode into the
    multiplier's operand mux, 8.2 ns of routing on one net. router1 gave 75.3 MHz, critical on the breath sum.
  - Final: operand loads go through job codes registered a clock ahead (`z_fms` / `z_fld`, `e_ms` / `e_ld`) and the
    breath sum is split over two zone clocks. HD now has 17-29 % margin.
  - `dupin.py`: 0 `CARRY I0==I1`, 2 LUTs with a duplicated sign-extension input (`z_d1`, `z_sh`). These probably
    caused the HD Dual seed-1 router1 stall. If a rebuild stalls, register those operands separately.
- Presets are hand-written placeholders: capture Ron's looks with `./capture_preset.sh`.
- **Watch on hardware:** no pin-skew screen was run. If HD HDMI shows lines, re-seed that config.

## Deviations from the photo
- The flame interior is drawn as many even streaks; the photo has broader glows (Y sd 39 vs 49). Luma is 11 levels
  brighter overall.
- The lobes are symmetric about each axis. In the photo the left lobe sits 40 px lower and 12 px further out, so the
  flame's open edge is at 300 px on one side and 390 px on the other.
- The chevrons are one periodic family: their apexes accelerate smoothly rather than at the photo's irregular
  heights. The bottom bundle is slightly flatter than the photo's.
- The warm zone is a per-line half-width (a column that narrows at the bottom), not a contour. The pink diagonals are
  a separate regular "^ / v" layer (every 210 px), more regular than the photo's.
- The bands use the fitted cubics as 5 linear segments plus one 2.5-cycle wobble. The hairlines' jaggedness (line
  jitter) is not drawn.
- **Motion.** In the clip the swelling flames narrow into lens shapes. Here the width stays at the wall, so at the
  breath's far phase the flames are wider than the clip's. The breath is a sine at a fixed 5.8 s; the clip's knob
  wanders.
- **Resolutions.** 720p matches 1080p. SD shows the centre 4:3, so 1.5 tiles (each flame crown and its chevron
  stack are whole).

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 320 -> 512 (v0.1.1). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

**Bend type**: K6 sets how far the camera (or Osc) luma bends the flame field F and the band phase, so the top end was raised 25 %. The K6 default is now 100 % (orchestrator).
- The per-field gain c_gF = k6^2 x 1.25 >> 15, formed as (k6^2 >> 13 + k6^2 >> 15) >> 2 after the k6^2 job. It is now 6 bits, 0 .. 39 (was 0 .. 31). The pixel-path camera product widens from 9 x 6 to 9 x 7 bits. The largest Osc term is 21,060, inside the 16-bit p5_cp. The F term is at most 1316, inside its 12 bits. The band phase is modular.
- Check: `.heirloom_work/rb_brushfire/k6b/k6b_cmp.png` (bear, 720p60 / 4, K6 = 100 %, glide bypassed in the scratch copies). It shows the same picture with more bend, and no wrap.
- Build: v0.1.2, router1; seed 2 on HD Analog, SD Analog and HD Dual (seed 1 stalled router1 at the 600 s timeout under machine load; dupin: no CARRY I0==I1), seed 1 elsewhere; worst HD 83.59 MHz (HD Analog 85.59, HD HDMI 83.59, HD Dual 85.98); 7,156 / 7,680 LC. `.kinetic_work/k6_builds.txt`: heirloom brushfire OK router1 worst-HD 83.59 LC 7156.

## v0.1.3: HW-captured defaults (2026-11-20)

Ron dialled the look in on hardware (v0.1.2), captured with `./capture_preset.sh --defaults`:
K1 Tiles 541, K2 Lobes 946, K3 Streaks 552, K4 Speed 1023, K5 Bands 313, S7 Bands On, S9 Flip On, P12 Blaze 0
(K6 Camera, S8, S10, S11 unchanged). K4 and P12 are continuous (glided), so the end values load as dialled. The
vmprog was repacked from the v0.1.2 bitstreams (only the settings block differs, 237 bytes), so timing and seeds are
as in v0.1.2 (HD Analog, SD Analog, HD Dual seed 2). Presets are unchanged.

## v0.2.0: Ron's preview notes (2026-11-21)

Ron (hardware, v0.1.3): "blaze is not a smooth control, there's a big jump in the appearance"

**Cause: two narrowing `resize(signed, 10)` folds in the per-field Blaze path** (the CLAUDE.md trap: resize keeps the
sign plus the rightmost N-1 bits). The integer model `imodel.py` had the arithmetic right; the RTL did not.
- **zc 178, |P12 - 360|.** `z_pa <= unsigned(resize(v_d - 360, 10))` kept only 9 magnitude bits, so |p - 360|
  (0 .. 663) wrapped at 512. At **P12 = 872 (85 %)** the Blaze lift h_p = |p - 360| 168 / 256 dropped from 335
  back to 0: the tall, nearly frame-filling flames snapped back to the photo height in one count. Above it, Blaze
  climbed again only to h_p = 99 at 100 %. This was the big jump.
- **zc 200, |h|.** `z_ha <= unsigned(resize(z_h, 10))` folded the clamp value h = 512 to 0, so S = 1 and O = 0,
  the h = 0 look. Between **P12 = 755 and 871 (74-85 %)** the breath peak pushes h_b + h_p to the clamp, so the frame
  flashed back to the h = 0 look during each breath swell. That was 3 % of the cycle at 755 and 37 % at 871
  (at Ron's K4 = 1023, a 2.2 s breath).

**Fix.** Both magnitudes are now formed at the full 12-bit width and sliced to 10 bits. The values are 0 .. 663 and
0 .. 512, both < 1024, so the slice is exact. That is two small edits; there is no new logic and the latency is unchanged.
- P12 now lifts the flames monotonically over its whole travel. y' of the bottom line, breath at its photo phase:
  1937 at 0 → 1079 at 360 → 253 at 1023. The largest step is one h unit, ≤ 6 lines of y' at the bottom line near P12 = 0 (`.heirloom_work/rb_brushfire/
  blaze_v020/sweep.py` replays the RTL arithmetic with numeric_std resize semantics: v0.1.3 jumps at 755 and 872;
  v0.2.0 has none).
- **Look at 0 unchanged** (the P12 < 360 branch never reached the fold). The range is unchanged, and 100 % is now
  the designed climax: h = 512, S = 0.346, O = -218. The whole frame then sits above the rim, so the flames fill it
  to the bottom. Before the fix, nothing above 85 % had ever been shown.
- **Judgement call:** at the top of the travel the breath spends part of each cycle on the h = 512 clamp, holding
  the full-fire scene. That is 22 % of the cycle at P12 = 800, 42 % at 900 and 62 % at 1023. The breath still
  shows as a dip, and the streak flow and band drift keep moving. This is the original design (clamp at 512), now
  reachable.
- **Presets:** "Wildfire" (P12 = 900) had rendered at h_p = 18, close to the photo height. It now shows the tall
  wildfire its name meant. The other presets (P12 60 / 480 / 520) are unaffected. The HW-captured defaults are kept
  (P12 0).
- **Resolutions:** the change is per-field arithmetic in virtual 1080-line coordinates, so 720p and 1080p match.
  SD still shows the centre 4:3 (1.5 tiles), as before.

**Build (v0.2.0, router1, `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh
brushfire`):** iceunpack OK × 6; `out/rev_b/ron/heirloom/brushfire.vmprog` 493,798 bytes, unsigned.

| Config | Seed | Fmax (MHz) | LC |
|---|---|---|---|
| HD Analog | **2** (seed 1 stalled router1) | 85.59 | 7,142 |
| SD Analog | **2** (seed 1 stalled router1) | 88.79 | 7,115 |
| HD HDMI | 1 | 83.59 | 7,139 |
| SD HDMI | 1 | 75.42 | 7,119 |
| HD Dual | **2** (seed 1 stalled router1) | 85.98 | 7,156 |
| SD Dual | 1 | 84.60 | 7,136 |

7,115-7,156 / 7,680 LC (92.6-93.2 %), 23 / 32 EBR. The seed pattern is the same as v0.1.2: seed 1 stalls router1 on
HD Analog, SD Analog and HD Dual at the 900 s timeout. The HD Fmax figures equal v0.1.2's to the hundredth, but
these bitstreams are new: the vmprog differs from v0.1.3 in 322k bytes.

**HD pin-skew re-seed (after the RTL build; `.heirloom_work/skew_tools/screen.sh brushfire`, 81 / 103 HD HDMI routes
timing-clean, 10 in the window).** The shipped vmprog now carries:

| Config | Builder seed (skew HSYNC / worst data, ns) | Installed (skew, Fmax) |
|---|---|---|
| HD HDMI | router1 s1 (+0.32 / ≤ −1.03: the danger zone) | **router2 s10** (+1.93 / ≤ −0.90, 80.21 MHz) |
| HD Analog | router1 s2 (+0.49 / ≤ +0.33: data margin fails) | **router1 s10** (−0.89 / ≤ −1.41, 79.19 MHz) |
| HD Dual | router1 s2 (−0.92 / ≤ −0.47: data margin fails) | **router1 s9** (−1.83 / ≤ −1.38, 88.57 MHz) |

- Spare: HD HDMI router1 s34 (+1.72 / ≤ −0.61, 86.74 MHz), with the same HD Analog / HD Dual as the main vmprog:
  `.heirloom_work/rb_brushfire/skew_v020/brushfire_v020_spare_hd_hdmi_router1_s34.vmprog`. The replaced builder bitstreams
  are in `.heirloom_work/rb_brushfire/skew_v020/*_replaced_*.bin`.
- **A full builder rebuild re-routes seed 1/2 and undoes this.** Re-install with `.heirloom_work/skew_tools/install.sh
  brushfire router2 10` (and `router1 10 hd_analog`, `router1 9 hd_dual`), or rebuild those configs with those seeds
  and routers.
- SD configs are as built (SD Analog router1 s2, SD HDMI / SD Dual router1 s1).

## v0.3.0: Ron's preview notes, round 2 (2026-11-21)

Ron (hardware, v0.2.0): "there is still a big jump between 30 and 40% on blaze"

**Cause: a GHDL synthesis fault. `integer − signed` is built REVERSED (as `signed − integer`).** The GHDL simulator
computes it correctly, so every image sim, the integer model and the v0.2.0 analysis showed a smooth Blaze.
- **What the hardware did.** The Blaze lift was `if p >= 360 then p - 360 else 360 - p`. Its lower arm synthesized
  as p − 360, so below 360 z_pa = 1024 − (360 − p) and h_p ran −472 (P12 0) .. −727 (P12 359). That pinned h on the
  −307 clamp, so the whole lower third of the slider did nothing. At 360 (35 %) h_p snapped to 0. The jump was 20-30×
  a normal step in a hardware-faithful model (`.heirloom_work/rb_brushfire/blaze_v030/hwmodel.py`, `hwsweep.py`).
  v0.1.x had the same fault (`resize(360 - v_d, 10)`).
- **How it was found.** Model sweeps of every P12-derived term and picture metric, plus 720p RTL sims at both breath
  extremes, were all smooth. A **gate-level sim of the synthesized netlist** then showed z_pa = 1004 at P12 340.
  (yosys `synth_ice40` on program_top alone; `write_verilog`; iverilog with the iCE40 `cells_sim.v`; the testbench
  is `.heirloom_work/rb_brushfire/blaze_v030/gate/tbs.v`, the checker `check.py`.)
- **Scope** (`blaze_v030/mini/`, oss-cad-suite 20250523, GHDL 6.0.0-dev). The fault is already present right after
  the GHDL import, before yosys optimizes anything.
  - Reversed (1023 of 1024 values wrong): `360 - v`, `300 - w`, `0 - v` (comes out as +v), `360 - <signal>`.
  - Correct: unary `-v`, `-360 + v`, `v + (-360)`, `v - 360`, `to_signed(360, 12) - v`, `natural - unsigned`
    (`1079 - u`), `unsigned - natural`, `580 + v`.

**Fix (P12 only).** The Blaze lift is now one straight line with no branch, `h_p = (P12 · 227 >> 8) − 472`: a product
on the existing serial multiplier, then `signed − integer` (built correctly).
- **0 is unchanged:** h_p −472, exactly what v0.1.x / v0.2.0 hardware showed, i.e. the look Ron captured as his
  default. **100 % is unchanged:** h_p +435.
- The photo height (h_p 0) is now at P12 532 (52 %); it used to be at 360 (35 %).
- The rate is the same everywhere: about 2.0 per 8 counts in the hardware-faithful structural metric, with no point
  more than 1.5× the median.
- **Gate-level check of the final netlist:** z_pa, z_hp, |h| and O match the formula in all 108 sweep fields
  (P12 130 .. 985) and in 38 fields held at P12 ≈ 0.
- **Judgement calls:**
  - *Straight line rather than the minimal fix.* The minimal fix (lower slope 336/256 into the unchanged ≥ 360 arm)
    was built and verified too: 6/6 seed 1, `.heirloom_work/rb_brushfire/blaze_v030/alt_kinked/` (HD HDMI not
    re-seeded). But it moves twice as fast per count below 35 % as above, a slope break right where Ron felt the
    jump. The straight line has no special point. It shifts mid positions: 50 % was h_p 99 on v0.2.0 hardware and
    is now −18.
  - *A held trough at the bottom of the travel.* Below about 18 %, at the breath's trough moments, h stays on the
    −307 clamp. This is part of the 0 look being kept. At Ron's K4 = 1023 the breath peaks still grow visibly over
    that stretch.
  - *Presets re-aimed to their designed flame heights:* Wildfire 900 → 932 (h_p 354), Rising 520 → 651 (105),
    Camera Burn 480 → 621 (78), Ember Crown 60 → 293 (−213).
- **New HW-captured defaults arrived mid-rework and are kept.** At 15:18 the capture flow rewrote the TOML's initial
  values (pre-capture copy: `.heirloom_work/rb_brushfire/brushfire_pre_capture_v030.toml`): K1 Tiles 299, K2 Lobes
  544, K3 Streaks 266, K4 Speed 562 (a slow ~26 s breath), K5 Bands 633, P12 Blaze 15 (was 541 / 946 / 552 / 1023 / 313 / 0). K6 and the switches unchanged.
  - P12 15 was dialled on v0.2.0 hardware, where it gave h_p −482; v0.3.0 gives −459. Both sit on the −307 clamp at
    the breath trough. The difference is 23 h units (about 2.5 % of the travel), visible only near the breath peak.
  - I kept 0 and 100 % exact, as asked, rather than shifting the line to hit −482 at 15.
- **Kept on purpose (same fault, part of the look Ron approved on hardware).** Both sites are annotated in the VHDL.
  - The lobe centre above the rim, `580 - x`: on hardware it is 0, the tile axis, not 580 − x.
  - The rim colour ramp, `300 - F`: reversed on hardware.
  - Both are independent of P12. Fixing them would move the lobes and recolour the rims: ask Ron before doing it.
- **Resolutions:** per-field arithmetic only, so SD / 720p / 1080p are as before.

**Build (v0.3.0, router1, `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh
brushfire`):** all six configs seed 1 (no router1 stall this time); iceunpack OK × 6.

| Config | Builder seed | Fmax (MHz) | LC | Shipped (after the skew screen) |
|---|---|---|---|---|
| HD Analog | router1 s1 | 85.39 | 7,120 | **router1 s13** (HSYNC −0.20 / data ≤ −0.80 ns, 92.37 MHz); s1's data was +0.35 |
| SD Analog | router1 s1 | 86.04 | 7,131 | as built |
| HD HDMI | router1 s1 | 83.49 | 7,120 | **router2 s16** (+1.96 / ≤ −0.78, 82.47 MHz); s1 was +0.32, the danger zone |
| SD HDMI | router1 s1 | 80.37 | 7,128 | as built |
| HD Dual | router1 s1 | 85.44 | 7,104 | router1 s1 kept (−1.12 / ≤ −1.24) |
| SD Dual | router1 s1 | 94.30 | 7,100 | as built |

- 7,100-7,131 / 7,680 LC (92.4-92.9 %), 23 / 32 EBR. `out/rev_b/ron/heirloom/brushfire.vmprog` is 494,836 bytes,
  unsigned.
- Skew screen: 94 / 109 HD HDMI routes timing-clean, 19 in the window.
- Spare: HD HDMI router1 s37 (+1.65 / ≤ −0.71, 87.37 MHz):
  `.heirloom_work/rb_brushfire/skew/brushfire_v030_spare_hd_hdmi_router1_s37.vmprog`. The strict runner-up, router2
  s45, closed at only 75.43 MHz. The v0.2.0 screen moved to `.heirloom_work/rb_brushfire/skew_v020/`.
- **A full builder rebuild re-routes seed 1 and undoes the re-seed.** Re-install with `.heirloom_work/skew_tools/
  install.sh brushfire router2 16` and `install.sh brushfire router1 13 hd_analog`.
