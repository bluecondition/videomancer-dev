# Hawser — amber rope tubes swinging over thin cords, with red glints

**v0.2.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run: no per-program review, the bulk-run rules
decided each call (no `pairs.txt` line for hawser).
| Was (v0.1.4) | Now (v0.2.0) |
|---|---|
| K5 Glints (glint size, glided; Ron's HW default 0) | **S9 Glints Camera / Rows** (default Camera). Camera = the old K5 at 0 (size offset -128 px: no cell glints, only the ones the camera / Osc sprouts), so **the default picture is unchanged**; Rows = the old K5 at 512, the photo's two rows of ragged red rings on the cord bundles. No glide now (a switch flips at once) |
| S8 Palette Amber / Lemon (default Amber) | **K5 Palette**, 10 steps: Photo (= Amber, default) / Lemon / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| S9 Mirror | **S7 Mirror** (same) |
| S7 Braid | **S8 Braid** (same) |
| S11 Source default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the lattice no longer lurches every 256 fields; same drift speed (no other use of `s_ot`) |

K1-K4, K6 (already Speed and Camera, K6 default 1023), S10 and P12 are unchanged. K4 stays Speed: no Ron note makes it
a hand-played control.

- **Palette steps 2..9** recolour the finished picture (the yolk block: luma band + warm side), stages 20-23 between
  the pixel path's stage-19 gate and the first output box; black (64 / 512 / 512) off the generated avid, what the
  boxes snap back to. Same 512 x 16 `C_KPAL` (snippet pasted unchanged into `hawser.py`, `post13 = True`: the output
  scales luma 13/16 after it; table identical to yolk's). Lemon still swaps the tube / cord ROM pages and the glint
  ring colours (`s_lemon`), as v0.1.4's switch did; the shared steps recolour the Amber picture.
- **K5 decode** as yolk (`s_k5p` = K5 x 10, step = bits 13..10, hysteresis an eighth of a step, both ends excepted).
  The step flags (`s_lemon`, `s_kpon`) follow the step every clock, so they change in the field it latches. Default
  index 0 (Photo), so no load-index code is needed.
- **Glide**: K5's glide slot (channel 4 of 7) is now idle; the other six channels keep their timing.
- **Presets** (K5 set on all eight): Lemon Clip (old S8 1) -> **K5 154**, the other seven K5 0. Old K5 Glints ->
  S9: only Camera Bend set it (640) -> **Rows** (nearest of 0 / 512; its glints are now 32 px smaller than its old
  +32 offset). Braid's S7 -> S8, Mirror Wire's S9 -> S7. **Camera Bend gets S11 = Video** (it is the camera bending the
  ropes, so it keeps the source its name relies on); the other seven follow the new Osc default.
- **Latency 24 -> 28** in every mode (`processing_delay_clks = 28`): `C_LAT` 28, sync ring read 25 back (was 21), box
  A input from the K5 stage (`s_bah` from `s_gav_sr(20)`), box B gate `s_gav_sr(22)` (was 18), final gate / avid at
  `C_LAT` - 2 / - 1.
- **Cost** (standalone synthesis vs v0.1.4): LUT 3,723 -> 3,757 (+34), DFF 2,548 -> 2,669 (+121), CARRY 1,323 -> 1,356
  (+33), RAM 22 -> 24; `emulate_transparency` 1 -> 1 (the line buffer, read-before-write by design). dupin: 0
  duplicate-input LUTs, 0 `CARRY I0==I1`.
- **Build** (stock flow, router1, 8 configs, `./build_heirloom.sh hawser`, every config on its first attempt, seed 1,
  62-75 s): HD Analog 88.29 / HD HDMI 87.80 / HD Dual 84.43 / HD Standalone 84.83 MHz; SD Analog 85.24 / SD HDMI
  85.39 / SD Dual 84.01 / SD Standalone 81.54 MHz; 6,634-6,884 / 7,680 LC (86-90 %); 24 EBR on HD Analog (28 on SD
  Dual). iceunpack OK x8; a fresh converter run is identical to the packed `program_config.bin`.
  Output: `out/rev_b/ron/heirloom/hawser.vmprog`; v0.1.4 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/hawser_v0.1.4.vmprog`.
- **HD HDMI line-risk reading** (seed 1, same as shipped; record only): `router1 hd_hdmi s1 Fmax 87.80 MHz | HDMI
  hs-clk +0.18 data -2.04..-0.39 | analog hs-clk +1.40 data -0.68..+1.29`. v0.1.4's hand-installed HD HDMI placement
  (router1 s25, chosen by the old skew screen) is gone: this build ships the builder's seed 1 in every config, per
  Ron's 12-05 rule. Not swept. If HD HDMI shows lines, re-seed that config.

**v0.1.0 built 2026-11-09, NOT flashed.** Heirloom from the video clips (phase 3), made from the still
`photos/vid/WIN_20231116_23_41_37_t3p5.png` (clip WIN_20231116_23_41_37, 9.5 s, frame at 3.5 s; the same patch at
0.5 s and in clip 23_43_35, where it is turned to lemon). Solid amber rope tubes with dark-orange edges and a silver
rim swing in S-curves over bundles of thin peach / amber / silver cords on a green-black ground. Red glints sit on the
cords in two rows. The swing grows from nothing at the left edge to about 300 px at the right, and the S-curves travel
up the frame. Presets are hand-written placeholders.

## Reading of the photo (measured)
Working files: `.heirloom_work/rb_hawser/` (`notes.md`; `pal14_*` = palfit k = 14; `thick.py` = tube runs per row;
`fitfm.py` / `fitmot.py` = the FM fits; `unwarp*.png` = the still with one family straightened; `profx2.py` =
the colour profiles; `proto.py` + `glint2.py` = the float proto; `imodel.py` = the integer model of the RTL).
- **Two strand families, each a frequency-modulated horizontal oscillator.** The phase is
  p = (x + x0) k (1 ∓ a w(y)), with w = (1 − cos 2π (y F + φ)) / 2. The swing is linear in x, so the left edge holds still
  and the right edge swings the most. Unwarping the still by either fit straightens that family (`unwarp.png`,
  `unwarp2.png`).
  - **Tubes.** Yellow-core left edges at y = 10: 103, 535, 955, 1385, 1810, so the period is 420 px (4.6 across).
    At w = 1 the strands move +67 / +155 / ~+235 / +293 px, which is 0.18 (x + 290). The ramp's zero sits 290 px
    left of the picture, about the HD hblank: the oscillator is hard-synced at hsync. The waveform is a cosine,
    1/F = 1120 lines, minimum at y = 125 (rms 9-11 px over 3 traced strands). Tube widths grow with the swing
    (82 → 100 px), as FM predicts.
  - **Cords.** Period 304 px, x0 = 146, depth −0.053 (they counter-swing a little), 1/F = 567 lines (≈ the tubes'
    second harmonic). They are bundles of three strands 55-58 px apart: peach (232, 175, 129), amber (219, 143, 62)
    and silver (203, 182, 183), each 25-30 px wide, then about 120 px of black.
- **Tube profile** (by tube phase): black to 0.85, then a dark-orange edge (137, 80, 0) at 0.85-0.92 and a yellow
  core (246, 178-209, 37-109, two highlights) at 0.93-0.11. It falls to dark olive (80, 66, 40) at 0.14, then a silver
  rim (169, 151, 147) at 0.17, and is black from 0.23. The tube is opaque from 0.85 round to 0.22 (~155 px).
- **Crossings.** In the (tube phase, cord phase) colour map the tube band covers every cord phase, so the tubes are
  keyed in front of the cords. Where a tube swings across a bundle you get the rope / braid look and black lens eyes.
- **Glints.** Red (216, 37, 24), salmon (222, 94, 81) and pink (239, 145, 141) with white-pink cores, ~5 % of
  pixels. They sit in two rows (y ≈ 200-460 and 480-800), one cluster per cord bundle (the red share peaks at cord
  phase 0.61, on the amber cord), drawn over everything. They take the form of diamond rings, red smudges and
  zigzag "lightning".
- **Palette** (palfit k = 14): black (8, 19, 6) 22 %; yellows / ambers 8 + 8 + 7.7 + 6.5 %; dark browns 8 + 7.7 %;
  orange 6 %; silver / greys 4 + 3.7 + 3 + 3 %.
- **Model vs still at defaults** (`cmpstat.py`, 960 × 540 classes):
  - black 22.4 / 25.2 %, IoU 0.70;
  - yellow 25.9 / 28.0 %, IoU 0.63;
  - silver 11.4 / 8.0 %;
  - glints 7.6 / 5.4 %;
  - mean |RGB| 27.3.

## Motion in the clip
- **Tube wave.** Its phase over the m-frames (t − 0.5, t, + 0.5, + 1.0, + 1.5 s) is 285, 167, −4, −198, −432 lines.
  The S-curves travel **up** at ≈ 360 lines/s: 0.32 cycle/s, ~3.1 s per writhe. The depth stays 0.16-0.18.
- **Cord wave.** It drifts up ≈ 20 lines/s, nearly static.
- **No horizontal drift** of either family (±6 px). The left 100 px are still (temporal std ≈ 0).
- **Glints** stay in their rows on the cords, but their shapes and colours change every frame.
- **The alternate stills** have the same geometry (tube depth 0.17-0.185, λ 1050-1190; cords −0.053, λ 560). Clip
  23_43_35 has the colouriser turned to lemon yellow, maroon rims, white cords and orange-red glints. Ron's knob across
  the clips was the colour, which is S8's Lemon page.
- **In the program.**
  - φ1 advances 5695 / 2^20 cycle per field at the default Speed (700), so the S-curves rise like the clip:
    `cmp_motion.png` is the model at + 0.5 / + 1.0 / + 1.5 s next to the m-frames.
  - The cord wave runs at 1/16 of that.
  - The glint cells re-roll every 2^15 of a glint phase that runs with |Speed| (≈ 2.6 × /s at the default), and their
    zigzag edges crawl.

## What it does
1. **Line engine** (per line, the NEXT line, ≈ 150 clocks):
   - θ1 = y F1 + φ1 and θ2 = 2 y F1 + φ2; under Braid, θ2 = θ1.
   - w = (1 − cos θ) / 2 from a quarter-sine ROM.
   - g1 = k1 (1 − a1 w1) and g2 = k2 (1 + a2 w2), the per-pixel phase steps.
   - The line starts p10 = (x_first + 290) g1 and p20 = (x_first + 146) g2.
   - The glint row terms: row (310 / 620 lines), 0.586 |dy|, a zigzag 24 tri(y / 62 + t), and the cell offset.
2. **Beam.** Two 29-bit phase DDAs (5 integer bits = the bundle index) and a zigzag DDA. Under Mirror they reverse at
   the centre pixel.
3. **Camera bend.** The camera / Osc sample × K6 gain is added to both phases.
4. **Colour.**
   - The tube ROM (keyed; Wire hollows its core) over the cord ROM (Braid swaps in a black-keyed tube page).
   - Glints on top: G = size(cell) − |dx + slant · dy| − 0.586 |dy| − zigzags + camera, with dx = (cord phase − 0.56)
     × cord period (px). Each cell (bundle × row × tick) reads a 256-entry table: size 8..118 px, 2-bit slant.
   - Ring colours by G: red, salmon, pink, a white line, pink, red, tinted red (the strand's luma), red, tinted red.
5. **Output.** The shell's two [1 2 2 2 2 2 2 2 1]/16 boxes (Y, U, V), luma 13/16, the blanking gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Tubes | The tube oscillator's frequency, so the tube count: period 420 px × 2^(−1.75 (k − 512) / 512) = 1.4 (0) .. 4.6 (512, the photo) .. 15 (1023) across. The tube width keeps its share of the period |
| K2 Wave | The LFO wavelength for both families: 1120 × 2^(−2 (k − 512) / 512) lines = 4480 (one gentle bow) .. 1120 (the photo) .. 280 (tight ripples). The cords run at half the wavelength |
| K3 Cords | The cord oscillator's frequency: period 304 px × 2^(−1.75 (k − 512) / 512) = 1.9 .. 6.3 (the photo) .. 21 bundles across. The glint cells follow the bundles |
| K4 Speed | Bipolar (±8 deadband at 512): the S-curves travel up (right) or down (left), v = d² · 45 / 256 / 2^20 cycle per field (d = k − 520). 700 = the clip (0.32 cycle/s), 1023 = 2.5 cycles/s. The cords move at 1/16, and the glints re-roll with it |
| K5 Glints | Glint size: (k − 512) / 4 px added to every cell. 0 = no glints, 512 = the photo, 1023 = big red rings filling the two rows |
| K6 Camera | How far the camera (or the Osc) bends the tubes and cords and sprouts glints (square law). The default 384 = 0.067 period (28 px of tube) per full luma plus ~34 px of glint; 1023 = 0.48 period |
| S7 Braid | Off (the photo) / On: the cords become a second set of tubes, black between them, swinging against the first on the same wave at 0.9 × the twist. A braid of crossing tubes with black eyes |
| S8 Palette | Amber (the photo) / Lemon (clip 23_43_35: lemon tubes, maroon / crimson rims, cool-white cords, black ground, orange-red glints) |
| S9 Mirror | Off / On: the right half mirrors the left. The still edges are at both sides and the wildest swing meets in the middle |
| S10 Tubes | Solid / Wire: the tube cores are hollow, so only the dark-orange edges and the silver rim remain and the cords show through |
| S11 Source | Video / Osc |
| P12 Twist | The tubes' swing depth a1 = 23 p / 65536. 0 = straight hanging tubes and cords, 435 = the photo (0.153), 1023 = 0.36 (the right-hand tubes swing ~2.4 periods, crossing their neighbours in a tangle). The cords counter-swing at 0.367 a1 |

## Video
- **Video mode (the default).**
  - Camera luma ((Y >> 2) − 16, one line buffer) × the K6 gain is added to both strand phases, so the tubes and cords
    bend around the picture.
  - Its positive part also sprouts glints: bright parts of the picture grow red rings.
  - At the default Camera the composition stays intact. With no input, Video mode is the photo.
- **Osc mode.** The shell's drifting 640 × 540 virtual-px triangle lattice, zero-mean and × 8, feeds the same path.
  - The ropes bend into slow zigzag kinks.
  - Glints sprout at the lattice peaks (glint term at 1/4 of Video's).
  - K6 scales both.

## Engine
- **Per-field sequencer** (vblank zone, zc 20..175).
  - A shared glide for K1..K6 and P12.
  - One serial 17 × 16 multiplier; loads use job codes registered a clock ahead.
  - An exp2 / quarter-sine ROM, shared with the line engine by zone time.
  - It computes k1, k2, the cord period in px, F1, the speed (d², × 45), the camera gain (k6², × 2298), a1 / a2, the
    glint size offset, and the per-resolution origin, centre and zigzag step.
  - It advances φ1, φ2 and the glint phase.
- **Per-line engine.** Kicked at each line start (line 0 at zc 1300) and computing the next line: one serial 22 × 16
  multiplier, 8 jobs.
- **Pixel path.** 18 stages to the colour register:
  - phases ride to stage 6;
  - the camera sample, then a 12 × 10 camera product;
  - bend on both phases;
  - palette and cell addresses;
  - dx = df × period (9 × 10);
  - EBR, then fabric copies;
  - key / compose, slant, |dx|, G, ring, glint colour, a pad, 10 bits.
- **Output conditioning** from the shell: two 9-tap boxes whose 8-back taps sit in block-RAM rings, with the per-line
  resync, luma 13/16, the blanking gate, and a sync ring.
- **ROMs** (`hawser.py` → `hawser_pkg.vhd`; Y / U / V in the hardware convention, U = Cr, luma pre-scaled 16 / 13,
  cap 940):
  - TUBE 512 × 32 (Amber / Lemon × 256: Y8 U8 V8, key, core);
  - CORD 1024 × 24 (cords Amber / Lemon, Braid tube pages);
  - SEQ 512 × 16 (exp2 + quarter sine);
  - SBOX 256 × 16 (glint cells);
  - plus a 2048 × 8 line buffer, four box rings and a sync ring.
- **Contracts.**
  - Generated avid; one latency (24) in every mode.
  - Virtual 1080-line coordinates (SD shows the centre 1440 virtual px).
  - No pixel-path multiply shares a stage with another operation.
- **Verified.**
  - GHDL 720p60 at decimation 1 with black input is **bit-exact with `imodel.py`** (mean |diff| 0.00).
  - Osc and camera renders match the model's structure.
  - Extremes at 30 warmup frames match the glide-aware model (`xcheck_all.png`): K1 / K2 / K3 at 0 with P12 1023,
    and all at 1023 with P12 0; Braid + Lemon + Mirror + Wire at Speed 1023; Osc with K6 1023 and Speed 0.
  - Motion: at Speed 1023 the RTL's φ1 keeps advancing (52000 after 5 fields against the model's 51535, and still
    rising at 9).
  - The sim caught a speed fold: `resize(v_d - 520, 9)` folds |d| ≥ 256 in GHDL *simulation*. It is now a slice.
    GHDL *synthesis* truncates (a test entity shows `n7(8 downto 0)`), so both builds produced the same bitstreams.

## Status
- **v0.1.0 built 2026-11-09 with ROUTER1, NOT flashed.**
  - Build command: `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh hawser`
    (or `NEXTPNR_ROUTER="--router router1" ./build_heirloom.sh hawser`).
  - Output: `out/rev_b/ron/heirloom/hawser.vmprog` (454,454 bytes, unsigned). iceunpack OK × 6.
- **Fmax (post-route, the builder's routed figure), all on seed 1.**

  | Config | Seed | Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | 1 | 85.34 | 6,840 |
  | HD HDMI | 1 | 90.99 | 6,834 |
  | HD Dual | 1 | 93.86 | 6,840 |
  | SD Analog | 1 | 90.65 | 6,836 |
  | SD HDMI | 1 | 92.82 | 6,836 |
  | SD Dual | 1 | 94.61 | 6,824 |

  6,824-6,840 / 7,680 LC (89 %), 22 / 32 EBR.
- `dupin.py`: 0 `CARRY I0==I1`. The one LUT with a duplicated sign input (the slant's 1.25 dy) was split before the
  build.
- Presets are hand-written placeholders: capture Ron's looks with `./capture_preset.sh`.
- **Watch on hardware:** no pin-skew screen was run. If HD HDMI shows lines, re-seed that config.

## Deviations from the photo
- **Glints** are a stylised generator: ragged nested diamond rings, one cell per cord bundle and row, re-rolled about
  2.6 × /s. The photo's are camera-like red smudges and zigzag lightning that change every frame. Placement and
  sizes differ (hashed cells), and the share is 7.6 % against 5.4 %.
- **Crossings** are a hard key (tube in front). The dark kinks / "thorns" at the photo's overlaps (red thorns in clip
  23_43_35) are not drawn.
- **The LFO** is a pure cosine. The photo's tubes have a steeper local fall near y ≈ 870-890.
- **Colours.** Silver reads a little more (11 % against 8 %) and yellow a little less (26 % against 28 %). The black
  ground share is 22 % against 25 %.
- **Softness** is horizontal only (the shell's output boxes). The photo's camera blur is also vertical, and its faint
  scanline texture is not drawn.
- **Mirror** does not mirror the camera / Osc bend.
- **Resolutions.**
  - 720p is identical to 1080p.
  - SD shows the centre 4:3 (virtual x 240..1680), so the photo's still left edge (the ramp's zero, x ≈ −290) is
    further off-screen. At SD the leftmost visible tube already swings ~±50 px.
  - Line widths are in virtual px, so they look the same at every resolution.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 384 -> 512 (v0.1.1). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 loads at 100 % (initial_value 1023), and bend / element programs get a 25 % stronger camera at the top of the knob.
- **Bend / element.** K6 Camera adds the camera luma to both strand phases (the tubes and cords bend) and its positive part sprouts glints.
- **Change.** The camera-gain constant in the sequencer's job 7 is 2873 instead of 2298 (×1.25): `c_g6h` = (K6² / 16) × 2873 >> 18, max 573 -> 716, inside its 10 bits. The 12 × 11 camera product peaks at 773 280 (Osc) in 23 bits; the glint term still clamps at 511. Logic and latency unchanged.
- **Render.** `.heirloom_work/rb_hawser/k6b/k6b_cmp.png` (bear, 720p60 / 4, K6 100 %, old against new, glide bypassed in the scratch copies). The same picture; the ropes bend further and more glint red grows over the bright areas.
- **Build** v0.1.2, router1, all six configs seed 1. HD Analog 86.16, HD HDMI 92.28, HD Dual 90.19 MHz (worst HD 86.16). 6824–6840 / 7680 LC, 22 / 32 EBR. Not flashed.

## v0.1.3: HW-captured defaults (2026-11-21)

Ron dialled the look in on hardware (v0.1.2), captured with `./capture_preset.sh --defaults`:
K1 Tubes 718, K2 Wave 486, K3 Cords 544, K4 Speed 763, K5 Glints 0, P12 Twist 678 (K6 Camera and S7-S11 unchanged).
K5 is continuous (glided, bipolar), so 0 loads as dialled. The vmprog was repacked from the v0.1.2 bitstreams (only
the settings block differs, 193 bytes), so timing, seeds and LC are as in v0.1.2. Presets are unchanged.

## v0.1.4: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`N - x` becomes `x - N`); the GHDL simulator
is correct, so sims showed the intended speed law. Audit list: `.heirloom_work/ghdl_sub_check/fix/lists/hawser.txt`.

**Site fixed:**
- **Line 546, K4 Speed left of the ±8 deadband:** `v_d := to_signed(504, 12) - v_d`, so d = 504 − k4 (1..504),
  direction down, speed d² · 45 / 256.
  - It had built as k4 − 504, and the 9-bit slice turned that into d = k4 + 8.
- **Was on hardware:** just left of the deadband (k4 503) the S-curves jumped to about full speed downward. Turning
  further left slowed them, almost to a stop at full left. The right half was correct.
- **Now:** the left half mirrors the right. The curves are slow just left of centre and fastest at full left.

**Remaps:** none. Ron's captured K4 default (763) is on the unaffected right half. The presets use K4 512 (deadband)
and 820, so nothing changes at the defaults or in any preset.

**Left as-is:** no other audited sites. `scan.py` lists nothing for hawser now.

**Build:** router1, all six on seed 1 (log `.heirloom_work/ghdl_sub_check/fix/logs/hawser.log`).
- Builder Fmax (MHz): HD Analog 85.34, SD Analog 85.34, HD HDMI 89.79, SD HDMI 88.07, HD Dual 89.95, SD Dual 82.39.
- 6,842–6,862 / 7,680 LC (89 %), 22 / 32 EBR. iceunpack OK ×6.
- **Shipped HD placements:**
  - HD HDMI router1 s25 (hand-installed), 90.82 MHz.
  - HD Analog and HD Dual builder s1.
  - Worst shipped HD: 85.34 MHz (HD Analog).

**HD HDMI skew.**
- v0.1.3 shipped the v0.1.2 builder bitstreams (router1 s1 on all six). No pin-skew screen had been run.
- The v0.1.4 builder's HD HDMI router1 s1 sat at +1.12 / ≤ **−0.24**: HSYNC was in the window but the data margin
  was too small.
- **Screen:** hd_hdmi router1 + router2 seeds 1–60, 104 routed (16 router2 timeouts), 103 timing-clean. Only 2 were in
  the window.
- **Installed HD HDMI router1 s25: +1.55 / ≤ −1.08, 90.82 MHz.**
- **Spare:** router2 s58 (+1.32 / ≤ −1.06, 82.39 MHz) in
  `.heirloom_work/rb_hawser/skew/hawser_v014_spare_hd_hdmi_router2_s58.vmprog`.
- **HD Analog:** s1 (−0.66 / ≤ −0.85) kept.
- **HD Dual:** s1 (−0.25 / ≤ −0.66) kept.
- **Backups:** the v0.1.3 VHDL, TOML and vmprog are in `.heirloom_work/rb_hawser/hawser_v013.*`.
- **Rebuilding:** a builder rebuild re-routes seed 1. Re-run `.heirloom_work/skew_tools/install.sh hawser router1 25`
  afterwards.
