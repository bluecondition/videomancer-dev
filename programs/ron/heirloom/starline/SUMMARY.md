# Starline — a neon star of nested tubes, its colours sweeping sideways

**v0.3.0 (2026-12-16): uniform Heirloom controls + a camera that comes through, not flashed.** Bulk run (Ron,
2026-12-15: no per-program review; the BRIEF's rules decide), plus the camera fix asked for after Ron's 12-13/14
camera-strength comparison ("the camera doesn't really come through on motley or starline").

| Was (v0.2.0) | Now (v0.3.0) |
|---|---|
| S10 Colour Neon / Ember (Cb inverted) | **K5 Palette**, 10 steps: Photo (= Neon) / **Fire** (= the old Ember, Cb inverted; renamed because Ember is a shared step) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Bands (hue-ramp period, knob, glided, default 539) | **S10 Bands Photo / Rainbow**: Photo = the old knob at 539 (the default picture unchanged), Rainbow = the old knob at 900 (the Rainbow Bars preset's value: about 270 px hue stripes, a full rainbow every ~1/7 of the width). Still through its own glide slot (`s_g5`, a ~0.5 s slide). No pair in pairs.txt and no other control sweeps the hue period, so the BRIEF's two-way switch |
| K4 Sweep | **K4 Sweep, kept** (not "Speed"): since v0.2.0 it is the hand-played sideways position of the colours (Ron: "Make K4 a performance knob rather than animation"), not the LFO rate the v0.1.x notes describe |
| K6 Etch (default 1023) | **K6 Camera**, default 1023: the same bend, **x 2 and folded at the star's rim** (below) |
| S11 Source, default Video | **S11 Source, default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits | 11 bits (2048 x 128 / x 96 are whole lattice periods: no lurch every 256 fields; `s_ot` has no other use) |

**The camera (the extra job).** Measured first (integer model `imodel.py` brought to v0.2.0, full 1920 x 1080
canvas, portrait / bear / totem scenes): the bend is neither smoothed nor slew-limited (per pixel, a 2-px
line-buffer sample, no filter). It acted on the wrong scale and one way only: Etch only ADDS camera luma to T
(up to 596 px), so a subject draws only as the 3 iso-contours where T + etch crosses the 3 default tubes, at
fixed luma levels near the centre (~480 / 570 / 680 of 876); anything brighter is pushed past the outermost
tube into the plain wash. A lit face (portrait) became an empty hole; only a mid-grey furry subject (bear) read.
(Also: the 12-14 levels sheet rendered only the top-left 480 x 270 virtual px of the canvas, the magenta corner,
because the sim raster is 480 x 270 at the 1080p timing ID; the star and the subject were off-picture there.)
- **x 2:** the camera etch is taken one bit higher (`v_s(18..8) & '0'`, 0 .. 2382 h = up to 1191 px per full
  luma at K6 100 %; K6 ~71 % = the old 100 %). The contour levels come down into the mid tones.
- **The fold (stage 6/7):** a pixel inside the star's rim (T + c <= Bo, Bo = 1.125 B per line, just past the
  outermost tube; B = b_k below the kink and in the fillet) that the etch pushes past the rim folds back inside:
  T' + c -> 2 Bo - (T' + c), clamped at 0. A bright subject is redrawn as more nested tubes instead of leaving the
  star; pixels already outside the rim are unchanged. Per line the engine computes Bo (state 158), the beam load
  `l_boc` = Bo - c and `l_fb` = 2 Bo - c; the pixel path adds two compares and one subtract beside the existing add.
- No camera value reaches a colour (it only moves T). Black input / K6 0 = no etch = no fold = the photo exactly
  (model bit-exact). The Osc keeps its x 4 of the old gain (not doubled) and folds as well: busier nested diamonds.
- Model sheet `.heirloom_work/uniformity/rollout/starline_work/proto/final_sheet.jpg` (rows: v0.2.0, v0.3.0 at K6
  100 %, at K6 71 %; columns: black, portrait, bear, Osc): after = the man's head dome, eyes, nose and beard drawn in
  contour tubes; the bear's face whole. Tried and dropped (same model): log-domain ripples of the tube phase
  (one-sided, around the field mean, phase-only: they wiggle the 3 arcs, no face), a signed etch around the field
  mean, triangle-folded etch amounts (the face's centre stays empty); x 2 alone already reads (eyes, outline,
  beard) but leaves the face's middle a black void. Fold cost ~180 LUT / 40 FF (ablation).

**Presets.** Ember Hooks (S10 Ember, K1 900) -> renamed **Fire Hooks**, K5 = 154 (Fire, step 1's centre: the same
look). Rainbow Bars (K5 Bands 900) -> **S10 Rainbow** (exactly 900). No preset set K4, K6 or S11 and none is named
for the camera, so all open on Osc now (plain Photo follows the default). Nothing to redial.

**The palette stage** is the yolk v0.4.0 block (`kpal_snippet` pasted unchanged into `starline.py`, `post13`: the
luma 13/16 comes after it), stages 37..40 between the compose and the output box; black off the generated avid;
the box's snap-back history follows the stage-40 avid. K5 decoded as yolk (knob x 10, eighth-step hysteresis, ends
excepted; default index 0 = Photo, so no load-index rule), with the step flags (Fire = `s_emb`, shared on) set from
the new step in the same field. **Latency 40 -> 44** in every mode (`C_LAT`: the generated-avid shift register and
the sync ring's read offset follow it; `processing_delay_clks` 44).

**Timing restructure.** The first build (all six other configs fine) had HD Standalone at 73.99 MHz: a
routing-bound (10 of 13.5 ns) path in the per-field sequencer's state 195 (tube counts: z_na + 16, clamp, the
band's c_nib / c_imb, z_nx), unchanged since v0.1.0. The band's half is now registered (`z_nb`) at 195 and decoded
at 200 (bit-exact; quasi-static, read only in active video): HD Standalone probe 91.22 MHz on seed 1.

dupin: 0 duplicate-input cells (no self-add rewrites). Cost (standalone synthesis against HEAD): LUT 3699 -> 3927
(+228), DFF 2641 -> 2835 (+194), CARRY 1359 -> 1458 (+99), RAM 23 -> 25. `emulate_transparency` 1 -> 1 (the line
buffer's kept read-before-write, as before; C_KPAL adds none).

**Build** (stock flow, router1, 8 configs, all seed 1, no fallbacks): HD Analog 95.71 / HD HDMI 84.62 / HD Dual
86.66 / HD Standalone 91.22 MHz, SD Analog 87.42 / SD HDMI 88.53 / SD Dual 88.61 / SD Standalone 89.89 MHz;
7,069-7,284 LC (92-95 %); 25 EBR on HD Analog, 29 on SD Dual (v0.2.0: 23). iceunpack OK x 8; program_config.bin
identical to a fresh converter run. HD HDMI line-risk reading (record only): router1 s1 84.62 MHz, HDMI HSYNC-clk
+0.30 ns, data -1.83..+0.00 ns (same bitstream as shipped). vmprog `out/rev_b/ron/heirloom/starline.vmprog`
(661,409 bytes); v0.2.0 archived as `out/rev_b/ron/_archive/heirloom_2026-12-15/starline_v0.2.0.vmprog`. Log
`.heirloom_work/uniformity/rollout/builds/starline.log` (the first build, before the state-195 split, HD Standalone
73.99 MHz and SD Standalone on fallback seed 2: `.heirloom_work/uniformity/rollout/starline_work/build1.log`).

**v0.1.0 built 2026-11-09, not flashed.** Heirloom (video phase), rebuilt from the clip
`photos/vid/WIN_20231218_21_31_11` at 3.0 s. Presets are hand-written placeholders.

## Reading of the photo
Working files are in `.heirloom_work/rb_starline/` (`notes.md` has the measurements).
- **The drawing.** A neon "star" drawn as bundles of 2–4 thin bright tubes, on black and on a magenta wash.
  - A left point at (313, 775) and a right point at (1810, 775). Both are sharp cusps on one row, the kink row.
  - A ")" arc runs from the left point up to an apex near (830, 600), then off the left edge at y ≈ 320. A
    mirrored "(" arc has its apex near (1300–1360, 590) and leaves the right edge at y ≈ 340. Each arc has three
    nested tubes.
  - A V of 2–3 tubes runs from both points down to a rounded bottom at (1062, 888–913).
  - A band of 3–4 tubes crosses the full width. It dips to a rounded V at (1071, 374) and rises to y ≈ 255 at
    the edges; the tubes are 10 px apart at the dip and 60 px apart at the edges.
- **Field.** Every contour is symmetric about x = 1071: T = |x − 1071|, and the two halves overlay on a T–y plot.
  - Arcs: the outer tube is b(y) − T = 0, with b(y) = 395 + q·(y − 605)². q is 0.0075 above the apex and
    0.0118 below it, down to the kink row (b = 736). Below the kink a straight fall of 5.36 px per line makes
    the V.
  - On the arcs the nested tubes are geometric, at ratios 1, 0.85 and 0.71 (0.24 octave apart). Below the kink
    they run parallel.
  - Band: rays from the dip, with slopes of 0.11, 0.16, 0.21 and 0.27 px per unit of T (geometric, 0.45 octave
    apart).
  - Tube width is constant in pixels: about 10 px tall on the V and 15 px wide on the arcs.
- **Colour.** One 1-D hue ramp in x, read through a colouriser.
  - Tube colour by x: pink-white (x < 700), then white, yellow (850–1000), green (1050–1500), yellow
    (1600–1700), pink at the right point and magenta (x > 1800).
  - Wash: magenta over the first quarter of the ramp, violet at the left edge, maroon at the bottom left, and
    black under the green part. A soft green glow sits above the band's dip.
  - A thin bright vertical line at x = 312, full height, marks the ramp's reset.
  - In the right third the tubes are beaded: sample-and-hold blocks of about 40 px. A top-right "ladder" is cut
    into vertical stripes about 35 px wide.
- **Texture.** Soft everywhere: a camera/CRT blur of about 6 px.
- **Fit at the defaults.** Integer model vs the still at 1920 × 1080:
  - mean |RGB| error 23.3;
  - 60 px block luma std 15.5, against the still's 15.4;
  - 14 of the 16 cells of a 4 × 4 region-mean grid are within 22 levels. The other two are the top-right ladder
    (77 vs 35) and the bottom-centre wash (103 vs 63).

## Motion in the clip
- **The star holds still.** Through the 12 s clip the points, kink row and apexes stay within ±20 px. No knob is
  turned.
- **The colours sweep sideways on a slow LFO,** carrying the hue ramp, the reset line and the bead zone.
  - The reset line sits at 1275, 725, 308, 100, 132, 428 and 868 px, for t − 1.0 to t + 2.0 s in 0.5 s steps.
  - Fit: x_v(t) = 1913 − 1826·cos(2π(t − 3.7 s)/8.7 s). The peak speed is about 1100–1400 px/s, and the line turns
    round at about 150 px.
  - The ramp is line-locked, with a period of about 2200 px (the 1080p line including blanking). Only that
    period reproduces the dark right edge at t + 0.5 s and t + 1.0 s.
  - For about 4 s of each cycle the reset line is hidden past the right edge.

## What it does
1. **Distance.** T = |x − 1071| in virtual px, rounded near the centre (128 + dx²/512 h for dx < 128 px). Etch
   adds camera (or Osc) luma to T.
2. **Star comb.** Tubes sit where log2 B(y) − log2(T + c(y)) = i/4 octave.
   - Above the kink row, B = 395 + q·(y − 605)²: the arcs.
   - Below it, B holds the kink value and c = 5·(y − y_k): the V's parallel lines.
   - At the points, a parabolic fillet over ±4 rows removes the crease that a hard kink leaves on its row.
3. **Band comb.** Tubes sit where log2 a(y) − log2 T = j/2 octave, with a = 8.7·(374 − y): rays from the dip.
4. **Tubes.**
   - The nearest tube is found by rounding in the log domain, and its position t_i comes back through an exp2 ROM.
   - The distance |T − t_i| is scaled by 1/sqrt(1 + slope²) per line (a fixed 29/256 for the band), so the tubes
     keep a constant pixel width.
   - A profile ROM turns the distance into {tube, glow}. P12 fades the last tube in by quarters.
5. **Colour.**
   - k = the wash level (per line) + the tube/glow intensity, attenuated under the wash.
   - u = (x − x_v)/2200 is the hue ramp, and x_v rides the LFO.
   - The 2048-entry LUT {u7, k4} is dithered with a period-8 pattern that the output box cancels.
   - The reset line is drawn where |u| is small.
6. **Beads.** Where the ramp passes green (u 0.45–0.80), x is sampled and held in 8 px steps and hashed 32 px
   blocks are darkened. This chains the tubes into beads.
7. **Output.**
   - Y, U and V go through one [1 2 2 2 2 2 2 2 1]/16 box. It gives the softness and is the HD HDMI bar fix, and
     it resyncs to neutral after 8 blank samples.
   - Luma is scaled 13/16 before the blanking gate. Palette luma is pre-scaled 16/13 and capped at 940.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Arcs | the arcs' curvature, ×1/4 .. ×4 (exponential): near-straight sides (0) .. the clip (512) .. tight hooks curling back (1023) |
| K2 Waist | the arcs' apex distance from the centre: 0 = the arcs touch in a lens at the centre, 449 = the clip (395 px), 1023 = pushed out to the edges (900 px) |
| K3 Points | the row of the two points, where the V starts: high (line 560) .. the clip (774) .. low (line 1000) |
| K4 Sweep | the colour LFO's period, exponential: 62 s (0) .. the clip's 8.7 s (512) .. 1.2 s (1023) |
| K5 Bands | the hue ramp's period: two lines' worth, broad colour fields (0) .. one line, the clip (512) .. 137 px rainbow stripes (1023) |
| K6 Etch | how far the camera (or the Osc) bends the tubes, square law: 0 .. 74 px per full luma at 420 .. 436 px at 1023 |
| S7 Mirror | Off (the clip) / On: the star mirrored about its point row. The arcs curl below as well and the V is gone, giving a four-armed star |
| S8 Beads | Zone (the clip: beads where the ramp passes green) / All: a 32 × 16 px mosaic over the whole picture |
| S9 Wash | On (the clip) / Off: tubes, glow and the reset line on black |
| S10 Colour | Neon (the clip) / Ember: Cb inverted, giving an orange-red wash with cyan-blue tubes |
| S11 Source | Video / Osc |
| P12 Neon | the tube count, 1 .. 12 (glided): 0 % = one tube per family, a bare outline; 187 = three, the clip; 100 % = a dozen nested tubes that fill the star into a glowing tunnel |

**Presets:**
- Photo
- Tunnel (P12 100 %)
- Four Arms (Mirror, P12 400)
- Ember Hooks (Ember, K1 900)
- Rainbow Bars (K5 900, K4 700)
- Mosaic (Beads All, P12 300)
- Bare Tubes (Wash Off, K2 250)
- Lens (K2 60, K1 300)

## Video
- **Video mode (the default).** Camera luma − 64 (10 bits, from a one-line buffer at every other pixel) is added
  to T as Etch × luma. Bright areas pull the tubes in toward the centre line.
  - At the default Etch (74 px per full luma) the selfie bends and frays the tubes, and the star still reads.
  - With no input, Video mode shows the still.
- **Osc mode.** A drifting 2-D triangle lattice replaces the camera.
  - Its cells are about 320 × 270 virtual px. It drifts about 38 px/s right and 24 lines/s down, and it is
    sharpened (3v − 510, clipped).
  - It enters the same path at 4× the camera gain. At the default Etch the tubes zigzag into polygon outlines up
    to about 257 px out: an unmistakable flip.

## Engine
- **Per-field sequencer (vblank zone).** One serial right-shift multiplier (16 steps per slot, 18 slots), a shared
  glide, and log2 borrowed from the pixel path's ROM. It computes:
  - the arc curvatures (exp2 of K1), the apex distance and the kink row, b at the kink and its log2;
  - the upper arm's slope at the kink, and its 1/sqrt(1 + slope²);
  - the tube counts and the glow weight, from P12;
  - the hue step (exp2 of K5), the LFO rate (exp2 of K4), the LFO phase and its smoothstep-cosine, x_v and the
    line-start hue;
  - the etch gain (K6²).
- **Per-line engine.** It is kicked at each line start and computes the NEXT line on one serial multiplier, well
  inside SD's 858 clocks:
  - b(y), and the slope's 1/sqrt(1 + slope²) from a 64-entry table;
  - a(y), c(y) and the fillet;
  - the wash level and its attenuation code;
  - two log2 values, borrowed from the pixel path's log2 ROM in hblank.
- **Beam.**
  - A DDA carries x and the hue phase.
  - A late copy, aligned to pixel stage 24, carries the bead hash, the hue phase for the bead zone and the reset
    line, and the colour index's u and dither.
  - The colour index takes u and the dither 5 px ahead of its own pixel. This is invisible on a 2200 px ramp.
- **Pixel path (40 stages).** In order:
  - S&H hold, |x − centre|, the rounded-centre ROM and etch;
  - the log2 ROM, two combs and the nearest tube;
  - two exp2 ROMs, the distances × g and two profile ROMs;
  - tube/glow max, beads, intensity and wash attenuation;
  - the colour LUT (3 × 2048 × 8), compose, the box, 13/16 and the gate.
- **Memory.** 23 EBR:
  - the colour LUT (12) and the line buffer (3);
  - one log2 ROM, two exp2 ROMs, the rounded-centre ROM and two profile ROMs;
  - a T delay ring and a sync delay ring, both `no_rw_check`.

  The sync ring replaces 120 shift-register FFs. A testbench (`tbs/tb_sync.vhd`) shows that it delays hsync,
  vsync and field exactly like the old shift register (C_LAT − 1 = 39 clocks), with avid unchanged.
- **Contracts.**
  - The generated avid.
  - One latency, C_LAT 40 (= processing_delay_clks), in every mode.
  - Virtual 1080-line coordinates. SD shows the centre 4:3.
  - Colours in the hardware convention (U = Cr, V = Cb).
- **Verified (GHDL, 720p60, decimation 1, real timing ID).**
  - The default frame with a black input is 99.76 % bit-exact against the integer model `imodel.py`. The rest is
    within 16 codes.
  - Osc and selfie-camera frames are in `cmp_final.png`.
  - `thincheck.py` finds no single-row horizontal run of 24 px or more at the defaults, at P12 0 % and 100 %, or
    with any switch on. Only K1 = 0 leaves one 27 px run.
  - Not checked by sim: SD, interlace, and motion over time. These are reasoned from the code and the model;
    `cmp_motion.png` shows the model against the clip over time.

## Status
- **v0.1.0 built 2026-11-09 with router1, NOT flashed.**
  - Build command: `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh starline`
    (or `NEXTPNR_ROUTER="--router router1" ./build_heirloom.sh starline`).
  - All six configs passed on seed 1. Post-route Fmax:

    | Config | Fmax |
    |---|---|
    | HD Analog | 92.85 MHz |
    | HD HDMI | 87.11 MHz |
    | HD Dual | 93.31 MHz |
    | SD Analog | 90.97 MHz |
    | SD HDMI | 86.48 MHz |
    | SD Dual | 88.05 MHz |
  - 7,078–7,119 / 7,680 LC (92 %), 23 / 32 EBR. Every bitstream passed iceunpack.
  - Output: `out/rev_b/ron/heirloom/starline.vmprog`.
  - Standalone synth: 3776 LUT, 2713 FF, 1346 carry. dupin shows 0 `CARRY I0==I1`.
- **Timing history.**
  - An earlier netlist missed timing on a fused intensity / attenuation stage at 59 MHz; that stage was split.
  - The build before the final one (all six on seed 1, 89.8–99.0 MHz) sat at 7,209–7,242 LC. It was trimmed
    under budget by moving the sync shift registers into an EBR and dropping the hue-index carry pipe.
- **Watch on hardware.** No pin-skew seed screening was run. If HD HDMI shows lines, re-seed that config.

## Deviations
- **Resolutions.**
  - 720p shows the same picture as 1080p.
  - SD shows the centre 4:3 (virtual x 240–1680), so the right point and the tip of the right arc fall off the
    right edge. The left point stays on screen.
  - Tube widths are in virtual px, so they look the same at every resolution. SD is softer, because the box is
    per output pixel.
- **Not drawn.** The faint seam along the kink row left of the left point, and the faint whitish arcs in the
  top-left magenta glow.
- **Ladder and wash.** The top-right ladder is drawn as beaded band tubes. Its dark gaps and the blue patch at the
  right edge are not reproduced, so that region is brighter than the still (region mean 77 vs 35). The
  bottom-centre wash is also brighter (103 vs 63).
- **Spacing.** Tube spacing is quantised to 1/4 octave on the star (still 0.24) and 1/2 octave on the band (still
  0.45), so the band's rays spread slightly wider. The V falls 5 px per line, against a fitted 5.36.
- **Beads.** The beads are hashed 32 px blocks darkened in the zone, an approximation of the clip's dot chains.
- **Hue ramp.** The 2200 px line-locked period is inferred from the motion; shift-matching on one frame gave
  1875–1925 px. The LFO is a smoothstep approximation of the fitted cosine.
- **Softness.** One output box, not two. Part of the still's softness comes from the tube and glow profiles
  instead.
- **Cut for budget.** The colour index reads its u and dither 5 px ahead of its pixel (invisible), and the sync
  delay moved into an EBR (no visible change).
- **K1 extreme.** K1 = 0 leaves one 27 px single-row bright run at the point row. The defaults and P12 0 % and
  100 % are clean.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 420 -> 512 (v0.1.1). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

- **Classification: bend.** K6 Etch adds camera (or Osc) luma to the tube coordinate T, so the tubes bend; the camera picture itself is never shown.
- **Change (v0.1.2):** the per-field etch gain `c_eg` (etch² >> 12, 0 .. 255) is now `g + (g >> 2)` (0 .. 318, 9 bits), in the sequencer state that already latched it. The two pixel partials `p4_ea / p4_eb` widened 13 -> 14 bits and their sum `v_s` 18 -> 19 bits (camera max 959 × 318 = 304 962); the camera etch now takes `v_s(18 .. 8)` (≤ 1191, inside the existing 12-bit T + etch clamp). The Osc (0 .. 765) stays under 2^18, so its ×4 path is unchanged. K6 default 1023 (TOML).
- **Render check:** `.heirloom_work/rb_starline/k6b/k6b_cmp.png` (old vs new at K6 100 %, bear, 720p dec 4: the top-left crop, the camera blotches pushed further, no wrap).
- **Build:** router1, all six on seed 1. HD worst 87.41 MHz (HD Analog 87.41, HD HDMI 93.22, HD Dual 87.52), LC 7130.

## v0.1.3: HW-captured defaults (2026-11-20)

Ron dialled the look in on hardware (v0.1.2), captured with `./capture_preset.sh --defaults`:
K1 Arcs 747, K2 Waist 480, K3 Points 565, K4 Sweep 680, K5 Bands 539, P12 Neon 175 (K6 Etch and S7-S11 unchanged).
The vmprog was repacked from the v0.1.2 bitstreams (only the settings block differs, 186 bytes), so timing, seeds and
LC are as in v0.1.2. Presets are unchanged.

## v0.2.0: Ron's preview notes (2026-11-20)

Ron (Heirloom Preview Queue, rework on v0.1.0): "Make K4 a performance knob rather than animation".

- **K4 Sweep before:** the colour LFO's rate, exponential (62 s period at 0 .. the clip's 8.7 s at 512 .. 1.2 s at
  1023). The LFO phase went through a smoothstep cosine to x_v = 87 .. 3739 px, the hue ramp's sideways offset
  (u = (x − x_v)/2200), so the colours, the reset line and the bead zone slid back and forth on their own.
- **K4 Sweep now:** that offset, played by hand. x_v = the clip's 618 h (the reset line at x ≈ 309 px, the still)
  + 560 kd / 64 h, kd = K4 − 512 with the usual ±8 deadband: ±4400 h = **±2200 px, one full hue-ramp period each way
  at the clip's Bands** (more at narrow Bands, ~0.5 period at K5 = 0). Right slides the colours right. The offset only
  enters u0 = c_us (x_st − x_v) mod 2^24, so it wraps like a phase: both ends show the clip's colours again, a full
  colour cycle away. The span is 2 periods over the whole travel (the LFO swept 1.66).
- K4 joins the shared glide (channel 5, P12 moves to 6), so a fast turn slides the colours smoothly and pot noise
  can't jitter them. Display −100 .. 100, default 512 (the captured 680 was a speed, meaningless as a position; the
  other captured defaults are kept).
- Removed: the LFO phase and rate (c_p, c_rate), the rate exp2 lookup, the f² / smoothstep products (slots 9-12) and
  their states. Slot 13 now multiplies |kd| × 560; z_dx is computed 15-bit signed (3182 .. 12470), so negative offsets
  are fine.
- Presets: Rainbow Bars dropped its K4 700 (a speed); no other preset used K4.
- **Build** v0.2.0, router1, all six seed 1: HD Analog 89.87, HD HDMI 91.71, HD Dual 82.74 MHz (worst HD 82.74);
  SD 91.43 / 82.75 / 88.90 MHz. 6970–6992 / 7680 LC (~140 fewer than v0.1.2), 23 / 32 EBR; iceunpack OK ×6.
  v0.1.3's VHDL, TOML and vmprog are in `.heirloom_work/rb_starline/` (`*_v013.*`). Not simulated, not flashed.
