# Coral — a red bulb and a chevron eye in fans of red and cyan coral rings

**v0.2.0 (2026-12-15): uniform Heirloom controls (batch 1), not flashed.** Ron's list, approved 2026-12-15.
| Was (v0.1.5) | Now (v0.2.0) |
|---|---|
| S8 Palette Coral / Lagoon (default Lagoon) | **K5 Palette**, 10 steps: Photo (= Coral) / **Lagoon (default)** / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| K5 Bulb (default 425) | **removed**: its term frozen at Ron's 425 (outer-zone level fz = 794, the shapes widen by g − 726 px); P12 Swell widens the same shapes |
| S9 Twin | **S7 Twin** |
| S7 Flip | **S8 Flip** |
| S9 (Twin, moved to S7) | **S9 unused**: no TOML block, so the switch is unlabelled (the converter packs 11/12 parameters, the packer validates it) |
| K6 Camera default 451 | **K6 default 1023** (100 %) |
| S11 Source default Video | **S11 default Osc** |
| Osc drift counter `s_ot` 8 bits | 11 bits: the line starts (× 128) and the field start (× 96) now wrap on whole lattice periods, so the lattice no longer lurches every 256 fields; same drift speed |

K1-K4, P12 and S10 are unchanged.

**The shared steps (2..9) are keyed on coral's band scalar, not on luma.** Coral's own palettes are nearly flat in
luma (Y 490-520 except the red), so a recolour keyed on output luma, as in yolk, would wash the rings into one or two
bands. The palette stage reads the scalar w (0-255) that indexes the palette ROM, after the fold, the ground floor,
the outer zone, the solid shapes and Steps.
- **Band** = w >> 3 (0 in the gaps .. 31 on the crests and solid shapes; the accent from w 216).
- **Warm** = the Photo palette's U >= 512 at that w. Whenever a shared step is on, the palette ROM reads Photo, so
  that U is already in the pipeline (one FF). The Photo palette runs cyan → blue → violet → pink → red, and its U
  crosses 512 at w = 120, exactly the start of band 15: bands 0-14 take the cool ramp (ground → B), bands 15-31 the
  warm ramp (A → accent). Each ring runs ground, B, A, accent, so all four colours of every palette show. Steps
  (S10) gives three tones (band 5 cool, band 17 warm, the accent).
- Same 512 × 16 `C_KPAL` from the shared snippet (pasted unchanged into `coral.py`, `post13 = True`: the 13/16 luma
  comes after the stage); the generated table is identical to yolk's.
- The ripple is added to Y/U/V after the palette ROM, so the shared steps are flat-toned (no ripple bricks).

**K5 default (label index 1).** The firmware loads the label index, not a position. For the first 16 fields after
configuration a register value < 10 selects that step directly. After that, 1..9 hold the current step: the index
stays in the register until the knob turns or a preset loads, so a plain zone decode would drop Lagoon to Photo at
field 17. 0 decodes as Photo; a turned knob takes Photo at ≤ 89, above that range. Hysteresis as in yolk (an eighth
of a step, both ends excepted).

**Presets.**
- K5 Bulb dropped from every preset (only Red Tide set it: 424; v0.1.5's glide settled at 426 for both 424 and 425,
  so 425 is within a pixel).
- Old S8 Palette was Lagoon on all eight (explicit on Lagoon Twins, the default elsewhere) → **K5 = 154** on all
  eight, set explicitly: the converter fills an unset labelled knob with round(1 × 1023 / 9) = 114, which is inside
  step 1's hysteresis edge and would not be taken from another step.
- Hanging Bulb: S7 Flip 1 → **S8 1**. Lagoon Twins: S9 Twin 1 → **S7 1**.
- Presets that don't set K6 or S11 follow the new defaults (K6 100 %, Osc); Camera Coral keeps K6 800.

**Latency 24 → 28.** The 4-clock palette stage (address, table read, fabric copy, select; black off the generated
avid) sits at stages 20-23 ahead of the two output boxes. Every later tap moved by 4: box histories and box B's
input gate (`s_gav_sr` 20 / 22), the final gate and avid (`C_LAT` − 2 / − 1), the sync ring read (`rg_wa − 25`).
`processing_delay_clks = 28`.

**Cost** (standalone synthesis, v0.1.5 → v0.2.0): LUT 3,354 → 3,344 (−10: the K5 glide slot and the Bulb maths
went), DFF 2,104 → 2,270 (+166), CARRY 1,235 → 1,242, EBR 23 → 25 (`C_KPAL`). `emulate_transparency` 1 in both: the
line buffer, kept read-before-write by design.

**Build** (stock flow, router1, 8 configs, `./build_heirloom.sh coral`): HD Analog 78.47 / HD HDMI 86.14 /
HD Dual 75.45 / HD Standalone 86.56 MHz, SD Analog 81.06 / SD HDMI 81.06 / SD Dual 80.48 / SD Standalone 87.86 MHz;
5,882-6,114 / 7,680 LC (77-80 %); 25 EBR on HD Analog (29 on SD Dual). Every config routed in 48-58 s, so on the
first attempt (seed 1; the stock log doesn't print the seed). HD Dual has the thinnest margin (+1.2 MHz).
iceunpack OK ×8; a fresh converter run is identical to the packed `program_config.bin`.
Output: `out/rev_b/ron/heirloom/coral.vmprog`; v0.1.5 archived as
`out/rev_b/ron/_archive/heirloom_2026-12-15/coral_v0.1.5.vmprog`.

**v0.1.1 built 2026-11-09, NOT flashed.** Heirloom from the video clips (phase 3), made from the still
`photos/vid/WIN_20230905_00_44_28_t0p5.png` (clip WIN_20230905_00_44_28, frame 15 at 0.5 s). The 17 s clip, and clip
WIN_20230905_00_44_50, is one patch cycling with an 8.9 s period, with no knob turned. The still shows a solid red
hexagon bulb at the bottom centre, a solid red "v" bar over it whose ends hook down round the bulb, a solid red
triangle above, an eye of red chevrons, and fans of red/cyan arcs sweeping down from the upper corners. The ground is
violet-pink with a cyan sky, and everything is mirrored left-right. Fine diagonal ripples cross the picture, held in
bricks off the red, and the line starts are held. Presets are hand-written placeholders.

## v0.1.1 (review revision)
The three big solid-red shapes now carry the picture. In v0.1.0 they were a red-outlined diamond, thin outlines and
a notched heart.
- **The solid shapes are a table measured on the still** (`shapetab.py`, mirror axis x 1014, strict red
  R > 238, G < 95, B < 60, left and right halves edge-averaged). Each pair of shape rows holds a central run
  [Nc, Wc) and an outer run [Hi, Ho) in virtual px from the centre (512 × 32 ROM). Pixels inside either run are
  solid red.
  - **Triangle:** apex (1010, 385), flat base at y 522, half-width 132.
  - **Hooked bar:** about 40 px thick, top edge (1010, 565) → (590, 520), hooks curling down to about (420, 870).
  - **Hexagon bulb:** top 650–668 (the slight v kept), widest X 348 at y 800, narrowing to 190 at y 1070. Below the
    frame it is extrapolated to a point at y 1356, so the whole bulb shows when the shapes ride up.
- **The shapes ride the rolling sine.** Their rows are translated down by the roll since the still:
  (θ0_still − θ0) × 2215 lines, wrapping every 2215 lines. The bulb sinks off the bottom, comes back from the top
  in the bulb-top phase, and sweeps down through the middle, as in the clip.
- **They widen and narrow** by (K5 − 512) + (g − 639) virtual px, plus the camera term / 8. So K5 = 0 and
  P12 = 0 % still have no solid red, and Swell 100 % is still the red tide.
- **The travelling outer zone** (F > fz) moved up from 1.25 to 2.42 bands at the default, so it no longer draws its
  own heart-shaped bulb at the still's phase. It still floods at Bulb 1023 and Swell 100 %.
- The quarter-sine ROM shrank to 512 entries to make room: 2 EBR, a negligible change to the field.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_coral/`: `notes.md`; `wmap.py` (the palette inversion); `kymo*.npy`,
`outerzone.py`, `fourier.py` (the motion); `runs.py`, `shapetab.py` (the solid shapes); `sw*.png` (the sweeps);
`imodel.py` (the integer model); `sheet.py`.
- **Mirror.** Every frame of both clips is mirror-symmetric, about x 1012–1015 of 1920 (capture px).
- **Colouriser.** One scalar w runs through a 1-D palette: cyan (0, 170, 240) → blue (72, 130, 242) → violet
  (140, 110, 225) → pink (205, 95, 145) → red (255, 45, 0).
  - k-means (k = 12) shares: red 23.5 %, cyan 13.8 %, blue 10.8 %, violet/lavender 20.4 %, pink 10.0 %, the rest
    mixed fringe tones.
  - Luma is nearly constant (hw Y 490–520), except the red (Y 395–460).
  - Every thin red band is a peak of w, with the colours running red → pink → violet → blue → cyan → back between
    bands. That is a triangle wavefolder.
  - The corner fans swing the full red ↔ cyan; the centre stays violet.
- **Solid shapes**, X measured from the centre: the triangle, the hooked "v" bar and the hexagon bulb as listed above.
  The small top spike (|X| < 45, y 0–155) and the chevron (apex (1010, 236)) are fold bands.
- **Corner fans.** Concentric about (50, −200), with pulses about 50 px apart near r 500–700.
- **Textures.**
  - Fine diagonal ripples, 27 px at 45° on the red and 53 px in the ground, held in about 48-px bricks off the red.
  - The left 78 px of every line are held.
  - 2–4 px line jitter on the left-facing red edges.
  - A 1–3 px dark capture border.
- **Fit.** Annealed closed-form fits got stuck. The field kept was hand-tuned against the still and nine phases of
  the cycle:
  `F = 2.5 cos(2π(y − yr)/2215) − 3.5 (1 − cos(π|X|/1000))/2 − 3 max(0, 1 − |X|/420 − |Y|/ry)` bands,
  with ry = 250 / 420 about y 430, and the band phase 0.815.
- **Result.** At 720p the RTL's red share is 28.7 % against the still's 25.6 %; mean |RGB| against the still is
  54.1 (58.3 in v0.1.0).

## Motion in the clip
- **One cycle, no knob.** The clip is one 264-frame cycle, **8.92 s** at 29.61 fps (frame differences and the
  kymographs repeat).
  - The cycle runs: bulb-bottom (the still) → nested diamonds (3.8 s) → bulb-top (7.3 s, the vertical mirror) →
    the bulb sweeping down through the middle (8.2–8.8 s) → bulb-bottom.
- **What moves.** Per pixel, the solid-red run of each cycle is centred at t = 245.8 + 0.1192 (y − 520) frames,
  the same at every x.
  - That is an x-independent vertical sine rolling **down 8.39 lines/frame = 248 lines/s**, wavelength 2215 lines.
  - Band orientation at the sides sweeps from +70° to −70° and back.
- **What the program does with it.** The sine's phase steps (700 − 520) × 174 = 31,320 / 2²⁴ per field at K4 = 700:
  536 fields = 8.94 s, 248 lines/s down.
  - The solid shapes translate with it.
  - The model at −0.5 / +0.5 / +1.0 / +1.5 s moves like the m-frames (`cmp_motion.png`, `cyc_model.png`): the bulb
    and bar sink off the bottom, the chevrons multiply into nested diamonds, the fans straighten, and the bulb comes
    back from the top.
  - The ripples are static (≤ 1 px/frame in the clip).

## What it does
1. **Per line**, the engine computes the NEXT line's values:
   - the diamond row P = D − |y − 430| · ky;
   - the sine phase θ0 + y · 7574, through a 512-entry quarter-sine ROM, gives R = g cos θ;
   - the ground floor 13 + 3·max(cos + 0.3, 0)/1024;
   - a ±2-px tear jitter on about half the lines (an LFSR);
   - the ripple phase at the line start;
   - the shape row yr = y − offset (mod 2215). For 384 ≤ yr < 1408 it reads the shape ROM and latches
     Nc, Wc, Hi and Ho.
2. **Per pixel**:
   - x is held at virtual px 78 and jittered. X = |x − 960|, with an optional Twin fold.
   - Hx = A·HT[X]/256; the diamond key is max(0, P − X·kx).
   - F = R − Hx − diamond + camera, in Q8 bands.
   - G = F × Rings − 0.815. w = 255 − 2·dist(G, nearest band), floored at wf.
   - w = 255 (solid red) where F > fz, or inside a shape run: X − grow < Wc and X ≥ Nc (central), or
     X + grow ≥ Hi and X − grow < Ho (outer). grow = (K5 − 512) + (g − 639) + camera/8.
   - Steps posterises w. A palette ROM (Coral / Lagoon) gives Y / U / V.
   - The ripple is added: a lighter orange on the red, olive / violet bricks elsewhere.
3. **Output.** Two [1 2 2 2 2 2 2 2 1]/16 boxes on Y, U and V with the running-sum resync, luma 13/16 and the
   blanking gate. Palette luma is pre-scaled 16/13 and capped at 768 after the scale.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Rings | The band density, ×0.33 .. ×3 (exponential, glided; 512 = the photo). 0 = a few fat soft bands round the solid shapes; 1023 = dense coral: tight fans and a field of nested chevrons |
| K2 Arcs | The depth of the horizontal cosine (1.2 .. 5.8 bands, photo 3.5): the corner arc fans. 0 = flat horizontal bands; 1023 = steep fans |
| K3 Eye | The depth of the diamond key (0 .. 6 bands, photo 3): the chevron eye above the triangle. 0 = no chevrons; 1023 = a deep stack of nested diamonds |
| K4 Speed | Bipolar roll of the vertical sine, carrying the solid shapes with it (±8 deadband at 512). 700 = the clip (248 lines/s down, 8.9 s cycle); 1023 ≈ 2.8× down; 0 ≈ 2.8× up |
| K5 Bulb | The solid red: shapes narrowed / widened by K5 − 512 px, and the travelling red level (5.6 .. −1.6 bands, photo 2.42). 0 = no solid red, just rings; 1023 = red floods the frame |
| K6 Camera | How far the picture (or the Osc) bends every band and the shapes' edges: 0 .. 3.9 bands per full luma (default 384 = 1.5) |
| S7 Flip | The patch upside down: the bulb hangs from the top, the hooks point up, the tide rolls up |
| S8 Palette | Coral (the photo) / Lagoon (navy, teal, mint, cream-yellow) |
| S9 Twin | Two corals side by side (each half folded about its own centre) |
| S10 Bands | Fold (the photo's soft wavefolder) / Steps (three hard posterised levels) |
| S11 Source | Video / Osc |
| P12 Swell | The rolling sine's amplitude, 0.6 .. 4.5 bands (two-slope; 360 = the photo's 2.5), and the shapes' width with it. 0 % = a calm eye between near-vertical bands, no solid shapes; 100 % = a red tide |

## Video
- **Video mode (the default).** The camera's luma, as (Y >> 2) − 16 from a one-line buffer, times K6, is added to
  F and (/8, in px) to the shapes' widening.
  - Every band bends round the picture, and the solid shapes' edges push out over bright areas.
  - At the default, the bulb, the hooked bar and the triangle read clearly; a busy picture frays the band edges.
  - A black input gives the still's patch: the RTL equals `imodel.py` to 1.42 mean |RGB|.
- **Osc mode.** The shell's drifting 640 × 540 triangle lattice, made zero-mean (−120), feeds the same path. At the
  default the bands bend into lobes and the shapes' edges wobble: an unmistakable flip.

## Engine
- **Vblank-zone sequencer** (zc 30–163).
  - The shared 7-channel glide.
  - Six products on one serial multiplier: swell, arcs, the eye slopes, the ring exponent (and exp2 ROM), speed,
    and the shape offset (Δθ × 2215).
  - The field's sine phase, the outer-zone level and the shapes' widening.
- **Line engine.** Kicked at each g_start (and at zc 1300 for line 0), it finishes the next line in 81 clocks, so it
  fits SD's 858-clock line. Four serial products, a 16-bit LFSR, and the shape-ROM read.
- **Pixel path, 19 stages.** The shape test runs in parallel at stages 5–10 (X − grow and X + grow, four compares)
  and joins the outer-zone flag at stage 11. Then boxes 20–23, luma 24, gate 25. **C_LAT 24.**
- **Block RAM: 23 EBR.**
  - line buffer 2048 × 8 (4);
  - palette 512 × 32 (4);
  - H cosine 1024 × 9 (3);
  - quarter sine 512 × 16 (2);
  - exp2 256 × 16 (1);
  - shapes 512 × 32 (4);
  - output-box rings 4 × 256 × 16 (4, `no_rw_check`);
  - sync ring (1).
- **Contracts.** Generated avid; one latency (24) in every mode; virtual 1080-line coordinates (SD shows the centre
  1440 virtual px); the boxes and 13/16 luma before the gate, with the resync; colours in the hardware convention
  (U = Cr); the engines start per line and per field.
- **Verified** (GHDL, 720p60, decimation 1, default knobs):
  - Black-input Video equals `imodel.py` (1.42 mean |RGB|, with the 12-px output shift aligned).
  - Osc and camera (selfie.jpg) renders are in `cmp_final.png`.
  - v0.1.0's second capture verified the per-field step: the RTL six frames later equals the model six fields on.
  - check_pkg (with `coral_pkg.vhd`) is clean; the TOML pre-check passes; dupin finds 0 `CARRY I0==I1`.

## Status
- **v0.1.1 built 2026-11-09 through the shared queue with ROUTER1.** NOT flashed.
  - Build command: `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh coral`.
  - All six configs on seed 1. Post-route Fmax: HD Analog 83.72, HD HDMI 82.56, HD Dual 83.57, SD Analog 81.61,
    SD HDMI 72.43 (SD Fmin 27), SD Dual 83.86 MHz.
  - 6,020–6,035 / 7,680 LC (79 %), 23 / 32 EBR. iceunpack OK ×6; the packed config carries the labels and presets.
  - Output: `out/rev_b/ron/heirloom/coral.vmprog`.
- **v0.1.0 (same day):** router1, seed 1 everywhere, 5,639–5,649 LC, 21 EBR.
- **router2 history:** v0.1.0's first router2 build stalled HD Dual (overused = 2 for 7,000+ iterations), so the
  program was moved to router1. Stay on router1.

## Deviations
- **The field is a hand-tuned three-term patch**, not a contour fit. The corner fans and the chevron eye follow
  the still's composition, not every contour:
  - the top spike is a thin ridge;
  - the cyan sky covers 13 % against 19 %.
- **The solid shapes** follow the still to within a few px (2-line row pairs, the edges averaged left/right). The
  bulb top's v is approximated in 8-px steps.
  - In the clip the shapes are contours that deform over the cycle. Here they keep the still's outline and
    translate with the roll, widening and narrowing only with K5, P12 and the camera.
- **The ripple** is a straight 45° diagonal on a fixed 48-px brick grid; the still's curves gently. The centre's
  pink/olive bricks come out more violet.
- **Not drawn:** the capture border.
- **Resolutions.** 720p shows the same geometry as 1080p. SD shows the centre 4:3, so the outer ends of the corner
  fans and the hook tips fall near the edges.
- **Cuts:** none for budget.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 384 -> 512 (v0.1.2). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 now loads at 100 % (initial_value 1023, v0.1.3) and its top end is 25 % stronger. **Bend type**: K6 Camera
bends every band and widens / narrows the shapes' edges by the camera luma, so the gain went up x1.25 at every knob
position: the per-field camera gain is now c_cg = g + g / 4 (6 -> 7 bits, 63 -> 78 at the top; one add at sequencer
state 143), so K6 = 1023 bends 4.9 bands per full luma (was 3.9). The band term and the shapes' widening (camera / 8)
both follow it, and the Osc rides the same gain. Widths: the camera product <= 18.6k in 16 bits signed, camera / 16
<= 1165 in 12 bits, the widening <= 2.2k in 13 bits. GHDL 720p dec-4 frames of bear.png at K6 = 100 %, old vs new:
`.heirloom_work/rb_coral/k6b/k6b_cmp.png` (same picture, the bands bend further; no new artifacts).
**Build:** router1; HD Analog 77.74, HD HDMI 79.21 (**seed 2**: seed 1 missed), HD Dual 81.99 MHz (worst HD 77.74);
SD 81.61 / 82.37 / 79.17 MHz (seed 1); 6050-6075 / 7680 LC (79 %), 23/32 EBR. `out/rev_b/ron/heirloom/coral.vmprog`.
NOT flashed.

## v0.1.4: HW-captured defaults (2026-11-20)

Ron dialled the look in on hardware (v0.1.3), captured with `./capture_preset.sh --defaults`:
K1 Rings 776, K2 Arcs 1023, K3 Eye 421, K4 Speed 715, K5 Bulb 599, K6 Camera 451, S8 Palette On, S10 Bands On,
P12 Swell 231 (S7, S9, S11 unchanged). K2 is continuous (glided, through the per-field multiplier), so 1023 loads as
dialled. The vmprog was repacked from the v0.1.3 bitstreams (only the settings block differs, 253 bytes), so timing
and seeds are as in v0.1.3 (HD HDMI seed 2). Presets are unchanged.

## v0.1.5: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`512 - x` becomes `x - 512`, `-8 - x`
becomes `x + 8`); the simulator is correct, so every sim showed the intended picture while the hardware differed.
- **Sites fixed** (same widths, now `to_signed(N, 12) - x`):
  - line 467, K5 Bulb: `v_d = 512 - k5`, which sets the outer-zone red level fz = 620 + 2 v_d and the shapes'
    widening grow = -v_d + g - 639;
  - line 475, K4 Speed below the deadband: the magnitude `-8 - v_d` (1..504) of the upward roll.
- **On hardware, before -> after.**
  - K5 ran mirrored about 512 (0 = the red floods, 1023 = rings only). Now clockwise widens the solid shapes and
    floods the red, as designed.
  - K4 below ~504: on hardware the magnitude wrapped (65536 - m), so anywhere in the lower half the vertical sine and
    the shapes raced upward at ~10x the design's top speed, nearly constant. Now the roll is proportional: still,
    then up to 2.8x the clip's speed at K4 = 0. The upper half (and the default 715) is unchanged; the Hanging Bulb
    preset (K4 330) now rolls up at about the clip's speed instead of racing.
- **Remaps (keep Ron's captured look exactly).** The decode is `512 - k5`, so `k -> 1024 - k` gives the identical
  value the hardware ran (checked with a yosys eval: v_d = 87 at old 599 and at new 425): default K5 Bulb 599 -> 425
  (the audit list said 424 = 1023 - 599, one count off: 424 gives v_d = 88); preset Red Tide K5 600 -> 424. K4 has no
  remap (its lower half was a wrong magnitude, not a reversal).
- **Left as-is:** line 820 (`63 - v_p` on an unsigned: a scanner false positive).
- **Build:** router1, all six on seed 1 (the K6-pass seed 2 on HD HDMI is gone). HD Analog 81.20, HD HDMI 84.11,
  HD Dual 81.91, SD Analog 78.88, SD HDMI 81.37, SD Dual 80.42 MHz (builder seeds); 6,084-6,104 / 7,680 LC, 23 / 32
  EBR. iceunpack OK x6.
- **Skew:** the builder's HD HDMI router1 s1 sat at +0.30 / <= -0.92 (the danger zone). Screen hd_hdmi r1 + r2
  s1-160 (239 timing-clean; none in the window in s1-40, 11 by s160). Installed **HD HDMI router1 s44 (+1.87 /
  <= -1.02, 80.10 MHz)**; HD Dual r1 s1 (-0.04 / <= -0.47, data too late) -> **router1 s3 (-2.28 / <= -1.26,
  79.57 MHz)**; HD Analog r1 s1 (+1.97 / <= -0.88) kept. Spare HD HDMI router1 s113 (+1.42 / <= -0.79, 81.20 MHz):
  `.heirloom_work/rb_coral/skew/coral_v015_spare_hd_hdmi_router1_s113.vmprog`. v0.1.5 not flashed yet.
