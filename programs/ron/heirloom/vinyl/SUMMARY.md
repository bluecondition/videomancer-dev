# Vinyl — L-shaped bands with sawtooth red fringes and record-groove moire

**v0.2.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron, 2026-12-15: no per-program review;
the calls below follow the BRIEF's bulk-run rules). The set's standard: K4 Speed, K5 Palette, K6 Camera at 100 %,
S7 Mirror, S11 default Osc.
| Was (v0.1.2) | Now (v0.2.0) |
|---|---|
| S9 Palette Primaries / Sepia (default Primaries) | **K5 Palette**, 10 steps: Photo (the old Primaries, default) / Sepia (the old S9 Sepia, same palette ROM half, envelope off as before) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| K5 Teeth (knob: hatch depth 0 .. 0.30 cycle, default 380, glided) | **S9 Teeth Photo / Deep**: Photo = the old knob at 380 (0.11 cycle; the default picture is unchanged, bit-exact sequencer input), Deep = the old knob at 1023 (0.30: deep saw teeth, the "Deep Teeth" preset's value). An instant flip (field-latched; the K5 glide channel is gone) |
| S7 Wave Tri / Saw, S8 Mirror Off / On | **S7 Mirror**, **S8 Wave** (swapped; same jobs, same defaults) |
| K6 Etch, default 1023 | **K6 Camera** (label only; it was already the camera / Osc bend gain and nothing else) |
| S11 Source, default Video | **S11 Source, default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits | **11 bits**: the lattice starts (`s_ot` x 128, x 96, mod 2^16) are whole periods at the wrap, so the Osc lattice no longer lurches every 256 fields; drift speed unchanged (no other use of `s_ot`) |

K1 Rings, K2 Corner, K3 Fall, K4 Speed (already Speed; no Ron note makes it a hand-played control), S10 Grooves
and P12 Moire are unchanged.

**Displaced control.** Vinyl has no pair in `pairs.txt`, so K5 Teeth became a two-way switch on the slot the draft
names (S9, freed by the palette): first setting = the knob's TOML default (380, the photo), second = 1023 (deep saw
teeth). Of the two ends, 1023 is the bold contrasting look the program was built around (the sawtooth fringes); 0
would just remove the texture (and P12 at 0 already gives clean bands for the grooves). Nothing was frozen or cut.
At sequencer step zc 386 the knob deviation now reads 380 or 1023 from the switch instead of the glided knob, so
both settings give exactly the old knob's hatch amplitude (112 / 306 of 1024).

**Presets** (every preset now sets K5 explicitly). Sepia Saw: S9 Sepia -> **K5 154** (Sepia, step 1's centre);
S7 Wave Saw -> **S8**; Teeth 700 -> **S9 Photo** (380 is nearer than 1023 by 3 counts; the hatch amplitude is an
exact tie, 0.20 vs 0.11 / 0.30), so its teeth are shallower. Clean Rings: Teeth 0 -> **S9 Photo**, so **its
sawtooth teeth come back** (only the grooves stay off). Deep Teeth: Teeth 1023 -> **S9 Deep** (exact). Two Corners:
S8 Mirror -> **S7** (exact). The other four get K5 0 (Photo). Clean Rings and Sepia Saw are listed in
`presets_to_redial.txt`. No preset set S11 and none is a Video / Osc twin of another, so seven of the eight now load on
**Osc**, except **Etched**, which now sets **S11 = Video** explicitly: it is the camera-etch preset (named after the old K6 Etch), so it keeps opening on the camera rather than bending the Osc lattice.

**The shared palette steps (2..9)** are the same block as yolk v0.4.0: `C_KPAL` (512 x 16, 2 EBR) from the
`kpal_snippet` pasted unchanged into `vinyl.py`, emitted with `post13` (the output stage scales luma 13/16 after it),
read between the stage-19 pad and the output conditioning as stages 20..23 (address, table, fabric copy, select).
Off the generated avid the stage gives black (Y 64, U/V 512); the chroma 8-sums' snap-back history `s_bah` moved to
the palette gate (`s_gav_sr(20)`), and the chroma ring now stores the palette stage's output. K5 is decoded as in
yolk (`s_k5p` = knob x 10, step = bits 13..10, an eighth-step hysteresis with both ends excepted; the default label
is index 0, so no load-time index rule is needed), except that the Sepia (`s_pal`) and shared-step (`s_kpon`) flags
follow the NEW step in the field it latches. The shared steps recolour the Photo picture: the red fringes and the
red strip (Cr > 0) take the warm ramp, the green and blue bands (Cr < 0) the cool one, each by tone band.
**Latency 24 -> 28** in every mode (`C_LAT` 28: the generated-avid shift and the sync ring follow it; the output gate
is `s_gav_sr(C_LAT - 2)` = 26); `processing_delay_clks` = 28.

**Cost** (standalone synth vs v0.1.2): LUT 4323 -> 4343 (+20), DFF 2436 -> 2572 (+136), CARRY 1350 -> 1378 (+28),
RAM 18 -> 20 (+2). `emulate_transparency` 1 before and after: the camera line buffer `lb` (non-transparent by design,
"read-before-write kept"); `C_KPAL` adds none. dupin on the HD HDMI netlist: no duplicate-input cells.

**Build** (stock flow, router1, `./build_heirloom.sh vinyl`, 2026-12-15): 8/8. HD Analog 92.25, HD HDMI 94.30,
HD Dual 84.58, HD Standalone 81.84 MHz; SD Analog 94.76, SD HDMI 86.71, SD Dual 91.25, SD Standalone 94.45 MHz.
Seed 1 everywhere except **SD Standalone: seed 1 hit the 300-s kill (the core's Standalone self-add) and passed on
the stock fallback seed 2** (369 s; inferred from the time, the builder doesn't print the seed). 6,949-7,170 / 7,680
LC (HD 6,949-7,074), 20 EBR on HD Analog (SD Dual 24). Config = fresh converter output (cmp), iceunpack 8/8.
`out/rev_b/ron/heirloom/vinyl.vmprog`; the v0.1.2 one is
`out/rev_b/ron/_archive/heirloom_2026-12-15/vinyl_v0.1.2.vmprog`. HD HDMI line-risk reading (record only):
router1 hd_hdmi s1 Fmax 94.30 MHz | HDMI hs-clk -0.49 data -2.59..-0.78 | analog hs-clk +1.19 data -1.15..+0.65 |
same as shipped.

**v0.1.0 built 2026-11-04, not flashed.** Heirloom phase 3 (video clips), from the clip
`WIN_20230428_23_30_39` at 0.5 s (`photos/vid/WIN_20230428_23_30_39_t0p5.png`). The still shows nested
L-shaped bands, near-vertical at the top-left and running out nearly flat to the right. Green and blue
plateaus alternate with a thin red fringe at every crossing. A fine hatch cuts sawtooth teeth into the blue
side of each red fringe and twists the blue bands into rope. In the wide blue band at the bottom, fine curved
grooves run like the grooves of a record. Presets are hand-written placeholders.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_vinyl/` (`notes.md`, `fit*.py`, `proto2.py`, `imodel.py`).
- **Main field.** Every band edge is a contour of one field, fitted to 2328 band-centre points (component
  tracking of the green and blue plateaus) with an rms of 0.046 cycles (0.074 near the left edge):
  `F_A = 4.332 * 2^(-y/257.2) * softplus(x - 199.1 + 0.379 y; 149.4)^0.191 - 10.152 * 2^(-y/304.7) + 0.199`.
  - It is a log-like horizontal shaper times an exponential vertical ramp, minus a second exponential.
  - Simpler forms fitted worse: exponential FM linear in x 0.24 cycles, a sqrt shaper 0.090.
  - Row periods (FFT along the rows) run from 303 px at y = 10 to 819 px at y = 370, about 250 lines per
    octave.
  - Along the top row the green bands start at x = 0, 124, 268, 420, 590, 810, 1032, 1372 and 1816.
- **Colouriser.** Down a column the order is G, R, B, R, G: a triangle colouriser, with green at the peak,
  blue at the trough and red at both crossings. Binned by fitted phase u:
  - green plateau u 0.84 .. 0.13 (G 35-64, p90 50-92);
  - red fringes u 0.19 .. 0.28 and 0.66 .. 0.78 (R 100-110 median, p90 170);
  - blue plateau u 0.34 .. 0.62 (B 90-180, p90 140-250), peaked in the middle;
  - dark gaps between.
- **Envelope (p95 per 120 px block).** Blue is 255 (clipped) at the top and 60-150 in the lower half. Green
  is 130 at the top-left, 50 at the top-right and 20-40 at the bottom. Red is 130-190 everywhere and 240 in
  the bottom-left block.
- **Teeth and hatch.**
  - The teeth are 55-65 px apart along the fringe at the centre and the red "lenses" 75-85 px apart at the
    top-right.
  - They sit only on the blue side of each red fringe; the red-to-green edge is smooth.
  - The hatch streaks rise to the right ("/"), with a perpendicular period of 30-44 px.
- **Grooves.** Along the rows the spacing is 35 px at y = 760, 37 at 820, 40 at 880, 43 at 940, 50 at 1000
  and 55 at 1050. The grooves lean down-right: steep at the bottom-left, nearly flat at the bottom-right.
- **Left strip.** Green for y < 505 (fading 130 -> 30), dim red at 520-600, red at 620-760 and bright red
  from 780 down. Each step is a hard horizontal edge, and the red block widens to x ~130 at the bottom.

## Motion in the clip
Measured from the m-frames (0.5 s apart) and one frame per second over the whole 12.5 s clip
(`seq_sheet.png`).
- **Upper bands:** static to within ±4 px over 2 s (row periods within 1 %, row phases ±0.1 cycle).
- **Teeth:** they crawl and jitter along the fringes by up to half a tooth (±25 px per 0.5 s), with no
  steady direction.
- **Grooves:** at the bottom-left they rise about 30 px per 0.5 s and re-shape. The crop correlation falls
  from 0.70 to 0.29 over 2 s, because Ron was turning the groove oscillator.
- **Over the whole clip:** from t = 3 s the groove family coarsens and swings. At t = 6-7 s it crosses the
  main bands as a coarse second family, a rhombic lattice of sawtooth-shaded cells (`seq/f6.0.png`,
  `f7.0.png`). It is back to the still's look by t = 12 s.
- **What the program does with them:**
  - At the default Speed (K4 = 640) the grooves run 1.5 cycles/s and the teeth crawl 0.4 cycles/s
    (about 25 px/s). The bands drift 0.016 cycles/s, static to the eye.
  - In GHDL frames 0.1 s apart the bands moved 1 px and the grooves about 4 px (about 45 px/s at 1080
    scale), rising and running right.
  - P12 Moire is the knob Ron turned: it sweeps the groove family from fine grooves at the bottom to the
    coarse crossing lattice.

## What it does
1. **Bands.** Per line, the amplitudes `A·G·2^(-f y/257)` and `C·G·2^(-f y/305)` come from multiplicative
   decays: exact exponentials with no per-line exp2. Per pixel, `R(t) = softplus^0.191` is read from a ROM
   by an index DDA (t = x - xa + 0.379 y). Then `F_A = A R - C + c0 + flow + etch * luma`, a 12-bit phase.
2. **Strip.** Left of `x = 52 + max(0, y - 760)/4`, the phase is a stepped per-line value: green, dim red,
   red, bright red.
3. **Grooves.** `F_G = gG(y) x + flowG` with `gG = gG0 2^(-y/LG)`, one accumulator per pixel. Its
   sawtooth, times an amplitude that fades in from line 600, is added to the phase.
4. **Hatch.** `F_H = x/62 + y/75 + flowH`. Its sawtooth is added with a weight that is non-zero only on the
   blue half of the colouriser, so the teeth cut only the blue side of each red fringe. It fades out below
   line 594..850.
5. **Colour.** A 256-entry palette over the phase (the still's colours binned by fitted phase), then a
   brightness envelope: blue brighter at the top, green brighter at the top-left. The envelope is
   `e = a + b` in dithered 1/8 steps.
6. **Output.** Chroma `[1 2 2 2 2 2 2 2 1]/16`, luma `[1 2 1]`, luma 13/16, then the blanking gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Rings | the bands' density: x0.33 .. x3 (512 = the photo) |
| K2 Corner | where the bands turn: the vertical asymptote of the L slides -517 .. +915 virtual px (512 = the photo). Right of centre a second, mirrored family opens on the left |
| K3 Fall | how fast the bands open going down: vertical rate x0.44 .. x2.3 (512 = the photo); low = long near-vertical bands, high = everything crushed to the top |
| K4 Speed | bipolar (±8 deadband): the grooves run (the record turns), the teeth crawl, the bands drift; 640 = the clip's motion, full = grooves 6 cycles/s, bands 0.25 cycles/s |
| K5 Teeth | the hatch on the red fringes: 0 = clean fringes .. 380 = the photo (0.11 cycle) .. 1023 = deep saw teeth (0.30) |
| K6 Etch | how far the camera (or the Osc lattice) bends the bands: 0 .. 2 cycles per full luma (200 = 0.16) |
| S7 Wave | Tri (G R B R, the photo) / Saw (G R B, then a hard reset: sawtooth-shaded bands) |
| S8 Mirror | Off / On: the bands and the strip fold about the screen centre (two corners, a valley) |
| S9 Palette | Primaries (the photo) / Sepia (the same session's other look: pale green, olive brown, teal fringe, mauve gaps) |
| S10 Grooves | Low (the photo: the grooves fade in at the bottom) / High (the groove family flipped: dense at the bottom, fading in from the top, so the grooves cross the upper bands) |
| S11 Source | Video / Osc |
| P12 Moire | the groove oscillator. 0 % = no grooves (clean bands). 30 % (307) = the photo's fine grooves at the bottom. 100 % = a coarse second family (period 300 px, a flatter vertical chirp, amplitude 0.45) crossing every band in a lattice: the clip's t = 6-7 s look |

## Video
- **Video mode (the default).** Camera luma, as `(Y >> 2) - 16` from a one-line buffer, is added to the
  band phase times Etch. The bands bend and fray around the picture, while the grooves and the hatch run on
  over it. At the default Etch (0.16 cycles per full luma) the L-shaped composition reads clearly
  (`rtl_video3.png`, with the selfie). With no input, Video mode is the photo.
- **Osc mode.** A 640 x 540 virtual-px triangle lattice, drifting, feeds the same path. At the default it
  gives a gentle wobble of the lower bands, and Etch scales it.

## Engine
- **Per-field sequencer (vblank zone).**
  - One serial shift-add multiplier: 27 slots, decoded two clocks ahead, with the operands pre-muxed.
  - A shared glide for K1, K2, K3, K5, K6 and P12.
  - One shared knob-deviation subtractor.
  - A 256-entry exp2 ROM.
  - Per field it computes: the Rings gain (A·G, C·G), the Fall rate and the per-line decay constants kA and
    kC, and the groove chirp. The chirp is log2 LG from P12, then 2^-LG, kG, 900/LG and 1079/LG, log2 of
    the period at line 900, and gG0.
  - It also computes the groove and hatch amplitudes and the groove fade start, the etch gain, the three
    flows (K4, square law for the bands), the R-index start for Corner, and the per-line steps.
- **Per-line engine.** It is kicked at each line start and computes the NEXT line in about 106 clocks, so
  it fits SD's 858-clock line.
  - A <- A - A kA, C <- C - C kC and gG <- gG -/+ gG kG, on a 20-iteration serial multiplier.
  - The groove and hatch amplitude ramps.
  - The strip threshold and phase.
- **Pixel path (C_LAT 24).**
  - Beam (R index with Mirror reversal, virtual x, groove and hatch phases, green envelope).
  - R-ROM address, ROM, fabric copy.
  - a·R as two 14 x 7 products, then the sum to a 12-bit phase.
  - + offset + etch (one 8 x 8 product).
  - Strip mux and triangle; hatch weight.
  - Hatch and groove products (sign and magnitude, 5 x 6 and 6 x 4).
  - u, palette address (Tri = u/16, Saw = u/32), palette ROM, fabric copy.
  - Envelope (one adder per channel), compose.
  - Pad; chroma box sums, luma [1 2 1], 13/16, gate.
- **Memories (18 EBR).** R table 2048 x 16 (8), palettes 512 x 32 (4), exp2 256 x 16 (1), line buffer
  2048 x 8 (4), and a chroma 8-sum ring plus a sync ring (block RAM, `no_rw_check`).
- **Contracts.**
  - The generated avid.
  - One latency, C_LAT 24, in every mode.
  - The blanking gate.
  - The HD HDMI output conditioning, with the running-sum resync.
  - Virtual 1080-line coordinates.
  - Colours in the hardware convention (U = Cr).
- **Verified (GHDL, 720p60, decimation 1).**
  - The Osc frame matches `imodel.py` (with the Osc lattice modelled) at a mean |dRGB| of 2.8, with 1.3 %
    of pixels above 20 (a few-pixel texture phase).
  - The integer model matches the float proto within 0.01 cycle of band phase on every line.
  - `cmp_final.png` = still | proto_final | RTL Osc | RTL Video.

## Status
- **v0.1.0 built 2026-11-04 with router2, all six configs on seed 1.**
  - Post-route Fmax: HD Analog 78.29, HD HDMI 77.86, HD Dual 83.59, SD Analog 70.65, SD HDMI 81.43,
    SD Dual 82.45 MHz (SD Fmin 27).
  - 7140-7177 / 7680 LC (93.0-93.5 %), 18 / 32 EBR. Every bitstream passed iceunpack.
  - Output: `out/rev_b/ron/heirloom/vinyl.vmprog`. **Not flashed.**
- To rebuild: `MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh vinyl` (router2).
- **Fit history.**
  - The first cut was 9262 LC (120 %). Standalone-yosys ablation found these costs: envelope multipliers
    665 cells, groove and hatch products 508, a·R 367, Mirror 342, etch 156.
  - The cuts: the envelope became one adder per channel, the textures became sign-and-magnitude narrow
    products read from the beam, Mirror now folds only the bands, and the output stage and sync ring moved
    to the fern-style block RAM.
  - The GHDL render then caught a sequencer bug that zeroed the teeth and grooves at their default
    settings. It was fixed before this build.
- **Watch on hardware:**
  - No pin-skew seed screening was run. If HD HDMI shows lines, re-seed that config.
  - The red/blue pixel-rate fringes are the kind of edge that bars on HD HDMI. The chroma box is the
    standard fix. If bars appear, widen the chroma filter first.

## Deviations from the photo
- **Green bands.** They are clean. The photo's green bands carry faint teal hatch streaks; the hatch acts
  only on the blue half, which is where the teeth are.
- **Bottom-left.** The photo is blue with dark grooves beside the red block. The program has the red-fringe
  region there, with red grooves. The red block is approximated by the widening sync strip.
- **Hatch.** It is one straight family (62 x 75 px). In the photo the tooth spacing varies from about
  50 px (top-left) to 85 px (top-right).
- **Grooves.** They are an exponential family that is linear in x. In the photo the spacing is not
  monotonic (35 -> 55 px over the bottom third, with alternate grooves weaker in places). In the program
  they drift up and to the right; the clip's drifted up and to the left while the knob was also re-shaping
  them.
- **Envelope.** Seven levels with a 2 x 2 dither, instead of a continuous envelope. Blue has no left-right
  falloff (green does).
- **Blur.** The photo's capture blur is replaced by the output filter, so the luma edges are crisper than
  the photo's.
- **Resolutions.**
  - 720p shows the same picture as 1080p.
  - SD shows the left three quarters, virtual x 0..1439. The view is left-anchored because the corner and
    the strip are at the left; the right quarter of near-flat bands is cut on 4:3.
  - Interlaced inputs draw both fields alike.
- **Budget.** 93 % LC, slightly over the ~92 % target. It routed and closed with 3.6-9 MHz of HD margin.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 200 -> 512 (v0.1.1). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 now loads at 100 % (initial_value 1023, v0.1.2) and its top end is 25 % stronger. **Bend type**: K6 Etch
bends the bands (the camera luma is added to the band phase), so the gain went up x1.25 at every knob position: the
etch law's constants 24 -> 30, the slope 40 -> 50 (0.156 -> 0.195 per step) and the low-end k^2 scale 17 -> 21, so
K6 = 1023 bends 2.5 cycles per full luma (was 2) and c_eg <= 171 of 8 bits. Constant changes only, in the vblank
serial multiply. The Osc rides the same gain. The etch phase wraps mod one cycle by design. GHDL 720p dec-4 frames of
bear.png at K6 = 100 %, old vs new: `.heirloom_work/rb_vinyl/k6b/k6b_cmp.png` (same picture, more band cycles through
the bright areas; no new artifacts).
**Build:** router1; HD Analog 77.73, HD HDMI 89.65, HD Dual 92.19 MHz (seed 1; worst HD 77.73); SD Analog 89.20, SD
HDMI 91.75 (seed 1), SD Dual 91.25 MHz (**seed 2**: seed 1 stalled router1 at the timeout); 7148-7171 / 7680 LC
(93.4 %), 18/32 EBR. `out/rev_b/ron/heirloom/vinyl.vmprog`. NOT flashed.
