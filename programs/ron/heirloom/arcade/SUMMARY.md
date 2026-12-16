# Arcade — textured globes in orange rings, blue ring stripes arching between them, chevrons rising from below

**v0.2.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron, 2026-12-15: no per-program review;
the calls below follow the BRIEF's bulk-run rules). The set's standard: K4 Speed, K5 Palette, K6 Camera at 100 %,
S11 default Osc.
| Was (v0.1.3) | Now (v0.2.0) |
|---|---|
| S10 Palette Photo / Neon (default Photo) | **K5 Palette**, 10 steps: Photo / **Neon** (= the old Neon: hue turned 90 degrees, magenta rings, green arches) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Texture (knob, default 821) | **S10 Texture Coarse / Fine**: Coarse = the old knob at 821 (Ron's HW-captured default, texture scale x1.73; the default picture is unchanged), Fine = the old knob at 150 (the "Fine Clip" preset's value, x0.52: the sibling clip's finer grain, 3.3x finer). The chosen value goes through the knob's own glide (slot 3, `s_g5`), so a flip eases over about half a second; default Coarse |
| K4 Speed | unchanged (already Speed; no Ron note makes it hand-played) |
| K6 Etch, default 1023 | **K6 Camera** (name only), default 1023 |
| S11 Source, default Video | **S11 Source, default Osc** (TOML) |
| Osc drift: `s_ot` 8 bits (the lattice lurched every 256 fields) | `s_ot` 11 bits (2048 x 128 and 2048 x 96 are whole lattice periods); drift speed unchanged, `s_ot` has no other use |

**Displaced control.** Arcade has no pair in `pairs.txt`, so K5 Texture became a two-way switch on the slot the
draft names (S10, freed by the palette): first setting = the knob's TOML default, second = the existing "Fine Clip"
preset's 150. The other direction (1023, x2.5) is only 1.44x coarser than the default and would read as nearly the
same picture. Nothing was frozen or cut.

**Presets.** Neon Valley: S10 Neon -> **K5 154** (Neon, step 1's centre). Fine Clip: K5 Texture 150 -> **S10 Fine**
(exact). Photo: **S11 = Video** set explicitly (the marmalade rule: with Osc the default, Photo and Deep Etch
(K6 900, Osc) would differ only by K6 1023 vs 900; Photo stays the camera-etched still, which is exactly the photo
with no input). Deep Etch keeps its K6 900 and S11 Osc. The other four (Beads, Giants, Spires, Target Row) set none of these
and follow the new defaults (Palette Photo, Texture Coarse, Camera 100 %, Source Osc).

**The shared palette steps (2..9)** are the same block as yolk v0.4.0: `C_KPAL` (512 x 16, 2 EBR) from the
`kpal_snippet` pasted unchanged into `arcade.py`, emitted with `post13` (the shell scales luma 13/16 after it; table
identical to pebble's), read between the compose (stage 16) and the first output box as stages 17..20 (address,
table, fabric copy, select). Arcade's picture is 8-bit at that point (Y8 = Y10 / 4), so the tone band is taken on
Y8 x 4 and warm on U8 >= 128; the table's Y/16, U/32, V/32 words land on Y8 / U8 / V8 exactly. Off the generated
avid the stage gives black (Y 64, U/V 512), what the boxes snap back to. K5 is decoded as in yolk (`s_k5p` = knob
x 10, step = bits 13..10, an eighth-step hysteresis with both ends excepted; the default label is index 0, so no
load-time index rule is needed), except that the Neon (`s_neon`) and shared-step flags follow the NEW step in the
field it latches. On the shared steps the picture underneath is Photo. **Latency 24 -> 28** in every mode (`C_LAT`
28 for the sync ring and the generated avid, box gates `s_gav_sr(20)`, `processing_delay_clks` 28); the output
stages are renumbered 21..28.

**Router1 self-add fix** (BRIEF rule 6). dupin on the v0.1.3 netlist found two CARRY cells with I0 == I1, present
before this pass: `e_pu = P - u` has its low three bits always zero (P = 24 n; u = (x0 - 1992) mod P with the
+-24 tear jitter, all multiples of 8), but yosys kept them as one FF (D = 0), and that net then sat on both inputs
of the 720p `6 (P - u) = 4 e_pu + 2 e_pu` adder at bits 2 and 3. Now `e_pu = (P(11..3) - u(11..3)) & "000"`:
bit-exact over every multiple-of-8 P and u (262,144 pairs), and the invariant holds for every reachable P and u
(`.heirloom_work/uniformity/rollout/arcade_work/selfadd_check.py`). dupin on the v0.2.0 netlist: 0 duplicate-input
cells.

Cost (standalone synthesis against HEAD): LUT 3926 -> 3973 (+47), DFF 2609 -> 2747 (+138), CARRY 1424 -> 1443 (+19),
EBR 19 -> 21. `emulate_transparency` 1 -> 1 (the line buffer's, unchanged).
Build (stock flow, router1, 8 configs, `./build_heirloom.sh arcade`, every config on its first attempt, seed 1,
54-77 s each, no fallback): HD Analog 98.45 / HD HDMI 104.20 / HD Dual 99.97 / HD Standalone 95.56 MHz, SD Analog
102.19 / SD HDMI 110.57 / SD Dual 92.18 / SD Standalone 101.13 MHz; 6,756-6,965 / 7,680 LC (88-91 %), 21 EBR on HD
Analog (25 on SD Dual). iceunpack OK x8; `program_config.bin` identical to a fresh converter run. vmprog
`out/rev_b/ron/heirloom/arcade.vmprog` (613,765 bytes); v0.1.3 archived as
`out/rev_b/ron/_archive/heirloom_2026-12-15/arcade_v0.1.3.vmprog`. The v0.1.3 hand-installed skew-screened routes
(HD HDMI router1 s19, HD Analog router1 s5) are not carried over: the stock builder ships seed 1 for every config.
**HD HDMI line-risk reading** (builder seed 1, router1, same bitstream as shipped): Fmax 104.20 MHz | HDMI HSYNC-clk
-0.95 ns, data -3.33..-1.43 ns (analog HSYNC +0.34, data -1.21..+0.39). Record only (Ron's rule: not swept).

**v0.1.0 built 2026-11-09, not flashed.** Heirloom (video phase), from the clip `WIN_20230825_00_00_20` at 6.5 s
(`photos/vid/WIN_20230825_00_00_20_t6p5.png`). A row of three globes (two full, two halves at the edges), each a
white/tan/cyan textured disc in an orange-to-red ring; blue ring stripes arch between them and meet in cusps;
orange double chevrons rise between the globes from the bottom; two thin tear lines cross the frame. Presets are
hand-written placeholders.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_arcade/` (`notes.md`, `meas_circ.py`, `radial.py`, `ringprof.py`,
`legfit.py`, `weavefit.py`, `track.py`, `track2.py`, `tears.py`, `proto.py`, `proto_k.py`, `imodel.py`).
- **Globes = one circle generator on an H fold.** Centres x = 50 / 997 / 1946 (period P = 948 px), y = 64 (only
  the lower halves are on screen). Distance from the nearest centre, through a colouriser with level bands:
  - disc r < 368: texture;
  - ring 368..462, a symmetric hue profile: tan (241,199,126) at 374, amber 380, orange 392-410, red (255,49,0)
    at 418-422, orange 434-452, yellow 458;
  - white rim 462-476, cyan halo 482, then the arches.
- **Arches.** Blue ring stripes of the same field from r 482 to ~795 px, dark lines every 56 px (r = 512, 568,
  624, 680, 736, 792); arcs of neighbouring globes meet in ^ cusps on the midlines (x 523 / 1471, y ~700).
  A broad cyan / blue weave crosses them (at x = 997: cyan 590-650, blue 656-686, cyan 692-734, blue 740-776),
  following rings of the FAR neighbour's distance; lines are dark (17,42,54) under blue, grey (130,155,185) under
  cyan. Plane-wave and single-field fits of the weave were weak (corr < 0.46), so it is drawn as a far-distance
  ring pattern.
- **Chevrons.** Orange double ^ at the midlines, outer edge apex y 692 at x 526; legs nearly straight, |dy/dx|
  1.1-1.25 (half-width 52 at y 760, 122 at 840, 216 at 940, 292 at 1060). Two sub-bands ~78 px (red peaks at
  737 / 815), a navy line at 854-866, then texture whose bands nest as chevrons (~50 px). The straight legs and
  sharp apex fit an H triangle summed with a V ramp; a lens-of-circles fit gave a too-gothic arch.
- **Texture.** White ground, tan pointed lenses in rows between stripes, thin wavy cyan bands, green / dark /
  navy stripe dashes every ~142 px (x = 65, 210 at the left), thin grey outlines; inside a globe the bands follow
  the circle field (period ~90-125 px of r).
- **Palette** (k = 14): white (225,232,230) 15 %, sky (5,153,250) 9.5 %, blue (2,90,237) 9.1 %, orange
  (252,107,1) 8.8 %, amber (243,173,21) 8.5 %, cyan (20,226,247) 8.5 %, pale cyan 7.9 %, tan (234,198,129) 7.6 %,
  steel 6.3 %, olive (85,110,6) 5 %, red (246,32,1) 4.6 %, navy (20,36,60) 3.6 %.
- **Tears.** Thin bright cyan lines at y 556 and 866, with a few rows offset by ~6-10 px.

## Motion in the clip
Measured on all 282 frames (9.46 s, 29.9 fps):
- The globe row rises 62-66 px/s (centre y 405 -> -59 between 1.8 and 8.8 s); its red ring radius grows
  343 -> 409 px (Ron turning a size knob — P12 here).
- The chevron row rises ~90 px/s (apex 1034 at 2.9 s -> 456 at 9.3 s), so the chevrons climb into the arches.
- The tears ride the rows: one at 60-65 px/s (globes), one at ~98 px/s (chevrons).
- The other candidate stills of the clip (0.5 s, 3.5 s) are the same patch earlier in the climb; the sibling clip
  `WIN_20230825_00_05_28` is the same patch with finer arch rings (~28 px) and a finer texture: those are K2 / K5.
- **The program:** the globe row rises 1.06 virtual lines per field (64 px/s at 60 Hz), the chevron row x1.406
  (90 px/s); each row wraps with a 1900-line period at its own tear line (802 lines below the globe centre, 156
  lines above the chevron edge, as in the still), so both tears move with their rows. GHDL: the 720p frames after
  2 fields at the default and at full Speed equal the integer model's (100 % of pixels), and `cmp_motion.png`
  sets the model 30 / 60 / 90 fields on beside the clip's +0.5 / +1.0 / +1.5 s frames.

## What it does
1. **Fold.** u = position in the fold period P (centre circle at x = 996 px); the beam carries u², (P - u)² and
   kch·|x - midline| as second-order / linear DDAs (exact integers; jittered start values come from the line
   engine).
2. **Globe field.** dA² = min-side square + tyA² (row A), sqrt by even-shift normalize to a 10-bit mantissa, a
   1024 x 11 ROM and denormalize.
3. **Zones by dA:** disc (texture) < rd; ring / rim / halo palette (1 px per entry) to rd + 128 px; arches to
   rd + 417 px; texture beyond. rd = 368 px x the P12 size.
4. **Arches:** phase φ = (dA - (rd + 138 px)) / λ (dark line at φ = 0); weave = 3 bits of the far circle's
   squared distance (bit position from λ); a 256-entry 2-D palette (φ5 x weave3) holds the line profile and the
   blue / cyan mix.
5. **Chevrons:** hB = (y - yB) - kch·|x - midline| (S8 Valley: +): band 0..156 px (palette), navy line, texture
   of hB to 600 px.
6. **Texture:** tile ROM (band parity, stripe phase 5 bits, band phase 5 bits) -> 8 colour classes; band phase =
   F x gain (F = dA, or hB inside a chevron) + etch; stripe phase = screen x.
7. **Tears:** at each row's wrap a light-cyan line (2 lines) and 4 rows of ±12 px jitter.
8. **Output:** Y, U and V through two [1 2 2 2 2 2 2 2 1]/16 boxes, luma 13/16, blanking gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Globes | the globe row's spacing: 1 (0) .. 2.03 (512, the still) .. 4 globes across (1023), exponential, in 12 px steps; below 2 globes' width the rings overlap and cusp |
| K2 Arches | the arch ring spacing λ: 140 px (0) .. 56 (512) .. 22 px (1023), exponential (4.4 % steps); the weave grain follows in octaves |
| K3 Chevrons | the chevron slope: 0.51 (0, a wide flat zig-zag) .. 1.2 (512) .. 2.78 (1023, steep spires) |
| K4 Speed | bipolar (±8 deadband, square law): both rows rise (right) or sink (left); 700 = the clip's 64 / 90 px/s; full = 500 / 700 px/s |
| K5 Texture | texture scale (band and stripe periods together): x0.4 (0, the sibling clip's fine grain) .. x1 (512) .. x2.5 (1023, coarse blobs) |
| K6 Etch | how far the camera (or the Osc) bends the texture bands (and a quarter as much the arch rings): 0 .. 6 texture cycles at full luma, square law; 520 = 1.5 |
| S7 Globe | Texture (the still) / Rings: the arch rings and weave run on into the globes (blue targets in orange rings) |
| S8 Chevrons | Peak (the still) / Valley: the chevron field inverted, V's hang between the globes |
| S9 Weave | On (the still) / Off: plain deep-blue arches with dark rings |
| S10 Palette | Photo / Neon: hue turned 90 degrees (magenta rings and chevrons, green arches) |
| S11 Source | Video / Osc |
| P12 Globe Size | the globe radius: 0.35x (0 %, small beads with thick rings in a sea of arches) .. 1x (50 %, the still) .. 2x (100 %, giant globes whose rings sweep the frame and cusp at the midlines), glided |

## Video
- **Video mode (default).** Camera luma (8 bits, a one-line buffer) times the Etch gain is added to the texture
  band phase (and a quarter of it to the arch ring phase), so the globes' textures and the outer texture curl
  around the picture while rings, arches and chevrons keep the composition. With no input it is the still.
- **Osc mode.** The shell's drifting 640 x 540 virtual-px triangle lattice feeds the same path, so the textures
  wobble slowly; K6 stays live in both modes.

## Engine
- **Per field** (vblank zone): a shared glide (K1, K2, K3, K5, K6, P12); one serial shift-add multiplier, 10 slots
  (n = 79·2^e, P², kch, ks, kch·P/2, the stripe origin, speed², vA, etch², etch gain); exp2-ROM lookups for the
  gains, coded as a 5-bit mantissa and a shift (arch λ, texture A / B), the weave bit position, the size ROM (rd),
  the fold start u0 (modulo by repeated add), row motion.
- **Per line** (kicked at each line start, computes the NEXT line in ~57 clocks): both rows' wrapped vertical
  terms, tear count and jitter, |tyA|², and the beam start values for the jittered start u (u², (P-u)², kch·w)
  on one 12-iteration multiplier.
- **Pixel path (24 stages):** 1 squares + chevron field; 2 normalize, weave bits; 3 mantissa; 4 sqrt ROM; 5 fabric;
  6 denormalize; 7 zones and operands; 8 mantissa products; 9 gain shifts; 10 etch, zone palette address;
  11 tile address; 12 tile ROM; 13 fabric; 14 palette address; 15 palette ROM; 16 compose (8-bit); 17-20 two
  box filters (8-back taps in block-RAM rings); 21 luma 13/16; 22-23 pad; 24 gate.
- **Block RAM (19):** line buffer 2048 x 8 (4), sqrt 1024 x 11 (3), tile 2048 x 3 (2), palette 512 x 24 (3), exp2,
  size, box rings 256 x 32 (2 + 2), sync ring 256 x 4 (1). The rings carry `no_rw_check`.
- **Contracts:** generated avid; one latency (24) in every mode; virtual 1080-line coordinates (SD shows the centre
  4:3); blanking gate; output conditioning; running-sum resync (boxes snap to black after 8 blank samples);
  colours in the hardware convention (U = Cr).
- **Verified (GHDL 720p60, decimation 1):** default Speed-still frame, default frame (2 fields of motion) and
  full-Speed frame are bit-exact with `imodel.py` (100 % of pixels; output 4 px right of the model = the avid
  offset).
- **Fit history:** the first RTL (second sqrt for the weave, ring width scaled by a multiply, 11-bit gain
  multiplies, a globe warp of the stripes, FF delay lines) packed to 8,807 LC (114 %); the cuts above brought it
  to 6,881.

## Status
- **v0.1.0 built 2026-11-09, not flashed.** Build: `MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh arcade`
  (router2, the builder default). **Build seeds: SD Dual = seed 2** (seed 1 stalled the router); the other five
  are seed 1.
- Fmax (post-route, last line): HD Analog 86.48, HD HDMI 89.37, HD Dual 92.22, SD Analog 83.15, SD HDMI 87.12,
  SD Dual 88.74 MHz. 6,866–6,891 / 7,680 LC (89.7 %), 19 / 32 EBR. iceunpack OK ×6.
- Output: `out/rev_b/ron/heirloom/arcade.vmprog`. The packed config carries the labels and the 8 presets.
- If a later version gets tight, router1 (`NEXTPNR_ROUTER="--router router1"`) before restructuring; HD margins
  are 12–18 MHz now.

## Deviations from the photo
- **Whites are grey-ish:** the shell's 13/16 luma scale caps drawn whites at ~777 (the photo's white texture
  ground is Y ~850).
- **Texture is a regular tile.** The 32 × 32 tile (tan pointed lenses, thin wavy cyan bands, dashed green / dark /
  navy stripes, grey outlines) reproduces the photo's vocabulary and periods, not its irregular, camera-blurred
  blobs. The stripes inside the globes run straight: the globe warp (stripes converging toward each globe's
  bottom, as in the photo's middle globe) was cut to fit (it cost a ROM, a late beam and a multiply, ~250 LC).
- **The weave** is 3 bits of the far circle's squared distance: broad cyan / blue bands crossing the arches like
  the photo's, but regular, and its grain follows Arches only in octaves. Arch spacing steps by 4.4 % (5-bit gain
  mantissa); the default is 56.9 px (photo 56).
- **Ring width is fixed** (the 128 px ring / rim / halo band does not scale with Globe Size), so small globes get
  thick rings and giant globes thin ones.
- **Chevrons** have straight legs (the photo's steepen slightly downward) and both apexes sit at y 692 (the
  photo's right chevron has a thin tip ~60 px higher). Inside a chevron the texture follows the chevron field to
  600 px below its edge, then the globe-field texture resumes (a second parallel ^ edge once the row has climbed).
- **Tears** are regular: a 2-line light-cyan line plus 4 rows of ±12 px jitter at each row's wrap. The photo's
  lines are thinner with irregular offsets. At SD the jitter rows look thicker (one SD field line spans 4.45
  virtual lines).
- **Motion:** the clip's slow globe growth (Ron's knob) is P12, not automated; the upper V chevrons of the clip's
  first seconds (alt still t0p5) are not modelled. At 50 Hz the rows move 5/6 as fast.
- **Edges:** crisper than the camera capture (two 9-tap boxes); the left 8–12 px fade in from black (filter
  warm-up plus the 4 px generated-avid offset).
- **Resolutions:** 720p shows the same geometry as 1080p; SD shows the centre 4:3 (1,440 virtual px: one full globe
  and two partial), round globes.

## K6 top +25 % and default 100 % (2026-11-15)

- **Bend-type:** K6 Etch bends the texture bands (and a quarter as much the arch rings) by the camera's luma.
- **Change:** the per-field etch gain constant 1796 -> 2245 (x1.25 at every knob position). The gain register c_ge6
  widens 6 -> 7 bits (0 .. 70, was 0 .. 56), and the stage-8 luma x gain product and its stage-9 copy widen 14 -> 15
  bits. The texture and arch phases are modular, so they need no clamp. Full Etch is now 7.5 texture cycles per
  full luma (was 6). The K6 default of 100 % and the version (v0.1.1) were set by the orchestrator.
- **Look check:** `.heirloom_work/rb_arcade/k6b/k6b_cmp.png` (720p60 dec 4, bear, K6 1023, glide bypassed in the
  scratch copies). The picture is the same, with the textures etched further. No wrap.
- **Build:** router1, SD Analog on seed 2 (seed 1 timed out), the rest on seed 1. HD Analog 104.01, HD HDMI 103.36,
  HD Dual 107.57 MHz (worst HD 103.36); 6,880-6,912 LC, 19 EBR.

## v0.1.2: HW-captured defaults (2026-11-20)

Ron dialled the look in on hardware (v0.1.1), captured with `./capture_preset.sh --defaults`:
K1 Globes 545, K2 Arches 245, K4 Speed 276, K5 Texture 821, P12 Globe Size 515 (K3 Chevrons, K6 Etch and S7-S11
unchanged). The vmprog was repacked from the v0.1.1 bitstreams (only the settings block differs, 192 bytes), so
timing and seeds are as in v0.1.1 (SD Analog seed 2). Presets are unchanged.

## v0.1.3: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`512 - x` becomes `x - 512`); the simulator
is correct, so every sim showed the intended picture while the hardware ran these two knobs backwards.
- **Sites fixed** (rewritten as `to_signed(512, 11) - x`, same widths):
  - line 522, `z_d2`: the K2 Arches exponent (arch ring spacing lambda, the weave grain follows it);
  - line 525, `z_e1`: the K1 Globes exponent (globes across).
- **On hardware, before -> after.** K2 and K1 ran mirrored about 512: clockwise gave coarser arches and fewer globes.
  Now clockwise gives finer arches (140 -> 22 px) and more globes (1 -> 4 across), as designed.
- **Remaps (keep Ron's captured look exactly).** The decode is `512 - k` (K1 then halved), so `k -> 1024 - k`
  gives the identical exponent the hardware ran: defaults K1 Globes 545 -> 479, K2 Arches 245 -> 779; presets
  Beads K2 760 -> 264, Giants K1 300 -> 724, Fine Clip K2 820 -> 204, Target Row K1 800 -> 224.
- **Left as-is:** no other audited sites in this program.
- **Build:** router1, all six on seed 1. HD Analog 104.89, HD HDMI 104.91, HD Dual 100.36, SD Analog 102.42,
  SD HDMI 98.15, SD Dual 100.33 MHz (builder seeds); 6,925-6,949 / 7,680 LC, 19 / 32 EBR. iceunpack OK x6.
- **Skew:** the builder's HD HDMI router1 s1 sat at +0.28 / <= -0.89 (positive but below the window). Screen
  hd_hdmi r1 + r2 s1-40 (73 timing-clean, 9 in the window). Installed **HD HDMI router1 s19 (+1.76 / <= -0.74,
  102.63 MHz)**; HD Analog r1 s1 (+1.53 / <= -0.24, data too late) -> **router1 s5 (+0.54 / <= -0.77, 106.88 MHz)**;
  HD Dual r1 s1 (-1.26 / <= -1.62) kept. Spare HD HDMI router2 s16 (+1.54 / <= -0.85, 90.60 MHz):
  `.heirloom_work/rb_arcade/skew/arcade_v013_spare_hd_hdmi_router2_s16.vmprog`. v0.1.3 not flashed yet.
