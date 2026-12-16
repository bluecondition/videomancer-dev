# Bottleneck — two glass bottles on glowing stripes

**v0.6.0 (2026-12-15): uniform Heirloom controls, not flashed.** No per-program review: the BRIEF's bulk-run rules
decided each call.
| Was (v0.5.4) | Now (v0.6.0) |
|---|---|
| S10 Colours Photo / Negative (default Photo) | **K5 Palette**, 10 steps: Photo / Negative (the old S10 Negative: chroma inverted, lilac necks, green bodies) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Stripes (knob, glided, rolls the stripe field +-256 lines, 512 = the photo) | **S10 Stripes Photo / Rolled** (default Photo): Photo = the old knob at 512 (no roll: the default picture is unchanged); Rolled = the old knob at 0 (the stripe field rolled down 256 lines, wrapping: the bright pink / violet / lime-line rows from the bottom quarter come round to the top behind the lime necks, and the dark blue / green upper rows slide down behind the pink bodies). The switch sets the target of the knob's own glide channel (slot 4, `s_g6`), so a flip scrolls the stripes into place over about half a second; the Speed wobble still rides on both |
| K6 Melt (camera / Osc luma bend, default 1023) | **K6 Camera** (label only: same law, same default) |
| S11 Source, default Video | **S11 default Osc** (TOML) |

K1 Width, K2 Spread, K3 Level, K4 Speed (already Speed; no Ron notes make it a hand-played control), S7 Bottles
(Two / One: not a mirror, so no Mirror switch), S8 Hold, S9 Rims and P12 Shatter are unchanged. No Invert was
added (the program had none). The Controls table further down predates this pass.
- **Displaced control.** No `pairs.txt` line, so K5 Stripes became a two-way switch on the draft's slot (S10, freed
  by the palette). Nothing else rolls the stripes, so it is not folded or frozen. Rolled = the knob's 0 end rather
  than its 1023 end (+255 lines): +255 puts the pink lower rows behind the pink bodies (pink on pink: less
  contrast), while -256 puts them behind the lime necks, the clearest change. Virtual lines, so the
  same at SD / 720p / 1080p.
- **Palette.** Steps 2..9 recolour the finished picture (the yolk block): stages 18..21 between the avid gate
  (`s_y17`) and the output box; address = slot & warm (U = Cr >= 512) & tone band 1.25 (Y - 64) / 32, `C_KPAL`
  512 x 16 in 2 EBR, emitted by `bottleneck.py` from the pasted master snippet (`kpal_vhdl(post13 = True)`: the
  13/16 luma comes after). Black off the generated avid (`s_gav_sr(18)`); the box history `s_bxh`, the chroma
  rings and the luma [1 2 1] now take `kp_*`. Photo and Negative pass through; Negative still inverts chroma at
  stage 15 as S10 did (`s_neg`, now from the step).
- **K5 decode** as yolk (`s_k5p` = K5 x 10, step = bits 13..10, an eighth-of-a-step hysteresis with both ends
  excepted). Default index 0 (Photo), so no load-time special case. Negative and the shared-step flag follow the
  NEW step in the field it latches (no one-field flash).
- **Osc drift counter** (rule 4, same bug in a different shape): `s_ot` was 8 bits; the x start t << 8 already
  wrapped seamlessly, but the y start 1.5 t (t << 8 + t << 7, 16 bits) jumped half a period (the Osc's vertical
  triangle flipped) every 256 fields. Now 11 bits (2048 x 384 = 12 whole periods); drift speed unchanged, no other
  use of `s_ot`.
- **dupin**: 4 duplicate-input LUTs (sign-extended self-adds), all rewritten bit-exactly and checked exhaustively
  over every reachable operand (`.heirloom_work/uniformity/rollout/bottleneck_work/selfadd_check.py`, 0
  mismatches): the sway `c_sw` (13-bit (x << 5) + (x << 3): bit 12 = the carry out of the low 12 bits), the wobble
  `c_wob` (12 x = 16 x - 4 x), the PWM noise `e_p2` (70 nz = 62 nz + 8 nz instead of 68 nz + 2 nz) and pixel stage
  5's `p5_rr` (rr + rr / 2 mod 2^13 from the low 12 bits). dupin now 0.
- **Pre-existing, kept bit-exact (look at it on hardware):** the sway's 13-bit sum 40 x overflows for |x| >= 103 of
  the LFO's +-128, so for the outer fifth of each swing `c_sw` wraps to the other sign (x = 110 gives -30 instead of
  +34): with Speed off centre the bottles' sway should snap to the opposite side at each end of the swing. A
  14-bit sum would fix it; not done (no improvements in this pass).
- **Presets.** Bare Lilac: S10 Negative -> **K5 154** (Negative); no preset set K5 Stripes, so every preset keeps
  the Photo stripes (S10 left unset). None set S11, none is named for the camera and none becomes identical to
  another, so all five now load on Osc (the default). Nothing for `presets_to_redial.txt`.
- **Latency** 20 -> 24 (`processing_delay_clks` 24, `C_LAT` 24): the sync ring reads `C_LAT - 2` back, the avid
  shift register is 4 longer, the blanking gate reads `s_gav_sr(C_LAT - 2)`, `data_out.avid` `s_gav_sr(C_LAT - 1)`.
- **Cost** (standalone synthesis vs v0.5.4): LUT 4,332 -> 4,371, CARRY 1,882 -> 1,896, DFF 2,724 -> 2,861, RAM
  17 -> 19. `emulate_transparency` 0 -> 0. (The dupin rewrites alone: +18 LUT, +8 CARRY.)
- **Build** (stock flow, router1, 8 configs, `./build_heirloom.sh bottleneck`), all on seed 1, no fallback:
  HD Analog 88.32 / HD HDMI 83.11 / HD Dual 88.75 / HD Standalone 84.93 MHz; SD Analog 91.19 / SD HDMI 79.42 /
  SD Dual 85.01 / SD Standalone 84.93 MHz. 7,289-7,518 / 7,680 LC (94.9-97.9 %); 19 EBR on HD Analog (23 on SD
  Dual). iceunpack OK x8; `program_config.bin` matches a fresh converter run.
- **HD HDMI reading** (record only, builder seed): router1 s1 83.11 MHz | HDMI hs-clk -0.38, data -2.45..-0.96 |
  analog hs-clk +1.81, data -0.83..+1.36 (same bitstream as shipped). The v0.5.4 vmprog carried a hand-installed
  HD HDMI seed (s88, from a skew screen); this one ships the builder's seed 1, per the 12-05 rule.
- Output `out/rev_b/ron/heirloom/bottleneck.vmprog`; the previous v0.5.4 is in
  `out/rev_b/ron/_archive/heirloom_2026-12-15/bottleneck_v0.5.4.vmprog`.

**v0.5.0 (2026-10-27): rebuilt from the photo, built, NOT flashed.** Rebuilt from the capture
`photos/WIN_20230429_22_57_43_Pro.jpg`: two lathe-shaped bottles with lime necks, pink bodies and
glass rims stand on horizontal stripes that glow brighter around them. Sliding frame-buffer glitch
blocks and a sample-and-hold staircase cut through them. The v0.1 version (keyed widths over blurred
bands) is replaced. Presets are hand-written placeholders.

## Reading of the photo (measured)
Work dir: `.heirloom_work/rb_bottleneck/` (`notes.md`, `geom.py`, `tables.py`, `bgmodel.py`, `decyuv.py`,
`proto7.py`, `imodel.py`).
- **Bottles.** Two silhouettes, each a pair of measured edge curves: control points refined on per-row
  rim features, left-edge rms 2.9 px, PCHIP between them. Both lean outward at the bottom.
  - Left bottle: neck x 580–690 running off the top edge, shoulders, widest 330–877 at y ≈ 500, a
    near-vertical left edge (x 268–290) for y 600–900, a pointed tip at about (355, 1000).
  - Right bottle: the lime fill narrows to a point at (1405, 60) while the blue rim bands carry on to
    the top edge; body 1188–1741 at y 430–750; tip at about (1640, 937).
  - Above the right bottle's shoulder and below both tips the edge curves cross, so the rims meet in a
    point.
- **Fill.**
  - Colours: lime (184,244,52) in the necks, pink (246,58,147) in the bodies.
  - The change is a band of pink PWM lines through the lime. On the left bottle: all lime to y ≈ 360;
    then the inside-distance threshold alternates every 6 rows between 80 and 218 px (a 12-line PWM);
    all pink from y 414. The right bottle runs about 50 lines lower.
  - The lime survives longest in the bottle's core, so the key is the inside distance,
    min(x − el, 1.5·(er − x)).
  - Red slews up for ~190 px after the scan enters a pink body (R 130 → 245, G/B flat at 60/147).
- **Rims** (fitted per row, feature-aligned, as offset + alpha over the fill or background):
  - Entering edge of the body: a lime rim at 0–10 px, a dark gap, a second green line at ~35–40 px.
  - Leaving edge: a dark violet notch at 0–8 px, a lime line at 20–28 px.
  - Neck rows: a blue band 0–60 px outside, then a grey-violet echo line.
  - Below y 740 the bright stripe rows run through the rims.
- **Stripes.** Horizontal rows:
  - Upper frame edges: thin violet lines (period ~30 at the top), green (y 120–135, 295–310, 400–420,
    540–650, 740–760), blue (190–260, 340–370, 470–500, 680–700), black between.
  - Below ~765: pink / violet / green rows with thin lime and white lines.
  - Between the bottles the same rows run much brighter (green → lime, black → violet-grey).
  - Measured as three per-row tables: the left frame edge, the middle, the right frame edge.
- **Halo.** Near a bottle the outer stripes blend toward the middle colours: weight 0.56 within 40 px,
  decaying exp(−(d − 40)/170).
- **Palette** (k = 14): pink 19.7 %, dark pink 10.6, black 9.6, blue 9.5, violet-grey 7.9, navy 7.1,
  olive 6.0, lime 5.9, green 5.3, dark green 5.0, grey 4.5, violet 3.2, pale lime 2.9, orange 2.8.
- **Glitch.** Rectangular horizontal displacement windows, each a frame-buffer slip:
  - rows 138–206, x ≥ 672: −18 px
  - rows 280–322, x 340–460: −45
  - right neck, x ≥ 1440: rows 300–345 −80, rows 345–530 −110
  - a dark blue block, rows 440–530, x 1200–1345: +150
  - the displaced rim, rows 530–667, x 1180–1420: +200
  - rows 828–865, x 200–330: −25
- **Staircase.** The left bottle's right edge is sample-and-held in 45-line steps from y 717 to 897.
  Each riser carries a copy of the rim.
- **Mechanism.** A camera-free patch:
  - a per-line shape generator (two lathe edges);
  - a keyed lime/pink colouriser of the inside distance, plus a ramp and a fine vertical PWM oscillator;
  - rim bands from the edge distance;
  - a stripe colouriser keyed brighter near the shapes;
  - a frame-buffer / TBC slipping blocks and holding one edge.

  A single cyclic colouriser of one field was tested: the ring-SOM phase map is smooth, but the zone
  colours are not a constant phase shift of each other. The stripes were rebuilt from measured tables
  instead.
- **Fit.** proto_final vs photo: mean |RGB| 17.4; the 4×4 region means are mostly within 10; 64-px
  local luma std is 28.1 in the photo and 25.8 in the proto, correlation 0.88. The RTL render (720p,
  Osc) vs the photo: 21.3 and std 24.5, correlation 0.83.

## What it does
1. **Edges.** Per line, the four edges come from a 1024 × 12 ROM sampled every 8 virtual lines and
   linearly interpolated.
   - Width and Spread are added as edge offsets.
   - Speed's pendulum sway grows linearly toward the bottom.
   - With Hold on, the left bottle's right edge is read at the end of its 45-line group (60-line steps
     above 70 % Shatter).
2. **One bottle per pixel.** The left bottle is used left of the midpoint between them. The side is
   right of the centre when dr ≥ dl; the outward distance is d = max(dl, dr) minus the Melt term.
3. **Fill.**
   - key = (din − th) / 4, clipped to 0..16, into a 17-step pink → lime ROM.
   - th = 2.2 (y − y0 + Level) + a 12-line PWM triangle + LFSR line noise, held 4 lines.
   - Red slews over 190 px after the entering edge on the pink side, fading out below y 760.
4. **Rims.** out = P + (16 − a)/16 · under per 4 px of d (−48 … 207 px), per edge side × edge-adjacent
   fill (lime / pink / lower pink). under = the fill inside the bottle, the background outside.
5. **Background.** Three per-row stripe tables (2-line resolution, 64-colour palette). Left of the left
   bottle and right of the right bottle they blend toward the middle table by the halo LUT (16ths of
   d / 8). K6 rolls the row index (wrapping); Speed wobbles it ±12 lines (clamped).
6. **Glitch.**
   - 12 blocks: the photo's 7 switch on as P12 passes 120..340, and 5 more at 560..880.
   - Each block's shift is base · gain, the gain 0 → 1 at 45 % and 2.25 at 100 %, plus a ±37.5 % slide
     on one of three LFOs.
   - One window per line (the last active block that covers the line).
7. A line texture of ±8 luma steps; luma pre-scaled 16/13 for the shell's 13/16 scale (whites ≈ 777).

## Controls
| Control | Photo element | Function |
|---|---|---|
| K1 Width | the bottles' width | each edge moves out by (k − 512)/4 px: thin stems ↔ fat bottles touching |
| K2 Spread | distance between the bottles | the bottles move apart / together by (k − 512)/4 px each |
| K3 Level | the lime neck / pink body line | fill threshold + 0.75 (k − 512) lines: 0 = all lime, 100 % = all pink |
| K4 Speed | the moving parts | bipolar, still in the centre ±8. The bottles sway (±40 px at the bottom), the stripes wobble (±12 lines), the glitch blocks slide on three LFOs, the PWM lines crawl and the stair steps slide |
| K6 Melt | outlines and fill line | the camera's (or Osc's) luma moves them: (luma − 96)·2^(k/128)/16 px, ±25 px at the default, ±400 px at 100 % |
| K5 Stripes | the stripe field | rolls the stripes ±256 lines (wrapping); 512 = the photo |
| S7 Bottles | bottle count | Two (the photo) / One |
| S8 Hold | the staircase | On (the photo) / Off |
| S9 Rims | the glass rims and halos | On (the photo) / Off (bare silhouettes on the stripes) |
| S10 Colours | palette | Photo / Negative (chroma inverted: lilac necks, green bodies, violet stripes) |
| S11 Source | camera | Video (default) / Osc |
| P12 Shatter | glitch blocks and staircase | 0 = clean bottles; 45 % = the photo's 7 blocks and 4 stairs; 100 % = 12 blocks at 2.25× shift sliding over the frame, stairs to the bottom in 60-line steps |

## Video
- The bottles and stripes in the photo are synthetic, so the camera is woven in as an analog artist
  would patch it: its luma (line buffer, (Y >> 2) − 16) is added to the edge distance and the fill
  key.
- The outlines fray and bend around the picture, and the lime/pink line follows its light and dark.
  At default Melt (±25 px) the composition reads unchanged (`rtl_vid.png`, fed selfie.jpg).
- Osc substitutes a slow 2-D triangle (960 × 540 virtual px, drifting a phase step per field), whose
  luma bends the outlines the same way, so Melt stays live in Osc mode.

## Engine
- **Zone sequencer** (vblank: no avid for 1024 clocks; one 20 × 10 serial multiplier):
  - the shared glide (1/8 of the gap per field, ±2 deadband) on K1, K2, K3, K5, K6 and P12;
  - the motion phase and LFOs, the sway and wobble amplitudes, the block activations;
  - the glitch gain, the hold end line and the three slide gains.
- **Line engine** (kicked at each line start, computes the NEXT line, about 100 clocks plus a 9-clock
  colour fetch, so it fits SD's 858-clock line):
  - edge ROM reads and interpolation; the hold group;
  - the block search;
  - two serial products on a slot table (sway, window shift);
  - the edges and midpoints, the PWM / threshold arithmetic, the LFSRs;
  - the stripe-row index (roll wrap + wobble clamp).
  - The stripe colours (index ROM → palette ROM) are loaded straight into the line registers once the
    line has left the pixel path.
- **Pixel path (21 stages, C_LAT 20):**
  - x and the window test;
  - shifted x and luma;
  - edge distances of the selected bottle and the melt shift;
  - side and outward distance;
  - melt, inside distance and zones;
  - rim ROM address and halo;
  - key and ramp;
  - fill ROM and background products;
  - fill and background;
  - under colour and the rim data's fabric copy;
  - alpha product, compose, 10-bit with chroma sign, clamps, the avid gate;
  - output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums, the 8-delay in block
    RAM), luma [1 2 1]/4 delayed to the box's centre, luma 13/16, the blanking gate.
- **Block RAM:**
  - the line buffer (2048 × 8, `no_rw_check`);
  - edge ROM 1024 × 12, stripe-index ROM 2048 × 6, palette 64 × 24, rim ROM 512 × 32;
  - sync / chroma delay rings (`no_rw_check`): 17 EBR in all. emulate_transparency = 0.
- **Contracts:** damier's generated avid, one latency in every mode, the HD HDMI bar fix before the
  gate, virtual-1080 coordinates from the timing ID, colours in the hardware convention (U = Cr,
  V = Cb), tables generated by `bottleneck.py` → `bottleneck_pkg.vhd`.
- **Fit history:**
  - The first full version came to 10.7k LC (139 %): per-bottle scale and centre multiplies, both
    bottles evaluated per pixel, two glitch windows, a melt multiplier, FF delay lines.
  - Moving the syncs and chroma delay into EBR rings, slotting the engine's products, evaluating one
    bottle per pixel and adding the fill ROM brought it to 8.5k.
  - Additive Width / Spread, one window, the melt as a shift and LFSR noise brought it to 7.4k.

## Status
- **v0.5.1 built 2026-11-01: output-filter resync fix, NOT flashed.** The output running-sum filters now take neutral input off the generated avid and snap back to neutral once the box is full of blank samples, so a glitched block-RAM / clock sample can no longer leave a permanent wrapped colour offset (fern_diag hardware capture 2026-11-01). Post-route Fmax: HD Analog s1 87.70, SD Analog s1 83.89, HD HDMI s1 87.29, SD HDMI s1 84.28, HD Dual s3 83.51, SD Dual s1 89.06 MHz; 7394-7411 / 7680 LC. Earlier hand-installed HD seeds are gone (new netlist).
- **v0.5.0 built 2026-10-27, ROUTER1** (`NEXTPNR_ROUTER="--router router1" ./build_heirloom.sh bottleneck`).
- **Seeds:** SD HDMI = seed 2 (seed 1 stalled the router); the other five are seed 1.
- **Fmax (post-route):** HD Analog 79.55, HD HDMI 86.23, HD Dual 78.15, SD Analog 75.96, SD HDMI 86.53,
  SD Dual 90.21 MHz.
- **Fit:** 7377–7409 / 7680 LC (≈ 96 %), 17 / 32 EBR. Every bitstream passed iceunpack.
- **Artifact:** `out/rev_b/ron/heirloom/bottleneck.vmprog` (480,848 bytes, unsigned). **Not flashed.**
- router1 stalled seed 1 on the HDMI configs in an earlier build of a near-identical netlist (seed 2
  closed both). If a rebuild hangs, let the retry run, or try router2.
- RTL verified in GHDL at 720p decimation 1:
  - Osc and Video at defaults;
  - a motion capture at full Speed: 3.7 % of pixels change in two fields (PWM crawl, stair and block
    slides, sway).
  - RTL vs the integer model: residual = noise realisation and Osc phase only.

## Deviations from the photo
- **LC ≈ 96 %**, above the 92 % target (timing still closes on every HD config).
- **Rims.** One fitted profile per edge side × fill type (lime / pink / lower pink). The photo's rims
  vary row by row and are dotted where the bright stripe rows cross them in the lower half.
- **Stripe bend dropped.** The ~50-line downward bend of the stripes along the left bottle's right side
  (y 220–700) is too costly for this fit.
- **One glitch window per line.** On rows 440–530 the middle dark block wins, so the right-neck
  displacement (x ≥ 1440) is missing there.
- **Tables.** The stripe tables are a 64-colour palette at 2-line resolution (mean quantisation error
  ~3 / 256). The edge curves are sampled every 8 lines.
- **Noise.** The PWM line noise and the fill texture are a different realisation (LFSRs).
- **Brightness.** The top-right quarter renders slightly brighter than the photo (region mean 90,70,78 vs
  67,46,89).
- **SD.** SD shows the centre 4:3 (virtual x 240–1680), so the right bottle's right flank (to x 1741)
  and the frame-edge stripe zones are cropped. 720p matches 1080p.

## Working files
`.heirloom_work/rb_bottleneck/`:
- `notes.md`: measurements and history.
- `geom.py`: edge control points.
- `tables.py`, `tabs2.npy`, `bgmodel.py`: stripe tables and halo.
- `decyuv.py`, `dec.npz`: rim fit.
- `mktables.py`, `tables.npz`, `mkhook.py`: build-hook tables.
- `proto7.py`: proto_final.png.
- `imodel.py`: integer model of the RTL.
- `sheet.png`: control sheet.
- `cmp_proto.png`, `cmp_final.png`, `cmp_motion.png`, `cmp_vid.png`.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. Here the camera strength was on K5 (Melt), so K5 and K6 swapped: **K6 = Melt** (the camera strength, default now 512 = 50 %), **K5 = Stripes** (was K6). Nothing else changed: the VHDL swaps the two knob inputs (the processing is identical), the TOML blocks and preset keys moved with them (the Controls rows above are renumbered). v0.5.2, rebuilt with router1: HD HDMI seed 2; HD worst 84.60 MHz (HD Analog 86.48, HD HDMI 86.48, HD Dual 84.60), LC LC. Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_heirloom.sh bottleneck`. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 loads at 100 % (initial_value 1023), and bend / element programs get a 25 % stronger camera at the top of the knob.
- **Element (bend).** K6 Melt moves the bottle outlines and the fill line by the camera's (or Osc's) luma, so it re-shapes the drawing.
- **Change.** Melt is a shift select: (luma − 96) << (K6 / 128) / 16 px, shift 0 .. 6. The top code (K6 ≥ 896) used to clamp to shift 6. It now adds a quarter (shift 6 + shift 4 = ×80, 1.25 × the old top).
  - Per-field flag `c_mq` (zone clock 45); one 13-bit add at pixel stage 5 (`p5_lb = lp/16 + lp/64`). |lb| ≤ 795, inside the 13-bit path. Latency unchanged.
  - Below 87.5 % the knob is unchanged (the brief's nearest-step option for a shift code).
- **Render.** `.heirloom_work/rb_bottleneck/k6b/k6b_cmp.png` (bear, 720p60 / 4, K6 100 %, old against new, glide bypassed in the scratch copies). The same picture; the outlines melt further into the stripes.
- **Build** v0.5.3, router1. SD Analog and SD HDMI seed 2, the rest seed 1. HD Analog 80.05, HD HDMI 83.65, HD Dual 82.43 MHz (worst HD 80.05). 7399–7416 / 7680 LC, 17 / 32 EBR. Not flashed.

## v0.5.4: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`N - x` as `x - N`) while the GHDL
simulator computes it correctly, so every render showed the intended picture and the hardware did not (CLAUDE.md
VHDL traps; audit in `.heirloom_work/ghdl_sub_check/`). Rewritten as `to_signed(N, w) - x` / `-x + N`:

- **line 1095** (visible): Pink-body ramp: rm = 190 - xi (xi = inside distance from the bottle's left edge,
  -65..190), 255 .. 0. Multiplied by the row factor rk (rows <= 760) it darkens R/G and adds B on the pink side: a
  smooth shading gradient … On hardware it was: Computes xi - 190 (-255..0). The signed resize to 8 bits keeps sign
  + 7 bits, giving 128..255: two RISING sawtooth teeth (129 -> 255 over xi -65..61 and 63..189), then a hard drop to
  0 at xi = 190. The pink bodies get a strong hard-edged dark band (up to about R -34, G -49, B +17 in 8-bit) with a
  step inside, instead …
- **line 1146** (major): S10 Colours = Negative: chroma inverted, U/V = 512 - 4·offset (lilac necks, green bodies,
  violet stripes). On hardware it was: Computes 4·o - 512, which is always below 4 for |o| <= 128, so the clamp pins
  U = V = 4 on every pixel: Negative turns the whole picture saturated green (luma intact).

**Build** v0.5.4, router1: HD Analog 80.14, SD Analog 84.30, HD HDMI 80.48 (builder seed, replaced: see HD skew), SD HDMI 89.40, HD Dual 82.44, SD Dual
85.87. 7438-7465 / 7680 LC, 17 / 32 EBR; all six seed 1. iceunpack OK. Not simulated, not flashed.
**HD skew** (r1 + r2 seeds 1-160 screened, three window seeds): HD HDMI router1 s88 (+1.46 / <= -1.39, 85.98 MHz) main for timing margin; spare router2 s119
(+1.69 / <= -0.79, 75.67 MHz). A full builder rebuild re-routes seed 1: re-install the seeds with
`.heirloom_work/skew_tools/install.sh` afterwards.
