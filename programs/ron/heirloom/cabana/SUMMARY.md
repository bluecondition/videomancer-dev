# Cabana — cyan and orange awning stripes in tiers (an arched comb, a fanning drape, a coarser lower drape) over a pastel wash, with a grey pillar and dotted seams

**v0.3.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron 2026-12-15, no per-program review):
the set's standard plus the draft's switch moves, decided by the BRIEF's bulk rules.
| Was (v0.2.0) | Now (v0.3.0) |
|---|---|
| S10 Palette Cabana / Candy | **K5 Palette**, 10 steps: Photo / Candy / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo. Photo = the old Cabana setting; Candy keeps its name (not one of the shared names) |
| K5 Motion (LFO-bank depth, default 358) | **K4 Motion**: same law, range, default and glide. Name kept: it is a depth (amplitude of eight fixed-period LFOs), not a rate, as on steeple / chicane |
| K4 Wash (contour gain, square law, default 512) | **S10 Wash Photo / Rings**: Photo = the knob's default 512 (the photo's wash), Rings = the knob at 1023 (gain 4x: the wash wraps through the 16-level pastel palette into dense contour rings, the knob's own designed end). Instant flip (the field program loads it without the glide). Not a pair (nothing in K1-K3 sweeps the wash) and not folded (no other control sets the wash gain); the Motion palette phase still crawls the rings |
| S7 Teeth Round / Pennant | **S9 Teeth** (moved) |
| S9 Pillar Left / Pair | **S7 Pillar** (moved: the mirror-type switch, a mirrored pillar on the right) |
| S11 Source default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits (the lattice lurched every 256 fields) | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods; same drift speed (`s_ot` has no other use) |

K1, K2, K3, K6 (Camera, already 100 %), S8 Lean and P12 Drape are unchanged.

- **Palette steps 2..9:** yolk's stage unchanged, `C_KPAL` (512 x 16, 2 EBR) from the `kpal_snippet` pasted unchanged
  into `cabana.py`, emitted with `post13 = True` (Cabana's luma clamp 64..940, [1 2 1]/4 and 13/16 scale all sit
  after it). The wash and inks come from scalar-addressed ROMs, but the shared steps recolour the finished picture
  (step & warm (U >= 512) & 1.25 (Y - 64) / 32 tone band), so one table serves both. Stages 22..25 (address, table,
  fabric copy, select; black off the generated avid) between the compose stage (21) and the output box; the chroma
  box ring now stores the palette stage's U / V (its spare bits, carrying the warp step, line start and avid, are
  unchanged). Candy (step 1) addresses the wash palette and ink ROMs exactly as S10 did.
- **K5 decode** as yolk: `s_k5p` = knob x 10 (shift-add, registered), step = bits 13..10, a new step taken an eighth of
  a step inside it, both ends excepted. Default index 0 (Photo), so no load-time rule is needed. The Candy and
  shared-step flags follow the step one clock later (in the vblank zone), so no field reads a stale slot.
- **Machine:** load source 3 is now the S10 Wash setting (512 / 1023) and load source 4 the K4 knob
  (`registers_in(3)`); the field program drops the G4 glide and loads the gain directly (161 -> 159 field
  instructions, the line program unchanged). The default picture is unchanged (the glide started at 8 x 512).
- **Presets:** Pennants: S7 Pennant -> **S9 1**. Candy Tent: S10 Candy -> **K5 154** (step 1's centre), S9 Pair ->
  **S7 1** (S8 Tent stays). Curl: K5 Motion 600 -> **K4 600**. Photo, Organ Pipes and Six Valances set none of these.
  No preset set K4 Wash (all load Wash Photo) or S11, so every preset now loads on Osc.
- **Latency 28 -> 32** in every mode (`C_LAT` 32: sync ring read 30 back + RAM + fabric register, the generated avid
  chain 4 longer; `processing_delay_clks` 32).
- **Cost** (standalone synthesis against HEAD): LUT 3,530 -> 3,588 (+58), DFF 2,996 -> 3,161 (+165), CARRY 1,335 ->
  1,361 (+26), RAM 21 -> 23; `emulate_transparency` 0; dupin 0.
- **Build** (stock flow, router1, 8 configs): HD Analog 86.02 / HD HDMI 87.15 / HD Dual 85.48 / HD Standalone
  88.46 MHz (all seed 1); SD Analog 79.38 / SD HDMI 75.77 / SD Dual 81.59 / SD Standalone 81.27 MHz (SD Fmin is
  27 MHz). SD Standalone took 356 s, one 300-s kill plus a 56-s route: seed 1 stalled (the core's own Standalone
  self-add) and it passed on the stock fallback seed 2. 6,513-6,743 LC (85-88 %; HD 6,513-6,630), 23 EBR on HD
  Analog (27 on SD Dual). iceunpack OK x8; `program_config.bin` identical to a fresh converter run.
  vmprog `out/rev_b/ron/heirloom/cabana.vmprog` (606,637 bytes); v0.2.0 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/cabana_v0.2.0.vmprog`.
- **Placements lost:** v0.2.0 shipped hand-installed HD HDMI (router1 seed 18) and HD Analog (seed 12) routes,
  screened for encoder HSYNC skew (the builder's seed 1 sat at +0.61 ns, below the +1.0 window). This build is the
  stock seed-1 route everywhere and was not re-screened; the v0.2.0 install lines below no longer apply.

**v0.2.0 (2026-12-05, camera rework): built, timing-closed, NOT flashed.** The camera now only reshapes the
drawing (a sideways warp, tooth heights, stripe widths); no camera value reaches a colour. Everything else is
v0.1.0 (Heirloom photo set 2, program 7, 2026-12-04), and the picture with a black input is bit-identical to it. Redraws
photos/WIN_20220311_00_56_10_Pro.jpg (1600 x 1200, 4:3 = the centre 1440 x 1080 of the canvas; canvas x = 240 +
0.9 photo x, y = 0.9 photo y). Presets are hand-written placeholders. Design: programs/ron/heirloom/PLAN2.md,
section 2. Working files: .heirloom_work/rb_cabana/ (notes.md).

## Reading of the photo (canvas px)
- **Tiers.** Seams at y 414 and 935, drawn as dotted lines.
- **Comb.** Teeth with a period of 72.6 px, about 0.45 orange.
  - Cyan tips sit on an arch: centre x 951, 207 px high, half-width 378 (a parabola fitted to nine measured tips).
  - Orange fades in below the tips; the cyan tips glow white.
- **Drape.** Left of a front, the stripes hang vertical at a wide period (about 185 px). Right of it, they
  translate about 0.63 px per line after a fast initial ease, at a period of 83 px. Orange fraction 0.36 rising
  to 0.48.
- **Lower tier.** Period about 193 px at its top left, narrowing to the right. Orange fraction 0.37 falling to 0.27.
- **Fan law.** The plan's second-order law fits at 59 px rms. Two oscillators joined by a smooth max (knee
  1.2 cycles) with an eased slide fit at 6.06 px rms (drape) and 11.68 px rms (lower tier), in photo px.
- **Wash.** A pink field, plus:
  - a green frame ring (x 1250..1661, y 302..799, ring about 54 px) with a yellow inside;
  - a green block (x 479..760, y 119..484) with a cyan lean on its left;
  - a lime haze band along the top, with teal / red ticks on its wavy contour.
- **Pillar.** x < 402: a black-to-grey ramp whose edge bulges wider and brighter at the top and bottom.

## What it does
- **One stripe oscillator.** Each line, the machine computes the tier, the depth below the seam, the slide E,
  both phases at pixel 0, and their step difference.
  - Per pixel: phi = phR + max(dlr, 0) + knee ROM(|dlr|), where dlr = phiL - phiR; the camera warps the x they
    step along.
  - Orange where frac(phi) < duty + the camera term.
- **Comb tier.**
  - Tip height comes from an arch envelope (a second-order DDA) minus the line height.
  - A tip ROM (round sqrt, or linear pennant) gives the cyan half-width.
  - Orange fades in, tips glow, and the teeth bob in a travelling wave.
- **Wash.** The max of the frame ring, the block (with its lean) and the wavy haze, times the K4 gain (the
  camera displaces the blobs' coordinates, never the level). It goes through a 16-level pastel palette ROM, lerped
  in eighths.
  - Stripes are keyed over the wash: the drapes' right envelope is soft, and the block masks the comb.
- **Layers on top.** Ticks in a narrow haze-level window, the seams, then the pillar.
- **Output.** Chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 and x 13/16, blanking gate.

## Elements
| # | Element | Here | Controls |
|---|---|---|---|
| 1 | Comb teeth | arch envelope, round tips with glow, travelling bob | K3 K1 S7 K5 K6 |
| 2 | Drape | two-oscillator fan, eased slide | P12 K1 S8 K5 K6 |
| 3 | Lower drape | same law, coarser, leans opposite under Motion | P12 K1 S8 K5 K6 |
| 4 | Seams | dotted, 5 lines; heights from one sawtooth of y | K2 K5 K6 |
| 5 | Pink field, frame, block | soft rounded-rect fields through the pastel palette | K4 S10 K5 K6 |
| 6 | Haze and ticks | lime band at the top, teal / red ticks on its contour (they grow in at its left end) | K4 K5 K6 |
| 7 | Pillar | black-to-grey ramp, bulging per-line edge | S9 K5 K6 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Stripes | Stripe frequency 0.25x .. 4x (exponential) in every tier, pitch ratios kept; thinnest stripe at 100 % = 5 px (1080p) |
| K2 | Tiers | 0: comb tier to y 820, 130-px drapes below. 512: the photo (414 / 935). 1023: first seam at 254, a tier every 130 px (six tiers). New tiers enter from the bottom edge |
| K3 | Arch | Tooth height: 0 = a flat fringe; 512 = the photo; 1023 = organ pipes to the top of the screen |
| K4 | Wash | Contour gain, square law: 0 = one flat pink; 512 = the photo; 1023 = 4x (dense contour rings) |
| K5 | Motion | 8-LFO depth, default 35 % (358); 0 = still |
| K6 | Camera | (K6 + K6^2) / 2 law, default 100 %: geometry only. The picture warps every x-driven element sideways (stripes, fan, wash blobs, haze and ticks, seam dots, pillar edge; never folding), sets each comb tooth's height (held per tooth) and swells / thins the orange fraction. Peak warp 14 / 35 / 93 virtual px at 25 / 50 / 100 %. 0 = the black-input picture |
| S7 | Teeth Round/Pennant | Long linear points on the comb, and the drape stripes taper to pennants with depth |
| S8 | Lean Fan/Tent | The fan pivots at the screen centre and leans outward on both sides; comb phase mirrored |
| S9 | Pillar Left/Pair | A mirrored pillar on the right as well |
| S10 | Palette Cabana/Candy | Magenta and white stripes on a mint / lemon wash |
| S11 | Source Video/Osc | Osc: a drifting triangle lattice through the same camera path (warp, tooth heights, orange fraction); blobs drift 2x |
| P12 | Drape | Slide gain: 0 = straight bars in every tier; 50 % = the photo; 100 % = past horizontal into S-curves |

Switch strength (pixels changed at the defaults): S7 23.8 %, S8 21.0 %, S9 22.1 %, S10 78.3 %, S11 42.9 %.

**Presets:** Photo, Organ Pipes, Pennants, Candy Tent, Six Valances, Curl.

## Motion
- Parabolic-sine LFOs, phase 0 at power-up, so the first frame is the photo.
- Added in the knob domain and clamped. Periods are at 59.94 fields/s.

| LFO | Target | Period | At K5 358 | At K5 1023 |
|---|---|---|---|---|
| 0 | Frame figure-8 (y at twice the rate); block moves against it | 40.5 s (y 20.2 s) | frame +-52 px / +-28 lines, block +-31 / +-21 | +-150 / +-80, +-90 / +-60 |
| 1 | Drape sway (P12 domain) | 29.5 s | +-90 counts | +-256 |
| 2 | Lower-tier lean (P12 domain, opposite sign) | 24.8 s | +-90 counts | +-256 |
| 3 | Seam heights (K2 domain) | 19.2 s | +-45 counts | +-128 |
| 4 | Haze and tick band drift | 17.1 s | +-14 lines | +-40 lines |
| 5 | Pillar edge / bulge | 14.0 s | +-14 / +-21 px | +-40 / +-60 px |
| 6 | Tooth bob amplitude (travelling wave, 2.8 s phase) | 11.2 s | +-11 px | +-32 px |
| 7 | Palette phase / tick crawl | 10.4 s | +-0.7 level / +-0.35 tick | +-2 levels / +-1 tick |

## Video
- **Geometry only.** No camera value reaches a palette address, a luma, a chroma or a blend. A black or flat input
  changes nothing at any K6.
- **Signal.** 8-px luma cells ((Y >> 2) - 16, or the Osc lattice) in a 256 x 16 cell store (1 EBR): one vertical
  one-pole per cell, 1/16 per line. The pixel side reads the line above 8 cells (64 px) ahead, then two horizontal
  one-poles, 1/32 per px. Minus the last field's mean.
- **Gain.** M = |signal| x KB from one 256-entry EBR product table rebuilt after every field program;
  KB = (K6 + K6^2) / 2 scaled to 0..143 (25 % 22, 50 % 54, 100 % 143). Brighter than the mean pushes one way,
  darker the other.
- **BEND.** Warp target +-min(M >> 6, 248) half-px (up to 124 virtual px). A tracker follows it one pixel step per
  pixel at most, so every x accumulator steps 0, 1 or 2 times (a column repeated, kept or skipped): the drawing
  pinches and stretches but never folds. Warped: stripe phase in every tier, the drape fan, the wash blobs (frame
  ring, block), the haze and its ticks, the seam dots, the pillar edge and ramp. The comb's arch is not warped.
- **Element modulation.**
  - Comb teeth: height +-min(M >> 7, 127) lines, sampled at each tooth's phase wrap and held for the tooth (a bar
    graph of the subject); a lowering never takes a tooth below 16 lines.
  - Orange fraction: +-min(M >> 7, 255) / 256 along every stripe, clamped to 24..232 / 256.
- **Peaks on bear.png** (720p): warp 14 / 35 / 93 virtual px at K6 25 / 50 / 100 %; tooth 14 / 35 / 92 lines;
  orange 14 / 35 / 92 / 256.
- **Lag.** Vertical about 16 lines (24 virtual lines at 720p, 16 at 1080p); horizontal 2 x 32 px, cancelled by the
  64-px read-ahead.
- **Checks** (720p model, bear.png, 25 / 50 / 100 %): pixels changed by more than 8: 27.9 / 37.4 / 49.8 %. No new
  inks (only soft-edge blends). Edge steps per line max 3 / 3 / 8 (99.9 %: 3 / 3 / 5; black input 3 / 2). Thin
  strips 1 / 2 / 1 (black input 3). At 1080p the 100 % edge steps reach 16 px per line (99.9 %: 7).
- **Reading.** At K6 100 % the pillar edge follows the bear's left cheek and neck, the drape stripes kink along the
  jaw, the comb teeth stand as a bar graph over the head, and the haze ticks and the block's edge kink at the ears.
  The outline is only partly traceable (the right cheek is weak, where the luma sits near the field mean); K6 50 %
  is a gentle bend. No picture tone: eyes and fur do not show.
- **Osc.** The drifting triangle lattice through the same path; the blobs drift 2x.

## Engine
- **Machine.** One microcoded unit: 57-bit words, a 256 x 16 register file, a radix-4 16x16 multiply, an exp
  ROM and a restoring divide.
  - In vblank it runs the field program: 161 instructions, 2,372 clocks (glides, LFOs, every per-field constant),
    then the 256-clock camera table.
  - At every line start it runs the line program, at most 703 clocks (the SD line is 858).
  - It also replaced a separate per-line engine of about 1,700 LC.
- **Pixel path.** 21 stages plus the output conditioning; C_LAT 28. The sync delay is a 4-bit EBR ring; the chroma
  rings' spare bits carry the stage-8 / 16 copies of the warp step, line start and generated avid. Comparisons
  with constants are plain logic (no carry chains): 294 carry cells fewer than v0.1.0.
- **Contracts.** Generated avid (parity kept), one latency in every mode, vblank = no avid for 1024 clocks,
  field_n unused, engines started per field.

## Status
- **Build.** router1, 2026-12-05 (v0.2.0):
  `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh cabana`

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 96.26 | router1 seed 12 (installed after the build; the builder's seed 1 gave 90.62) |
  | SD Analog | 90.82 | 1 |
  | HD HDMI | 98.93 | router1 seed 18 (installed after the build; the builder's seed 1 gave 88.04) |
  | SD HDMI | 95.37 | 1 |
  | HD Dual | 100.11 | 1 |
  | SD Dual | 93.85 | 1 |

  - 6,647-6,664 / 7,680 LC (87 %; v0.1.0 was 6,869-6,888), 21 / 32 EBR, latency 28, iceunpack OK x6.
  - out/rev_b/ron/heirloom/cabana.vmprog. scan.py: # 0 files, 0 sites. dupin: 0.
  - An earlier attempt at 6,975-6,985 LC failed SD Analog placement on seed 1 (the builder does not retry a
    placement error); the compare rewrite brought it down.
- **HD placements (orchestrator, after the build).** From the placement screen (74 HD HDMI routes, 66 timing-clean,
  nine inside the usual window):
  - HD HDMI ships router1 seed 18 (98.93 MHz; encoder HSYNC-to-clock +1.27 ns, data <= -0.74 ns), inside the
    +1.0..+2.3 ns window: `.heirloom_work/skew_tools/install.sh cabana router1 18 hd_hdmi`. The builder's seed 1
    sat at +0.61 ns.
  - HD Analog ships router1 seed 12 (96.26 MHz, HDMI-side data <= -0.87 ns; the builder's seed 1 had data up to
    +0.11 ns): `.heirloom_work/skew_tools/install.sh cabana router1 12 hd_analog`.
  - A plain rebuild gives seed 1 again: re-run the two install lines (the routed bitstreams are kept in
    .heirloom_work/rb_cabana/skew/out/).
- **Model check.** imodel.py vs GHDL, 0 px (720p dec 1): default black, bear K6 25 / 50 / 100 %, Osc, S7, S8, S9,
  S10, K5 1023 at 30 s with the bear; NTSC dec 1 and 1080i dec 2 with the bear, both fields of each.
- **Regression.** Black input against v0.1.0: 0 px over 16 model frames (K6 0 and 100 % x default, S7, S8, S9,
  S10, P12 0 / 100, K5 100 % at 30 s); the RTL black-input frame is identical to v0.1.0's.
- **Bugs the GHDL diff found.** v0.1.0: a clamp table copied from Keyhole, two signed-slice compares, a 16-bit
  negative step into a 22-bit accumulator. v0.2.0: the mirrored pillar (S9) broke past x 3840 in the new warp.
- **Grow-in.** Longest thin needle 20 virtual lines over every sweep (except K1 >= 960, where every stripe is
  thin by design).
- **Hardware.** Not flashed. The microcoded machine runs a line program as well as the field program; it is
  restarted per field and per line and has only been simulated.
- **History.** v0.1.0 (2026-12-04) also shaded the stripe inks and the wash with the camera picture; Ron's rule is
  that the camera bends the drawing and never shows the image, so v0.2.0 removed that path. The v0.1.0 vmprog is
  kept in .heirloom_work/p4/v010_vmprogs/.

## Deviations and cuts
- **Fan.** Two oscillators joined by a smooth max with an eased slide, not the plan's second-order DDA (59 px rms
  against the photo).
- **Camera.** Geometry only since v0.2.0 (warp, tooth heights, orange fraction), no picture tone; the siblings'
  8-px cells, not the plan's box blur. The outline of the subject is only partly traceable at 100 %.
- **K4.** Gain only; the palette phase moves with Motion.
- **Cuts.** None: the ticks and the block are kept. Ticks grow in at the haze's left end and cover faint ink.
- **Output.** Softer edges than the photo (required output filter); pastels about 19 % darker after the luma cap
  (pink Y 799 -> 661).
- **SD and 720p.**
  - SD shows exactly the photo area: it loses the pillar's outer black and the right wash margin.
  - Camera poles count device pixels / lines: the smoothing is 16 lines / 32 px virtual at 1080p, 24 / 48 at 720p,
    about 36 / 64 at SD. 1080p is the sharpest (edge steps up to 16 px per line), SD the softest; peak warp
    96 / 93 / 86 virtual px.
  - Seam dots are about 2 px at SD. Fields are line-doubled.
- **Frame rate.** Motion is per field: 50 Hz moves 5/6 as fast.
