# Citadel — a hot-pink brick pyramid of diamond rings, a striped wall, rolling scan bars and zigzag clouds with black holes

**v0.3.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron 2026-12-15, no per-program review):
the set's standard plus the draft's moves, decided by the BRIEF's bulk rules. Built 2026-12-16 (EBR-tight tier).
| Was (v0.2.1) | Now (v0.3.0) |
|---|---|
| S10 Palette Hot / Cold | **K5 Palette**, 10 steps: Photo (= the old Hot) / Cold (= the old Cold: hot hues turned to violet .. cyan) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Motion (LFO-bank depth, default 358) | **K4 Motion**: same law, range, default and glide. Name kept, not "Speed": it scales the amplitude of the ten fixed-period LFOs (phase = increment x field count; K5 is only the B operand of each `r x K5` product), so it sets how far things move, not how fast, as on steeple / chicane / coronet |
| K4 Zigzag (knob, default 512) | **S10 Zigzag Photo / Deep**: Photo = the knob's default 512 (the photo's zigzags: 0.37 stripe period deep, a 32-virtual-line zig period); Deep = the knob at 1023, its designed end (1.0 stripe period deep, the zig period 1.41x taller; the Big Bricks preset's value). An instant flip: the value is written straight into the old glide slot `s_g4`. LFO 6 (zigzag run) still moves the zigzags at both settings. Not a pair (pairs.txt has no citadel line) and not a fold (no other control sweeps the zigzag depth), so the BRIEF's two-way switch; Deep rather than Straight (0), which would remove the zigzags altogether |
| S7 Rings Diamond / Terrace | **S9 Rings** (moved) |
| S9 Mirror Off / On | **S7 Mirror** (moved) |
| S11 Source default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits (the lattice lurched every 256 fields) | **9 bits**. Not the brief's `shift_left(.., 7)` form (same source side as coronet): the starts are 2 ot in x (lattice period 1024) and 256 ot in y (period 2^17), so 512 fields are one whole period of both; same drift speed; `s_ot` has no other use |

K1, K2, K3, K6 (Camera, already 100 %), S8 Bars and P12 are unchanged.

- **Block RAM (EBR-tight tier).** The yolk `C_KPAL` block needs 2 EBR. Option 1 (key on the own palette) doesn't fit:
  `C_CI_PAL` (512 x 32, Hot / Cold halves x 256 indices) has no spare depth, and eight more 256-entry palettes would
  cost 15 EBR. Option 2 did: the chroma box's 8-sample delay, two 256 x 16 block-RAM rings (`cru` / `crv`, written at
  rc + 6, read at rc, RAM register + fabric register), is now 7 FF stages + the existing `s_csu8` / `s_csv8`
  registers per channel: the same 8-clock delay and the same all-zero start, so bit-exact (+140 FF). Those 2 EBR hold
  `C_KPAL`, so the program's block RAM is unchanged at 24. nextpnr RAM cells before / after: HD Analog 24 / 24,
  SD Dual 28 / 28. icebox_stat (the BRIEF's measure) before / after: HD Analog 28 / 27, SD Dual 31 / 32 (it counts
  every BRAM tile with a routed `ram/` pin, so it moves with placement: the eight v0.3.0 configs read 27-32 against
  24-28 nextpnr RAM cells).
- **Palette steps 2..9:** yolk's stage unchanged. `C_KPAL` (512 x 16) from the `kpal_snippet` pasted unchanged into
  `citadel.py`, emitted with `post13 = False` (the palette ROM's luma is already scaled 13/16 and nothing scales it
  after). Citadel draws from one indexed palette ROM, but its Hot / Cold halves fill it, so the shared steps
  recolour the finished picture (step & warm (U >= 512) & 1.25 (Y - 64) / 32 tone band). Stages 17..20 (address,
  table, fabric copy, select; black off the generated avid) between the palette ROM's fabric copy (16) and the
  output box, which now reads the palette stage (box sums, the FF delay, the luma [1 2 1] chain and the snap-back
  history `s_bxh`, now taken from `s_gav_sr(18)`). Cold (step 1) addresses the ROM's cold half exactly as S10 did.
- **K5 decode** as yolk: `s_k5p` = knob x 10 (shift-add, registered), step = bits 13..10, a new step taken an eighth of
  a step inside it, both ends excepted. Default index 0 (Photo), so no load-time rule is needed. The Cold and
  shared-step flags follow the step one clock after it latches (still in the vblank zone), so the same field uses
  the new step.
- **Presets:** Ziggurat: S7 Terrace -> **S9 1**, S9 Mirror -> **S7 1**, K4 Zigzag 800 -> **S10 Deep** (nearer 1023
  than 512: deeper and taller zigzags than before, logged in presets_to_redial.txt). Cold Smear: S10 Cold -> **K5 154**
  (step 1's centre), K5 Motion 600 -> **K4 600**. Big Bricks: K4 Zigzag 1023 -> **S10 Deep** (exact). Photo, Tunnel
  and Jewel set none of these. No preset set S11, so every preset now loads on Osc (the plain Photo preset follows
  the default, as on the pilots).
- **Latency 24 -> 28** in every mode (`C_LAT` 23 -> 27 for the syncs and the generated avid, output gate
  `s_gav_sr(21)` -> `(25)`, the 1 IO-align stage kept; `processing_delay_clks` 28).
- **Cost** (standalone synthesis against HEAD): LUT 3,414 -> 3,446 (+32), DFF 2,892 -> 3,196 (+304), CARRY 1,405 ->
  1,422 (+17), RAM 24 -> 24; `emulate_transparency` 0; dupin 0.
- **Build** (stock flow, router1, 8 configs, all seed 1, 74-97 s each, no fallback): HD Analog 78.50 / HD HDMI 83.75
  / HD Dual 86.71 / HD Standalone 86.03 MHz; SD Analog 80.21 / SD HDMI 83.13 / SD Dual 88.37 / SD Standalone
  82.64 MHz (SD Fmin is 27 MHz); 6,596-6,799 LC (86-89 %; HD 6,596-6,684), 24 EBR on HD Analog (28 on SD Dual).
  iceunpack OK x8; `program_config.bin` identical to a fresh converter run.
  HD HDMI line-risk reading (record only, builder's seed 1): router1 s1 83.75 MHz | HDMI HSYNC-clk +0.43 ns, data
  -2.74..-1.25 ns (analog side HSYNC +0.89, data -0.80..+0.14); same placement as the shipped bitstream.
  vmprog `out/rev_b/ron/heirloom/citadel.vmprog` (622,670 bytes); v0.2.1 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/citadel_v0.2.1.vmprog`.

**v0.2.0 (2026-12-05, camera rework): built, timing-closed, NOT flashed.** The camera now only reshapes the
drawing (bends the pyramid, rings, wall and blobs, waves the scan bars); no camera value reaches a colour.
Everything else is v0.1.0 (Heirloom photo set 2, program 8, 2026-12-04), and the picture with a black input is
bit-identical to it. Redraws
photos/WIN_20220409_02_13_40_Pro.jpg (1600 x 1200, 4:3) as the centre 1440 x 1080 of the 1920 x 1080 canvas
(X = 240 + 0.9 px, Y = 0.9 py); the wall, bars and clouds continue into the side margins. Presets are
hand-written placeholders. Design: programs/ron/heirloom/PLAN2.md, section 3.
Working files: .heirloom_work/rb_citadel/ (notes.md, proto.py, imodel.py).

## Reading of the photo (photo px -> canvas)
- **Pyramid.** Centre x 800, widest row y 640 (canvas 960, 576); half-width 573 (516); apex y 80, bottom
  1067 (72 / 960): d = |x - 960| + K(y), K = 516/504 above, 516/384 below.
- **Rings.** Nested diamonds every 72 px along d (autocorrelation, upper half; canvas 63), a dark outline
  band over the first ~30 % of each ring; centre orange, then pink, magenta, purple, grey outward.
- **Bricks.** 27 x 9, odd rows staggered half a brick (canvas 24.3 x 8.1); the glitch reads as per-brick
  colour holds and row offsets.
- **Stripes.** Period 27 in the wall, the clouds and the bottom comb (24.3).
- **Wall.** Left of x 150, widening below y 667 (eL = 375 + 0.75 (y - 600)).
- **Comb.** 89-line striped band along the bottom (80).
- **Scan bars.** 4-21 lines thick, gaps 4-44, right of an edge from (67, 167) to (1040, 470).
- **Clouds.** A C-cloud at the top left and a top band, a black hole at the lower right in a purple halo, a
  cloud along the right edge; zigzag stripes, a blue fringe under the edge.
- **Glow.** Grey ramp off the upper flanks, about 210 px.
- **Region map** (dark / stripes / bars / fill): photo 20.7 / 21.6 / 2.9 / 54.8 %; the model at the defaults
  18.5 / 21.0 / 4.2 / 56.4 %, 73.2 % agreement.
- **Outline.** Model apex y 72, base 959, flanks x 444-1475 (photo 72, 960, 444-1476); ring pitch 63 px (photo 64.8).

## What it does
- **Per field.** A vblank sequencer on one table-driven serial multiplier: glide, a ten-LFO bank, the
  K1 / K2 / K4 / P12 exponents and products, the blob starts, the K6 gain and the camera mean.
- **Per line.** The same multiplier, 13 slots x 24 clocks: the next line's K, ring slope, zigzag phase, wall
  edges, bar, blob v-terms.
- **Per pixel.** Accumulators (no per-pixel multiply), square ROMs for the blobs, a hash ROM, a brick store
  (each brick holds its top-left pixel's value through a line store), a mirror line RAM, the smear hold, a
  512 x 32 palette ROM.
- **Output.** Chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 (palette luma pre-scaled x 13/16), blanking gate
  (outside the generated avid the palette address is a neutral entry).

## Elements
| # | Element | Here | Controls |
|---|---|---|---|
| 1 | Pyramid | diamond field; core d < S, skirt d < 2.2 S on the lower half | P12 S7 S9 K5 K6 |
| 2 | Rings | d in ring units: base level per ring, outline +2 levels | K1 S7 K5 K6 |
| 3 | Bricks | sample-and-hold mosaic, staggered rows, hash level, row offsets | K2 K5 |
| 4 | Wall | stripes left of a widening edge (a right wall when wide) | K3 K5 K6 |
| 5 | Comb | striped band along the bottom | K3 K5 K6 |
| 6 | Clouds | three soft blobs: zigzag stripes, blue fringe, purple halo, black hole | K4 K5 K6 |
| 7 | Scan bars | 512-line table, rolling, right of a sloping edge; waved vertically per pixel by the camera | S8 K5 K6 |
| 8 | Glow | grey ramp outside the upper flanks | P12 K5 K6 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Rings | Ring pitch 0.4x .. 4x (63 px at 50 % = the photo) |
| K2 | Bricks | Brick size 0.5x (12 x 4 px) .. 4x (24.3 x 8.1 at 50 %) |
| K3 | Wall | Wall width and comb height: none .. the photo .. walls meeting the pyramid |
| K4 | Zigzag | Zigzag depth and band height: straight stripes .. the photo .. a full period |
| K5 | Motion | Depth of the ten-LFO bank, default 35 % |
| K6 | Camera | (3 K6 + K6^2) / 4 law, default 100 %. Geometry only: the subject bends the pyramid field, the rings, the wall edges, the bar ends, the stripe phases and the smear start, waves the scan bars vertically and swells / shrinks the cloud blobs. 0 = the black-input picture |
| S7 | Rings Diamond/Terrace | Terrace: d = max(\|x\|, K): square terraces |
| S8 | Bars Scan/Smear | Smear: bar lines drag the last brick colour across, right of the widest flank |
| S9 | Mirror Off/On | The left half folded onto the right |
| S10 | Palette Hot/Cold | Hot hues (purple .. orange) mapped to violet .. cyan |
| S11 | Source Video/Osc | Osc: a drifting diamond lattice into the camera path |
| P12 | Pyramid | Size 0.25x (a jewel) .. the photo .. 2.5x (a tunnel of bricks; the corners still show) |

Switch strength (pixels changed by more than 8 at the defaults): S7 48.4 %, S8 21.5 %, S9 41.9 %,
S10 79.6 %, S11 66.9 %.

**Presets:** Photo, Tunnel, Jewel, Ziggurat, Cold Smear, Big Bricks.

## Motion
Parabolic LFOs, 16-bit phase = increment x field count, phase 0 at power-up (the first frame is the photo).
Nothing re-randomises per field: hashed elements hold, scroll or roll.

| LFO | Target | Period | At K5 358 | At K5 1023 |
|---|---|---|---|---|
| 0 | Pyramid breath (P12 domain) | 40.5 s | +-89 counts | +-255 counts |
| 1 / 2 | Cloud drift, figure 8 | 29.6 / 14.8 s | +-33 px / +-16 lines | +-95 px / +-47 lines |
| 3 | Ring travel | 24.9 s | +-0.17 ring | +-0.5 ring |
| 4 | Brick scroll | 19.2 s | +-1.4 bricks | +-4 bricks |
| 5 | Wall / comb crawl | 17.1 s | +-0.35 stripe | +-1 stripe |
| 6 | Zigzag run | 14.0 s | +-0.7 period | +-2 periods |
| 7 | Bar roll and edge | 11.2 s | +-45 lines | +-128 lines |
| 8 | Glow width, hole level | 10.4 s | +-22 px | +-64 px |
| 9 | Palette offset | 20.2 s | +-2.8 eighths | +-1 level |

## Video
- **Geometry only.** No camera value reaches a palette address, a level or an ink step. A black or flat input
  changes nothing at any K6.
- **Signal.** 8-px cells of (Y >> 2) - 16 (Osc: the lattice) minus the last field's mean, clipped at +-640 per
  cell, x kq / 128 with kq = (K6 + 3072) K6 >> 15 (26 / 56 / 127 at 25 / 50 / 100 %).
- **Poles.** One vertical pole per cell, 1/16 per line (SD 1/8 per field line), its step clamped to +-1 bend
  unit per line (SD +-4); a field's first line loads it and shows the TOP store. Pixel side: the cell 5 ahead
  (40 px read-ahead), one pole 1/16 per pixel, its registered step clamped to +-0.5 bend unit per pixel at 1080
  (+-1 at 720p / SD). The clamps are the slew limit: bands pinch, never cross.
- **Terms** (b = the bend in virtual px): pyramid field d - b (core, skirt, glow); ring phase - b (K1 octave);
  x warp x - b (wall edges, bar ends, smear start); stripe phases - 0.76 b; comb top + b / 2; blob radii + b / 4,
  + 2 b, + b / 8; the scan-bar table read per pixel at y - b / 2 (a Rutt-Etra-style wave).
- **K6 on bear.png** (720p model): peak bend 16 / 35 / 79 virtual px at 25 / 50 / 100 %; 48.8 / 56.9 / 66.0 %
  of pixels change by > 8 (Osc 66.9 %); slope at most 0.67 per virtual px (1080p x 0.5 / y 1.0, NTSC x 0.5 /
  y 0.9); no new inks. Lag: 720p x -8 px, y 30 virtual lines; 1080p x +16 px, y 22; NTSC x -4 px, y 27.
- **Reading.** At 50-100 % the head shows in parts: the scan bars bump over the right ear, the wall stripes
  compress along the left side of the head, the pyramid apex flattens under the crown; the left ear and right
  cheek do not read. No interior shading (the ring contours wobble with the muzzle, the glow ramp moves).
- **Edges.** The waved scan bars break into displaced segments even at 25 % (thin strips 41 against 3 at K6 0,
  720p; 11 / 15 / 51 at 1080p for 25 / 50 / 100 %); edge steps p99.9 24 px per line at 25 % (K6 0: 12.7, from the
  zigzags and bricks).

## Engine
- **Contracts.** Generated avid (hsync parity kept); one latency (23); vblank = no avid for 1024 clocks;
  field_n unused; virtual 1080-line coordinates from the timing ID.
- **Size.** Standalone 3,407 LUT / 2,858 FF / 1,405 CARRY / 24 EBR (estimate 6,876; routed 6,578-6,595).

## Status
- **Build.** router1, 2026-12-05 (v0.2.0):
  `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh citadel`

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 85.60 | 1 |
  | SD Analog | 77.87 | 1 |
  | HD HDMI | 76.57 | router2 seed 34 (installed after the build; the builder's router1 seed 1 gave 77.24) |
  | SD HDMI | 86.87 | 1 |
  | HD Dual | 84.85 | router1 seed 12 (installed after the build; the builder's seed 1 gave 89.65) |
  | SD Dual | 85.93 | 1 |

  - 6,578-6,595 / 7,680 LC (86 %), 24 / 32 EBR (one more than v0.1.0: the per-pixel bar-table read), latency 23,
    iceunpack OK x6.
  - out/rev_b/ron/heirloom/citadel.vmprog. scan.py: # 0 files, 0 sites. dupin: 0.
  - The first v0.2.0 build missed timing (HD 65-69 MHz): each camera pole did subtract, clamp and add in one clock
    (19 logic levels). Both poles now register their clamped step.
- **HD placements (orchestrator, after the build).** From the placement screen (75 HD HDMI routes, 55 timing-clean):
  - HD HDMI ships router2 seed 34 (76.57 MHz; encoder HSYNC-to-clock +1.05 ns, data <= -0.82 ns), the only
    placement inside the usual +1.0..+2.3 ns window: `.heirloom_work/skew_tools/install.sh citadel router2 34 hd_hdmi`.
    The builder's router1 seed 1 (77.24 MHz) sat at +0.14 ns. HD HDMI is this version's slowest config (2.3 MHz
    of margin); v0.1.0 had 88 MHz there.
  - HD Dual ships router1 seed 12 (84.85 MHz, HDMI data <= -0.64 ns; the builder's seed 1 had data up to +0.08 ns):
    `.heirloom_work/skew_tools/install.sh citadel router1 12 hd_dual`.
  - A plain rebuild gives seed 1 again: re-run the two install lines (the routed bitstreams are kept in
    .heirloom_work/rb_citadel/skew/out/; router2 does not reproduce a route exactly).
- **Model check.** imodel.py vs GHDL, 0 px on 13 frames: 720p decimation 1 default black, Osc, bear K6 25 / 50 /
  100 %, S7, S8, S9 with the bear, K5 100 % at +30 s with the bear; NTSC decimation 1 and 1080i decimation 2, both
  fields.
- **Regression.** Black input against v0.1.0: 0 px at any K6.
- **History.** v0.1.0 (2026-12-04) shaded each brick with the camera picture (a mosaic of the image); Ron's rule is
  that the camera bends the drawing and never shows the image, so v0.2.0 removed that path. The v0.1.0 vmprog is
  kept in .heirloom_work/p4/v010_vmprogs/.
- **Hardware.** Not flashed.

## Deviations and cuts
- **Glitch.** Redrawn as a clean brick mosaic (per-brick holds, row offsets, a hash level), not the photo's
  pixel corruption.
- **Clouds.** Three soft blobs; the photo's exact cloud outlines are approximated.
- **Bars.** A fixed seeded table, 4-19 lines thick (canvas).
- **Palette.** A 16-level brick ramp and 11 inks with 8 tone steps each.
- **Ranges.** K1 0.4x..4x and K2 0.5x..4x (the smallest brick is 12 x 4 px; the plan's 8 x 3 is too fine for the
  output filter).
- **Camera.** Geometry only since v0.2.0. The subject's outline reads only where it crosses the scan bars, the left
  wall and the pyramid apex. A per-course brick slide was planned and cut on the size estimate (the routed design
  has about 300 LC more room than the estimate said). The 720p scan bars are 2.7 lines, so their displaced
  segments count as thin strips at any K6.
- **SD.** Only the 4:3 photo area, line-doubled fields; bricks 1.8 field lines tall (0.9 at K2 0 %); the
  thinnest bars about 1 field line; the zigzag tips alias.
- **720p.** The thinnest bars are 2.7 lines.
- **Interlace.** field_n is ignored: 1080i and 480i are line-doubled, with no comb.
- **Frame rate.** Motion is per field: 5/6 as fast at 50 Hz, slower at 24p / 25p.
- **Colour.** Hues authored in the hardware convention; not yet checked on hardware.

## v0.2.1: stock LZX SDK rebuild (2026-12-05)

- Latency 23 -> 24 clocks: 1 IO-align pad stage after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 89.20 / 77.87 / 80.17 / 78.77 MHz (analog / HDMI / dual / standalone), max 6,498 LC. Not yet flashed on the new core.
