# Citadel — a hot-pink brick pyramid of diamond rings, a striped wall, rolling scan bars and zigzag clouds with black holes

**v0.1.0 (Heirloom photo set 2, program 8, 2026-12-04): built, timing-closed, NOT flashed.** Redraws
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
  K1 / K2 / K4 / P12 exponents and products, the blob starts, k6^2 and the camera mean (51 slots).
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
| 1 | Pyramid | diamond field; core d < S, skirt d < 2.2 S on the lower half | P12 S7 S9 K5 |
| 2 | Rings | d in ring units: base level per ring, outline +2 levels | K1 S7 K5 K6 |
| 3 | Bricks | sample-and-hold mosaic, staggered rows, hash level, row offsets | K2 K5 K6 |
| 4 | Wall | stripes left of a widening edge (a right wall when wide) | K3 K5 |
| 5 | Comb | striped band along the bottom | K3 K5 |
| 6 | Clouds | three soft blobs: zigzag stripes, blue fringe, purple halo, black hole | K4 K5 K6 |
| 7 | Scan bars | 512-line table, rolling, right of a sloping edge | S8 K5 |
| 8 | Glow | grey ramp outside the upper flanks | P12 K5 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Rings | Ring pitch 0.4x .. 4x (63 px at 50 % = the photo) |
| K2 | Bricks | Brick size 0.5x (12 x 4 px) .. 4x (24.3 x 8.1 at 50 %) |
| K3 | Wall | Wall width and comb height: none .. the photo .. walls meeting the pyramid |
| K4 | Zigzag | Zigzag depth and band height: straight stripes .. the photo .. a full period |
| K5 | Motion | Depth of the ten-LFO bank, default 35 % |
| K6 | Camera | Square law, default 100 %. TONE shades the bricks (eighths of a level, held per brick); BEND pushes the rings and the clouds. 0 = the black-input picture |
| S7 | Rings Diamond/Terrace | Terrace: d = max(\|x\|, K): square terraces |
| S8 | Bars Scan/Smear | Smear: bar lines drag the last brick colour across, right of the widest flank |
| S9 | Mirror Off/On | The left half folded onto the right |
| S10 | Palette Hot/Cold | Hot hues (purple .. orange) mapped to violet .. cyan |
| S11 | Source Video/Osc | Osc: a drifting diamond lattice into the camera path, 2x gain |
| P12 | Pyramid | Size 0.25x (a jewel) .. the photo .. 2.5x (a tunnel of bricks; the corners still show) |

Switch strength (pixels changed by more than 8 at the defaults): S7 48.4 %, S8 21.5 %, S9 41.9 %,
S10 79.6 %, S11 93.3 %.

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
- **Cells.** 8-px luma cells ((Y >> 2) - 16) x k6^2 / 64 in a 1-EBR line store.
- **TONE.** 1/2-per-line vertical + 1/4 horizontal pole, minus the previous field's mean; 1.5 |t| eighths of a
  level (Video 0.75), capped at 63. Each brick holds the value at its first pixel.
- **BEND.** 1/32-per-line vertical + 1/16 horizontal pole: rings + 4 b (Video 2 b), clouds + b (Video b / 2).
  On bear.png at 100 %: ring push peak 41 virtual px (0.66 ring); cloud flanks 7 / 8 / 33 px; edges step
  at most 2 px per line (as at K6 0).
- **K6 on bear.png** (1080p model): 25 % changes 18.3 % of pixels by > 8; 50 % 66.7 %; 100 % 92.4 %. At 100 %
  the face reads clearly as a brick mosaic inside the pyramid; 25 % is hard to see by eye.
- A field's first line has no line above: from its fourth cell on it reads its own new states three cells back
  (32 px lag); its left 24 px keep the previous field's bottom-line states.

## Engine
- **Contracts.** Generated avid (hsync parity kept); one latency (23); vblank = no avid for 1024 clocks;
  field_n unused; virtual 1080-line coordinates from the timing ID.
- **Size.** Standalone 3,368 LUT / 2,892 FF / 1,426 CARRY / 23 EBR (estimate 6,861).

## Status
- **Build.** router1, 2026-12-04:
  `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh citadel`

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 90.10 | router1 seed 10 (installed after the build; the builder's seed 1 gave 84.45) |
  | SD Analog | 90.56 | 1 |
  | HD HDMI | 88.32 | router1 seed 6 (installed after the build; the builder's seed 1 gave 87.61) |
  | SD HDMI | 88.81 | 1 |
  | HD Dual | 82.73 | 1 |
  | SD Dual | 81.19 | 1 |

  - 6,595-6,616 / 7,680 LC (86 %), 23 / 32 EBR, iceunpack OK x6.
  - out/rev_b/ron/heirloom/citadel.vmprog. scan.py: # 0 files, 0 sites. dupin: 0.
- **HD HDMI placement (orchestrator, after the build).** The shipped HD HDMI bitstream is router1 seed 6
  (88.32 MHz; encoder HSYNC-to-clock +1.41 ns, data <= -0.70 ns), inside the usual +1.0..+2.3 ns window, installed
  with `.heirloom_work/skew_tools/install.sh citadel router1 6 hd_hdmi`. The builder's own placement (seed 1,
  87.61 MHz) sat at +0.21 ns. A plain rebuild gives seed 1 again: re-run the install line (the routed bitstream is
  kept in .heirloom_work/rb_citadel/skew/out/). Five of 78 routed placements were in the window.
- **HD Analog placement.** Ships router1 seed 10 (90.10 MHz, HDMI-side data <= -0.74 ns; the builder's seed 1 had
  data up to +0.63 ns): `.heirloom_work/skew_tools/install.sh citadel router1 10 hd_analog`.
- **Model check.** imodel.py vs GHDL, 0 px differ:
  - 720p decimation 1: default, Osc, bear.png K6 25 / 50 / 100 %, P12 0 / 100 %, K5 100 %, motion +10 / +30 s
    at K5 35 % and 100 %.
  - Decimation 2: S7, S8, S9, S10, S11.
  - NTSC decimation 1 and 1080i decimation 2, both fields.
- **Hardware.** Not flashed.

## Deviations and cuts
- **Glitch.** Redrawn as a clean brick mosaic (per-brick holds, row offsets, a hash level), not the photo's
  pixel corruption.
- **Clouds.** Three soft blobs; the photo's exact cloud outlines are approximated.
- **Bars.** A fixed seeded table, 4-19 lines thick (canvas).
- **Palette.** A 16-level brick ramp and 11 inks with 8 tone steps each.
- **Ranges.** K1 0.4x..4x and K2 0.5x..4x (the smallest brick is 12 x 4 px; the plan's 8 x 3 is too fine for the
  output filter).
- **Camera.** The changed-pixel mask has 1-3 px runs where BEND moves an edge by 1-3 px or a brick's tone
  edge falls near a stripe edge; the camera's own cells are at least 12 x 4 px.
- **SD.** Only the 4:3 photo area, line-doubled fields; bricks 1.8 field lines tall (0.9 at K2 0 %); the
  thinnest bars about 1 field line; the zigzag tips alias.
- **720p.** The thinnest bars are 2.7 lines.
- **Interlace.** field_n is ignored: 1080i and 480i are line-doubled, with no comb.
- **Frame rate.** Motion is per field: 5/6 as fast at 50 Hz, slower at 24p / 25p.
- **Colour.** Hues authored in the hardware convention; not yet checked on hardware.
