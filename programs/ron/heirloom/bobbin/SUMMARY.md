# Bobbin — black turned bulbs on blue posts, almond eyes and dashed ladders

**v0.3.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron, 2026-12-15: no per-program review;
the BRIEF's rules decide). The set's standard (K4 motion, K5 Palette, K6 Camera at 100 %, S11 default Osc), with the
old Columns knob moved to the freed S10.
| Was (v0.2.0) | Now (v0.3.0) |
|---|---|
| S10 Palette Cream / Night | **K5 Palette**, 10 steps: Photo (= the old Cream) / Night (= the old Night: black ground, cream and dark inks swapped) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Motion (LFO depth, default 358) | **K4 Motion** (moved, same law, glide and default). Name kept, not "Speed": it is the depth of the nine fixed-period LFOs (0 = still), not a rate, as on steeple / chicane / coronet / cabana, and the draft keeps it |
| K4 Columns (bipolar knob, default 512) | **S10 Columns Photo / Narrow**: Photo = the old knob at 512 (1x, the default picture unchanged); Narrow = the old knob at 128 (spread 0.70x about the eye axis): the stripes gather round the eye (tile u ~233..686 px instead of 135..782) and cream margins open between them and the bulbs. The value goes through the knob's own glide (`s_g4`) and the column-spread LFO still rides on it (128 keeps the LFO unclipped even at Motion 100 %, which 0 would not). Narrow rather than Wide: at 1.4-1.6x the rail and the pinched bands slide under the posts and bulbs, which would hide most of K3 Pinch. Not a pair (pairs.txt has no bobbin line) and not a fold (no other control sweeps the spread), so the BRIEF's two-way switch |
| K6 Camera, default 1023 | unchanged |
| S11 Source, default Video | **S11 Source, default Osc** (TOML; no preset set S11, and no preset pair relied on Video) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the Osc lattice no longer lurches every 256 fields (same drift speed; `s_ot` has no other use) |

**Presets.** Night Lathe: S10 Night -> **K5 154** (Night, step 1's centre). Barber Run: K5 Motion 640 -> **K4 640**.
Diamond Pinch: K4 Columns 700 -> **S10 Photo** (nearer 512 than 128; written explicitly). Photo, Wide Eyes and
Straight Posts set none of the moved controls. All six follow the new defaults otherwise (Palette Photo, Columns
Photo, Source Osc).

**The shared palette steps (2..9)** are the yolk v0.4.0 block: `C_KPAL` (512 x 16, 2 EBR) from the `kpal_snippet`
pasted unchanged into `bobbin.py`, emitted with `post13` (luma 13/16 comes after it), read between the compose and
the output conditioning (address, table, fabric copy, select). They recolour the finished Photo picture by tone band
and warm / cool. The program's own 512 x 32 blend palette is indexed by (night, ink, overlay ink, alpha), so eight
more palettes there would cost far more than 2 EBR; the shared steps use the standard block. K5 is decoded as in
yolk (`s_k5p` = knob x 10, step = bits 13..10, eighth-step hysteresis, both ends excepted; default label index 0,
so no load-time index rule), with the BRIEF's one improvement: the Night and shared-on flags are set from the NEW
step in the same field it latches (no one-field flash of Gold when turning back to Night). Black off the generated
avid; the chroma box's snap-back history now follows the palette stage's avid.
**Latency 24 -> 28** in every mode (`C_LAT` 24 -> 28 for the syncs and the generated avid, output gate
`s_gav_sr(22)` -> `(26)`, `processing_delay_clks` 28).
Cost (standalone synthesis against HEAD): LUT 3570 -> 3626 (+56), DFF 2662 -> 2838 (+176), CARRY 1438 -> 1464
(+26), EBR 16 -> 18. `emulate_transparency` 0; dupin 0 (HD HDMI netlist).
Build (stock flow, router1, 8 configs): HD Analog 83.17 / HD HDMI 79.27 / HD Dual 80.04 / HD Standalone 83.76 MHz,
SD Analog 85.93 / SD HDMI 83.03 / SD Dual 83.27 / SD Standalone 81.28 MHz; 6,730-7,002 LC (88-91 %), 18 EBR on
HD Analog (22 on SD Dual). HD Standalone took 355 s: seed 1 was killed at 300 s and the stock fallback seed 2
routed it (the core's own `sync_out_gen` self-add, CLAUDE.md); every other config on seed 1. iceunpack OK x8;
`program_config.bin` identical to a fresh converter run. HD HDMI line-risk reading (record only, builder's seed 1):
router1 s1 79.27 MHz | HDMI HSYNC-clk -0.10 ns, data -3.22..-1.83 ns (analog side HSYNC +1.42, data -0.22..+1.64).
The v0.2.0 hand-installed HD placements (HD HDMI router1 seed 20, HD Analog seed 2) are gone with the stock rebuild.
vmprog `out/rev_b/ron/heirloom/bobbin.vmprog` (608,596 bytes); v0.2.0 archived as
`out/rev_b/ron/_archive/heirloom_2026-12-15/bobbin_v0.2.0.vmprog`.

**v0.2.0 (Heirloom photo set 2, program 6; camera rework 2026-12-05): built, timing-closed, NOT flashed.** The
camera now only bends the drawing; the picture itself is never shown (v0.1.0, 2026-12-04, toned every ink with it).
Redraws
photos/WIN_20221124_23_13_07_Pro.jpg (1920 x 1080 = the canvas). Presets are hand-written placeholders.
Design: programs/ron/heirloom/PLAN2.md, section 7. Working files: .heirloom_work/rb_bobbin/ (notes.md).

## Reading of the photo
- 2-D tiling: 948 px across (u = (x - 520) mod 948; bulb axis u = 0, eye axis u = 462); 522 lines down, mirrored at
  the bulb rows y = 7 + 522 k; eye row 6 lines above each mirror line.
- Inks: cream, maroon, black-olive, blue, olive, yellow, magenta, red (hardware YUV in bobbin.py).
- Bulbs: half-width 141 .. 0 px over 196 lines (measured profile), soft 28 px; posts 84 px half-width, 21 px left.
- Eye: half-length 272 px, half-height 74.5 lines, parabolic lids; pupil 62 px at dx +19; blue arrowheads
  apex 240 / base 310 px.
- 15 column edges per tile: pinched bands (x 255..354, cos^2 profile), stepped rail (x 655..720), chevrons
  at the eye row; ladders 24 / 48 / 96 lines (halved within 72 lines of an eye row); blue bars yf < 100 + |dx|/4.
- Base stack: posts black from y 700, magenta from 840; bulbs red from 790, blue from the level (985).
- Agreement (same ink label): whole frame 63.7 % (model at 1080p), 78.6 % over the tile x 233..1181. The photo is
  only partly periodic; the replica repeats one good tile.

## What it does
The columns are redrawn as 16 regions per tile (solid, ladder, two-bit quad, or bar), with eye-zone and lens
variants. The bulbs, posts, lens, pupil and arrowheads sit on top, blended through a 512-entry palette. The camera
only bends the drawing: it slides every element sideways, swells and narrows the bulbs, and opens and closes the
eyes. Everything moves at K5 35 %.

## Elements
| # | Element | Parameters | Moved by |
|---|---|---|---|
| 1 | Bulbs | measured profile x Lathe, soft 28 px; Diamond: straight taper | P12, bead LFO, camera width latch + warp, S7, S8 |
| 2 | Posts | 84 px, blue / black / magenta by height | S10, stack, camera warp |
| 3 | Base stack | black block, magenta band, red mound, blue slab | level LFO (+-45 lines at 35 %) |
| 4 | Eye | lens or diamond lids, 4 slices, pupil, arrowheads | K1, blink + pupil LFOs, camera lid term + warp, S8 |
| 5 | Ladders | 24 / 48 / 96-line dashes, duty 1/2 | K2, two opposed run LFOs, camera warp, S9 |
| 6 | Rail | stepped pinch edges at x 655..720 | K3, pinch LFO, camera warp |
| 7 | Pinched bands | cos^2-pinched edges at x 255..354 | K3, pinch LFO, camera warp |
| 8 | Bars / columns | 15 edges, merged to >= 12 px regions | K4, spread LFO, camera warp |

## Controls
| Control | Name | What it does |
|---|---|---|
| K1 | Eye | lid half-height 6 .. 76 (photo) .. 271 lines, exponential; pupil follows |
| K2 | Ladders | ladder pitch 0.35x .. 2.8x, exponential glide |
| K3 | Pinch | bipolar: bands and rail bowed out .. straight .. photo .. 3x deep, with the chevrons |
| K4 | Columns | bipolar: column edges spread 0.63x .. 1.6x about the eye axis |
| K5 | Motion | depth of the nine LFOs (default 35 %) |
| K6 | Camera | default 100 %. Geometry only; 0 = the black-input picture. Gain (3 K6 + K6^2/1024)/64 on the smoothed picture minus the field mean: one tap slides every element sideways (peak 17 / 38 / 80 virtual px on bear.png at 25 / 50 / 100 %), sets each bulb's width (x 1/2 .. 3/2, bright swells) and opens the eyes where bright, narrows them where dark |
| S7 | Tiling | Mirror (photo) / Run: sawtooth rows, teardrop bulbs, half eyes |
| S8 | Lids | Lens / Diamond: straight lids, twice as tall and longer, faceted bulbs |
| S9 | Dashes | Rungs / Barber: diagonal dashes |
| S10 | Palette | Cream / Night: black ground, cream and dark inks swapped |
| S11 | Source | Video / Osc: a drifting 2-D triangle lattice bends the drawing in place of the camera |
| P12 | Lathe | 0 straight black posts .. 50 % photo .. 100 % bulbs swell until they meet at the eyes |

Switch strength (pixels changed at the defaults): S7 60.6 %, S8 19.6 %, S9 19.5 %, S10 95.1 %, S11 60.2 %.

## Motion (60 Hz fields; spans at K5 35 % / 100 %)
- Bead travel up the columns: 19.2 s, +-45 / +-128 lines.
- Ladder runs, even regions: 14.0 s. Odd regions, opposite direction: 11.1 s. Both windowed and pinned at the
  folds and the eye zone (the first version left 1-line slivers in 70 of 80 motion frames; now none).
- Blink (K1 +-90 / +-256 counts): 17.1 s.
- Pupil tracking: 10.4 s, +-45 / +-128 px.
- Pinch breath (K3 +-90 / +-256): 24.8 s.
- Column spread (K4 +-45 / +-128): 29.5 s.
- Mound level: 40.5 s, +-45 / +-128 lines. U tint at the same rate, +-22 / +-64 codes; V tint 20.2 s.

## Video
The camera only bends and reshapes the drawing. No camera value reaches an ink, a level, a blend or a threshold,
so the picture itself never shows, and a black or flat input gives the v0.1.0 picture bit for bit.
- **Signal:** camera luma in 8-px cell sums. Each cell has one vertical one-pole (1/16 per line at 1080p and 720p,
  1/8 at 1080i, 1/4 at SD: 15-24 virtual lines; 256 x 16 block RAM). A horizontal one-pole (1/32 per px at 1080,
  1/16 at 720p and SD) reads the cells 4 (2) ahead, so the sideways lag cancels. The previous field's mean is
  subtracted.
- **Gain (K6):** (3 K6 + K6^2/1024)/64 = 0 / 13 / 28 / 63 at 0 / 25 / 50 / 100 %. One tap T = signal x gain / 32,
  clipped to +-80 virtual px, drives three things:
  - **Warp:** every x-driven element slides sideways by T through a tracker that moves at most 1 px every other
    pixel, so no edge overtakes another (no folds, no order swaps).
  - **Bulb width:** each bulb's half-width x (1 + T/256), between 1/2 and 3/2, latched where the line crosses the
    bulb's axis and used from the next line. Bright picture swells a bulb, dark narrows it.
  - **Lids:** the lens opens by T/2 (T/4, T/8 on tall lids) where the picture is brighter than the mean and closes
    where it is darker.
- **Push on bear.png** (model, 720p / 1080p): warp peak 16.5-17 / 37.5-38 / 79.5-80 virtual px at K6 25 / 50 /
  100 %; bulb half-width +-17.5 / 37.5 / 69; lids +-17 / 37 / 80 units. 35 / 48 / 63 % of pixels change by more
  than 8 codes.
- **Smoothness:** at 25 % the warp moves at most 1 px between lines (except field line 0 at the left edge); bulb
  widths step at most 3-3.5 px per line at 25 %, 4.3-5 px at 100 %. No new hard inks; specks 4 / 6 / 19 per frame.
- **On bear.png:** at 100 % the left bulb swells into a dark mass along the left cheek and jaw, and the ladders on
  the right bend into a jagged contour along the right side of the head; the ears are weak bulges; the forehead
  (close to the mean) does not show. At 50 % the same contours are there but read only beside the input.
- **Osc** replaces the camera with a drifting 2-D triangle lattice (60 % of pixels changed at the defaults).

## Engine
- **Field sequencer** (vblank): one serial multiplier runs the shared glide, nine LFOs, the field constants and the 15 spread edges.
- **Per-line engine** (same multiplier, computing the next line): the fold, bulb width, lid, pupil, pinch products and windowed ladder runs. It merges the 15 edges into a two-bank edge list with a 12 px minimum width, and after each line's active part computes the two camera bulb widths.
- **Pixel path:** a one-comparator column walker and per-pixel accumulators, with no per-pixel multiply. ROMs hold the lids, the patterns and a 512 x 32 blend palette. The camera keeps one vertical pole per 8-px cell in a 256 x 16 block RAM (plus a copy of the field's first line), one horizontal pole and a slope-limited warp tracker.
- **Coordinates:** virtual 1080-line coordinates from the timing ID.
- **Output conditioning:** chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 x 13/16, blanking gate. Latency 24.

## Status
- **Build.** v0.2.0, router1, 2026-12-05:
  `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh bobbin`

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 83.35 | 2 (installed after the build; the builder's seed 1 gave 78.04) |
  | SD Analog | 80.32 | 1 |
  | HD HDMI | 79.50 | 20 (installed after the build; the builder's seed 1 gave 77.07) |
  | SD HDMI | 81.28 | 1 |
  | HD Dual | 78.32 | 1 |
  | SD Dual | 79.69 | 1 |

  - 6,880-6,893 / 7,680 LC (90 %; v0.1.0 was 6,812-6,842), 16 / 32 EBR (v0.1.0: 23), latency 24, iceunpack OK x6.
  - out/rev_b/ron/heirloom/bobbin.vmprog. scan.py: # 0 files, 0 sites. dupin: 0.
- **HD placements (orchestrator, after the build).** Screen of 76 HD HDMI routes (41 timing-clean), 16 HD Analog
  and 12 HD Dual: .heirloom_work/rb_bobbin/skew/. The v0.1.0 installs (HD HDMI router1 seed 40, HD Analog seed 3)
  were for the old netlist and no longer apply.
  - HD HDMI ships router1 seed 20 (79.50 MHz; encoder HSYNC-to-clock +1.24 ns, data <= -1.01 ns), inside the usual
    +1.0..+2.3 ns window (v0.1.0 had no usable placement in it). The builder's seed 1 sat at -1.03 ns. One other
    placement was in the window (router1 seed 24, +1.30 ns, data <= -0.65 ns, 77.78 MHz).
  - HD Analog ships router1 seed 2 (83.35 MHz; HDMI-side HSYNC -2.11 ns, data <= -0.89 ns); seed 1 had only
    -0.55 ns of data margin.
  - HD Dual keeps the builder's seed 1 (HDMI-side HSYNC -2.49 ns, data <= -1.42 ns).
  - A plain rebuild gives seed 1 again: re-run `.heirloom_work/skew_tools/install.sh bobbin router1 20 hd_hdmi` and
    `.heirloom_work/skew_tools/install.sh bobbin router1 2 hd_analog`.
- **Model check.** GHDL vs the integer model, 0 px: black default (= v0.1.0), bear K6 25 / 50 / 100 %, Osc,
  S7-S10 with the bear, K5 100 % at field 1802 (720p dec 1); NTSC dec 1 and 1080i dec 2, both fields.
- **Regression.** Black input gives the v0.1.0 frame, 0 px over 34 comparisons: defaults, S7-S10, P12 0 / 100 %,
  K5 at 10 s and 30 s, 1080p and NTSC, each at K6 0 / 25 / 100 %, plus Osc at K6 0.
- **History.**
  - v0.1.0 (2026-12-04): first build. The camera toned every ink (a duotone of the picture, eye slices posterized)
    and pushed the bulb edges. Its vmprog is kept in .heirloom_work/p4/v010_vmprogs/. Its own first build cut hard
    gaps into solids and bulbs; the duotone replaced that.
  - v0.2.0 (2026-12-05): camera rework. The duotone, its state RAM and half the palette are gone; the camera slides
    every element sideways, sets the bulb widths and opens and closes the eyes.
- **Hardware.** Not flashed.

## Deviations and cuts
- More regular than the photo.
- Base stack in every tile, not one tile; it does not move between tiles (its red level rises and falls).
- K2 range 0.35x..2.8x, narrower than the plan's 0.25x..4x.
- S8 Diamond also facets the bulbs, and its lids are twice as tall and longer (a best-fit diamond changed 2.6 %
  of pixels).
- The camera changes no ink and no dash: ladders, rail, bands and bars follow it only through the warp. Per-region
  ladder pitch, dash duty, post width and a warp-following Barber (S9 uses the unwarped tile x) were left out for
  the LC budget.
- Where the camera pushes a soft overlay edge steeply, its blend steps can run 1-3 px wide (12 / 21 / 31 px on
  bear.png at 25 / 50 / 100 %, none on black input).
- The camera follows the picture's departure from the field mean, so mid-grey areas (the bear's forehead) do not bend.
- K1 0 % is a thin slit.
- Field line 0 takes the previous field's first-line camera values (one field late on moving input); in the first
  75 px the warp can step 2 px (720p) / 4 px (1080p) between lines 0 and 1.
- 720p is the same picture as 1080p; the camera smoothing is 24 virtual px across at 720p, 32 at 1080p and SD. SD
  shows the centre 4:3, about 1.5 tiles.
- Nothing cut. The trims (dead tint clamp, phase LSBs past the line engine) are invisible.
