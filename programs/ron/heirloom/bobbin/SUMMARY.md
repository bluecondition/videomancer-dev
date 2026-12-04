# Bobbin — black turned bulbs on blue posts, almond eyes and dashed ladders

**v0.1.0 (Heirloom photo set 2, program 6, 2026-12-04): built, timing-closed, NOT flashed.** Redraws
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
variants. The bulbs, posts, lens, pupil and arrowheads sit on top, blended through a 1024-entry palette (blend +
camera duotone). Everything moves at K5 35 %.

## Elements
| # | Element | Parameters | Moved by |
|---|---|---|---|
| 1 | Bulbs | measured profile x Lathe, soft 28 px; Diamond: straight taper | P12, bead LFO, camera bend + duotone, S7, S8 |
| 2 | Posts | 84 px, blue / black / magenta by height | S10, stack |
| 3 | Base stack | black block, magenta band, red mound, blue slab | level LFO (+-45 lines at 35 %) |
| 4 | Eye | lens or diamond lids, 4 slices, pupil, arrowheads | K1, blink + pupil LFOs, camera posterize + lid bend, S8 |
| 5 | Ladders | 24 / 48 / 96-line dashes, duty 1/2, inks toned by the camera | K2, two opposed run LFOs, K6, S9 |
| 6 | Rail | stepped pinch edges at x 655..720 | K3, pinch LFO |
| 7 | Pinched bands | cos^2-pinched edges at x 255..354 | K3, pinch LFO |
| 8 | Bars / columns | 15 edges, merged to >= 12 px regions | K4, spread LFO |

## Controls
| Control | Name | What it does |
|---|---|---|
| K1 | Eye | lid half-height 6 .. 76 (photo) .. 271 lines, exponential; pupil follows |
| K2 | Ladders | ladder pitch 0.35x .. 2.8x, exponential glide |
| K3 | Pinch | bipolar: bands and rail bowed out .. straight .. photo .. 3x deep, with the chevrons |
| K4 | Columns | bipolar: column edges spread 0.63x .. 1.6x about the eye axis |
| K5 | Motion | depth of the nine LFOs (default 35 %) |
| K6 | Camera | default 100 %. Tone (linear + square law) -> a duotone on every ink: per-pixel level held >= 4 lines, lighter partner where bright, darker where dark; eye slices posterized by half the level. Bend (square law) -> bulb edges and lids. 0 = black-input picture |
| S7 | Tiling | Mirror (photo) / Run: sawtooth rows, teardrop bulbs, half eyes |
| S8 | Lids | Lens / Diamond: straight lids, twice as tall and longer, faceted bulbs |
| S9 | Dashes | Rungs / Barber: diagonal dashes |
| S10 | Palette | Cream / Night: black ground, cream and dark inks swapped |
| S11 | Source | Video / Osc |
| P12 | Lathe | 0 straight black posts .. 50 % photo .. 100 % bulbs swell until they meet at the eyes |

Switch strength (pixels changed at the defaults): S7 60.6 %, S8 19.6 %, S9 19.5 %, S10 95.1 %, S11 38.1 %.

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
Camera luma goes into 8-px cell sums held in a 256 x 32 cell RAM.
- **Tone:** 1/4 per line, 1/4 per px, gain (K6/16 + K6^2)/2 (x0.3 at K6 25 %, x0.7 at 50 %, x2 at 100 %), held per
  pixel as sign + 8 levels (state RAM 2048 x 6; a level lasts >= 4 lines). Each ink mixes up to 7/8 toward a
  partner: maroon to cream, black to blue, olive and red to yellow. No dither, no gaps.
- **Bend:** 1/32 per line, 1/32 per px, scaled by K6 squared. Peak bulb-edge push on bear.png is 38 virtual px,
  with steps of 2 px or less between lines.
- Both are measured against the previous field's mean.
- **On bear.png:** at K6 100 % the head outline, ears, eyes, nose and muzzle read at thumbnail size; 25 % is faint,
  smooth shading.
- **Thin runs** (model, K6 25 / 50 / 100 %): tone-made bands are never under 4 lines. Where a tone contour passes
  1-3 lines from a dash, bar, bulb or lid edge, the shape edge clips the band (859 / 3,862 / 8,168 column-runs,
  each one level step).
- **Osc** replaces the camera with a drifting 2-D triangle lattice.

## Engine
- **Field sequencer** (vblank): one serial multiplier runs the shared glide, nine LFOs, the field constants and the 15 spread edges.
- **Per-line engine** (same multiplier, computing the next line): the fold, bulb width, lid, pupil, pinch products and windowed ladder runs. It merges the 15 edges into a two-bank edge list with a 12 px minimum width.
- **Pixel path:** a one-comparator column walker and per-pixel accumulators, with no per-pixel multiply. ROMs hold the lids, the patterns and a 1024 x 32 blend + duotone palette; the tone's held level sits in a 2048 x 6 state RAM.
- **Coordinates:** virtual 1080-line coordinates from the timing ID.
- **Output conditioning:** chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 x 13/16, blanking gate. Latency 24.

## Status
- **Build.** router1, 2026-12-04:
  `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh bobbin`

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 82.49 | router1 seed 3 (installed after the build; the builder's seed 1 gave 75.68) |
  | SD Analog | 68.80 | 1 |
  | HD HDMI | 78.50 | router1 seed 40 (installed after the build; the builder's seed 1 gave 77.27) |
  | SD HDMI | 85.70 | 1 |
  | HD Dual | 81.35 | 1 |
  | SD Dual | 82.64 | 1 |

  - 6,812-6,842 / 7,680 LC (89 %), 23 / 32 EBR, iceunpack OK x6.
  - out/rev_b/ron/heirloom/bobbin.vmprog. scan.py: # 0 files, 0 sites. dupin: 0.
- **HD placements (orchestrator, after the build).** From the placement screen (77 HD HDMI routes, 21 of them
  timing-clean; HD HDMI is this program's tight config):
  - HD HDMI ships router1 seed 40 (78.50 MHz; encoder HSYNC-to-clock +0.20 ns, data <= -1.25 ns):
    `.heirloom_work/skew_tools/install.sh bobbin router1 40 hd_hdmi`. The builder's seed 1 sat at -1.24 ns.
  - Only one placement was inside the usual +1.0..+2.3 ns window: router2 seed 40 (+1.05 ns), but it closes at
    74.28 MHz, 0.03 MHz above the pixel clock, so it is not shipped. It is packed as a spare to try if HD HDMI
    misbehaves: .heirloom_work/rb_bobbin/skew/bobbin_v010_spare_hd_hdmi_router2_s40.vmprog.
  - HD Analog ships router1 seed 3 (82.49 MHz), because the builder's seed 1 was thin at 75.68:
    `.heirloom_work/skew_tools/install.sh bobbin router1 3 hd_analog`.
  - A plain rebuild gives seed 1 again: re-run the two install lines (the routed bitstreams are kept in
    .heirloom_work/rb_bobbin/skew/out/).
- **Model check.** GHDL vs the integer model, 720p dec 1, 0 px: bear K6 25 / 50 / 100 % and Osc on the final RTL;
  black default, P12 0 / 100, S9 Barber, motion at field 602, K5 100 % at field 1802 on the build before the camera
  rework (the model shows those frames unchanged by it).
- **Review rework.** The first build's tone cut hard gaps into solids and bulbs: stray 1-line hairlines at K6
  25 % and a torn picture at 100 % in which the subject could not be found. The tone is now the duotone above.
- **Hardware.** Not flashed.

## Deviations and cuts
- More regular than the photo.
- Base stack in every tile, not one tile; it does not move between tiles (its red level rises and falls).
- K2 range 0.35x..2.8x, narrower than the plan's 0.25x..4x.
- S8 Diamond also facets the bulbs, and its lids are twice as tall and longer (a best-fit diamond changed 2.6 %
  of pixels).
- The ladders do not take a camera duty (it split dashes into fragments); they carry the picture through their inks.
- K1 0 % is a thin slit.
- Camera tone bands are >= 4 lines, but a shape edge can clip one to 1-3 lines (one level step).
- Field line 0 carries the previous field's bend.
- 720p is the same picture as 1080p. SD shows the centre 4:3, about 1.5 tiles.
- Nothing cut. The trims (dead tint clamp, phase LSBs past the line engine) are invisible.
