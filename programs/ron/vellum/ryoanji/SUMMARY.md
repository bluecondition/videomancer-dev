# Ryoanji (Vellum)

**v0.1.0 built 2026-11-29, not flashed.** Flash `out/rev_b/ron/vellum/ryoanji.vmprog`.

## What it draws

The karesansui dry garden of Ryoan-ji, Kyoto: white gravel raked into long straight parallel furrows, each stone
ringed by concentric furrows, and the straight rake lines running up to the outermost ring and stopping there, as
they do in the real garden. The furrows are four stepped greys per band (white ridge, light flank, dark groove,
light flank), so the gravel reads as relief. Three rounded oval stones at the default, placed asymmetrically
(a large one lower left, a medium one right of centre, a small one upper middle), each a dark grey body with a
lighter rim. The rake flows slowly down the screen, the rings stream out of the stones and the stones creep on slow
orbits, so the ring systems drift into and out of each other.

    stone i   Q = (dx + b dy)^2 + (s dy)^2 (b, s from its aspect and tilt), d = sqrt(A) sqrt(Q) (true distance
              along the minor axis), r_i = d - Rp_i (Rp < 0 while a stone grows in: rings round a point first)
    field     g = min r_i (two ring systems crease where they meet)
    furrows   ring zone g < Z: phase = g / s + ring drift;  outside: phase = (y - yc) / s - rake drift (+ swell)
              the zone's edge is drawn as a groove line, the gardener's outer ring; straight lines end on it
    tone      4 steps a band (Ink 2, Fine a groove line), anti-aliased over one AA unit; stones over the gravel

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | X | pans the whole garden (stones and rake) +-480 virtual px |
| K2 | Y | the same, +-270 virtual px |
| K3 | Scale | furrow spacing 15 .. 85 virtual px, exponential (default 36: 30 bands per screen height); the stones keep their size |
| K4 | Rings | how far the rings reach from each stone before the straight rake takes over: 38 .. 440 virtual px, exponential (default 130: about 3.5 rings). Low = one ring hugging each stone; high = ring systems that fill the garden and crease into each other |
| K5 | Drift | bipolar speed (Hypnos v1.1.0 decode): +-24 counts still, else 2^-12 .. 2^-3.9 band per field; the rake flows down (rate 1), the rings stream outward (3/4), the stones creep (1/6 orbit cycle, opposite way); below centre everything reverses. Default 704 (+38 %): about 0.1 band a second |
| K6 | Camera | camera strength (default 100 %): the luma swerves the furrows (0.75 band per full swing) and engraves them (bright gravel raked wider and lighter, dark gravel deeper, about the picture's mean) |
| S7 | Glide | Off / On (default On): eases X, Y, Scale, Rings, Camera, Stones (1/16 of the gap per field, at least one count, landing exactly, behind a +-1-count hold) and the Drift speed (1/8); Off = this field's knob values |
| S8 | Rake | Straight / Waves: the straight rake becomes a sea swell (seigaiha), 0.45 band deep, 12.6 spacings long, anchored to the garden |
| S9 | Tone | Grey (four stepped greys, dark grey stones with a lighter rim) / Ink (black furrows on white, solid black stones) |
| S10 | Weight | Bold (ridge-and-groove bands) / Fine (only the groove lines, 3 .. 9 virtual px, at least 2.5 video lines, on light gravel) |
| S11 | Source | Video / Osc (the shell's drifting triangle lattice through the same camera path, swerve x 2) |
| P12 | STONES | 0 % = one small stone with its rings; rising, the large and medium stones grow in (rings round a point first, then the stone); 50 % = the three-stone garden (default); past 55 % a fourth stone grows in lower right and all swell; 100 % = four large stones whose ring systems collide and crease |

## Motion

Three per-field accumulators in the engine's register file (Q20, each wrapping exactly one period so nothing ever
jumps), advanced once per field at the vblank-zone start: the rake phase (1 band), the ring phase (1 band, 3/4 of
the rate) and the creep (1 orbit cycle, 1/6 of the rate, the other way). Each stone orbits its home on an ellipse
(30 .. 80 virtual px across, two clockwise, two counter-clockwise, different phases). Speed 2^(ls/64 - 12) band per
field, ls = u + u/16 (u = |K5 - 512| - 24): 1/4096 band per field just past the dead zone to 1/15 band per field at
the ends (capped there, under a quarter step per field). Only Drift at centre stops it.

## Camera

luma -> (Y >> 2) - 16 -> 8-pixel cells -> vertical one-pole per cell in a 12-bit line store (1/16 per line at
1080p, 1/8 at 720p / 1080i / 480p / 576p, 1/4 at 480i / 576i; the first line of a field loads it) -> horizontal
one-pole per pixel (1/8, restarted at each line start from the line above's first cell) -> level L. Two per-field
tables turn L into a band-phase swerve (L x 0.75 band / 255 at K6 100 %) and an engraving: the furrow duty moves by
(L - mean) x 0.8 band / 255, clamped to +-1/4 band (mean = the camera level's running mean over about a frame). A
black input (or K6 0 %) moves nothing: exactly the clean garden. 25 % = a gentle swerve and shading, 50 % = the
picture shows through, 100 % = the subject is recognisable as an engraving in the furrows (bear.png: the head, ears,
muzzle and dark fur read in every tone). Osc substitutes the lattice at the cells' input, with twice the swerve.

## Engine

- Per field: Hardline flute's microcoded engine (via Vellum corolla), started at every zone start from address 0:
  knob holds and glides, the Drift speed and three accumulators, 1 / s (exponential table), the ring reach, the
  stones' presence / swell / radius and creep orbits (an interpolated quarter sine), the four stones' per-field
  constants, the band levels (faded toward the band's mean past 2 px a quarter band), the fill constants; it ends by
  computing line 0. About 6,250 clocks (every real timing allows 14,000+ after the 1,024-clock idle test).
- Per line: the same engine, started at every line start from address 1, computes the NEXT line's rake phase and the
  four stones' DDA start values (Q0, U0) on its serial multiplier: about 550 clocks (SD lines are 858).
- Fills (vblank, after the engine's T0): the swerve and engraving tables (256 each) and the coverage table (512).
- Per pixel (stages 2 .. 35): four metric DDAs; two square-root units, each shared by two stones on alternate pixels
  (the other pixels interpolated: d is smooth, under 1/100 px of error past 10 px from a centre); leading-pair
  normalisation, a 512-entry table with linear interpolation, the distance to the rim; the minimum; the zone, the
  ring or rake phase (one 12 x 10 product), the swell, the swerve, the engraving, the nearest band edge and its
  coverage; the overlay (zone line, rim, body) through a 6-clock block-RAM delay line; luma [1 2 1]/4, 13/16 toward
  black (white 776), the blanking gate. U = V = 512.
- One latency (44) in every mode; generated avid with the shell's parity-locked start; virtual 1080-line coordinates
  (SD shows the centre 4:3).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI pin-skew screen: NO placement in the +1.0..+2.3 ns window was found (NONE shipped not identified); the builder's placement is shipped. See .setwave3_work/skew/ryoanji_rank.txt.
- **Pin-skew re-screen (orchestrator, 2026-11-29, after acceptance).** A wider HD HDMI screen (router1 + router2 seeds 1-60, 117 routes) found in-window placements; installed router2 seed 13 (HSYNC +1.39 ns, data <= -0.99 ns, 86.81 MHz) and repacked the vmprog. Re-run .heirloom_work/skew_tools/install.sh ryoanji router2 13 hd_hdmi after a plain rebuild (it gives the builder's placement again). Screen data: .heirloom_work/rb_ryoanji/skew/ (screen.txt, xrank.txt).

- Built 2026-11-29 through the shared queue with **router1**, every config on **seed 1**. Not flashed.
- Post-route Fmax (the builder's routed figure; every config passed on its first seed): HD Analog 84.26 MHz,
  HD HDMI 88.98, HD Dual 81.89 (HD needs 74.25); SD Analog 89.37, SD HDMI 95.83, SD Dual 84.26. All six bitstreams
  pass iceunpack.
- 6,752 .. 6,768 / 7,680 LC (88 %), 20 / 32 EBR (engine microprogram 4, table ROM 4, register file 2, square-root
  tables 2 x 2, swerve / engraving / coverage tables 3, camera line store 1, overlay delay line 1, swell 1). No
  `emulate_transparency`; dupin: no duplicate-input carries or LUTs (router1-safe). scan.py: 0 sites.
- Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh vellum ryoanji`.
- Timing history: the first build (router1) missed HD Analog on all six seeds (best 60.7 MHz): the overlay's
  region / edge distance sat in one stage (two compares, an abs and two subtracts). Split into a six-stage chain
  (the delay line absorbs it), then the coverage scaling split from its clamp: 72.8 -> 88.4 MHz on seed 1.
- Model = RTL (GHDL, final code): `imodel.py` runs the same microprogram through ryoanji.py's emulator.
  - 720p decimation 1, power-up defaults (Glide On, Drift 704 moving, black input): **0 of 917,444** pixels differ
    against the model after 3 fields (row 0 too). `rtl_default.png`.
  - 480i (`--video-mode ntsc --decimation 1`), both fields, Glide Off / Drift still: **0 of 173,272** each. The same
    picture as HD, its centre 4:3 (`rtl_ntsc.png`).
  - 1080i (`--video-mode 1080i5994 --decimation 2`), power-up defaults after 8 warm-up frames: both captured fields
    equal the model at fields 17 and 18 (0 differing pixels each); consecutive fields differ by 28,985 pixels, so it
    moves exactly as the model (`rtl_mi8.png`). An earlier-code 720p pair (fields 3 and 9) also matched 0 / 0.
  - Source = Osc (720p): 35 of 917,444 differ; bear.png at K6 100 % (720p, the RTL's latched mean level 102):
    76 of 917,444 differ. Both only in the last 17 columns of 4 / 6 rows (the camera path's end-of-line edge,
    where the model's horizontal slew runs past the source line slightly differently); everything else bit-exact.
  - Rasters rendered: 720p (decimation 1), 480i, 1080i (decimation 2). The tester's fake 8-line vblank leaves the
    engine ~5,300 clocks at 480i (the per-field program needs at most ~4,900 since a trim; real SD gives ~14,500),
    so 720p decimation 2 cannot be used for this design (~4,600 clocks there).
- Not verified on hardware: anything. The microcoded engine (flute's) is GHDL-verified here and in corolla, not
  flashed anywhere. Moving sharp luma edges at HD HDMI: the [1 2 1] + 13/16 conditioning is built in; Ink at a
  small Scale is the first place to look if bars show.

## Cut / deviations

- **Spec cut 1 taken: four stones, not five.** The first RTL (five stones, each with its own square-root unit)
  estimated 8,870 LC; sharing square-root units, merging stages and narrowing blends brought five stones to ~7,770
  (estimate), still over the 7,000 target, so the fifth stone went (spec cut order). P12 100 % shows four large
  stones.
- **The field is the real garden's T-junction, not smooth-min{y, d - R}.** Prototyped first (proto.py, p1.png):
  min(y, d - R) lets the rings take over the whole screen below each stone, and a distance-to-guide-lines variant
  made reflected seams and fingerprint whorls. K4 therefore sets the ring zone's reach (how far the rings run before
  the straight rake), and the stones' ring systems meet with a hard minimum (creases) rather than a smooth-min,
  which cost about 450 LC and 4 block RAMs.
- **The camera also engraves** (furrow duty about the field mean) besides swerving the furrows: swerve alone left the
  bear barely legible inside the ring zones (p_cam.png); the engraving makes it recognisable (camera.png).
- **Fine lines are at least 2.5 video lines tall** (so SD never shows single-row lines) and at most a quarter band.
- **SD**: the same picture, centre 4:3 (the fourth stone at P12 > 55 % sits near the SD frame's right edge). At the
  smallest Scale on 480i the furrows fall under 2 px a quarter band and fade toward flat grey there (by design).
- Isolated short single-row runs (at most ~40 px, one per frame in a few settings) can appear where the zone's outer
  line cuts a band sliver at the top or bottom of a ring zone (thin.py); they move with the drift.
