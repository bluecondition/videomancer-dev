# Magnet: Paik's Magnet TV as a patch

**v0.1.0 built 2026-11-29, not flashed.** Patchbay (wave 3). A raster generator with visible scan lines carrying
colour bars, its H and V deflection ramps displaced by a magnet field module round a wandering, breathing pole:
Nam June Paik's "Magnet TV" (1965), where a magnet on a television bends the raster into ribbons and loops.

## The patch

    Visual Cortex V ramp --+--> MAGNET field module (V out) --> stepper: the scan lines (soft tube profile + white core)
    Visual Cortex H ramp --+--> MAGNET field module (H out) --> Ribbons-style colourizer: SMPTE colour bars (or a hue ramp)
    MAGNET field module: offset from the pole (p - m) -> Navigator-style rotator (Twist) -> x falloff waveshaper
        f = h^2 / (r^2 + h^2) (Pull sets h and the gain, Strength the gain, Polarity its sign) -> summed into both ramps
    pole position <- two slow LFOs (Wander, bipolar speed); pole size <- a 5.3 s triangle LFO (the pulse)
    colourizer phase <- a slow drift (the bars scroll along the lines)
    S9 Scan: the H and V deflection exchanged at the yoke (the set on its side: vertical lines, horizontal bars)
    camera luma -> 8-px cells -> vertical slew -> horizontal slew -> + V deflection (the Rutt/Etra relief, K6)
    S11 Osc: the shell's drifting triangle lattice replaces the camera (2.5x the deflection)

## What it draws

At the defaults: 48 thick glowing scan lines across the whole screen, carrying the seven SMPTE colour bars, wound by
an invisible magnet left of centre into a swirl: S-shaped loops and black-eyed ribbons beside the pole, nested curves
round it, crowded lines merging into flat bands of bar colour where the raster is pinched, and on the right the bars
relaxing into straight lines. Motion at the defaults: the pole wanders on a slow two-LFO path (the swirl travels and
turns), its size breathes on a 5.3 s triangle, and the bars scroll slowly along the lines.

## Controls

| Control | Module | What it does |
|---|---|---|
| K1 Lines | V stepper (steps) | scan lines 30 .. 165 (linear; 140 = 48) |
| K2 Strength | field module gain | x0.35 .. x1 (centre) .. x2.8: from a gentle bend to big eyes and pinched discs |
| K3 Wander | pole LFOs (rate) | bipolar, square law, +-8 deadband: centre holds the pole still; 680 = the default drift |
| K4 Twist | rotator on the displacement | 0 .. 170 deg: 0 = a pure pull (the raster pinches into an hourglass), the default (760) a swirl of S-loops, max = nested loops round the pole |
| K5 Colour | colourizer ramp frequency | bars across the width 2.9 .. 29 (160 = the SMPTE set once) |
| K6 Camera | camera into the V deflection | 0 = the black-input picture .. 100 % (default): bright areas push their scan lines up, a relief map of the picture drawn in the raster |
| S7 Content | colourizer | Bars (default) / Ramp: a smooth hue ramp along the lines |
| S8 Raster | stepper | Lines (default) / Solid: no gaps, the warped bars as a sheet |
| S9 Scan | deflection routing | Upright (default) / Sideways: H and V exchanged, vertical lines carrying horizontal bars |
| S10 Polarity | field sign | Attract (default) / Repel: the swirl turns the other way and the core inverts |
| S11 Source | camera input | Video (default) / Osc |
| P12 Pull | field (the magnet's distance from the glass) | pole size 430 -> 129 px, gain 0.6 -> 9.6 (square law): 0 % = a gentle bend; 50 % = the swirl; 100 % = tight loops and eyes round the pole with pinched flat discs, the rest of the frame drawn toward it |

## Video

- **Video (default).** Camera luma ((Y >> 2) - 16) averaged over 8-px cells, slewed down the screen (one pole, 1/16
  .. 1/4 per line by mode, state in a block RAM) and across (one pole, 1/8 per pixel), then added to the V
  deflection: at K6 100 % full white moves the lines by about 7 line periods at the default line count (the shift in
  pixels is the same at any Lines setting), so bright parts push their scan lines up: the Rutt/Etra relief, the
  subject drawn as a contour map in the raster. With a black input the patch gives its full picture.
- **Osc.** The shell's drifting triangle lattice in the camera's place, at 2.5 x the deflection: the lines break
  into a chevron relief across the whole screen.

## Engine

- **Per field (vblank zone, "no avid for 1024 clocks").** Glide (K1, K2, K4, K5, K6, P12, 1/8 per field); 15 slots
  on one 32-bit serial multiplier (strength chain, log2 of the pole size, the four rotated-coordinate coefficients,
  wander speed and phases, camera gain); zone sine reads (sin / cos of the twist, the two path phases); the pole and
  the per-mode point steps; then the grid engine's run for the first line (zone clock 432).
- **Per line (grid engine, a line ahead).** Kicked at each generated-avid start for the next line: setup (7 products
  on a quarter-speed 21 x 16 multiplier), then a point every 16 px: r^2 by second differences, a 2-stage log shifter
  (leading one), log2(r^2 / h^2) from the mantissa bin (CORR / INC tables), the falloff from a 2048-entry ROM, and
  f x uN, f x uB (uN, uB rotated, scaled coordinates by DDA). Two-bank line store (Dv 16 | Db 12).
- **Per pixel.** The cell's two points from the line store, linear interpolation over the 16-px cell, + the line base
  (or the pixel base, Sideways) + the camera; the trace profile (body and white core from |frac(v) - 1/2|
  ), Solid, the colourizer ROM (offsets from black), colour = black + w1 C + w2 white (w in eighths).
- **Output.** As the shell: Y, U and V through two [1 2 2 2 2 2 2 2 1]/16 boxes with the per-line resync, luma 13/16,
  the blanking gate. Generated avid; one latency (C_LAT 24) in every mode; virtual 1080-line coordinates; colours in
  the hardware convention (U = Cr); drawn whites ~777.
- **Block RAM (19).** Falloff ROM 8, line store 2, colourizer 2, twist / path sine ROM 2, luma cells 1, box delay
  rings 4. Every written RAM carries `no_rw_check` (0 transparency emulations).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 39 (HSYNC +1.03 ns, data <= -1.02 ns, 81.34 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh magnet router2 39 hd_hdmi. Screen data: .heirloom_work/rb_magnet/skew/.

- **v0.1.0 built 2026-11-29 with router2 (the build default), all six configs on seed 1, not flashed.**
  Rebuild: `./build_set.sh patchbay magnet` -> `out/rev_b/ron/patchbay/magnet.vmprog` (480,536 bytes).
- Post-route Fmax (the builder's report, PASS on the first seed):

  | Config | Seed | Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | 1 | 79.32 | 7,022 |
  | SD Analog | 1 | 79.55 | 7,020 |
  | HD HDMI | 1 | 76.73 | 7,027 |
  | SD HDMI | 1 | 83.50 | 7,024 |
  | HD Dual | 1 | 76.33 | 7,026 |
  | SD Dual | 1 | 76.72 | 7,023 |

  7,020 - 7,027 / 7,680 LC (91.5 %), 19 / 32 EBR. iceunpack OK x6; the packed config carries the final labels and
  presets. HD margins are 2.1 - 5.1 MHz; if a rebuild misses, let the seed retry run. router1 was not needed;
  before any router1 build apply `.patchbay_work/rb_magnet/dupin_fix.py` (dupin reports 3 LUTs with a duplicated
  sign net from sign-extended x + 2x shift-adds in the per-field decodes). No pin-skew screening.
  (An earlier build of the same design with a 1-stage multiplier digit and the camera beam path came out at 7,029 -
  7,036 LC with HD Dual on seed 2; the shipped build is the one above.)
- **Checks** (working files in `.patchbay_work/rb_magnet/`):
  - `check.sh` clean; `scan.py`: 0 integer-minus-signed sites; standalone yosys: 19 SB_RAM40_4K, 0 transparency
    emulations.
  - GHDL 720p60, decimation 1, black input, every control at its default: **bit-exact with the integer model
    `imodel.py`** (0 of 917,444 compared pixels, rows 1 .. 719, differ; the tester's capture sits 4 px left of the
    generated avid, as in every shell program). `rtl_default.png`.
  - Both NTSC fields (720 x 243, `--video-mode ntsc --decimation 1`): **0 differing pixels** against the model.
    SD draws the same swirl in the 4:3 centre of the virtual picture: the left grey bar and part of the yellow
    are cropped by the 4:3 window and the pole sits nearer the left edge; line spacing and sizes follow height.
  - A later default frame (warm-up 5, zone 6): **0 differing pixels** against the model at zone 6; 722,442 pixels
    changed against the zone-3 frame, so the field moves exactly as the model moves it (`rtl_motion.png`).
  - 1080i (`--video-mode 1080i5994 --decimation 2`, 960 x 270, the top-left quarter of the virtual picture):
    **0 differing pixels** against the model (`rtl_1080i.png`); field_n is ignored, so both fields are the same
    picture as 1080p.
  - Selfie (`rtl_selfie.png`) and Osc (`rtl_osc.png`) frames show the same structure as the model's renders but
    are not compared bit for bit: the model's camera path does not reproduce the RTL's cell / slew start-up or
    the lattice phase exactly (as in separatrix).
  - A quick raster (720p timing, decimation 4) was diffed bit-exact after every RTL change during the fit work.
  - `thincheck.py` on the model (720p, 11 settings x 2 times): no single-row lines of 24 px or more at the defaults
    or at P12 0 / 100 %.
  - `sheet.png`, `strip.png`, `camera.png`: control sheet, 8-frame motion strip and camera strengths (selfie.jpg and
    bear.png at K6 25 / 50 / 100 %), all from the integer model.
- **Watch on hardware:** moving colour-bar edges and thin lines at HD HDMI (the shell's conditioning is in; if bars
  show, widen the chroma boxes first). The zone needs about 2,400 clocks after the 1,024-clock idle test at 1080 (1,250 at
  NTSC; the line-0 run included); every real timing has 14,000 or more. The grid engine's per-line run needs 48 + 16 x points clocks:
  1,984 of 2,200 at 1080, 1,344 of 1,650 at 720p, 784 of 858 at NTSC.

## Cut / deviations

- **The true multi-turn twirl was built first and cut for fit.** A per-field table writer (twirl angle and pull
  through sine / cosine into a 512-bin table) gave tight multi-turn spirals in the model, but the RTL synthesized to
  ~11k LC. The program uses the spec's own engine instead: one displacement f(r) A R(phi) (p - m) with the curl as a
  per-field rotation. Twist therefore runs from a pinch to a swirl to nested loops (up to half a turn of winding),
  not to a many-turn spiral.
- **The second magnet (spec S9) is cut** (the spec's cut order #1). S9 is Scan: Upright / Sideways (H and V
  deflection exchanged), an unmistakable flip at the defaults.
- **The pulse breathes the pole size (+-9 %), not the strength,** which saved two multiplier slots.
- **Also cut for fit, each measured by ablation:** the density-weighted fade of crowded lines (the output boxes
  already soften them; a side-by-side showed no visible difference), a faint ripple on the lines, the shell's
  vertical [1 1]/2 line mix (the trace profile is soft; thincheck shows no single-row lines at the defaults or P12
  0 / 100 %), falloff interpolation (a 4x finer ROM in spare block RAM instead), and the camera's second path (the
  beam current: bright = a wider, whiter trace), which leaves the camera as the V-deflection relief only.
- **Grid:** the field is evaluated every 16 px and interpolated linearly (checked against an 8-px grid in the model:
  no visible difference, including at P12 100 %).
- **Single-row lines** (thincheck on the model, 720p, two times each): none at the defaults or P12 0 / 100 %; a few
  short runs (24 - 35 px) at Lines max, Solid and Repel in pinched zones.
- **Camera:** the subject reads as a relief of the lines (contour knots at the eyes and nose, a step along bright /
  dark boundaries); in the swirl near the pole the relief is wound with the raster, so the bear is clearest on the
  straight-line half of the screen. It is a relief, not a picture: I would not call the bear plainly recognisable.
- Presets are hand-written placeholders (Magnet TV, Pressed, Hourglass, On Its Side, Rainbow Sheet, Repel Rings).
