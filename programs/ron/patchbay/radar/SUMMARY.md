# Radar: a PPI scope

## v1.1.0, 2026-12-31 (approved changes of the published-set review)

- **Bottom echo at the top** (`p_src`): `s_fln` marks the field's first active line (set in the vblank zone, cleared
  as the line's last cell average is taken). On it the cell store takes the average itself and the pixel side reads
  `s_sum8` instead of the store, so nothing of the field before is left. `s_flo` does the same for the output's
  vertical mix (`p_vs`: the line mixes with itself, not with the last line of the field before).
- **Echo slew by picture height**: 1/32 per line at 1080p, 1/16 at 720p, 1080i, 480p and 576p, 1/8 at 480i / 576i
  (`s_vsh`). SD and 720p echoes no longer run down the screen.
- **Shoulder instead of the hard clamp** (stage 30): up to 192 unchanged, above it 192 + (sum - 192) / 4, full at 444.
  The fan alone (up to 165) is untouched; echoes, clutter and rings stay visible in the glow at full Power.
- **Weather-radar colours at K5 100 %** (`radar.py`: palette `WX`, `ANCHORS`): blue, green, yellow, red, magenta by
  level. Steps 0 .. 10 of the colour ROM are unchanged (the default 640 is step 10); blue-white moved from step 15
  to 12 (K5 about 80 %). Preset Weather Front: K5 1023.
- **Centred is centred**: the hub at (960, 540) virtual px (was 840, 600).
- **Same speed in every format**: 1080p30 is unchanged, the others match it. `s_spd` = eighths of the 1080p30 step per
  field. The sweep's step is scaled (`c_sp`), the targets and the rings' ripple take none, one or two whole steps a field
  (`s_tk`), the Osc counter counts eighths.
- Preset Init first. README: latency corrected to 44.
- Numbers: 6,971 cells, 19 block RAMs, HD Analog 98.5 MHz (seed 4, the TOML's) / 108.4 MHz (seed 1). LZX's latency
  check passes (44). 1080p30, S7 Offset, low Power, black input: d = 0.05 after 30 fields against v1.0.0, so the
  motion is the same. Nothing left out.
- Build (stock LZX flow on core 1.0.3, seed 4, 8 of 8): MHz HD Analog 98.46, SD Analog 103.82, HD HDMI 99.44, SD HDMI 106.95, HD Dual 93.80, SD Dual 88.94, HD Standalone 97.50, SD Standalone 98.89; HD HDMI HSYNC -1.15 ns.

## The program as built (v0.1.0)

**v0.1.0 built 2026-11-29, not flashed.** Patchbay (wave 3). A radar plan-position indicator patched from ramps:
a rectangular-to-polar converter turns the H and V ramps into a radius ramp and a bearing ramp, a sawtooth LFO is
the antenna, window comparators draw the sweep line, range rings and bearing lines, and an exponential-decay
waveshaper on (sweep - bearing) is the phosphor afterglow that paints sea clutter, target blips and the camera's
echoes. Everything sums into a P7 phosphor colouriser. Presets are hand-written placeholders.

## The patch

    H ramp, V ramp (Visual Cortex) x K1 Range (ramp gain) -> position offset (S7: Centred / Offset origin, as a
        Navigator's X / Y position) -> rectangular-to-polar converter (vector magnitude + arctangent; 11-step CORDIC)
        -> radius ramp r, bearing ramp theta (north = 0, clockwise)
    sawtooth LFO (K3 Sweep) = the antenna bearing theta_s ; S10 Twin: a second antenna back to back (180 degrees on)
    theta_s - theta -> window comparator (constant pixel width: |dtheta| x r, a multiplier) -> the sweep line
    (theta_s - theta) mod one turn -> exponential-decay waveshaper (K4 Persistence; P12 Power = its input gain)
        -> the afterglow fan ; its top quarter, doubled -> the P7 blue-white flash at the sweep
    r -> comparator bank (every 128 range units) -> range rings ; theta -> comparator every 30 degrees -> bearing
        lines (S8 Grid; both brighten inside the fan)
    noise source -> sample & hold per range-bearing cell, re-sampled on every pass of the sweep -> comparator
        against a density that falls with range in three steps (K2 Gain, P12 Power) -> sea clutter (S9 Sea / Clear)
    three target generators (slow LFOs on bearing and range) -> blips in their range-bearing cells
    camera luma -> 8-px box -> vertical slew (1/32 per line) -> horizontal slew (1/16 per px) -> x K6 -> soft
        keyer, threshold = K2 Gain -> echoes (S11 Osc: three drifting triangle gratings, a field of storm cells,
        at twice the camera's gain)
    (clutter + targets + echoes) x afterglow (a VCA), gated by the transmitter's reach (P12), + a faint echo floor
    afterglow + flash + rings + lines + painted returns -> P7 phosphor colouriser (K5 Colour) -> the scope face
        (a circle of 840 virtual px about (840, 600); outside it only the rim)

## What it draws

At the defaults: a large round scope whose centre sits a little left of and below the middle of the screen, so
the face fills the height and runs off the left edge, with its rim arcing down the right side. Green range rings
(about 4.6 to the rim) and bearing lines every 30 degrees, a blue-white sweep line pointing just below east, and
behind it (anticlockwise) a bright green afterglow fan of about 150 degrees that fades through green to a dim
yellow-green, full of sea-clutter specks that thin out with range, with small target blips in it. The rings ripple
very slightly. With a camera, bright parts of the picture return echoes: the subject glows faintly everywhere and
is painted brightly by the sweep (the bear at K6 100 %: ears, head outline and muzzle tone).

Motion at the defaults: the sweep turns clockwise, one turn in about 4 s; the clutter re-samples every time the
sweep passes; the three targets drift in bearing (one 0.01 turn/s, one against it) and in range (34 s and 68 s
LFOs); the rings' ripple travels round (one lobe per ~4 s).

## Controls

| Control | Module | What it does |
|---|---|---|
| K1 Range | H / V ramp gain | square law, zoom 0.36 .. 4.35 range units per px: 0 = two or three wide rings, 300 (default) = about 4.6 rings to the rim, 1023 = about 29 tight rings; clutter cells and blips shrink with it |
| K2 Gain | receiver gain | echo keyer threshold (luma 0.47 .. 0.02) and the sea clutter's density (at the centre 88 .. 255 of 255 at the default Power) and reach (it falls to zero at 210 .. 1257 range units): 0 = only strong returns, 1023 = a sea of clutter and most of the picture echoing |
| K3 Sweep | antenna LFO rate | bipolar, square law, +-8 deadband: right = clockwise, left = anticlockwise, centre = antenna parked (the fan frozen); full = 1.2 turns/s, 750 (default) = 4 s per turn |
| K4 Persistence | decay waveshaper | afterglow half-life 5 degrees (0, a short flick) .. 46 degrees (720, default) .. 175 degrees (1023, the fan glows round most of the turn) |
| K5 Colour | phosphor (colouriser) | 16 dithered steps: amber (0), P1 green (341), P7 (640, default), blue-white P4 (1023), blends between |
| K6 Camera | echo strength | the camera's luma into the keyer (threshold scaled with it): 0 = exactly the black-input picture, 100 % (default) = the bear recognisable as echoes |
| S7 Display | position offset | Centred (default) / Offset: an off-centre PPI, the origin moved near the lower-left corner (360, 900) and the face radius doubled, so the rings fan out across the whole screen |
| S8 Grid | ring / bearing comparators | On (default) / Off |
| S9 Clutter | noise S&H | Sea (default) / Clear |
| S10 Antenna | antenna | Single (default) / Twin: two antennas back to back, two sweep lines and two fans |
| S11 Source | camera input | Video (default) / Osc (a drifting field of storm cells at twice the camera's gain) |
| P12 Power | transmitter power (headline) | afterglow gain x0.33 .. x3.4: 0 % = faint, a short dim fan, only the nearest returns (reach 260 range units, ~370 px at the default Range), rings barely lit, the sweep line always shown; 50 % = a clear working scope; 100 % = everything returns, the fan glows round most of the turn and the region behind the sweep flashes blue-white, rings and lines at full brightness, echoes saturate (the climax) |

## Video

- **Video (default).** Camera luma ((Y >> 2) - 16) averaged over 8-px cells, slewed down the screen (one pole,
  1/32 per line, a 12-bit state per cell in a block RAM) and across (one pole, 1/16 per px), times K6, goes into a
  soft keyer (2 x (L - T), T from K2 Gain and scaled with K6). The key is an echo: x the afterglow (painted by the
  sweep) plus a floor of 3/8, so the whole subject is faintly visible and the sweep paints it bright; a per-cell
  grain bit (from the clutter hash) gives it radar texture. With a black input the patch gives its full picture.
- **Osc.** Three triangle gratings (H, V and a diagonal), drifting, summed and offset: a lattice of storm cells,
  fed at twice the camera's gain, so the keyed areas fill and the flip is unmistakable.

## Engine

- **Per field (vblank zone, "no avid for 1024 clocks").** Glide (K1, K2, K4, K5, K6, P12; 1/8 per field), knob
  decodes, then 20 slots on ONE 32-bit serial multiplier: the range gain and its 1/K CORDIC pre-scale, the H / V
  ramp start values and steps, the line and ring width thresholds, the face radius, the decay rate, the reach, the
  clutter density and radius, the echo threshold, the sweep speed squared and the Power laws. The sweep LFO, the
  turn count and the target LFOs are plain adds. Done by zone clock ~1010 (about 2k of the >= 14k clocks of the
  shortest real vblank).
- **Per line.** The V ramp (Q14 range units) by DDA; its magnitude and sign are the CORDIC's quadrant fold.
- **Per pixel (34 stages to the colour).** H ramp DDA (1); 11 CORDIC rotations, one per stage, each update one adder
  (inversion + carry-in), the y residue narrowed per rotation (2 .. 13); bearing and radius (14); ripple and sweep
  difference (15); turn wrap, ring phase, rim distance (16); afterglow age (folded for Twin), pass index, ring /
  rim / clutter / reach windows, target cells (17); hash and decay products (18 .. 21); line-distance product and
  levels (19 .. 22); decay ROM (22 .. 24); returns, flash, sums (23 .. 29); face and rim (30); dither and the
  colouriser address (31 .. 32); colouriser ROM (33); black off the generated avid (34).
- **Output.** As the shell: Y, U and V through two [1 2 2 2 2 2 2 2 1]/16 boxes with the per-line resync, luma
  13/16, a vertical [1 1]/2 with the line above, the blanking gate. Latency 40 in every mode.
- **Contracts.** Generated avid; one latency (C_LAT 40); virtual 1080-line coordinates; colours in the hardware
  convention (U = Cr, V = Cb); drawn whites ~777.
- **Block RAM (19).** Colouriser 8, decay ROM 1, luma cells 1, sync delay ring 1 (hsync / vsync / field, 64 deep),
  box delay rings 4, vertical-mix line stores 4. Every written RAM carries `no_rw_check` (0 transparency
  emulations in the standalone yosys log).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI pin-skew screen: the built placement (router2 seed 1) is inside the window (HSYNC +2.02 ns, data <= -1.15 ns); kept.

- **v0.1.0 built 2026-11-29 with router2 (the build default), all six configs on seed 1, not flashed.**
  Rebuild: `./build_set.sh patchbay radar` -> `out/rev_b/ron/patchbay/radar.vmprog` (459,041 bytes).
- Post-route Fmax (the builder's routed figure, PASS on the first seed):

  | Config | Seed | Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | 1 | 87.65 | 7,125 |
  | SD Analog | 1 | 86.57 | 7,129 |
  | HD HDMI | 1 | 86.04 | 7,123 |
  | SD HDMI | 1 | 96.34 | 7,124 |
  | HD Dual | 1 | 93.12 | 7,141 |
  | SD Dual | 1 | 95.02 | 7,125 |

  7,123 - 7,141 / 7,680 LC (93 %: over the 7,000 target, under the 7,250 ceiling), 19 / 32 EBR. iceunpack OK x6;
  the packed config carries the new labels and presets. If a rebuild ever misses, router1 is safe (dupin: 0 CARRY
  I0==I1, 0 duplicate LUT inputs). No pin-skew screening.
- **Checks** (working files in `.patchbay_work/rb_radar/`):
  - `check.sh` clean; `scan.py`: 0 integer-minus-signed sites; standalone yosys: 19 SB_RAM40_4K, 0 transparency
    emulations.
  - GHDL 720p60, decimation 1, black input, every control at its TOML default: **bit-exact with the integer model
    `imodel.py`** (0 of 917,444 compared pixels, rows 1 .. 719, differ, field 3; the tester's capture sits 4 px left
    of the generated avid, as in every shell program). `rtl_default.png`.
  - A later default frame (field 10): **0 differing pixels** against the model at field 10; 578,146 pixels changed
    against the field-3 frame, so the scope moves exactly as the model moves it (`rtl_motion.png`).
  - One 480i field (720 x 243, `--video-mode ntsc --decimation 1`): **0 differing pixels** against the model
    (`rtl_ntsc.png`): the same scope with the 4:3 crop and tripled line widths.
  - One 1080i field (`--video-mode 1080i5994 --decimation 2`, 960 x 270): **0 differing pixels** against the model
    (`rtl_1080i.png`). The decimated stream keeps the 1080i timing ID, so it shows the top-left quarter of the
    virtual-1080 picture (a tester artefact; on hardware 1080i is full width).
  - Osc (`rtl_osc.png`) and selfie (`rtl_selfie.png`, K6 100 %) match the model's renders in structure (storm cells
    painted by the sweep; the selfie's figures as echoes) but not bit for bit: the model's camera-path filter does
    not reproduce the RTL's cell / slew start-up, its ~25 px tap offset or the lattice phase (as in separatrix).
  - `thin.py` on the model (720p and 480i; default, P12 0 / 100 %, Offset, Offset + P12 100 %, Range 0 / 1023, Twin;
    3 fields each): at 720p no single-row lines of 24 px or more except one 24 - 30 px run at Range 0 and, at
    Offset + P12 100 %, a 7 %-brighter centre row (777 against 723) inside the 4-row horizontal bearing line; at
    480i at most one or two runs of 24 - 45 px per frame.
  - `sheet.png`, `strip.png`, `camera.png`: control sheet, 8-frame motion strip (4 s) and camera strengths
    (selfie and bear at K6 25 / 50 / 100 %), all from the integer model.
- **Watch on hardware:** crisp moving edges at HD HDMI (the sweep line and the fan's leading edge move at up to
  1.2 turns/s; the shell's conditioning is in; if bars show, widen the chroma boxes first).

## Cut / deviations

- **B-scope and Sector scan cut** (the spec's cut order, items 1 and 2: they cost ~490 LC between them and the
  first full design came to ~10,500 LC). S7 is now **Display: Centred / Offset** (an off-centre PPI, a real radar
  display mode and a Navigator-style position offset; nearly free) and S10 **Antenna: Single / Twin** (two
  antennas back to back). Both are unmistakable flips at the defaults.
- **Targets are range-bearing-cell blips** (16 range units x 3.75 degrees, a brighter core), compared against the
  pixel's cell rather than drawn as soft blobs, so a drifting target steps from cell to cell (it is only ever seen
  as it is painted, once per turn). The spec's targets stay; the soft-blob version cost 390 LC.
- **The bezel's tick scale is dropped**; the rim (a two-level ring just outside the face) stays.
- **The P7 flash is the afterglow's top quarter, doubled**, not a separate fixed-length decay, so its length follows
  Persistence and Power (short flick at K4 0, a long blue-white zone at P12 100 %).
- **One horizontal luma slew**, not two (8-px box + vertical slew + one horizontal one-pole).
- **Osc** is three straight triangle gratings: a regular lattice of storm cells drifting, not an irregular front.
- **Sweep and bearing lines share one width multiplier**: where the sweep crosses a bearing line the nearer line
  is drawn (the sweep wins), so a bearing line briefly disappears under the sweep.
- **Lines and rings are constant width at every Range** (the comparator windows scale with the zoom); clutter cells
  and blips are in range units, so they shrink as Range zooms out (as on a real scope).
- **Angle precision**: 11 CORDIC rotations give about 1 bearing unit (0.03 degrees) mean error; lines can wander
  by 1 - 2 px at the far corners.
- **Resolutions.** 720p draws the same picture as 1080p (verified against the model). SD shows the centre 4:3 (the
  1440 virtual px from x = 240), so the face's left edge and the far right are cropped, and line / ring widths
  are tripled there (one 480i field row is 4.4 virtual lines; otherwise they would be single-row lines). 1080i
  and 720p use the same virtual coordinates.
- The camera keyer's echo map sits about 25 px left of where a perfectly aligned tap would put it (the luma is
  tapped early, as the shell recommends), invisible in a slewed echo map.
