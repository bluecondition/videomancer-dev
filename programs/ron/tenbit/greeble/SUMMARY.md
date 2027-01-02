# Greeble: a flight through a panelled megastructure

## v0.1.1, 2027-01-02: K1 opens on the start name

- K1 Mode opens on Strakes, its start name. Until now the program read that name's number (3) as a knob position and opened on Vault.
- At program load the firmware writes the start name as its number, not a knob position; the program now takes it that way until the knob first reads a position. Turning the knob and the presets are as before.
- First build with the stock LZX flow: the file now has the two Standalone versions as well (it had six).

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 82.67, SD Analog 74.40, HD HDMI 80.39, SD HDMI 82.24, HD Dual 78.52, SD Dual 83.47, HD Standalone 79.17, SD Standalone 80.51; HD HDMI HSYNC -0.78 ns. HD Analog 6825 cells, 11 block RAM.

**v0.1.0 built 2026-11-29 (router1), not flashed.** Tenbit 10. A floor and a ceiling in true one-point perspective (depth
per scan line, no per-pixel divide or multiply), covered in hashed, anti-aliased greebles: panels split four
levels deep, seams, lit bevels, lamp rows, vents, framed plates and lights with hot cores, all fogging into a
glowing horizon band. Presets are hand-written placeholders.

## The machine

- **Per field (vblank zone).** One shared serial glide for K2..K6 and P12 (1/8 of the gap per field). Six slots
  on the shared serial multiplier: the lens law (K3 -> 256 log2 f, then f from a 256-word exp ROM), the P12
  level gain, the steer offset (K4), the light threshold (K5), the camera field mean and mean x K6. Laws: the
  per-level P12 alphas clamp(Pg - 16 (l - 1), 0, 15), the travel phase T (autonomous flight + K2 scrub), a
  31 s triangle sway of the vanishing point, the mode flags and the first line's height (Deck raises the
  horizon a quarter screen, Canopy lowers it).
- **Per line (the line engine, during the line before, on the same serial multiplier).**
  |y - horizon| (Q.8 virtual px; clamped to 8 px in the horizon band; Wall: a fixed depth) is normalised
  (e = log2), the reciprocal ROM (256 x 32: 1/m, slope, log2 m) gives r with a 4-bit interpolation, then:
  u0 = (x0 - cx) r >> (e - 2) (+0.6 of a cell when Free), du = sx r >> (e - 3), v = f r >> (e + 1) + T (+half a
  great panel on the ceiling unless Mirror; Wall: v = 2 dy + T), right shifts done serially in the accumulator.
  Also per line: the scales Lu16 / Lv16 (16 log2 px per unit across / along), the Nyquist thresholds, the
  deepest resolvable count on each axis, the fog (3 bits from the depth), the horizon glow and sky level, and
  the five v-side distances to the panel's low edge (one per possible count), which run through the pixel
  path's own u window in the hblank before the line.
- **Per pixel.** The u DDA (Q9.22); |u| folded by Mirror; the cell key {face, U0, V0} and a two-round 16-bit
  hash. Four subdivision levels, one stage each: the node hash decides stop (fixed odds per level; Blocks
  stops earlier) and axis (by the panel's aspect and two hash bits; Strakes forces four splits across, Shaft
  three along), the pixel takes one bit of u or v, the child hash is m or rotl(m, 8) of one shared mix. Each
  edge keeps the (count, level) that made it; its alpha = min(P12 level alpha, the Nyquist alpha of its count,
  the Nyquist alpha of its maker's other axis). Distances (Q4.3 virtual px) to the low u edge (a 7-bit window
  of fu shifted by the line's integer scale, times the mantissa) and to the low v edge (the per-line table),
  both measured to the deepest edge that still resolves, so a faded fine panel never cuts a coarse seam short.
  Coverage min(2 cov, alpha) for the seam (>= 1.6 px across, >= 2.2 rows along; streets +1 virtual px, Blocks
  +4, Girders double) and the lit bevel (1 .. 4 px by the panel's size, >= 2 rows along). Panel types from the
  leaf hash: light (threshold by size class, K5), lamp row (strips: alternate bands along the strip, each
  band's period must resolve), vent (stripes inside), framed plate (a dark ring). Intensity: plate tone (great
  panel + leaf) + lit bevel - 12 seam - vents / frames + 3 x camera, Canopy's floor at a quarter, fog lerp
  toward the end level (Light: haze + a glow band 16 - |y - horizon| / 8; Dark: black), Deck's sky; then the
  palette ROM (512 x 32, Hull / Reactor: black .. plate .. haze .. warm white) plus the additive light ROM
  (128 x 32: emission e, which stops at the seams and fades with the fog, x the core level 0..3).
- **Stored.** Reciprocal ROM 2 EBR, exp ROM 1, palette ROM 4, light ROM 2, the generated-avid and sync delay rings 2: 11 EBR.

## What it draws

At the defaults (Strakes, Hull, End Light, P12 85 %): a flight down an endless canyon of dark steel strakes,
floor and ceiling both, receding to a bright haze band across the middle of the screen. Long panels converge
on the vanishing point, cross-cut into rows of smaller plates with silver lit bevels and black seams; amber lamp
rows and lit windows stud them, densest near the viewer, and everything dissolves smoothly into the haze instead
of aliasing. It moves by itself: the structure streams toward the viewer (one great panel about every 2.5 s at
Travel 0) and the vanishing point sways left and right over 31 s.

## Controls

| Control | What it does | Range |
|---|---|---|
| K1 Mode | **Vault** (floor + ceiling, free subdivision) / **Deck** (a floor under a dark sky, horizon raised) / **Canopy** (a ceiling over a dark floor that reflects it at a quarter, horizon lowered) / **Strakes** (four splits across first: long ribs) / **Blocks** (wide streets, big blocks) / **Girders** (deep double seams, few lights, darker plate) / **Wall** (a flat frontal facade scrolling up) / **Shaft** (reversed travel, wide lens, three splits along first: ribs) | 8 zones |
| K2 Travel | scrubs along the flight, added to the autonomous travel | +-4 great panels |
| K3 Lens | telephoto .. wide | f 2200 .. 380 virtual px |
| K4 Steer | the vanishing point left .. right | +-620 virtual px (+ the +-70 px sway) |
| K5 Lights | the share of small panels that are lit: a few pilot lights .. a blazing deck | 0 .. 100 % |
| K6 Camera | the camera lights the hull (AC-coupled gain on the plate intensity) | 0 .. 100 %, default 100 % |
| S7 Surface | **Plate** / **Wire** (the hull goes black, the seams glow, lights dimmed to 10/16) | |
| S8 Symmetry | **Free** / **Mirror** (the floor mirrors the ceiling and left mirrors right) | |
| S9 End | **Dark** (fog to black) / **Light** (fog to a haze with a glowing horizon band) | default Light |
| S10 Palette | **Hull** (blue-grey steel, amber lights) / **Reactor** (rust and copper, cyan lights) | |
| S11 Source | **Video** / **Osc** | |
| P12 Detail | subdivision depth: bare great plates .. four levels with lights (each level fades in over its own range) | glided |

## Video

- **Video (default).** Camera luma ((Y >> 2) - 16) in 8-px cells (box sum), a horizontal one-pole slew (1/8 per
  pixel), times K6, minus the field mean times K6 (AC-coupled), scaled and clamped to +-32: it adds 3x its value
  to the plate intensity before the fog, and a dark camera halves the lights. The camera lights the hull without
  bending the geometry: at K6 100 % the bear in bear.png reads clearly across the structure. Black input or K6 0 %
  give the black-input picture.
- **Osc.** A diagonal triangle band field (drifting each field) in place of the luma, at 3x the camera's gain:
  bright diagonal bars sweep across the hull.

## Engine

- Stages: 1 the u DDA and the line constants; 2 |u|, the key; 3-4 the cell hash; 5-8 the four levels; 9 the
  end of the tree (u mask, edge alphas, panel alphas, feature bits, the v distance read); 10 the u window,
  bevel width, tone, light threshold; 11 the u mantissa, v coverage, panel types; 12 u coverage, I0; 13 seam /
  bevel x alphas, emission; 14 bevel light, seam darkening, emission x fog; 15 clamp, camera term; 16 Canopy;
  17 the fog product; 18 the palette and light addresses; 19 ROMs; 20 fabric copies; 21 palette + light;
  22 black-off; 23 [1 2 1]/4 on Y, U, V; 24 luma 13/16; 25 the blanking gate. C_LAT = processing_delay_clks = 24
  in every mode and switch state.
- Words: u Q9.22 (32 bits), hash 16, v 27 (fv 16 + V0 10), distances Q4.3 (7 bits), alphas / coverage 4 bits,
  intensity 8 bits, fog 3 bits. Multipliers: none per pixel above 10 x 4 (the fog lerp); small constant
  shift-adds; one serial multiplier per field and per line.
- Contracts: generated avid; one latency; virtual 1080-line coordinates; output conditioning [1 2 1] on Y, U, V
  and luma 13/16 (drawn whites about 770); hardware colour convention; vblank zone = no avid for 1024 clocks.

## Resolution

1080p and 720p draw the same picture (virtual 1080-line coordinates from the timing ID; 720p checked bit-exact
against the model, and the 1080p frame `hd_default.png` too). What changes with the raster is how fine the
detail goes: seams have a minimum width (1.6 px across, 2.2 rows along) and every level fades out below about
3 px across / 6 rows along, so at 720p seams are ~1.5x wider relative to the panels and the smallest greebles
fade ~1.5x nearer the viewer than at 1080p. **SD** shows the centre 4:3 of the same picture (720 px across 1440
virtual px), and 480i draws field lines of 4.4 virtual px each, so the same rules make it much coarser: wider
seams and bevels, and the third and fourth levels and lamp rows mostly fade away except near the viewer. Same
structure and motion, fewer small panels. **1080i** draws each field as the whole picture in 540 lines
(field_n is not used), i.e. the 720p look at 540 lines. Both an NTSC field and a 1080i field match the model
bit for bit.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router1 seed 12 (HSYNC +1.65 ns, data <= -0.83 ns, 80.76 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh greeble router1 12 hd_hdmi. Screen data: .heirloom_work/rb_greeble/skew/.

- **v0.1.0 built 2026-11-29 with router1 (NEXTPNR_ROUTER="--router router1"), all six configs on seed 1, not
  flashed.** Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh tenbit greeble` ->
  `out/rev_b/ron/tenbit/greeble.vmprog` (467,837 bytes). iceunpack OK x6. Post-route Fmax (the builder's routed
  figure, every config on its first seed):

  | Config | Router / seed | Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | router1 / 1 | 80.78 | 7,142 |
  | SD Analog | router1 / 1 | 77.37 | 7,143 |
  | HD HDMI | router1 / 1 | 78.78 | 7,127 |
  | SD HDMI | router1 / 1 | 78.06 | 7,142 |
  | HD Dual | router1 / 1 | 78.35 | 7,141 |
  | SD Dual | router1 / 1 | 78.73 | 7,141 |

  7,127 - 7,143 / 7,680 LC (93 %), inside the relaxed 7,250 ceiling. 11 / 32 EBR.
- **Timing history.** The first builds (router2) missed HD on every seed: 58.9 MHz, then 68.1 (HD Analog),
  75.3 / 74.7 (HD HDMI / HD Dual). Two fused stages were split by moving constant arithmetic out of the pixel
  path: the seam widths (Girders doubling, the row minimum, street widths, the +4 ramp offset) became
  registered per-field constants and the bevel coverage's subtract moved one stage later; the panel's smaller
  side (min of the two sizes) moved into stage 9 beside the compare it shares, and the core / vent fade offsets
  are pre-biased per field. router1 on the first of these gave 72.7 / 72.7 / 76.6 MHz (seeds 3-5, the same
  critical path each time, the panel-size min); with both fixes router1 closed all six on seed 1.
- **Checks** (working files in `.tenbit_work/rb_greeble/`):
  - `check.sh` clean; `scan.py`: 0 integer-minus-signed sites; the one self-add found (the Osc band's x + x) is a shift now.
  - GHDL against the integer model `imodel.py`, black input, 720p60 decimation 1: **0 differing pixels** over
    all 720 rows (the tester's 4-px capture shift) at the defaults (`rtl_default.png`, final RTL), and, from
    the render batch (same function, before the timing restructure): S7, S8, S9 and S10 each flipped alone, P12 1023,
    K1 0 (Vault), K1 576 (Blocks), field 7 (`rtl_motion.png`), the 1080p frame (`hd_default.png`), one NTSC
    field and one 1080i field. K1 1023 (Shaft) and P12 0 match with the noted travel / glide offsets; Deck
    matches after the sky fix (`rtl_deck2.png`, final RTL).
  - `sheet.png`, `strip.png`, `camera.png`: integer model, 720p. `rtl_sheet.png`: the RTL renders.

## Cut / deviations

- **The corridor's side walls were cut.** The spec's corridor needs per-pixel perspective on its walls (a
  per-pixel reciprocal and two per-pixel multiplies). Measured, that engine was about twice the budget: the full
  design packed to 14,297 LC (v2), 11,319 (v3) and 10,601 (v4) on a 7,680-cell device, with every further cut
  identified still leaving ~8,800. Greeble is the floor-and-ceiling machine instead: depth per scan line, no
  per-pixel divide or multiply (v5 8,467 -> v6 7,519 -> v7 7,107 LC). With the walls went the Diamond and
  octagon sections (Shaft is a floor / ceiling mode: reversed travel, wide lens, ribs).
- **Four subdivision levels**, not five or six; fixed stop odds per level; P12 is a global per-level crossfade
  (each level fades in over its own range), not per-panel thresholds.
- **Additive shading**: the bevel light, the seam darkening and the camera are added terms, not multiplies;
  the plate tone is the great panel's plus the leaf's.
- **Slim shell**: output conditioning is [1 2 1]/4 on Y, U and V plus luma 13/16 (no double box); the camera is
  an 8-px box and one horizontal slew, with no vertical slew and no term in the light threshold (it only ever
  drives a light gain, never a coordinate).
- **Not built**: recessed panels, inner frames, blinking lights, the far-light haze, a camera glow. The sway is a
  31 s triangle (shifts), not a sine; the horizon glow band is computed per line.
- **Changes after the first renders**: lights fill their panel and stop at its seams; the hot core is a 2-bit
  level in the light ROM (k = min(e, 4 c + 2)) instead of its own channel (-150 LC); the v side (rows) fades an
  octave earlier than u; seams and bevels are measured to the deepest edge that still resolves, so a faded fine
  panel never cuts a coarse seam short; the five v distances per line run through the pixel path's own u window
  in the hblank (-50 LC).
- **Thin lines** (`thincheck.py`, model, 720p: 1-row runs >= 24 px darker than both neighbours by > 80 codes):
  the default, Strakes and P12 100 % have 2 short runs (31 px), Wall, Shaft and every switch none, P12 0 11,
  Deck 4, Vault 28, Canopy 24, Blocks 24, Girders 24. What is left sits near the horizon: there a level-0
  seam's alpha falls two steps a line and the 3-bit fog steps in the same rows, so the first row of a 3..5-row
  seam reads ~100 codes darker than its neighbours. The 3-bit fog also shows as faint bands in the haze.
- **Sim notes**: the P12 0 render shows the slider still gliding (3 fields after power-up: P12 ~57 %; it matches
  the model with that glide), and Shaft matches with a travel phase two fields ahead (the first field after
  power-up still counts the previous direction). Camera and Osc renders match in structure only (the model's
  camera path is approximate).
- **Bugs found by the model diff and fixed**: the far top / bottom rows overflowed the line engine's depth
  register (whole rows wrong at the screen edges, much of Deck and Canopy) and the serial shifts then needed one
  more state each; Deck's sky level wrapped in 8 bits with End = Light (dark stripes in the sky); the model's
  distance mantissa did not copy the RTL's truncation (the old "edge pixel" residue).
