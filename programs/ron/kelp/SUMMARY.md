# Kelp — a wall of swaying ribbons that snake around the picture

## v1.1.0, 2026-12-31: approved changes of the published-set review

- **Smooth ribbons when the picture moves (torn-ribbons).** Every frame is now drawn from the picture stored
  during the frame before. A finished store row waits one row in the free quarter of the row filter's memory
  (`vram`, quarter "01" = shape words, "10" = colour words) and reaches the store at writer state 12 (shape) or
  13 (colour) under its remembered row number (`w_hrow`, `w_hcrow`), when the display is already past it. The last
  row goes in at the next field's first capture. The push is stored with the octave of the field it belongs to
  (`c_octs`, copied once a field), so K1 passes 25, 50 and 75 % without a shredded frame. The ribbons follow the
  camera one frame later. No extra block RAM.
- **Same speed on every format (same-speed).** The sway (`c_phi1`, three fraction bits) and the Osc (`s_ot`,
  14 bits) step in eighths of the 1080p30 step (`f_spd`, 4 / 5 / 8 / 10 by timing ID). 1080p30 runs as before.
- **Presets.** The preset Kelp was the power-up picture and is now called Init. New: Solid Wall (Width 100 %, Flat)
  and Negative (Image, Dark, more Waves). Eight presets.
- Checked: moving footage at 1080p30, 720p60 and 480i, old against new: the saw-tooth edges every 17 lines are
  gone and the ribbons stand in the same places. With a still
  picture both settle on the same frame.
- Build: 6,810 cells and 25 block RAM on HD Analog, 91.6 MHz (seed 1) and 90.8 MHz (seed 2). Latency 28.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 91.60, SD Analog 92.14, HD HDMI 97.22, SD HDMI 100.25, HD Dual 88.86, SD Dual 87.50, HD Standalone 88.66, SD Standalone 97.05; HD HDMI HSYNC -0.62 ns.

**v0.1.0 (2026-11-22): built, timing-closed, GHDL-rendered at SD / 720p / 1080i / 1080p. Not flashed.**
Ron's idea (2026-11-21): vertical modulated sine waves like Bajaweave / Hawser, curving around a
low-resolution copy of the frame, "a wall of vertical waves of different colors that are snaking around to
form a rough version of the image".

## What it does

Coloured vertical ribbons sway and fan in travelling S-curves. The incoming picture (or the Osc) is
averaged into a 64 x 64 frame store and read back smooth, and that soft picture moves the wall:

- it **pushes** the ribbons sideways (Bend: by brightness; Part: away from bright shapes on both sides),
- it sets their **width** (hairlines in the dark, fat ribbons in the light), which is what makes the
  picture readable,
- it makes them **swing further** where the picture is bright.

Because the store is smooth, every ribbon stays one unbroken curve. Nothing of the live picture reaches
the output except through the stores.

| Control | Function |
|---|---|
| K1 Waves | ribbons across the canvas, 7.5 .. 120 (30 at the centre) |
| K2 Length | sway wavelength, 2048 .. 128 lines (512 at the centre); the swing keeps its lean |
| K3 Hue | turns the ribbons' hue wheel (unglided) |
| K4 Speed | bipolar, centre = frozen: the sway travels up or down |
| K5 Width | ribbon width (in the picture's mid-greys once Camera is up; unglided) |
| K6 Camera | how far the picture pushes, fattens and swings the ribbons; 0 = a plain wall; default 100 % (unglided) |
| S7 Flow | Bend / Part |
| S8 Color | Palette (each ribbon its own hue) / Image (the picture's colour x 2, brightness from the picture) |
| S9 Ribbon | Flat / Round (dark edges, bright middle) |
| S10 Fat | Bright / Dark: which tone fattens and pushes (the picture inverted before the store) |
| S11 Source | Video / Osc |
| P12 Snake | the sway's lean (up to 2) and the fan; 0 = straight ribbons that only the picture moves |

## Build (2026-11-22, **router1**, all six configs seed 1)

`NEXTPNR_ROUTER="--router router1" ./build_programs.sh ron kelp`

| Config | Fmax (MHz) | LC |
|---|---:|---:|
| HD Analog | 85.11 | 7020 |
| SD Analog | 92.11 | 7006 |
| HD HDMI | 95.05 | 7022 |
| SD HDMI | 89.65 | 7018 |
| HD Dual | 86.24 | 7017 |
| SD Dual | 94.27 | 7039 |

7006–7039 / 7680 LC (91 %), 25 / 32 EBR, latency 24 in every mode (28 since the published version). router2 also closes HD HDMI (82.7 MHz,
seed 1, one profile run); the other configs were not tried with it.

## How it is built

- **Shell**: Hawser's (vblank-zone sequencer, shared glide on K1 / K2 / K4 / P12, generated avid, sync
  ring, blanking gate). One serial multiplier serves the field jobs and the line jobs.
- **Wall**: phase P = k (x - centre)(1 + b cos th) + k A sin th + push. The sway and fan are per-line
  values (the DDA's start and step), so they cost nothing per pixel. The fan runs on the sway's own angle
  a quarter turn ahead, which gives every ribbon its own amplitude and phase.
- **Fine store** 64 x 64 cells of {D10, L6} over the 1920 x 1080 virtual canvas, four sub-banks by (row
  parity, column parity) = one registered read per bilinear tap, 16 EBR. Written once per field: a
  one-pole filter along the line (16 px), a per-column one-pole down the lines (one more RAM), sampled
  where the row's middle is crossed.
- **No pixel-rate multiplier**: the writer stores the push already scaled, D = push px x m9 / 256
  (m9 = the ribbon frequency's mantissa), so the pixel path only shifts it by the frequency's octave.
  Per cell three radix-4 serial products run in 4 clocks: L x Camera (the width value), L x the line's
  gain Km (= Camera x m9 x (128 + S) / 256: the push L / 2 and the extra sway L S / 256 in one product),
  |dL| x Camera x m9 (Part). Cost: Camera, the line's sway and Waves reach the push one field late.
- **Colour store** 32 x 32 cells of {U8, V8}, 4 EBR, bilinear ACROSS only. Down the rows an 8-pixel
  ordered dither picks the upper or lower row per pixel, and the output's chroma box (two 8-sums)
  averages that out exactly. Image-mode luma is 28 + 3 L from the fine store.
- **Collision-free single bank** (`no_rw_check` on all stores): fine cell c is written when cell c + 1
  completes, by which time the display's taps are c + 1 and c + 2; the colour cell one colour cell later.
  The read clamps to the rows / columns the writer reached last field (latched every field).
- **Output**: chroma [1 2 2 2 2 2 2 2 1]/16 (8-back tap in a block-RAM ring, per-line resync), luma
  [1 2 1]/4 on the same centre, luma 13/16.

## Fit history (all 2026-11-21/22)

1. First version: 8,954 LC (116 %). Three yosys multipliers were 800 LUT (push x m9 311, L x sway 299,
   cell gain 190), and a full bilinear on a Y6 U5 V5 colour store 850 LUT + 440 FF.
2. Push pre-scaled at write time (no pixel multiplier), dithered colour rows, colour-store column DDA at
   stage 10 instead of a 10-stage delay of the column: 7,415 LC (96 %), 61.7 MHz (routing).
3. Fan on cos th (no second oscillator), glide on four knobs only, 3-bit weights for L and chroma, 8-bit
   luma delay, start phase accumulated in n_p0: 6,941 LC (90 %), 93 MHz.
4. **router1 stalled on SD Analog** (900 s timeout): `n_Km3 <= Km + 2 Km` sign-extended put n_Km[18] on
   two inputs of one LC (`dupin.py`: 1 LUT with duplicate inputs). Tripled on the magnitude instead;
   dupin clean on all six, then 6/6 on seed 1.

## Renders (GHDL, `.kelp_work/sim/`, `.kelp_work/sim.sh`)

Hardware-colour copies are `*_hw.png` (U/V swapped back). 720p60 dec 1 with the bear and the portrait:
defaults, Part, Image, Osc, P12 0 / 1023, Fat = Dark, K6 0; NTSC dec 1; 1080i5994 and 1080p dec 1.
A decimated render at 1080p timing shows only one corner of the canvas with the whole image squeezed into
it, so the bending looks 4x too strong: judge at 720p dec 1 or 1080p dec 1.

Tuning done from the renders: width law `Width + 2 L - Camera` (the first law, `Width + 2 L`, left dark
and bright both fat and the picture unreadable); Part gain / 4 (it shredded into blobs); Round shade
6/16 .. 16/16 over 160 phase units; hairline floor 36/512.

## Known limits / to check on hardware

- Sims can't show: the HD HDMI bar risk (conditioning is built in), the generated-avid parity, real
  line-length wander, block-RAM start-up.
- Ribbon edges show small steps where the push changes fast (4-bit bilinear weights across a cell).
- Hard picture edges at Camera 100 % fold the ribbons into loops (by design: the climax); turn Camera
  down for a clean engraving.
- SD shows the centre 1440 of the virtual canvas (4:3), so fewer ribbons are on screen for the same K1.
- Image mode: dark picture areas are dark hairlines (brightness 28 + 3 L).
