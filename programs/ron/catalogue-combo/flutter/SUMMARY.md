# Flutter — summary

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **Clean bands.** `p_flt` (stages 2 to 5) makes a smoothed copy of Y, U and V: averages over cells of 8 px (SD 4), slewed down the screen by a
  one-pole (1/4 a line at 1080p and 720p, 1/2 at SD and interlaced), one 256 x 32 state (`r_flt`, 2 RAM), drawn as straight lines between the cell
  centres. A pixel further away than a limit keeps its own value (luma 112 for few levels, 40 for 16; colour 48 and 24), so edges stay sharp.
  The band and the levels come from that; at Full only the band does, the picture itself is the input. The field's first line loads the state and
  uses the input. Every cell reloads the drawn line, so there is no running sum. Always on; S11 Dither is as before. Reading of the open question:
  always clean, not a switch. Grain on a still scene, 720p, change per frame: default 14.8 -> 8.8, Band Slide levels 17.4 -> 4.7.
- **K4 and K5 step through 2, 3, 4, 6, 8, 12, 16 and Full**, now labelled. Luma: level = t * N >> 10, table back to 64 .. 939 (`f_lum`; 16 levels as
  before, bit for bit). Chroma: distance from grey through a table (`C_CROM`, 1 RAM, U and V in turn): the lower the setting, the stronger the
  colours: first level 224 / 176 / 144 / 120 / 100 / 80 / 64 from grey, from 40 on (16 levels: from 32, as before). Default = 16 on both (was 4 bits
  at 448 / 468). Label index at program load until the knob has been at 8 or more once (`s_livel`, `s_livec`).
- **K2 Waves** is squared (k * k >> 6, serial on the existing 16-clock counter): 0 .. 1.1 waves in the first quarter, 4.2 at the middle, 16.8 at the top.
  Default 71 -> 270, 200 -> 453, 600 -> 784: the same waves (1136 / 1139, 3200 / 3206, 9600 / 9604 per line). The knob acts one field later.
- **Presets.** Band Slide and Amp Steps have their first values back in all twelve controls, converted to the new knobs (Band Slide K4 4, K5 4 levels;
  Amp Steps K4 2, K5 2, so it comes out in colour now); Ripple Fringe only converted. The chroma dither of the few-level settings is +-12.
- **Same speed in every format** (1080p30 is the reference): the wobble steps by 4 / 5 / 8 / 10 eighths at 60 / 50 / 30 / 24-25 fields a second
  (`f_fields`, `s_spd_e`, three more bits under `s_fphase`). At 720p and 480i, Full levels, K2 0, the picture after 30 and 40 fields equals the old one
  at half the step (d 1.2, 1.3). The glides of K2 and P12 stay per field.
- **Outer columns**: the output's [1 2 1] takes the first and last pixel as their own neighbours (they were 1/4 too dark).
- Against 1.0.1 at 1080p30: power-up d = 25.5, big 0.021 (the grain and specks in the flat colours are gone; same waves).
- Latency 20 -> 24. `no_rw_check` on `r_flt`: a cell is written while the reads are one or two cells further on (cell 0 after the line).
- Size 5,572 cells (was 4,047), 25 RAM on HD Analog (was 22, so 29 on SD Dual); Fmax HD Analog 91.22 MHz (seed 1), 83.59 (seed 2), HD Standalone 89.45 / 85.19.

Everything further down is of the versions before (bit depths instead of levels, latency 20).

Catalogue combo #60 (seed 20260921): magnetic warp (wobble) + posterize.
v0.1.0 was flashed and liked ("flutter is good", 2026-09-12); v0.1.2
(2026-09-13) swapped the edge fill for the address clamp and reworked the
clamp's timing, and was never re-checked on hardware. v0.2.0 (2026-10-12)
is the first finalizing pass, built from a review of v0.1.2. The v0.1.2
sources are in git 3fa438d; its vmprog is in `.flutter_work/flutter_v012.vmprog`.

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 91.22, SD Analog 88.73, HD HDMI 93.92, SD HDMI 90.45, HD Dual 82.29, SD Dual 83.23, HD Standalone 89.45, SD Standalone 84.73; HD HDMI HSYNC -0.90 ns.

## Controls (v0.2.0)

| Control | Does |
|---|---|
| K1 Wobble | displacement amplitude, 0–255 px |
| K2 Waves | vertical wavelength: line-phase step, 0 (the whole frame sways together) to 64 lines a cycle. Glided |
| K3 Speed | bipolar, squared, ±2.3% centre deadband. The v0.1 top speed (one cycle in ~4 s) is now at ~30% from centre; the top is ~15× that (~3.5 cycles a second) |
| K4 Luma | luma levels, 1–8 bits. Also the bands: each posterized level slides as one band |
| K5 Chroma | chroma levels, 1–8 bits (1 bit = −/grey/+ per channel) |
| K6 Spread | how far apart the bands are: up to (N−1)/N of a cycle (Phase), or a gain of 0.125–1.12 (Amp) |
| S7 Bands | Phase: band k of N is k/N of a cycle × Spread ahead / Amp: band gain 0.125 + level × Spread (dark bands calm, bright bands swing) |
| S8 Wave | Smooth: sine / Snap: a flat-topped wave (255·tanh(4s)/tanh(4)), so lines jump between two offsets |
| S9 Chroma | Together / Quarter: chroma reads a quarter wave apart (fringes) |
| S10 Edges | Fill: reads off the line take its own edge pixel / Mirror |
| S11 Dither | Off / On: a 2×2 ordered dither, applied before the wobble so it travels with the picture |
| P12 Twist | horizontal phase step: 0 = pure line wobble, up = 2-D ripple (257 px a cycle at 100%). Glided |

## v0.2.0 changes (from the v0.1.2 review)

Bugs:
- The chroma posterizer had no neutral level: it put levels at (k + ½) ×
  step, so grey (512) became U = V = 576 at the default 3 bits, a
  pink/magenta cast over every neutral, and U = V = 768 at 1 bit. It is now a
  centred mid-tread quantizer: levels at 512 ± k × step, clamped 64..960.
- The luma posterizer lifted black at low depths (64 → 128 at 2 bits, → 256
  at 1 bit) and topped out at 768 at 1 bit, so 1 bit gave two greys. Luma is
  now normalized to the video range ((y − 64) × 1.168), cut to L bits,
  bit-replicated, and scaled back (× 0.855 + 64), so black (64) and white
  (~940) are always levels. 3 bits looks nearly as before.
- S8 Order did nothing unless Dither was on: a pixel shift commutes with a
  per-pixel quantizer, so "posterize then wobble" and "wobble then
  posterize" gave the same picture. Posterize now happens once, on the
  write side, and S8 is Wave Smooth / Snap.
- Pot noise on K2 and P12 jumped the picture. One step of the 8-bit Waves
  value moved the phase at the bottom of a 1080-line frame by 0.066 of a
  cycle, which is up to ~100 px at full Wobble. One step of Twist moved the
  right edge by up to ~47 px. Both now use all 10 bits (4× finer) and glide
  by ⅛ of the gap per frame (the phases are 18 bits).

Hardware contracts:
- U/V are swapped on rows whose hsync→avid parity differs from the row
  above. Each row replays the row above from the line buffer, the same case
  as drape v1.3 and benday.
- Read and write banks are latched per line at the avid rise. The read
  pipeline's tail now runs ~19 clocks past the avid fall, and that is past
  hsync on the SD/PAL front porch (12–16 clocks).
- HD HDMI bar conditioning, as on damier v0.4.4: [1 2 1] on Y/U/V, then luma
  scaled to white ~777. Posterized steps are near-full-swing edges that move
  every frame, which is the known trigger.
- no_rw_check on all six line-buffer RAMs. A bank is only read while the
  other one is written, and the write bank's read data is discarded.
- Latency 14 → 20, the same in all modes.

Controls:
- Bands follow K4: the band is the pixel's posterized luma level, so each
  flat poster region slides as one piece. At 1 bit, light and dark split
  half a cycle apart at full Spread. At 8 bits the phase follows luma
  smoothly. The default 3 bits gives the same 8 bands as v0.1.
- Speed is squared, as above. The default (600 → 584) and Ripple Fringe
  (700 → 611) were moved so they keep their v0.1 speeds.
- K4/K5 change depth only 12 counts inside a new zone (hysteresis), so a pot
  resting on a boundary doesn't flicker the whole picture.

## Build

`./build_combo.sh flutter` → `out/rev_b/ron/catalogue-combo/flutter.vmprog`.
v0.2.0 (2026-10-12): 6/6 on seed 1 with router2. HD 79.4 / 81.6 / 81.1 MHz
(Analog / HDMI / Dual); SD 72.6 / 74.3 / 82.2 MHz (27 MHz needed). 4,161 LC
(54%), 22 EBR, and no transparency emulation (yosys `emulate_transparency`
count 0). v0.1.2 was 3,304 LC, and its HD HDMI barely passed at 74.3 MHz.
NOT FLASHED, NOT COMMITTED.

v0.2.3 (2026-10-17, resolution scaling): 6/6 on seed 1 with router2. HD
74.4 / 81.0 / 75.3 MHz (Analog / HDMI / Dual); SD 81.1 / 73.3 / 84.5 MHz.
4,390–4,404 LC (57%; +~225), 22 EBR. HD Analog is seed-marginal before and
after the change (critical paths are the stage-12 sine × amplitude multiply
and the edge clamp → line-buffer address, both pre-existing): seeds 1–4 gave
76.9 / 72.7 FAIL / 79.2 / 81.2 MHz on v0.2.2 (before) and 74.4 / 78.5 / 76.3 /
67.9 FAIL on v0.2.3. The builder's seed retry covers it.

## v0.2.3 — resolution scaling (2026-10-17)

The wobble was fixed-pixel: K1 meant ±255 real pixels in every mode (1.5×
too strong relative to the screen at 720p, 2× at SD), and the Waves step was
per field line (1.5× more waves at 720p, 4.4× at 480i, where it became
fine horizontal streaks). Now everything is on a virtual 1080-line canvas
from the timing ID (`registers_in(8)`, as in mondrian v1.0.2):

- K1 amplitude → real px: ×1 at 1080, ×2/3 at 720p (`(a·171+128)>>8`),
  ×1/2 at SD (720 px span 1440 virtual units).
- Waves phase step per field line = `(s_gw · ys) >> 10`, ys the Q4.8
  virtual line step (1.5 at 720p, 2·1080/486 per 480i field line). A
  free-running 16-clock serial multiplier, since both operands only change
  at vsync.
- Twist phase step per pixel = `(s_gt · xs) >> 5`, xs the Q.1 x step.

At 1080p every step is exactly 1.0, so the picture is bit-identical. At SD
the ripple is the left 1440-unit window of the 1080 pattern (Twist's phase
starts at x = 0). The 12-px edge clamp stays in real pixels (it covers the
capture's blanking columns). Glides and Speed still advance per vsync, so
at 480i they run at the field rate, as before.

## Open / next (Tier 3, not built)

- K1 range: 255 px is only 13% of an HD line. A squared curve to ±511 px
  would keep fine control low and give a bigger top.
- Amp mode bipolar: alternate bands swing opposite ways, so the bands shear
  apart.
- ~~Twist / Waves in screen units, so SD and HD show the same ripple
  count.~~ Done in v0.2.3 (virtual 1080-line steps).
- The top row shows the previous frame's bottom row. The first active line
  reads a bank last written in the previous frame. It's 1 line, and v0.1
  did the same.
- Chroma is stored at 2-px resolution. Full resolution costs +4 EBR.
- Presets are still hand-written (4 of 8). Capture them from the device once
  the look settles.
