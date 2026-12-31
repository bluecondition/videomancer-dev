# Halation — summary

Catalogue combo #5 (seed 20260912): bloom / glow / soft focus + magnetic
wobble. v0.1.x (2026-09-10..13) was flashed and liked ("halation is good",
2026-09-11). v1.0.0 is the finalizing pass, built from a review of v0.1.2,
verified on hardware and signed off by Ron on 2026-10-12. Presets are still
the hand-written ones.

## v1.1.0, 2026-12-31 (approved changes of the published-set review)

- **K6 Period no longer jumps.** The line phase starts at frame phase - 540 x
  step (p_ctrl, states 11, 12, 4), so the waves are counted from mid-height; it
  advances on picture lines only (`s_line_act`). The step keeps four more bits
  (1/2^20 turn). A move of one count is ignored (state 1; 0 and 1023 always
  count, and the first 15 frames follow the knob), and Period^2 eases by a
  quarter a field (state 9). K4 400, still wobble, 720p: K6 800 to 801 changes
  the picture by 0.0 (was 57), 800 to 802 by 61 (was 84), spread over about
  eight fields.
- **Presets.** Warm Bloom, Loose Glow and Dream hold the values they were
  first made with (P12, K2, K3, K5 and K6 had drifted with the defaults).
- **Dark left edge at 50 and 25 Hz.** The blur's clearing zone is 1024..1279
  blank clocks (was 512..767, which line gaps of 700 to 830 clocks reached),
  and the blur width latches at 1023. S11 Soft at 720p50 now matches 720p60 at
  the left edge.
- **Round glow** (`p_vert`, `lbS`, 2 EBR). Each line's glow is averaged with
  the lines above it, per 4-px column: S += (new - S) x a / 64, a = 2.5 / box
  width, at least 1/16 per 1080-line row (720p 6/64, SD 9/64, twice that for
  interlaced fields). The result feeds both glow buffers, the half-rate one
  interpolated. The first line after the frame gap loads the column as it is.
  From about two thirds of K3 up the glow is wider than tall (the 1/16 floor keeps
  the downward lean at 15 lines).
- **Deep red halo.** The halo adds 1/4 of its strength as light (was all of
  it), 1/2 to u and 1/8 to v (were 1/4 and 1/16, same hue). The added light may
  lift luma to 940 without halo, falling to 798 as the halo reaches full
  strength at 25% of P12 (`s_lim`); a pixel already brighter than that keeps
  its own luma. Default on the street clip: mean luma 820 to 631.
- **Same speed in every format.** The roll steps in eighths of the 1080p30
  step (`s_spd`: 60 fields 4/8, 50 5/8, 30 8/8, 24 and 25 10/8), with three
  fraction bits under the frame phase.
- `no_rw_check` on lbS: a column is written while the read is two columns
  further on, and the write stops with the line.

Checked with the review's models: 6,047 cells and 28 RAM on HD Analog, 98.8 /
96.1 MHz (seeds 1 / 2); latency 16.

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 98.79, SD Analog 101.68, HD HDMI 95.10, SD HDMI 96.29, HD Dual 92.63, SD Dual 95.05, HD Standalone 96.20, SD Standalone 90.52; HD HDMI HSYNC -1.32 ns.

## Controls (v1.0.0)

| Control | Does |
|---|---|
| K1 Glow | bloom gain (0–4× the light above threshold) |
| K2 Threshold | luma the blur must exceed to bloom, black .. ~white (64 + 0.81·K2) |
| K3 Radius | blur width 7–255 px, exponential knob (127 px max in SD); height follows (v1.1.0) |
| K4 Wobble | per-line sine displacement, 0..±255 px |
| K5 Rate | wobble roll speed, bipolar, centre = frozen |
| K6 Period | vertical wavelength of the wobble |
| S7 Warp | wobble moves picture and glow / the glow only |
| S8 Tint | glow neutral / warm |
| S9 Energy | wobble amplitude scaled by each row's mean luma |
| S10 Blend | glow added / screened |
| S11 Focus | sharp picture / the picture replaced by its blur |
| P12 Halo | red halation: the un-warped glow read at ±d and added on top. Rises as a wider glow (gain full at 25%), then splits into twin red ghosts; d = (P12/4)²·width/2¹⁹, up to 1/8 of the width |

## v1.0.0 changes (from the v0.1.2 review)

Bugs:
- The glow was written at the picture's address, but the box blur lags its
  input, so the glow trailed 14 / 6 / 2 px to the right of each highlight
  (Radius high / mid / low), and Soft shifted luma off its colour. The glow
  now has its own write port at its centre column (newest sample − n − 7,
  exact for every width; measured with a register-level Python model).
- Screen subtracted glow-excess × luma rather than glow × luma, so below ~22%
  Glow it darkened highlights (and still did at Glow 0). It is now a real
  screen: y + light·1.125·(940 − y)/1024.
- Luma clamped at 1023 (full scale kills chroma on hardware); now 940.
- Threshold spanned 0–1023 against a blur that never passes ~940: the top 8%
  of the knob gave no glow. Now 64..~895.
- Energy overflowed in SD for rows averaging above ~728 (bright rows lost their
  wobble). Energy is now the row's mean luma, scaled per mode.

Controls:
- Radius was 2 bits (9 / 17 / 33 px; 25–75% of the knob did nothing). Now two
  cascaded running boxes of width n = 4..128 share one 256×16 EBR ring
  ({luma, box-1 mean} written together, read n back); 1/n is an 8-bit mantissa
  plus shift from a 128-entry case table indexed by K3. The running sums are
  re-zeroed in vblank (avid absent 512–767 clocks), where n is also latched, so
  they never drift. The blur input is padded with the line's own inset edge
  pixels (right edge first, then the left edge as the next line's lead-in), so
  glow reaches the borders.
- P12 was a second Glow amount whenever Wobble was 0. It is now the twin-ghost
  red halo above, read through a quarter-rate copy of the glow buffer whose one
  port alternates between the two ghost addresses every clock. This also
  removed the constant 16-px picture shift (and the ~29 px repeated-column band
  at the left edge) that the old current-line halo needed.

Structure / timing:
- Base Y/U/V are written one clock after the input (was 8); the base read runs
  4 clocks behind the glow read so both meet at stage 8. Latency 14, all modes.
- `no_rw_check` on every RAM (the transparency emulation is gone).
- First build missed HD at 63–66 MHz. Fixes: the Screen headroom clamp (two
  compares + subtract had become one LUT-broken carry chain) is now a subtract
  then a sign test; the per-line and per-frame 10×10 multiplies fed straight from
  SPI registers (K4 × energy, Rate², Period²) take locally registered knobs and
  are split hi/lo across two states.

## Build (2026-10-12)

`./build_combo.sh halation` (router2): all six configs on seed 1.
HD Analog 84.3, HD HDMI 80.6, HD Dual 80.1, SD 81.8 / 76.5 / 84.0 MHz;
5,520–5,540 LC (72%), 26/32 EBR. TOML-only edits: repack the cached bitstreams
(regenerate program_config.bin, then vmprog_pack.py) rather than rebuilding.

## v1.0.2 resolution scaling (2026-10-17)

Sizes are 1080-line pixels, scaled per mode from the timing ID
(`registers_in(8)`), so 720p and SD show the 1080p look at the same size
relative to the screen height. 1080p is bit-identical (sim pixel diff 0).
- Radius: the table index drops 15 (720p) / 26 (SD) steps. The table runs
  26 steps per octave, so the box width is x2/3 / x1/2 (SD never reaches the
  old n = 64 cap now). Before, 720p used the full 1080 widths (1.5x too wide)
  and SD used them too up to the n = 64 cap (up to 2x too long relative to
  the height).
- Wobble amplitude x2/3 (720p) / x1/2 (SD); was fixed px. Energy on: the row
  mean is normalised per mode (720p's sum/512 over 1280 px already carries
  the 2/3; SD is now sum/385, was sum/256).
- Period: the per-line phase step is x the virtual line step (1.5 at 720p,
  4.44 per 480i field line), on a 16-clock serial multiplier. It was per
  field line, so SD waves were 4.4x too long relative to the height.
- Halo spread: d uses a per-mode 1080-line width (1920 / 1280 / 960 px)
  instead of the measured width (SD 720 gave 3/4 of the height-scaled
  spread).

Build (`./build_combo.sh halation`, router2): 6/6 on seed 1. HD Analog 85.4,
HD HDMI 87.8, HD Dual 93.9; SD 83.3 / 89.5 / 88.3 MHz. 5,633-5,654 LC (74%),
26/32 EBR.
