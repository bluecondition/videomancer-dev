# RUTT ETRA — classic scan-processor Z-displacement

Incoming video re-rendered as horizontal scanlines vertically displaced by
luma — the classic Rutt/Etra look: bright material rises out of a sagging
dark floor, glowing lines on black, with hidden-line terrain occlusion
(each nearer line drops an opaque skirt hiding the lines behind it).

## v1.1.1, 2026-12-31: Ron's answers on the question page

- **Presets as first made**: Green Phosphor, Topographic, Flyover and Deep Cut are back on the settings they were made on (K1 512, K2 128, K4 512, K5 512,
  K6 300, S8 On, S9 Luma, S10 Run, S11 Positive, plus each preset's own values; Deep Cut S7 on). TOML only.

## v1.1.0, 2026-12-31: approved changes of the published review

- **Soft limit for the relief** (`p_write` W4). With M = the reach (252, or
  8 x spacing - 8 below 32-row spacing): sag up to M/2 as before, half the rise
  up to M, a quarter above. Full brightness at P12 100 % ends at 255 rows (8 x
  spacing - 3 when dense), so nothing sits on a flat limit any more. Power-up
  (largest sag 39 rows) is untouched. No added latency.
- **The top band is filled** (`p_position`). After vsync the row bookkeeping
  runs 8 x spacing virtual rows ahead in the blanking (`s_pre`, one row per 4
  clocks, at most 2272 clocks), so at the first active row all 8 banks have ages
  on the rolling grid above the picture; that row's profile is written into all
  of them (`s_wall`). No extra RAM. The first row itself stays black (the banks
  are being written). The fade-in of the field's top line (`s_fade4`) is gone:
  lines now roll in from above. Below the filled band the picture is unchanged.
- **Terrain and Fire** (A8). Terrain: the brightness comes from its own table,
  which follows the height, so peaks glow in both positions of S7; with S9 on
  Luma it is shaded by height (S7 Bright + Luma is as before). Fire: a ramp of
  eight steps by brightness (`C_FY/FU/FV`), deep red - orange - yellow-white;
  S9 Luma takes the dark end down to half. Fire goes by brightness, not height,
  because the shading of Fire did so before.
- **K1 is held** until the knob is 4 counts away from the value last taken over
  (`s_k1h`), both ends included. (Waver of a resting knob was never measured.)
- **K3 all the way down is White**: a small value is the label index only until
  the knob has first read a real position (`s_k3_live`).
- **Roll runs at the 1080p30 speed in every format** (`s_rsq` -> `s_rspd`): x 16
  at 30 fields a second as before, x 8 at 60, x 10 at 50, x 20 at 24 and 25.
  720p60 after 80 fields equals the old picture after 40 (d 0.0).
- W0 now subtracts black (64), so the contrast multiply has W1 to itself; same
  numbers, and HD Analog went from 75.1 / 79.2 to 91.3 / 85.3 MHz (seeds 1 / 2).
- Preset "Init" in front.
- Check at 1080p30, `street`, below row 300: d 0.00 at power-up, Negative,
  Contrast 100 %, Peaks Bright. Whole picture: power-up d 4.4 (top band).
- Not done: the presets that drifted when the power-up settings were saved
  (waits for Ron: as they look today, or as first made).
- HD Analog 5854 cells, 24 RAM; HD HDMI 88.2 / 85.1 MHz. Latency 16.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 91.32, SD Analog 88.62, HD HDMI 88.16, SD HDMI 89.60, HD Dual 80.12, SD Dual 83.40, HD Standalone 84.65, SD Standalone 84.80; HD HDMI HSYNC -0.43 ns.

## Engine — rotating-bank displaced-scanline gather

Displacement is one-sided (down from the source row), so every line that can
cross the current pixel comes from a row **above** it. Every Nth active row
("sampled row") converts its luma — after contrast gain and a horizontal
smoothing IIR — into `{disp[7:0], bright[3:0]}` per column (columns
decimated ×2) and writes it into one of **8 rotating BRAM banks**
(1024×12 = 3× 1024×4 EBR each, 24/32 EBR total). Per display pixel, 8
parallel candidate tests (`age_k − disp_k` vs the stroke window) find hits;
a recency-priority resolve (rotate hit vector by head, priority-encode)
picks the nearest source row — which is exactly the hidden-line rule.
Skirt = any candidate with `age ≥ disp` covering the pixel.

- Max displacement = 8 × spacing − 1 (capped 255): denser line fields have
  proportionally shallower relief — inherent to the 8-bank window.
- Ages are per-bank saturating counters advanced at row start (active lines
  only); banks invalidated at vsync (idempotent under serration). The bank
  being written is masked (`age = 0`) — iCE40 read-during-write is undefined.
- Per-bank registered read address (`attribute keep`) so the placer sits
  each copy beside its own EBR group instead of routing one high-fanout net.
- P12 Relief scale is glided (ease diff/4, ±1 deadband) so pot noise can't
  make the whole line field breathe.
- **Connected strokes (v0.2)**: each display pixel draws the segment from
  the previous half-column's height to its own (midpoint subdivision of the
  x2 columns: phase 0 = prev->mid, phase 1 = mid->this), tested as
  `age-lo >= 0 and age-hi < T` — steep relief stays one continuous line.
  Segments are dimmed by their vertical extent (span > T: 1/2, > 4T: 1/4) —
  a fast beam sweep deposits less light.
- **Relief normalised to the window (v0.2)**: effective scale =
  scale × min(spacing,32)/32, so dense line fields (dmax down to 63) sweep
  the same relative range as sparse ones instead of clipping flat by 10%.
- **Smoothing lag cancelled on READ (v0.2)**: the one-pole IIR delays
  features by 2^s−1 px; the display reads the (already complete) stored
  rows 2^s px ahead, clamped at the measured last column — no latency cost.
- **Roll (v0.2)**: line-grid phase in units of one spacing (16-bit, wraps
  free); first sampled row = phase × spacing at vsync; the field's top line
  has its brightness × phase so new lines fade in instead of popping
  (until v1.1.0: now they roll in from above the picture).
- 15-clk latency, identical across modes; blanking-gated; drawn luma capped
  at 768; generated palette stored U/V-swapped (Video colour passes source
  chroma dry, no swap).

## Controls

P12 **Relief** (headline, glided). K1 Scan Lines (density, CW = denser),
K2 Thickness/Glow (stroke 1–8; graded glow halo fades in from T=3: T3-4 inner 1/4 outer 1/8, T5-8 inner 1/2 outer 1/4 — moved off S10 in v0.2.1), K3 Line Color (White/Green/Amber/Cyan/Magenta/**Video**
= source chroma ×2 at the drawn pixel/Fire/**Terrain** = altitude tint from
the line's luma band — was disp[7:5], which collapsed to 1–2 colours at
dense lines or low relief), K4 Contrast (unity at center), K5 **Roll**
(bipolar, centre still, quadratic, ≤0.23 spacing/field; replaced v0.1's
Backdrop ghost), K6 Smoothing (IIR shift 0–7). S7 Peaks Bright/Dark, S8 Hidden Line, S9 Shading
Banded/Luma, S10 Roll Motion Run/Freeze (v0.2.1; freezes the K5 roll phase in place), S11 Positive/Negative.

## Status

**v0.2.4 (2026-10-18): resolution scaling, built, not flashed.** Every
vertical quantity counted FIELD rows, so 720p drew 2/3 of the scan lines and
SD a few broken lines with 2x relief. Now rows are VIRTUAL 1080-line rows:
each active row advances the bank ages by the virtual rows it spans (`s_ka`,
from a Q4.8 y step per field row keyed on the timing ID, x2 for interlace;
1 at 1080p, 1-2 at 720p, 4-5 at 480i), the spacing counter runs in virtual
rows (biased +1, test after subtracting the row's advance; the decision is
precomputed every clock -- inline it cost ~13 MHz on HD Analog), and the
stroke window is max(T, ceil(y step)) rows so thin lines still land on a
field row (beam-speed dimming keeps the virtual T). Spacing 8..71,
displacement <= 255, thickness, halo and roll are then the same fraction of
screen height everywhere; horizontal work stays pixel scale. 1080p
bit-identical. Sims: 720p r 0.87 / edges 0.93 vs 1080p (was 0.11 / 0.24),
SD shows the full line field. 6/6 with the default build
(`./build_programs.sh ron ruttetra`, router2): HD Analog 77.63 (seed 1),
HD HDMI 74.42 (seed 1, thin), HD Dual 76.29 (**seed 2**, seed 1 stalled
router2), SD Analog 73.18 / SD HDMI 73.41 / SD Dual 80.35 (seed 1);
6078-6086 LC (79%), 24/32 EBR.

**v0.2.1 (2026-10-07): built, not flashed.** Glow moved from S10 onto K2
(graded halo fades in from T=3), S10 = Roll Motion Run/Freeze. 6/6:
HD Analog 75.6 (seed 1), HD HDMI 74.35 (**seed 5**, marginal), HD Dual 75.1
(**seed 4**), SD Analog 72.7 (1), SD HDMI 77.0 (1), SD Dual 72.6 (**seed 2**);
~5990 LC (78%), 24/32 EBR. v0.2.0 source + vmprog kept in `.ruttetra_work/`.

**v0.2.0 (2026-09-28): FINAL — signed off by Ron ("looks good as a final version").** Connected strokes +
beam-speed dimming, relief normalised to the window, smoothing-lag
compensation, luma-band Terrain, Video line colour (replaced Ice), K5 Roll
(replaced Backdrop). 6/6: HD Analog 80.9 (seed 4; seeds 1-3 stall/miss),
HD HDMI 78.4 (seed 2), HD Dual 75.1 (seed 1), SD 72-77; ~5730 LC (75%),
24/32 EBR. v0.1.1 source + vmprog kept in `.ruttetra_work/`.

**HW-validated** (2026-09-04: "looks great" on first flash). v0.1.1 adds a
thin-stroke shading lift (+3/+2/+1 bf1 steps at thickness 1/2/3, clamped at
the 768 luma cap) — thin lines integrated less light and read dim.
v0.1.0: 6/6 timing-closed (HD 77.2 / 78.2 / 77.6 MHz, seeds 1–2),
~4070 LC (53%), 24/32 EBR.
