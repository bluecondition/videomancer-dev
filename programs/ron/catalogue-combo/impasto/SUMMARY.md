# Impasto — summary

Catalogue combo #23 (seed 20260916): value-noise displacement + Kuwahara-lite
oil-paint smoothing. v0.1.x was flashed and liked ("impasto is good",
2026-09-11); the v2 edge clamp (v0.1.3, 2026-09-13) has no hardware
confirmation on record. v0.2.0 is the first finalizing pass, built from a
review of v0.1.3; Ron flashed it and said "looks good" (2026-10-12), then
asked for the colour brush and the vertical brush (v0.3.0).

## v1.2.0, 2026-12-31 (Ron: light from above only above the middle of K6)

- **K6 Relief**: below the middle only the light from the side, x K6 / 512, as in v1.0.x. From the middle up the light from above comes in,
  from nothing to v1.1.0's strength at 100 %; the side light goes on as before. In code (stages 13 to 15): with r = the low 7 bits
  of Relief the sum is r x (side + 2 above), plus the whole side term above the middle (`s_rh13`); below it the vertical term is held at 0 (`s_iv`).
- Against v1.1.0 (720p, faces): K6 0 d 0, 100 % d 0.5, power-up (63 %) 13, 78 % 7. Below the middle against v1.0.1 only the sides of the
  screen differ (the relief that runs out to the edges, v1.1.0).
- 7,243 cells, 27 RAM, 93.4 / 94.7 MHz (HD Analog, seeds 2 / 1). Latency check PASS, 24.
- Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 93.37, SD Analog 97.60, HD HDMI 99.65, SD HDMI 99.07, HD Dual 92.07, SD Dual 84.20, HD Standalone 92.67, SD Standalone 97.65; HD HDMI HSYNC -1.03 ns.

## v1.1.0, 2026-12-31 (approved changes of the published-set review)

- **Relief out to both sides** (p_brush stage 7). Where one brush window is off
  the picture, the relief now uses that side's last whole window mean (`s_wrh`;
  on the left the one of the line before, `s_wlh`) instead of being 0. The
  centre pixel in its place, the first idea, was grainy and still left a step.
  In Steer the outer 12 columns are mirrored at the inset; Warp keeps the clamp.
  Palette Knife at 720p, mean change from column to column: 31.6 at the left
  line and 35.1 at the right one before, 9.6 and 16.1 now, typical 7,
  mid-picture up to 16.5.
- **Scale and Stroke sweep.** The noise front end is Tremor's: K1 over 7
  octaves (4 to 512 px at 1080p), K3 over 3 (x1 to x8), both eased by 1/8 of
  the gap a field, the field zooming about the screen centre (sequencer states
  5 to 25, one serial multiplier). `C_STEP` holds 64 steps an octave as in
  Tremor; `C_FINE` divides each by 16, because one table step moved the picture
  by 50 in a single field. A whole octave catches K1 one count around it. Both
  displays are 0 to 100 %, since an even range can't show a logarithmic size.
  Default 410 is 439 (32 px) and Stroke 96 is 0 (x1), with the same pattern to
  the pixel; Wet Canvas has the same cell size, its cells lie elsewhere.
- **Light from above** (`stS`, 2 EBR). A second column average per 4 px, without
  the restarts and with the vertical brush's time constant, is taken from the
  line's mean of both windows; the difference runs in straight lines from group
  to group (`s_iv`, about 7 px late) and is added to the side relief before the K6
  gain. The mean of both windows instead of the picked one, because the pick
  jumps from line to line and made edges fuzzy. Bright strokes have a light top
  and a dark underside.
- **S10 labels changed over** (Right, Left; the switch positions look as
  before). With light from above, bright paint stands up, and then the first
  position is lit from the upper right.
- **Router stall cured** (`f_x23`). 2x + x on sign-extended operands put one net
  on both inputs of a cell (two places in v1.0.1, one more here), and seed 2
  hung on one connection. The two top bits are now written out; same values.
- **Same speed in every format.** Drift steps in eighths of the 1080p30 step
  (`s_kd8`: 60 fields 4/8, 50 5/8, 30 8/8, 24 and 25 10/8).

1080p30 against v1.0.1: the same picture with K6 at 0; the power-up picture 46
and Halo Oil 7, from the light from above. Checked with the review's models:
7,222 cells (was 5,978) and 27 RAM on HD Analog, 94.2 / 94.2 / 94.6 MHz (seeds
1 / 2 / 3); latency 24.

Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 94.17, SD Analog 96.23, HD HDMI 94.17, SD HDMI 99.21, HD Dual 80.09, SD Dual 94.86, HD Standalone 97.95, SD Standalone 94.96; HD HDMI HSYNC -0.14 ns.

## Controls (v0.3.0)

| Control | Does |
|---|---|
| K1 Scale | noise cell size 4–512 px, exponential, smooth (v1.1.0) |
| K2 Drift | noise field scrolls vertically |
| K3 Stroke | noise cells stretched horizontally ×1–×8, smooth (v1.1.0) |
| K4 Brush | window 4–64 px each side, exponential (0% 4, 50% 16, 75% 33, 100% 64); the vertical brush drags ~N/2 lines |
| K5 Edge | 0 = plain box blur of both windows … 100 = hard nearest-mean pick; also the step that stops the vertical brush |
| K6 Relief | brush-stroke relief, up to 2×: left mean − right mean; above the middle also this line − the lines above, from 0 at 50 % to full at 100 % (v1.2.0) |
| S7 Noise | Warp: noise displaces the picture / Steer: noise flips the pick |
| S8 Field | smooth value noise / hard cells |
| S9 Pick | nearest mean / farthest mean (haloed oil) |
| S10 Relief | light from the upper right / upper left |
| S11 Knife | luma posterized to 8 steps |
| P12 Amount | Warp: displacement up to ±255 px. Steer: share of the picture flipped, none at 0 up to half at 100 |

## v0.3.2 changes (resolution scaling, 2026-10-17)

At SD and 720p the noise cells, the warp and the brush were fixed-pixel, so
SD showed cells ~2x wide / ~4.4x tall (field lines) and a twice-as-wide
smear. Now (1080p unchanged, pixel diff 0):
- The noise lattice runs on virtual 1080-line coordinates: the noise column
  is a Q.1 accumulator stepped by the per-mode x step (1.0 / 1.5 / 2.0 from
  the timing ID in `registers_in(8)`), the noise row a Q.8 accumulator
  stepped by the y step per field line (480i 4.44). The 13 px noise lead is
  13 real pixels in virtual units. The cell fractions take the half-unit bit.
  SD shows the left 1440 units of the 1080p field.
- Warp displacement (P12) = virtual px x 2 / x step (SD half, 720p 2/3).
- Brush (judgement call: a 4-64 px window is a stroke size, not a pixel
  kernel): the K4 table index is offset by 63/4 x log2(step) — x step for
  the window N (SD -16, 720p -9), y step for the vertical drag (480i -34,
  576i -30, 720p -9, 1080i -16), clamped at the 4 px floor. So Wet Canvas's
  64 px brush is 32 px at SD and ~43 px at 720p, same size on screen.
- Steps and indices are free-running registers decoded from the timing ID.

## v0.3.0 changes (Ron: "do 10 and 11")

- **Colour brush.** U and V get running box sums beside the luma ones. The window
  whose luma mean is nearer the centre (or farther, or the steered one) gives
  its chroma too, mixed toward the two-window average by Edge like the luma.
  Before, only luma was painted and the chroma stayed sharp. Chroma is signed
  (neutral 0) inside the brush, so the floored 1/N mantissa pulls toward grey,
  not toward green. It runs as ONE channel at pixel rate, U on odd columns and
  V on even ones, because the line buffer keeps one U/V pair per two columns
  anyway; the pair is written at the odd column.
- **Vertical brush.** A per-column IIR, state = last line's brushed value (a
  2048×10 luma RAM and a 2048×8 chroma RAM, read-modify-write one line apart):
  state += a·(brushed − state), a ≈ 2/N in half-octave steps (Brush 50% ≈ 8
  lines, 100% ≈ 32), with stochastic rounding from an LFSR so slow steps never
  stick. A step bigger than T = 48 + 3·(255 − Edge) luma codes (T/4 for chroma)
  restarts the column at the new value, so it fills regions with paint dragged
  down and stops at real edges; at Edge 0 it is a plain downward smear. The
  first line of each frame restarts every column. Relief and Knife are applied
  after it, so they stay crisp.
- **Single-bank line buffer** (aurora technique) to make room: column c is
  written ~82 clocks after the read that displays it, so one bank serves both.
  A read displaced ≥ 65 px left sees the current line instead of the previous
  one (invisible); the one read per collision that lands on the column being
  written takes the written data (explicit bypass; the EBR returns undefined
  data there).
- Ring sums are stored pre-shifted by the 1/N shift (shared by both windows):
  each sum ring is 32 bits, 2 EBR.
- Latency 30 → 21 in every mode: the nine fetch-delay stages were padding.
  The avid and steer delays to the centre pixel ride in the centre ring's
  spare bits; the noise is evaluated 13 px ahead so its steer bit is ready when
  the pixel enters the ring.

## v0.2.0 changes (from the v0.1.3 review)

Bugs:
- Relief wrapped on hard edges. The relief term (window difference × Relief / 128)
  reaches ±2038 but was held in 11 bits; at high Relief the strongest edges
  (difference > ~515 at 100%) truncated, which flips a bright relief to dark.
  Now 12 bits.
- Luma left the legal range: relief shadows went below black (codes 0–63),
  highlights up to 1023, and Knife's top step was 960. Now clamped 64–940;
  Knife's top step is 940.
- Scrolling tear in the noise. The noise row coordinate wraps every 4096 lines
  (line + drift phase), but the row after the last one was keyed as a new row,
  not row 0. For Scale ≥ 16 px (default 32 px) that gave a horizontal seam where
  the warp jumped, scrolling up the picture with Drift and on screen about a
  quarter of the time at 1080p. The next-row key now wraps with the same mask.
- Edge stripes. A window reaching past either end of the line summed blanking
  (left: the previous line's held last luma; right: the held value) or the
  capture's black columns, so the outer N px smoothed toward the wrong value
  and Relief drew a stripe down both sides. A window that reaches past the
  12-px inset is now replaced by the other window, so the edges smooth
  one-sided with no relief there. Blanking now feeds zeros (the hold and its
  hold×N reset are gone).

Controls:
- P12 was dead in Steer (displacement zeroed, nothing else). It now sets the
  Steer coverage: the pick flips where the noise is below P12/2, so 0 = plain
  S9 behaviour and 100 = half the picture flipped, in noise-shaped patches. The
  steer bit is delayed 57 px so the mask lines up with the centre pixel (in
  v0.1 it was ~24 px off, and the last ~24 px of each line got a flat mask).
- Brush is continuous: 64 sizes, 4–64 px (was 4 / 8 / 16 / 32). 1/N is an 8-bit
  floored mantissa + shift from a 64-entry table (≤ 0.6% low); the sums are
  pre-shifted so the product is 12 × 8, split on the mantissa nibbles. The old
  step values sit at 0 / 25 / 50% of the knob, so the default is unchanged
  (16 px). 64 px max is sized for 1080p.

Plumbing:
- Centre delay 35 → 67 px (rings 64 → 128 deep, same EBR) for the 64 px right
  window; the write port moves to input stage 13. Output latency is still 30 in
  every mode (the write port is ahead of the line buffer).
- `no_rw_check` on all 10 RAMs (rings read ≥ 1 behind the write; a line-buffer
  bank is only read for the picture while the other one is written).

## Build

`./build_combo.sh impasto` → `out/rev_b/ron/catalogue-combo/impasto.vmprog`.
The v0.1.3 vmprog is kept for A/B at `.impasto_work/impasto_v013.vmprog`.

v0.2.0 build (2026-10-12): all 6 configs pass on seed 1 (router2 default).
HD Analog 87.5, HD HDMI 78.6, HD Dual 91.5 MHz; SD Analog 88.3, SD HDMI 83.0,
SD Dual 88.5 MHz. About 5,600 LC (73%), 23/32 EBR. v0.1.3 was 81–92 MHz HD
(HD HDMI 78.1) at ~5,000 LC. Standalone yosys: emulate_transparency 5 → 0.

v0.3.0 build (2026-10-12): all 6 configs pass on seed 1. HD Analog 81.3,
HD HDMI 88.5, HD Dual 87.9 MHz; SD Analog 89.7, SD HDMI 91.6, SD Dual 86.0 MHz.
6,127 LC (80%), 25/32 EBR. The v0.2.0 vmprog is kept at
`.impasto_work/impasto_v020.vmprog`.

v0.3.2 build (2026-10-17, resolution scaling, router2 default): all 6
configs pass on seed 1. HD Analog 87.3, HD HDMI 87.6, HD Dual 89.3 MHz;
SD Analog 93.5, SD HDMI 92.5, SD Dual 88.7 MHz. 6,307-6,338 LC (82%),
25/32 EBR (+~200 LC over v0.3.0). Not flashed.

HW status: v0.2.0 flashed, "looks good" (Ron, 2026-10-12). v0.3.0 flashed: "Looks really good on hardware" (Ron, 2026-10-12) — HW-validated.

Presets: hand-written (Default, Wet Canvas, Palette Knife, Halo Oil). Wet Canvas
now gets the 64 px brush (K4 1023). Palette Knife's P12 1023 is now meaningful
(Steer at half coverage). Recapture with capture_preset.sh when the look settles.

Community port (stock LZX SDK, router1, all 8 configs, 2026-10-18): `[firmware] seed = 2`.
v0.3.2 stalls router1 on seed 1 (60-min limit); seed 2 builds all 8, own HD timing
106.1 / 99.6 / 92.9 MHz (Analog / HDMI / Dual), max 6769 LC.
