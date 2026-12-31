# Shearposter — summary

## v1.1.0, 2026-12-31

Approved changes from the review of the published set (review page, 2026-12-30).

- **S7 Tear in bands** (`tear-looks-like-off`; p_ctrl, the per-line sequencer states 0..9). A hash of the band and a tear clock
  replaces the free-running random number. Groups of 64 virtual lines jump together, each group in its own time; the hash cuts a
  group into bands of 64, 32 or 16 lines and gives each its chance and offset. A band holds for 4 frames of 1080p30 (8 fields at 60).
  The share torn is straight in K4: 32/256 at 0, 71/256 at the default 176, all at the top (it was K4 squared, 7/256 at the
  default). Torn bands are pushed by 1/2 to all of the P12 amount, so none looks untorn. Hash checked in numpy (shares, amounts
  and neighbours uncorrelated). Torn Mosaic K4 717 -> 240, Shredder 1000 -> 500: at the old values nothing was left to recognise.
- **K5 / K6 spaced by look** (`luma-chroma-steps`; `f_xn`, `f_xn1`, `f_lrep`, `f_crep`, p_pix stages 8..14). Both are now 2 / 3 / 4 /
  5 / 6 / 8 / 16 levels and full. K6 counts strengths from grey to full colour (sign and size about 512); on 2 and 3 levels a colour
  is pushed out from about 40 codes off grey instead of from half a step. The defaults keep their points: 4 luma levels, chroma step
  64 (= "8 levels"). Change per step, of 255: K5 56, 28, 21, 17, 11, 6.5, 3.7 (was 43, 15, 5.8, 2.7, 1.2, 0.6, 0.4); K6 9, 13, 3.7,
  3.6, 4.5, 4.8, 2.2 (was 2.8, 8.3, 5.1, 4.1, 2.3, 1.2, 0.7). All presets re-pinned; Two Bit Wave and Misprint have strong flat
  colours now where they were near grey.
- **Cells take the average** (`cells-flicker-with-grain`; p_avg). A running sum over 2^k pixels along the line (the cell's width at
  1080p and SD, 3/4 of it at 720p), loaded afresh on every line, then blended line by line into the bank that is not shown (first
  line of the row loads, second 1/2, others 1/4). Grainy still clip, share of pixels that change from field to field: 4x16 cells 41 ->
  28 %, 16x8 39 -> 22 %, 32x32 38 -> 16 %, the new tears included. The picture sits about 3 lines lower than before at Rows of 4 and
  more. U/V of every line are put to the parity of the row's first line before the blend. Left out: the hold against the cell's
  previous shade, which would need a store of every cell of the last field.
- **Same speed at every format** (same-speed; `f_eighths`). The zigzag's roll and the tear clock count eighths of a 1080p30 frame:
  4 per field at 60, 5 at 50, 10 at 24 and 25. 1080p30 keeps its roll of 768. The glides still step per field.
- **Outer columns** (picture-edges; p_pix stages 16..18): the first and last pixel are their own neighbours in the output's [1 2 1].
- **Knob bottoms** (knob-bottom; `s_live`): 0..7 is the label index only until that knob has been at a real position once.

Latency stays 24: the two pad stages are used now, one for the banks' own read addresses, one for the luma table. no_rw_check: the
bank in progress is read 4 columns ahead of its write, the delay ring 2 to 129 columns behind; both proven by the shared column count.

Old against new at the power-up registers: 1080p30 d 33 (the averaging), Tear 58, Torn Mosaic 101, Misprint 128; 480i 168 / 85 / 142 /
263 (the zigzag stands elsewhere there because it rolls at half its old speed). Flat source: outer columns equal their neighbours.
Speed: at 720p60 field 107 equals field 54 of a copy that takes the full step, d = 0 (fields 106 and 108: 12.4). At 1080p30 the step
is the old 768 by the code; not simulated on its own.
Pack: 5,439 cells, 20 RAM on HD Analog; 80.1 MHz on seed 1, 82.9 on seed 2. Latency check PASS, 24.

Catalogue combo #110 (seed 20260925): pixelation + scanline shear / tearing +
posterization. v0.1.0 was flashed and liked ("shearposter is good",
2026-09-12). v0.2.0 (2026-10-12) is the first finalizing pass, built from a
review of v0.1.0. **It is not flashed yet.** The v0.1.0 sources and vmprog are
in `.shearposter_work/v010_backup/` (and in git 3fa438d).

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 80.12, SD Analog 86.32, HD HDMI 87.54, SD HDMI 79.81, HD Dual 89.90, SD Dual 83.84, HD Standalone 102.70, SD Standalone 93.01; HD HDMI HSYNC -1.34 ns.

## Controls (v0.2.0)

| Control | Does |
|---|---|
| K1 Cell | cell width 1 / 2 / 4 / 8 / 16 / 32 / 64 / 128 px, labelled, deadbanded |
| K2 Rows | cell height 1 / 2 / 4 / 8 / 16 / 32 / 64 / 128 lines, labelled, deadbanded |
| K3 Dither | 2×2 ordered dither: Off / 2 / 4 / 8 / 16 / 32 / 64 px / Cell (one threshold per cell; it moves with the shear) |
| K4 Rate | Zigzag: waves down the frame, squared. 0 = the whole frame sways as one; the default gives 38 waves on a 1080 frame, as v0.1; the top is an 8-line zigzag. Tear: share of lines torn, squared, 1.6–100%. Glided |
| K5 Luma | luma levels 1–8 bits, labelled |
| K6 Chroma | chroma levels 1–8 bits, labelled (1 bit = −/grey/+ per channel) |
| S7 Shear | Zigzag (a triangle wave rolling down the frame, so straight shear segments) / Tear (a random offset per line, new every field) |
| S8 Shift | Free / Cells (offsets rounded to whole cells: the cell grid stays on the screen and the picture steps a cell at a time) |
| S9 Cells | Lean (every line takes its own offset, so cells lean) / Slide (one offset per cell row, so rows slide as rigid strips) |
| S10 Edges | Fill (the line's own edge pixel) / Mirror |
| S11 Colour | Together / Split (chroma shears the opposite way, so colour tears away from the picture) |
| P12 Shear | amount, glided, squared: width/64 at 0 (30 px HD), v0.1's full ±255 px at ~50%, width/2 (±958 px HD) at 100% |

## v0.2.0 changes (from the v0.1.0 review)

Bugs:
- **Grey turned pink.** The chroma posterizer put its levels at (k + ½) ×
  step, so grey (512) came out as U = V = 576 at the default 3 bits. That is a
  pink/magenta cast over every neutral, and 768 at 1 bit. It is now a centred
  mid-tread quantizer (levels at 512 ± k × step, clamped 64..960). Greys stay
  grey at every depth (checked numerically). This is flutter v0.2's fix.
- **Black was lifted.** The luma posterizer lifted black (64 → 256 at 1 bit)
  and topped out at 768, so 1 bit gave two greys. Luma is now normalized to
  the video range, cut to L bits, bit-replicated, and scaled back. Black (64)
  and white (942) are levels at every depth.
- **The picture sat a whole cell row low.** Each cell row showed the row
  above's capture: up to 32 lines low at Rows 32. The top cell row showed the
  previous frame's bottom. Rows are now captured on their own first line and
  shown from the next line on (the snowglobe v0.2 scheme). The shift is 1
  line at every Rows setting.
- **Dead switch combinations.** S8 Shift did nothing when S9 was on Stay.
  Mathematically, "grid fixed to the screen" and "shift in whole cells" are
  the same picture, so (Cells, Stay) could never differ from (Cells, Shear).
  S9 is now Cells Lean / Slide (rigid row strips). That is new, and it is
  distinct in every S8 position. v0.1's Stay look (cells fixed, the picture
  sliding under them) is close to S8 Cells; Tier 2 can bring it back.
- **S11 Chroma Clean was the same as K6 at 8 bits**, so it switched K6 off
  (a gated control). S11 is now Colour Split.
- **Cells snapping floored instead of rounding.** Small negative offsets
  jumped a whole cell left, so a gentle ±16 px wave over 64-px cells became
  0 / −64. It now rounds to the nearest cell.
- **Every cell sampled its first pixel.** With large cells, the leftmost
  column of cells held the capture's black blanking columns: a black stripe
  up to 64 px wide. Cells now sample their centre, and every read is kept
  inside the 12-px inset.
- **The dither row flipped for the last ~5 pixels of every line.** The line
  counter steps at the avid fall while the pipe is still draining. The dither
  row is now latched at the line start.
- **K1/K2 had uneven steps.** 6 sizes were spread over 8 knob zones, and the
  display showed a linear 2–64 px / 1–32 ln value that didn't match. They are
  now 8 labelled octaves, with the labelled-default index trap handled.
  K5/K6 are labelled too, and all five stepped knobs have hysteresis.
- **K4 Rate had only 32 steps.** One step moved the bottom of a 1080 frame by
  4 waves, so pot noise at a step edge jumped the picture. It is now
  10-bit, squared, and glided.
- **"Sine" was a triangle wave.** It is relabelled Zigzag. The triangle stays,
  because its straight segments are a literal shear.
- **Tears came from a 16-bit LFSR** with overlapping bit fields. They now come
  from xorshift32 (dropout lesson).
- "Retro" and "Colorizer" are not valid categories. The categories are now
  Pixel / Glitch / Color.

Hardware contracts:
- **Edges:** Black → Fill (Ron's 2026-09-13 edge-fill rule, which missed
  this program), and Mirror reflects about the 12-px inset (no black seam).
- **U/V parity swap on replayed rows** (drape v1.3). Every output row is a
  stored line.
- **HD HDMI bar guard:** [1 2 1] on Y/U/V plus luma scaled to white ~777,
  before the gate. Posterized, dithered steps that tear every field are the
  trigger profile. Side effects: whites ~17% dimmer, and a 1-px dither would
  be flattened by the [1 2 1], so the finest dither is now 2 px. The default
  moved from 1 px to 2 px.
- Banks, offsets, swap and dither row are latched per line at the avid rise.
- Shear arithmetic moved off the pixel path: a per-line serial shift-add
  multiply (15 clocks in hblank) and a free-running frame multiplier.
- `no_rw_check` on all six line-buffer RAMs.
- Latency 16 → 18 clocks, the same in all modes; blanking-gated.

Controls (layout change):
- **P12 is now Shear**, the headline (the standing rule: the performance
  control goes on P12). It is glided (¼ of the gap per field), squared, and
  has a floor, so every switch still shows at slider 0. Its top is a designed
  climax: half the screen width of tear. v0.1's P12 (dither pitch in 4 steps)
  moved to K3.
- The defaults keep v0.1's look on HD: 8-px × 4-line cells, ~74 px of zigzag
  at 38 waves a frame, 3/3 bits. The dither is 2 px (was 1 px).
- Presets: the three v0.1 looks are remapped to the new controls (Torn Mosaic
  = 200 px, 49% tears, 16×8 cells snapped; Sliding Cells now uses Slide; Two
  Bit Wave). There are two new ones, Misprint (Slide + Colour Split + 1-bit
  chroma + cell dither) and Shredder (95% tears at ±750 px, mirrored). All are
  hand-written; recapture them with capture_preset.sh.

## Hardware check list (v0.2.0)

1. Neutrals: greys and whites should carry no pink cast at any K6 depth.
2. Rows 32+: the cells should line up with the picture, with no row-high
   offset and no foreign strip at the top.
3. P12 sweep: a gentle sway at 0, v0.1's look at ~25%, and edge-to-edge
   tearing at 100%. No black side bars in Fill.
4. S9 Slide with Rows 16+: rigid strips. S11 Split: colour tears the
   opposite way.
5. K3 Cell with Cell 16–32 px: dithered whole cells that move with the shear.
6. HD HDMI: any thick bars? (The guard is in from the start.) Are the whites
   too dim?

## Next tiers (offered, not done)

Tier 2 (look, Ron's call):
- **Roll speed.** The zigzag rolls at a fixed ~1.4 s a cycle, as in v0.1.
  Option: P12 also speeds the roll, so the climax churns.
- **Tears that hold.** Tears re-roll every field (60 Hz per-line shimmer).
  VHS-style tears would persist a few fields, drift, and bunch into bands.
- **Wrap edges:** the picture wraps round like a horizontal-hold slip. It
  needs a third edge mode or a switch.
- **Stay** (v0.1's S9): bring it back if it's missed.
- **SD interlace:** Rows count per field, so SD cells are twice as tall in
  frame terms.

Tier 3 (bigger, ask first):
- Cell averaging (box average instead of point sample, the stencil EBR ring).
  The cells would be smoother and less flickery under the shear.
- A retro palette quantizer (the cartridge/croupier LUT) as a posterize mode.
- Per-cell random displacement (mosh-like), on top of the per-line shear.
- Presets captured from hardware; v1.0.0 sign-off; commit.

## v0.2.2 resolution scaling (2026-10-17)

The baseline sheet showed pixel cells 1.5× too big at 720p and much bigger at
SD (cells were fixed pixels, and rows and the zigzag counted field lines).
Now cells keep their 1080 size relative to the screen height:

- The read-address chain runs in virtual 1080-line units: x, shear, edge
  fill/mirror, the cell centre and the inset. That is 1.0 / 1.5 / 2.0 units
  per pixel at 1080 / 720p / SD, from the timing ID; SD is a 1440-wide 4:3
  window. The cell centre becomes a line-buffer pixel at the end: 720p
  `floor((2V+1)/3)` = `((V+1)·5·17·257) >> 15` (three shift-adds, for Y and
  for C), SD `V/2`. This adds 4 clocks of latency, now 24 in all modes; the
  IO pad stays 2.
- K2 Rows count virtual lines: a Q8 accumulator with a mask wrap, and the
  row-start flag sets at the avid fall.
- The zigzag steps `step × (1080/active lines)` per field line. That is a
  4th phase on the free-running frame multiplier, so the waves keep their
  height on screen.
- P12 Shear amount: still width/64..width/2, but the width that sizes it is
  1920 units at SD (sizes follow the screen height), and the virtual width
  at 720p/1080.
- The 12-px edge inset stays 12 real pixels (18 / 24 virtual units). The
  ordered dither stays at pixel scale (Ron's texture rule). Its Cell mode
  follows the cells.
- 1080p is bit-identical (diff1080 = 0).

## Build

`./build_combo.sh shearposter` → `out/rev_b/ron/catalogue-combo/shearposter.vmprog`.

v0.1.0 (2026-09-12): HD 89.8 / 88.8 / 87.7 MHz, 2,897 LC (38%), 18 EBR, seed 1.

v0.2.0 (2026-10-12, router2 default): all 6 configs on seed 1. HD Analog 83.9 /
HD HDMI 90.1 / HD Dual 86.2 MHz; SD 88.3 / 88.8 / 93.1 MHz. ~3,905–3,952 LC
(51%), 18/32 EBR. Standalone yosys: `emulate_transparency` = 0. TOML converted
fresh (labels checked in program_config.bin). NOT FLASHED, NOT COMMITTED.

v0.2.2 (2026-10-17, resolution scaling, router2 default): all 6 configs pass.
HD Analog 78.49 MHz (seed 2), HD HDMI 81.19 (seed 1), HD Dual 83.64 (seed 1); SD
Analog 88.68 (seed 1), SD HDMI 84.43 (seed 2), SD Dual 75.77 (seed 4; the
earlier seeds stalled). 4,426–4,466 LC (58%), 18/32 EBR. Not flashed.
