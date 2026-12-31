# Ridgeline — summary

## v1.1.0, 2026-12-31

Approved changes from the review of the published set (review page, 2026-12-30).

- **Smooth knobs** (`rows-scale-jump`; p_ctrl, the serial multiplier). K1 Amount, K2 Scale and P12 Rows were d x (d/16 + 1) with
  d/16 cut to a whole number, so they jumped at every 16th count. They are now true squares, d² / 16, same ends. One free-running
  serial multiplier makes K1², Scale², Rows² and Rows x the y step in 64 clocks; Scale and Rows go in with the glide's 4 fraction
  bits, and the glide now arrives on the knob value instead of stopping up to half a count short. Re-matched: K1 904 -> 908 and
  500 -> 506, K2 318 -> 319, P12 110 -> 111, 250 -> 253, 318 -> 319 (the same steps as before to the last bit for Scale and Rows).
- **Pushed Lines** (`pushed-lines-preset`): Ground Paper, K4 900, K1 425 (420 on the old curve). It is a coloured pen drawing now.
- **Mirrored sides** (`mirror-the-sides`; p_addr `fold`). A read past the edge pixel comes back the same distance inside. The
  largest offset (766 px + 255 of Push at 1080p, scaled with the mode) is below the width in every mode, so one fold is enough; a
  clamp stands behind it for lines shorter than any real mode. 4 more clocks, latency 24 -> 28 in all modes. The first and last 12
  columns (the capture's blanking edge) show the mirrored picture too.
- **Outer columns** (picture-edges; p_pix 21..23): the first and last pixel are their own neighbours in the output's [1 2 1].
- **K5 bottom** (knob-bottom; `s_mode_live`): 0..3 is the label index only until the knob has been at a real position once.

- **Same speed at every format** (same-speed; `f_speed`, `s_dst1`, `s_dst2`). The drift steps per field are scaled from the 1080p30
  ones (60 fields x 4/8, 50 x 5/8, 24 and 25 x 10/8), all exact. At 1080p30 d = 0 against before this change; at 720p60
  field 106 equals field 54 of before, d = 0 (fields 105 and 107: 14.5). The glides (`s_gs`, `s_gr`) still step per field.

Old against new, 720p60 at the re-matched knobs, 30 fields: power-up d 27, White Ridges 143, Colour Ripple 49, all at the sides
(folded picture instead of streaks); Pushed Lines 344 by its new values. P12 in steps of 2 from 104 to 120: old 18 to 26 with a
jump of 70 at 112, new an even 31 to 41. Flat source: outer columns equal their neighbours.
Pack: 5,387 cells, 24 RAM on HD Analog; 88.3 MHz on seed 1, 88.5 on seed 2. Latency check PASS, 28.

Catalogue combo #98 (seed 20260924): noise displacement + edge detect.
v0.1.0 (2026-09-11) was flashed and liked ("ridgeline is good",
2026-09-12), with no later hardware notes. It was never touched by the
2026-09-13 edge-fill pass. v0.2.0 (2026-10-12) is the first finalizing pass,
built from a review of v0.1.0. The v0.1.0 sources and vmprog are in
`.ridgeline_work/` (`ridgeline_v010.*`) and git 3fa438d.

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 88.28, SD Analog 86.58, HD HDMI 85.95, SD HDMI 84.48, HD Dual 89.90, SD Dual 84.03, HD Standalone 84.88, SD Standalone 79.85; HD HDMI HSYNC -0.67 ns.

## Controls (v0.2.0)

| Control | Does |
|---|---|
| K1 Amount | displacement, squared: 0..±511 px (±766 with two octaves). The default (385) is v0.1's 75 px |
| K2 Scale | noise frequency across x, squared, glided: 0..7.5 cycles across 1920 px. 50% ≈ v0.1's top; the default (190) is v0.1's default |
| K3 Speed | drift speed (unchanged) |
| K4 Gain | edge gain: ink alpha = edge × gain / 128 |
| K5 Edges | Roberts / Horizontal / Vertical / Sobel, now labelled; a zone changes only 12 counts inside it |
| K6 Ink | ink luma, black (0) to white (100), continuous. Lines are a lerp toward the ink by the edge alpha |
| S7 Ground | Picture: ink over the displaced picture / Paper: ink on plain paper, white under dark ink and black under light ink (switches at 50%, with hysteresis). On paper the lines carry the picture's colour (chroma × alpha) |
| S8 Order | Warp-Edge: edges between the displaced line above and the input line (the ridges, v0.1's look) / Edge-Warp: the input's own edges, displaced with the picture |
| S9 Chroma | chroma follows luma / on its own noise phase (unchanged) |
| S10 Push | the input gradient adds to the read offset (unchanged) |
| S11 Octaves | one / two (unchanged) |
| P12 Rows | noise frequency down the lines, squared, glided. 0 = pure column waves; 35% ≈ v0.1's top (4 cycles a frame); 100% = 34 cycles a frame, a 32-line ripple that shreds the picture (16-line with two octaves). The default (156) is v0.1's default |

## v0.2.0 changes (from the v0.1.0 review)

Dead or mislabelled controls:
- K6 Ink was a switch. Only its top bit was read, so 0–49% drew black
  lines and 50–100% white ones. It is now a continuous ink luma.
- Edge-Warp disabled K5 and K6. Its write-side edges were a horizontal
  gradient only, always white, over a half-brightness picture. Now the
  luma buffer stores 8-bit luma plus a 4-bit edge alpha per pixel, the
  write-side detector runs all four K5 modes, and both orders share one
  ink compositor. The write side's "line above" is the write bank's own
  old line (2 lines up), read through that bank's idle read port 6 columns
  ahead of the write, so it costs no extra RAM.
- "On black" drew black lines on WHITE whenever Ink was below 50%. S7 is
  now Ground: Picture / Paper, with the paper chosen opposite the ink.
- The "Pushed Lines" preset asked for Sobel with K5 = 3, which decodes
  as Roberts. It is now 896.

Bugs:
- Reads off the line painted black, and the capture's black blanking
  columns showed as a seam. Ridgeline was missed by the 2026-09-13
  edge-fill pass. Reads are now clamped to the line's own edge pixel
  (C_EDGE = 12), the same as the other displacement combos.
- Over mode pushed luma below black (down to 0) and above white (up to
  1023), because v0.1 added or subtracted the edge with a 0..1023 clamp.
  The lerp now always stays between the picture and the ink.
- Pot noise jumped the picture. K2 used 6 bits: a 16-count boundary step
  moved the right side of an HD frame ~47 px at full Amount. P12 used 8
  bits. Both now use all 10 bits, glided by ⅛ of the gap per frame (24-bit
  phases).

Hardware contracts:
- U/V swapped on rows whose hsync→avid parity differs from the row above
  (each row replays the row above from the line buffer; drape v1.3).
- Read and write banks latched per line at the avid rise. The read tail
  runs ~10 clocks past the avid fall, which is past hsync on SD/PAL
  front porches.
- HD HDMI bar conditioning (damier v0.4.4): [1 2 1] on Y/U/V, then luma
  scaled to white ~777. Thin ink lines are near-full-swing edges that
  move every frame, which is the known trigger.
- no_rw_check on all six line-buffer RAMs.
- Latency 19 → 23, the same in all modes.

## Build

`./build_combo.sh ridgeline` → `out/rev_b/ron/catalogue-combo/ridgeline.vmprog`.
v0.1.0: 6/6 seed 1, HD 79–86 MHz, 3,800 LC, 22 EBR.
v0.2.0 (2026-10-12): 6/6 on seed 1 with router2. HD 75.2 / 84.5 / 76.1 MHz
(Analog / HDMI / Dual); SD 75.3 / 81.5 / 79.4 MHz (27 MHz needed). 5,381 LC
(70%), 24 EBR, and no transparency emulation (yosys `emulate_transparency`
count 0). The HD Analog margin is placement noise: the same netlist routes
at 74.4–80.9 MHz over seeds 1–5, and its critical path is the core's SPI
readback (`s_spi_addr` → `din`, 10.7 of 13.3 ns routing), not Ridgeline's
logic. The first v0.2.0 build (74.7 MHz) had the lerp multiplies in one
stage behind one fanned-out alpha register. They are now split hi/lo over
two stages, with separate luma and chroma alpha registers. That build's
vmprog is in `.ridgeline_work/ridgeline_v020_build3.vmprog`.
NOT FLASHED, NOT COMMITTED.

## What to check on hardware

- Default settings should look like v0.1 (same displacement, scale, rows
  and black Roberts lines). The [1 2 1] output smoothing softens the lines
  slightly, and the edge columns now fill instead of going black.
- K6 sweeps continuously, black lines → grey → white.
- S8 Edge-Warp: K5 and K6 now change the picture. Look for clean contour
  lines that move with the picture. If they look stepped (4-bit alpha),
  that's the Tier 2 widening.
- S7 Paper: coloured lines on white paper (Ink < 50%) or on black (Ink > 50%).
- P12 from 0 to 100%: column waves → ripples → shredded 32-line ripple.
- HD HDMI: no thick bars and no U/V-swapped lines over coloured areas.

## Open / next

See the tiered list in the 2026-10-12 session (Tier 2 / Tier 3 below, not
built).

Tier 2:
- K3 Speed bipolar (drift either way) and squared with a faster top. At
  v0.1's top a cycle takes ~2 s. Octave 2 also drifts at Speed 0 (a fixed
  +37 per frame); decide whether 0 should freeze.
- Coloured ink: K6 sweeps black → hues → white, or ink lines take the
  picture's colour on the Picture ground too.
- Push: a signed or smoothed gradient, so pushed edges tear as bands
  instead of 1-px sparkles.
- If the Edge-Warp lines look stepped, widen the stored alpha from 4 to 6
  bits (14-bit words, +2 EBR).
- If Rows doesn't feel like the performance control, swap P12 and K1
  (Amount on the slider).

Tier 3:
- Scale and Rows in screen units, so SD shows the same ripple count as
  HD (SD now shows 3/8 of HD's horizontal cycles).
- True 2-D value noise (hashed lattice) instead of separable sines.
- Full-resolution chroma (+4 EBR). The top row shows the previous frame's
  last line, as in v0.1.
- Presets captured from the device once the look settles (4 of 8 are
  hand-written).

## v0.2.3 resolution scaling (2026-10-17)

(v0.2.2 is the community label-index K5 fix, already in this source.)
The noise lives on a virtual 1080-line canvas, stepped per mode from the
timing ID (`registers_in(8)`), so 720p and SD show the 1080p ripple at the
same size relative to the screen height. 1080p is bit-identical (sim pixel
diff 0). This also covers the old Tier 3 item "Scale and Rows in screen units".
- K1 Amount (and Push's gradient offset) x2/3 at 720p, x1/2 at SD (were fixed
  px).
- Scale phase step per pixel x the virtual x step (1.5 / 2). SD used to show
  3/8 of HD's horizontal cycles; 720p 2/3.
- Rows phase step per field line x the virtual line step (1.5 at 720p, 4.44
  per 480i field line), on a 16-clock serial multiplier.
- Still pixel-scale (by design): the edge detectors. The Warp-Edge ridges
  compare adjacent field lines, so SD shows denser ridge ink where the
  displacement changes fast (each 480i field line spans 4.4 1080 lines).

Build (`./build_combo.sh ridgeline`, router2): 6/6 on seed 1. HD Analog 80.2,
HD HDMI 78.8, HD Dual 81.4; SD 82.7 / 79.9 / 69.5 MHz. 5,689-5,704 LC (74%),
24/32 EBR.
