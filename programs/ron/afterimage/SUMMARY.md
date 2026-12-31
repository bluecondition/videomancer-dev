# Afterimage — summary

1-bit dithered 256x128 frame store in EBR (two banks, ping-pong by frame
parity) with stochastic feedback: trails, zoom/drift/spin tunnels, diffusion,
ordered fade, freeze, 8 ink/paper palettes, video keyed through the ink.
Architecture notes: TECHNIQUES.md "Coarse frame store in EBR".

## Status

- v1.1.0 (2026-12-31): changes from the program review, see below.
- **v1.0.0 FINAL except presets** — HW-validated, Ron signed off 2026-10-07
  ("afterimage can be finalized"). Defaults captured from hardware.
- v1.0.2 (2026-10-17): SD/480i grid scaling; built, not flashed.
- v0.1.0 (2026-09-04): first build, timing-closed, never flashed.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 107.61, SD Analog 100.41, HD HDMI 93.40, SD HDMI 93.92, HD Dual 104.69, SD Dual 87.72, HD Standalone 94.57, SD Standalone 95.71; HD HDMI HSYNC +0.29 ns.

## v1.1.0, 2026-12-31 (approved changes from the program review)

- **Persist spread out** (`p_ctrl`: `s_lb`, `s_le`, `s_loss`; P1: `v_surv`). Loss per frame = 0.75 x 2^(-P12/128), a straight line inside each eighth of
  the travel, 0 for the top 4 counts. The survive test is 16 bits wide: rank + loss < 65536, rank = h1(7:0), h3(15:12), h2(15:14), h1(15), h1(8), all hash bits
  that nothing else used (checked in numpy: half-life and 10 % point within 10 % of theory from loss 0.75 down to 0.003). Frames until 10 % of a trail is left:
  2 / 11 / 25 / 97 / 223 / 757 at P12 0 / 256 / 400 / 640 / 800 / 1019. Old positions and their equals: default 570 = 157, 600 = 173, 700 = 224, 800 = 288, 900 = 395.
  Range shown is 0..100 %.
- **Bayer fade without the beat** (`s_ford`, P0 `p0_rank`): the frame counter goes in bit-reversed. The low half of the rank is the same order one frame later
  every 64 frames, so that losses under 1/64 per frame are spread over the frames too. Dance clip, P12 = the old 600, mean luma of 17 pictures over 64 frames: the old
  one 311 for 20 frames, then 260; now 244..274 with the clip's own rhythm.
- **Freeze** (`s_loss`): loss / 32 while frozen. At the default half of the dots are left after 66 frames, 30 % after 120, 10 % after 220 (was: nothing after 15). The
  live / not live bit keeps working while frozen, so with Ink on Video the kept dots show the camera where it still lights them.
- **Light papers print the dark parts** (`s_pol`, P2): Paper and Game Boy. Paper is a warm cream (Y 740) with soft black ink (Y 90). Invert gives the negative.
- **Phosphor and Amber papers** Y 100, dark green and dark brown.
- **Trails in the ink colour** with Ink on Video: a second bit per cell, "lit by the camera now" (`bank_n`, 8 EBR), written beside the ink bit. It is written half way
  down the cell row, so the row's first line copies its bits to `line_n` (1 EBR) and the other lines show those. Mono's trails are white.
  `no_rw_check` on both: bank_n's written cell is the one that has ended and the read cell the current one (equal only after a line's last cell, in blanking, where the
  value is shown nowhere); line_n is read for the picture only on lines that do not write it.
- **Outer pixel columns** (output stage): the edge pixel is its own neighbour in the [1 2 1]; a flat picture is now flat to the edge.
- **Presets**: Tunnel, Game Boy Smear and Ordered Fade no longer fill up (Exposure 100 / 800 / 150; Ordered Fade is on Hold, Bayer 8x8, no Mirror); new: Ink Smoke,
  Ember Spin, Blueprint Echo; Init first. Eight presets.
- Latency unchanged (12). Not changed for the frame rate: all motion here is feedback, which stays one step per picture in every format.
- Against v1.0.3 with the default and Camera Trails at their new slider positions: Solid ink d = 0.07 (1080p30) and 0.10 (480i), Camera Trails 0.09 and 0.29; power-up
  3.4 (the white trails).
- 4143 cells, 25 EBR on HD Analog (was 16 EBR); SD Dual 29 EBR, places and routes. HD Analog 107.6 MHz on seed 1, 92.7 on seed 2.

## v1.0.2 resolution scaling (2026-10-17)

- SD cells were 2x too big relative to the screen: grid 256x128 was capped to
  128x64 whenever W < 1280 (the cell pipeline wrote the cell index taken 3 px
  back, so cells under ~3 px wrote the wrong address). Now 4:3 SD (timing ID
  0/4/8/12) uses 3/4 of the columns (192x128 / 96x64 / 48x32 / 24x16), so
  cells keep the 1080p shape and size relative to screen height. 480i's
  finest grid is 180x120 (exact 4 px x 2 field-line cells, 6.7% larger):
  128 rows on ~243 field lines mixed 1- and 2-line rows (thin stripes).
- Write address = ended cell latched with the write pulse (wc0) instead of
  the F-chain copy; 1-line rows (short-field sources) get sampled on their
  only line (lookahead, never fires in standard modes). Sub-640 widths still
  cap at 64x32 (decimated sims only).
- 1080p bit-identical to v1.0.1; 720p unchanged (256x128 at 5 px).
- Build: builder default router2, all seed 1 -- HD Analog 89.02, SD Analog
  94.32, HD HDMI 91.95, SD HDMI 90.38, HD Dual 76.90, SD Dual 82.86 MHz;
  4122-4145 LC (54%), 16/32 EBR.

## v1.0.0 changes

- Persist (P12) grain fade compared a 9-bit hash field against the 64..256
  survival value, giving 12.5..50% survival instead of the labelled 25..100%
  (the Bayer fade was already correct). Now compares the low 8 bits; 100% =
  ink never clears (long-exposure / light-painting; Freeze + 100% = frame hold).
- Horizontal [1 2 1]/4 luma low-pass at the output, re-gated on blanking,
  latency 6 -> 8. Pre-emptive: Mono ink/paper is a full-swing 1-px step at
  every cell edge, the trigger class found on Ribbon for the HDMI bars.
- Defaults captured from hardware 2026-10-07 (capture_preset.sh --defaults):
  K3 Exposure 194 (-62%), S10 Ink = Video, P12 Persist 570 (~67%). K1 read
  raw 3 (knob at the bottom = Hold in the VHDL zone decode); the tool wrote
  it as label index 3 "Left", corrected by hand to "Hold".
- Hash spot-checked numerically (h/v/diag and frame-to-frame correlations all
  < 0.02; survival and rounding fields independent).

## Build (2026-10-07, builder default router2, all seed 1)

| Config    | Fmax (MHz) | LC        |
|-----------|-----------:|----------:|
| HD Analog | 84.75      | 3977      |
| HD HDMI   | 91.19      | 3975      |
| HD Dual   | 88.59      | 3968      |
| SD Analog | 89.87      | 3972      |
| SD HDMI   | 89.48      | 3966      |
| SD Dual   | 88.64      | 3984      |

16/32 EBR. No non-1 seeds.

## Open / next

- Presets: 7 hand-written + Init, no free slot.
- Tier 2 (polish): grid-independent drift speed and Diffuse jitter via the
  fractional-offset path; optional IIR reset at cell start.
- Tier 3 (headroom, 3 EBR free on HD Analog since v1.1.0): per-cell column accumulators for true box
  sampling (2 EBR); previous-SAMPLE bank (8 EBR) for Motion / Reveal laws
  (S8 -> Source Luma/Motion, fade style following K4).
