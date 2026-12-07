# Pulp Diag — cleaner linework and flats (A/B copy of Pulp v1.0.3)

**Status: built, not flashed (2026-12-06).** Waiting for Ron's hardware A/B. Merge into `programs/ron/pulp` only after he approves it. The original Pulp is untouched.

## Why
Ron, 2026-12-06, after Prism Diag's Clean was approved: "I'm looking for other programs in my set that could benefit from cleaner edge detection that we've recently been using. Two examples are Pulp, and Pyre." Then: "let's do a diag version of pulp".

Pulp v1.0.3 draws its ink with a 2x2 Roberts test on raw 8-bit luma (`|d1| + |d2|` against a K5 threshold), so every pixel of camera noise near the threshold flickers. S8 Posterize builds the comic flats from the same raw luma, so the flat borders boil too. The ragged halftone dots are part of Pulp's look and stay raw.

## What Clean does
- **Tone filter**, the same filter-then-quantise as Prism Diag and kikuchi, with the HD constants:
  - 8-bit luma is summed over 8-px cells.
  - Each cell is slewed down the screen by a one-pole at 1/4 per line. Its state is 12 bits in a 256-word block RAM (pipelined read-modify-write).
  - Two horizontal one-poles at 1/8 per pixel smooth it across the line. They read the cell store 17 px ahead of the pixel: a 12-px pole step delay plus 5 pipeline clocks. That way the smoothed tone sits on the picture instead of trailing it.
  - There are two copies of the store, so the update and the read-ahead never collide. Both use `no_rw_check`, and the yosys log shows 0 `emulate_transparency`.
- **S11 Lines Clean:**
  - Ink is drawn where the smoothed tone crosses one of 4 levels (the top 2 bits): along the line against the previous pixel, and between rows against the line buffer.
  - Each crossing is gated by its slope. The slope is normalised like Prism's: horizontal |d| in 1/16 units, vertical |dv|·4.
  - The gate comes from K5: `(s_th >> 4) + (s_th >> 5)`, which is 39 at K5 = 0, 25 at the default and 10 at K5 max.
  - K5's line weight (dilate) works as before. Pulp's line buffer now stores the smoothed tone in Clean, so the raw Roberts' buffer is reused at no extra cost.
- **S9 Flats Clean** (it acts only when S8 Posterize is on): the posterize stage reads the smoothed luma (`h2(11 downto 2)`) instead of the raw pixel. With S8 off, the halftone keeps the raw luma and all its detail.
- **Raw** on either switch is v1.0.3's path, unchanged.
- Latency is still 16 in all modes: both switches pick between two values that arrive on the same stage.

## Controls
- **S9 Flats Raw / Clean** (default Clean). It was Panels; Panels is gone from this copy (see below).
- **S11 Lines Raw / Clean** (default Clean). It was Spot; Spot is gone from this copy.
- **K5 Linework:** the slope gate in Clean mode (it is the Roberts threshold in Raw), plus the line weight in both modes.
- Everything else is Pulp v1.0.3. All six presets have S9 = S11 = Clean.

## Differences to tell Ron
- **Panels and Spot are removed in this copy.** Pulp was at 7,514 / 7,680 LC (SD Standalone) and the Clean path costs ~+280 LC net, so it needed room. Panels was the cheapest whole feature to cut (an ablation measured −449 LUT). A merge into Pulp hits the same fit wall: we would have to choose what Clean replaces, or find the LC somewhere else.
- **Clean is much less inky at the top of K5.** In the white-noise model, K5 max gives ink on 6.5 % of pixels in Clean vs 36 % in Raw. Only 4 levels can cross, so Clean draws contours, not texture. If K5's top end needs to be heavier, the next step would be 8 levels in K5's top zone.
- Small features (under ~2 cells, 16 px at HD) don't get lines in Clean. That is the cleaning.
- The vertical filter is causal, so lines and flat borders sit 2-3 lines below the true contour at HD.
- The filter constants are fixed at the HD values in all modes. SD and 720p look softer relative to the picture (an 8-px cell is 1/90 of the SD width vs 1/240 at HD). Resolution consistency is not exact for the filter.
- Chroma stays raw. In CMYK / colour modes the flats' luma is clean but their colour is still the raw pixel's. If colour borders still boil on hardware, a v2 would add chroma to the cell store (+1-2 EBR).
- EBR: 26 on HD Analog (Pulp 24), and SD Dual uses 30 of 32. It placed, but there is no EBR room left for a chroma store in SD Dual without freeing some.

## Evidence so far
- White-noise model (`.pulp_work/clean/proto.py` + `crossings_n`, bear stimulus 960x540, two noisy fields, flicker = pixels whose ink differs between them). This is "in a white-noise model" only; cga_diag showed such numbers overstate what a real source shows.

  | sigma (10-bit) | K5 | Raw ink / flicker (% of ink) | Clean ink / flicker (% of ink) |
  |---|---|---|---|
  | 6 | 0 | 0.60 % / 13.5 % | 0.50 % / 6.4 % |
  | 6 | 508 | 6.72 % / 12.6 % | 2.25 % / 4.2 % |
  | 6 | 1023 | 35.9 % / 9.4 % | 6.51 % / 4.2 % |
  | 12 | 0 | 0.61 % / 26.2 % | 0.50 % / 11.4 % |
  | 12 | 508 | 6.93 % / 24.0 % | 2.25 % / 8.0 % |
  | 12 | 1023 | 38.2 % / 17.8 % | 6.52 % / 7.5 % |

- GHDL render, 960x540, bear stimulus, hardware hues (`.pulp_work/clean/sim/raw.png`, `clean.png`, side by side in `cmp_raw_clean.png`). Raw turns the muzzle into short Roberts specks. Clean outlines the nose and muzzle with continuous lines on the contours and keeps the flats as calm blocks.

## Build
2026-12-06, stock LZX flow (router1), `./build_programs.sh ron pulp_diag`, `[firmware] seed = 7` (kept from Pulp). Fmax as the stock script reports it per config:

| Config | Fmax | LC | EBR |
|---|---|---|---|
| HD Analog | 74.66 MHz | 6755 (88 %) | 26 |
| HD HDMI | 78.97 MHz | 6747 (88 %) | 26 |
| HD Dual | 77.92 MHz | 6850 (89 %) | 27 |
| SD Analog | 75.37 MHz | 6871 (89 %) | 27 |
| SD HDMI | 81.43 MHz | 6756 (88 %) | 29 |
| SD Dual | 76.23 MHz | 6975 (91 %) | 30 |
| HD Standalone | 81.38 MHz | 6420 (84 %) | 24 |
| SD Standalone | 76.89 MHz | 6552 (85 %) | 27 |

All configs closed on seed 7 except **HD Analog and SD Standalone: seed 7 hit the Makefile's 300-s kill and seed 8 closed.** That is inferred from their 357 s each; the stock script keeps no per-config log. **HD Analog's 74.66 MHz is thin** (0.4 MHz over 74.25). If it misbehaves on HD Analog, look at timing first. SD configs need only 27 MHz. iceunpack OK on all 8.

dupin.py: no `CARRY I0==I1`. It flags three LUTs with duplicate inputs (`m6[8]`, `y6k[8]`, `c6[8]` into `t8`), which come from Pulp's own CMYK code, byte-identical to v1.0.3 (Pulp has always built with them).

The LC is below Pulp's last recorded numbers (7,337-7,514, October core). Those were packed at 95 %+, where the packer inflates, so the two are not directly comparable. SD Dual at 30 / 32 EBR placed.

## Files
- Model: `.pulp_work/clean/proto.py` (Roberts raw vs tone-filter candidates; `crossings_n` is the shipped rule).
- Synth/ablation: `.pulp_work/clean/synth.sh <vhd> <tag>` (standalone yosys), results in `synth_*`, ablation copies in `abl/`.
- Sim: `.pulp_work/clean/sim/sim.sh` (hardware-hue renders of pulp_diag, Raw vs Clean).
