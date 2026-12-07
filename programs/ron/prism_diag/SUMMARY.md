# Prism Diag — cleaner trail edges (A/B copy of Prism v1.1.2)

**Status: HW-approved and MERGED (2026-12-06).** Ron flashed it the same day: "I like this Prism, make it the standard Prism". It is now `programs/ron/prism` v1.2.0 (commit 8904e61), with byte-identical bitstreams. This copy stays for reference.

## Why
Ron, 2026-12-06: "Let's use some of the layer/edges lessons we've learned from Kikuchi and other new programs and try to apply those to clean up the look of Prism. The old version of Prism can be very noisy, and it would be nice to find a way to make cleaner edges so that the rainbows coming off of the left and right edges have a smoother and cleaner look to them."

v1.1.2's noise has three sources: a per-pixel threshold on raw luma (at the default 2-level posterize, every pixel near 50 % grey flips per frame), a Sobel threshold of 0 by default (any gradient starts a trail), and whole-pixel trail starts (a contour that moves a fraction of a pixel makes the whole trail jump a pixel).

## What S9 Clean does
- **Tone filter (kikuchi's filter-then-quantise).** Preprocessed luma (K5 contrast, before the K4 posterize) is summed over 8-px cells. Each cell is slewed down the screen by a one-pole filter (1/2^vsh per line, state in a 256 x 16 block RAM). Two one-pole filters (1/2^hsh per pixel) then slew it across. The horizontal filters read the cell states ahead of the pixel by their own 50 % step delay (5 / 12 / 25 / 52 px for hsh 2..5, plus 4 pipeline clocks), so the smoothed tone sits on the picture. A GHDL render confirmed it: trails start on the true 50 % contour. Two copies of the store (the pixel side reads ahead, the update reads its own cell) avoid read collisions, so both use `no_rw_check`.
- **Edges** are where the smoothed tone crosses a K4 posterize level along the line, rising or falling. They are gated by slope: K2 (0..124 in normalised units) plus a floor of 6 (a full-swing edge reads ~200). The floor drops near-flat crossings, the ones that flicker. The slope is normalised by the filter strength, so K2 means the same at every K3.
- **Caps** are where the tone crosses a level between rows, kept only in runs of 3+ px (near-horizontal contours). They are slope-gated too (floor 16) and thickened over the two rows below through elb1/elb2, like v1.1.2's solidify. Outlines stay closed across the tops and bottoms of shapes.
- **Sub-pixel trail starts.** The crossing's position inside its pixel is r = n/d: n is the distance past the level boundary, d is the step from the previous pixel. Rounded to quarters, alpha = #{k in 1,3,5,7 : 8n >= k d}. The crossing pixel blends the previous band toward red by alpha/4, and every band boundary of that trail blends by the same alpha. Trails glide instead of jumping whole pixels. The previous pixel's colour stands in for "prev band", so no second palette mux is needed.
- **Output.** A horizontal [1 2 1] on Y/U/V (the HD HDMI bar conditioning, as [1 1] * [1 1] pair sums), Clean only. The output avid's hsync parity is voted per line (aurora / cubist U/V line-swap fix), also Clean only.
- **Off** is v1.1.2 with Smooth off (its default): same detector, min-run, palette. It is bit-exact except for the keyed video's position (below).

## Controls (Clean)
- **K3 Soft/Noise:** filter strength in four zones (Clean), min-run 1–16 px (Off) as before. HD / 720p: hsh 3,4,4,5 / vsh 3,3,4,4. SD: hsh 2,3,3,4 / vsh 1,1,2,2. Default K3 = 8 keeps Off at min-run 1 and gives Clean its lightest zone.
- **K2 Edge Thr:** slope gate (Clean), Sobel threshold (Off).
- **K4 Poster:** the levels the trails start from (2 levels at the default 100 %). K5 still drives the tone.
- Field-latched: S9, K3's zone, K4, K5 (all feed the line buffers or cell store).

## Differences to tell Ron
- Latency 20 (was 16). The raw key video stays 16 deep (the v1.1.2 depth), so with S7 on the video sits 4 px left of the trails, in both modes.
- The vertical filter is causal. Smoothed contours sit a few lines low: about 5 lines at HD zone 0, about 11 at zones 2-3.
- Small features (smaller than ~2 cells, 16 px at HD) don't start trails in Clean. That is the cleaning; textured backgrounds still give many contour loops.
- SD is softer relative to the picture (8-px cells are 1/90 of the width vs 1/240 at HD), and 720p uses the HD constants (about 1.5x softer than 1080). Resolution consistency is not exact for the filter.
- Rows 0-1 of each field start no Clean edges. The first 4 px of each line read the line's first cell.
- v1.1.2's S9 Smooth is gone in this copy (S9 is Clean).

## Evidence so far
- White-noise model (`.prism_work/model/proto.py`, sigma 12 on 10-bit luma, h3v2): band flicker 4.7 % -> 1.0 % (bear), 7.1 % -> 2.7 % (selfie). This is "in a white-noise model" only. cga_diag showed such numbers overstate what a real source shows.
- GHDL render, 960x540, selfie stimulus (`.prism_work/sim/clean_d2.png`, `off_d2.png`, `clean_ovl*.png` = with the true 50 % contour overlaid): Clean trails start on the contour, band edges are smooth, and there are no solid red sheets. Off reproduces v1.1.2: the textured background becomes solid red.
- Sim note: v1.1.2's palette store narrows a signed value with `resize()`, which folds in GHDL simulation only. Prism sims came out green, hardware is right. The diag slices instead: same hardware, correct sims.

## Build
2026-12-06, stock LZX flow (router1), `./build_programs.sh ron prism_diag`, two identical builds (deterministic). Post-route Fmax (last line per config):

| Config | Fmax | LC | EBR |
|---|---|---|---|
| HD Analog | 91.69 MHz | 6183 (81 %) | 16 |
| HD HDMI | 86.37 MHz | 6178 (80 %) | 16 |
| HD Dual | 91.17 MHz | 6297 (82 %) | 17 |
| SD Analog | 91.69 MHz | 6248 (81 %) | 17 |
| SD HDMI | 83.01 MHz | 6124 (80 %) | 19 |
| SD Dual | 90.36 MHz | 6318 (82 %) | 20 |
| HD Standalone | 86.92 MHz | 5814 (76 %) | 16 |
| SD Standalone | 83.40 MHz | 5918 (77 %) | 19 |

All configs seed 1 except **HD Standalone: seed 1 hit the Makefile's 300-s kill and seed 2 closed** (inferred from its 367 s; the stock script keeps no per-config log). Both builds did the same. dupin.py found no duplicate-input carries. iceunpack OK on all 8. v1.1.2 was ~5300 LC / 18 EBR. Smooth's Gaussian rows and lb4 are pruned now (S9 is Clean), and the Clean path plus output stages add ~+900 LC net.

## Files
- Model: `.prism_work/model/proto.py` (old vs clean, flicker metric), `lead_check.py` (read-ahead per hsh).
- Sim: `.prism_work/sim/sim.sh` (hardware-hue renders of prism_diag), `simp.sh` (any program via PROG=), `overlay.py`.
