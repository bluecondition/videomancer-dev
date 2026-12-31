# Prism — Rainbow edge-trails

**Status: v1.2.0 (2026-12-06): S9 Clean, merged from `prism_diag` after Ron's approval ("I like this Prism, make it the standard Prism"). Its 8 bitstreams are byte-identical to the prism_diag build Ron approved; only the name, id and labels differ.** v1.1.0 FINAL except presets — HW-approved, signed off 2026-10-04. v1.1.2's vmprog is kept as `out/rev_b/ron/prism_v1.1.2.vmprog` (source in git before this change); the diag copy stays in `programs/ron/prism_diag/` (its SUMMARY.md has the design notes and evidence).

## What it does
An edge-detection processor that treats every edge in the image as a dispersion point: at each detected edge the output snaps to red, then steps through orange/yellow/green/blue/indigo/violet/black over the following pixels with a configurable band width — white light split into an ordered spectrum streaming off the contours of the source video. The pipeline resets at hsync so trails never cross scanlines. (Formerly named "Phosphor", after the CRT-phosphor edge simulator it grew out of.)

## How it works
**S9 Clean (v1.2.0, default On) — filter-then-quantise with sub-pixel trail starts.** The preprocessed luma (K5 contrast, before the K4 posterize) is summed over 8-px cells; each cell is slewed down the screen by a one-pole (1/2^vsh per line, state in two 256 x 16 block-RAM stores with `no_rw_check`), then slewed across by two one-poles (1/2^hsh per pixel) that read the cell states ahead of the pixel by their own 50 % step delay (5 / 12 / 25 / 52 px for hsh 2..5, + 4 pipeline clocks), so the smoothed tone sits on the picture (a GHDL render put the trail starts on the true 50 % contour). Trails start where that tone crosses a K4 level along the line, if its slope (normalised for the filter strength) clears K2 plus a small floor; caps — tone crossings between rows in runs of 3+ px — keep outlines closed over the tops and bottoms of shapes, thickened over two rows like the classic solidify. Each crossing's position inside its pixel, rounded to quarters (alpha = #{k in 1,3,5,7 : 8n >= k d}), blends the crossing pixel and every band boundary of its trail, so trails glide instead of jumping whole pixels. Output: [1 2 1] on Y/U/V (HD HDMI bar conditioning) and a per-line voted hsync->avid parity (U/V line-swap fix), both Clean only. K3 = strength: HD / 720p hsh 3,4,4,5 / vsh 3,3,4,4; SD hsh 2,3,3,4 / vsh 1,1,2,2.

**S9 Off — the classic detector** (v1.1.2 with Smooth off, bit-exact apart from the keyed video's 4-px lead). Processing path. Input luma is contrast-boosted around mid-grey (up to a ~9× "blowout" that clips the image toward a binary black/white mask for the cleanest possible edges), optionally posterized (128..2 levels, Edge Lab mapping), then fed through a 3x3 Sobel detector pulled from Edge Lab: four chained BRAM line buffers give a 5-row window whose three center rows — raw, or 3x3 Gaussian-blurred when Smooth (T9) is enabled — feed per-column `[1 2 1]` sums and column histories forming gx/gy; the magnitude `|gx| + |gy|` (normalized to 0..255) is compared against a threshold. The thresholded edge bit is then vertically solidified: OR'd with the same column of the previous two lines (two 1-bit line buffers), so a scanline whose magnitude dips just under threshold still triggers where its neighbours detected the contour — no gaps in the rainbow sheet. The qualified trigger is held for the entire solid run, pinning the band machine at red: the outline renders as a solid red region exactly as thick as the detected edge, with the rainbow starting at its trailing side. Luma-only and 2-D — much cleaner than the old 1-D horizontal Y+U+V difference. A per-pixel 3-bit band index selects from an 8-entry rainbow LUT (7 colours + black) in 10-bit YUV with U/V swapped for Videomancer hardware convention. A minimum-run filter rejects edge noise; the curve mode grows the band widths linearly across the trail (thin red first, each colour wider toward violet) via a per-band size table indexed by band index. The display palette itself is built by a background engine: Rainbow scheme (K1 = phase rotation), or a single-colour scheme (K6) whose trail K1 lerps toward black or white. Optional video-key passes the source through under (or, with T8 Over, on top of) the trails.

## v1.3.0, 2026-12-31 (approved review items, on top of the approved 1.2.0)
- **K2 with Clean off** (`p_knobs`, `s_thr`): 0..63 with two Poster levels, else 0..94 (was 0..255, black from 40 % up). An
  upright full edge reads 64 / 96 / 127, so 100 % keeps the strongest edges. K2 at 0 unchanged.
- **P12 above the middle** (`s_split` = P12 bit 9, Clean + Rainbow only, latched per field): edges from light to dark start at
  green. The direction of each crossing runs beside it (`c6_hf`..`c11_hf`, `c5_vf`..`c11_vf`), the cap lines keep it as a second
  bit (`elb1`, `elb2` now 2048 x 2, still one block each), `s_fall12` picks it at the trigger. `s_col_idx` walks beside
  `s_band_idx` and wraps after violet; band 7 stays black. Up to the middle the picture is bit for bit 1.2.0.
- **K1 flows** (`p_pal`): each band takes two clocks, its colour x (256 - w) and the next colour x w, w = the low bits of
  K1 x 7 (`s_kblend`). 0 as before; 1023 is 2/256 short of a full turn. The one-colour fades use the same path (black or
  white as the target): at most one code different from 1.2.0.
- **Presets**: Init and seven more; every scheme type and every switch appears in one. Plain description.
- Checks: against 1.2.0 the power-up picture is d 0.00 at 720p60, 1080p30 and 480i, and so is Clean off at the defaults.
  Latency PASS (20 = 20). HD Analog 6326 cells / 16 RAM, 86.7 MHz (seed 1), 88.7 (seed 2).
  **Build seed: `[firmware] seed = 2`**: HD Standalone stalls the router on seed 1 (killed after 300 s) and routes on seed 2 (5916 cells, 86.1 MHz).
- No motion of its own: nothing here steps per field.
- Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 88.68, SD Analog 89.68, HD HDMI 86.63, SD HDMI 80.89, HD Dual 86.69, SD Dual 89.01, HD Standalone 86.06, SD Standalone 89.03; HD HDMI HSYNC -0.16 ns.

## Controls
- **P12 Band W** (v1.3.0: above the middle, light-to-dark edges start at green) — width of each colour band in the trail, 1–128 px (1080p pixels; 720p/SD scale it to the same fraction of screen height) with a squared response (1 + k²/8192): 1–16 px on the first ~35% of travel, 25 px (default) at 43%, 64 px at 71%; on the slider as the primary performance control. Displayed as 0–100%.
- **K1 Col/Fade** — in Rainbow scheme: cycle phase (one turn, gliding from colour to colour since v1.3.0) that moves the colours through the bands. In mono schemes: fade depth/direction — centre (50) is a flat solid colour, turning down fades the trail smoothly to black, turning up bleaches it toward white. Geometry (band widths, curve, key) is unaffected.
- **K2 Edge Thr** — Clean: slope a level crossing needs to start a trail (0..124 normalised, above a floor of 6; a full-swing edge reads ~200). Classic: Sobel magnitude required to trigger a new trail (0..63 with two Poster levels, else 0..94).
- **K3 Soft/Noise** — Clean: filter strength in four zones (0–24 % lightest, the default). Classic: minimum run length, suppresses spurious short edges. Displayed 0–100 %.
- **K4 Poster** — the levels trails start from (Clean: on the smoothed tone; classic: luma posterize before edge detect); off, 128..2 levels.
- **K5 Contrast** — pre-edge contrast/blowout (1.0× to ~9.0×) whose pivot slides from mid-grey down to BT.601 black level as the knob rises: the low range is a natural centered contrast boost, while the top blows everything above ~12% luma to white and crushes the black-level noise floor to black — a video-level-aware binarizer ("3× value multiplier" style, without amplifying dark noise).
- **K6 Scheme** — colour scheme: Rainbow (default), or Red/Orange/Yellow/Green/Blue/Indigo/Violet — mono schemes render every band in that colour, with K1 lerping the trail toward black or white (T11 Reverse flips the fade direction). Built by a 5-stage background palette engine (fetch / depth-multiply / weight / lerp-multiply / store, one band per clock).
- **T7 Video Key** — pass the source video through wherever the trail has gone past violet (the black region); T8 selects whether it also rides above the bands.
- **T8 Key Pos** — with T7 on: Under keeps trails over the video; Over lets the source ride on top of the colour bands wherever its preprocessed luma is ≥ 50% (stateless luma-key matte; K5 blowout hardens the cutout).
- **T9 Clean** — On (default): smoothed tone, level-crossing edges, sub-pixel trail starts. Off: the classic detector. (Was Smooth, a 3x3 Gaussian pre-blur for the Sobel, until v1.1.2; retired.)
- **T11 Reverse** — plays the rainbow violet-first (composes with the K1 colour phase).
- **T10 Curve En** — enable the linear band-width curve.

## Version history
- **1.2.0** (2026-12-06) — S9 Clean (default On), from `prism_diag` (Ron approved it on hardware). Smooth retired; K3 doubles as the Clean strength (renamed Soft/Noise, displayed 0–100 %); K2 is the Clean slope gate. Latency 16 -> 20 (the keyed video stays 16 deep, so it sits 4 px left of the trails in both positions). Categories Edges + Color and an Init preset (as LZX set in the community copy). The palette store slices its low 10 bits instead of a narrowing `resize(signed)`: the same hardware, but GHDL sims now show the right colours (they came out green before).
- **1.1.2** (2026-10-19) — resolution scaling: P12 band widths are 1080-line pixels; 720p and SD draw 2/3 and 1/2 as many real pixels per band (rounded, 1-px floor), folded into the curve engine's coefficient (plain width = coefficient 256/171/128 by timing-ID class, extra rounding stage outside 1080). Trails are now the same fraction of screen height in every mode; the detector (Sobel, solidify, K3 min-run) stays pixel scale. 1080p bit-identical (0 px diff).
- **1.1.1** — community-repo compliance (czartroniks ID, GPL header, latency 13 -> 16).
- **1.1.0** (2026-10-04) — hardware video-contract pass: output gated to neutral black (Y 64, U=V 512) outside active video (the last band colour / keyed video used to run through hblank); black band is now Y 64, not super-black 0; mono-scheme fades target 64 (black) / 960 (white) instead of 0 / 1023. P12 Band W squared response (fine thin-trail control; was linear, 1–8 px squeezed into the first 6%); display changed px → %.
- **1.0.0** (2026-07-08) — HW-validated through round 17 (field-latched detector parameters).

## Build
v1.2.0 (2026-12-06, stock LZX flow, router1, `./build_programs.sh ron prism`). Post-route Fmax, last line per config:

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

All configs seed 1 except **HD Standalone: seed 1 hits the Makefile's 300-s kill and seed 2 closes** (inferred from its ~370 s, the same in all three builds; the stock script keeps no per-config log). iceunpack OK on all 8.

v1.1.2 (2026-10-19, router2): 6/6 seed 1 — HD Analog 82.58, HD HDMI 80.83, HD Dual 76.66, SD Analog 76.18, SD HDMI 79.06, SD Dual 81.25 MHz; 5298–5314 LC (69%), 18/32 EBR.

v1.1.0 (2026-10-04, router2): 6/6 timing-closed, 76.6–81.6 MHz, ~5150 LC (67%), 18/32 EBR. Non-1 seeds: **HD Analog seed 2** (80.06), **HD HDMI seed 2** (79.33; seed 1 stalled the router). All other configs seed 1.

## Presets
- **Init** — the initial values (S9 Clean On). A factory preset lets firmware 1.0.1 / 1.0.2 start user presets.
- Fine Lines, Wide Sheets, Bent Rainbow (Curve, Reverse), Ember Fade (to black), Violet Mist (to white), On the Picture (key Over), Raw Edges (Clean off, Reverse).
