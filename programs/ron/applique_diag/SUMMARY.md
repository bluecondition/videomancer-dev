# APPLIQUE DIAG (v0.1.1 + tone-filter A/B on S11)

**STATUS: built 2026-12-04, NOT flashed.** A diagnostic copy of `programs/ron/applique` v0.1.1
that loads beside the original (program_id `com.czartroniks.applique_diag`, name "Applique Diag").
Flashable file: `out/rev_b/ron/applique_diag.vmprog`.

Why: Ron (2026-12-04), after the veneer_ink / afterimage diags: "another two programs that might
benefit from the filter-then-quantize technique are applique and sugarcoat, i am looking for
cleaner/less noisy layers to apply textures to". In APPLIQUE every region flip swaps a whole
piece of cloth, so a cleaner, steadier label matters more than in a flat-colour program.

## What changed

One switch, **S11 = Tone Filter: Off / On** (default **On**, On in every preset).

- **Off** = the original picture, bit for bit (with Angle at Straight, see below).
- **On** = kikuchi's "filter, then quantise", ported unchanged from `veneer_ink_diag` (the
  matte pipeline is the same code):
  - luma, U and V are summed over 8-pixel cells from the newest row;
  - each cell is eased down the screen by a one-pole (1/4 a line, 1/2 a line on interlaced
    timings, a plain load on the field's first line), state in one 256 x 32 block RAM
    (Y 12-bit, U / V 10-bit);
  - two one-poles across (1/4 per half-res step);
  - the quantiser reads that filtered luma and the chroma class reads that filtered U / V;
  - the quantiser's 1-code left-neighbour hysteresis is off.
- **New in this diag (On only): grey regions are hue-stable.** When a cell's saturation class is
  grey, its hue sector is forced to 0. In the original a grey region's hue sector is decided by a
  few codes of chroma, so it flips with sensor noise. That flip changes the label even though
  the colour stays grey. It moves seams, and in Patchwork it changes the slot, so the cloth
  swaps. This one change cuts the On chroma-class flicker by 3 to 7x (tables below).
- Same latency (84 clocks) in both positions; the blanking gate, the output conditioning and
  the avid handling are untouched.

### What the grey-hue fix changes in each Colour mode (K4)

| Colour | Effect of the grey fix (On only) |
|---|---|
| Source | None visible: grey regions are drawn grey whatever their hue. It removes the seams (S7) and mode-filter churn that the noisy hue made between grey regions. |
| Tint | Visible: grey regions used to take a tint from their own (noise-decided) hue sector; now every grey region gets the same tint (sector 0 + the set's hue turn). |
| Palette | None: the fill and the seams follow the luma level only. |
| Patchwork | Large: a grey region's slot is now its luma level (it was level + a random hue term), so grey areas no longer change cloth from field to field. Grey areas also lose the hue-driven variety: grey regions of one level share one cloth. |

### Repurposed switch

S11 was **Angle: Straight / Bias**; Angle is now fixed at **Straight** (its TOML default) in
both positions. The preset "Tile Bias" (the only preset with Bias) therefore draws straight.
The sets' own bias recipes still draw on the diagonal.

## What Ron should look at

1. **Live camera, Patchwork (K4 right), Seams On.** This is where the original churns most:
   cloth swapping in grey and pale areas from field to field. Flip S11: On should hold still.
2. **Palette, default Quilt, Levels 5..8.** Region borders: the flashing pixels along borders
   should be gone. Shapes become rounder blobs, about 16 px wide.
3. **Borders between two strong colours (Source / Tint / Patchwork).** Look for bands of a third
   class. The blur carries the chroma through an in-between hue, which draws a 10-20 px stripe
   of a third cloth, with parallel seams, along the border. The model says it covers about 1.4 %
   of the bear and 3.9 % of the RGB-bears collage (see `.inkdiag_work/applique/stills/selfie_quilt_patchwork_seams_L4_crop.png`,
   the red / green border). No cheap remedy helped in the model (below).
4. **Strong luma edges at 8 Levels**: the same blur puts a band of the in-between level(s) along
   hard edges. In the model it covers less of the picture than the original's ragged edge
   speckle, but it is steady, so look at whether it reads as an outline of cloth or as a stray
   strip.
5. **Adaptive thresholds (S8, the default) re-balance in On.** The histogram is taken from the
   filtered luma, so busy textures (which the filter averages to mid grey) move the equal-area
   thresholds. Regions can land on a different level, and so on different cloth, than in Off.
   For a like-for-like A/B, set S8 = Fixed.
6. **Tint mode**: grey regions now all share one tint (the grey-hue fix).
7. 720p / SD / interlaced: the filter uses 1/2 a line down the screen on interlaced timings (as
   veneer_ink_diag), and the 8-px cells are pixel-scale, so the blobs are relatively larger at
   SD, like the rest of the matte pipeline.

## Measurements (integer model of the decision path)

`.inkdiag_work/applique/` (tonemodel.py = veneer_ink_diag's RTL-verified model, the decision path is
the same; amodel.py = the grey fix, fringe variants, region and fringe statistics; flicker.py,
tables.py -> flicker.txt). Two frames of the same picture with independent Gaussian noise on
Y, U, V; % of labels (one per pixel pair) that differ. Default levels (Adaptive, 5 Levels), thresholds
placed from the clean picture.

| picture | noise (8-bit sigma) | Palette cloth (level) Off -> On | chroma class Off -> filter only -> On | Patchwork cloth (slot) Off -> On | full label Off -> On |
|---|---|---|---|---|---|
| bear | 1 | 0.86 -> **0.21** | 9.26 -> 3.62 -> **1.09** | 10.00 -> **1.30** | 10.01 -> **1.30** |
| bear | 3 | 2.15 -> **0.58** | 19.73 -> 7.49 -> **2.23** | 21.32 -> **2.79** | 21.36 -> **2.79** |
| selfie | 1 | 1.77 -> **0.68** | 13.14 -> 5.66 -> **0.79** | 14.69 -> **1.46** | 14.73 -> **1.47** |
| selfie | 3 | 4.24 -> **1.79** | 25.71 -> 11.57 -> **1.66** | 28.82 -> **3.41** | 28.99 -> **3.43** |

Fixed thresholds, Palette cloth (level), Off -> On: bear sigma 1 L4 0.78 -> 0.24; bear sigma 1 L8 1.50 -> 0.40; bear sigma 3 L4 1.87 -> 0.66; bear sigma 3 L8 3.64 -> 1.06; selfie sigma 1 L4 0.54 -> 0.11; selfie sigma 1 L8 1.27 -> 0.29; selfie sigma 3 L4 1.24 -> 0.31; selfie sigma 3 L8 3.22 -> 0.79 %.
For information, the grey-hue fix alone on the OLD path would give chroma-class flicker bear sigma 1: 2.18, bear sigma 3: 4.69, selfie sigma 1: 1.99, selfie sigma 3: 3.87 %: the grey fix is the larger lever for the chroma class, the filter roughly halves what is left. Full tables (Levels 4 / 8 / default, all variants): `.inkdiag_work/applique/flicker.txt`.

Layer cleanliness (sigma 1, one frame, Adaptive 5 Levels): regions / % of pixels in regions under
64 px / % third-class fringe (a sample whose class is neither of the classes 16 px either side, or
8 lines above / below, where those two differ).

| picture | path | Palette (level) | chroma class | Patchwork (slot) | full label |
|---|---|---|---|---|---|
| bear | Off | 1721 / 1.24 / 8.60 | 5158 / 3.90 / 17.87 | 14637 / 9.63 / 29.13 | 15174 / 10.06 / 33.90 |
| bear | **On** | 287 / 0.15 / 4.79 | 272 / 0.13 / 1.42 | 1702 / 0.76 / 11.00 | 1702 / 0.76 / 11.19 |
| selfie | Off | 8412 / 5.81 / 21.33 | 7561 / 6.10 / 14.74 | 24646 / 15.23 / 36.65 | 26235 / 16.15 / 42.00 |
| selfie | **On** | 3042 / 1.82 / 20.82 | 372 / 0.21 / 3.93 | 4652 / 2.57 / 24.56 | 4898 / 2.72 / 27.12 |

The two fringe remedies suggested in the brief were tried in the model and neither helps: hue from
the first pole (aligned by 3 steps) with saturation from the second, and hue from whichever pole is
more saturated. A third variant, hue and saturation from the more saturated pole, was also tried. All
three moved the chroma fringe by at most 0.2 points (bear 1.42 -> 1.57 / 1.48 / 1.54 %, selfie 3.93
-> 3.99 / 3.96 / 3.72 %) and raised the class flicker slightly. None is in the build.

## RTL checks

- GHDL elaboration (`~/veneer_work/check.sh`): clean.
- Two image sims (bear, 1080p29.97 decimation 1, Depth 0 so luma is the bin centroid, Fixed
  thresholds, 5 Levels, Source colour, Seams Off; S11 Off and On): both exit 0. The luma bin of
  each pixel decoded from the output agrees **100 %** with the model, Off with the old path and
  On with the new one (decodable pixels, the same constant 1-px output offset in both). The On
  regions sit **+0.77 line down, +0.71 px right** of the Off regions in the RTL, and +0.78 / +0.71
  in the model: no diagonal drift, no extra shift. Details: `.inkdiag_work/applique/sim/RESULTS.txt`,
  image `sim/rtl_off_on_half.png`.
- The grey-hue fix itself is one line of the class stage (`tk6_hue` forced to 0 when the
  saturation is under C_SAT1). The sim's Source colour draws grey regions grey either way, so it
  shows only through the label (seams, Patchwork); it is checked by the model only.

## Build

`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=1500 ./build_programs.sh ron applique_diag`

2026-12-04, router1, **seed 1 on all six configs** (no retries), 7185-7209 / 7680 LC (93.6-93.9 %),
23 / 32 block RAMs (original: 6363-6395 LC, 21 RAMs). Each value is the post-route Fmax (the builder's
last "Max frequency" line, no FAIL); every `.bin` passes `iceunpack`.

| Config | Seed | Fmax (MHz) | Target | LC | EBR |
|---|---|---|---|---|---|
| HD Analog | 1 | 88.54 | 74.25 | 7194 | 23 |
| SD Analog | 1 | 85.32 | 27 | 7209 | 23 |
| HD HDMI | 1 | 86.63 | 74.25 | 7185 | 23 |
| SD HDMI | 1 | 85.88 | 27 | 7191 | 23 |
| HD Dual | 1 | 88.95 | 74.25 | 7203 | 23 |
| SD Dual | 1 | 85.94 | 27 | 7197 | 23 |

Standalone yosys (program + core): 4071 LUT4 + 1311 carry + 23 RAM (original 3442 + 1035 + 21);
`emulate_transparency` 0 in both. The tone RAM carries `no_rw_check`: it is read a cell ahead of
the cell it writes, so it never reads the address it writes in the same clock.

## Files

- `applique_diag.vhd`: `p_tfram`, `p_tone` (after `p_srom`), the switch decode in `p_ctl` and
  the three `DIAG` switch points in `p_h` (ys17, the stage-20 hysteresis, lab21).
- `applique_diag.toml`: id, name, description, S11, presets.
- Work: `.inkdiag_work/applique/` (model, tables, stills, sims, build log).
- Stills (textured output from APPLIQUE's own `model.py` fill on the model labels, Off left / On
  right, one noisy frame, Adaptive thresholds): `.inkdiag_work/applique/stills/<pic>_<case>_half.png`
  (both sides at half size) and `_crop.png` (800 x 540 at 1:1); full 1080p side-by-side for the
  defaults (`bear_default.png`, `selfie_default.png`). Cases: default (Quilt, Palette, Seams On,
  5 Levels), Quilt Palette / Patchwork with Seams at Levels 4 and 8, Deco Palette / Patchwork
  without Seams at Levels 4 and 8.
