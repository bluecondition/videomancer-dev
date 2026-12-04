# SUGARCOAT DIAG2

**STATUS: built 2026-12-04 (all six configs, router1), NOT flashed.** The second diagnostic copy of
`programs/ron/sugarcoat` v2.0.0. Ron flashed `sugarcoat_diag` and reported: "seems smoother but it
seems like it lost some of its levels". This copy keeps the diag's tone filter and fixes what the
integer model blames for the lost levels.

Load all three and set the same knobs to compare: **Sugarcoat**, **Sugarcoat Diag**, **Sugarcoat Diag2**.

## Why the diag lost levels

Measured with the integer model (`.inkdiag_work/sugarcoat/v2/why.py`, `whyrep.txt`).

- **Pictures:** the bear (a full-range photograph) and the selfie (a low-contrast room with a
  figure, closer to camera material).
- **Settings:** Variety 2 / 5 / 8, Split Fixed and Adaptive, Map Chroma and Luma.
- **Noise:** one frame at sigma 1 (8-bit).

Four causes are real; one is ruled out.

**1. The Adaptive split misplaces thresholds on the filtered luma** (the default, S8 Adaptive).

- **The mechanism.**
  - Adaptive places each threshold by equal population over a 64-bin histogram (4-code bins).
  - A threshold goes at the top of the bin where the population crosses k / n.
  - The tone filter holds flat areas still, so its histogram is peakier. On the selfie the
    largest bin is 11.0 % of the picture; with g1 it was 9.5 %.
  - A whole peak bin then lands in one level.
- **Selfie, Variety 5, Map Luma:**

  | | Thresholds | Level shares |
  |---|---|---|
  | Original | 84 / 96 / 112 / 136 | 24.8 / 21.7 / 13.7 / 21.4 / 18.3 % |
  | Diag | 92 / 96 / 112 / 128 | 34.4 / **6.7** / 23.8 / 16.9 / 18.3 % |

  The second level is left 4 codes wide and keeps a third of its share.
- **Selfie, Variety 8:** one level drops from 15.8 to 6.9 %.
- **Balance score** (smallest Adaptive level × n, mean of the four Adaptive settings; 1 is
  equal):
  - selfie: 0.50 in the original, **0.44** in the diag;
  - bear: 0.77 → 0.89 (the bear's histogram is not peaky).
- **Checked in RTL.** I ran one sim of the diag with S8 Adaptive (bear, 1080p, decimation 1,
  3 frames). The placement arithmetic matches the model:
  - centroids are bit-exact;
  - luma bins agree 99.6–99.99 %;
  - the chroma class agrees 100 %.
- **The sim also found an old start-up bug.** It is in the original too and is not the cause of
  a lasting loss:
  - A reload frame skips the pass that clears the histogram. Reload frames are power-up, a
    new Variety, and every Fixed frame.
  - The next pass then reads two frames of counts against one frame's total. After a stretch
    in Fixed it reads many frames, wrapped at 16 bits.
  - That throws the thresholds and centroids toward black. The capture showed centroids
    70 / 74 / 86 / 98 / 114 instead of 74 / 90 / 122 / 166 / 210, which is exactly the
    model's two-frame result.
  - On hardware the 1/4-per-frame low-pass takes a quarter of that kick, once each time the
    Variety slider stops. When S8 goes from Fixed to Adaptive the kick goes toward wherever
    the wrapped counts point.

**2. Range compression on low-contrast pictures** (mostly the Fixed split). The low-pass pulls
peaks toward the mean.

| Picture | Luma std | p1 / p99 |
|---|---|---|
| Selfie | 33.4 → 28.2 (−16 %) | 47 / 200 → 51 / 189 |
| Bear | 53.0 → 51.2 (−3 %) | 65 / 228 → 67 / 225 |

- **Effect on Fixed levels.** Selfie, Fixed, Variety 8, Map Luma: the darkest and lightest
  levels fall from 0.4 / 0.5 % to 0.1 / 0.1 %. Candies covering more than 0.2 % of the picture
  go from 8 to 6.
- **Effect on K5 Level.** The narrower spread makes K5 Level about a fifth stronger on such
  pictures.

**3. K4 Shade gets flatter** (Sugarcoat-specific: the label-to-candy step).

- **The mechanism.** A candy's brightness is shifted by (bin centroid − 128) × Shade, and
  Adaptive centroids are percentiles of the filtered luma.
- **Centroid spread, top − bottom:**

  | Picture | Variety 5 | Variety 8 |
  |---|---|---|
  | Selfie | 88 → 68 (−23 %) | 108 → 88 (−19 %) |
  | Bear | 140 → 136 | 148 → 144 |

- **Effect.** The candies of different levels look more alike in brightness.

**4. Small features are gone** (inherent to 16-px blobs).

- **Share of the picture in regions under 1,024 px** (Variety 5, Adaptive, Chroma):
  - bear: 8.2 → 2.8 %;
  - selfie: 20.9 → 10.8 %.
- **Local variety** (distinct candies per 64 x 64 px block, mean of 8 settings):
  - bear: 2.94 → 2.54;
  - selfie: 3.53 → 3.33.
- **Where the changed pixels sit.**
  - Bear, Variety 5, Adaptive, Chroma: 11.8 % changed, and 11.7 of those points are within
    8 px of an original border. They are border smoothing and swallowed specks.
  - Selfie, Variety 5, Adaptive, Luma: 38.5 % changed, 30.9 near borders. 6.8 are inside
    big regions, which is cause 1's threshold shift.
- **What does not change.** Global candy counts hardly move: candies over 1 % of the picture
  summed over the 8 settings go 54 → 54 on the bear and 62 → 59 on the selfie. The levels
  are not gone from the picture; they no longer mix finely inside each area.

**Ruled out: saturation.**

| Picture | Grey share | Hue groups |
|---|---|---|
| Bear | 61.8 → 61.6 % | each within 1.3 points |
| Selfie | 52.1 → 51.6 % | each within 1.3 points |

The one-pole chroma does not push coloured areas into grey, and the grey-hue hold merges
nothing that was distinct.

## Remedies scored

Model: `.inkdiag_work/sugarcoat/v2/remedies.py`; table `tables2.md`. Every variant uses the
diag's chroma. The measures, averaged over Variety 5 / 8 × Fixed / Adaptive × Chroma / Luma:

- **distance:** the sum of |class share − original's|, sigma 1.
- **flicker:** class flicker between two noise fields, at sigma 3 and sigma 6.
- **regions and specks:** regions, and the share of the picture in regions under 64 px, for
  the Adaptive settings.

**bear**

| path | distance, Fixed | distance, Adaptive | smallest Adaptive level x n | centroid spread V5 / V8 | classes > 1 % | local variety | flicker sigma 3 | flicker sigma 6 | regions | < 64 px |
|---|---|---|---|---|---|---|---|---|---|---|
| original | 0.0 % | 0.0 % | 0.77 | 140 / 148 | 54 | 2.94 | 4.02 % | 7.17 % | 14,848 | 2.48 % |
| diag v1 | 5.9 % | 10.8 % | 0.89 | 136 / 144 | 54 | 2.54 | 1.54 % | 2.84 % | 2,696 | 0.30 % |
| diag2, Range Off | 5.9 % | 13.4 % | 0.95 | 136 / 143 | 54 | 2.54 | 1.56 % | 2.88 % | 2,664 | 0.31 % |
| **diag2, Range On (default)** | 37.5 % | 13.4 % | 0.95 | 170 / 179 | 56 | 2.65 | 1.58 % | 2.90 % | 2,664 | 0.31 % |
| diag2 with x1.125 | 18.6 % | 13.4 % | 0.95 | 153 / 161 | 56 | 2.59 | 1.56 % | 2.88 % | 2,664 | 0.31 % |
| R3: one luma pole + 256 bins | 4.8 % | 13.7 % | 0.93 | 138 / 145 | 54 | 2.60 | 1.72 % | 3.17 % | 3,263 | 0.42 % |
| R1: detail, fine = g1, T 4 (16) | 3.4 % | 13.6 % | 0.95 | 138 / 144 | 54 | 2.72 | 2.26 % | 4.12 % | 7,888 | 1.29 % |
| R1: detail, fine = g1, T 8 (32) | 4.2 % | 13.2 % | 0.94 | 136 / 144 | 54 | 2.63 | 1.92 % | 3.51 % | 5,367 | 0.84 % |
| R1: detail, fine = raw row, T 4 (16) | 2.7 % | 15.1 % | 0.95 | 138 / 145 | 54 | 2.75 | 3.66 % | 6.03 % | 12,220 | 1.85 % |

**selfie**

| path | distance, Fixed | distance, Adaptive | smallest Adaptive level x n | centroid spread V5 / V8 | classes > 1 % | local variety | flicker sigma 3 | flicker sigma 6 | regions | < 64 px |
|---|---|---|---|---|---|---|---|---|---|---|
| original | 0.0 % | 0.0 % | 0.50 | 88 / 108 | 62 | 3.53 | 4.26 % | 7.23 % | 42,524 | 7.50 % |
| diag v1 | 15.6 % | 27.1 % | 0.44 | 68 / 88 | 59 | 3.33 | 1.53 % | 2.84 % | 20,855 | 3.10 % |
| diag2, Range Off | 15.6 % | 19.6 % | 0.83 | 70 / 90 | 59 | 3.37 | 1.56 % | 2.90 % | 21,358 | 3.08 % |
| **diag2, Range On (default)** | 14.4 % | 19.6 % | 0.83 | 87 / 112 | 64 | 3.52 | 1.61 % | 3.00 % | 21,358 | 3.08 % |
| diag2 with x1.125 | 13.6 % | 19.6 % | 0.83 | 79 / 101 | 63 | 3.45 | 1.60 % | 2.98 % | 21,358 | 3.08 % |
| R3: one luma pole + 256 bins | 13.8 % | 18.3 % | 0.90 | 74 / 95 | 60 | 3.41 | 1.80 % | 3.34 % | 26,179 | 4.02 % |
| R1: detail, fine = g1, T 4 (16) | 6.8 % | 11.8 % | 0.83 | 83 / 102 | 61 | 3.45 | 3.13 % | 5.51 % | 39,062 | 6.63 % |
| R1: detail, fine = g1, T 8 (32) | 11.1 % | 15.6 % | 0.85 | 78 / 98 | 62 | 3.40 | 2.79 % | 4.91 % | 35,825 | 5.86 % |
| R1: detail, fine = raw row, T 4 (16) | 3.7 % | 14.0 % | 0.87 | 89 / 109 | 61 | 3.44 | 6.36 % | 9.93 % | 47,009 | 7.25 % |

The remedies:

- **R1, detail pass-through** (`tone + core(fine − tone, T)`, the first guess). It brings
  levels back by bringing the speckle back, and the flicker with it.
  - **With the raw pair-averaged row as "fine":** flicker comes back to the original's on the bear
    and goes to 1.5 times it on the selfie.
  - **With g1, the old 3x3 smoother, as "fine":** the diag's flicker doubles (selfie, T 16:
    3.13 % against 1.53 %; original 4.26 %). Regions go back to 92 % of the original's
    count.
  - **Cost.** g1 needs the three luma line buffers and the delay ring back, about 150 LC, and
    the chip has about 10 LC to spare.
  - **Verdict:** rejected, on smoothness and on fit.
- **R3, lighter filter.** One luma pole, poles at 1/2, or vertical at 1/2.
  - **Gain:** little. Local variety on the selfie goes 3.37 → 3.41.
  - **Cost:** flicker +12–36 % and regions +21–48 %.
  - **Verdict:** not taken. Dropping the second luma pole would also free some LC if room were
    ever needed.
- **256-bin Adaptive placement.**
  - **Effect:** the selfie's balance score goes 0.44 → 0.83 (bear 0.89 → 0.95), and the
    Adaptive distance to the original goes 27.1 → 19.6 %.
  - **Flicker:** unchanged.
  - **Why some distance remains.** The original itself is unbalanced (0.50), and an exact
    match to the original would mean copying its misplacement.
  - **Verdict:** **taken.**
- **R2, gain about mid-grey on the tone, × 1.25.**
  - **Adaptive:** the levels are unchanged, because the thresholds follow the gained
    histogram. It restores the centroid spread: selfie 87 / 112 against the original's
    88 / 108.
  - **Fixed:** it brings the extreme levels back.
  - **Selfie overall:** candies over 1 % go 64 (original 62, diag 59), local variety 3.52
    (original 3.53), flicker +5 %.
  - **On the full-range bear it overshoots.** The spread becomes 170 / 179 against the
    original's 140 / 148. Fixed, Variety 8: the darkest drawn level goes 6 → 24 % and the
    lightest 13 → 21 %.
  - **Verdict:** **taken, on a switch**, because it depends on the source.

## What diag2 is

sugarcoat_diag plus three changes, marked `DIAG2` in the source:

1. **Adaptive at full 8-bit resolution.**
   - The histogram has 256 bins (the RAM already had 256 entries; 64 were used).
   - A threshold sits on the code where the population crosses k / n, a centroid on the code
     at (k + ½) / n.
   - The 1/4-per-frame low-pass now always moves at least one code. It used to stall up to 3
     codes short, which 1-code bins would show.
2. **The histogram is cleared every frame.** On a reload frame the pass still walks the
   histogram but places nothing. This fixes the start-up bug above.
3. **S10 Range: Off / On** (default **On**; every preset On).
   - **On:** the tone luma × 1.25 about mid-grey, clamped, before the histogram and the
     quantiser.
   - **Off:** the diag plus changes 1 and 2.
   - **The A/B:** Off against On shows whether the range restore is what is missing. Off
     against Sugarcoat Diag shows the threshold fix alone.
   - **Angle**, which S10 used to be, is tied to Straight.

Every other control, the candy, the lines, the latency (84 clocks) and the output contracts are
the diag's.

## RTL check

Two image sims, both at the hardware raster: the bear, 1080p29.97, decimation 1, three frames
(two warm-up, one captured), Variety 5, S8 Adaptive. They used SIM-ONLY copies whose output shows
the cleaned label (Y = bin centroid, U / V = class codes) with `C_SIM_FAST`: thresholds take the
last frame's placement, with no low-pass.

- **The diag, as built** (`sim/v1_adapt`).
  - It shows the start-up bug: centroids 70 / 74 / 86 / 98 / 114.
  - That is bit-exact to the model fed a two-frame histogram against a one-frame count.
    Against that model the luma bins agree 99.6 % (99.99 % at the best shift) and the class
    agrees 100 %.
  - So the placement arithmetic in RTL is the model's. The bug is only the uncleared
    histogram.
- **Diag2, S10 Range On** (`sim/d2_adapt`), the same frame schedule.
  - Centroids are 59 / 80 / 120 / 175 / 229, bit-exact to the model (256-bin placement on the
    × 1.25 tone).
  - The luma bins and the chroma class agree **100.00 %**, at the same constant 1-px pipeline
    offset.
  - The clearing pass works: the third frame is already correct.
- **Not exercised:** the 1/4-per-frame low-pass, and with it the stall fix. `C_SIM_FAST`
  bypasses it.

Checks: `sim/v1_adapt_check.txt`, `sim/d2_adapt_check.txt`; images `sim/*/out.png`.

## Build

`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=1500 ./build_programs.sh ron sugarcoat_diag2`
(router1, as the original and the diag). The vmprog is `out/rev_b/ron/sugarcoat_diag2.vmprog`
(454,433 bytes, unsigned).

| Config | Seed | Fmax (MHz) | Target | LC | Block RAM |
|---|---|---|---|---|---|
| HD Analog | 1 | 98.77 | 74.25 | 7,227 / 7,680 (94 %) | 17 / 32 |
| HD HDMI | 1 | 85.72 | 74.25 | 7,241 (94 %) | 17 |
| HD Dual | 1 | 93.07 | 74.25 | 7,242 (94 %) | 17 |
| SD Analog | 1 | 79.72 | 27 | 7,234 (94 %) | 17 |
| SD HDMI | 1 | 88.46 | 27 | 7,215 (94 %) | 17 |
| SD Dual | 1 | 90.70 | 27 | 7,232 (94 %) | 17 |

- All six bitstreams unpack, and `program_config.bin` carries "Sugarcoat Diag2" and "Range".
- The diag built at 7,203–7,229 LC, so diag2 is +13 to +26 LC.
- Packed before the build (HD Dual): 7,242 LC.

Standalone yosys (program only):

| Build | LUT | Carry | FF |
|---|---|---|---|
| diag | 4,045 | 1,126 | 2,729 |
| diag2 | 4,054 | 1,131 | 2,741 |

- **What the parts cost.**
  - Dropping the 64-bin arithmetic and tying Angle paid for the gain.
  - The stall fix costs about 25 LUT. Its first form cost 62.
  - The clearing pass costs about 7.
  - The S10 mux costs 2.
- **Block RAM:** `emulate_transparency` is 0.

## Stills

Three across: original | diag | diag2 (Range On), textured by Sugarcoat's own `model.py`, sigma 1.
Adaptive, Candy Shop, Shade 448, Gloss 600, Scale 384. Files are in
`.inkdiag_work/sugarcoat/v2/stills/` (`*_half.png` = half size):

| File | Map | Variety |
|---|---|---|
| `{bear,selfie}_0_CandyShop_Chroma_V5` | Chroma | 5 (the defaults) |
| `_1_CandyShop_Chroma_V8` | Chroma | 8 |
| `_2_CandyShop_Luma_V8` | Luma | 8 |

`{bear,selfie}_crop_V8_Luma.png` are full-resolution crops of the last pair.

## What Ron should look at

1. **Levels on the same source and knobs, Range On.** Diag2 against the diag: the level areas
   should be more even, and the candies further apart in brightness.
2. **S10 Range Off / On.**
   - On a low-contrast camera picture, On should look closer to the original's spread.
   - On a full-range picture with the Fixed split, On pushes more of the picture into the
     darkest and lightest candies. That is the overshoot to judge.
3. **What does not come back.** The fine mix of several candies inside one area (hair, fur,
   specks) was what flickered. The model finds no way to restore it without restoring the
   flicker.
4. **Moving Variety or S8.** A brief extra jump of the splits as they settle should be gone:
   - toward dark after the Variety slider stops;
   - anywhere after S8 goes from Fixed to Adaptive, when the old pass read a histogram
     accumulated and wrapped over the whole Fixed stretch.

   It is small: the low-pass takes a quarter of it. The original and the diag still have it.

## Files

- `programs/ron/sugarcoat_diag2/`: `sugarcoat_diag2.vhd` and `sugarcoat_diag2.toml`.
- `.inkdiag_work/sugarcoat/v2/`:
  - `why.py` / `whyrep.txt`: the causes.
  - `remedies.py` / `remrep.py` / `tables2.md`: the remedies.
  - `stills3.py` and `stills/`.
  - `sim/`: `sim2.sh`, `mkdbg2.py`, `simcheck2.py`.
  - `build/build.log`.
