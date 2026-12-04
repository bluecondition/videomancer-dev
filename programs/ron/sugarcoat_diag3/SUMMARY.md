# SUGARCOAT DIAG3

**STATUS: built 2026-12-04 (all six configs, router1 seed 1), NOT flashed.** The third diagnostic
copy of `programs/ron/sugarcoat` v2.0.0. Ron flashed `sugarcoat_diag2` and reported: "looking worse
than ever ... everything's been flattened now so there are only 2 levels and all the detail is
gone". By "levels" he means the number of different levels in the picture, each one a different
texture.

Load beside **Sugarcoat**, **Sugarcoat Diag** and **Sugarcoat Diag2** with the same knobs.

## What was wrong with Diag2

Diag2's logic is not broken. Checked on this report (work dir `.inkdiag_work/sugarcoat/v3/`):

- **RTL with the real threshold easing** (`C_SIM_FAST` false, 12 to 16 frames, every threshold
  write logged): thresholds settle on the model's values, on the bear and the selfie.
- **Synthesis:** `sq` is not re-encoded as an FSM; the Range and low-pass arithmetic match their
  expected values on every input after `ghdl` + `synth_ice40` (`rngchk/`).

The fault is the placement rule on a picture where **one tone holds most of the screen**, such as a
subject in front of a dark backdrop. The two test stills have no such tone (their largest luma code
holds 2 to 3 % of the picture), so no earlier check could show it.

- Adaptive places thresholds by equal population. Every threshold whose share falls inside the
  dominant tone lands on it, and the monotonic rule stacks them two codes apart (18, 20, 22 ...).
  The levels between them are empty.
- The original spreads a dark backdrop over many codes (camera noise), so it still shows levels
  there: the noisy layers. The tone filter narrows it to a few codes (the first diag: "lost some
  of its levels").
- Diag2's Range clamped everything under code 26 to code 0, below the threshold floor of 18, so the
  whole backdrop became one code and the stack sat above it.
- Separately, the histogram bins are 16-bit and wrapped. A 1080p frame has 129,600 samples, so a
  tone over half the screen wrapped its bin. This is in the original too.

Reproduced in RTL on the bear with its background crushed to black (74 % of the picture):

| Variety | Diag2, Range On | Diag3 rule |
|---|---|---|
| 5 | thresholds 18 / 20 / 22 / 59: **3 levels** (70 / 9 / 20 %) | 29 / 58 / 88 / 124: 5 levels |
| 8 | 18 / 20 / 22 / 24 / 26 / 36 / 93: **3 levels** | 20 / 35 / 55 / 73 / 91 / 113 / 144: 8 levels |

At the hardware raster (1080p, decimation 1) the wrap shows too. Diag2, Range On, Variety 5, the bear
with 58 % of the picture black: the black bin wraps, the count falls short, and only two thresholds
are placed (79 and 205); the other two go to 235. That is a picture of two to three levels. Diag3
at 1080p on the 74 %-black bear places all four (31 / 70 / 110 / 159 with Range On, 19 / 31 / 73 /
126 with Range Off).

Ron's scene is not known. The match with his three reports (original: levels but noisy; diag: some
lost; Diag2: two left) is the evidence, not a capture of his picture.

## What Diag3 changes (marked `DIAG3` in the VHDL)

1. **Capped population.** In the placement, one luma code counts for at most 1/32 of the frame's
   samples. The sequencer makes two passes over the 256-bin histogram each frame: the first adds up
   the capped counts, the second places thresholds and centroids on them and clears. A flat
   backdrop then costs about one level and the rest are spread over the remaining tones. Pictures
   with no dominant tone place exactly as in Diag2.
2. **Histogram bins saturate** at 65,535.
3. **S10 Range clamps to 16 .. 235** (was 0 .. 255) and **defaults to Off** (every preset Off). With
   Range Off the default position is the first diag plus the new placement.

Kept from Diag2: 256-bin placement, the one-code minimum step in the 1/4-per-frame low-pass, the
histogram cleared every frame. S10 is still Range (Angle tied to Straight).

Level shares with the new rule, from histograms captured in RTL (`place.py`): every level holds at
least 3 % of the picture on all nine test histograms at Variety 4, 5 and 8 (bear, selfie, and their
dark, high-contrast and black-backdrop versions). Diag2 gives 3 to 7 of 8 on the dark ones.

## Not fixed, not checked

- **Fine detail** is still removed by the tone filter (8-px cells and three poles). That is what
  makes the layers quiet; Diag3 does not change it.
- **Split Fixed** is unchanged: equal steps from 16 to 235, so a low-contrast or dark picture still
  uses only some of them. Range On helps there.
- A threshold can still land beside a large flat tone; nothing seeks the valleys of the histogram.
- The vblank work is longer: about 3,750 clocks (1.7 lines at 1080p, 4.4 at SD). Not run at SD or
  interlaced timings.
- The same equal-population rule, the wrapping bins and the uncleared histogram are in Sugarcoat,
  Applique v0.2.0, Veneer and Veneer Ink. Not touched.

## Build

router1, seed 1 on all six configs.

| Config | Fmax (MHz) | LC |
|---|---|---|
| HD Analog | 91.42 | 7,368 |
| SD Analog | 88.18 | 7,348 |
| HD HDMI | 90.79 | 7,347 |
| SD HDMI | 89.96 | 7,357 |
| HD Dual | 89.33 | 7,346 |
| SD Dual | 93.43 | 7,362 |

96 % logic (Diag2: 94 %), 17 of 32 block RAMs. Latency 84 clocks.
`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=1500 ./build_programs.sh ron sugarcoat_diag3`
