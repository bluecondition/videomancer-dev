# SUGARCOAT DIAG

**STATUS: built 2026-12-04 (all six configs seed 1, router1), NOT flashed.** A diagnostic copy of
`programs/ron/sugarcoat` v2.0.0: kikuchi's "filter, then quantise" tone filter (as built and
measured on `veneer_ink_diag`) feeds Sugarcoat's matte quantiser, so the candy regions are
cleaner and hold still on live video. Ron asked for "cleaner/less noisy layers to apply
textures to".

## No A/B switch: load the original beside it

The filter did not fit next to the original path. Packed logic cells (`nextpnr --pack-only`,
HD Dual; the chip has 7,680, the guide is about 94 %, the hard ceiling 7,250):

| Option (SPEC.txt) | LC | Fits? |
|---|---|---|
| original Sugarcoat v2.0.0 | 7,077 | (92 %) |
| a. full port + A/B switch (S10; Angle tied to Straight) | 7,908 | no (103 %) |
| b. the same, with sprinkles, grain and the Gloss knob all cut | 7,468 | no (97 %) |
| c. the filter replaces the old smoother, no switch, every feature kept | 7,290 | no (95 %) |
| **c, with ONE horizontal pole on the chroma instead of two (built)** | **7,225** | yes (94 %) |

So this diag has **no switch**. To compare, load the original **Sugarcoat** and **Sugarcoat
Diag** and set the same knobs on both. Every control is the original's, S10 Angle included.
All six presets are unchanged.

What was given up to fit: the chroma half of the filter eases across the screen with one
one-pole, not two. The luma keeps both. In the model that costs about a tenth of the gain on
the chroma class (bear, Variety 5: Off 1.43 %, two poles 0.53 %, one pole 0.58 %), and nothing
measurable on the selfie. No feature of the original was cut.

## What changed

The matte quantiser and the Adaptive histogram now read the tone filter instead of the 3x3
smoother:

- **Luma.** Summed over 8-px cells and eased down the screen per cell (1/4 a line; 1/2 on
  interlaced timings; the first line of a field loads). The state is in one 256 x 32 block RAM.
  Then two one-poles across (1/4 per half-res step).
- **Chroma class.** U and V are filtered the same way down the screen, then cross ONE pole.
  The hue of a grey region is held at one sector.
- **Hysteresis.** The 1-code left-neighbour band is gone; the filter holds the borders.

Everything after the quantiser is unchanged: K5 Level, the thresholds (Fixed / Adaptive), the
5-sample and 5-row mode filters, the class map, the candy, lines, output conditioning,
blanking gate and avid handling. Latency is 84 clocks, as the original. The source compiles
the original path out with one constant (`C_TONE := '1'`; `'0'` rebuilds the original
picture bit for bit).

The price is detail. Tone shapes become blobs about 16 px wide. Thin features and fine
speckle (fur, hair strands, small highlights) merge into their surroundings.

## What Ron should look at

1. **Region-border flashing on live video** (HD HDMI, camera). Compare against the original at
   the same settings. Candy swapping along region edges should be far rarer, especially at
   Variety 8. In the model, class flicker is 0.24–0.50 x the original's (table below).
2. **Speckle.** The same picture should break into far fewer, simpler regions: on the bear a third
   to a tenth as many, on the busier selfie roughly 35–60 % as many. Fewer stray single candies inside a region.
3. **What detail is lost.** See the stills (left = original, right = diag). Faces keep eyes,
   nose and mouth as shapes; hair and fur become a few large regions.
4. **Left edge and top lines.** The poles load at the first cell of each line and the vertical
   state at the first line of a field, as on veneer_ink_diag. Watch for a smear on the
   left-most ~16 px or at the top.
5. **Interlaced sources** (1080i / SD). The vertical ease is 1/2 a field line there, which
   should give a similar reach on screen. Not simulated.

## Model results (integer model of the decision path)

Model: `.inkdiag_work/sugarcoat/model/sugarmodel.py`. It is veneer_ink_diag's tonemodel.py
(which mirrors the RTL step for step) plus Sugarcoat's class map (`f_cls`), Adaptive split,
and the class-tap variants. Each table compares the same picture, 1080p, twice with
independent Gaussian noise on Y, U and V.

**Class flicker**: the % of pixel pairs whose candy class differs between the two frames.

| picture | sigma (8-bit) | Variety | Map | Off (original) | On (built) | On, two-pole chroma | On / Off |
|---|---|---|---|---|---|---|---|
| bear | 1 | 2 | Chroma | 0.88 | 0.45 | 0.40 | 0.51 |
| bear | 1 | 2 | Luma | 0.14 | 0.05 | 0.05 | 0.33 |
| bear | 1 | 5 | Chroma | 1.43 | 0.58 | 0.53 | 0.41 |
| bear | 1 | 5 | Luma | 0.84 | 0.22 | 0.22 | 0.26 |
| bear | 1 | 8 | Chroma | 3.49 | 1.57 | 1.43 | 0.45 |
| bear | 1 | 8 | Luma | 1.84 | 0.44 | 0.44 | 0.24 |
| bear | 3 | 2 | Chroma | 2.12 | 0.98 | 0.84 | 0.46 |
| bear | 3 | 2 | Luma | 0.37 | 0.12 | 0.12 | 0.33 |
| bear | 3 | 5 | Chroma | 3.44 | 1.34 | 1.19 | 0.39 |
| bear | 3 | 5 | Luma | 2.14 | 0.60 | 0.60 | 0.28 |
| bear | 3 | 8 | Chroma | 7.89 | 3.40 | 3.12 | 0.43 |
| bear | 3 | 8 | Luma | 4.53 | 1.19 | 1.19 | 0.26 |
| selfie | 1 | 2 | Chroma | 0.32 | 0.15 | 0.15 | 0.48 |
| selfie | 1 | 2 | Luma | 0.24 | 0.09 | 0.09 | 0.40 |
| selfie | 1 | 5 | Chroma | 1.11 | 0.38 | 0.37 | 0.35 |
| selfie | 1 | 5 | Luma | 1.75 | 0.70 | 0.70 | 0.40 |
| selfie | 1 | 8 | Chroma | 3.66 | 1.32 | 1.33 | 0.36 |
| selfie | 1 | 8 | Luma | 3.18 | 1.02 | 1.02 | 0.32 |
| selfie | 3 | 2 | Chroma | 0.78 | 0.39 | 0.35 | 0.50 |
| selfie | 3 | 2 | Luma | 0.64 | 0.26 | 0.26 | 0.41 |
| selfie | 3 | 5 | Chroma | 2.70 | 0.96 | 0.92 | 0.35 |
| selfie | 3 | 5 | Luma | 4.22 | 1.85 | 1.85 | 0.44 |
| selfie | 3 | 8 | Chroma | 7.96 | 3.10 | 3.07 | 0.39 |
| selfie | 3 | 8 | Luma | 7.47 | 2.68 | 2.68 | 0.36 |

Chroma-class variants (Map Chroma, same measure). h2 = veneer port; h2g = + grey-hue hold; h1g = one pole + grey hold (**built**); mixg = hue of h1 + saturation of h2; swg = saturation-weighted pull:

| picture | sigma | Variety | Off | h2 | h2g | h1g (built) | mixg | swg |
|---|---|---|---|---|---|---|---|---|
| bear | 1 | 2 | 0.88 | 0.41 | 0.40 | 0.45 | 0.41 | 0.55 |
| bear | 1 | 5 | 1.43 | 0.54 | 0.53 | 0.58 | 0.54 | 0.68 |
| bear | 1 | 8 | 3.49 | 1.44 | 1.43 | 1.57 | 1.54 | 1.83 |
| bear | 3 | 2 | 2.12 | 0.84 | 0.84 | 0.98 | 0.84 | 1.32 |
| bear | 3 | 5 | 3.44 | 1.20 | 1.19 | 1.34 | 1.19 | 1.66 |
| bear | 3 | 8 | 7.89 | 3.13 | 3.12 | 3.40 | 3.27 | 4.03 |
| selfie | 1 | 2 | 0.32 | 0.16 | 0.15 | 0.15 | 0.15 | 0.18 |
| selfie | 1 | 5 | 1.11 | 0.38 | 0.37 | 0.38 | 0.38 | 0.41 |
| selfie | 1 | 8 | 3.66 | 1.34 | 1.33 | 1.32 | 1.32 | 1.36 |
| selfie | 3 | 2 | 0.78 | 0.38 | 0.35 | 0.39 | 0.37 | 0.42 |
| selfie | 3 | 5 | 2.70 | 0.94 | 0.92 | 0.96 | 0.93 | 0.99 |
| selfie | 3 | 8 | 7.96 | 3.09 | 3.07 | 3.10 | 3.08 | 3.20 |

**Layer cleanliness** (sigma 1, one frame, final class map):

- *regions*: the number of 4-connected regions.
- *small*: the share of pixels in regions under 64 px.
- *fringe*: the share of pixels in a band at most 24 px across (or 24 lines tall) whose class
  differs from both of the regions it separates.

| picture | Variety | Map | path | regions | small < 64 px | third-class fringe |
|---|---|---|---|---|---|---|
| bear | 5 | Chroma | Off (original) | 2323 | 1.45 % | 13.33 % |
| bear | 5 | Chroma | On, two-pole chroma | 623 | 0.24 % | 7.19 % |
| bear | 5 | Chroma | On (built) | 699 | 0.30 % | 7.43 % |
| bear | 5 | Chroma | On, mixg | 623 | 0.25 % | 7.19 % |
| bear | 5 | Chroma | On, swg | 767 | 0.40 % | 7.56 % |
| bear | 5 | Luma | Off (original) | 1714 | 1.27 % | 14.24 % |
| bear | 5 | Luma | On | 284 | 0.14 % | 7.77 % |
| bear | 8 | Chroma | Off (original) | 5528 | 3.62 % | 27.36 % |
| bear | 8 | Chroma | On, two-pole chroma | 1080 | 0.47 % | 15.68 % |
| bear | 8 | Chroma | On (built) | 1231 | 0.51 % | 16.47 % |
| bear | 8 | Chroma | On, mixg | 1095 | 0.46 % | 15.89 % |
| bear | 8 | Chroma | On, swg | 1410 | 0.75 % | 17.29 % |
| bear | 8 | Luma | Off (original) | 5238 | 3.49 % | 35.62 % |
| bear | 8 | Luma | On | 466 | 0.21 % | 20.66 % |
| selfie | 5 | Chroma | Off (original) | 7159 | 4.76 % | 31.06 % |
| selfie | 5 | Chroma | On, two-pole chroma | 2703 | 1.51 % | 22.12 % |
| selfie | 5 | Chroma | On (built) | 2749 | 1.55 % | 22.27 % |
| selfie | 5 | Chroma | On, mixg | 2707 | 1.51 % | 22.13 % |
| selfie | 5 | Chroma | On, swg | 2740 | 1.54 % | 22.23 % |
| selfie | 5 | Luma | Off (original) | 8433 | 5.81 % | 38.32 % |
| selfie | 5 | Luma | On | 3035 | 1.80 % | 29.82 % |
| selfie | 8 | Chroma | Off (original) | 12369 | 8.89 % | 39.55 % |
| selfie | 8 | Chroma | On, two-pole chroma | 7049 | 4.22 % | 34.67 % |
| selfie | 8 | Chroma | On (built) | 7177 | 4.28 % | 34.62 % |
| selfie | 8 | Chroma | On, mixg | 7107 | 4.26 % | 34.57 % |
| selfie | 8 | Chroma | On, swg | 7228 | 4.37 % | 34.45 % |
| selfie | 8 | Luma | Off (original) | 14422 | 10.52 % | 50.99 % |
| selfie | 8 | Luma | On | 7795 | 4.75 % | 44.59 % |

### The two leftovers from veneer_ink_diag

- **Grey-region hue (kept).** When the saturation class is grey, the hue sector is forced to
  0. In Sugarcoat this matters less than in VENEER, because `f_cls` already ignores the hue of
  a grey region (it gets its luma candy).
  - **Effect.** Grey samples now agree on one chroma symbol in the 5-sample and 5-row mode
    filters, so a coloured speck inside a grey region loses the vote instead of tying.
  - **Measured.** Class flicker drops only 0.01–0.03 points; no region is lost.
  - **Map Chroma.** Grey regions are as before; specks at grey / colour borders are a little
    rarer.
  - **Map Luma.** No effect: the chroma class is not used.
  - **Cost.** It is free (3 LUTs), so it stays.
- **Third-class fringe (left as is).** Measured two ways:
  - As a band of a third *hue* class where two saturated colours meet: 0 % of the picture on
    the bear (Variety 5 and 8) and on the selfie at Variety 5. On the selfie at Variety 8 it
    is 0.73 % Off and 0.77 % On. Sugarcoat's 2 / 4 / 8 hue groups merge the in-between
    sectors.
  - As any thin band of a third class (luma levels included): 13.3 % Off → 7.4 % On (bear,
    Variety 5, Chroma), so the filter lowers it overall.
  - Two cheap remedies were tried in the model: the hue class of the first pole with the
    saturation of the second, and a saturation-weighted pull (the class of whichever of the
    cell stream and the first pole is more saturated). Neither helps: they are equal or worse
    on flicker, regions and fringe (variant table above). Nothing was added.

### Stills (left = original, right = diag; candy rendered by Sugarcoat's own model.py)

These are in `.inkdiag_work/sugarcoat/stills/` (`*_half.png` = half size), bear and selfie:

| File | Theme | Map | Variety | Lines |
|---|---|---|---|---|
| `0_CandyShop_Chroma_V5_Lines` | Candy Shop | Chroma | 5 (defaults) | On |
| `1_CandyShop_Luma_V5_Lines` | Candy Shop | Luma | 5 | On |
| `2_CandyShop_Chroma_V2_Lines` | Candy Shop | Chroma | 2 | On |
| `3_CandyShop_Chroma_V8_NoLines` | Candy Shop | Chroma | 8 | Off |
| `4_Bakery_Luma_V8_NoLines` | Bakery | Luma | 8 | Off |
| `5_Bakery_Chroma_V2_NoLines` | Bakery | Chroma | 2 | Off |

## RTL check

Checks run:

- GHDL elaboration of the diag: clean.
- Two image sims at the hardware raster (bear, 1080p29.97, decimation 1; 758 s each). They used
  SIM-ONLY copies whose output shows the cleaned label instead of the candy (`sim/mkdbg.py`).
  The diag as built was one; the same source with `C_TONE := '0'` (the original path) was the
  other.

Results:

- **RTL against the integer model.** The luma bin and the chroma class each agree **100.00 %**
  with the integer model, on both paths. All four comparisons sit at the same constant 1-px
  pipeline offset.
- **What that proves.** The tone filter, its one-pole chroma tap and the alignment are
  implemented exactly as modelled.
- **Luma placement.** The diag's luma bins sit best at shift (0, 0) on the original's; 93 % of
  them agree.
- **Chroma placement.** The chroma-class borders sit about 2 lines lower than the original's.
  The original's 2x2 chroma box reads the two newest rows, about 1.5 lines above its luma. The
  filter feeds luma and chroma from the same cell filter, so both now land together.

Details: `.inkdiag_work/sugarcoat/sim/RESULTS.txt`, `sim/rtl_off_on_half.png`.

## Build

`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=1500 ./build_programs.sh ron sugarcoat_diag`
(router1, as the original). vmprog: `out/rev_b/ron/sugarcoat_diag.vmprog`.

| Config | Seed | Fmax (MHz, post-route) | Target | LC | Block RAM |
|---|---|---|---|---|---|
| HD Analog | 1 | 90.88 | 74.25 | 7,214 / 7,680 (94 %) | 17 / 32 |
| HD HDMI | 1 | 90.93 | 74.25 | 7,209 (94 %) | 17 |
| HD Dual | 1 | 85.26 | 74.25 | 7,229 (94 %) | 17 |
| SD Analog | 1 | 88.18 | 27 | 7,203 (94 %) | 17 |
| SD HDMI | 1 | 93.07 | 27 | 7,218 (94 %) | 17 |
| SD Dual | 1 | 90.42 | 27 | 7,215 (94 %) | 17 |

All six bitstreams unpack. The original: 7,052–7,080 LC, 24 block RAMs, 83–87 MHz. The diag
uses 7 fewer block RAMs (the 4 raw luma rows, the chroma row and the delay ring go; the cell
store adds 2), and timing is a little better.

Standalone yosys (program only): 4,045 LUT4 (original 3,885), 1,126 carry, 17 block RAMs, `emulate_transparency` 0 (the new
RAM has `no_rw_check`; it never reads the cell it writes).

## Files

- `sugarcoat_diag.vhd` and `sugarcoat_diag.toml` are the only build inputs. Sugarcoat has no
  build hook; `tables.py` / `model.py` only restamp or preview the ROMs.
- Work: `.inkdiag_work/sugarcoat/`:
  - `model/`: sugarmodel.py, flicker.py, tables.py, fringe_hue.py, stills.py, and the tables
    as .md / .json.
  - `ys/` and `fit/`: the fit measurements.
  - `variants/opt_a_full_port_with_switch.vhd`: the option a source, which does not fit.
  - `sim/`: the debug sim copies and simcheck.py.
