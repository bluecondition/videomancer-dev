# APPLIQUE (flat mattes cut from geometric patterned cloth)

**STATUS: v0.2.0 built 2026-12-04. Its logic ran on hardware as `applique_diag` the same day and
Ron approved it ("does seem to flicker a lot less, particularly with tone filter on ... replace
applique with applique_diag"); the v0.2.0 build itself (same logic, Applique's name and id) has
not been flashed yet.** Design notes: [DESIGN.md](DESIGN.md). Controls: [CONTROLS.md](CONTROLS.md).
v0.1.1's vmprog is kept as `out/rev_b/ron/applique_v0.1.1.vmprog` (source in git before this change).

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **Adaptive on dark scenes** (p_hist, p_seq: Sugarcoat's placement): 256 bins (was 64), one luma code counts for at most 1/32 of the frame, two passes in vertical blanking,
  bins that saturate (they wrapped when one tone filled half of a 1080p picture), a threshold always moves at least one code, and the histogram is cleared on every frame, so a new
  P12 level or a flip from Fixed no longer starts from a double count. Clip with 66 % of the picture near black, share of each level in percent (`model.py`): 5 levels
  66 / 0 / 0 / 15 / 19 before, 66 / 9 / 8 / 8 / 8 now; at 8 levels four were empty, now each has at least 4.6. The same in the simulated logic at 720p and 1080p, and with Tone Filter
  Off. On a noisy camera clip fewer pixels change from frame to frame than before (mean change 39 against 64 at the defaults, 76 against 101 at 8 levels).
- **Scale zooms about the middle of the screen** (p_geo `gz`, `x0`; p_ctl: signed steps), as in Sugarcoat v2.2.0: in vertical blanking the accumulators walk back from 0 in steps of
  one virtual pixel (960, SD 720, and 540 of them). At every Scale the cloth sits differently on the picture.
- **Every cloth slides its own way** (T1b in p_fill, `drift`; recipe bits 15..13, `slide` in `tables.py`): K6 is one distance; each recipe adds it, subtracts it or leaves it out along
  its own axes a and b, in quarter positions. Stripes always travel across themselves, neighbouring levels go opposite ways. With K6 at 0 nothing changes. Two clocks more in the
  generator (T1b, and T4b to keep the H stages on even clocks); the colours are read one H stage later (`slot33`, `wc35`).
- **Same speed in every format** (`c_dn`): the distance grows by 4 / 5 / 8 / 10 eighths of the 1080p30 step at 60 / 50 / 30 / 24-25 fields. Measured with K6 at 512
  over 2/15 s: 7 pixels at 720p60 (7.1 worked out), 10 to 11 at 1080p30 (10.7 worked out), the same distance on the screen. 720p60 ran twice as fast as 1080p30 before.
- **No black strip along the top** (`C_TOPG` gone; `s_top4`, `s_top2`): the first four lines feed their own newest row into the vertical clean-up (and, Tone Filter Off, into the luma
  window) instead of the bottom of the field before; the first two get no relief.
- **Picture edges** (p_out `ov1` .. `ovg`; `C_RING_RD` 81; the valid chain skips stage 16): the first and last pixel are their own neighbours in the output's [1 2 1]. And the syncs left
  2 clocks before the picture (82 against 84), so every line began with two columns of a wrong cloth from the blanking and lost its last two. Both now take the declared 84.
- **K1 and K4 at the bottom** (p_ctl): K1 lost its label-index decode (the default is the first set anyway); K4 (default Palette) uses it only until the knob has sent a value of 4 or more
  (`c_live4`), then 0 .. 3 is Source.
- Build (stock LZX flow on core 1.0.3, seed 15, 8 of 8): MHz HD Analog 86.24, SD Analog 88.65, HD HDMI 81.80, SD HDMI 81.10, HD Dual 85.83, SD Dual 82.72, HD Standalone 88.18, SD Standalone 87.48; HD HDMI HSYNC +0.32 ns.

**Checks.** Latency 84 clocks, picture and both syncs, as declared. 7,104 cells and 23 block RAMs on HD Analog (v1.0.0: 6,855). HD Analog 86.24 MHz on seed 15 (the TOML's) and on
seed 1. With the new centre switched off and Thresholds on Fixed, Quilt, Weave and Tile are identical to v1.0.0 from line 8 down (after the two cured pixels), Patchwork with Tone
Filter Off to 44 pixels in lines 8 to 10. The screen centre stays on the same pattern point from K5 0 to 1023 at 720p60 and 480i. Known and unchanged: a 45 degree stripe edge now and
then shows a one-pixel saw tooth along one stripe; v1.0.0 has it too.

## v0.2.0 (2026-12-04): Tone Filter on S11

The matte quantiser used to read video smoothed over about 6 x 3 pixels, so camera noise moved
region borders and flipped hue classes every field, and every flip swaps a whole piece of cloth.
With S11 Tone Filter On (the default) it reads a much heavier low-pass (TECHNIQUES.md
"Filter-then-quantise camera tones", from patchbay/kikuchi):

- Y, U and V summed over 8-px cells from the newest row; each cell eased down the screen by a
  one-pole (1/4 a line, 1/2 on interlaced timings; plain load on the field's first line); two
  one-poles across (1/4 per half-res step). State: one 256 x 32 block RAM (Y 12-bit, U / V 10-bit).
- The chroma class reads the filtered U / V; **grey regions keep hue sector 0**, so a grey region
  never swaps cloth because noise moved its hue. In Tint every grey region gets one tint; in
  Patchwork a grey region's slot is its luma level.
- The quantiser's 1-code left-neighbour hysteresis is off in On.
- Off = the v0.1.1 picture bit for bit. Latency 84 clocks in both positions.
- S11 was Angle (Straight / Bias): patterns are now always Straight (the sets' own bias recipes
  still draw on the bias). The "Tile Bias" preset is renamed "Tile". Every preset has S11 On.

Integer model (white noise, two fields; a model, not a promise: on cga_diag the same kind of
model overstated the gain on Ron's source), Patchwork cloth slot, sigma 3: flicker bear 21.3 ->
2.8 %, selfie 28.8 -> 3.4 %; connected regions on the bear 14,637 -> 1,702; share of the picture
in specks under 64 px 9.6 -> 0.8 %. Known leftover: where two saturated colours meet, the blurred
chroma passes through an in-between hue class and draws a 10-20 px band of a third cloth (1.4 %
of the bear, 3.9 % of the selfie in chroma-class terms); three remedies tried in the model did
nothing. With Thresholds = Adaptive the levels re-balance between Off and On (compare in Fixed).
Tone shapes are rounded, about 16 px wide. Not simulated: SD and interlaced timings (same code
paths as veneer_ink_diag). Work files: `.inkdiag_work/applique/`; the diag copy stays in
`programs/ron/applique_diag/`.

### v0.2.0 build (2026-12-04)

`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=1500 ./build_programs.sh ron applique`: router1,
**seed 1 on all 6 configs**, no retries; 7,185-7,209 / 7,680 LC (94 %), 23 / 32 EBR; the same
figures as the applique_diag build Ron flashed (same logic):

| Config | Fmax (MHz) | Target |
|---|---|---|
| HD Analog | 88.54 | 74.25 |
| HD HDMI | 86.63 | 74.25 |
| HD Dual | 88.95 | 74.25 |
| SD Analog | 85.32 | 27 |
| SD HDMI | 85.88 | 27 |
| SD Dual | 85.94 | 27 |

At 94 % LC there is no room for further additions. If Angle is wanted back on a switch, drop
the Off path (filter always on): that frees the old smoother's quantiser input, the second
chroma-class copy and the muxes.

## v0.1.1 notes (unchanged below)

Ron's brief (2026-11-14): a variation of VENEER (whose textures all came out organic) with
the geometric textured looks QUILT has — "not necessarily the same ones, but that style".

## What it is

VENEER's matte pipeline (flat regions by luma level and chroma class), with every region cut
from a sheet of patterned cloth: 16 patterns x 4 variants (stripes, ridges, checks, plaids,
houndstooth, dots, targets, diamonds, studs, triangles, basketweave, zigzags, bricks, scales,
crosses), drawn as two tones with an embossed edge, in eight sets of eight (Quilt, Weave,
Stripe, Check, Dots, Tile, Deco, Hatch). Scale is continuous, the cloth can drift, regions can
have black seams, and one switch turns every pattern 45 degrees.

`applique.vhd` is a fork of `veneer.vhd` as of 2026-11-14 00:36; the matte code is kept line
for line so VENEER's later fixes can be ported (DESIGN.md section 1).

## Build

`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=1500 ./build_programs.sh ron applique`

v0.1.1 (2026-11-14, router1, **seed 1 on all 6 configs**), 6363–6395/7680 LC (83%),
21/32 EBR:

| Config | Fmax (MHz) | Target |
|---|---|---|
| HD Analog | 89.62 | 74.25 |
| HD HDMI | 86.42 | 74.25 |
| HD Dual | 88.65 | 74.25 |
| SD Analog | 83.57 | 27 |
| SD HDMI | 86.35 | 27 |
| SD Dual | 82.20 | 27 |

v0.1.1 = v0.1.0 with the seam footprint changed from Medium (4 px x 2 lines) to Thin (2 px x
1 line) — Ron's one change after the preview page. v0.1.0 (same flow, seed 1 everywhere):
6405–6435 LC, 22 EBR, HD Analog 86.16, HD HDMI 84.33, HD Dual 88.65; `emulate_transparency`
0 in a standalone synthesis.

router2 (the builder's default) stalled on seed 1 for HD Analog and HD Dual (6 minutes each
before the retry) and gave 75.9 MHz on HD HDMI; router1 places and routes each config in about
35 seconds. Use router1.

Standalone yosys (program + core): 3480 LUT4 + 1035 carry + 2299 FF (VENEER's texture build:
6991 in the same count; the pattern generator is smaller than the noise engine it replaces,
and the seams came in with the difference).

## Verification done

- **RTL against `model.py`**: an 8-band grey card (Fixed thresholds, 8 Levels, Palette, seams
  off) puts all eight entries of a set on screen at once. GHDL renders at 960 x 540 of the
  Quilt, Check and Tile sets (24 recipes) are **identical to the model** inside every band,
  relief included, once the model is shifted 2 pixels right and 1 line up (the first two
  pixels of a line repeat pattern position 0: a constant offset of the whole cloth). The one
  exception is benign: 3 pixels on every fourth row of one diagonal edge differ by one step
  of the colour ramp, because the RTL's chroma smoother carries its rounding residue from
  line to line and the model restarts it at 0.
- **Photos** (re-rendered for v0.1.1): 38 GHDL renders at 960 x 540 and 3 at 1920 x 1080 (bear, portrait, synth
  gradients, test card; hardware-order colours) on the APPLIQUE Previews page,
  https://claude.ai/artifact/QSqqMe6jLjRnXNiSR9XPr9 (runner and page generator in
  `.applique_work/previews/`).
- Not simulated: interlaced timings, 720p, SD (the steps for those come from the timing ID
  table in `p_ctl`; the arithmetic is in `model.steps`).

## First hardware checks

1. Default look on HD HDMI (Quilt, Palette, 5 Levels, seams, embossed). Colours should match
   the previews (red / navy pinwheels on the darkest level).
2. **Thick bright bars** on HD HDMI: this program draws crisp, high-contrast edges and Drift
   moves them. The output has the [1 2 1] conditioning on Y/U/V and chroma never switches at
   pixel rate, but if bars show (try Stripe, Depth 100%, Drift up), widen the chroma filter
   first (CLAUDE.md, wrinkle).
3. K5 Scale sweep: smooth glide, no shimmer when the knob rests, no tearing mid-frame.
4. K6 Drift: steady slide at every speed, still at 0.
5. S10 Relief Embossed against Flat: lit edges on the upper-left side of the light tone, on
   horizontal as well as vertical edges. The first 12 pixels of each line have no relief.
6. S7 Seams in Palette colour: lines only where the cloth changes.
7. Region-edge boil on live video (inherited from VENEER: temporal vote off, 1-code
   hysteresis) — it shows more here because a region that flips level swaps its whole pattern.
8. 720p / SD source: cloth the same size relative to the screen, checks square (DESIGN.md
   section 4 lists what will differ).

## Open choices (made without asking; easy to change)

- **Name** "Applique".
- **K6 is Drift and Relief is a switch** (VENEER has Relief on K6 with four strengths and a
  Light switch). Light is fixed upper-left here.
- **No Ink fill** (VENEER's S7): Depth 0 gives flat value.
- Seam width: **Thin, chosen by Ron** (2026-11-14).
- Presets are hand-written placeholders.
