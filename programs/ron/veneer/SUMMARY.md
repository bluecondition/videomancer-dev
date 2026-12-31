# VENEER / VENEER INK — summary

## v1.2.0, 2026-12-31 (Veneer only): the tone filter in front of the level split

Ron: "Always on, as in Sugarcoat. No switch." Veneer Ink is not touched: it keeps the 3x3 blur (`C_HAS_TONE` is false
there, and its VHDL was not stamped again).

- **What** (`g_tone`, `p_h`; DESIGN.md sections 2 and 5): Applique's Tone Filter ahead of the level split and the colour class.
  Detail that differs from the filter by 12 codes or more in the 3x3 blur is added back, so eyes, mouths and rails stay.
- **Grain** (grainy clip, change per frame, 1.1.0 -> 1.2.0): 720p60 power-up 6.7 -> 3.1, Stone Source 6.2 -> 2.7, eight Levels
  10.9 -> 4.5; 1080p30 (the flowing texture counts in the first and last) 12.3 -> 9.2, 5.8 -> 2.4, 13.4 -> 8.8. On a frozen
  picture both versions stand still.
- **Levels**: the placement of v1.1.0 did not need a change. Plain mattes of four clips at 5 and 8 Levels, Adaptive: every
  level is there with the same share as before (faces, 8 Levels: 10 to 12 % each). A face on black: 76 / 6 / 6 / 6 / 6 % at 5 Levels
  in both versions, at 8 Levels one more level on the face than before.
- **Size and timing** (LZX's current core): 6,861 cells, 23 RAM on HD Analog, 92.58 MHz on seed 16 and on seed 1. Latency 84 / 84.
- Build (stock LZX flow on core 1.0.3, seed 16, 8 of 8): MHz HD Analog 92.58, SD Analog 90.69, HD HDMI 86.84, SD HDMI 83.72, HD Dual 92.50, SD Dual 81.98, HD Standalone 93.04, SD Standalone 87.97; HD HDMI HSYNC -0.21 ns.

## v1.1.0, 2026-12-31 (both builds): the approved changes of the published-set review

One source as before; `variants.py` now stamps the VHDL only (the TOMLs had moved on by hand).

Both builds
- **Dark scenes** (`p_hist`, `p_seq`): Sugarcoat's Adaptive placement. 256 bins, one luma code counts for at most 1/32 of the
  frame, counting pass then placing pass, bins saturate, histogram cleared on every frame, a positive step moves at least one code.
  Subject (23 % of the picture) on black, 720p, share of the picture per level: Levels 5 was 74 / 0 / 0 / 6 / 20 %, now
  74 / 6 / 7 / 7 / 7 %; Levels 4 was 74 / 0 / 1 / 25, now 74 / 9 / 9 / 9. Ordinary footage: the same shares as before.
- **Black strip at the top** gone: on the first line the newest row stands in for every row above it (flag `tl`), instead of six
  black lines. Lines 0 to 4 show row 0 to begin with, then the picture runs four lines late as it always did.
- **Picture and syncs line up**: the syncs left 82 clocks after the input, the picture 84 (the number in the TOML). So the two
  left columns showed the end of the line before and the two right ones were lost. `C_RING_RD` 79 -> 81; `lat.sh` now 84 / 84.
  The colour class also rests on the last quarter sample past the end of the line (`hv_c(1)` at `cvs_u`).
  The published Applique and Sugarcoat share this front end and measure the same 82 against 84.
- **Stepped knobs at the bottom** (K1, K4, K6): the label index counts only until the knob has sent a position (`k1_live` ..);
  Veneer Ink's defaults are all the first choice, so it has no index decode.

Veneer
- **K6 Relief** doubled: Soft = the old Embossed, Embossed = the old Deep, Deep = four times, limited to +-127 (`c_relief`, T6).
  Default Soft and the presets one step down, so they look as before; Tide Drift and Hide stay on Soft and are a touch stronger.
- **Same speed**: Drift counts eighths of a pixel (`c_drift`, `ndr`): 4 / 5 / 8 / 10 per field at 60 / 50 / 30 / 24-25 fields.
  1080p30 is as it was; 720p60 and SD now move at that speed.

Veneer Ink
- **K3 Sketch**: new broad blur (see DESIGN.md section 4) in place of the 5x5; 2 RAM for it, 2 saved (fourth luma row).
  A quarter turn has about the ink the full knob had. S10 Both: light side at twice the threshold.
- **S10 Both** also draws the contour 2 x 2, so the switch shows at power-up.
- **K1 in Source** picks the ink colour (`g_ink`): lines, dark ground, drawing on blank paper. Stone is black / white as before.
- **Outer columns**: the last [1 2 1] no longer mixes the first and last pixel with what lies outside (p_out, `vo1` .. `vg1`).
- **Presets**: Patchwork, Two Tone and Chalk replace Flat Mattes, Sketch and Contour Bold.
- Has no motion of its own, so nothing to do for the speed.

The Tone Filter came with Veneer v1.2.0.

HD Analog, stock flow: Veneer 6,316 cells, 23 RAM, 87.37 MHz on its seed 16 (88.60 on seed 1); Veneer Ink 5,686 cells, 27 RAM,
86.53 / 86.63 / 86.63 MHz on seeds 1 / 2 / 3 (no seed set).

Build (stock LZX flow on core 1.0.3, seed 16, 8 of 8): MHz HD Analog 87.37, SD Analog 83.57, HD HDMI 85.78, SD HDMI 88.38, HD Dual 88.65, SD Dual 92.11, HD Standalone 86.16, SD Standalone 87.80; HD HDMI HSYNC +0.67 ns.

## v0.1.0, 2026-11-14

The finished-program follow-up to the FLATLINE lab, built from the preview cards Ron picked
on 2026-11-13 (mattes only; XDoG with few strokes; Canny at 50% and at high gain; adaptive
thresholds) and his brief: an ink mode with the edge options, and a texture mode that replaces
the flat colours with sets of generative organic textures.

**Status: both builds timing-closed and packed (2026-11-14), not flashed.**
Design, costs and deviations: [DESIGN.md](DESIGN.md). Control cards: [CONTROLS.md](CONTROLS.md).

## The two builds

| | **Veneer** `veneer.vmprog` | **Veneer Ink** `veneer_ink.vmprog` |
|---|---|---|
| Fill | S7: Ink (region colour, optional wash) / Texture (eight sets) | flat ink |
| Lines | none | Outline (K6), Sketch (K3), Contour (K5): independent layers |
| Shared | K1 set / palette, K2 Hue, K4 Colour mode, S8 Fixed / Adaptive, P12 Levels 2..8 | |

One source (`veneer.vhd`); `variants.py` stamps `programs/ron/veneer_ink/`; `tables.py` holds the recipes, sets, palettes and the random table. They are two
bitstreams because the matte pipeline is ~62% of the HX4K, the texture machinery ~32% and the
fine-line layers ~17% (measured table in DESIGN.md section 1).

## Build record (dev flow, router2 default, judge the LAST post-route Fmax)

Configs in order HD Analog / SD Analog / HD HDMI / SD HDMI / HD Dual / SD Dual; seeds other
than 1 noted (reuse them for a repack). SD configs are judged against the 27 MHz SD clock.

| Build | LC | EBR | HD Analog | SD Analog | HD HDMI | SD HDMI | HD Dual | SD Dual |
|---|---|---|---|---|---|---|---|---|
| veneer | 6513-6552 (85%) | 23 | 81.85 | 81.59 s2 | 79.70 s3 | 75.95 | 76.89 s3 | 77.78 s3 |
| veneer_ink | 5997-6011 (78%) | 27 | 80.84 | 78.65 | 81.61 | 78.95 s2 | 78.43 s4 | 80.17 |

All six bitstreams of each build unpack. router2 stalled on about half the first seeds (the
machine was also running the render matrix); the builder's timeout and retry handled it. Every
HD config has at least 2.6 MHz of margin.

## Previews

https://claude.ai/artifact/H7w4NKEpu8z3JHUm1wfTWv — GHDL renders of both builds (76 cards at
960x540, six at full 1080p) on a photo, a portrait, synth gradients and a test card, in hardware
colour order. Tooling: `~/veneer_work/previews/run_previews.py` (matrix, sim copies with
`C_SIM_FAST`), `gen_page.py`; page files in `.veneer_work/previews/`.

`model.py` renders the fill from an integer model at 1080p in about half a minute (approximate
mattes, exact texture math): `python3 model.py IMAGE OUT.png --set 4 --colour 2`.

## What to look at first on hardware

1. **Veneer**, preset Timber: regions filled with wood grain and burl rings, embossed; S7 to Ink
   gives the flat mattes with a black ground. K1 through the eight sets. K5 up: the textures
   should flow smoothly with no tearing at the left edge.
2. **Region edges on live video.** The temporal vote is compiled out and the hysteresis band is
   one code (DESIGN.md section 5): if region edges boil on a noisy source, that is the constant
   to raise (`C_HYST`), at the price of flat-bottomed shapes on smooth gradients.
3. **Veneer Ink**, preset Contour, then Sketch, Outline, All Lines; S11 Paper for the line
   drawing.
4. **HD HDMI bars.** Both builds carry the [1 2 1] + luma conditioning; the texture chroma ramp
   follows a smoothed copy of the texture so chroma never swings at pixel rate. If bars show on
   fast Drift, widen the chroma filter first (CLAUDE.md).
5. SD / 720p: mattes and textures are larger relative to the screen (DESIGN.md section 6).

## Sim notes

- The image tester is plain BT.601 both ways; hardware order = pre-swap the stimulus Cb/Cr and
  post-swap the render (`~/veneer_work/uvswap.py`).
- Always `--set` the stepped knobs and P12 to zone centres (K1: 64 + 128 i; K4, K6: 128 + 256 i;
  P12 for L levels: 73, 219, 365, 512, 658, 804, 950).
- The texture line start needs about 50 clocks of blanking; the tester's fixed 64-clock hblank
  is enough at every decimation.
- A portrait and one full-resolution render are part of the check: the blocky temporal-vote
  artifact only showed there.
