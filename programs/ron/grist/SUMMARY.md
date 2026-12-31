# GRIST — film grain to mezzotint

Status: **v0.3.0 FINAL except presets** (signed off 2026-10-03). Flashed on
hardware. Defaults captured from the device (Soft on).
Processing program. Morsel's dough-grain hash promoted to a whole instrument:
three hash octaves + pores feed one comparator,
`out = clamp(512 + (Y - thr + N) * gain)`, and P12 DEVELOP rides the gain
from transparent additive grain (1x) to a hard mezzotint (~72x).

## v1.1.0, 2026-12-31 — approved changes from the published-set review

- **K1 Fine, K2 Coarse over their whole travel** (sequencer states 75..25). The divider that
  renormalised the grain is gone: peak grain X = K1 x Xmax, Xmax = 440 - 340 (1 - develop)^2 (~100 at
  0 %, 440 at 100 %), coarse gain = X K2 / 12, fine gain = X (1 - K2) / 4, on the serial multiplier.
  Both gains carry extra bits (gfe x 2, gce x 4), the pixel path only shifts them out. K1 / K2 have the
  same +-1 of 255 hold as Develop had. Default Fine 204 -> 512, bit-identical picture (S7 off, d = 0.00).
  At Develop 0 the default grain is stronger than before (peak 50 instead of 12), at 100 % weaker
  (220 instead of 380): Fine up gives the full spray back.
- **K3 Block sizes the whole grain**: fine cells of 1/1/2/4 px (`s_gsh`), so Soft's specks are
  4/4/8/16 px. Between cells the field moves smoothly: the first hash row fades into a fifth one
  (`c4_g`), and across a running sum (`c8_a`: column in minus the column four cells back) replaces the
  delay taps; it is loaded anew in every blanking. Pits and the 4 px mottle grow along. Names 8 / 16 /
  32 / 64 px; the loaded label index counts until the knob first moves (`s_k3_live`).
- **S10 Etch = four inks.** Before the gain the range is split at 256 / 512 / 768 (N14: `c14_k` the
  step, `c14_d` the distance from its middle), after it the value lands between that step's two inks
  (`c16_lo/of/hi`: 0, 292, 584, 876). Gain at least 4x with Etch on. The old plates after the clamp
  are gone. In colour only the darkest step drains its chroma.
- **Presets**: all with Soft on; Mezzotint, Concrete, Etched Print keep their old grain amounts at the
  new knob positions; Corroded has fewer pits and more light (it was nearly black with Soft); Film
  Stock (light film grain) and Star Dust (sparse sparks over a dark print) are new looks; Negative
  Plate is new; Init first.
- **Same speed in every format** (1080p30 is the reference): the Animate clock `s_ga` counts eighths,
  a new grain every 16 = 15 times a second; under interlace only on every second field, so both
  fields of a frame match.
- Numbers: 5658 cells (5066 before), no block RAM, HD Analog 85.6 / 85.2 / 86.3 MHz (seeds 1 / 2 / 61),
  latency 20 in every mode. Against v1.0.2 in the fast model: power-up bit-identical at 1080p30 with
  Animate on, at 720p and 480i with Animate off; 14 fields of the old one at 720p60 equal 28 of the new
  one bit for bit. The TOML seed 61 was picked for the old netlist's HD HDMI HSYNC timing.
- Build (stock LZX flow on core 1.0.3, seed 61, 8 of 8): MHz HD Analog 86.29, SD Analog 87.94, HD HDMI 96.29, SD HDMI 88.90, HD Dual 81.47, SD Dual 81.10, HD Standalone 90.67, SD Standalone 87.94; HD HDMI HSYNC -0.86 ns.

## v0.3.2 — resolution scaling (2026-10-17)

- The K3 block octave (8..64) is structure, so it now hashes **virtual
  1080-line coordinates** stepped from the timing ID (`registers_in(8)`):
  x 1.0/1.5/2.0 per pixel (1080p/720p/SD, SD = a 1440-wide 4:3 window), y
  1080/active-lines per field line (interlace included). Blocks keep their
  size relative to the screen height and stay square at SD (they were 2x
  wide and ~4x tall there). 1080p is bit-identical.
- The per-pixel tooth, the 4 px mottle, the Soft 4x4 box and the pores are
  film grain (pixel texture) and stay at pixel scale.
- Interlace now comes from the timing ID (480i/576i/1080i). The hardware ties
  field_n high, so the old field_n-toggle detector never fired and the 4 px
  mottle printed 2:1 tall at SD/1080i. Animate still reseeds every second
  field (now on the field toggle alone).
- Build (router2, all seed 1): HD Analog 81.8 / HD HDMI 85.0 / HD Dual
  85.7 MHz; SD 82.4 / 73.0 / 85.3 MHz; 5364–5379 LC (70%), 0 EBR.

## Build (v0.3.0, router2, all seed 1)

| config | Fmax | LC |
|---|---|---|
| HD Analog | 82.7 MHz | 5324 (69%) |
| HD HDMI | 83.4 MHz | 5325 |
| HD Dual | 85.1 MHz | 5329 |
| SD Analog / HDMI / Dual | 74.9 / 81.0 / 81.3 MHz | ~5330 |

0 EBR. v0.2.0 was 3735 LC (HD 77–83 MHz); v0.1.0 3120 LC (HD Analog 76.2,
HD Dual seed 3 only).

## Controls

K1 Fine / K2 Coarse (grain amounts; at the climax, the octave MIX: fine spray
vs clumped aquatint), K3 Block 8/16/32/64 px, K4 Response (mid-tone weighting),
K5 Pits (bipolar: left dark pits, centre none, right bright sparkle), K6
Exposure, P12 Develop; S7 Animate, S8 Soft, S9 Mono, S10 Etch, S11 Invert.

## v0.3.0 — S8 Soft (2026-10-01)

The pixel grain had two problems: it is one pixel wide, and morsel's
xor-rotate-add hash has strong structure. The fine nibble's spectrum peaks
at the vertical Nyquist (row alternation), 254× the mean, against ~12× for
white noise, which reads as a woven checker. Two- and three-round variants
of the same family were still 65–155×.
- **S8 Soft** box-filters the fine and 4 px octaves over 4×4 px. Four hash
  rows (frame rows y..y+3) give the column sums and horizontal delay taps
  give the 4-tap sum. There is no line buffer, so the field stays coherent
  under interlace. The 4-tap box has a zero at Nyquist, which nulls the
  row-alternation peak. The sum is re-centred (>>2) to the pixel nibble's
  std and clamped to −8..7, so the climax renormalisation is unchanged.
- The K3 block octave is bilinearly interpolated from 4 corner hashes, with
  ×1.5 to restore the spread that interpolation loses.
- Pits come from a third box-filtered field (pore nibble), thresholded at
  normal quantiles, so they print as blobs.
- Sparkle moved off S8: K5 is bipolar, and `|K5−512|>>5` is a bit-slice.
- The latency is 20 in both S8 positions; pixel-mode values ride a delay line.
- Presets: K5 remapped to keep their pit density and polarity; all have
  Soft off.
- Prototype (Python, climax threshold over a ramp): soft box4 prints organic
  ink-spatter blobs; binomial [1 3 3 1] gave smaller, pixel-ier blobs.

## v0.2.0 changes (finalization review)

- **Mezzotint climax fixed.** For stipple density to track the picture, the
  dither must span the whole luma range. v0.1 spanned ±92 at defaults (±240
  with K1/K2 max) against ±448 of luma, so full Develop was a hard two-tone
  posterize with a thin grainy contour. Now a vblank serial divider computes
  `A_full = 7040 / span` and Develop ramps `A_eff = 16 → A_full`. The octave
  gains are renormalised per frame (`gf' = gf·A_eff/16`), so the pixel path
  still uses small 5×8 multiplies. Climax span is ±416–436 at any K1/K2
  setting (sweep-tested at RTL widths). Pore push ramps 144 → 576 so pits
  survive the wider dither.
- **Colour climax.** Over the upper half of Develop, dark dots drain chroma
  (>>1, >>2, >>3, then 0) and the white ceiling drops from 940 to 813, so
  colour mode becomes coloured stipple on black rather than tinted mud.
  Below 50% Develop, colour is untouched.
- **Hardware contracts.** Blanking gate (64/512/512 on the latency-aligned
  avid). Luma clamped to 64..940 (v0.1 output 0..1023). Invert is now
  `940 − (y − 64)`, and Etch is 7 plates inside the legal range.
- **Vsync serration.** A saw-active guard on the field counter and interlace
  detector; v0.1's detector flipped `s_ilace` off on the second serration edge.
- **1024-px hash repeat.** `f_pack` sees only x(9:0)/y(9:0), so on 1080p the
  fine octave and pores repeated exactly at x+1024 and y+1024. A per-region
  constant (from x(11:10), y(10)) is now ADDED to the pack; an XOR would only
  xor-translate the texture, because the pack is GF(2)-linear. Max
  cross-correlation between regions is 0.012 (was 1.000). Region 0 keeps
  morsel's exact texture.
- **Animate** reseeds every second field/frame (~30/25 Hz, film-like rather
  than 60 Hz snow); under interlace it reseeds on one field, so both fields
  share a texture.
- S8 Sparkle got a 1/16 pore floor (superseded in v0.3: Sparkle moved to
  the right half of a bipolar K5).
- Gain normalisation top branch fixed (`m = g10(10:5)`, was 63 → 2016).
- Latency 10 → 12, the same in every mode.

## Still to do

- Retune presets after HW eyes. Develop now also widens the grain, so the
  low-Develop presets (Film Stock 180, Star Dust 250) carry ~1.6–1.9× more
  grain than in v0.1. Capture retuned looks straight from the device with
  `./capture_preset.sh --preset N --name "Name"` (`--dry-run` first), then
  rebuild.

## Exploration history (2026-08-01)

`explore_grain.py` isolates morsel's hash bit-exactly and pushes each axis to
an extreme (`ext_*.png`, synthetic ramp+disc). The standout was **g, the
binary mezzotint** (luma vs dithered threshold, threshold span ±384). Other
looks: d corroded pores, e sparkle, f 4-octave concrete, h film response,
i carve-posterize. Weak: b amplitude-max (generic noise), c 64-px blocks
(turns into a mosaic).

## v0.3.3: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`512 - c` as `c - 512`); the simulator
is right, so sims always showed the intended picture. Two sites, both S11 Invert in stage N19:
- grist.vhd line 916 (U): `vc := 512 - resize(c18_cu, 12)` -> `vc := to_signed(512, 12) - resize(c18_cu, 12)`;
- grist.vhd line 924 (V): `vc := 512 - resize(c18_cv, 12)` -> `vc := to_signed(512, 12) - resize(c18_cv, 12)`.
On hardware v0.3.2 computed c - 512, whose 10-bit slice is 512 + c: Invert On left the chroma untouched, so it
gave a luma-only negative that kept the original hues (blue sky went dark blue). v0.3.3 gives the full video
negative that was designed: luma 940 - y AND the complementary hue (blue sky goes orange). With Mono on there is
no difference. No default / preset remaps (a switch site; no knob ran reversed). Nothing left as-is.
The community copy ~/videomancer-community/programs/czartroniks/grist/grist.vhd (v0.3.2, and so presumably the
LZX-merged pack) carries the same lines 916 / 924 and was NOT edited. Backups (v0.3.2 vhd / toml / vmprog):
.heirloom_work/rb_grist/.

Build (2026-11-21, `build_programs.sh ron grist` via the shared queue, router2 default): HD Analog 83.15 (s1),
SD Analog 85.57 (s1), **HD HDMI 82.30 (seed 2: seed 1 stalled router2 under heavy machine load)**, SD HDMI
86.41 (s1), HD Dual 81.33 (s1), SD Dual 82.84 (s1) MHz; 5408-5419 LC (70 %), 0 EBR; all six pass iceunpack.

HD HDMI skew: the builder's HD HDMI router2 s2 was +0.47 / <= +0.17 (outside the window, positive data).
Screened HD HDMI router1 + router2 s1-60 (117 routed, 115 timing-clean): one seed in the window. Installed
**HD HDMI router2 s5 (+1.40 / <= -0.80, 82.93 MHz)**. Spare (no second seed in the window): router2 s56
(+0.92 / <= -1.05, 76.73 MHz, HSYNC 0.08 ns under the window),
.heirloom_work/rb_grist/skew/grist_v033_spare_hd_hdmi_router2_s56.vmprog. HD Analog router2 s1 (-1.68 /
<= -1.59) and HD Dual router2 s1 (-2.12 / <= -0.85) kept. Shipped vmprog: out/rev_b/ron/grist.vmprog (v0.3.3).
