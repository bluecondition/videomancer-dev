# Lagoon

Underwater look filter: incoming video is refracted through rippling water,
graded blue-green, and lit with dancing caustic highlights. Forked from
sidewinder's dual-bank line-buffer displacement engine.

## Signal path

1. **Refraction** — each pixel is read back from the previous line at a
   horizontally displaced address:
   - *Swell* (K2): per-line sine wave, up to ±255 px, computed once per line
     in the hblank step sequencer (registered multiplies).
   - *Ripple* (K1): per-pixel interference of two triangle waves at a ~1.6×
     frequency ratio, drifting in opposite directions — the netting/wobble
     of the water surface. One registered per-pixel multiply.
   - Read address starts at 1. v1.2: LEFT-edge overshoot no longer
     smears the border pixel (often black) — each line's average colour
     (first 64 active pixels, sum >> 6, latched at hsync so it matches the
     line being read back) is painted into the uncovered strip, and
     caustics/murk/tint still apply on top, so the reveal is water-toned
     haze. RIGHT edge (v1.5.0): the picture is mirrored, from 4 columns
     before its end (`s_wm`, `r6_m`). Both strips are only as wide as the
     movement (`s_ledge`, `s_marg`), so a still picture keeps every column.
   - v1.2.1: the fill zone extends to reads of source columns < C_LEDGE (6)
     and the average window starts at column 8 — capture sources carry a
     few black blanking-edge columns that showed as a black seam between
     the fill and the picture (and darkened the average).
2. **Caustics** (K6), a net of light since v1.5.0: two triangle waves with
   crossing slants; the light is drawn where they cancel, `|c1 + c2| < width`
   (K6, 0..190 of 512), slope 2, limited to +192. A sine of each wave's phase
   bends the other one by ±1/4 and ±1/8 period (two 256 x 10 tables in block
   RAM), which turns the straight lattice into the curved cells seen on a pool
   floor; the ripple folds add ±1/32 period of writhe. No dither: the lines
   have soft flanks of their own.
   - The light SWAYS WITH the swell: each line's phase is seeded +base_off×fc.
   - *Glitter* (S8): stars on the crossings of the net where wave 1 is at its
     lowest (`r5_w1 < s_gth`, `r7_abs < 24`), whatever K6 is. A quarter of the
     first ripple wave shines, its flanks shrink the stars to nothing so that
     none is cut off, and which quarter is drawn anew 15 times a second.
     White: +896 limited to 940, chroma 512 after the tint.
   - Until v1.4.4 the light was where the two waves piled up (threshold from
     K6, slanted streaks) and glitter needed the light to stand 300 over it.
3. **Murk** (S9): per-line accumulator subtracts up to 288 from Y toward
   the bottom of the screen. Step is chosen per resolution from the
   measured lines-per-field, so the gradient depth-matches SD/HD.
4. **Tint** (K5): U/V lerp toward the S7 target (Aqua or Abyss) through two
   interpolator_u instances; Y rides a matched 4-deep delay.
5. **Prism** (S11, v1.4.0): chromatic refraction — U and V read the line
   buffer at their own displaced addresses, split to either side of luma:
   U reads 2× the ripple and V none (pure shifts of the single ripple
   product, so ±1× ripple dispersion with no extra multiply), plus ±¼ of
   the swell and a fixed ±4 px split (per-line bases from the hblank
   sequencer) so the switch shows even with Ripple/Waves at 0. Each
   channel clamps to [C_LEDGE, width]; the left fill still keys off luma.
   Replaced v1.3's Bypass, which duplicated Depth = 0.
6. **Depth** (P12): how deep, not how mixed (v1.5.0). One serial multiplier in
   the vertical blank (`s_vstep` 10..12) scales ripple, waves, murk step, light
   limit, prism split and tint by P12/1024 (1023 counts as 1024, so full Depth
   is exact); the storm chop is scaled per line on the swell's multiplier, and
   the glitter threshold rises until no star is left. At 0 the picture is the
   input one line late, chroma at half width as in the line buffer.

## Controls

| Ctrl | Name | Function |
|------|------|----------|
| K1 | Ripple | fine refraction amplitude, 0–95 px |
| K2 | Waves | per-line swell amplitude, 0–255 px |
| K3 | Speed | bidirectional, centre detent = frozen, quadratic |
| K4 | Scale | spatial frequency of ripple/caustics/swell, quadratic |
| K5 | Tint | chroma pull toward the water colour |
| K6 | Caustics | width and brightness of the net of light |
| S7 | Hue | Aqua / Abyss tint target |
| S8 | Glitter | white stars on the net's crossings, at any K6 |
| S9 | Murk | depth-gradient darkening |
| S10 | Sea | Calm / Storm (swell 3rd harmonic, 1.5× amp, 2× rate) |
| S11 | Prism | chromatic refraction: U/V split around luma |
| P12 | Depth | all the water's amounts together, 0 → full |

## Colour convention

Tint targets stored U/V (Cb/Cr) **swapped** for hardware, matching the
HW-verified mondrian/prism palettes (pre-swap BT.601: Aqua Cb=600 Cr=390,
Abyss Cb=690 Cr=465). The simulator renders standard BT.601, so tints look
warm/olive in sim — correct on hardware.

## Implementation notes

- All SPI knob/switch registers pre-registered every clock before any
  arithmetic (pyro/starfield lesson).
- Per-frame sequencer (vblank): speed/scale quadratic curves, wave
  frequencies, temporal phase advance, murk step select, LFSR.
- Per-line sequencer (hblank): swell sine + harmonic multiplies, per-pixel
  accumulator seeding, murk value.
- Per-pixel: 4 phase accumulators + combinational triangle folds + 1
  registered multiply + clamp. 6 interpolator multiplies total (2 tint,
  3 mix), all with registered ins/outs.
- Pipeline latency 16 clocks; dual-bank Y (2048) + U/V (1024, 2:1) line
  buffers, ~22 EBR.

## Water-effect ideas explored / future

- **Vertical refraction** — needs a multi-line buffer; EBR budget (line
  buffers already ~22/32) rules it out at full width.
- **Surface + reflection split** (waterline with mirrored sky) — vertical
  flip needs a field buffer; not possible on this hardware.
- **Cellular (Voronoi) caustics** — triangle-interference net is the cheap
  stand-in; real cellular noise would need per-pixel hash + min-distance.
- **Bubbles / particles** — could fork fireworks' counter-rasterized
  sprites as a rising-bubble layer (line-buffer sprite engine).
- **Chromatic refraction** — DONE in v1.4.0 as S11 Prism.
- **Waterline mode** (top of screen dry, effect ramps in below a K-set
  line) — murk accumulator already gives the vertical ramp hook.

## v1.5.0, 2026-12-31 (approved review changes)
- **glitter-dead**: stars on the net's crossings at every K6 (see Caustics above). Taken as asked: full white again,
  with a limit of 940. Open Ocean and Puddle Shimmer now sparkle, as their switch says.
- **depth-double-image**: the three dry/wet mixers and the dry delay are gone; P12 scales the water itself.
- **right-edge-smear**: mirrored from 4 columns before the edge; the left keeps the colour fill.
- **light-as-a-net**: `s_fyc2` is subtracted per line, the light is the ridge where the waves cancel. Beyond the
  proposal: with the ripple triangles alone the lines came out as zigzag lightning, so each wave is bent by a sine of
  the other. The dither went, it only scratched the thin lines.
- **extra-sync**: `s_vs_arm` (set by active video) lets only the first VSYNC edge start the frame. With
  `serrate 1` at 1080p30 and 480i the picture is identical to the clean one (it used to differ by 50 and 23).
- **free-room**: `no_rw_check` on lbY0/1, lbU0/1, lbV0/1. Proof: a bank's output is only used while the other bank is
  written (`r8_rbank` = not `s_par`), and `s_par` changes only in the blanking.
- **speed-margin**: the read side starts 3 clocks after the write side and has 13 stages; latency still 16.
  HD Analog 78.3 / 81.6 / 83.8 MHz (seeds 1-3), HD Dual 79.3, HD HDMI 84.8, HD Standalone 85.1 (seed 1).
- **init-preset**: seven presets, Init first.
- **same-speed**: `f_spd` gives the motion per field in eighths of the 1080p30 step; the frame phases `s_rip_f1/2`,
  `s_caus_f1/2`, `s_sw_f` carry three fraction bits. 1080p30 is bit for bit as before, 720p60 after 2n fields stands
  where it stood after n. The glitter's draw is timed with the same eighths.
- Output is neutral in the blanking (it used to carry the last column's colour).
- Checks at full Depth, K6 = 0, S8 off: old and new bit-identical at 720p apart from the mirrored right edge (default,
  Storm, Storm + Prism). With K1 = K2 = 0 the left 5 columns now show the picture instead of the fill.
- 5524 / 7680 LC (6361 before), 25 RAM (two sine tables more), transparency cells 0.
- The first line of the picture still shows the last line of the field before, as it always did.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 84.93, SD Analog 81.87, HD HDMI 82.62, SD HDMI 81.87, HD Dual 80.76, SD Dual 79.19, HD Standalone 84.33, SD Standalone 85.14; HD HDMI HSYNC -0.59 ns.

## v1.4.3 — resolution scaling (2026-10-18)

SD and 720p drew the water in pixels: 720p ripple/caustics/swell were 1.5x
coarse, and at SD the per-FIELD-line swell/ripple advance made the streaks
steeper and the caustics coarser. Now everything is on a virtual 1080-line
canvas (timing ID from `registers_in(8)`):
- per-pixel frequencies (ripple fx1/fx2, caustic fc1/fc2) x xstep (1 /
  1.5 / 2) -- `s_fx1x..s_fc2x`, scaled in new vblank states 7-9;
- per-line phases advance once per VIRTUAL line crossed: the hsync edge does
  the first advance, `s_yrep` repeats the rest in hblank (Q4.8 y step, x2
  for interlace; 1080p never repeats); the line sequencer waits for them;
- pixel amplitudes / xstep: ripple `s_ripa` and swell `s_swa` (720p uses
  1/2 + 1/8 + 1/32 ~ 2/3), storm chop (`s_chop`, per line), Prism split
  = 22 virtual units (22 / 15 / 11 px).
1080p is bit-identical (step 1; sim pixel diff 0). Left-fill, dither and murk stay pixel /
line based. Sims: 720p matches 1080p (r 1.00, edges 0.99); SD shows the
same streak angle and pattern size (left 1440-unit window). ~+380 LC over
v1.4.0 (6352).

Build `SEED=9 ./build_programs.sh ron lagoon` (router2): HD Analog 76.55
(seed 10), HD HDMI 75.57 (seed 12), HD Dual 75.49 (seed 10), SD Analog
73.17 / SD HDMI 70.40 / SD Dual 72.84 (seed 9). 6727-6750 LC (88%), 23 EBR.

## Timing / build (v1.4.0, 2026-09-27)

Prism added ~270 LCs: 6352 LCs (83%), 23 EBR. `SEED=9 ./build_programs.sh
ron lagoon`: hd_hdmi seed 12 (74.40), hd_dual seed 11 (76.27); hd_analog
MISSED on all builder seeds 9-14 (71.75 best-effort). An 8-seed spread on
the hd_analog netlist ran 69.5-76.1 MHz (3/8 pass); critical paths are
the depth-mix interpolator and the per-line s_prod_c1 multiply, NOT the
Prism adders -- placement noise. Shipped vmprog has hd_analog seed 4
(76.10) hand-installed + repacked. A plain builder rerun will NOT
reproduce it (seeds 9-14 miss hd_analog); use the solo-rebuild + repack
recipe.

## Timing / build (v1.3.0, 2026-07-12)

All 6 configs routed at full clock, ~6080 LCs (79%), 23 EBR. Build with
`SEED=9 ./build_programs.sh ron lagoon`. v1.3.0 seeds: HD Analog 11 (79.37),
HD HDMI 14 (75.03 routed — completed on the final retry, re-verified
manually), HD Dual 9 (80.22). Utilization is back near the congestion zone;
the next feature should budget for a cut or a seed hunt. Seeds MOVE whenever the netlist changes;
only mid-sweep completions are trustworthy without re-verification (v1.1's
hd_hdmi completed on the final retry and needed a manual re-route to confirm).

Timing-closure history (44 -> pass on HD configs):
1. First cut was 6776 LCs / 88% and congestion-failed everywhere: dropped the
   2 tint interpolators (16-level shift-lerp instead), Bypass via mix t=0
   (video SRs 16 -> 9 deep), storm harmonic as fixed shift, 8-bit ripple amp.
2. Sine-ROM BRAM read fed the swell multiply in one cycle (yosys folds the
   read register into the EBR output port) -- re-register in fabric first.
3. HD Dual still congestion-bound: replaced the K3^2 / K4^2 knob-curve
   multiplies with piecewise-linear shift knees (~-300 LCs), then seed-swept.
4. Builder gotchas hit: "Completed (seed 6)" at the retry cap is a
   best-effort MISS; hd_hdmi's clock is ADV7611_CLK not ADV7181C_CLK, so
   grep for "Max frequency" generically when verifying.

## Status

- **v1.4.0 (2026-09-27)** — S11 Bypass → Prism (chromatic refraction).
  Not yet HW-tested.

- **v1.3.1 COMPLETE 2026-07-12** — HW-validated and user-approved through five
  rounds of hardware iteration (caustic brightness, checkerboard dither,
  left-edge fill + seam, swell-tracking caustics).
- Defaults are the user's hardware-tuned settings: Ripple 48px, Waves 113px,
  Speed 59%, Scale 25%, Tint 63%, Caustics 45%, Aqua, Glitter Off, Murk On,
  Calm, Depth 100%.
- Packaged at out/rev_b/ron/lagoon.vmprog.
