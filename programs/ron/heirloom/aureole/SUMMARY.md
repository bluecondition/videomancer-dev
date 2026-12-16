# Aureole — a cyan bloom in nested bands, a warm horned cap scrolling through it

**v0.3.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run: no per-program review, the BRIEF's
bulk-run rules decided each call.
| Was (v0.2.0) | Now (v0.3.0) |
|---|---|
| S7 Palette Cyan / Gold (default Gold, HW-captured) | **K5 Palette**, 10 steps: Photo (Cyan) / **Amber** (the old Gold, renamed: Gold is a shared step) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default **Amber** (= today's default picture) |
| S8 Twin Off / On | **S7 Twin** (moved: the program's mirror-type switch; keeps its name, as Twin says what the symmetry is) |
| K5 Teeth (knob 2..12, default 1023) | **S8 Teeth Fine / Broad**: Fine = 12 horns per width (the old default: the glide settled at 1021, inc_px 408, bit-identical), Broad = 5.5 per width (357: the clip's 350-px period and the v0.1.0 default, inc_px 186). No glide: the flip is instant |
| K6 Etch | **K6 Camera** (name only). It scales the camera, or in Osc the lattice, into the floor push and the band bend: one job, nothing moved or frozen |
| S9 Glow Blue / Gold | **S9 Glow Blue / Halo** (label only: Gold is a K5 step name) |
| S11 Source, default Video | **S11 default Osc** (TOML) |

K1 Width, K2 Horns, K3 Skew, K4 Speed (already Speed; not hand-played), S10 Shape and P12 Bloom are unchanged.

- **Teeth** (the displaced knob): not a pair (pairs.txt has no aureole line), and nothing else sweeps the tooth count,
  so a two-way switch on the slot Twin freed (rule 2). Broad is the clip's own period: half as many teeth, each twice
  as wide, a clearly different floor. The multiplier slot 2 (zc 78) and the glide's K5 channel are idle now (the
  glide keeps channel 3 as an empty slot so the other channels keep their zone clocks).
- **Palette.** Steps 2..9 recolour the finished picture (the yolk block, stages 18-21, between the compose and the
  output box): `C_KPAL` 512 x 16 in 2 EBR, snippet pasted unchanged into `aureole.py`, `post13 = True` (the box
  scales luma 13/16 afterwards). Luma in is the composed Y (pre-scaled 16/13, capped 940); chroma stays 8 bits, so
  the table's U / V go out as `u5 & "000"`. Amber still switches the cool palette ROM's top half (`s_pal`); the warm
  cap and the glow are not recoloured by Amber, as before. K5 decode as yolk (`s_k5p` = K5 x 10, eighth-of-a-step
  hysteresis, ends excepted); the Amber / shared flags follow the NEW step in the field it latches. **Default index
  1**: for the first 16 fields a register value < 10 selects that step (the firmware writes the label index), after
  that 1..9 hold and 0 is Photo (the ironwork pattern).
- **Osc drift counter:** `s_ot` widened 8 -> 11 bits (no other uses), so the lattice no longer lurches every 256 fields.
- **Presets** (K5 set on all six): every preset ran on Gold (the v0.1.4 captured default, or Gold Twins' own S7 On),
  so all get **K5 = 154** (Amber). Deep Horns: Teeth 300 (4.9 per width) -> **S8 Broad** (5.5), slightly narrower
  teeth. Gold Twins: S8 Twin -> **S7**. None sets S11, so all six now open on Osc (Clip is a plain default preset and
  follows the Osc default; no two presets became identical).
- **Latency** 24 -> 28 (`processing_delay_clks` 28, `C_LAT` 28: the sync and avid shift registers follow); the palette
  stage reads `s_gav_sr(19)` for its black and the box's resync history, the gate stays at `C_LAT - 2`.
- **Timing restructure (one, bit-exact).** The first build missed HD HDMI on seed 1 (69.93 MHz; the other HD configs
  76.6-81.5). Critical path: pixel stage 2's horn clip, `c_a` -> two cascaded 24-bit compares of w against +-256 A
  with muxes -> `p2_dw` (14.3 ns, 6.5 logic / 7.8 routing): code unchanged since v0.2.0, now unlucky in placement.
  Rewritten as the clip of q = w >> 8 against +-A, both tests in parallel, -A precomputed (`c_an`, follows `c_a`,
  which changes only at zc 21). Same output for every 24-bit w and every A 0..511 (exhaustive numpy check,
  `.heirloom_work/uniformity/rollout/aureole_work/clipcheck.py`: 0 mismatches). HD HDMI seed 1 re-route: 85.37 MHz.
- **Cost** (standalone synthesis vs v0.2.0): LUT 4,475 -> 4,477, DFF 2,376 -> 2,536, CARRY 1,574 -> 1,614, RAM 21 -> 23;
  `emulate_transparency` 1 -> 1 (unchanged: the camera line buffer keeps read-before-write on purpose; the new table
  is a ROM). dupin on the new netlists: no duplicate-input cells.
- **Build** (stock flow, router1, 8 configs, all on seed 1, no fallbacks): HD Analog 85.93 / HD HDMI 85.37 / HD Dual
  80.78 / HD Standalone 79.79 MHz; SD Analog 87.62 / SD HDMI 89.65 / SD Dual 83.04 / SD Standalone 76.91 MHz.
  - 7,159-7,401 LC (93.2-96.4 %; SD Dual the highest); 23 EBR on HD Analog (27 on SD Dual).
  - iceunpack OK x8; `program_config.bin` matches a fresh converter run.
  - Output `out/rev_b/ron/heirloom/aureole.vmprog`. The previous v0.2.0 (with the 11-21 hand-installed HD HDMI router2
    s11 and HD Analog router1 s10 placements, now gone) is in `out/rev_b/ron/_archive/heirloom_2026-12-15/aureole_v0.2.0.vmprog`.
- **HD HDMI pin-skew reading** (record only, builder seed): router1 HD HDMI seed 1: Fmax 85.37 MHz | HDMI hs-clk
  +0.64, data -2.68..-0.71 | analog hs-clk +0.10, data -0.36..+0.90.

**v0.1.1 built 2026-11-04, NOT flashed.** Heirloom from the video clips: clip `WIN_20230314_23_42_54` at 7.5 s
(`photos/vid/WIN_20230314_23_42_54_t7p5.png`). A soft cyan bloom sits in nested vertical bands: blue, dark, a
thin teal line, olive, brown, yellow-green, then the cyan plateau. A dark-red floor with a horned wave runs along
the bottom. A warm cap (white core, cream, orange, red, pink lobes) scrolls down through the picture every ~14 s,
with sharp horns on its lower edge. Presets are hand-written placeholders.

v0.1.1 (review fix): S9 Gold is a full-frame gold halo on every line. In v0.1.0 it recoloured only the afterglow
below the warm cap, which is off screen at the default phase. S9 Blue (the default) is unchanged.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_aureole/`: `notes.md`, `proto_final.py`, `imodel.py`, `beamcheck.py`,
`cmp_final.png`, `sheet.png`, and `clip_sheet.png` (the whole clip at 0.5 s steps).
- **Field.** Every band edge is a contour of ONE parabola in x: `F = 511 − k (x − xc)²`.
  - xc ≈ 1000 px; k = 4.9e-4 F/px² on the left and 5.6e-4 on the right (the right side's bands are ~15 % tighter).
  - A triangle doesn't fit: between y = 260 and 900 the contours move in by 53 px (blue), 67 px (teal), 113 px
    (core edge) and 151 px (plateau edge), so the slope grows with |x − xc|.
  - The plateau is 645 px wide at y = 260 (x 689..1334), 594 px at y = 20 and 316 px at y = 900, and closes at
    y ≈ 965. Its centre wobbles ±12 px down the frame.
- **Palette** (left half, row 540):
  - cyan plateau, x 720..1300 (G and B saturated);
  - yellow-green fringe, x 640..700, (82, 133, 16);
  - brown (79, 58, 0), x 560..600;
  - olive-green ramp, x 360..520;
  - a thin teal line (34, 142, 90), ~30 px wide, at x = 320;
  - dark (30, 20, 4), x 160..240;
  - blue (9, 66, 103), x 40..120;
  - a dark capture edge.

  The 512-entry cool palette is read straight off rows 560..640 as colour against F, with the plateau held from
  entry 478.
- **Vertical shape.** The bands are widest at y ≈ 260 and squeeze toward the bottom. Two terms make this:
  - a bulge of ~25 F, peaking ~300 px below the warm→cool floor;
  - a quadratic drop of ~110 F over 400 px above the cool→warm floor.

  The drop walks every band down the palette:
  - olive becomes the bright teal entry (so the photo's thin bright floor line is the palette's teal entry being
    swept);
  - the core turns green, then yellow (161, 171, 60);
  - blue goes dark.

  Within ~100 px of the floor the cool layer gates off (B first, then G, then R), and the warm layer is a dim red
  (R 90..110, G and B < 10).
- **Warm cap** (from the same clip at 11.0 s). The same bands in a warm palette: white core (255, 255, 248),
  cream, orange (232, 115, 47), red, salmon, a whitish line where the teal line is, and pink (183, 90, 136) at the
  blue band. It rises from the floor over ~500 px, R first (R ≈ 0.55 of full at the floor), then G and B.
- **Afterglow.** Below the warm→cool floor the cool bands are lifted toward blue-white. The blue band is
  (10, 93, 154) at y = 220 against (11, 58, 100) mid-frame, and the core's R is 137 at y = 30 against 104. The lift
  fades by ~700 px.
- **Horns.** The floor contour is a sawtooth in x:
  - period 350..372 px (peaks at x ≈ 420, 780, 1140, 1540 in the 11 s frames);
  - a slow curved side (the contour drops 25, 79, 151, 233, 326 px at 40-px steps from a peak, between linear
    and parabolic) and a sharp rise (< 60 px);
  - ±60..100 px high in the still. Ron turned it up to ±140 px by 11 s, and had it reversed (slow rise, sharp fall)
    at 0.5 s.
- No noise, tearing or comb. Horizontal edges take ~9 px from 10 to 90 %.

## Motion in the clip
- **Scroll.** The whole warm/floor structure scrolls DOWN rigidly at **165 px/s** at 7.5 s. At x = 50 the floor
  is at y = 540 at 4.0 s and y = 1020 at 7.0 s. The rate was 200 px/s at 0..1.5 s and 145 px/s at 9..13.5 s, so
  Ron was turning a rate knob.
- **Period.** The vertical period is ~2200 px: the 0.0 s and 13.5 s frames match. At 7.5 s the cool band is
  ~1300 px and the warm band ~900 px.
- **Horns.** The horn wave is locked in x: its peaks stay put while the floor scrolls 330 px through the 11 s
  frames. It is a line-rate oscillator with no tilt; its height and skew are knobs.
- **What the program does with it.** A 2200-px vertical cycle scrolls down 2.68 virtual px per field (161 px/s at
  60 Hz) at the default Speed.
  - The warm→cool floor sits 200 px above the frame at the default phase, so the horns enter at the top about
    1.2 s later, as in the clip's +1.0 / +1.5 s frames.
  - The floor at the bottom leaves the frame in the first ~0.5 s.
  - GHDL check: the floor and teeth move down 7 rows at 720p between the warm-up-2 and warm-up-6 frames (10.5
    virtual px; the model predicts 10.7).

## What it does
1. **Field.** `F = 511 − k d²`, plus the line's bulge term, minus the displaced drop, plus the video bend.
   - An exact second-order DDA in h (Q20 F per h²). The arch centre (2004 h) lands on the beam exactly in every
     mode, so the centre crossing reloads A2 = 0.
   - Twin: two arches with one k, ×4. At the mid point (1920 h) the normal step lands on k·960², and D is mirrored.
   - Well inverts the parabola (`F = k d²`).
2. **Vertical cycle.** Per line, `pos = (y − floorA) mod 2200`. Per pixel, `pos' = pos + horns(x) + etch`
   (mod 2200), which addresses a 1024-entry table (4 px per entry) refilled every field from Bloom's band lengths:
   - Z = −dist/2 in the cool band, +dist/4 in the warm band, where dist is the distance to the nearest floor;
   - the field drop `110 (1 − d/400)²`, with d = min(1.5 dA, dB) in the cool band.
3. **Horns.** A per-pixel phase accumulator (Q16; Teeth sets the step), restarted at each line start.
   - The slow side `A (1 − u − u²)` is a second-order DDA; the rise `A (1 + (u − 1) S/256)` is a ramp. Both reset
     at the wrap.
   - The output is the larger of the two, clipped to ±A, and negated for a negative Skew.
   - v0.2.0: a positive Skew takes the SMALLER of the two instead (no negation), with the rise anchored at the
     trough (start −A). The slow side is `A (1 − (2 − ν) u − ν u²)`, with ν = 1 (the curve above) from
     |K3 − 512| ≥ 171 and ν → 0 (a straight line) at the centre, so both sides meet in one straight triangle.
4. **Colour.** `RGB = PC(F) · gc(Z) + PW(F) · gw(Z) + glow(line)`, with per-channel gates:
   - gcR / gcG / gcB reach full at 80 / 110 / 150 px into the cool band;
   - gwR runs from −200 px (0) through the floor (0.44) to +200 px (1); gwG over 0..200 px; gwB over 10..190 px of
     the warm band.

   The glow term:
   - Blue: (28, 48, 64)·g/256 below the warm cap, where g is the glow shape.
   - Gold: (112, 72, 8)·(160 + g/4 + g/16)/256 on every line.

   Then RGB → YUV:
   - Y = 64 + Y8 · 1086/256, capped at 940 (pre-scaled 16/13 for the output's 13/16), where
     Y8 = (77R + 150G + 29B)/256;
   - U (Cr) = 512 + 641 (R − Y8)/256;
   - V (Cb) = 512 + 508 (B − Y8)/256 (hardware convention).
5. **Output.** Chroma goes through one [1 2 2 2 2 2 2 2 1]/16 box: two adjacent 8-sums, with the 8-back tap from a
   256 × 16 block-RAM ring, and a resync to neutral after 8 blank samples. Luma goes through [1 2 1] and 13/16, then
   the blanking gate. This is the HD HDMI bar fix, and it also gives the clip's softness.

## Controls
| Control | Element it drives |
|---|---|
| K1 Width | the bands' spread: the parabola ×0.25 (the core fills the frame) .. ×4 (a narrow core with ten bands); 512 = the clip |
| K2 Horns | the horn wave's height on both floors: 0 (flat floors) .. ±399 px; 205 = ±80 px, the clip |
| K3 Skew | the horn wave's shape, bipolar and continuous (v0.2.0): left = slow rise / sharp fall, horns pointing up (the clip at 0.5 s); the slow side straightens over 341..683 into a straight triangle at 512; right = sharp rise / slow fall, horns pointing down (the clip at 7.5 s, ~820). The trough stays put at every tooth's start, so only the apex slides (u 0.95 -> 0.5 -> 0.06). Captured 304 is unchanged |
| K4 Speed | bipolar (±8 deadband, square law): the warm cap scrolls down (+) or up (−), 0 .. 12 virtual px per field; 761 = the clip's ~165 px/s |
| K5 Teeth | horns per screen width, 2 .. 12, linear; 357 = 5.5 (the clip's 350-px period) |
| K6 Etch | how far the picture (or the Osc lattice) pushes the floor and horns (0 .. ±476 px) and bends the bands (0 .. 119 F); 400 = ±187 px / 47 F |
| S7 Palette | Cyan (the clip) / Gold: the cool palette's chroma rotated 240° (gold core, violet and indigo bands); the warm cap is unchanged |
| S8 Twin | one arch / two arches side by side (half width each) |
| S9 Glow | Blue (the clip's blue-white afterglow below the warm cap) / Gold: a gold halo over the whole frame on every line, +70 / +45 / +5 RGB rising to +104 / +67 / +7 just below the cap. Golden bands, a pale cyan core and an orange floor, at any scroll phase |
| S10 Shape | Arch (the clip) / Well: the parabola inverted, a dark blue slot between cyan walls |
| S11 Source | Video / Osc |
| P12 Bloom | the warm cap's share of the 2200-px cycle: 0 % = all cool, with a thin dark seam (where the horns still bite) scrolling through; 489 = the clip (900 px); 100 % = the white bloom fills the screen with one ~360-px cyan slot |

## Video
- **Video mode (the default).** The camera luma, as (Y >> 2) − 16 from a one-line buffer, is multiplied by Etch.
  - The product pushes the vertical cycle: bright parts of the picture pull the floor, the horns and the warm cap
    up into them.
  - It also bends the bands, so the contours wrap around the picture.
  - With no input, Video mode is the clip. The GHDL default frame with black input is bit-exact with the model.
- **Osc mode.** The shell's 640 × 540 virtual-px triangle lattice, drifting ~75 px/s, feeds the same path, so the
  floor and the band edges wobble with the lattice.
- Etch, the only video-path control, is live in both modes.

## Engine
- **Per-field sequencer (vblank zone).**
  - One serial shift-add multiplier with 12 slots (zc 32 + 24 k, operands pre-muxed a clock ahead). Per field it
    computes:
    - kL and kR (Width mantissa from a 256-entry exp2 ROM, ±2 octaves);
    - the horn step (Teeth), the speed step (m² · 3105 ≫ 18) and Bloom's band length;
    - the wave seeds (A S, (A S ≫ 7) · inc, A inc, A inc²);
    - the parabola's start values (d0² kL, |D0|).
  - A shared glide on K1, K2, K3, K5, K6 and P12.
- **Table fill** (zc 600..~1630). 1024 entries through four pipelined stages. The drop comes from a 1024 × 8 shape
  ROM (bump, glow and drop curves, 4 px per entry) that the line engine shares.
- **Per-line engine.** Kicked at zc 1700 and at each line start, it computes the NEXT line:
  - the line's position (Q8, mod 2200 · 256);
  - the bulge term 25 (bump − 1);
  - the Gold halo factor (160 + g/4 + g/16);
  - the three glow adds, read from the shape ROM.
- **Beam.**
  - The parabola DDA (A2 32 bits, D 28 bits, exact). It reloads at the centre and mirrors D at the Twin mid point.
    `beamcheck.py` emulates the registers clock by clock and matches the closed form exactly in all three x-steps,
    Twin on and off, with K1 at 0 / 512 / 1023.
  - The wave accumulators (u 16, ws 27, wd 22, wr 24 bits), with the event flag registered a clock ahead.
- **Pixel path** (17 stages to the compose):
  1. Field quotient and wave max.
  2. Arch or well; the wave clip.
  3. Luma and the skew sign.
  4. Etch product.
  5. Displaced position and the bent field.
  6. mod 2200, to the table address.
  7. Table data.
  8. Fabric copy.
  9. Field index, to the palette addresses.
  10. ROM data.
  11. Fabric copies and the six gates.
  12. Six 8 × 8 products.
  13. Mix plus glow, clipped.
  14. Luma partials.
  15. Y8.
  16. Colour differences and the luma scale.
  17. Compose (black outside the generated avid).

  Then the output box, [1 2 1], 13/16, padding and the gate. C_LAT is 24 in every mode (= processing_delay_clks).
- **Block RAM (21 / 32 EBR).**
  - exp2 256 × 16 (1);
  - shapes 1024 × 8 (2);
  - cool palettes 2 × 512 × 24 (6);
  - warm palette 512 × 24 (3);
  - the vertical table 1024 × 16 (4, `no_rw_check`);
  - the line buffer 2048 × 8 (4);
  - the chroma ring 256 × 16 (1, `no_rw_check`).
- **Contracts.**
  - The generated avid.
  - One latency (24) in every mode.
  - Black outside the generated avid, and the box resync.
  - Virtual 1080-line coordinates (SD shows the centre 4:3).
  - Colours in the hardware convention (U = Cr) from the RGB → YUV matrix.
- **Verified (GHDL, 720p60, decimation 1, on the v0.1.0 RTL).**
  - Default knobs, black input, warm-up 6: **100 % bit-exact** with `imodel.py` field 6 in Y, U and V over columns
    16..1263 (99.84 % of the full frame; columns 2..3 are the filter's line-start warm-up). Fields 5 and 7 differ,
    so the RTL advances exactly one model field per frame.
  - Twin (S8 On): **100 % bit-exact** over the same columns.
  - Osc and Video renders at the defaults are in `cmp_final.png`.
  - v0.1.1 changes only the S9 Gold branch of the per-line engine; S9 Blue's code path is untouched. The model's
    default frame still matches the v0.1.0 RTL dump 100 %. S9 Gold has been checked in the model (sheet and
    `s9_try.png`), not by GHDL.

## Status
- **v0.1.1 built 2026-11-04, NOT flashed.** `out/rev_b/ron/heirloom/aureole.vmprog` (476,871 bytes). All six
  configs pass on the LAST post-route line. iceunpack OK ×6.
- **ROUTER1, all six on seed 1.**

  | Config | Seed | Post-route Fmax | LC | EBR |
  |---|---|---|---|---|
  | HD Analog | 1 | 76.35 MHz | 7,202 / 7,680 | 21 / 32 |
  | SD Analog | 1 | 75.59 MHz | 7,208 | 21 |
  | HD HDMI | 1 | 75.26 MHz | 7,206 | 21 |
  | SD HDMI | 1 | 75.79 MHz | 7,206 | 21 |
  | HD Dual | 1 | 76.72 MHz | 7,220 | 21 |
  | SD Dual | 1 | 68.22 MHz | 7,215 | 21 |

  LC is 93.8–94.0 %, at the top of the ~94 % routing guideline. The S9 halo cost ~30 LC and the v0.1.0 Twin fix
  ~95 LC.
- **Rebuild:** `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh aureole`.
  - Use router1. On the v0.1.1 netlist it closed HD HDMI and HD Dual on seeds 1 and 2 (75.26 / 76.88 and
    76.72 / 75.02 MHz).
  - router2 needed HD HDMI seed 4 and HD Dual seed 5 on v0.1.0, with a 15-minute router stall on each.
  - dupin finds no CARRY I0 == I1 self-adds, so router1 won't hang.
- **History.**
  - v0.1.0 (router2): HD Analog s1 77.77, SD Analog s1 74.32, HD HDMI s4 78.57, SD HDMI s1 75.98, HD Dual s5
    75.73, SD Dual s1 75.98 MHz; 7,174–7,185 LC.
  - The first build was 9,854 LC (128 %). The fit came from:
    - one chroma box on a block-RAM ring instead of two 3-channel boxes in FFs;
    - 8-bit chroma through the output stage;
    - the wave restarting at the line start (no seeded start phase: −5 multiplier slots);
    - the arch centre placed where every mode's beam lands exactly (no residual reload tables).
  - Before shipping v0.1.0, `beamcheck.py` caught the Twin mid-point reload reusing the line-start values (start
    distance 944 / 936 / 448 h instead of 960). That gave a 15 / 22 F seam at 1080p / 720p and a wrong right arch
    at SD. It now mirrors D. `aureole_prev_twinbug.vmprog` in the work dir is that pre-fix build; don't flash it.
  - v0.1.1: S9 Gold became the full-frame halo (review: Gold was invisible at the default phase).
- No pin-skew screen was run. If HD HDMI shows hsync lines, re-seed that config.

## Deviations
- **Floor.** The still's floor is one long drape (one tooth's slow side across the bottom right). The program
  shows the full 5.5-tooth wave at ±80 px, so at the default phase the bottom edge reads as a row of teeth. The
  clip's later frames (horns entering at the top) match better than the still itself. The bottom-centre-right
  region is the largest error (37 levels mean RGB).
- **Top glow.** The top ~250 px is 30–60 levels short in G and B. For example, the teal line at y = 20 is
  (66, 146, 104) against the still's (66, 210, 193). The fitted afterglow is one additive RGB term per line, while
  the clip's glow brightens the teal and blue entries more (a gain). Default model frame against the still: mean
  |RGB| 20.6 (median 9.5); 4 × 4 region means 1–28 levels, apart from that bottom cell.
- **Right edge.** It takes the left half's palette beyond the teal line (teal → dark → blue). The still's right
  edge is teal → blue-cyan → dark → dark green.
- **Centre wobble.** The core's ±12 px S-wobble down the frame is not modelled.
- **Horn colours.** The horn tongues at +1.0 / +1.5 s are dark red with the teal line, as on the warm cap's lower
  edge in the 11 s frames. At 8.5–9.0 s the clip had them pink and bright, with almost no dark band.
- **Chroma lag.** Chroma trails luma by 4 output pixels (the box's centre against the [1 2 1]'s). It is invisible
  on these ≥ 60-px gradients; the clip's own camera smears Cb about as far.
- **Edges.** The left edge fades in over ~8 px (filter warm-up), and the last ~6 px of each line fall behind the gate.
- **Whites.** Whites cap at ~777 output luma (the shell's luma cap). The plateau cyan is exact.
- **Osc and Video at the defaults.** The Etch default (400) lets the Osc lattice and a bright camera lift the
  floor by up to ~187 px and roughen the band edges. The arch, the bands and the floor still read; Etch 0 gives the
  pure clip in either mode.
- **Resolutions.**
  - 720p matches 1080p.
  - SD shows the centre 4:3 (virtual x 240..1680): the blue band and the left teal line fall outside, and the
    right teal line sits at the edge.
  - The horn wave restarts at each mode's line start, so SD's teeth sit at a different phase (start at virtual
    x 256 instead of 8).
- **Presets** are hand-written placeholders. Capture real ones with `./capture_preset.sh`.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 400 -> 512 (v0.1.2). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron, after renders of fern and kiln at K6 = 100 %: the camera effect at the top of K6 25 % stronger in bend / element programs; the orchestrator set the K6 default to 100 % (1023) and bumped the version.

- Classification: **BEND.** K6 Etch multiplies the camera (or Osc) luma into the floor / horn position and the band field: it displaces and bends the drawing.
- Change: The per-field Etch code is now 1.25 x the glided knob at half step size, c_e = (s_g6 + s_g6 >> 2) >> 6 (0 .. 159, still 8 bits), and the pixel path takes the product one bit lower (p4_pe(15:6) for the position, (15:8) for the bands), so the 8 x 8 product is unchanged in width. Full Etch: push +-476 -> +-594 px, band bend 119 -> 148 F. The gain steps are 1.6x coarser (160 steps), invisible under the glide.
- Build: v0.1.3 built 2026-11-15 through the queue, router1. **Build seeds: HD HDMI = seed 2 (75.06 MHz), HD Dual = seed 2 (74.32, thin: +0.07)**; HD Analog s1 77.09, SD Analog s1 77.42, SD HDMI s1 78.19, SD Dual s1 72.99. 7215-7231 LC (94 %). Output `out/rev_b/ron/heirloom/aureole.vmprog`. NOT flashed. If HD Dual shows timing trouble, re-seed it first.

## v0.1.4: HW-captured defaults (2026-11-20)

Ron dialled the look in on hardware (v0.1.3), captured with `./capture_preset.sh --defaults`:
K1 Width 564, K2 Horns 277, K3 Skew 794, K4 Speed 242, K5 Teeth 454, S7 Palette On, S10 Shape On, P12 Bloom 928
(K6 Etch, S8, S9, S11 unchanged). The vmprog was repacked from the v0.1.3 bitstreams (only the settings block differs,
197 bytes), so timing and seeds are as in v0.1.3 (HD HDMI and HD Dual seed 2; HD Dual thin, 74.32 MHz). Presets are
unchanged.

## v0.1.5: HW-captured defaults, second take (2026-11-20)

Ron re-dialled and captured again minutes after v0.1.4: K1 Width 851, K2 Horns 118, K3 Skew 304, K4 Speed 179,
K5 Teeth 1023, P12 Bloom 340 (S7 Palette and S10 Shape stay On; K6 Etch, S8, S9, S11 unchanged). Repacked from the
same v0.1.3 bitstreams (only the settings block differs).

## v0.2.0: Ron's preview notes (2026-11-21)

Ron (hardware, v0.1.5): "can you make the skew a more smooth control where it doesn't visually flip in a jarring way
at 50%"

**Cause (a fault).** K3 below 512 negated the whole horn wave (pixel stage 3); from 512 up it did not.
- At the centre the wave was max(slow curve, fast line), spanning +0.12 A .. +A. One count lower it was the negative
  of that, −A .. −0.12 A.
- So crossing 50 %, the floor and both horned edges jumped ~1.1 A in one field (~53 px at the captured Horns 118,
  ~440 px at full Horns), and the sharp tooth tips turned over from pointing up to pointing down.
- In the integer model, one knob count at 512 moved every horn pixel by 2 A: 92 px at Horns 118, 798 px at full
  Horns.

**Change (K3 only; every other control and the HW-captured defaults are unchanged).**
- **Left half (K3 < 512)** keeps the v0.1.x formula: −max(slow curve, fast line). The trough sits at each tooth's
  start and the sharp tips point up.
  - For K3 0..341 it is bit-identical with v0.1.5, so the captured 304 is exactly as Ron dialled it.
  - Checked in the model: identical wave at every pixel at all three rasters, Horns 118 / 512 / 1023, Teeth 0 / 357 /
    1023.
- **Right half (K3 ≥ 512)** takes min(slow curve, fast line) with no negation. The fast line rises from the trough at
  each tooth's start instead of climbing to +A at its end.
  - The tooth character is the same as before: a sharp rise, a slow fall that accelerates, and a sharp downward tip.
  - But the trough stays on the same x and at the same level (−A) as on the left.
- **The slow side straightens near the centre.** Slow side = `A (1 − (2 − ν) u − ν u²)`, where ν = 1.5 |K3 − 512| / 256,
  clamped at 1. ν = 1 is the old curve, from |K3 − 512| ≥ 171, i.e. outside K3 341..683.
  - At 512 both halves are the same straight, symmetric triangle (−A .. 0, apex mid-tooth), so they meet with no step.
- **Result.** The apex slides continuously across the travel and the trough never moves:

  | K3 | apex position (u) |
  |---|---|
  | 0 | 0.95 |
  | 304 | 0.78 |
  | 512 | 0.5 |
  | 720 | 0.26 |
  | 1023 | 0.06 |

  - The largest per-pixel change for one knob count anywhere is now 2–9 px. These sit on the steep fast side, and in
    0..341 they are the old knob's own steps.
  - K3 stays in the shared glide (1/8 per field).
- **Teeth at the captured knobs** (A = 46 px, Teeth 12):

  | K3 | v0.2.0 | v0.1.x |
  |---|---|---|
  | 0 | −46..+39 px | same |
  | 304 | −46..+19 px | same |
  | 450 | −46..+6 px | −46..+2 px |
  | 511 | −46..+1 px | −46..−5 px |
  | 512 | −46..−1 px | +5..+46 px |
  | 574 | −46..+9 px | −2..+46 px |
  | 720 | −46..+31 px | −19..+46 px |
  | 1023 | −46..+43 px | −39..+46 px |

- **RTL.**
  - Two more serial-multiplier slots (zc 342 / 366: A inc (2 − ν), (A inc² ≫ 15) ν). Dw0 / Dw2 are stored at 362 / 386,
    still inside the vblank zone, before the table fill at 600.
  - The fast line's start (`c_wrst`) is chosen by side.
  - Pixel stage 1 picks max or min by the skew sign. Its latency is unchanged (C_LAT 24 everywhere).
  - Widths checked (b_ws / b_wd / b_wr never overflow) in `.heirloom_work/rb_aureole/skew_model.py`, an integer model of
    the seeds, beam DDAs and stages 1–3. `skew_shapes.py` prints the shape table above. No image sim.

**Judgement calls Ron should know.**
- The two ends keep their original meaning: left = the clip at 0.5 s (tips up), right = the clip at 7.5 s (tips down).
  The right half is not simply a mirror of the left, and the centre is a plain straight triangle.
- The right half sits lower than in v0.1.x, because its trough is now at −A instead of its peak at +A. At 820 the teeth
  span −46..+37 px instead of −28..+46. Presets and defaults don't use the right half.
- At the exact centre the teeth are half height (−A..0). The old centre was +0.12..+1 A, so a similar height.
- The curvature fade happens over K3 341..683. The captured 304 sits outside it on purpose, so it stays exact.

**Resolutions.** Unchanged: the wave runs in virtual px, so SD and 720p show the same tooth shapes. The old caveat
stands: SD's teeth start at a different phase.

**Build.** v0.2.0, 2026-11-21, through the queue, router1. **All six configs on seed 1.**

| Config | Seed | Post-route Fmax | LC | EBR |
|---|---|---|---|---|
| HD Analog | 1 | 85.13 MHz | 7,318 / 7,680 | 21 / 32 |
| SD Analog | 1 | 82.82 MHz | 7,322 | 21 |
| HD HDMI | 1 | 78.36 MHz | 7,324 | 21 |
| SD HDMI | 1 | 76.31 MHz | 7,326 | 21 |
| HD Dual | 1 | 74.83 MHz (thin, +0.58) | 7,327 | 21 |
| SD Dual | 1 | 76.37 MHz | 7,334 | 21 |

- 95.3–95.5 % LC: about +100 LC over v0.1.3, above the ~94 % guideline, but it closed on seed 1 everywhere.
- iceunpack OK ×6.
- Standalone yosys: +78 LUT, +35 FF, +28 carry.

**HD HDMI pin-skew re-seed (after the build).** `screen.sh aureole` routed hd_hdmi router1 + router2 seeds 1–60, of
which 84 are timing-clean.
- **HD HDMI:** the builder's router1 s1 sat at HSYNC +0.90 / data ≤ −1.25, just under the window. Installed
  **router2 s11 (+1.76 / ≤ −0.88, 80.71 MHz)**, the most positive in the window.
  - Spare: router2 s27 (+1.66 / ≤ −1.36, 75.13 MHz), at
    `.heirloom_work/rb_aureole/skew/aureole_v020_spare_hd_hdmi_router2_s27.vmprog`.
- **HD Analog:** s1's data was ≤ +0.34 (not ≤ −0.6). Installed **router1 s10 (−2.37 / ≤ −1.30, 84.57 MHz)**.
- **HD Dual:** kept s1 (−2.43 / ≤ −1.73).
- The replaced bitstreams are in `.heirloom_work/rb_aureole/skew/*_replaced_*.bin`.
- **A full builder rebuild re-routes seed 1.** Re-install afterwards with
  `.heirloom_work/skew_tools/install.sh aureole router2 11` and `... router1 10 hd_analog`.
- Shipped vmprog: `out/rev_b/ron/heirloom/aureole.vmprog` (483,232 bytes). The v0.1.5 backup is in
  `.heirloom_work/rb_aureole/aureole_v015.*`. NOT flashed yet.
