# Panemix — summary

## v1.1.0, 2026-12-31 (approved changes of the published-set review)

- **Mix starts from the panes, not from the plain picture** (`p_pix` stages 17 to 20: `s_ad` = pane operand A is the base).
  So K1, K2 and S7 show at every Mix. S9 Diff takes |mix - picture| (stages 21, 22; one stage more), the same as before at Mix 0 and now
  alive to K3 and K4. K3 stays without effect at Mix 0. New default: 1 pane, Wipe 0, Repeat, which is the old default
  picture (one line lower). With one unmoved pane in Repeat the 12 px edge clamp is off (`s_lo`, `s_hi`, vblank step 4), so the picture reaches its edges.
- **Isotherms from a smoothed copy** (`p_iso`). The palette index before Heat goes through a column average (one 11.5 value per
  4 pixels in `r_col`, 1/8 a line at 1080p, 1/4 at 720p and 480p, 1/2 in SD fields) and an average along the line (1/8 at 1080, 1/4 at 720p, 1/2 at SD). A line
  is drawn where the eighth changes from the pixel to the left or, once per 4 pixels, from the line above (`r_ev`). At 1080p lines are two pixels wide and two
  rows high, elsewhere one, which is about the same share of the picture; in 480i one row of a field is thicker. The old rule (index within a narrow
  band, width by Range) is gone. The first line of a field starts without memory (`s_first`). 3 EBR.
  `no_rw_check` is safe: `r_col` is written two cells behind its read, `r_ev` one cell behind.
- **Range 22 to 200 %**: `s_geff` = 30 + g - g/16 (30 to 270; was 0 to 270). Display and presets converted.
- **Presets** have the values they were made with. Mirror Heat and Rainbow Film: Mix 0, which is their old look now. Against the
  old program with the original values at 1080p30: X-ray Strip d 1.8, Rainbow Film 0.9, Mirror Heat 23 and Night Flip 18 (the new contour
  lines), Quad Plasma 41 (Mix 78 % now leans on the panes).
- **Heat at one speed in every format**: the phase has three more fraction bits and steps in eighths of the 1080p30 step (`s_rate`,
  `s_step`). 1080p30 is as before (1.08 s a round at the top); 60-field formats ran twice as fast and now match it.
- **Outer columns**: outside the line the output's [1 2 1] holds the last pixel, and the first pixel is its own left neighbour (stages
  33 to 35). The right edge had four black columns, because the program's window opens four clocks after the source's; the
  last pixel now fills them.
- Latency 36 to 40 clocks (the colours wait for the isotherms; the pad stage is gone).
- HD Analog: 4,945 cells, 25 EBR, 101.5 MHz (seed 1), 101.8 MHz (seed 2).


Catalogue combo #105 (seed 20260925): split-screen / quad-mirror panes +
multi-source mixing (blend modes) + thermal-camera false colour. v0.1.0
(2026-09-12) was flashed and liked ("panemix is good"), with no later
hardware notes. v0.2.0 (2026-10-13) is the first finalizing pass, built from
a review of v0.1.0. The v0.1.0 sources and vmprog are in git 3fa438d and
`.panemix_work/v010/`.

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 101.46, SD Analog 99.21, HD HDMI 102.85, SD HDMI 102.19, HD Dual 94.05, SD Dual 96.01, HD Standalone 84.68, SD Standalone 85.39; HD HDMI HSYNC -0.27 ns.

## What v0.1 actually did on hardware

- **It opened on Add, not Difference.** The firmware loads a labelled
  default as its label *index*. Blend's default "Difference" (index 3)
  arrived as value 3, which the eighths decode reads as Add. So the look
  you liked at load was Add with the screen saying "Difference". v0.2 keeps
  Add as the default and labels it honestly.
- **The Blend labels lied over most of the knob.** The display splits the
  travel into fifths; v0.1 decoded eighths (Add ¼, Screen ¼, Multiply ⅛,
  Difference ¼, Overlay ⅛). At ~450 the screen said Multiply while you got
  Screen, and so on.
- **K1 Panes was dead with S7 Mirror off.** Unmirrored panes read their own
  screen columns, so the boundaries were invisible. The X-ray Wipe preset
  (Mirror off) showed no panes at all. S7 was also dead at 1 pane.

## Tiered review

### Tier 1: done in v0.2.0 (keeps the look)

Bugs and dead controls:
1. **Blend decode = the labels.** Fifths now, with ±10-count hysteresis so a
   pot sitting on a boundary can't flicker between modes. Default label is
   now Add (what actually ran).
2. **K1 alive at both S7 positions.** S7 is now Style: Repeat / Mirror.
   - Mirror is v0.1 exactly (odd panes mirrored in place).
   - Repeat (was the dead "Mirror off"): every pane repeats the centre 1/N of
     the picture, and Wipe scrolls the strip like film.
   - At 1 pane, Mirror flips the whole picture, so S7 is live at every
     pane count.
3. **K1 labels "1"–"4"** (the linear 1..4 readout rounded differently from
   the quarters decode). The labelled-default trap is guarded: the index
   default is honoured only until the knob first reads ≥ 4.
4. **Isotherms are real black.** They kept the palette's chroma: Y 64 with
   saturated U/V, a dark coloured line, not black.
5. **Isotherms no longer black out whole areas.** At low Range, the
   fixed-width window covered everything, so the screen flashed black as
   Heat cycled past a stop. Flat areas (zero difference, clipped white) also
   went black in Difference mode. Now the window width follows Range
   (constant thickness in luma), and flat or clipped pixels never draw one.
6. **No black seams from the capture's side columns.** Reads are clamped
   12 px inside the line, the edge-fill convention. On analog sources, the
   black blanking columns showed as a stripe at the Wipe wrap point and down
   every mirror seam: at 2 panes, that was a stripe in the middle of the
   screen.

Hardware contracts:
7. **Generated avid** (infrared's HW-verified copy of cubist/aurora): the
   program draws its own colour, so a source avid that wanders a clock
   would swap U/V on that line (thin coloured lines).
8. **HD HDMI bar fix:** [1 2 1] on Y/U/V plus luma scaled to white ~775,
   before the gate. Heat cycling drags the palette's full-swing wrap edge
   across the picture, which is the bar trigger. The kept luma (S8 Keep)
   could also reach 1023. It is now capped at 940, then scaled.
9. **Width latched per field.** The wrap point and the pane boundaries no
   longer jitter with analog line-length wander. All per-frame values
   latch on the guarded vsync edge.
10. One latency (25 → 31 clocks) in all modes. `no_rw_check` is on the two
    luma line buffers.

Proven upgrades:
11. **8 × 256 palettes** (infrared v1.0.0's tables, HW-signed-off): Thermal,
    Ironbow, Plasma, Rainbow, Ice, Night Vision, White Hot, X-Ray. The four
    v0.1 palettes are bit-exact at their old 64 sample points and
    interpolated in between, so the 64-step banding is gone.
12. **P12 Heat squared.** At the bottom of v0.1's linear curve, one step was
    an 18-minute lap, and 100% was 4.3 s. Now it is still at 0, ~1 min a lap
    at 10%, ~2 s at 50%, and ~0.5 s at 100%, infrared's climax curve.
13. **Range 100% = the whole ramp.** v0.1 indexed absolute luma, so black
    sat at entry 4/64 with a faint tint and the ramp's start was never
    reached. The index is now black-relative, ×17/16: black → the ramp
    start, the top of the blend → its end.

Optimisation/cleanup: the chroma line buffers and the mix path were dead
(the palette supplies all chroma; yosys had already pruned them), so they
are deleted. The pane geometry is now per-pane constants built in vblank
(one add per state), so the pixel path is compare → mux → add → clamp. The
blend products and the Mix/Range products are split hi/lo. W/3 is a
shift-add series instead of a ×21845 constant multiply.

Kept on purpose: operand B (the live picture) is one pixel ahead of A (the
line-buffered panes), as in v0.1. At Wipe 0 this makes Difference outline
edges in both directions instead of only horizontal ones.

### Tier 2: look changes (your pick)

- **Warhol panes:** each pane gets its own palette (K5 + pane number), a
  4-up Warhol print. Needs a switch: S10 Invert is the weakest candidate.
- **True quad (2×2):** below mid-screen, the pane parity flips, so mirrored
  and plain panes form a checkerboard. Could be a 5th Panes position
  ("Quad"). It costs a field-latched height and one row flag.
- **Wipe that moves:** K2 bipolar speed, with the centre still, so the panes
  glide continuously. Or a switch that turns K2 from position into speed.
- **P12 climax beyond speed:** Heat could also push Range toward 200% (more
  laps on screen as it speeds up). Or use infrared's Cycle switch, where
  P12 is a glided heat *position* when Cycle is off.
- **Per-pane blend mode:** each pane takes the next blend mode round from
  K3, so 4 panes show 4 modes at once.

### Tier 3: polish / later

- Capture defaults and presets from the device (`./capture_preset.sh`). The
  six presets are hand-written: v0.1's three remapped to the new zones, plus
  Rainbow Film and Night Flip.
- Wipe deadband or glide, if pot noise shows as a 1–2 px horizontal shimmer
  of the panes (one step ≈ 1.9 px at HD).
- Original colour under the palette luma (the inverse of S8 Keep). Not
  possible without a chroma ring (≈2 EBR) or a deep raw-chroma FF pipe.

## Controls (v0.2.0)

| Control | Does |
|---|---|
| K1 Panes | 1 / 2 / 3 / 4 vertical panes (quarters; default 2) |
| K2 Wipe | panes, and what they show, slide across the screen (0–100% of the width, wraps) |
| K3 Blend | Add / Screen / Multiply / Difference / Overlay of panes (A) over the picture (B), luma; fifths with hysteresis |
| K4 Mix | 0–100% of the blend mixed onto the picture |
| K5 Palette | Thermal, Ironbow, Plasma, Rainbow, Ice, Night Vision, White Hot, X-Ray (eighths, hysteresis) |
| K6 Range | gain into the palette 0–200%; 100% = black..top of the blend over one ramp; above, the ramp wraps |
| S7 Style | Repeat: centre crop in every pane (filmstrip) / Mirror: odd panes mirrored in place; 1 pane: whole picture flipped |
| S8 Luma | palette luma / the blend's own luma (capped 940) under palette colour |
| S9 Index | palette by the mixed luma / by \|A − B\| |
| S10 Invert | palette reversed |
| S11 Iso | true-black isotherm lines at each eighth of the ramp, width follows Range, none on flat/clipped pixels |
| P12 Heat | palette cycle speed, squared: still at 0, ~0.5 s a lap at 100% |

## Hardware checks for v0.2.0

1. **Default:** does it still look like the v0.1 you liked? It should: Add,
   2 panes, Mirror, Thermal. Whites are dimmer (~775) and edges a touch
   softer ([1 2 1]). Gradients should be smoother (256-entry palette).
2. K3 sweep: the label shown should always be the mode you see.
3. S7 Repeat with K1 2→4: repeated centre crops; K2 should scroll them.
4. K1 = 1 + S7 Mirror: the whole picture flipped against itself.
5. S11 Iso at Range 0–20% with Heat cycling: no whole-screen black flashes.
   Lines should be black, not coloured.
6. Analog source + Wipe / Mirror: no black stripe at the wrap or the mirror
   seam.
7. P12 sweep: speed should ramp gently, then race at the top.
8. HD HDMI: any thick bars? Analog colour source: any thin coloured lines?

## Resolution scaling check (2026-10-17, no change)

The audit flagged SD as showing "about 2 panes vs ~4 at HD" for the Quad
Plasma preset (K1 = 4 panes). Measured on the hardware-faithful renders,
SD has 4 panes too: boundaries at x = 149 / 329 / 509 / 689 (720 wide;
180 px = W/4), 720p at 264 / 584 / 904 / 1224 (320), 1080p at 397 / 877 /
1357 / 1837 (480), with the Wipe offset the same 0.17 of a pane in all three.
Panes is a count and Wipe a fraction of the width, so on SD's 4:3 screen
the panes are narrower (360 of 1440 virtual units vs 480 of 1920) and each
holds a narrower slice of the picture (probably what read as "2 panes"). W/3 (shift-add
series: 240 / 427 / 640 at 720 / 1280 / 1920) and the wipe product are
correct at every width; the labelled-default
guard does not depend on the mode. Nothing else is geometric (C_EDGE inset,
[1 2 1], isotherms are pixel / luma scale). No code change.

## Build

`./build_combo.sh panemix` → `out/rev_b/ron/catalogue-combo/panemix.vmprog`.

v0.2.0 (2026-10-13): all 6 configs pass on seed 1 (router2 default).
HD Analog 93.8, HD HDMI 94.2, HD Dual 88.9 MHz; SD Analog 87.8, SD HDMI
89.2, SD Dual 83.7 MHz. 4,610–4,624 LC (60%), 22/32 EBR (10 luma line
buffers, 12 palette ROM). Standalone yosys: 2,090 LUT4,
`emulate_transparency` 0. Not simulated, per the build-first rule. A copy of
the vmprog is in `.panemix_work/panemix_v020.vmprog`.

v0.1.0 (2026-09-12): HD 74.48 (seed 2) / 75.51 (seed 4) / 80.98 (seed 4) MHz
(analog / HDMI / dual), ~4,000 LC (52%), 12 EBR.
