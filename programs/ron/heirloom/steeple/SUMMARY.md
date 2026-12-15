# Steeple — a magenta spire in nested roof-shaped bands, alternate bands cut into bars, over a cyan-to-green wash

**v0.3.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron 2026-12-15, no per-program review):
the set's standard plus the draft's switch moves, decided by the BRIEF's bulk rules.
| Was (v0.2.1) | Now (v0.3.0) |
|---|---|
| S10 Palette Photo / Dusk | **K5 Palette**, 10 steps: Photo / Dusk / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Motion (LFO-bank depth, default 358) | **K4 Motion**: same law, range, default and glide. Name kept: it is a depth (amplitude of eight fixed-period LFOs), not a speed, so the "speed knobs named Speed" rule doesn't apply (the draft keeps it too) |
| K4 Split (bipolar knob, default 512) | **S10 Split Even / Sheared**: Even = the knob's default 512 (centre lines together), Sheared = the knob at 900 (even / odd centre lines +-190 px apart, the old Sheared preset's value); an instant flip (the value is written straight into the old glide slot `s_g4`). The Motion LFO still sways the split at both settings. Not a pair: nothing else in K1-K3 shares its law |
| S7 Point Up / Down | **S9 Point** (moved) |
| S9 Count One / Two | **S7 Count** (moved: the mirror-type switch, two spires = x folded about the centre) |
| S11 Source default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits (the lattice lurched every 256 fields) | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods; same drift speed (`s_ot` has no other use) |

K1, K2, K3, K6 (Camera, already 100 %), S8 and P12 are unchanged.

- **Palette steps 2..9:** yolk's stage unchanged. `C_KPAL` (512 x 16, 2 EBR) from the `kpal_snippet` pasted unchanged
  into `steeple.py`, emitted with `post13 = False` (Steeple has no 13/16 luma scale after this point; its luma cap
  776 sits before it, so the stored luma is pre-scaled to the same white). Steeple's colours are continuous class
  ramps + a wash, not an indexed palette, so the shared steps recolour the finished picture (step & warm (U >= 512)
  & 1.25 (Y - 64) / 32 tone band). Stages 18..21 (address, table, fabric copy, select; black off the generated
  avid), between the luma cap / gate (17) and the output box, which now reads the palette stage.
- **K5 decode** as yolk: `s_k5p` = knob x 10 (shift-add, registered), step = bits 13..10, a new step taken an
  eighth of a step inside it, both ends excepted. Default index 0 (Photo), so no load-time rule is needed. The Dusk
  and shared-step flags follow the step one clock later (in the blank), so no field ever reads a stale slot.
- **Presets:** Twin Dusk: S10 Dusk -> **K5 154** (step 1's centre), S9 Count Two -> **S7 1**. Diamonds: S7 Point
  Down -> **S9 1**. Sheared: K4 Split 900 -> **S10 Sheared** (exact), K5 Motion 600 -> **K4 600**. Photo,
  Cathedral and Low Gables set none of these. No preset sets S11, so every preset now loads on Osc.
- **Latency 20 -> 24** in every mode (`C_LAT` 18 -> 22 for the syncs and the generated avid, + the 2 IO-align
  stages; `processing_delay_clks` 24).
- **Cost** (standalone synthesis against HEAD): LUT 4,038 -> 4,091 (+53), DFF 2,710 -> 2,884 (+174), CARRY 1,601
  -> 1,628 (+27), RAM 22 -> 24; `emulate_transparency` 0.
- **Build** (stock flow, router1, 8 configs, all seed 1, 65-90 s each): HD Analog 88.90 / HD HDMI 77.68 / HD Dual
  80.89 / HD Standalone 81.12 MHz; SD Analog 78.36 / SD HDMI 74.15 / SD Dual 71.87 / SD Standalone 73.43 MHz
  (SD Fmin is 27 MHz); 6,770-7,006 LC (88-91 %; HD 6,770-6,878), 24 EBR on HD Analog (28 on SD Dual).
  iceunpack OK x8; `program_config.bin` identical to a fresh converter run. The HD HDMI / HD Dual pin-skew
  placements of v0.2.0 (seeds 40 / 12) were already gone in v0.2.1 and were not re-screened.
  vmprog `out/rev_b/ron/heirloom/steeple.vmprog` (637,800 bytes); v0.2.1 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/steeple_v0.2.1.vmprog`.

**v0.2.0 (2026-12-05, camera rework): built, timing-closed, NOT flashed.** The camera now only reshapes the
drawing (band edges bend, bars sag and swell); no camera value reaches a colour. Everything else is v0.1.1
(Heirloom photo set 2, pilot 1, 2026-12-04), and the picture with a black input is bit-identical to it. Redraws
photos/WIN_20220428_23_47_04_Pro.jpg (1600 x 1200, 4:3) as the centre 1440 x 1080 of the 1920 x 1080 canvas.
The roof ramp continues into the side margins. Presets are hand-written placeholders.
Design: programs/ron/heirloom/PLAN2.md, section 5. Working files: .heirloom_work/rb_steeple/.

## Reading of the photo (photo px)
- **Bands.** Bands = floor(D / 561) with D = y - |x - 805.4| / 0.4551. Edges at D = -1103 + 561 n
  (rms 3.6 px). The photo's left and right slopes differ by 3 %; the model is symmetric.
- **Order, outside in:**
  - corner: barred (olive bars, green gaps, mint rules)
  - cyan: plain, olive-to-red rules
  - lavender: barred
  - magenta spire: plain, lit down its centre
  - coral foot triangle: barred
  - plus a green sliver in the top corners
- **Bars.** Period 149.7 lines (8 per screen), first rule at y = 111. Rule 12 %, bar 62 %, gap 26 %.
  Rules change colour per band; the slanted edges stay put in rule rows.
- **Colour.** Piecewise linear in x and y, clipped. R is a tent, folded in the cyan and lavender bands.
  G rises outward, B falls outward.
- **Texture.** Edges 10-90 % over 9-15 px; bar edges over about 5 lines. No noise.

## What it does
- The x counter drives per-line band accumulators (Q12, mod 64 bands). Ring = band mod 8.
- The bar phase picks the row type: rule, bar or gap.
- The class (ring x row type) selects R, G, B ramps:
  - fold, then the min of two B ramps, then the class floors
  - shade on the plain rings
  - a shared wash (line term + an |x - xc| ROM term)
  - the Dusk remap
- RGB -> YUV via three tables. Luma capped at 776.
- One [1 2 2 2 2 2 2 2 1]/16 box on Y, U and V, then the blanking gate.

## Elements
| # | Element | Here | Controls |
|---|---|---|---|
| 1 | Bars and rules | pitch x0.25..x4, rule 1/8 of the period, opposed scrolls, raked option; the camera sags the rule, bars swell under dark | K3 S8 K5 K6 |
| 2 | Corners (ring 0) | grow and shrink with the ascent; edges bent by the camera | P12 K6 |
| 3 | Cyan band (ring 1) | odd centre line; edges bent by the camera | K4 K6 |
| 4 | Lavender band (ring 2) | even centre line; edges bent by the camera | K4 K6 |
| 5 | Spire (ring 3) | slope, ascent; outline bent by the camera | K1 P12 K6 |
| 6 | Foot triangle (ring 4) | next band in, pushed by the camera; rings 5-7 (violet, teal, green) invented | P12 K2 K6 |
| 7 | Hue wash | x / y ramps, rotates, Dusk | K5 S10 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Pitch | Bipolar, +-8 deadband. Left: down to flat bands. Centre: photo (2.2 lines/px). Right: x3.7, needle spires. Apex stays on screen |
| K2 | Nest | Band depth x4 (one huge spire) .. x0.25 (about eight nested), scaled about the apex |
| K3 | Bars | Bar pitch x4 .. x0.25 (2..32 bars); rule stays 1/8 of the period (>= 4.2 lines at HD) |
| K4 | Split | Bipolar, +-8 deadband. Even / odd bands' centre lines offset up to +-250 px |
| K5 | Motion | 8-LFO depth, linear, default 35 %; 0 = still |
| K6 | Camera | Law (3 K6 + K6^2) / 4, default 100 %. Geometry only: a smooth 8-px-cell copy of the luma bends every band edge (corners, cyan, lavender, spire outline, foot triangle) and sags the bars, so bars swell under dark. Peak push 16 / 35 / 80 virtual px at 25 / 50 / 100 %. 0 = black-input picture |
| S7 | Point Up/Down | Vertical mirror into V's |
| S8 | Rungs Level/Raked | Raked = chevron bars; barred bands become diamonds |
| S9 | Count One/Two | Two spires (x folded at the quarter lines) |
| S10 | Palette Photo/Dusk | Dusk = violet / orange / olive (R<-B, G<-0.625G, B<-0.75R) |
| S11 | Source Video/Osc | Osc = the program's own drifting triangle lattice through the same camera path, no extra gain |
| P12 | Ascend | Smooth monotonic quadratic phase. 0 %: -2.4 bands, apex below the frame. 50 %: photo. 100 %: +4 bands. Palette ring wraps mod 8 |

**Presets:** Photo, Cathedral, Twin Dusk, Diamonds, Sheared, Low Gables.

## Motion
- Parabolic-sine LFOs, phase 0 at power-up (the first frame is the photo).
- Added in the knob domain, clamped. Periods at 59.94 fields/s.

| LFO | Target | Period | At K5 358 | At K5 1023 |
|---|---|---|---|---|
| 0 | Ascent | 40.5 s | +-0.35 band | +-1 band |
| 1 | Bar scroll, even bands | 11.0 s | +-0.35 period | +-1 period |
| 2 | Bar scroll, odd bands (opposite) | 10.3 s | +-0.35 period | +-1 period |
| 3 | Apex sway | 24.8 s | +-45 px | +-128 px |
| 4 | Split | 18.8 s | +-89 counts | +-255 |
| 5 | Slope | 16.8 s | +-89 counts | +-255 |
| 6 | Depth | 14.0 s | +-89 counts | +-255 |
| 7 | Hue wash (sin R, 1-cos B) | 28.7 s | R +-22, B 0..44 | R +-63, B 0..127 |

## Video
- **Geometry only.** The camera moves band edges and the bar phase; it never shades a colour. K6 0 % is
  bit-exactly the black-input picture.
- **Cells.** Luma per 8-px cell ((Y >> 2) - 16, summed), tapped at the input register, in a 1-EBR line store.
- **Vertical.** One 16-bit follower per cell: a one-pole of 1/16 per line (SD 1/4) that falls freely but rises
  at most T = R ys / gN per line (a 19-step divider once per field), so a step never outruns the roof slope.
  A top-line store gives each field's first line its own previous first line.
- **Horizontal.** Read 8 cells ahead (720p 5, SD 3), then two one-poles of 1/32 per px (720p 1/16, SD 1/8).
  Minus the last field's mean (AC-coupled); dark pushes the roof outward (the sign follows S7's mirror).
- **Gain.** Band gain gN = (1.75 G + R5) x law, bar gain gS = min(RB, cap) x law, both through a 1024 x 14
  saturating product table refilled in the vertical blank.
- **Bend.** Every band edge moves: 16 / 35 / 80 virtual px at K6 25 / 50 / 100 % on bear.png (roof edges
  18 / 39 / 88). The push is clamped along the line against the roof's slope: bands pinch, never reverse.
- **Bar sag.** The bar phase moves 8 / 17 / 40 virtual lines: the rule moves, the bar / gap boundary holds,
  so the duty changes continuously along every bar (raked chevrons too); gap floor 1/8 of the period.
- **Lag.** +6 px / +13 lines at 1080; 720p -6 vpx / +18 vlines; SD -8 vpx / +13 vlines.
- **Reading.** At 100 % the cyan band swells into the head and the rules sag over it like contour lines: right
  ear and right cheek clear, left side as rule jogs. At 50 % the right side is still traceable; 25 % is a clean,
  gentle reshaping. No interior shading (the muzzle is a notch in the spire's flank).
- **Checks** (bear.png, 25 / 50 / 100 %). Pixels changed by more than 8: 13.9 / 25.6 / 46.4 % at 720p. No edge
  reversals; slope ratio at most 0.50. Band edge steps at 100 %: max 6 px per line (black input 1). Thin strips
  0 / 2 / 3 at 720p, 0 / 3 / 6 at 1080p (black 0). The bend uncovers inks the black frame does not draw (the next
  band in at the bottom centre, ring 6 rules at the top); they are the palette's own, as P12 Ascend shows them.
  With flat bands (K1 0) at 100 % the bent edges are near-horizontal lines stepping up to 18 px per line.
- **Osc.** S11 feeds the oscillator lattice through the same path, no extra gain (41 % of pixels at the defaults).

## Engine
- **Sequencer.** 48 vblank slots on one serial 20x16 shift-add multiplier with one shared negation.
  - Computes: LFO depths, exponential knob curves (2^x ROM), G = k / depth, line steps, centre-line terms,
    the P12 phase (q^2 * 823 / 256 + 6566 q), the camera law, gN, gS and R ys (divided by gN into T).
  - Refills the 1024 x 14 camera product table in the vertical blank.
- **Per line.** Virtual-line counter (mirrored by S7) and the wash terms.
- **Pixel path (18 clocks).**
  - Accumulated band coordinate, no per-pixel multiply.
  - Class ROM 256x48, floor ROM, wash x ROM, three YUV ROMs.
  - Output box delay in BRAM; its running sums resync after 8 blank samples.
- **Contracts.**
  - Generated avid (3-4 clocks after the source's, hsync parity kept).
  - One latency (C_LAT 18; v0.1.1 was 19).
  - Vblank = no avid for 1024 clocks.
  - Guarded vsync edge; field_n unused.
- **Size.** Standalone: 4,036 LUT / 2,642 FF / 1,601 CARRY / 22 EBR (full build 6,827-6,847 LC).

## Status
- **Build.** router1, `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh steeple`, 2026-12-05 (v0.2.0).

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 87.61 | 1 |
  | SD Analog | 80.55 | 1 |
  | HD HDMI | 81.19 | 40 (installed after the build; the builder passed on seed 2 at 79.80, seed 1 missed at 71.83) |
  | SD HDMI | 78.25 | 1 |
  | HD Dual | 87.67 | 12 (installed after the build; the builder's seed 1 gave 82.43) |
  | SD Dual | 86.06 | 1 |

  - 6,827-6,847 / 7,680 LC (89 %; v0.1.1 was 6,591-6,611), 22 / 32 EBR (v0.1.1: 18; the product table adds 4),
    latency 18, iceunpack OK x6.
  - out/rev_b/ron/heirloom/steeple.vmprog. scan.py: # 0 files, 0 sites. dupin: 0.
- **HD placements (orchestrator, after the build).** Screen of 75 HD HDMI routes (30 timing-clean), 16 HD Analog
  and 12 HD Dual: .heirloom_work/rb_steeple/skew/.
  - HD HDMI ships router1 seed 40 (81.19 MHz; encoder HSYNC-to-clock +1.36 ns, data <= -1.24 ns), inside the usual
    +1.0..+2.3 ns window. The builder's seed 2 sat at -0.26 ns. Five other placements were in the window (router1
    seeds 11, 15, 30, 33 and router2 seed 30).
  - HD Dual ships router1 seed 12 (87.67 MHz; HDMI-side HSYNC -2.52 ns, data <= -1.50 ns); seed 1 had only
    -0.62 ns of data margin.
  - HD Analog keeps the builder's seed 1 (HDMI-side HSYNC -1.83 ns, data <= -0.85 ns).
  - A plain rebuild gives the builder's seeds again: re-run
    `.heirloom_work/skew_tools/install.sh steeple router1 40 hd_hdmi` and
    `.heirloom_work/skew_tools/install.sh steeple router1 12 hd_dual`.
- **Model check.** imodel.py vs GHDL, 0 px: 720p dec 1 default (black input), Osc, bear K6 25 / 50 / 100 %, S7,
  S8, S9 and S10 with the bear, K5 1023 at 30 s with the bear; NTSC dec 1 with the bear (both fields); 1080i dec 2
  with the bear at K6 100 % and 25 % (both fields).
- **Regression.** Black input against v0.1.1: 0 px on every regression frame.
- **History.** v0.1.x also shaded the plain bands and the spire with the camera picture; Ron's rule is that the
  camera bends the drawing and never shows the image, so v0.2.0 removed that path. The v0.1.1 vmprog is kept in
  .heirloom_work/p4/v010_vmprogs/.
- **v0.1.1 fix.** P12 = 0 drew the default picture (a signed resize folded |q| = 512 to 0); now a slice.
  v0.1.0 was never released.
- **Hardware.** Not flashed.

## Deviations and cuts
- **Edges.** One output box: edges about 7-8 px vs the photo's 9-15.
- **Raked.** Twice the band coordinate, not parallel to the roof (parallel bars leave slivers).
  - The angle follows K1, K2 and K3.
  - At the steepest rakes the rules thin to about 3 px.
- **Camera.** Geometry only since v0.2.0. Lag +6 px / +13 lines at 1080. The left side of a centred face reads
  weaker than the right (the push is clamped one-sidedly by the roof slope). Flat bands (K1 0) at 100 % bend into
  near-horizontal lines that step up to 18 px per line. The planned extra modulation of ring pitch was dropped for
  area: the bar duty is the element modulation.
- **Split.** Extreme Split tapers the bands into wedges.
- **Shape and colour.**
  - Symmetric roof; rings 5-7 invented.
  - The wash's |x| term is a ROM; luma capped at 776.
- **Motion.** LFO periods 10-40 s (not about 6 s).
- **SD.**
  - Shows only the 4:3 photo area.
  - Line-doubled fields.
  - Rule about 2 lines at K3 100 %.
  - Camera poles 1/4 per line, 1/8 per px (the same virtual smoothing as HD); at K6 25 % more thin strips (140
    against 6) and 4-px line steps than the black-input frame.
- **Frame rate.** Motion is per field: 50 Hz moves 5/6 as fast, 24p / 25p about 2.4x slower.
- **Osc.** Row 0 uses the previous field's line counter (invisible).

## v0.2.1: stock LZX SDK rebuild (2026-12-05)

- Latency 18 -> 20 clocks: 2 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 80.48 / 78.62 / 78.63 / 85.11 MHz (analog / HDMI / dual / standalone), max 6,804 LC. Not yet flashed on the new core.
