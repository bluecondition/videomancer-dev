# Steeple — a magenta spire in nested roof-shaped bands, alternate bands cut into bars, over a cyan-to-green wash

**v0.1.1 (Heirloom photo set 2, pilot 1, 2026-12-04): built, timing-closed, NOT flashed.** Redraws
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
| 1 | Bars and rules | pitch x0.25..x4, rule 1/8 of the period, opposed scrolls, raked option | K3 S8 K5 |
| 2 | Corners (ring 0) | grow and shrink with the ascent | P12 |
| 3 | Cyan band (ring 1) | odd centre line, camera-shaded | K4 K6 |
| 4 | Lavender band (ring 2) | even centre line | K4 |
| 5 | Spire (ring 3) | slope, ascent, camera duotone | K1 P12 K6 |
| 6 | Foot triangle (ring 4) | next band in; rings 5-7 (violet, teal, green) invented | P12 K2 |
| 7 | Hue wash | x / y ramps, rotates, Dusk | K5 S10 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Pitch | Bipolar, +-8 deadband. Left: down to flat bands. Centre: photo (2.2 lines/px). Right: x3.7, needle spires. Apex stays on screen |
| K2 | Nest | Band depth x4 (one huge spire) .. x0.25 (about eight nested), scaled about the apex |
| K3 | Bars | Bar pitch x4 .. x0.25 (2..32 bars); rule stays 1/8 of the period (>= 4.2 lines at HD) |
| K4 | Split | Bipolar, +-8 deadband. Even / odd bands' centre lines offset up to +-250 px |
| K5 | Motion | 8-LFO depth, linear, default 35 %; 0 = still |
| K6 | Camera | Square law, default 100 %. BEND bulges edges and sags bars; TONE shades the plain bands. 0 = black-input picture |
| S7 | Point Up/Down | Vertical mirror into V's |
| S8 | Rungs Level/Raked | Raked = chevron bars; barred bands become diamonds |
| S9 | Count One/Two | Two spires (x folded at the quarter lines) |
| S10 | Palette Photo/Dusk | Dusk = violet / orange / olive (R<-B, G<-0.625G, B<-0.75R) |
| S11 | Source Video/Osc | Osc = lattice of the program's own ramps, 2x gain |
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
- **Cells.** 8-px luma cells in a 1-EBR line store.
- **TONE (sharp).** 1/2-per-line vertical + 1/4 horizontal slew, minus the field mean, x K6^2.
  Shades the plain rings only, so the bear reads inside the spire.
- **BEND (smooth).** 1/32-per-line vertical + two 1/16 horizontal slews (about 32-48 px x 32 lines), x K6^2.
  - Feeds the band ramp and the bar phase.
  - Peak push on bear.png: 42 virtual px at K6 100 %, 10.5 at 50 %, 3 at 25 %.
  - The drawn edge steps <= 1 px per line.
- **Osc.** Doubles both gains.

## Engine
- **Sequencer.** 46 vblank slots on one serial 20x16 shift-add multiplier with one shared negation.
  - Computes: LFO depths, exponential knob curves (2^x ROM), G = k / depth, line steps, centre-line terms,
    the P12 phase (q^2 * 823 / 256 + 6566 q), K6^2.
- **Per line.** Virtual-line counter (mirrored by S7) and the wash terms.
- **Pixel path (19 clocks).**
  - Accumulated band coordinate, no per-pixel multiply.
  - Class ROM 256x48, floor ROM, wash x ROM, three YUV ROMs.
  - Output box delay in BRAM; its running sums resync after 8 blank samples.
- **Contracts.**
  - Generated avid (3-4 clocks after the source's, hsync parity kept).
  - One latency (C_LAT 19).
  - Vblank = no avid for 1024 clocks.
  - Guarded vsync edge; field_n unused.
- **Size.** Standalone: 3,721 LUT / 2,582 FF / 1,500 CARRY / 18 EBR.

## Status
- **Build.** router2, `nohup env MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh steeple`, 2026-12-04.

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 77.80 | 2 (seed 1 missed) |
  | SD Analog | 69.72 | 1 |
  | HD HDMI | 81.08 | 37 (installed after the build; the builder's seed 1 gave 75.68) |
  | SD HDMI | 75.35 | 1 |
  | HD Dual | 88.59 | router1 seed 12 (installed after the build; the builder's router2 seed 1 gave 74.77) |
  | SD Dual | 75.30 | 1 |

  - 6,591-6,611 / 7,680 LC (86 %), 18 / 32 EBR, iceunpack OK x6.
  - out/rev_b/ron/heirloom/steeple.vmprog. scan.py: # 0 files, 0 sites.
  - HD Dual was thin from the builder (74.77 MHz), so the shipped HD Dual bitstream is router1 seed 12 from the
    placement screen (88.59 MHz): `.heirloom_work/skew_tools/install.sh steeple router1 12 hd_dual` after any rebuild.
- **HD HDMI placement (orchestrator, after the build).** The shipped HD HDMI bitstream is router2 seed 37
  (81.08 MHz; encoder HSYNC-to-clock +1.73 ns, data <= -1.10 ns), inside the usual +1.0..+2.3 ns window, installed
  with `.heirloom_work/skew_tools/install.sh steeple router2 37 hd_hdmi`. The builder's own placement (router2
  seed 1, 75.68 MHz) sat at -0.15 ns. A plain rebuild gives seed 1 again: re-run the install line. Seven of 78
  routed placements were in the window; screen data: .heirloom_work/rb_steeple/skew/.
- **Model check.** imodel.py vs GHDL 720p dec 1: 0 px on default, Osc, bear K6 25 %, P12 0, motion +10 / +30 s.
  Bear K6 100 %: 18 px differ, all in the first 9 columns (the sim's short hblank).
- **v0.1.1 fix.** P12 = 0 drew the default picture (a signed resize folded |q| = 512 to 0); now a slice.
  v0.1.0 was never released.
- **Hardware.** Not flashed.

## Deviations and cuts
- **Edges.** One output box: edges about 7-8 px vs the photo's 9-15.
- **Raked.** Twice the band coordinate, not parallel to the roof (parallel bars leave slivers).
  - The angle follows K1, K2 and K3.
  - At the steepest rakes the rules thin to about 3 px.
- **Camera.** BEND lags about 24 px right / 32 lines down. K6 25 % is faint (square law). The barred bands stay
  graphic, so the foot triangle covers the subject where it overlaps.
- **Split.** Extreme Split tapers the bands into wedges.
- **Shape and colour.**
  - Symmetric roof; rings 5-7 invented.
  - The wash's |x| term is a ROM; luma capped at 776.
- **Motion.** LFO periods 10-40 s (not about 6 s).
- **SD.**
  - Shows only the 4:3 photo area.
  - Line-doubled fields.
  - Rule about 2 lines at K3 100 %.
  - Camera BEND broader and lower (about 4.5x; 720p broader too).
- **Frame rate.** Motion is per field: 50 Hz moves 5/6 as fast, 24p / 25p about 2.4x slower.
- **Osc.** Row 0 uses the previous field's line counter (invisible).
