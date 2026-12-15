# Chicane — ink-coloured diagonal bands crossed by stepped ribbons that fall over curved edges, crescents and a yellow disc

**v0.2.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron, 2026-12-15: no per-program review;
the BRIEF's rules decide). The set's standard (K4 motion, K5 Palette, K6 Camera at 100 %, S11 default Osc), with the
old Rings knob moved to the freed S10.
| Was (v0.1.1) | Now (v0.2.0) |
|---|---|
| S10 Inks CMYK / Mono | **K5 Palette**, 10 steps: Photo (= the old CMYK) / Mono (= the old Mono, eight greys) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Motion (LFO depth, default 358) | **K4 Motion** (moved, same law and default). Kept the name, not "Speed": it is the depth of the eight fixed-period LFOs (0 = still), not a rate, and the draft keeps it |
| K4 Rings (knob, default 512) | **S10 Rings Photo / Wide**: Photo = the old knob at 512 (1x, the default picture unchanged), Wide = the old knob at 800 (1.94x, the value the Wide Bends preset used): the right-hand fall leaves the frame so the upper ribbon steps out to the right edge, the checker arc moves to x ~1140, the crescents reach x ~860 and the lens doubles. The value goes through the knob's own glide (slot 3, `s_g4`) and the ring-radius LFO still rides on it at both settings; default Photo. Not a pair (pairs.txt has no chicane line) and not a fold (no other control sweeps the radius), so the BRIEF's two-way switch |
| K6 Camera, default 1023 | unchanged |
| S11 Source, default Video | **S11 Source, default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the Osc lattice no longer lurches every 256 fields (same drift speed; `s_ot` has no other use) |

**Presets.** Night Ink: S10 Inks Mono -> **K5 154** (Mono, step 1's centre). Diamond Run: K4 Rings 700 -> **S10
Wide** (nearer 800 than 512). Wide Bends: K4 Rings 800 -> **S10 Wide** (exact). No preset set K5 Motion, so none
moves to K4. All six follow the new defaults otherwise (Palette Photo, Rings Photo, Source Osc: no preset set S11).

**The shared palette steps (2..9)** are the yolk v0.4.0 block: `C_KPAL` (512 x 16, 2 EBR) from the `kpal_snippet`
pasted unchanged into `chicane.py`, emitted with `post13` (luma 13/16 comes after it), read between the compose
(stage 10) and the output conditioning as stages 11..14 (address, table, fabric copy, select). They recolour the
finished Photo (CMYK) picture by tone and warm / cool (yellow and light grey, nearly the same luma, stay apart by
warm / cool). The program's own palette ROM is addressed by a scalar index, but 8 more palettes there would cost
far more than 2 EBR, so the shared steps use the standard block. K5 is decoded as in yolk (`s_k5p` = knob x 10,
step = bits 13..10, eighth-step hysteresis, both ends excepted; the default label is index 0, so no load-time index
rule). Black off the generated avid; the chroma box's snap-back history now follows the stage-14 avid.
**Latency 20 -> 24** in every mode (`C_LAT` 17 -> 21 for the syncs and the generated avid, the 3 IO-align pad stages
kept, `processing_delay_clks` 24).
Cost (standalone synthesis against HEAD): LUT 3825 -> 3887 (+62), DFF 2724 -> 2901 (+177), CARRY 1427 -> 1453
(+26), EBR 9 -> 11. `emulate_transparency` 0.
Build (stock flow, router1, 8 configs): HD Analog 85.94 / HD HDMI 89.59 / HD Dual 82.58 / HD Standalone 89.96 MHz,
SD Analog 85.44 / SD HDMI 92.58 / SD Dual 80.06 / SD Standalone 86.29 MHz; 6,724-6,927 LC (88-90 %), 11 EBR on
HD Analog (15 on SD Dual). SD Standalone took 358 s: seed 1 was killed at 300 s and the stock fallback seed 2
routed it (the core's own `sync_out_gen` self-add, CLAUDE.md); every other config on seed 1. iceunpack OK x8;
`program_config.bin` identical to a fresh converter run. The v0.1.0 skew-screened HD placements (seeds 10 / 14,
installed by hand) are gone with the stock rebuild, as they already were in v0.1.1. vmprog
`out/rev_b/ron/heirloom/chicane.vmprog` (592,273 bytes); v0.1.1 archived as
`out/rev_b/ron/_archive/heirloom_2026-12-15/chicane_v0.1.1.vmprog`.

**v0.1.0 (Heirloom photo set 2, program 3, 2026-12-04): built, timing-closed, NOT flashed.** Redraws
photos/WIN_20221124_23_23_55_Pro.jpg (1920 x 1080, the whole canvas). Presets are hand-written placeholders.
Design: programs/ron/heirloom/PLAN2.md, section 8. Working files: .heirloom_work/rb_chicane/ (notes.md).

## Reading of the photo (photo px)
- **Mechanism.** Separately quantized terms summed mod 8 through the cyclic palette white, cyan, magenta,
  yellow, black, dark / mid / light grey. Checkerboards are where two terms' edges cross.
- **Diagonal.** Folded V ramp (valley (0, 600) to (1950, 0), gains 1 : 35/32), about 290 px per level along a
  row, 89 to 112 lines per level down the frame (Y^2 and XY terms). Clipped at 7.2 levels: the clip plateau
  is the yellow disc.
- **Ribbons.** Tents 6 levels high (W C M Y K Y M C W), 15.7 lines per level, along a stepped track: bends at
  522 + 480 k, climb 0.13, drop 0.50 lines/px. Two ribbons, 270-295 lines apart (lower 1.12x steeper).
- **Falls.** Each ribbon falls over a curved edge x = X - k (y - 781)^2 (X = 1883 right, 748 checker arc),
  30.75 px per level.
- **Crescents.** Parabolic bowl left of x = 605, inside the lower ribbon's corner. **Lens:** +1 level inside
  |x - 1441| / 69 + ((y - 777) / 170)^2 < 1.
- **Agreement.** 83.4 % of pixels on the same level (float prototype and integer model).

## What it does
- Per-pixel accumulators (no per-pixel multiply) for the diagonal, both track terms, the fall, crescent and
  lens coordinates; a per-line engine computes the next line's ring, lens and diagonal terms.
- index = 8 (qd + max(u1, u2) + qc + ql) + camera + palette LFO, mod 128 eighths, into a 512-entry palette ROM
  (CMYK / Mono x Cycle / Bounce x 16 levels x 8 eighths, lerped).
- Output: chroma [1 2 2 2 2 2 2 2 1]/16 (block-RAM ring, per-line resync), luma [1 2 1]/4 and x 13/16, blanking gate.

## Elements
| # | Element | Here | Controls |
|---|---|---|---|
| 1 | Diagonal bands | folded, clipped ramp; density and tilt; slides along its normal | K1 K2 K5 |
| 2 | Ribbons | tents along the stepped track; height, step, wave, track run | P12 K3 S7 K5 |
| 3 | Falls and crescents | radius about (330, 781), round or chevron, centre wanders | K4 S8 K5 |
| 4 | Disc | the diagonal's clip plateau; K1 pivots on its edge so it keeps its colour | K1 K2 |
| 5 | Lens | scales with the rings, diamond option, drifts | K4 S8 K5 |
| 6 | Checker zones | where term edges cross; palette rotates; bounce folds | S9 S10 K5 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Bands | Diagonal density 0.25x .. 4x (exponential), pivot at the disc's edge |
| K2 | Tilt | Bipolar, +-8 deadband: band slope -0.7 .. 0.3 (photo) .. 1.3 lines/px |
| K3 | Steps | Track step height, square law: 0 straight ribbons .. photo .. 4x zigzag |
| K4 | Rings | Fall / crescent / lens radius 0.31x .. 3.3x (exponential) |
| K5 | Motion | 8-LFO depth, default 35 %; 0 = still |
| K6 | Camera | Square law, default 100 %: camera luma (AC-coupled) added in eighths of a level. 0 = black-input picture |
| S7 | Track Chicane/Wave | Wave = symmetric zigzag at twice the frequency, no descent |
| S8 | Arcs Round/Diamond | Falls and crescents become straight chevrons (16 \|w\| for w^2 / 32: they lean more than the arcs near the centre row, less further out), nested chevron crescents, a diamond lens (8 \|w\|); 23.6 % of pixels change |
| S9 | Stairs Cycle/Bounce | Staircase folds 0..7..0 |
| S10 | Inks CMYK/Mono | Eight greys |
| S11 | Source Video/Osc | Osc = triangle lattice, 2x gain |
| P12 | Cliff | Tent height, continuous: 2 levels (one stripe) .. 6 (photo) .. 25 (three cycles) |

**Presets:** Photo, Racetrack, Night Ink, Diamond Run, Bounce, Wide Bends.

## Motion
- Parabolic-sine LFOs, phase 0 at power-up (the first frame is the photo); figure-8 for wander and lens.
- Added in the knob domain, clamped. Periods at 59.94 fields/s.

| LFO | Target | Period | At K5 358 | At K5 1023 |
|---|---|---|---|---|
| 0 | Palette offset | 40.5 s | +-0.35 level | +-1 level |
| 1 | Band slide | 29.5 s | +-0.7 level | +-2 levels |
| 2 | Track run | 24.8 s | +-179 px | +-512 px |
| 3 | Steps (K3) | 19.2 s | +-90 counts | +-256 |
| 4 | Cliff (P12) | 17.1 s | +-45 counts | +-128 |
| 5 | Ring radius (K4) | 14.0 s | +-45 counts | +-128 |
| 6 | Ring-centre wander | 11.2 s | +-90 px / +-45 lines | +-256 / +-128 |
| 7 | Lens drift | 10.4 s | +-90 px / +-45 lines | +-256 / +-128 |

The palette offset moves in eighths of a level through the lerped palette, so between whole levels the inks pass
through in-between colours (cyan to blue to magenta, yellow to olive to black).

## Video
- 8-px luma cells in a 1-EBR line store, vertical slew 1/8 per line, horizontal 1/8 per px, minus the
  previous field's mean, x K6^2 / 8 (Osc / 4), in eighths of a level.
- On bear.png: about +3 / -2 levels at K6 100 %, soft washes at 50 %, faint tints at 25 %.
- The camera is a term of the level sum, so the picture appears as ink contours woven through the ribbons; there
  is no separate edge bend in this program.

## Engine
- **Sequencer.** 61 vblank slots on one serial 20x16 multiplier (glide, LFOs, exponential curves, field
  constants, K6^2, mean); the same multiplier runs a 13-slot per-line engine during the line.
- **Pixel path.** 17 clocks (C_LAT 17), palette ROM 512 x 30.
- **Contracts.** Generated avid (parity kept), one latency, vblank = no avid for 1024 clocks, guarded vsync
  edge, field_n unused, engines started per field.
- **Size.** Standalone 3,830 LUT / 2,622 FF / 9 EBR.

## Status
- **Build.** router1, `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh chicane`, 2026-12-04.

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 89.29 | 10 (installed after the build; the builder's seed 1 gave 77.44) |
  | SD Analog | 83.61 | 1 |
  | HD HDMI | 88.79 | 14 (installed after the build; the builder's seed 1 gave 84.41) |
  | SD HDMI | 86.37 | 1 |
  | HD Dual | 90.46 | 10 (installed after the build; the builder's seed 1 gave 80.15) |
  | SD Dual | 86.71 | 1 |

  - 6,732-6,770 / 7,680 LC (88 %), 9 / 32 EBR, iceunpack OK x6.
  - out/rev_b/ron/heirloom/chicane.vmprog. scan.py: # 0 files, 0 sites. dupin: 0.
- **HD placements (orchestrator, after the build).** All three HD bitstreams are router1 placements from the
  screen (.heirloom_work/rb_chicane/skew/). A plain rebuild gives seed 1 again: re-run the three install lines.
  - HD HDMI: seed 14 (88.79 MHz; encoder HSYNC-to-clock +0.99 ns, data <= -1.03 ns), at the edge of the usual
    +1.0..+2.3 ns window; no placement of 79 routed (router1 + router2, seeds 1-40) fell inside it. The builder's
    seed 1 sat at +0.71 ns. `.heirloom_work/skew_tools/install.sh chicane router1 14 hd_hdmi`. If HD HDMI shows
    thin full-width colour lines, screen more seeds (`.setwave3_work/xscreen.sh chicane 41 100`).
  - HD Analog: seed 10 (89.29 MHz) for timing margin; the rework build's seed 1 routed at 77.44.
    `.heirloom_work/skew_tools/install.sh chicane router1 10 hd_analog`
  - HD Dual: seed 10 (90.46 MHz) for timing margin; seed 1 routed at 80.15.
    `.heirloom_work/skew_tools/install.sh chicane router1 10 hd_dual`
- **Model check.** imodel.py vs GHDL: 0 px on default, Osc, bear K6 25 / 50 / 100 %, P12 0 / 100, S7-S10,
  motion 10 / 30 s, K5 1023 at 10 / 20 / 30 s (720p dec 1), NTSC and 1080i (both fields); S8 Diamond re-checked
  after the rework (0 px).
- **Review rework.** The first build's Diamond law (8 |w|) changed 6.5 % of pixels and read as the same picture;
  it is now 16 |w| on the falls and crescents (one shift amount).
- **Hardware.** Not flashed.

## Deviations and cuts
- **Fit.** 83.4 % level agreement; the checker cells past the right arc are not modelled; no sawtooth jitter.
- **Model.** Separately rounded terms summed mod 8 (that is what makes the checkerboards), not one 12-bit field.
  The ribbons are tents 6 levels high, not one-cycle cliffs; the "rings" are the ribbons falling over curved arcs
  plus a crescent bowl, not ellipses.
- **Edges.** Softer than the photo (required output filter).
- **Camera.** Eighths, not whole-level contours (whole levels left K6 dead below about 40 %); vertical slew 1/8
  per line (1/4 left jagged contours). K6 25 % is faint.
- **Ranges.** K4 0.31x..3.3x (thin-band rule); P12 0 % keeps one stripe per ribbon so K3, K4 and S7 stay alive;
  motion spans below +-1 period (at a full period the photo was gone within 10 s).
- **Tent height.** 1/256 level under the whole level (a whole-level peak draws a 1-px ridge line).
- **SD.** Centre 4:3 only: loses the outer crescent edge and the whole right arc fall. Line-doubled fields.
  Camera smoothing 2x broader horizontally, 4.4x vertically (720p 1.5x).
- **Frame rate.** Motion is per field: 50 Hz moves 5/6 as fast, 24p / 25p about 2.4x slower.

## v0.1.1: stock LZX SDK rebuild (2026-12-05)

- Latency 17 -> 20 clocks: 3 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 91.72 / 81.10 / 82.91 / 88.70 MHz (analog / HDMI / dual / standalone), max 6,742 LC. Not yet flashed on the new core.
