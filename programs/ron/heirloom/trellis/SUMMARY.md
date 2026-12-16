# Trellis — summary

**v0.2.0 (2026-12-15): uniform Heirloom controls, not flashed.** Trellis was the one Heirloom program with no
camera (K6 Hue, no Source switch); Ron 12-13: "bring the odd ones into line". It now reads data_in, so it is a
**processing** program (blanking gate and the generated, parity-locked avid were already there).
| Was (v0.1.0) | Now (v0.2.0) |
|---|---|
| K4 Width (knob) | **S8 Width** Fine / Bold: the old knob at 100 (the default, threshold +322: hairlines) / at 512 (+64: half duty, the README's "centre") |
| K5 Speed | **K4 Speed** (same law) |
| (none) | **K5 Palette** (10 steps): Photo / **Negative** (= the old S8) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| K6 Hue | **K6 Camera** (default 100 %). The hue is **frozen at its default 0** (a pure colour turn the palette steps replace; bulk rule 2): the rotation stage became one bit-exact x127/128 stage (checked over -512..511) |
| S8 Negative | K5 step 1 |
| S11 Stripes Vertical / Diagonal | **S11 Source** Video / Osc (default Osc). The diagonal grating **rides on S7 Mirror** (Mirror On = reflected right half + diagonal stripes, i.e. chevrons). No slot was left for it; the only preset with Diagonal (Deep Fold) also had Mirror on, so all four presets keep their switch looks. Flagged for Ron |
| S7 Mirror, S9 Grating, S10 Edges, P12 Warp | unchanged |

**The camera** (front end copied from yolk: (luma >> 2) - 16 clipped at 0, or the Osc 2-D triangle lattice with
the 11-bit drift counter) is a second FM input to trellis's own oscillators, never a layer: luma x K6 (one split
9 x 10 multiply per pixel) is added to the band row phase (white at 100 % = 0.86 of a band), half of it to the
lattice row phase, and luma x K6 / 1024 to the green column field (the columns swell where it is bright). Bright
areas lift the bands and lattice rows and fatten the columns, so the subject is drawn as bends in the lines. Video:
black = no bend. Osc: centred on its mean (110), 3 x 2 periods per screen (increments from the measured width /
height by the vblank divider, like trellis's own pattern; SD therefore shows the same 3 x 2 tiling, slightly taller
diamonds on 4:3). The camera is boxed over 4 pixels on the write side into a 2048 x 8 line buffer (4 EBR) and read
back on the same line at the drawing's own column (retraced with Mirror, so the mirrored half mirrors the camera
too); the read is 1-2 clocks after the write and only inside the generated avid, so the RAM carries `no_rw_check`
(no emulation logic). K6 at 0 gives the v0.1.0 picture bit-exactly (hue 0).

**Presets**: K4 = old K5; K5 = 0, or 154 for Line Screen (had Negative on); K6 dropped from all four presets (their
values were Hue settings, meaningless as Camera), so every preset opens at Camera 100 % on Osc like the rest of the
set (K6 0 still gives the v0.1.0 picture by hand); S8 Width nearest: Reference 100 -> Fine, Test Card 400 -> Bold, Deep Fold 300 -> Fine, Line Screen
500 -> Bold; S11 = Osc for all. Re-dial: Test Card (a little bolder), Deep Fold (thinner shapes, its hue 700 gone).

**Latency 21 -> 24** in every mode (+1 camera stage 4b, -2 hue stages, +4 K5 palette stages);
`processing_delay_clks = 24` (was 0, synthesis). New build hook `trellis.py` (the K5 snippet, unchanged) writes
`trellis_pkg.vhd` (C_KPAL, no 13/16 luma scale after it: post13 False).
Cost (standalone synthesis, vs v0.1.0): LUT 3,496 -> 3,137 (-359: the hue multipliers), FF 2,096 -> 2,280 (+184),
carry 1,235 -> 1,293, RAM 13 -> 18 (-1 hue ROM, +4 line buffer, +2 C_KPAL); dupin 0; emulate_transparency 0.
Build (stock flow, router1, 8 configs, all seed 1): HD Analog 98.39 / HD HDMI 99.69 / HD Dual 98.66 / HD Standalone
99.24 MHz, SD 98.52 / 96.92 / 95.68 / 100.18; 5,524-5,755 LC (72-75 %), 18 EBR on HD Analog (22 on SD Dual).
HD HDMI line-risk reading (record only): router1 s1 99.7 MHz | HDMI hs-clk +0.16, data -2.37..-0.56 | analog
hs-clk -0.38, data -0.38..+1.12. Vmprog `out/rev_b/ron/heirloom/trellis.vmprog` (v0.1.0 archived in
`out/rev_b/ron/_archive/heirloom_2026-12-15/trellis_v0.1.0.vmprog`).
Note: `.heirloom_work/uniformity/apply/synth_check.sh` can't elaborate trellis (it instantiates the SDK
`video_timing_generator`); `.heirloom_work/uniformity/rollout/trellis_work/synth_check_vt.sh` adds those files.

**What**: three-oscillator RGB synth reproducing a reference analog-synth still
(pink FM-bent bands, green tapered columns, blue lens lattice with
grating-filled holes).  v0.1.0 was a synthesis program; v0.2.0 adds the camera (processing).

**Status**: v0.1.0 built 2026-10-16, 6/6 seed 1 (HD Analog 85.2, HD HDMI 83.9,
HD Dual 92.2 MHz; ~5980 LC = 78%; 13 EBR), not flashed.  Presets placeholders.

**Design notes**
- Fields in signed 10-bit units (+-511); threshold t = 384 - Width*0.625 (v0.2.0: Width 100 / 512 on S8)
  (+384 hairlines .. -255 fat); soft knee spans 512 units, hard spans 64.
- Warp (P12, glided g): PM depth = g*3 (phase units, +-1.5 cycles at full),
  lens pinch a = g*3/8 /256 (0 .. 1.5), taper amplitude A = g/2 (ramp from
  -A at the top row to +A at the bottom).
- Speed: deadband +-14 about 512, velocity = spd^2/16 phase units per field;
  bands x2, modulator x1, columns -x1, lattice x -x1.5 / y x0.5, stripes x4.
- Hue (v0.1.0; frozen at 0 since v0.2.0): K6 top 8 bits index the sine ROM (sin, cos at +64), 8-bit cos/sin
  split into 4-bit hi/lo partials; U' = (U c - V s) >> 7.
- Colour ROMs: BT.601 at 0.8 gain, per gun (Y, Cb, Cr)/256 coefficients
  R (210, -121, 360), G (413, -238, -301), B (80, 360, -58); white Y = 764.
- Hardware convention: data_out.u carries Cr, data_out.v carries Cb.
- Line constants (band/lattice row phase, taper) latch on the generated
  avid's rise, not hsync: SD's front porch is shorter than the 21-stage
  pipeline.
