# Kikuchi: a crystal's diffraction bands

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **K5 Length zooms smoothly** (kikuchi.py EXPV / LKP): the exponent keeps its 16 fraction bits and the exponential table is read with a linear
  interpolation (the sine's own look-up, now shared by both). L moves 0.06 to 0.3 % at a time instead of 1.09 %. L is 595 at the default as before
  (298 .. 1684 at the ends, 301 .. 1685 before). K3 still rounds to a table step, so its values are unchanged.
- **P12 Order gives more above 60 %** (kikuchi.py WIDTH_LATE): planes 17 to 24, the ones that open above the power-up place, have their own widths, 0.40 rising to
  1.10 of the main bands' (all 0.30 before), in both lattices. Planes 0 to 16 as before, so the power-up picture stays. The band strengths are unchanged.
- **Thinner outlines on SD** (kikuchi.vhd p_pix, stages 8 and 9, s_sd): three samples across instead of four, and only this row's vertical step.
- **Top edge** (p_src, s_fln / s_fl): the first active line takes each camera cell as it is; the store no longer carries the last field's bottom line into the top rows.
  carry.py: 1 row now.
- **Same speed in every format** (1080p30 is the reference): the engine scales the spin and both wobbles through SCL by 4 / 5 / 8 / 10 eighths at 60 / 50 / 30 / 24-25 fields a
  second; the Osc drift counts the same eighths (s_ot, 14 bits). 1080p30 keeps its steps.
- Preset Init comes first.
- Microprogram 507 of 512 words. To make room: one look-up for sine and exponential, shorter absolute values and clamps; every register that is not L is bit for bit the same
  (24 random knob sets through both emulators).
- Timing: the clamp of each band's X to the screen is worked out beside the difference, not behind it (m1_xs, c_xn); same values.
- Size 6,385 cells, 26 RAM (HD Analog); HD Dual 6,498 cells, 27 RAM. Fmax HD Analog 90.5 / 88.2 / 90.1 MHz, HD Dual 82.8 / 90.9 / 85.8 MHz (seeds 1 / 2 / 3).
  Latency check PASS, 24.

Everything further down is of the versions before.

v0.1.0 built 2026-12-04, not flashed. Patchbay set, from the 2026-12 concept slate (Ron picked it from the concept
renders; .ideas_work/out/b_kikuchi_*.png are the target). Presets are hand-written.

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 90.47, SD Analog 89.96, HD HDMI 95.75, SD HDMI 91.22, HD Dual 82.77, SD Dual 87.16, HD Standalone 90.64, SD Standalone 88.51; HD HDMI HSYNC -2.04 ns.

## The patch

    sequencer (per-field microcode) -> crystal orientation M = Rz(spin) Rx(tilt x + wobble 1) Ry(tilt y + wobble 2)
                      applied to 25 plane normals stored pre-rotated to the home view ([111] cubic / c axis hex)
    25 rotated ramps, one per plane of atoms: d = n . (x - cx, y - cy, L), in virtual 1080-line pixels
    each ramp -> window comparator pair: core |d| < s |r| and band |d| < 2 s |r|
                      (s = Voltage x family width x opening; |r| = the ray length, so windows widen toward the corners)
                      the 12 finest planes have the band window only
    comparators -> mixer (the 3 primary planes' cores, and the hexagonal basal plane's, at double gain)
    camera luma - 64 -> 8-px box -> vertical slew (1/4 a line) -> two horizontal slews (1/8 a px) -> x K6
                      -> four-level quantiser (a short ramp between levels) -> x 1.5 sum steps -> mixer
    mixer (the sum) -> edge keyer: range of the sum over 4 px across + its step to the row above -> key
    sum -> colourizer (64 stops a table, quarter steps interpolate the anti-aliased edges):
                      Hot (black, indigo, magenta, orange, yellow, white, blue-white), Cold, Paper, Paper cold
    colourizer x (1 - key) -> output conditioning (chroma 9-tap, luma [1 2 1], luma 13/16, blanking gate)

## What it draws

A Kikuchi pattern: indigo, magenta and orange bands cross the whole screen and meet in a six-fold star left of
centre that climbs through yellow and white to blue-white, with smaller stars near the edges; every pane is
leaded with a dark keyed line. All 25 bands belong to one rigid cubic crystal seen near [111], so they cross only
at its symmetry directions. The crystal spins slowly about the view axis (one turn in about 90 s at the default
Speed) while two tilt wobbles (+-0.06 rad over 23 s and 37 s) walk the stars across the screen.

## Controls

| Control | Module | What it does |
|---|---|---|
| K1 Tilt X | sequencer | tips the crystal +-0.5 rad about the horizontal axis: every star slides up or down. Default centre |
| K2 Tilt Y | sequencer | tips it +-0.5 rad about the vertical axis: every star slides sideways. Default centre |
| K3 Voltage | window comparators | band width s = 0.085 .. 0.012 (exponential): 0 % = wide glass bands tiling the screen, 39 % (default) = 0.04, 100 % = a hairline web |
| K4 Speed | sequencer | bipolar spin with a +-24-count deadband (still at the centre), either way, up to about a turn in 2 s; default 647 = a turn in ~90 s. The wobbles never stop |
| K5 Length | ramps (camera length L) | L = 300 .. 1697 virtual px (exponential; 600 at the default 40 %): short = wide angle, many small stars; long = one big star and its ribbons |
| K6 Camera | camera gain | how many steps the camera adds to the sum: 0 .. 4 levels (x 1.5 sum steps each). 0 % = exactly the black-input picture. Default 100 % |
| S7 Draw | keyer / colourizer | Bands / Lines (only the keyer output: the web as bright wire coloured by the sum on a navy ground) |
| S8 Lattice | ramp normals | Cubic (stars of six, eight and twelve points) / Hexagonal (a twelve-point star on the c axis) |
| S9 Colourizer | colourizer | Hot (indigo, magenta, orange) / Cold (blue, cyan, pink) |
| S10 Film | colourizer | Positive / Negative (the bands as ink on a beige paper ground: its own two tables) |
| S11 Source | camera input | Video / Osc (the shell's drifting triangle lattice through the same quantiser: terraced diamonds under the web) |
| P12 Order | window comparators | planes open one at a time, each from zero width: the 3 primary bands at 0 %, 16 at the default 59 %, all 25 at 100 %, the last eight wider and wider |

All knobs glide 1/8 of the gap a field (resting within 1.5 counts); the first field after loading takes them whole.
Presets: Init, Kikuchi (the same as Init), Leaded Glass, Hairline Web, Hex Star, Blueprint, Terraces.

## Video

The camera's luma (8-bit, minus 64, so dark fur and shadows sit at level 0) is averaged over 8-px cells, slewed
down the screen per cell and across by two one-pole filters, scaled by K6 (fixed gain, no auto-level) and quantised
to four levels with a ramp of 1/16 of a level between them. Each level adds 1.5 steps to the mixer's sum, so the
keyer outlines the tones and the colourizer paints them like any other pane; the bands never bend to the picture.
At the defaults the bear and the selfie figures are recognisable under the web. Osc substitutes the shell's
drifting diamond lattice at the same gain (about 2.4 times a typical camera level: big terraced diamonds).

## Engine

- Per field: Hardline flute's microcoded engine (37-bit accumulator, 256 x 32 register file, serial 18 x 18
  multiplier, 499-word microprogram, about 121,000 clocks), started at every vblank zone, writing the idle bank of a
  two-bank plane table: knob glides, spin and wobble angles, sin/cos from a table, 9 products a plane to rotate the
  ROM normals, |n0| clamped (a slope cap), then per plane xc0 (Q8), dxc = x step per row (Q16, by division),
  q = half-width per unit ray length (Q14, 0 = closed) and f (a corner factor that keeps shallow bands straight).
- Per line (one line ahead, into the idle bank of a two-bank 2048 x 12 slope buffer): Y^2 + L^2 and a bit-serial
  square root, then 28 slots of 16 clocks: xc = xc0 + row dxc (serial multiply), X clamped to the screen,
  R = alpha max(f X, c) + beta min, hx = R q (serial multiply), four edges (band +-2 hx, core +-hx) each a linear
  coverage ramp of 2^k px (k from |dxc|: how far the edge travels a row) written as +g and -g slope deposits through
  a pipelined read-modify-write; deposits left of the screen go to the line-start registers. About 475 clocks a
  line, inside every raster (SD 858, simulator 784).
- Per pixel: slope += buffer[x] (the word is cleared after reading), sum += slope (Q6.6), + the camera, keyer
  (4-px range and the step to the row above from a half-resolution line store; none on the top row), 256 x 30
  colour RAM, blend, output conditioning. 20 clocks latency in all modes; generated parity-locked avid.
- Geometry in virtual 1080-line pixels from the timing ID: 720p and 1080 show the same frame, SD 4:3 shows its
  centre 1440 x 1080 at true angles.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 19 (HSYNC +1.98 ns, data <= -0.61 ns, 75.38 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh kikuchi router2 19 hd_hdmi. Screen data: .heirloom_work/rb_kikuchi/skew/.
- **Shipped HD placements (orchestrator, 2026-12-04).** HD HDMI router2 seed 19 is one of three in-window placements in 194 routes (router1 + router2, seeds 1-100; the others are router2 seed 82 at +1.02 / -0.99 ns, 75.98 MHz, and seed 83 at 74.25 MHz); its timing margin is thin (75.38 MHz). HD Analog re-placed router1 seed 16 (79.63 MHz, was router2 seed 3 at 76.21) and HD Dual router1 seed 5 (84.58 MHz, was router2 seed 5 at 77.68) for timing margin. A plain rebuild gives the builder's placements again: re-run `.heirloom_work/skew_tools/install.sh kikuchi router1 16 hd_analog` and `... router1 5 hd_dual`.

Built 2026-12-04 through the shared queue, router2 (the builder default), MAKE_TIMEOUT 900. Post-route Fmax
(the builder's last "Max frequency" line per config):

| Config | Seed | Fmax (MHz) | Target |
|---|---|---|---|
| HD Analog | 3 | 76.21 | 74.25 |
| HD HDMI | 4 | 75.67 | 74.25 |
| HD Dual | 5 | 77.68 | 74.25 |
| SD Analog | 1 | 73.56 | 27 |
| SD HDMI | 2 (seed 1 stalled the router) | 76.06 | 27 |
| SD Dual | 2 (seed 1 stalled the router) | 76.23 | 27 |

The HD configs closed only on seeds 3-5 (seeds 1-2 missed): margins are thin and run-marginal under router2.
6703-6716 of 7680 LC (87 %), 26 of 32 block RAMs, all six bitstreams unpack. vmprog:
out/rev_b/ron/patchbay/kikuchi.vmprog. Verification: the GHDL renders at 720p60, 1080p29.97 (dec 1), NTSC
(dec 1, both fields), 1080i59.94 (dec 2, both fields) and a motion pair 30 fields apart all match the integer
model (.patchbay_work/rb_kikuchi/imodel.py) at 0 differing pixels on black input (offset by the tester's capture
window, which starts 4 clocks before the generated avid); the camera path matches it to within a few pixels.

Rebuild: `./build_set.sh patchbay kikuchi`

## Cut / deviations

- No sub-pixel split of the edge ramps (the plan's cut 2): ramps start on whole pixels; edges that move less than
  1.33 px a row are 1-px steps softened only by the output conditioning.
- Camera: one level = 1.5 sum steps (the spec's fallback: at 1 step a level the bear did not read under the
  default web), fixed offset 64 and gain, capped at 4 levels. Default Order stays at 16 planes.
- Osc at the camera's gain (the lattice itself spans about 2.4 times a typical camera level).
- Negative's paper ground is a warmer beige than the concept's cream (the output's 13/16 luma greys a pale cream);
  Lines' ground is navy plus 1/8 of the sum's colour.
- Nothing else cut: corner widening, both keyer directions, the full hexagonal lattice and all 25 planes are in.
