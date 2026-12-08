DICHROIC v0.1.0 (Acetate #4): timing-closed, all 8 configs built; never flashed
programs/ron/acetate/dichroic/   vmprog: out/rev_b/ron/acetate/dichroic.vmprog
Rebuild: ./build_set.sh acetate dichroic   ([firmware] seed = 3 in the TOML, for the HD HDMI HSYNC skew)

WHAT IT DRAWS
Rows of dichroic-glass slats on a light table, filling the frame, turning in a slow travelling wave. Each slat's
colour is its angle (Magenta / Green coating: magenta face on, through salmon and gold to pale stems edge-on), with
a thin darker edge strip where a slat tips past the eye. Where two slats overlap, the colours multiply as filters.
P12 Twist turns each slat along its length: at 0 % the slats are rigid bands coloured only by the eye's slant; at
100 % every slat is a rainbow helix and the neighbours' turns line up into a lattice of lenses.

CONTROLS
K1  Angle     how far the wave turns the slats (22 .. 172 deg): a gentle rock .. slats rolling through every colour
K2  Waves     how many waves run down the rows at once (0.2 .. 2.5)
K3  Slats     8 .. 42 slats (exponential)
K4  Coating   Magenta/Green, Cyan/Red, Gold/Blue, Rainbow (four zones, ends included; the label index is decoded)
K5  Wave      bipolar speed and direction of the wave; still in the centre deadband; default about 13 s a cycle
K6  Camera    how far the picture turns the slats (default 100 %; 0 = the wave alone)
S7  Glide     On: Angle, Slats and Twist ease 1/8 of the way per field; Off: no easing
S8  Shape     Rows / Columns (the same slats turned 90 deg)
S9  Light     Transmit (density on the white table) / Reflect (the complement, glowing on black)
S10 Edge      Clean / Leaded (dark lead lines at the slat edges)
S11 Source    Video / Osc (a slow diagonal triangle wave replaces the camera)
P12 Twist     rigid slats .. every slat a rainbow helix (default 40 %)

CAMERA
Luma is filtered with a one-pole across the line, gathered into 8-px cells (with a vertical slew in a 256-cell
store), scaled by K6 and a signal-present flag, then filtered once more. It blends each slat's angle toward the
picture's (bright = face on), so the subject shows as colour bends across the slats. A black input sets the flag
low, which gives the clean wave picture. Renders: camera.png (bear and selfie at K6 25 / 50 / 100; decimated sims
show only the top-left quadrant).

ENGINE
- Per field: an FSM sequencer at vblank with one serial 20x16 multiplier, operands picked by a registered 5-bit
  code. It computes the camera mix, angle amplitude, wave phase (real time, per timing ID), slat count / pitch,
  twist steps, edge steepness, a 64-entry slat table (quarter-sine ROM, incremental phase), and the coating table
  (64 knots x 8 lerp into two RAM copies).
- Per pixel, a 30-stage path:
  - slat coordinate q per line, distance rl and twist tx per pixel (swapped for Columns);
  - the two nearest slats' window from a slab ROM, with an edge strip set by a shifted width;
  - coating RAM by log-cos index, density summed in quarter-pixel weights, three exp ROMs with the colour matrix
    folded in;
  - lead keyer, [1 2 1] output conditioning, luma 13/16, blanking gate.
- Generated parity-locked avid (bouquet shell). processing_delay_clks 40.

STATUS
Built with the stock flow (build_queue.sh -> build_set.sh), [firmware] seed = 3 on all 8 configs:
  HD Analog 83.08 MHz, LC 7195, EBR 24      SD Analog 76.17, LC 7352, EBR 25
  HD HDMI   84.21,     LC 7210, EBR 24      SD HDMI   86.71, LC 7270, EBR 27
  HD Dual   80.08,     LC 7345, EBR 25      SD Dual   78.50, LC 7463, EBR 28
  HD Standalone 79.56, LC 7166, EBR 24      SD Standalone 79.39, LC 7332, EBR 27
HD HDMI pin skew (HSYNC vs clock): seed 1 -0.43 ns, 2 +0.02, 3 +0.89 (data -2.37..-1.09), 4 +0.31, 5 -0.80; seed 3
pinned for that reason (seed 1 also closed all 8 configs: HD 77.3-84.0 MHz).
Seed spread measured after the timing work: 4 HD configs x seeds 1-3 = 76.4 .. 86.8 MHz, all passing.
RTL vs integer model (imodel.py) is bit-exact (0 px):
- 720p dec 1 defaults; 1080p2997 dec 1 defaults;
- 720p dec 2 with K4 0 / 1023, the motion pair (K5 100 %, fields 3 and 7), Columns + K5 200 + P12 900;
- NTSC dec 1 and 1080i5994 dec 2, compared per field (the tester stacks the two fields).
Checks: scan.py 0 sites; dupin {} (clean); check.sh synth front-end 0; TOML pre-check OK (6 presets); thincheck
0 runs at default, P12 0 and P12 100 (fields 1 / 40 / 90).

CUT / DEVIATIONS
- The ONE restructure was used: Louver-only. The first full synthesis of the Fan design came to about 9,970 LC
  (the probe had projected 6,775). Cut: Fan (the default hero), the hub, the rose window / rings, and the glint.
  S8 became Shape Rows / Columns. The default is therefore Louver rows, not the radiating Fan of the concept hero.
- The camera term lands 2 px later than the model's alignment (timing split; invisible).
- SD: same picture in virtual 1080-line coordinates; on 4:3 SD the frame shows the centre 1440 of 1920 virtual
  px (slats stay the same height). 1080i draws the full picture per field.

HW UNKNOWNS
- Never flashed.
- Thin LC headroom: 94-97 % (SD Dual 7463).
- The parity-locked generated avid, the camera presence flag on a real black input, and HD HDMI bars are unverified
  (output conditioning is built in).
- The K4 label-index decode and the hold end exceptions have only been checked in sims.
