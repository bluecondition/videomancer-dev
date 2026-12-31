PROPELLER (programs/ron/putty)
v0.1.1 built 2026-12-31. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

v0.1.1 (2026-12-31): the first three picture lines had their colours at a wrong angle, the one that belonged to the bottom of the picture before,
because the angles of Cr and Cb are worked out by turns and the first turns came too late. Four silent passes before the first line cure it. The
outermost colour pair on each side took a quarter of its value from just outside the picture; it doesn't any more. Every other pixel is the same as
before.

What it does
  A slow camera films a picture that swings on a pivot. It reads line after line, and by the time it reads the next one the picture has turned on:
  every line shows the picture at another angle, so a still face winds up like a propeller. Brightness and the two colours can be read one after the
  other, and then their edges come apart.

Controls
  K1 Colour Lag       how far Cr and Cb are read before and after the brightness, square law: up to 50 degrees of the swing's
                      phase, or 32 degrees of a turn when it spins. Below 2 % they lie on each other (default 30 %)
  K2 Speed            0.12 to 3.1 rad/s, square law (default 40 %)
  K3 Centre           the pivot, from 420 to 1500 of 1920 across; always in the middle of the height (default 50 %)
  K4 Zoom             from 1.55 pictures wide to half a picture wide; it breathes a little with the slider (default 45 %)
  K5 Scan Lines       the thickness of the lines grows from 5 to 22 screen lines at 1080p (always a whole number); the white
                      part of each is as thick as the picture is bright. At 0 they are gone (default 25 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Motion           Swing / Spin: the picture swings to and fro, or spins right round
  S8 Read             Downwards / Sideways: line by line, or column by column
  S9 Order            Through / Bow Tie: from one side to the other, or from both ends to the middle
  S10 Blades          Smooth / Eighteen: eighteen blades with a dark edge between them
  S11 Source          Video / Osc (the test sheet)
  P12 Swing           the swing from 2.6 to 137 degrees each way, and how much of its phase (0 to 241 degrees) goes by while one
                      picture is read; spinning, 0 to 505 degrees of a turn (default 42 %)
  Presets: Init, Helicopter, Bow Tie, Eighteen Blades, Sideways, Loose Tripod

Engine (one latency in every mode: processing_delay_clks 60)
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  turning    one rotation unit (four products) for everything: it works on brightness, Cr, brightness, Cb in turn, each with its own angle. Two pixels share a brightness place and the blend
             between the four neighbours makes the steps invisible
  sideways   the angle changes along the line: a phase counter, a parabola for the swing, sine and cosine from two block RAMs; the last two angle bits are dithered
  processor  768 words. A line (at most 803 clocks of 858 at NTSC): the swing's sine, sine and cosine of brightness on each line and of Cr / Cb on every other line by turns

Learned here
  - A rotation per pixel is affordable (about 1,300 cells) when brightness and the two colours take turns in one unit: the 4:2:2 output needs a
    colour place only on every other pixel anyway.
  - An angle that changes along a line shows as vertical steps every 22 pixels when it has 10 bits. Two more bits, dithered over a 2 x 2 pattern,
    take them away.
  - Scan lines must be a whole number of screen lines each, or they beat with the raster.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      96.46    6,543   27
  SD Analog      93.02    6,724   28
  HD HDMI        90.17    6,554   27
  SD HDMI        84.85    6,607   30
  HD Dual        88.07    6,666   28
  SD Dual        82.88    6,815   31
  HD Standalone  86.08    6,469   27
  SD Standalone  91.32    6,650   30
  HD HDMI pin reading: HSYNC 0.53 ns before the clock, data 3.88 ns before to 2.49 ns before it (one reading, no sweep).
  The stock build took 474 s for SD Standalone: its first seed must have hit the 300 s limit (the known stall of the core's own sync generator) and
  the stock fallback finished on the next one. It is not a property of this program.

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The picture comes from a store of 128 x 128 points (sketch: 160 x 90).
  - The colours that come apart are Cr and Cb (the sketch moved red and blue apart). The look is the same kind of coloured edge.
  - The scan lines are 5 to 22 screen lines thick (sketch: 3.6 to 23): thinner ones would shimmer.
  - Reading sideways, the light that goes with the swing is left out.

Checked in simulation
  Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; one full-size 1080p picture of
  Sideways; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences); whole pictures of the
  simulated chip against the numeric model at 1080p (0.03 % of the pixels differ, on the edges of slanted lines); no overflow in any preset. Camera
  noise (the same moment with two different grains, 17 of 1,023 a pixel): 8.9 to 10.1 in the picture; averaged over 4 x 4 pixels 5.7 becomes 7.8 to
  8.0. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - Scan Lines at high settings on a camera picture: crisp lines that move are what bars on HD HDMI came from in other programs (the output is
    smoothed and held under white here).
