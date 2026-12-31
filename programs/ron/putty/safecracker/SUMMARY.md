SAFECRACKER (programs/ron/putty)
v0.1.1 built 2026-12-31. Concept round 38 (thirty warps). Ron marked it Maybe on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

v0.1.1 (2026-12-31): the first and the last pixel column took a quarter of their brightness and colour from wrong places just outside the picture.
Now the edge pixel itself is repeated there. Every other pixel is the same as before.

What it does
  The picture is cut into rings like the dials of a safe. Every ring turns to a stop of its own, clicks into place, trembles, waits and goes on to the
  next. With Solves Itself they all come home from time to time and the picture is whole for a moment. Between the rings lies bevelled metal with a
  cross of light on it, and every ring can carry a scale. One Spiral joins the rings into one long band with waves running along it, like the spring
  of a clock.

Controls
  K1 Rings            3 to 24 rings from the middle to the corner (368 to 46 units wide; a picture is 1,080 units high), square
                      law, with a dead band (default 45 %)
  K2 Speed            a ring moves on every 10 s, up to every 0.6 s, square law; every ring at a pace of its own (30 % either
                      way) (default 35 %)
  K3 Click            share of that time spent turning: 95 % (they glide all the time) down to 10 % (they snap). From 30 % on
                      they also tremble at the stop (default 45 %)
  K4 Tint             every other ring in a colour: the hue of the first one, once round the wheel; it drifts a little from ring
                      to ring. Below 1 % off (default 0 %)
  K5 Metal Edge       the bevel on both edges of a ring, from a line to an eighth of the ring, with its shine and the cross of
                      light (default 45 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Lock             Scrambled / Solves Itself: every 14 s all rings come home and stay for a while
  S8 Motion           Own Stops / Swing: neighbours swing against each other, all in one rhythm
  S9 Dial Marks       Off / On: a scale of 128 marks a turn on every ring, every eighth one long
  S10 Shape           Rings / One Spiral
  S11 Source          Video / Osc (the test sheet)
  P12 Scramble        how far from home the stops lie: up to 4 degrees at 0 %, up to 137 degrees either way at 100 % (default 38
                      %)
  Presets: Init, Combination, Vinyl, Clock Spring, Bank Vault, One Click Off

Engine (one latency in every mode: processing_delay_clks 72)
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  rings      the distance from the middle is followed by counting: from pixel to pixel it grows by one, shrinks by one or stays, and a running remainder says which. Two sums go up and down with
             it: one in widths of a ring (which ring, how far into it), one in points of the stored picture. No multiplication, no root
  turning    the angle from a logarithm and an arc tangent table, less the ring's angle; back to a place in the picture through one sine and one product (height on even pixels, width on odd)
  table      the rings' angles, the width of their marks and sixteen colours, written by the processor; one read a pixel, angle and colour by turns
  spiral     the angle is added to the sum in widths of a ring. The wave along it is a parabola each way
  processor  975 of 1,024 words. A line needs 381 clocks on average, 568 at most (a line of standard video has 858)

Learned here
  - The first version was too big (8,053 cells). Following the distance by counting, and letting sums go up and down with it, replaced a square
    root and three products: 1,360 cells less.
  - Rounding in a number carried from line to line adds up: a thin streak ran from the middle to the right on one line. One more in the operand
    and a floor at zero took it away.
  - A table that two things read by turns can serve both a pixel's angle and, 24 pixels later, its colour, if the colour's place is held back by
    the same amount.
  - Hue steps of 0.03 of a turn from ring to ring looked like a rainbow target; 0.01, up over eight rings and back, looks like one colour.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      89.29    6,483   28
  SD Analog      81.56    6,653   29
  HD HDMI        84.50    6,469   28
  SD HDMI        84.01    6,539   31
  HD Dual        89.90    6,592   29
  SD Dual        84.20    6,728   32
  HD Standalone  86.60    6,401   28
  SD Standalone  78.99    6,576   31
  HD HDMI pin reading: HSYNC 0.21 ns before the clock, data 3.01 ns before to 0.99 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height. The finest marks near three and nine o'clock break into dashes on
  480i and 576i.

Differs from the sketch
  - The picture comes from a store of 128 x 128 points (sketch: 160 x 90). A ring that is home shows the stored picture too, not the sharp camera.
  - The spiral is truly one band without a cut; its wave is a parabola with a period of four turns (sketch: a sine, 3.2 turns).
  - 128 marks a turn on every ring, every eighth long, fewer near the middle; the sketch had 100, 60 or 40 with every fifth long. The marks' width
    is fixed for each ring.
  - Tinted rings keep their brightness; the sketch darkened them a little.
  - The number of rings is not whole: the outermost one is cut by the picture's corner.

Checked in simulation
  Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; the processor on the simulated
  chip against its emulator, word by word, in all presets at NTSC (0 differences). Long runs: 1,500 fields of the processor in the emulator, two
  presets; every phase that goes round does so at a whole period. Not checked: flicker from camera noise (the same store adds none in latex and
  globule).
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - Whether the click reads as a click at 60 fields a second.
