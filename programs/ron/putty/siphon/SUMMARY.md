SIPHON (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  The picture pours out of one point of the screen and disappears into another. Between the two it is bent along the lines of force of a magnet: copy
  follows copy, tiny at the source, large in the open, tiny again at the drain. The source shines, the drain is black, and a frame goes round every
  copy.

Controls
  K1 Copies           1 to 4 copies round each point, with a dead band (default 30 %)
  K2 Flow             22 to 620 units a second (a picture is 1,080 units high), square law (default 32 %)
  K3 Spiral           the lines of force turn into spirals: 0 to 1.25 units along for one across (default 0 %)
  K4 Colour Drift     tint of every copy: strength 41 to 95 % and the colour it starts from. Below 1 % off (default 0 %)
  K5 Frames           0 = no frames, then 6 to 95 units wide, square law (default 38 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Direction        Onwards / Other Way: the flow turns round, and light and dark change places
  S8 Points           Stand Still / Circle: the points go round each other, one turn in 26 s
  S9 Frame Colour     White / Black frames
  S10 Copies          All Alike / Negative: every other copy is a negative
  S11 Source          Video / Osc (the test sheet)
  P12 Pull            at 0 the points stand far outside the picture and it is almost straight; from 40 % on they are inside, and
                      at 100 % they stand 500 units apart (default 74 %)
  Presets: Init, Spiral Stair, Dipole, Black Frames, Every Second, Leaning In

Engine (one latency in every mode: processing_delay_clks 56)
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  distances  the square of the distance to each point: a running sum along the line plus and minus one product that is a counter as well. No multiplication per pixel
  bending    along: log of one distance over the other. Across: the angle under which the two points are seen. Two logarithm units (10 fraction bits, no block RAM), each shared by two numbers
             on even and odd pixels, and one arc tangent table
  copies     two products (copies round the points, points an octave), one for the spiral; frames, tint and negative from the bits above the store's address
  processor  533 of 768 words. A line needs 104 clocks

Learned here
  - The conformal map log((z + a) / (z - a)) needs no division and no square root: distances squared come from counters, their logs are
    subtracted, the angle comes from the log of two sides.
  - A logarithm with 8 fraction bits shows: the edges of big copies are serrated by 3 to 6 pixels. 10 fraction bits (a second small table for the
    slope) take it away for 130 cells a unit.
  - Numbers that decide where a pole is must be sent with more bits than the steps along the line need, or the picture near the pole shakes from
    line to line.
  - A clamp to 3.99 with 3 fraction bits rounds up to 4 and turns over. Clamp to the largest number that exists (3.875).

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      88.89    6,760   26
  SD Analog      83.04    6,958   27
  HD HDMI        87.43    6,775   26
  SD HDMI        81.53    6,842   29
  HD Dual        82.20    6,891   27
  SD Dual        83.25    7,023   30
  HD Standalone  95.94    6,659   26
  SD Standalone  80.26    6,841   29
  HD HDMI pin reading: HSYNC 1.67 ns after the clock, data 1.68 ns before to 0.19 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The picture comes from a store of 128 x 128 points (sketch: 160 x 90).
  - At low slider settings the sketch faded from the straight picture to the bent one. Here the bend itself grows: the two points come in from far
    outside, so nothing is ever mixed.
  - The spiral, the flow and the tint follow the slider everywhere, also at 0 %.
  - The tint has eight colours a round and is a zigzag, not an exact colour wheel; white frames have two steps of light instead of a gradient.

Checked in simulation
  Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; one full-size 1080p picture (Black
  Frames); the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Long runs: 1,500 fields of
  the processor in the emulator, two presets; every phase that goes round does so at a whole period. Not checked: flicker from camera noise (the same
  store adds none in latex and globule).
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - How restless the tiny copies next to the two points are on a live camera.
