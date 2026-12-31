WORMHOLE (programs/ron/putty)
v0.1.1 built 2026-12-31. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

v0.1.1 (2026-12-31): on the last 16 columns the wall was bent wrongly, because the table of bends, which is read twice for each pair of pixels, lost
its second reading at the end of the line; and the first pixel column took a quarter of its brightness and colour from a wrong place just outside
the picture. Every other pixel is the same as before.

What it does
  A tunnel opens in the picture and one falls into it. Its walls are the picture, copy behind copy, and at the far end hangs the live picture itself,
  or bright light comes in. The tunnel bends and winds; it can be round, a triangle, a square, a honeycomb cell or a star, with frames across its
  walls or in all colours.

Controls
  K1 Copies           the picture 1 to 4 times round the wall (each time with its mirror image), with a dead band (default 30 %)
  K2 Speed            square law: with two copies 0.2 to 6 half pictures of the wall a second go by (default 34 %)
  K3 Twist            0 to 103 degrees of twist for every doubling of the depth (with one copy; half that with two, a quarter
                      with four) (default 35 %)
  K4 Shape            round, triangle, square, honeycomb cell, star (a fifth of the knob each, with a dead band) (default 0 %)
  K5 Bend             the middle of the tunnel moves aside by up to 55 % (down: 30 %) of what the tunnel has narrowed by, in a
                      direction that turns with the depth and with time (default 45 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 End              Picture / Light
  S8 Ribs             Off / On: a frame every half picture, black edges round a light core
  S9 Rainbow          Off / On: half the colour wheel for every doubling of the depth
  S10 Direction       Forwards / Backwards
  S11 Source          Video / Osc (the test sheet)
  P12 Plunge          radius of the far end from 1,290 units (outside the screen) to 78 (a picture is 1,080 units high) (default
                      60 %)
  Presets: Init, Square Shaft, Light at End, Starfish, Honeycomb Pipe, Porthole

Engine (one latency in every mode: processing_delay_clks 80)
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  bend       every depth has a middle of its own on the screen: a table of 32 depths, an eighth of an octave apart, straight lines between, written once a field. How deep a pixel lies depends on
             that middle and the middle on the depth, so the pixel starts from the depth found for it on the line above (one block RAM, every 16th pixel, straight lines between)
  depth      two logarithms by turns, the hypotenuse by a small table in logic, plus the shape's own logarithm for the angle; two to the power of it is the place on the wall in true perspective
  round it   arc tangent and the four shapes share one block RAM, read twice for each pair of pixels
  processor  706 of 768 words. A line needs 94 clocks

Learned here
  - A bending tunnel needs the depth to find the middle and the middle to find the depth. Taking the depth from the line above settles it in a
    line or two, because the middle never moves as fast as the tunnel narrows. The sketch, which goes round a loop five times for each pixel,
    still had a kink there.
  - One block RAM can answer twice for each pair of pixels when the two addresses are looked at an odd number of clocks apart. The compiler's
    solver keeps them so.
  - A square with two fraction bits too few made the power of two go wrong near the top of every octave: some frames of the wall lost their light
    core and the depth stuck near the far end. At the size of a contact sheet it looked like a style. It led to a check in numbers (_tools/num.py)
    that draws a full 1080p picture of the compiled pixel path in 15 seconds.
  - Counters that hold their first value until the picture starts can stand at the very start of the pipeline. The camera then waits 3 clocks for
    the test sheet instead of 6.
  - The first stock build failed on SD Dual: 7,362 logic cells with all 32 block RAMs in use found no legal placement on any of the three seeds.
    The syncs now wait on a counter for every edge (about 45 cells) instead of three 74-stage shift registers, and the picture window with its two
    extra pixels is made where it is needed instead of being carried along. 7,228 cells fit.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      87.62    6,864   28
  SD Analog      89.47    7,053   29
  HD HDMI        91.67    6,865   28
  SD HDMI        92.37    6,923   31
  HD Dual        89.17    6,975   29
  SD Dual        81.02    7,120   32
  HD Standalone  82.90    6,786   28
  SD Standalone  85.65    6,969   31
  HD HDMI pin reading: HSYNC 0.75 ns after the clock, data 2.78 ns before to 1.35 ns before it (one reading, no sweep).
  All eight configs of v0.1.1 finished on the first seed. SD Dual took 284 s of the 300 s a seed is allowed (on a busy computer); if one runs over,
  the stock flow goes on with seed 2, as it did for SD Analog of v0.1.0.

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The picture comes from a store of 128 x 128 points (sketch: 160 x 90).
  - The frames across the wall are ivory (sketch: gold, white with the rainbow) and their edges are a pixel or two ragged.
  - The rainbow goes by doublings of the depth, not by the depth itself, so it has more colours near the front and fewer at the end.
  - The faint light ring round the far end is left out.

Checked in simulation
  Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; two full-size 1080p pictures; the
  test sheet at 720p; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Camera noise
  (the same moment with two different grains, 17 of 1,023 a pixel): 6.2 to 7.3 in the picture; averaged over 4 x 4 pixels 5.7 becomes 4.8 to 6.4. Long
  runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - The far walls at high Plunge: many small copies of a live camera, which may shimmer.
  - Ribs are crisp light lines that move, the kind of picture that bars on HD HDMI came from in other programs (the output is smoothed and held
    under white here).
