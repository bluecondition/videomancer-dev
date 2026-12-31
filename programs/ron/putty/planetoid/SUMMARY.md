PLANETOID (programs/ron/putty)
v0.1.1 built 2026-12-31. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

v0.1.1 (2026-12-31): the first and the last pixel column took a quarter of their brightness and colour from wrong places just outside the picture.
Now the edge pixel itself is repeated there. Every other pixel is the same as before.

What it does
  The camera lifts off, looks down, and the picture bends round until it is the whole surface of a small world: streets run to the pole, people stand
  on the horizon, and above them glows a sky with stars. Looking up instead, it is a tunnel with the sky at its end. The world turns, and it can
  tumble, be wound up like a screw, or have a sun that goes round it.

Controls
  K1 Copies           1 to 5 copies round the world (each with its mirror image), with a dead band (default 30 %)
  K2 Spin             0.9 to 36 degrees a second, square law (default 32 %)
  K3 Closeness        radius of the horizon 190 to 860 units (a picture is 1,080 units high) (default 62 %)
  K4 Sky              hue of the sky, the glow and the light on the ground, once round the wheel. Below 1 % a pale grey-blue
                      (default 55 %)
  K5 Height           how far up the picture reaches: from 14 degrees below the horizon to 60 degrees above it (default 50 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 View             Look Down / Look Up
  S8 Tumble           Steady / Tumble: the camera rolls up to 46 degrees and nods up to 32 degrees either way
  S9 Corkscrew        Off / On: the world is wound up like a screw, 207 degrees from pole to pole
  S10 Sun             Day / Night Side: a sun goes round once in 26 s; the dark side is blue
  S11 Source          Video / Osc (the test sheet)
  P12 Lift Off        eased: from the plain picture with a slight bend, through the bird's eye, to high over the pole (default
                      90 %)
  Presets: Init, Tunnel of Trees, Night Side, Corkscrew World, Taking Off, Two Feet Up

Engine (one latency in every mode: processing_delay_clks 64)
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  world      a ball seen from above its south pole (stereographic: circles stay circles). Counted from the place of that pole on the screen, two sums of the second order along the line hold
             everything: the distance squared, and how far a place lies ahead of the pole. No multiplication for either
  round it   the arc tangent of ahead and sideways; up: log of the distance squared less log of those two numbers' own distance, through the same arc tangent table. Round on even pixels, up on
             odd ones, one table and one multiplier for both. Logarithms without block RAM
  sky        brightness halves every so many degrees above the horizon (a shift and straight lines); the same glow lies on the ground. Stars from the bits of the place in the sky
  processor  993 of 1,024 words. A line needs 238 clocks

Learned here
  - With the pole as the origin, a tilted ball needs no turning in space: pitch only moves the pole across the screen, and what was a 3D rotation
    becomes two sums.
  - A sum that should be zero at the pole came out at -114 there: it wrapped round and drew a dot of sky in the middle of the world. An offset,
    and the pole's own row inside a small disc, took it away.
  - At 720p a step of one and a half pixels was one too small when halved from a negative number; over 640 pixels that alone made 160.
  - Ranges given to the compiler are real values, not raw ones: half the range for the sky's colour made it violet and green.
  - The slowest path was not in this program's own part but in the store's writer, which all of these programs share: a mean, an addition and a
    clamp in one clock gave 72.79 MHz on HD Analog. One register between them gave 92.95.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      97.23    6,361   28
  SD Analog      94.14    6,553   29
  HD HDMI        87.62    6,362   28
  SD HDMI       100.33    6,422   31
  HD Dual        95.49    6,476   29
  SD Dual        91.49    6,630   32
  HD Standalone  91.93    6,301   28
  SD Standalone  86.88    6,458   31
  HD HDMI pin reading: HSYNC 0.10 ns after the clock, data 2.59 ns before to 0.75 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The picture comes from a store of 128 x 128 points (sketch: 160 x 90), so it is a little crisper up and down and softer sideways.
  - Low down the pole is held within 2,190 units of the middle of the screen, so the first bend with the copies knob high is a little stronger
    than in the sketch.
  - The sun lights by longitude only: day and night meet in a line through both poles. In the sketch the light came slightly from below.
  - The night is a dark blue tint of the picture, not an extra blue light. Stars are single points, always white.

Checked in simulation
  Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; one full-size 1080p picture and
  its pole enlarged; the distance sum's lowest value over 84 settings in six formats; the processor on the simulated chip against its emulator, word
  by word, in all presets at NTSC (0 differences). Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round
  does so at a whole period. Not checked: flicker from camera noise (the same store adds none in latex and globule).
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - How restless the far ground near the pole is on a live camera.
