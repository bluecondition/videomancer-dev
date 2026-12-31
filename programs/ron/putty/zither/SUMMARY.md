ZITHER (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  The picture strung on upright strings, each carrying its own narrow strip of it. A hand goes across and comes back, and plucks one string after the
  other: they swing out to both sides, cross each other and come to rest again. Whatever moves in the picture plucks the strings it is on. Every line
  keeps its full sharpness: a string only carries its strip of it sideways.

Controls
  K1 Strings          18 to 96 strings, with a hold (default 62 %)
  K2 Tension          they swing at 3.2 to 19 radians a second, square law; the hand goes across in 10 to 3 seconds. A string
                      swings a little faster the further right it is (default 40 %)
  K3 Ring             a plucked string dies away by a factor e in 0.18 to 2.4 seconds (default 55 %)
  K4 Glow             under 2 % off; above it the light's hue. The louder a string is, the further on round the circle its hue
                      goes, by almost half of it (default 0 %)
  K5 Thickness        a string is 0.16 to 1.04 of the distance to the next one thick (default 92 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Plucked By       Hand / Movement: a hand that goes across, or only what moves in the picture (movement plucks in both)
  S8 Fan              Off / On: the strings run together towards the bottom, to about a third of the width
  S9 Octave           Off / Up: twice as fast, with a still point in the middle
  S10 Blur            Off / On: a swinging string leaves a blurred picture where it was
  S11 Source          Video / Osc (the test sheet)
  P12 Pluck           how far a loud string swings: 2.5 to 400 units to either side (the picture is 1,920 wide), square law. At
                      0 % they only tremble (default 26 %)
  Presets: Init, Piano Wire, Harp, Bass, Fast Passage, Barely Touched

Engine (one latency in every mode: processing_delay_clks 40)
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour by groups of four pixels.
             The top line of the picture has no line before it and stays black
  strings    the processor keeps the phase and the loudness of up to 96 strings and writes them into a table before the picture starts. While a line is shown, a second pipeline works out one
             string after the other for the next line, five clocks each: three ways of swinging by turns through one sine (a folded square) and one product, where it hangs, its two ends
  painter    writes a string's number over the pixels between its ends, eight pixels a clock, into a bank of two lines (8 block RAM). It starts at the far end on the side the hand goes to and works
             towards the hand, then from the other end towards the hand: so the strings plucked last lie on top. At most 675 of the 858 clocks a line has at NTSC
  pixels     the number of the string on top picks two words (its middle, its place in the picture, how loud it is). In the gaps the string that belongs there gives its blur
  movement   the mean of 16 pixels in every column (64 pixels wide, SD 32) on eight lines, against the one two fields before; the strongest of the eight rows makes the strings of that column louder
  processor  1,000 of 1,024 words. The field part needs at most 12,100 clocks, a line 785 of the 858 at NTSC

Learned here
  - Painting order can stand in for a sort: the loudest strings are the ones the hand has just passed, so painting from both ends towards the hand
    puts them on top without comparing anything.
  - A value that is collected line by line and used once a field must hardly fall within the field. With a quarter lost every 32 lines, only the
    lowest two of the eight measured rows still counted.
  - The third harmonic comes from the first (3s - 4s^3, worked out at half size so that nothing overflows): 75 clocks a line saved.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog     101.97    5,834   28
  SD Analog      94.61    6,025   29
  HD HDMI        89.45    5,843   28
  SD HDMI        86.48    5,903   31
  HD Dual        97.58    5,959   29
  SD Dual        95.17    6,117   32
  HD Standalone  94.86    5,769   28
  SD Standalone  94.80    5,933   31
  HD HDMI pin reading: HSYNC 0.27 ns before the clock, data 3.28 ns before to 1.85 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - Three ways of swinging (sketch: four).
  - A string that is plucked again starts anew (sketch: the new pluck adds to the old).
  - The hand always plucks at the same height; on its way back it gives the mirrored shape (sketch: a new height each time).
  - The winding on the strings is 8 units high (sketch: 5), so that it is the same picture at 720p and SD.
  - The blur is the string's middle colour spread over its place, with soft edges, in the string's own light (sketch: a smear of the strip behind
    it).
  - Strings that only movement has plucked lie over each other from left to right (sketch: the loudest on top).
  - The picture's top line is black.

Checked in simulation
  Six presets beside the sketch's six looks on moving footage in the exact simulation of the chip; every control at 0 / 50 / 100 % and six sizes from
  1080p to NTSC and PAL in numbers; the numbers against the chip, four whole pictures at four sizes: every pixel the same; the processor on the
  simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Camera noise (the same moment with two different grains,
  17 of 1,023 a pixel): 7.1 to 9.7 in the picture; averaged over 4 x 4 pixels 5.7 becomes 2.8 to 3.9. Long runs: 1,500 fields of the processor in the
  emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - Whether movement in front of the camera plucks as readily as it should: the strength is set from film clips.
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
