BARLEY (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  The picture printed on a field of stalks. Each stalk carries its own narrow strip of it. Gusts run through the field: the stalks lean over, more
  towards their tips, lie across each other and swing back, and light runs over them where they bend. Every line keeps its full sharpness: it is only
  moved sideways.

Controls
  K1 Stalks           28 to 120 stalks across the picture, with a hold (default 78 %)
  K2 Wind Speed       the gusts run at 0.15 to 2.6 radians a second, square law (default 36 %)
  K3 Gust Size        a gust is 1,900 to 560 units long (a picture is 1,920 wide) (default 40 %)
  K4 Sunlight         under 2 % white light; above it the light's hue turns once round (default 14 %)
  K5 Thickness        a stalk is 0.34 to 1.5 of the distance to the next one thick at its foot, and thinner towards its tip
                      (default 74 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Field            Standing / Hanging: stalks that stand, or strings that hang from above
  S8 Wind From        Left / Right: where the wind comes from
  S9 Second Row       Off / On: a second row fills the gaps, all of it leaning alike
  S10 Ears            Off / On: rows of grains towards the tips
  S11 Source          Video / Osc (the test sheet)
  P12 Wind            how far the tips lean: up to 800 units sideways, about four tenths of the picture's width. At 0 % the
                      field only breathes (default 46 %)
  Presets: Init, Storm Coming, Bead Curtain, Seaweed, Harvest, Light Air

Engine (one latency in every mode: processing_delay_clks 40)
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour by groups of four pixels.
             The top line of the picture has no line before it and stays black
  stalks     while a line is shown, a second pipeline works out one stalk after the other for the next line, three clocks each: three waves of wind by turns through one sine (a folded square) and
             one product, a number of its own for how stiff and how thick it is (two small tables, one turned into the other), its light from how far it leans, its grains, its two ends
  painter    writes a stalk's number over the pixels between its ends, eight pixels a clock, into a bank of two lines (8 block RAM), in four passes, so that neighbours never lie in the order they
             stand. Only stalks that can reach the picture at this height are worked out. 279 to 567 of the 858 clocks a line has at NTSC
  pixels     the number of the stalk on top picks two words (its middle, its place in the picture, thickness, light), also written by the stalks' pipeline
  second row a counter along the line for its round stalks; all of it moves by one distance a line
  processor  942 of 1,024 words. The field part needs at most 4,896 clocks, a line 612

Learned here
  - Clock budgets at NTSC decide how many objects a line can hold: three clocks a stalk and 212 of them is the most that fits beside the emptying
    of the line. Working out only the stalks that can reach the picture at this height keeps it under that.
  - A random number for every object needs no block RAM: two tables of 16 words, one by the low and one by the high half of the number, put
    together bit by bit.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      87.48    6,474   28
  SD Analog      86.57    6,646   29
  HD HDMI        94.36    6,475   28
  SD HDMI        84.01    6,545   31
  HD Dual        93.25    6,598   29
  SD Dual        98.66    6,740   32
  HD Standalone  80.97    6,399   28
  SD Standalone  92.64    6,566   31
  HD HDMI pin reading: HSYNC 0.49 ns before the clock, data 3.01 ns before to 1.11 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - 28 to 120 stalks (sketch: 34 to 230): more do not fit into a line at NTSC, and the picture is to be the same at every size.
  - Which stalk lies over which repeats every four stalks (sketch: at random).
  - The second row leans all alike and has one thickness (sketch: a whole row of its own with its own gusts).
  - The light sits where a stalk leans by a certain distance (sketch: by a certain slope).
  - The picture's top line is black.

Checked in simulation
  Six presets beside the sketch's six looks, every control at 0 / 50 / 100 % and six sizes from 1080p to NTSC and PAL in numbers; the numbers against
  the exact simulation of the chip, four whole pictures at four sizes: every pixel the same; the processor on the simulated chip against its emulator,
  word by word, in all presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 9.0 to 9.6 in
  the picture; averaged over 4 x 4 pixels 5.7 becomes 3.6 to 3.9. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase
  that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - How the many thin stalks and the grains look on a real screen while they move.
