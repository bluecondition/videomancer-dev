LATEX (programs/ron/putty)
v0.1.1 built 2026-12-31. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

v0.1.1 (2026-12-31): in SD the pulls came out a third too narrow and beside their fingers, because a test for 720p in the processor's program was
true for SD as well; the grid lines of 576p and PAL were a little too broad for the same reason. HD is unchanged.

What it does
  The picture is printed on a sheet of rubber. Up to five fingers take hold of it, pull, and let go: the sheet snaps back and trembles, or goes back
  slowly. Or they press into it from behind, and it bulges. A grid printed on the sheet is pulled along with the picture. Stretched rubber turns pale,
  squeezed rubber dark, and light from above on the left lies on the dents and bumps, with a bright spot. Where nothing pulls, the camera's own
  picture stands, in full sharpness.

Controls
  K1 Fingers          one finger to five; the next one comes in little by little (default 72 %)
  K2 Speed            how fast they pull and let go: 0.1 to 1.1 pulls a second for each finger, square law; no two fingers keep
                      the same time (default 35 %)
  K3 Printed Grid     a grid printed on the sheet, lines every 120 units: none at 0, then finer or broader and more or less
                      opaque (default 55 %)
  K4 Rubber Colour    0 %: clear rubber. From 2 % on once round the colour wheel: red, yellow, green, cyan, blue, magenta, red
                      (default 10 %)
  K5 Reach            how much of the sheet a finger takes along: a bell curve 170 to 620 units wide (a picture is 1,080 units
                      high) (default 40 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Touch            Pull / Poke: they pull the sheet along, or press into it from behind
  S8 Let Go           Snap / Slowly: the sheet snaps back and trembles, or goes back slowly
  S9 Grid Ink         White / Black: the ink of the grid and the rings
  S10 Stretch Rings   Off / On: a line for every 21 units the sheet has been moved, like height lines on a map
  S11 Source          Video / Osc (the test sheet)
  P12 Pull            how far the fingers pull, up to 470 units; also how strong the light is (default 88 %)
  Presets: Init, Balloon Skin, Chewing Gum, Graph Paper, Slow Hands, All Fingers

Engine (one latency in every mode: processing_delay_clks 76)
  picture    stored whole at 128 x 128 points of 4 bits (a point 15 x 8.4 units), sharpened and dithered when written, straight lines between the points; colour 64 x 32 points. Where nothing
             pulls the live picture stands in its place; it waits in a ring of 256 pixels in block RAM
  fingers    a pull is a bell curve round the finger. In axes turned by 45 degrees, along and across the light, a bell is the product of two curves, one for each axis. Ten pixels in a row look at
             the ten curves of the five fingers, one a pixel, and every one is multiplied with its neighbour's. One table (one block RAM) holds the curve, interpolated, and its slope
  sums       the ten numbers of a block are added up, those along and those across the light apart, and from block to block it goes on a straight line. That comes 20 pixels late, so the counter of
             the place runs 20 pixels ahead
  light      the slope of the curve times how high the finger stands is the slope of the sheet, and it already lies along the light: brightness is one subtraction, the bright spot two small
             tables. The slope along the pull says how far the rubber is stretched or squeezed
  sheet      grid and rings are drawn where the picture comes from, so the grid lines grow broad where the sheet is stretched and fine where it is squeezed
  processor  924 of 1,024 words. The field part needs about 4,500 clocks, a line 78

Learned here
  - In axes turned along the light a bell curve splits into two factors, and the slope along the light, which is all the light needs, comes for
    nothing.
  - A block of ten pixels (five fingers, two axes) works as well as a power of two: every picture width is a multiple of ten.
  - Twenty registers with a load enable of their own each (the fingers' numbers) were more than the placer could pack: SD Analog ran into the
    stock 300-second limit on all three seeds, at 7,097 cells. With one entry for each ring, its words shifted in one after the other, a ring has
    a single enable: the same route takes 52 seconds.
  - Contour steps in soft light vanish when the number that is cut off gets a small dither that changes from pixel to pixel: the output's [1 2 1]
    takes it away again.
  - Lines at equal heights (the stretch rings) show every rounding error where the ground is nearly flat. Two more bits in the sums and a slightly
    bolder line did more than a finer table.
  - In the small processor's language a whole number is a plain factor; only two variables multiply as fractions. Three constants written the
    wrong way threw the fingers off the screen.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      89.49    6,879   28
  SD Analog      96.05    7,059   29
  HD HDMI        93.46    6,872   28
  SD HDMI        94.36    6,943   31
  HD Dual        86.60    7,002   29
  SD Dual        90.14    7,146   32
  HD Standalone  99.07    6,813   28
  SD Standalone  88.24    6,972   31
  HD HDMI pin reading: HSYNC 0.95 ns after the clock, data 2.31 ns before to 0.82 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The picture is the small stored copy where the sheet is pulled, so it is a little softer there than in the sketch.
  - Pale and dark rubber follow how far the sheet is pulled apart or together (sketch: the change of area, worked out exactly). The two agree
    except in the tightest folds.
  - Rings are a little bolder than in the sketch, and broader where the sheet hardly moves.
  - The deepest shadow is never quite black.
  - A finger comes in little by little as Fingers is turned up (sketch: at once).

Checked in simulation
  Six presets, and four of them beside the sketch's own law with the same fingers at the same moment; every control at 0 / 50 / 100 %, nine extreme
  settings and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, seven whole pictures at 1080p,
  720p, 1080i, 480p and NTSC (two of them once more with the final way of loading the numbers): the same but for 1 to 3 pixels in a thousand, on the
  lines where the store is being written (there a point that is read and written at once is taken from its neighbour, on purpose); the processor on
  the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences); 1,500 fields at four extreme settings without a
  finger's number leaving its range. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 7.6 to 8.9 in the picture;
  averaged over 4 x 4 pixels 5.7 becomes 4.4 to 4.9. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes
  round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - At 240 and 288 lines (NTSC, PAL) the grid lines are drawn a little broader, so that they do not break into dashes where the sheet is squeezed.
