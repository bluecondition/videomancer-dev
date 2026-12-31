AURA (programs/ron/putty)
v0.1.0 built 2026-12-31. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  Waves run along the shapes in the picture and bend it as they go. The program takes the brightness of the picture for a landscape: bright places are
  hills, dark ones valleys. The waves are the height lines of that landscape, each one a glowing line with a soft halo, and they climb the hills one
  after the other. Every wave pulls the picture to and fro and is lit from one side, so skin, clothes and leaves look like folded satin.

Controls
  K1 Lines            how many waves lie between black and white: 3 to 17 (default 38 %)
  K2 Speed            how fast they run: one wave in 8 seconds to nearly two a second, square law (default 35 %)
  K3 Reach            how far a wave pulls the picture to and fro: 14 to 210 units at full strength (a picture is 1,080 units
                      high) (default 45 %)
  K4 Colour           the colour of the lines: white below 2 %, then once round the colour wheel: red, yellow, green, cyan,
                      blue, magenta, red. It swings a little with the brightness (default 52 %)
  K5 Glow             how bright the lines and their halo are. At 0 % there is no line, only the bent and lit picture (default
                      50 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Other Way        Off / On: the waves run out of the light instead of into it
  S8 Negative Bands   Off / On: every other half wave shows the picture as a negative, with a touch of the lines' colour
  S9 Colour By Height Off / On: the lines change colour from dark to light, nearly once round the wheel. Works at every position
                      of Colour, also at 0
  S10 Lines Only      Off / On: the picture goes dark between the lines
  S11 Source          Video / Osc (the test sheet)
  P12 Strength        how strongly the waves bend the picture and light it; the lines come up with its first quarter. At 0 % the
                      picture is untouched but for a faint trace of lines (default 48 %)
  Presets: Init, Saint, Rainbow Skin, Neon Wire, Zebra, Faint Halo

Engine (one latency in every mode: processing_delay_clks 48)
  picture    the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened and dithered when written), straight lines between the points; colour 60 x 30 for the whole picture. A
             pixel is fetched from anywhere to the side and 37 units up or down. So the picture on the screen stands 15 rows lower than the camera's
  landscape  a map of 40 x 24 cells (SD 30 x 24) of 48 x 45 units, 12 bits a cell. Each cell is the mean of 12 points and all its lines, summed in a free half of the colour store's work
             memory, and eased from field to field (a sixteenth a field, so about a quarter of a second). For every line a small unit with one multiplier mixes three rows of the map with
             weights from the processor. Along the line the height is then two running sums, so the pixel gets a smooth hill (quadratic B-spline) with its slope across and down for nothing
  waves      height x number of waves is the phase. Sine and cosine are parabolas. The slope made one unit long (a shift and a table of 32) is the direction of the pull
  light      from the slope along the lamp's direction times the wave's cosine. Line, halo and the dark between the lines are tables over the distance from the wave's top
  processor  499 of 512 words. The field part needs 870 clocks, a line at most 396 of 858

Learned here
  - A whole landscape that follows the picture costs three block RAM and about 700 cells: a map of cell sums, one multiplier that mixes three rows
    ahead of the line, and two running sums along it. Its slopes come free.
  - The numeric model did not show that in SD a cell's sum was overwritten two clocks before it was used (points come every second clock there,
    every fourth in HD). The exact simulation did, in one picture.
  - Two numbers can share one delay line, one on even and one on odd pixels. But then the pixel before the picture and the one after it must be
    right too, because the smoothing at the end uses them: at first the outermost column was a tenth too dark.
  - The picture's white is 219, not 255: a scale made for 255 gave a seventh too few lines.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      92.06    6,598   27
  SD Analog      90.74    6,776   28
  HD HDMI        91.26    6,603   27
  SD HDMI        93.68    6,654   30
  HD Dual        89.73    6,726   28
  SD Dual        88.88    6,866   31
  HD Standalone  88.79    6,525   27
  SD Standalone  88.05    6,690   30
  HD HDMI pin reading: HSYNC 0.25 ns after the clock, data 2.82 ns before to 1.33 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - Rainbow Skin has rainbow lines now. In the sketch they came out white, because its Colour knob stood at 0 and Colour By Height did nothing
    there.
  - The page said the waves run out of the light into the dark; the sketch ran them into the light. The sketch's motion was kept, and Other Way
    gives the other one.
  - The landscape is a little coarser (48 x 45 units a cell, sketch 24 x 24 with a softer copy mixed in): waves follow shapes from about a
    twentieth of the picture's height on.
  - Negative Bands and Lines Only are full at any slider position (sketch: they came up with it).
  - Up and down the picture moves up to 37 units (sketch: 48).
  - Lines Only leaves out the light on the waves.
  - Very dense lines are not faded out.
  - With the test sheet the waves follow the sheet's own bars and rings (sketch: two slow hills).

Checked in simulation
  Six presets on moving clips in the exact simulation of the chip, beside the sketch's; every control at 0 / 50 / 100 %, the slider and Reach at full,
  and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, whole pictures at 1080p, 720p, 1080i,
  480p, NTSC and PAL: the same but for 4 to 24 pixels in a thousand, by single steps, nearly all of them left over from the simulation's first field,
  which starts with an empty map; the outer columns and lines of the chip's picture at 1080p, 720p and 480p; the processor on the simulated chip
  against its emulator, word by word, in all six presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023
  a pixel): 11.2 to 13.6 in the picture; averaged over 4 x 4 pixels 5.7 becomes 7.9 to 9.0. The waves follow the brightness, so their lines tremble a
  little: 1.2 % of the pixels jump by more than 60 in the third preset (camera 1.3 %). Long runs: 1,500 fields of the processor in the emulator, two
  presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI (the lines are crisp and move).
  - In a large flat area (a wall, a dark background) a passing wave lights the whole area at once, as in the sketch. Whether that is pleasant on a
    big screen.
  - Camera noise moves the waves in flat areas; the map's easing should hold them still.
  - In SD, PAL and 1080i a hard cut can shift a line by up to a tenth of a wave on nine lines, for a quarter of a second.
  - The first 29 rows of the screen show the first 14 rows of the picture at twice their height, because the store needs a few rows before it can
    reach up and down.
