GOBO (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K1 Pattern has 8 named settings (Blinds, Spectrum, Dots, Grid, Rings, Leaves, Pool, Words) instead of numbers; it starts on Spectrum as before.
  K5 Lamp has 4 named settings (White, Warm, Pink, Rainbow) instead of numbers; it starts on White as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  At program load the firmware writes the start name as its number, not a knob position; the program takes it that way until the knob first reads a position.
  Build (stock LZX flow on core 1.0.3, seed 8, 8 of 8): MHz HD Analog 88.53, SD Analog 90.24, HD HDMI 81.54, SD HDMI 78.35, HD Dual 81.53, SD Dual 86.69, HD Standalone 85.54, SD Standalone 86.89; HD HDMI HSYNC -1.26 ns. HD Analog 6977 cells, 27 block RAM.
v0.1.0 built 2026-12-23. Concept round 27, approved by Ron. The controls and the first six presets are the page's.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 8; 0.1.0 had seed 1. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.0 did). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         81.67      6,969  27
  HD HDMI           89.12      6,973  27
  HD Dual           84.76      7,081  28
  HD Standalone     84.88      6,899  27
  SD Analog         85.84      7,122  28
  SD HDMI           80.80      6,997  30
  SD Dual           75.23      7,222  31
  SD Standalone     77.55      7,016  30
  HD HDMI HSYNC pin skew -0.70 ns (good is above about -1.1).

What it does
  The room goes dark and a patterned lamp is thrown across whoever is in it. The pattern is light: it moves sideways where the scene stands
  up toward it, so it flows round noses and brows; what turns to the lamp (upper left) is bright, what stands in the way leaves a soft
  shadow, and the live picture shows only where light falls. No frame memory and no depth sensor: "height" is the picture's brightness,
  smoothed on a map of 80 x 45 cells, so light things stand out and dark things lie back. What moves by itself is the drift (K4), the
  slow turn of the Rainbow lamp, the water and the slow wander of the rings' middle.

Controls
  K1 Pattern      1 Blinds, 2 Spectrum, 3 Dots, 4 Grid, 5 Rings, 6 Leaves, 7 Pool, 8 Words (default 2)
  K2 Size         34 to 190 lines of a 1080-line picture, finer at the low end (default 30 %)
  K3 Angle        -90 to 90 degrees; 50 % upright, Blinds level (default 50 %). Turns about the middle of the screen
  K4 Drift        stands still at 50 %; 140 pixels a second across and 36 down at either end (default 56 %)
  K5 Lamp         1 White, 2 Warm, 3 Pink, 4 Rainbow (runs over the width, turns once in about 17 s); the second lamp is blue, blue, teal,
                  or the hue opposite (default 1)
  K6 Camera       camera strength (default 100 %). At 0 a pale wall with slow round swells
  S7 Edge         Sharp / Soft
  S8 Lamps        One / Two: the second one from the right, plain stripes of its own whatever the pattern, bent the other way
  S9 Room         Dark / Lit: 1 % or 11 % light between the pattern, a little bluish
  S10 Pattern Is  Light / Shadow
  S11 Source      Video / Osc
  P12 Bend        0 % the flat pattern .. 60 % (default) .. 100 % lines closing into rings round every form (headline). 620 pixels x P12^2
  Presets: Init, Blinds, Net, Rings, Words, Two Lamps, Leaves (soft, lit room), Pool (lit room).

Engine (one latency in every mode: processing_delay_clks 44)
  Built on the round 26 base (.r26_work/base/r26base): timing, input, the map read as a smooth curved surface, output with [1 2 1] on Y, U
  and V and white at 767.
  map       80 x 45 cells of 24 lines, 8 x 8 samples each, a sample two pixels. A new field counts half, what the map held before the other
            half. The whole picture is drawn from one map: a row is only overwritten when no line needs it any more, so nothing tears.
  bend      the map x the bend is folded into the numbers the walk along the line starts from; after that the pattern's place is whole
            numbers only, exact to the last pixel, and stripes, dots, grid, rings, leaves, water and letters all read the same two places
  radius    dots and rings: six turns that bring one axis to 0, one adder pair a turn
  letters   8 x 8 points of 2 bits, 32 of them in one block RAM, read four points at a time and cut: smooth letters at any size
  leaves, pool   one tile of 32 x 32 numbers read at two places every eight pixels, straight lines between
  edge      as wide as a good pixel at this spot; where the lines come closer than four pixels they fade to their average
  light     worked out per cell and line as darkness in 1/64 octaves, so everything that multiplies is one sum: evening out the scene, the
            fall-off to the corners, the lean, the shadow, for both lamps, by turns through one adder and one table
  shadow    a horizon handed from cell to cell and row to row that sinks on its way
  colour    each lamp x pattern colour is a table entry in Y, Cb, Cr, fitted together with the soft shoulder's own colour curve, so it
            comes out as if red, green and blue had been multiplied and bent one by one
  processor once a field, 507 of 512 words: knobs and their glides, automatic levels, drift, sine and cosine, all steps of the patterns

Learned here
  - Two fields of an interlaced source see different lines, so a map taken from each shook the stripes by about a pixel, 30 times a second,
    on a still picture. The mean of this field and what the map holds (the RAM's free read slot, 54 cells) took the change from field to
    field from 9.4 to 4.1 of 1023 there, and what camera noise does to the lines down by a quarter to a half on every raster. The extra
    field of delay can't be seen.
  - A pair of pixels a sample instead of one costs four cells and takes a quarter of the noise away.
  - "or 7" as the darkest a light may be rounds every value to steps of 8: contour lines in blocks. Put it in only below 8.
  - A radius from five turns is a polygon: a corner every 7 degrees that shows on large rings. The sixth turn as a small sum needs no stage.
  - Everything that multiplies light belongs in logarithms: five products and two lamps came down to one adder.
  - A soft edge on letters of few points shows the points, and a veil between them. Cut higher as well as wider.
  - What a cell of a pattern keeps for its width (the dots' hue) must also be loaded before the line starts, or the left edge has the hue of
    the line's end above it.
  - A shadow test on a curved map finds shade on every slope: a dead zone of a hundredth of the range took a dark hairline off each row of cells.
  - Noise read every eight pixels needs its places to 1/128 of a point, or edges comb.
  - A tile of noise laid over itself repeats soon; stretch one copy to twice its width and the repeat is gone from the screen.

How it differs from the stills on the page
  - The letters are others in another order, drawn from fewer points: a little rounder. Words is a tenth darker.
  - The brightest colours are a touch stronger: the page bends red, green and blue one by one, the chip bends the light and lets the colour follow.
  - The second lamp throws plain stripes for every pattern (planned), as sharp and as large as the first one's, at a fixed brightness.
  - The map is a little softer than the page's (about 14 pixels against 10): eyelids and lips bend a little less.
  - Soft letters (S7) do nothing on the page; here they are thinner and out of focus. The rings' middle wanders instead of drifting away.
  - Osc is two waves instead of three.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle; its lines step a little on slanted stripes at 480i and 576i, and the
  letters of the preset Words can still be read.

Checked in simulation (the real circuit, random codes in blanking)
  - the page's six looks beside the approved stills, same clip and moment. Mean light of 255, page / chip: Spectrum 60 / 63, Blinds 65 / 68,
    Net 46 / 48, Rings 49 / 51, Words 38 / 34, Two Lamps 71 / 74
  - every knob at 0 / 50 / 100 % and every switch; all eight patterns at the smallest and the largest size, at 100 % Bend, and soft with two
    lamps in rainbow light; the street clip in motion; Init at 1080p, 720p, 1080i, 480i, 576i and 480p
  - camera noise on a still scene, light that changes from field to field (mean of 1023 / % of the picture over 16 / over 64). The film itself:
    11.4 / 25 / 0.00
      drift stopped   Init 4.6 / 3.9 / 0.00 (man), 4.4 / 3.5 / 0.00 (woman)   Net 3.3 / 4.3 / 0.01   Words 2.4 / 3.1 / 0.00
                      Rings 5.6 / 8.3 / 0.15 (eye)
      as the preset   Init 5.4 / 6.1 / 0.02   Blinds 4.5 / 6.0 / 0.02   Net 3.9 / 6.2 / 0.03   Two Lamps 4.9 / 4.4 / 0.00
      drifts          Leaves 2.5 / 1.2 / 0.00   Pool 4.7 / 7.8 / 0.01   Words 6.6 / 15 / 0.35   Rings 11.6 / 21 / 2.9: the pattern moving
  - a flat wall with camera noise: white 7.7 / 13 / 0.67, grey 6.1 / 6.9 / 1.19, black 4.9 / 5.8 / 0.00
  - 1080i, the same picture in both fields: 4.1 to 6.1 of 1023 from field to field; the input's own lines differ by 2.7 to 6.4
  - power-up: straight stripes that flow into place in half a second, the light settled after a second or so. A cut to another scene: one field on
    the old map, over by the fourth
  - the processor is done after at most 5,672 clocks; at 480i, the tightest, it has about 6,560
  - a line start that wanders by a clock: 3.8 of 1023, 0.2 % over 64. Full-scale colour ramps, super-white and super-black: no sum wraps
  - moving clips at 720p and 1080i, first 12 lines: no tear. P12, K2 and K3 turned slowly from end to end: no jumps
  - 2,000 fields at full drift and the smallest size with Spectrum, Dots, Pool, Words and two lamps in rainbow light: no jump where a counter
    wraps
  - Init at all 15 video timings, on the build before the last change (since then a map cell is the mean of two fields)

Only hardware can tell
  - the camera's colours with this HD HDMI placement. Red and blue have changed places on other programs after a rebuild; the cure is
    another seed.
  - thick HD HDMI bars: these are bright, hard stripes in motion. The output smoothing is in on all three channels and white is at 767.
  - whether the drift and the turning of the Rainbow lamp have a good speed on a big screen

Build (stock)
  8 of 8, seed 1 on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         85.22      6,990  27
  HD HDMI           89.92      6,982  27
  HD Dual           79.08      7,075  28
  HD Standalone     90.74      6,894  27
  SD Analog         80.98      7,111  28
  SD HDMI           84.33      7,007  30
  SD Dual           78.11      7,201  31
  SD Standalone     79.85      7,023  30
  HD Analog on other seeds: 77.46 (2), 87.79 (3).
  HD HDMI HSYNC pin skew +0.27 ns (good is above about -1.1).
  It is full: 10 cells under the gate of 7,000, one block RAM left on SD Dual, five words left in the processor.
