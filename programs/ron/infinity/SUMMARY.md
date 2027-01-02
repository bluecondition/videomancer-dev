INFINITY (programs/ron root)
v0.1.3 (2027-01-02): named settings.
  K5 Colours has 5 named settings (Rose Violet, Ice, Red, Gold, Colour Ring) instead of numbers; it starts on Colour Ring as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  At program load the firmware writes the start name as its number, not a knob position; the program takes it that way until the knob first reads a position.
  Build (stock LZX flow on core 1.0.3, seed 4, 8 of 8): MHz HD Analog 91.89, SD Analog 91.05, HD HDMI 90.67, SD HDMI 98.15, HD Dual 90.45, SD Dual 91.34, HD Standalone 93.25, SD Standalone 93.55; HD HDMI HSYNC +0.17 ns. HD Analog 6827 cells, 27 block RAM.
v0.1.1 built 2026-12-23. Concept round 27, from the page's left-out pile, picked by Ron.
  v0.1.0  first build
  v0.1.1  steadier lines: camera noise and interlaced sources move them much less. Nothing else changed.

v0.1.2: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.1 and 0.1.2 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.2 (stock LZX, seed 4; 0.1.1 had seed 1. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.1 did). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         92.58      6,801  27
  HD HDMI          101.83      6,801  27
  HD Dual           96.09      6,903  28
  HD Standalone     93.14      6,749  27
  SD Analog         87.43      6,942  28
  SD HDMI           82.74      6,827  30
  SD Dual           94.89      7,038  31
  SD Standalone     88.59      6,878  30
  HD HDMI HSYNC pin skew +2.40 ns (good is above about -1.1).

What it does
  An infinity mirror: the outlines of the camera picture are neon tubes between two mirrors. The front tubes are drawn smooth and in
  full; behind them sixteen reflections of the same drawing run away to a point, each one smaller, darker and in the next colour, each
  in its frame of lamps, and the light of all of them adds up to one glow. No frame memory: a map of 80 x 45 cells of the picture's
  brightness, one field old, is all there is of the picture; a tube is a line of equal brightness on it.

Controls
  K1 Gap       how much smaller every reflection is than the one before: 5 % .. 24 % (default 30 %)
  K2 Lines     1 .. 5 tubes from dark to light in the front drawing (default 3); the reflections always have the middle one
  K3 View      where the point lies they run to, left .. right (default 65 %); it sways slowly by itself
  K4 Travel    50 % stands still; right of it the reflections run away from you, left of it they come toward you, up to one step in
               1.25 s
  K5 Colours   1 Rose to Violet, 2 Ice, 3 Red, 4 Gold, 5 the ring of colours, slowly turning (default 5)
  K6 Camera    camera strength (default 100 %). At 0 a drawing of its own: diamonds inside each other
  S7 Every Other   Same / Mirrored: every other reflection is the other way round, like in a real pair of mirrors
  S8 Frames    Lamps / None
  S9 Live Picture  Off / On: the camera itself, half as bright and in colour, behind it all
  S10 Path     Straight / Spiral: every reflection turned a little further
  S11 Source   Video / Osc
  P12 Depth    0 % the front drawing alone, then one reflection after the other, 100 % sixteen (default 95 %, headline)
  Presets: Init, Rose To Violet, Ice, Four, Both Ways (S7), In Front (S9), Spiral (S10), Travel.

Engine (one latency in every mode: processing_delay_clks 32)
  Built on the round 26 base: timing, input, Osc, the map with its smoothing and automatic levels, output with [1 2 1] on Y, U and V and
  white at 767.
  front      the map as a smooth surface (quadratic B-spline) with its two slopes at every pixel; distance to the line = height / slope,
             in logarithms; light and colour out of a table of 128 distances.
  steady     a cell of the map keeps its old value until the new one is a whole step (1 of 256) away from it, so noise moves no line. The
             two fields of an interlaced source see different lines; there a cell goes only halfway to its new value.
  copies     for every block of 4 x 4 pixels all sixteen copies are asked in turn, one a clock, where in the map the block lies in them and
             how far their line is there. The nearest one wins: copy, distance and direction are kept, and the pixel draws a straight
             piece of line from them. Four lines of picture are sixteen copies' worth of time at 1080 lines, thirteen at SD.
  shadow     a front tube darkens what lies behind it, so the drawing stays in front.
  glow       in every cell of the map two blocks add up what every copy gives them, its glow at that distance times its colour. The
             sums ease down the screen and along the line. A copy's glow reaches as far as its size lets it.
  flat places  a tube fades where the picture is nearly flat (less than 6 of the map's 256 steps a cell): there it would only show the
             camera's noise.
  travel     the copies' colours belong to them and travel with them. The one that reaches the glass fades over the last fifth of a step
             and comes back at the far end.
  processor  981 of 1,024 words, once a field (up to 47,000 clocks): knobs, automatic levels, the steps of sixteen copies through the map,
             and the colour tables of four copies a field. It changes some of its own instructions to walk through tables.

Learned here
  - A line's distance from height / slope needs no more than one look into the map (four cells) for each copy: sixteen copies
    cost sixteen clocks, not sixteen engines.
  - The nearest line alone looks like wire. What makes it light is the SUM of all copies' glow, and that sum can be as coarse as the
    map: two blocks a cell, eased, one block RAM.
  - The slope that was stored one clock before it was complete made the tubes jump in thickness at every row of cells. It looked like
    a rounding fault; the clock at which each half of a sum is ready is the first thing to check.
  - "36 - x" with a signed x: the GHDL trap again (built the other way round). The scan before the build found it.
  - Things that jump from the near end of a loop to the far end must be dark at both ends, their glow too.
  - Reading the map's old values takes clocks away from the reflections. One look per cell ran over by 13 clocks at NTSC and pushed every
    second row of blocks to the side; two cells per look, and leaving out one look that nobody used, fit with 39 to spare.

How it differs from the stills on the page
  - The page drew edges from a map of 320 x 180 points. Here a tube is a line of equal brightness on 80 x 45 cells: long smooth curves,
    fewer small strokes. Faces show as eyes, mouth and outline, not as portraits.
  - Sixteen reflections instead of seventeen, thirteen at SD.
  - A reflection is made of short straight pieces: up close corners and crossings show small breaks.
  - K2, K4, S10 and the ring's slow turn are new or changed: on the page K2 was the size of the details and K4 the speed of the sway.
  - The far reflections are a little brighter than on the page.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle, with thirteen reflections, coarser and with less glow.

Checked in simulation (the real circuit)
  - the six stills of the page, same clip and moment; every knob at 0 / 50 / 100 % and every switch; all eight presets at 1080p; Init at 1080p,
    720p, 1080i, 480i, 576i and 480p; a moving scene, eight moments
  - camera noise (1.2 %) on a still scene at 720p after 80 fields, travel stopped: 1.5 to 1.7 % of the picture changes by more than 64 of 1,023
    from field to field (v0.1.0: 3.6 to 3.9 %). Without any noise it is 1.2 %: the slow sway of the point the reflections run to. Interlaced: 480i 5.4 % (13.4), 576i 6.0 %
    (15.0), 1080i 2.4 % (6.9).
    After power-up or a cut the automatic levels take about half a second; tubes in flat places move until then.
  - travel at full speed both ways through the jump: no flash, the whole picture's light changes by 0.7 % at most from field to field
  - the processor's steps, sizes and colours against exact arithmetic
  - line starts that wander by a clock (3 % of the picture changes by more than 64 of 703); power-up: black for one field, complete after five;
    a cut: one field shows both scenes, then the new one stands

Only hardware can tell
  - the camera's colours with this HD HDMI placement (they only show with S9 On; the tubes have their own colours)
  - thick HD HDMI bars: thin bright lines on black, in motion. The output smoothing is in and white is at 767.
  - whether the travel at K4's ends is too fast on a big screen

Build (stock)
  8 of 8, seed 1 on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         94.86      6,796  27
  HD HDMI           99.58      6,798  27
  HD Dual           92.36      6,914  28
  HD Standalone     98.79      6,736  27
  SD Analog         93.34      6,935  28
  SD HDMI           83.51      6,832  30
  SD Dual           92.25      7,046  31
  SD Standalone     92.07      6,876  30
  HD HDMI HSYNC pin skew +1.30 ns (good is above about -1.1).
  Block RAM is full: SD Dual has one left. The processor has 43 words left. About 200 logic cells are free under the gate of 7,000.
