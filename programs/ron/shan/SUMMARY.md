SHAN (programs/ron root)
v0.1.3 (2027-01-02): named settings.
  K4 Colour has 8 named settings (Ink, Blue Green, Autumn, Plum, Night, Gold, Moss, Cinnabar) instead of numbers; it starts on Ink as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.2's, repacked (compared, identical).
v0.1.1 built 2026-12-22. Concept round 26: a left-out still on the page (one picture, no control map), asked for by Ron.
The controls, the presets and the program's own landscape are mine.
0.1.1: no more tear at line 8 in moving scenes. Lines 0 .. 7 can only show the last field's first row of cells; the next eight lines
now go over from it to this field's, where 0.1.0 switched at once. Twelve cells, nothing else has changed.

v0.1.2: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.1 and 0.1.2 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.2 (stock LZX, seed 1). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         93.74      5,646  24
  HD HDMI           88.73      5,654  24
  HD Dual           86.15      5,774  25
  HD Standalone     91.09      5,672  24
  SD Analog         90.19      5,793  25
  SD HDMI           88.28      5,698  27
  SD Dual           92.23      5,876  28
  SD Standalone     90.92      5,807  27
  HD HDMI HSYNC pin skew -0.61 ns (good is above about -1.1).

What it does
  The picture as an ink landscape. Brightness is distance, in 2 .. 8 steps, dark is near. Where a nearer step begins there is a
  mountain ridge, darkest at its line; from there the ink runs out down the slope into bare paper, in streaks when the brush is
  dry. Mist drifts between the ranges, firs stand on the ridges, a red seal is in the corner. No camera pixel is shown and
  there is no frame memory, so a still camera gives a still landscape. What moves by itself is the mist (and, at Camera 0 %,
  the program's own ranges).

Controls
  K1 Ranges   2 .. 8 steps from the paper to the nearest range (default 6)
  K2 Mist     none .. thick banks that leave only the nearest ridges (default 45 %)
  K3 Brush    0 % wet, even washes .. 100 % dry, streaks and broken ridge lines (default 28 %)
  K4 Colour   1 black ink on old paper, 2 blue and green, 3 to 7 others (5 is a night, pale on dark blue), 8 red
  K5 Smooth   how much of the scene's detail the ridges follow (default 45 %)
  K6 Camera   camera strength (default 100 %). At 0 the program's own mountains slide past each other; half way the scene is
              folded into them
  S7 Near     Dark / Light: which end of the picture is nearest
  S8 Trees    Bare / Pines (default Pines)
  S9 Print    Painting / Rubbing: ink on paper, or a stone rubbing, light on black
  S10 Sun     None / Sun: a disc behind the ranges, a moon in the night colours
  S11 Source  Video / Osc
  P12 Ink     0 % a dry line under each ridge .. 72 % (default) .. 100 % full ink, flat layers like cut paper (headline)
  Presets: Init, Dry Brush, Splashed Ink, Blue Green, Red Sun, Rubbing, Night, Scroll. Night and Scroll are the program's own
  mountains (Camera 0 %).

Engine (one latency in every mode: processing_delay_clks 100; the picture is about 24 lines late at 1080p, more with Smooth)
  Built on the round 25 base (timing, input, Osc, cells of 8 x 8 pixels, smoothing, automatic levels, slopes, output with its
  [1 2 1]). All ink is one number a pixel, 0 .. 255 in 1/32 octave of light let through. Wash, streaks, mist, the ridge's line and
  a fir each give such a number and they are added, so nothing on the pixel's way is multiplied.
  distance  "how much ink has run out since the ridge above" has to come from above, without a frame memory: one state for each
            column of 8 pixels, {tone, D}, updated once a line. Same tone as the line above: D grows by the column's own step. A
            nearer tone: a ridge, D = 0. Then D is never more than a neighbour's of the same tone plus the way across, so ink
            spreads sideways from a slope too. Pixels between two columns take a straight line between them.
  ridges    (tone's edge - brightness) / slope = pixels to the ridge below: the line's width, and the firs standing on it.
  firs      two rows of trees in cells of 48 pixels, a table for where and how wide; a tree is "distance to the ridge + distance
            from its middle line < its height", so its shape costs two sums.
  streaks   512 numbers, looked up by column, tone and a height that differs from column to column, straight lines between
  mist      16 x 16 points of 4 bits drifting over a grid of 64 x 32 pixels, starting at nothing on every ridge
  processor 887 of 1,024 words. After its work for the field it keeps writing the picture's tables, tone by tone, until the next field:
            64 colours for each of 8 tones, how light the ink is up a slope, the ink lost a line (32 columns a tone), the streaks.
            It waits while a line is drawn. All eight tones take 0.6 of a field at 1080p, 0.8 at 720p, 2.5 .. 5 at SD, so
            a turned knob reaches the picture within 1/10 s even at SD.

Learned here
  - A state a column that is updated line by line can carry "distance below an edge" all the way down the picture. It needs its
    neighbours, or every column streaks on its own, and it needs to know that a neighbour is still above the ridge:
    without that the slopes showed a small step every 8 pixels (terraces, plain at P12 = 0).
  - The column outside the picture must not count as "still above the ridge": ink then runs in from the right edge.
  - A dither test "mist < random" leaves out one pixel in 128 where there is no mist at all: make the random number odd.
  - VHDL names do not tell upper from lower case: a constant C_A and a signal c_a are one name.

How it differs from the still on the page
  - Firs, a real seal (the still had noise in it) and the thin line along the ridges are new. The still was softer.
  - The paper is darker than on the page: white is 767 on the way out, as in every program of this base.
  - The picture sits about 24 lines lower (the base). In the top 20 lines the ridges stand upright.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle, coarser, since a cell is still 8 pixels wide; the finest
  streaks and the smallest firs are lost there.

Checked in simulation (random blanking and random RAM collisions)
  - Init beside the page's still, and all eight presets beside an integer model of the same arithmetic
  - every knob at 0 / 50 / 100 % and every switch, on two scenes; moving footage of the street, eight moments in 0.7 s (the
    footage before the last fixes to the slopes and the edges)
  - all timings: 1080p, 720p, 1080i, 480i, 480p, 576i, 576p and their 50 / 24 Hz twins; first and last lines and columns
  - the same input every field, no mist: identical fields in 6 cases (720p, 480i, 480p, 576i) once the automatic levels stand
  - the step in light from line 7 to line 8 on the moving Walk clip, 720p: 22.5 in 0.1.0, 10.2 now, like the lines around it
  - camera noise on a still scene, % of the picture whose light changes by more than 16 / 64 of 1023 from field to field: Init
    2.0 / 0.5 (street 2.4 / 0.7), Dry Brush 1.7 / 0.5, Splashed Ink 1.0 / 0.3, Rubbing 2.1 / 0.6, Blue Green 1.5 / 0.3, Red Sun
    1.4 / 0.3. It sits on the ridge lines and the firs
  - K2, K3, K5 and P12 turned from end to end in 1.7 seconds on a still scene: no jumps
  - the processor's tables against floating point: colours within 0.6 of an 8-bit step, ink within 1.5 %
  - power-up: right levels after about 0.7 s, in small steps

Only hardware can tell
  - whether thin ridge lines and firs are calm on a real camera, K5 at 0 % most of all
  - thick HD HDMI bars: the output smoothing is in, but Dry Brush is full of thin streaks
  - the camera's colour with this placement does not matter here: Shan draws its own colours

Build (stock)
  8 of 8, seed 1 on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         87.59      5,656  24
  HD HDMI           79.90      5,655  24
  HD Dual           88.73      5,773  25
  HD Standalone     86.15      5,684  24
  SD Analog         92.46      5,786  25
  SD HDMI           90.35      5,687  27
  SD Dual           88.68      5,878  28
  SD Standalone     92.28      5,814  27
  HD HDMI HSYNC pin skew +0.07 ns (good is above about -1.1).
  About 1,400 cells and 3 block RAMs are free under the size this board takes comfortably.
