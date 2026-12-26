CHORALE (programs/ron root)
v0.1.0 built 2026-12-26. Concept round 32 (complicated pattern generators); Ron approved it from six stills.

What it does
  Stained glass made by waves. Two families (A and B) of two to six plane waves each, with 4, 6, 8, 10 or 12-fold symmetry, are added up at every place;
  the two sums are a place (w0, w1) in a painted plane. The painting is rings round its middle, cut into panes by the direction in which the sum
  rises. Every pane is a rod of glass, bright along its middle; every line of leading is about 3 units wide, whatever the waves do, because each
  distance is divided by how fast the painting moves past at that pixel. Inside the first ring the painting starts again at half the size, and
  again inside that (eight times). Nothing is stored, the symmetry is exact, and the picture never repeats in a session: four slow clocks (22, 27,
  32 and 35 seconds) swing the blend, the gain, the panes and the angle between the families.

Controls
  K1 Symmetry  4 / 6 / 8 / 10 / 12-fold (default 6-fold)
  K2 Harmony   Octave / Diagonal / Skew / Third / Far: how much shorter the waves of B are than those of A (1.4 to 4.2 times) and how they are
               turned; the 25 pairs are the page's (default Diagonal)
  K3 Blend     the weight of B, 0.10 to 1.15, and the angle between the families (default 46 %)
  K4 Painting  Rose Window (rings of panes, beads, diamonds and stripes in turn, petals in the hearts) / Rings (striped rings whose colour changes softly
               on the way round) / Harlequin (twice the panes, every other pair of rings half a pane on) / Beads (strings of beads with eyes; 1, 2 and
               4 times the symmetry a ring)
  K5 Palette   Cathedral / Lapis / Orchid / Opal / Ember / Ice: three families of glass, two tones each
  K6 Camera    camera strength (default 100 %). The smooth camera pushes the rings outward, the live one sets how much light each rod gets and
               adds white in the brightest places. 0 %: the generator alone
  S7 Leading   Off / On (default On). Off with Glass Lit: every ring is a step, lit at its inner edge
  S8 Mirror    Off / On: four mirrored quarters about the middle (default Off)
  S9 Drifting  Off / On: the families travel apart, A at 14 units a second, B at 10 in another direction (default Off)
  S10 Glass    Lit / Glow: light behind glass, or tubes on black (default Lit)
  S11 Source   Video / Osc (default Osc: soft lights that wander over the glass)
  P12 Gain     how much of the painting is used: a rosette holds 1 ring at 0 %, 3 to 4 at the default 45 %, 5 to 8 at 100 %; the median pixel lies
               0.4, 1.2 and 2.4 rings from a heart (headline)
  Presets: Init, Ember Crystal, Lapis Beads, Ice Twelvefold, Opal Eightfold, Face in Glass (Video): the six stills; Mirror Orchid (S8, S9),
  Far Choir.

How it differs from the stills
  - The built-in lights (Osc) are weaker than a camera on purpose: the still has to be the still most of the time. They push the rings by up to about
    half a ring and touch about a third of the picture at any moment.
  - With a camera the push is a quarter stronger than the shader's number: the page evens out the light of a clip before the shader sees it, the
    program has no such step. The face reads the same.
  - The eyes in the beads grow with the bead (from 18 units) instead of appearing at 22.
  - Hoops in wide rings start at 32 units wide, at once (over 3 units every other pixel); the shader fades them in between 24 and 34.
  - Where two panes of different colour meet without leading, and at the limit where a narrow ring becomes one plain rod (11 units), the border is a step
    of whole pixels.
  - Where a ring is just being born on a ridge its first line is a row of ragged black specks (the waves are worked out only every 4 lines and 8 pixels).
  - The seam of the direction (one straight cut a rosette has in the shader where the panes do not come out even) is closed: panes 16 of 16 and 20 of
    20 have the first pane's colour.

Engine (one latency in every mode: processing_delay_clks 72)
  Shell of round 32 (timing class, own avid, input, Osc, smooth camera, once-a-field processor, output with [1 2 1] on Y, U and V, white at 767).
  Everything is measured in units of a 1080-line picture; SD takes the 4:3 middle.
  waves      a row of nodes for every 4 lines, a node for every 8 pixels: up to twelve cosines (a table with slopes, phases of 15 bits), times the field's
             three factors: w0, w1 and Q = (w0 ** 2 + w1 ** 2) / 2. 32 clocks a node: 7,900 of the 8,800 clocks of four lines at 1080. The rows lie in
             8 block RAM
  between    a quadratic spline each way for w0, w1 and both slopes of Q, by forward differences: two adders a number, no multiplier. Q's slope is
             the direction uphill; the splines are why the spokes are straight lines and not a chain of facets
  length     |w| the cheap way (the longer side, or 7/8 of it and half the shorter), + the camera's push = the place in the painting, 11 bits below the
             ring number. In the first ring: up to 8 halvings, one shifter
  direction  logarithms of both slopes, their difference into an arctangent table: 8192 steps a turn, + the panes' slow turn
  widths     how fast w moves, from the splines' steps along and down, joined as logarithms; the steepness across the ring from the slopes of Q;
             how fast the direction turns from the line above. Every distance to an edge becomes a logarithm, so "in pixels" is a subtraction,
             and the least of them is the leading: 16 steps over about 1.5 pixels
  painting   ring number and pane number choose family and tone; hoops, stripes, beads and eyes are more distances
  light      rod, hoop, glass, leading and camera are added as logarithms; two tables take the sum back to light and to colour (Cb and Cr in turns)
  camera     a running mean along the line and down the lines (one block RAM) pushes the rings; live light + 1/8 of what differs from the mean goes
             through a curve into the light sum
  processor  364 words of program, once a field in vertical blanking: time, knobs (held, glided), the twelve waves' steps and starts. The slow swings
             are the time times whole numbers modulo one turn, so nothing jumps when the clock wraps. Its results are copied when the field starts
  RAM        processor 4, tables 9 (cosine, logarithm, arctangent, glass, rod, light, colour, camera curve, leading), rows of nodes 8, waves 1,
             products 1, the line above's direction 1, a delay 1, live picture 1, smooth camera 1. 27 in all

Learned here
  - A picture made of a few smooth waves needs them only every 8 pixels and 4 lines, if what lies between is a quadratic spline and not straight pieces. Its slope
    is then continuous, and the slope is what draws the spokes. With straight pieces every spoke was a broken line.
  - The direction uphill must come from the spline of Q = |w| ** 2 / 2 itself, not from the slopes of w0 and w1 put together: one quantity, no products.
  - Straight spokes in wide calm rings are a matter of the nodes' noise, not of the angle's bits: with a few more bits in the cosine (value 13,
    slope guessed for its top bits), the phase and the sums, the wobble fell by half at every size, for 12 cells.
  - Lay every estimate where its pixel is. The width came from steps across (between two nodes) and slopes down (at a node): half a cell apart, and
    rings that are the same width on both sides got hoops on one side only. Taking the mean of two neighbouring slopes cured it.
  - Where a number decides between two looks and hardly changes from pixel to pixel, its last bit draws a comb. If the looks differ in light only, let every
    other pixel (a chessboard) decide for the other look over the last two steps: after the output's smoothing that is an even half tone.
    If they differ in colour it does not work: Cb and Cr come from alternate pixels, and the chessboard becomes coloured lines.
  - Products and quotients as sums of logarithms: light, leading, camera and distances share one kind of adder; the tables are 256 x 16.
  - Store what will be subtracted upside down (names ending in n): a - b becomes a + bn + 1 and costs one cell a bit, without a row of inverters.
  - An 8-bit counter for rows of nodes wrapped at line 1027 of 1080. Count the rows of the largest raster first.
  - The base shell's smooth camera fell below 0 on areas that are exactly black, and wrapped to white: + 31/64 in the difference (found while Ardabil was built).
    It also took in the first pixels of blanking at the right edge; here it stops with the picture.
  - The built-in lights must know that SD shows the 4:3 middle, or they lie 240 units elsewhere in the pattern than at HD (found while Ardabil was built).
  - Phases of slow clocks as time x a whole number, modulo one turn: no clock ever jumps, and no clock needs a register of its own.

What is not perfect
  - See "How it differs": pixel steps at colour borders without leading; combs a few pixels long where a ring's width sits just at the plain limit.
  - Fine petals and nests near a heart are finer than a pixel: they melt into their mean in four steps, and what is left moves as a fine shimmer.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of it, rosettes are round. At 480 lines the leading is one to one and a half
  lines wide, rings narrower than about 5 lines are plain rods, and the innermost nests are coloured dots.
  With 480i, 576i and 1080i both fields draw the same lines (the hardware gives no field number).

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written, codes in blanking)
  - The circuit against a model of its arithmetic, pixel by pixel, at 1080p, 1080i, 720p, 480p, 480i, 576p and 576i, with and without Mirror: the
    same numbers (but for a few pixels in the last four columns, where a bead's eye takes its size from four pixels further on)
  - The six stills at 1080p and 720p beside the page's; all 25 pairs of Symmetry and Harmony, the four paintings in the six palettes with Leading and
    Glass both ways (in the model)
  - Every control at both ends and in the middle; Gain moved while it runs glides, a stepped knob switches at once
  - Power-up: one black field, then the picture. The stepped knobs holding their label's number, as after power-up, against the knob positions of the
    same labels: 0 pixels differ
  - The first and last columns and lines: the picture goes to the last pixel on all four sides
  - Lines that wander by a clock (480i, 480p, 720p): no line breaks
  - The built-in lights lie in the same places of the pattern at 1080p, 720p, 1080i, 480i, 576i and 480p
  - Camera: man, woman, dance, moving footage of two people; exactly black areas beside white ones stay black (Camera at 100 % and at 45 %)
  - Flicker, one frame of a clip held still with fresh camera noise on every field (720p; the picture's own motion is in it): share of the pixels whose light
    changes by more than 64 of 1023 from field to field: Init 1.0 %, Ember Crystal 2.1, Lapis Beads 5.3, Ice Twelvefold 1.2, Opal Eightfold 1.5,
    Face in Glass 0.9. Without a camera the program changes 0 to 20 % more from field to field than the shader does.
  - All fifteen timings: the same picture, 72 clocks in every one
  - The clock's wrap (after 18 minutes at 60 fields a second), in the processor's program at four settings: no number moves more than at any other moment
  The stills, knobs, flicker, moving footage, power-up and wandering lines were looked at with the circuit before its last change, the three lines that move
  the built-in lights at SD. HD is the same with them: 0 of 921,600 pixels differ at 720p. Not looked at: Drifting in motion (one still only), long runs.

What only hardware can tell
  - Hue. The program works in Cb / Cr and swaps at the output, as every program on this shell does.
  - Bars on HD HDMI. Leading is black against bright glass, with sharp edges in slow motion. The output has the [1 2 1] on Y, U and V and white at 767,
    which was enough for Damier; if it bars, widen the chroma smoothing first (CLAUDE.md, wrinkle).
  - Whether the finest nests and the beads of Lapis Beads shimmer on a large screen, and how the leading reads on SD, where it is one to two lines wide.
  - How strong the camera should be: the push and the light were set on clips, not on a live camera.

Build
  Stock LZX build, router1, 8 of 8 configs on seed 1 (no seed line, no config needed the fallback), 2026-12-26.
    HD Analog      85.52 MHz   6,905 cells   27 block RAM
    HD HDMI        87.47 MHz   6,905         27
    HD Dual        85.47 MHz   7,006         28
    HD Standalone  83.17 MHz   6,908         27
    SD Analog      78.93 MHz   7,042         28
    SD HDMI        78.86 MHz   6,950         30
    SD Dual        73.46 MHz   7,130         31
    SD Standalone  85.70 MHz   7,040         30
  (HD needs 74.25 MHz, SD 27.) HD HDMI: HSYNC against the clock -1.29 ns at the builder's seed (seed 3 read -1.67 ns); not swept further.
  The same circuit without the three lines that move the built-in lights at SD, on HD Analog seeds 1 / 2 / 3: 89.6 / 76.6 / 90.3 MHz. The path that decides
  is the timing class into the row numbers, which stand still during a picture.
  One more block RAM would fit (SD Dual has 31 of 32); on HD Analog about 100 cells are left below 7,000.
  No reversed "integer - signed" sites, no sum of a number with itself, no block RAM collision logic.
  The camera's colour is not used (light only), so a wrong tint from the input pins' placement cannot show here.
