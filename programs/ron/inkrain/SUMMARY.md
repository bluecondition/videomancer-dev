INK RAIN (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Ink has 5 named settings (Black, Blue, Sepia, Blue Rain, Red Rain) instead of numbers; it starts on Black as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-28. Concept round 34 (crossbreeds of approved programs): Harp (the mechanism: strokes that end where the scene stops them, a tracer,
a glide) x Shonen (the surface: a page of ink). Approved by Ron from one still. The controls, the motion and the looks are the builder's.

What it does
  A manga page in the rain. The live picture is printed as ink on paper: solid black where it is dark, a screen of dots at 45 degrees for the tones
  between (large dots on the dark places, small ones on the light places, bare paper above), a black outline along every edge, and a border round the
  sheet (paper, then a thin line). Over the page falls rain drawn with a pen: slanted strokes, all parallel, each in dashes that are thin at the top
  and thick at the bottom and run down along the stroke. The rain is "the other tone": black on the light places, paper-white on the dark ones. Every
  stroke falls until the scene stops it, and splashes there: a crown of seven short lines with a drop ahead of each, that opens and thins, and opens
  again.

Controls (all the builder's; * = taken from a parent's panel)
  K1 How Many *     52 .. 174 strokes across the picture (37 .. 11 units apart); default 50 % = 113, the still's
  K2 Slant *        the lean: slope = K2 - 50 % (upright at 50 %, 27 degrees either way at the ends); default 74 % = .24. A slow gust sways it, once in
                    17 s, by +-.045 at Init (+-.015 at slider 0 %, +-.065 at 100 %). Not an angle that goes round: the two ends are opposite leans
  K3 Pen *          thin pen .. brush: strokes and splashes x .5 .. x 2 thick, outlines from an edge of 7 % of the light's range (0 %) down to
                    3 % (100 %; 5 % at the default), dots 6.4 .. 15 units apart (9 at the default 50 %)
  K4 Speed *        the fall: x .12 .. x 2.5; at 50 % the dashes fall 407 units a second, the fast strokes (half of them) 1.75 times that; the splashes
                    open 1.6 and 2.8 times a second at 50 %
  K5 Ink *          1 Black, 2 Blue, 3 Sepia, 4 Black page with blue rain, 5 Black page with red rain (in 4 and 5 the rain has its colour on light and
                    dark places alike)
  K6 Camera         camera strength, default 100 %. Down: solid black and the dark places go, then the outlines, and small dots cover the sheet; the
                    scene stops fewer strokes, and the program's own ground comes up from below the picture: a slow wave (63 units high, 544 units long
                    at the default count, drifting) at 79 % of the height, on which the rain lands. 0 %: rain and splashes on a dotted sheet
  S7 Strokes *      Stop / Fall Through: below its stop a stroke goes on at half its thickness (the splashes stay)
  S8 Tone *         Dots / None
  S9 Print *        Positive / Negative: ink and paper change places (the border's line too)
  S10 Paper *       White / Newsprint (greyer, yellower paper; softer ink)
  S11 Source        Video / Osc (the base's moving lights)
  P12 Rain          the headline, the builder's: 0 % a drizzle on a light page (20 % of a stroke inked, splashes that reach 21 .. 34 units from
                    the stop, black below 12 % of the picture's range), 60 % the still (61 % inked, 35 .. 48 units, black below 27 %), 100 % a
                    cloudburst on a dark page (89 % inked, 45 .. 58 units, black below 37 %, the gust strongest)
  Presets: Init, Drizzle, Cloudburst, Blueprint (blue ink, Negative), Red Rain (ink 5, no dots), Empty Page (sepia, Camera 0 %).

Engine (one latency in every mode: processing_delay_clks 52)
  Harp's shell and parts (timing, input, Osc, the cells, the tracer, the glide, the processor), Burst's output stage ([1 2 1] on Y, U and V, white at
  767). Everything is measured in units of a 1080-line picture.
  cells      60 x 34 of 32 x 32 units (45 x 34 on 4:3), light 6 bits, colours 5 + 5: Harp's, for the tracer only
  strokes    up to 256 records side by side, r_sp apart (1/16 units), all leaning alike; stroke i stands in the middle of strip i. A constant table gives
             each: fast or slow, one of four dash lengths, where its dashes sit, when its splash opens
  tracer     Harp's: down one stroke after the other through the cells, to the first place that differs from what it came through (the largest of the
             three differences + a quarter of the others, the reference follows slowly, steps of 8 units and then 2)
  glide      between two pictures every stop goes a quarter of the way to its newest find, if that is more than 4 units away. A stroke that met
             nothing takes the ground
  strips     one adder a pixel and four clocks a line say which strip the pixel is in and how far from the stroke's middle; a window holds five
             strokes round it (how far above its stop this line is, the splash's turn)
  stroke     the dash's phase from two falling counters, the thickness along the dash by one small product, ink where the pixel is nearer than
             half the thickness, soft over one unit
  splash     two a pixel (its own stroke's and its neighbours', the nearer side first), each one circuit: the place in the stroke's own leaning frame,
             folded onto four spokes (0, 22.5, 45, 67.5 degrees; the level one is left out) by small sums, radius = the larger + 3/8 of the smaller,
             lines between R0 and R1, a drop 7 units beyond. 16 steps a turn; the second half of a turn is thinner
  page       columns of 2 units. The light first goes a quarter of the way to every new pixel along the line (half at SD), against camera noise.
             A block RAM keeps for every column two running averages of that down the picture (a quick one, a slow one that follows it) and whether
             the place was light. By timing: 1080p and 720p quick 1/2 a line, slow 1/2 a line behind it, their difference x 3; 1080i, 480p, 576p
             the line itself, 1/2, x 1.5; 480i, 576i the line itself, 1/2, x 1. Outline = how far the quick one is from the column 8 units to the
             left (x 1.25), or from the slow one, the larger + 3/8 of the smaller, against a limit from the processor; it holds along the line (a
             pixel beside an outline needs 6 less, one beside none 6 more). Tone = the slow one, averaged on along the line. Black, light place /
             dark place (with a hold: a place stays what it was on the line above unless the tone is clearly on the other side) and bare paper
             are thresholds on the tone, set by the processor from the picture's own darkest and lightest cells
  dots       two counters along the diagonals, a table of 1,024 distances, a soft edge of an eighth of a cell
  mix        the page's ink and the rain's meet: rain is the other tone; Negative; a table of 64 inks and papers; paper + (ink - paper) x ink / 32
  processor  3,100 clocks a field, 302 of 512 words: time, the knobs' holds, the count (spacing by Newton's division), slant and gust, the first
             strip of the field, the fall, the pen's numbers, the page's thresholds, the ground
  RAM        cells 8, their sums 1, picture rings 2, stops 1, finds 1, strokes' constants 1, the page's columns 6, the dots' table 2, processor 2 = 24

Learned here
  - Strokes that are all parallel need no search for "which stroke is this pixel on": one adder a pixel walks across the strips, and one correction
    a line (the slant) keeps it in step. That correction, written as "add, and by the sum's sign load this or that register", was the slowest path of
    the whole program on every seed (70 to 79 MHz). Split into four clocks of a line's blanking (sum, register, decide, load) it left the list:
    84 to 89 MHz.
  - A crown of seven lines round a point is one small circuit when the point's surroundings are folded first: mirror left to right, take the larger
    and the smaller of across and down, and the four spokes at 0, 22.5, 45 and 67.5 degrees become four small sums of the two. A second splash a pixel
    cost 322 cells.
  - An outline from the difference of two running averages down the picture is weaker than one along the line. Quick 1/2 a line and slow 1/2 a line
    behind it, their difference x 3, matches the line direction (a step answers 1.5 times its height; lines 4 to 8 units thick). A slower slow
    average (1/4) with x 2 looked right on a step and turned whole faces black: every soft shading reads as an edge and the tails are long.
  - Camera noise in a drawn outline: averaging the EDGE along the line stopped the flicker and smeared the outlines into level streaks. Smoothing
    the LIGHT a quarter a pixel before anything is measured, and letting the outline hold along the line (6 less to stay, 6 more to start), halved
    the flicker (page alone 10.1 -> 4.3 % of the picture changing by more than 16 a field) and kept the drawing.
  - The base's output [1 2 1] takes half a unit off either side of a thin line: a pen stroke of 1 unit came out grey. The strokes are drawn half a
    unit thicker on either side than the law's numbers.
  - integer() already rounds to the nearest: integer(x + 0.5) in a table's maker rounds twice, and paper and ink came out one step of colour off
    (a brown tint over the whole page). Found by printing the table from the simulator.
  - A count that grows by a constant needs its register checked at the knob's top: the stroke's base thickness (+ 4 eighths) no longer fitted 3 bits
    at Pen 100 %.
  - r34t.py keeps its compiled simulator by the program's NAME: a debug copy with the same name, simulated once, stays in use until the real source
    is newer. Debug copies get their own folder (tools/shot.py, tools/steady2.py, tools/special.py: .inkrain_work/vs/<tag>).
  - A counter that starts somewhere else at one timing takes its tests with it. The border's counter began 240 units in at SD while the tests for the
    left side stayed at 0: SD had no left border through every check until 576p was opened at full size (the reduced sheet of sizes hid it; a
    picture's four edges need numbers, at an SD size too).

How it differs from the still on the page
  - It is the same page: the share of ink at 1080p, same clip and moment, is .79 (still .78, the law .76); solid black .32 / large dots .58 / small
    dots .09 / bare paper .01 of the picture (still .25 / .65 / .09 / .01). The ink follows the input's light as the still's does (within .03 up to
    60 % light).
  - The drawing is rougher. Against camera noise the light is smoothed along the line before anything is measured and an outline holds along the
    line; neither is in the still. So weak thin outlines are thinner or missing (the upper left of the lamp's ring), busy places close up into black
    (the lenses of the glasses), and some outlines run on a few pixels as level ticks. The float model puts it at 29 % of the law's outline missing
    and 17 % beyond it at 1080p. Pen (K3) up brings outlines back.
  - 720p draws bolder and nearer the still than 1080p (solid black .24 against .32; the ring is whole there). Likely because at 1080p the averages
    down the picture span fewer units and there are more samples for the noise to trip; not proven. Smoothing the light less at 1080p would bring
    outline back (model: 12 % of it) for about a third more flicker; the page alone already flickers more at 1080p than at 720p, so it was left.
  - The strokes stop where Harp's tracer stops them (the first place that differs from what the stroke came through, in cells of 32 units), not
    where the still's walk does: they end at other heights, and a few units off the drawn edge. On a scene with a busy top most strokes end near the
    top and the plain parts below have little rain (Fall Through gives rain everywhere).
  - Splashes are hard thin lines that thin out as they open, on spokes 22.5 degrees apart (still: 24, fading grey); a pixel shows the two nearest
    splashes, so where three or more stand side by side each is cut one strip either side.
  - The page's tone comes from the live columns alone (still: 45 % live, 55 % a coarse map), as in Shonen.
  - The strokes are half a unit thicker on either side; the gust is one slow wave.

Sizes
  1080p, 1080i and 720p give the same picture (720p bolder in the outline, see above; at 720p the thin ends of the dashes and the splashes' lines
  are one to two pixels). SD shows the 4:3 middle (units 240 .. 1680) with its own border round it; a pixel is 2 units, so the dots are four to five
  pixels apart and the thin ends of the strokes and the splashes' lines are one pixel wide. At 480i and 576i a line is 4 units: the light of the
  line itself is set against a short average of the lines above, and the outline is more speckled on faces; 480p and 576p lie between.
  Time runs in sixtieths of a second (two a field at 24 to 30 fields a second, the base's clock): at 50 and 25 Hz everything is 5/6 as fast, at
  24 Hz 4/5; at 24 to 30 fields a second the rain moves in steps twice as large.

Checked in simulation (the fast simulator of the round, r34t; the processor's numbers in its emulator)
  - Init beside the approved still, same clip and moment, at 720p and 1080p; all six presets at 720p; every knob at 0 / 50 / 100 % and every
    switch (720p, moving clip): each one changes the picture, the slider at 0 % included
  - 1080p, 720p, 1080i, 480i, 576i, 480p side by side; 576p, 720p50, 1080i50 and 1080p24 as single pictures. The first run of 576p showed that SD
    had no left border (the counter started 240 units in, the tests did not): mended, then 576p and 480p measured again (paper 5 to 6 pixels and the
    line on both sides)
  - first and last columns and lines at 1080p, 720p, 1080i, 576p, 480p: paper (Y 735, U 520, V 496) all round, the border the same on both sides
    within a pixel
  - camera noise on a still scene (one frame held, fresh noise every field; mean step of the light from field to field of 1023 / % of the picture
    changing by more than 16 / by more than 64):
        page alone, no rain   720p  5.2 / 4.3 % / 2.0 %      1080p  6.9 / 4.9 % / 2.5 %      (Shonen's Init at 720p: 4.3 / 8.1 % / 1.8 %)
        with the rain moving  720p  Init 11.1 / 9.8 % / 4.3 %   Drizzle 6.2 / 5.2 % / 2.4 %   Cloudburst 21.6 / 18.6 % / 8.1 %
    The second row is mostly the rain itself, which moves by design. Before the two noise measures the page alone read 10.1 / 10.1 % / 4.8 %
  - a moving clip (street, eight moments; spin, two fields at full size with the first 130 lines one to one): no torn line
  - the first eight fields after power-up: the page is there in the first field, no flash; levels and stops settle in about six fields. A hard cut:
    the new page at once, the strokes glide to the new scene's stops in about six fields, nothing is left behind
  - an exactly black area and an exactly white one beside the scene, a black first column and a white last one: clean edges, no ringing; the
    picture's own levels make the rest of the page darker
  - Osc (S11) at 1080p and Camera 0 % (Empty Page) at 720p, full size
  - the outline alone against a float model (correlation .80), the palette's table printed from the simulator, the processor's numbers at Init, all
    knobs 0, all knobs 100 %, SD and 720p (about 3,100 clocks a field)

Not checked
  - a pixel-for-pixel comparison with a model in whole numbers (only the outline, loosely)
  - flicker at SD and 1080i; flicker on other scenes than the one clip (man)
  - 1080p25, 1080p30 against 1080p24 beyond one picture; 480i / 576i / 1080i with a moving clip (tear was looked for at 720p only)
  - slow knob sweeps (a jump while a knob moves), knobs jumped while it runs, the switches in combination
  - a line start that wanders by a clock, a source with unusual blanking
  - the size ledger by process after the last changes

Only hardware can tell
  - the hue of inks 2 to 5 and of the newsprint paper (U and V are swapped at input and output as in the base; if blue ink comes out brown, they are
    the wrong way round)
  - whether the outline's flicker on real camera noise is calm enough, and whether the level ticks of the outline's hold disturb
  - thick HD HDMI bars: the page is hard black on paper with pixel-wide rain. The output smoothing ([1 2 1] on Y, U, V) is in and white is at 767
  - Osc: the lights have level streaks on their flanks (most likely the base's coarse grain from line to line; not looked into)

Build (stock)
  8 of 8, no timing miss, the default seed (1) on all configs, no retry. out/rev_b/ron/inkrain.vmprog.
  config           Fmax MHz   LC     RAM
  HD Analog         90.79      6,374  24
  HD HDMI           85.57      6,374  24
  HD Dual           84.51      6,488  25
  HD Standalone     87.94      6,360  24
  SD Analog         82.32      6,527  25
  SD HDMI           84.15      6,414  27
  SD Dual           86.71      6,607  28
  SD Standalone     87.60      6,500  27
  HD Analog on other seeds (pack.sh): 87.40 (2), 84.65 (3).
  HD HDMI HSYNC pin reading on seed 1: +1.67 ns (HSYNC after the clock), data -2.96 .. -1.47.
  Free: about 620 logic cells under the gate of 7,000, 3 block RAM under the gate of 27 on HD Analog (SD Dual has 4 left), 108 of the processor's
  512 places.
  (A first build, before SD's left border was mended, gave 88.82 / 87.73 / 88.76 / 87.94 MHz on the four HD configs and HSYNC +1.97 ns.)
