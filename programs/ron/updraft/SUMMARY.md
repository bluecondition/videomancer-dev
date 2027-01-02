UPDRAFT (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K4 Colour has 8 named settings (Prism, Dusk, Ember, Ice, Garden, Rose, Own, Carnival) instead of numbers; it starts on Prism as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-28. Concept round 34 (the contact sheet of crossbreeds: Quartz's growth from bright things x Wisp's smoke), approved by Ron
from one still. The panel is put together from the two parents' controls; which control sits where, the palettes, the slider's meaning, the
presets and the motion are the builder's.

What it does
  The live picture goes dim, as at night, and keeps its lights. From everything bright a soft column of coloured smoke rises, leans, widens and
  fades; its colours change across the width of the picture (green, blue, violet, pink at power-up) and take a share of the bright thing's own
  colour. The smoke is seen through a curtain of long upright bright strands that waver, now and then fork, and climb with it. The smoke is real:
  it is kept in a map and renewed every field, so it trails behind a light that moves and rises away after a cut.

Controls
  K1 Floor       how bright a thing must be to smoke, as a share of the scene's own range (darkest to brightest part): .10 .. .62 .. .88 of it
                 (default 50 %); above the floor the smoke comes in over .28 of the range
  K2 Length      what a row of 32 units keeps of the smoke on its way up: it loses 63 .. 13 .. 1 of 128 (default 50 %: smoke falls to a third
                 in about 300 units; at 100 % it reaches the top)
  K3 Sway        the columns of smoke lean up to a cell a row, to and fro in two slow crossing waves; the strands bend by up to 2.5 columns in one
                 long wave that rides up with them (default 50 %)
  K4 Colour      8 palettes, a wheel of colours laid across the width: 1 Prism (the still: twice round, soft), 2 Dusk, 3 Ember, 4 Ice, 5 Garden,
                 6 Rose, 7 Own (white smoke that carries only the bright thing's colour), 8 Carnival (four times round, strong) (default 1)
  K5 Rise        speed of smoke and strands, 0.25 .. 1 .. 4 x; at 1 x the strands climb 60 units a second and the map goes 1/32 of its way every
                 sixtieth of a second (default 50 %)
  K6 Camera      the scene's light and colour, 0 .. 100 % of (.30 + .5 over the lights) (default 100 %). At 0 % smoke alone on black
  S7 Edge        Clean / Leaded: bright strands in dim smoke / dark lines in bright smoke
  S8 Way         Rising / Falling: smoke and strands go down
  S9 Blend       Light / Gel: the smoke adds light to the dim scene / the scene at its full light and the smoke takes light away like ink,
                 strands darkest
  S10 Seeds      Bright / Dark: smoke from the bright things / from the dark ones
  S11 Source     Video / Osc
  P12 Turbulence strength of the folds .1 .. 1 (at 60 %) .. 1.6 x and depth of the strands .25 .. .9 .. 1.2: 0 % smooth smoke with a few broad soft
                 bands, 100 % a dense curtain of deep strands (default 60 %) (headline)
  Presets: Init, Incense (Ember, high Floor, long, slow, few folds), Ink (Falling, Gel, Dusk), Aurora (Carnival, low Floor, full Length and
  Turbulence, Camera 70 %), Lead Glass (Leaded, Garden), Gale (full Sway, fast, Ice).
  Way and Seeds change what the map is fed: the smoke follows over a few seconds, the strands turn round at once.

Engine (one latency in every mode: processing_delay_clks 48)
  Shell of the round 26 base as Burst has it (timing, input, Osc, cell sums, surfaces, processor, output with [1 2 1] on Y, U and V, white at 767).
  Everything is measured in units of a 1080-line picture.
  map        60 x 34 cells of 32 x 32 units (45 x 34 on 4:3), three planes of 8 bits: the amount of smoke (32 = 1) and its own colour as two
             amounts. When a row's sums of the live picture are in, every cell of that row goes a share of the way (Rise) to
             Length x (the cell below, read a part of a cell to the side: Sway) + what is bright at its own place. Rounding by chance.
  bright     the cell's light over the floor, x a steepness the processor finds so that the ramp is .28 of the scene's range. The range is the
             darkest to the brightest cell of the last field x .9, eased. The first field after power-up gives off nothing, the second takes
             the levels as measured, and for 120 fields the map fills at the top speed
  unit       one small machine, 16 clocks a cell, one multiplier of 10 x 6 bits, three kinds of turn: a row of the map; a row of smoke to the
             pixel's rows (two rows ahead of the beam: amount, and colour = own colour x 1.6 + amount x the palette's colour of that column);
             half a row of the curtain
  curtain    60 x 68 points (32 x 16 units). The fold number of a point = slope x (column + sway) + (first layer + .375 second layer) x strength;
             128 = one fold, the number goes round every 16 folds. Both layers are one table of 64 x 32 bytes read at two heights that slide
             upwards at 60 and 37.5 units a second, each read between two of its rows. The table: four sizes of noise, pushed sideways by a
             slow fifth one that is also added. The slope across makes the folds long upright strands; rings are the exception
  surfaces   amount, two colours and the fold number as quadratic B-splines down and across; the fold number's differences go the short way
  pixel      strand = table (sin^6, 128 steps) of the fold number's place in its fold; veil = ground + depth x strand (Leaded: ground - depth x
             strand); smoke x veil; + the scene x its strength; through 1 - exp(-1.7 x) (a table of 256 with its slope; the slope also scales
             the colour). Gel: the same sum on the negative, turned over after the table
  processor  441 of 512 words, about 2,750 clocks a field: time, knobs with glides, the levels, the steepness, the two scrolls, the palette's
             start and span, strengths
  RAM        map 12, noise table 4, the pixel's rows 3, picture ring 2, cell sums 1, strand table 1, curve 1, processor 2 = 26

Learned here
  - Smoke that rises needs a memory, and a coarse one is enough: 60 x 34 cells renewed row by row as the beam passes, each cell from the row
    below it. No vertical blanking work, no tear.
  - Long upright strands come from giving the fold number a slope across the picture and letting the noise only bend it. Noise alone gives rings
    like wood grain (the first law did; the coordinator caught it).
  - A fold number that goes round must go round late: with 8 folds a turn the surfaces' short way broke at 80 to 100 % Turbulence (knots); 16 holds.
  - "Bright" must be measured against the scene: with a fixed ramp of 252 codes the smoke on a dark clip was half of the sketch's. The range comes
    from the darkest and brightest cell, the steepness from a small servo in the processor instead of a division.
  - The base's surface across runs up to 8 past its columns where they bend sharply (most at 720p, whose cells start between pixels). Full smoke
    is 510 of 511, so it wrapped to nothing for 1 to 3 pixels at the end of a cell: thin dark marks with strong colour. Held at 511 in the pixel.
    Any number that lies near the end of its range needs that.
  - A flat picture has no lights: no smoke. Smoke everywhere on a flat test field was the power-up levels, not the law.
  - Gel as "light minus smoke" gave illegal colours on black. The same sum on the negative keeps colour inside the light.
  - The very first field after power-up had 7 wrong pixels (the last two columns of lines 1 to 6) whatever the smoke did: in those lines the
    base does not know the line's length yet. The processor's first run now shuts Camera and veil, so the first field is plain black and the
    second the dim scene. That was a change of the processor's words only: the rebuild kept every cell and every Fmax (program in block RAM =
    a free change of the picture).
  - Marks 1 to 3 pixels wide do not show in the tester's range checks. A search for narrow columns that differ from a 5-pixel median found them.

How it differs from the still on the page
  - Light and amount agree: mean light 65.7 against 63.5 of 255, the smoke's part of the picture 169 against 166; pixel for pixel the mean
    difference is 8.8 of 255 (the law, the shader with these shortcuts: 7.5). The chip and the law agree within 2 % of the light on all six looks.
  - The strands are a curtain: long, upright, about evenly spaced, bending and now and then forking. The still's are wisps of turbulence: they
    crowd in one place and thin out in another, curl and break off. A table of 64 x 32 points read at two heights cannot curl; the look is silk
    more than cigarette smoke.
  - The smoke is softer at its source: a cell is 32 units, so it does not hug the outline of a bright thing as the still's does, and it starts a
    row above the thing.
  - The smoke's colours across the width are a wheel in 64 steps (Prism): the same order as the still, a little more green at the right rim.
  - Smoke comes and goes in time (about a second at power-up); the still's shader has no memory.
  - Gel is new (the page has no such still): on a dark scene it is a dark picture.

Sizes
  1080p, 1080i and 720p give the same picture (mean light 287 / 290 / 290 of 1023 on the still's frame). SD shows the 4:3 middle (240 .. 1680
  units) with the same smoke, colours and strands; there the curtain stands 16 units to the side of where HD has it. A strand is 4 to 8 units
  wide: 3 to 5 pixels at 720p, 2 to 4 at SD. At SD with Turbulence near 100 % the closest strands run together into a bright patch.
  At 50 Hz everything moves 5/6 as fast, at 24 Hz 4/5; 30 and 25 Hz frames count double, so 1080p30 moves like 720p60.

Checked in simulation (the whole circuit in GHDL; 720p and 150 fields where nothing else is said; the tester printed no "!!" line in any run)
  - Init beside the approved still on the still's own clip (updraft_page.jpg): the numbers under "How it differs".
  - The six presets beside the law's pictures (updraft_looks.jpg), mean light chip / law of 1023: Init 290 / 292, Incense 255 / 259, Ink 190 /
    194, Aurora 431 / 435, Lead Glass 293 / 297, Gale 297 / 300.
  - Every knob at 0 / 50 / 100 % and every switch both ways at Init (updraft_knobs.jpg), the slider in steps (updraft_slider.jpg): each control
    changes the picture at once. Floor 489 / 290 / 231 mean light, Length 256 / 297, Camera 0 % smoke alone on black (192), Leaded 284, Falling
    370, Gel 238, Dark 570, Osc 449. Sway and Rise show little in a still (the weakest two in pictures: they are motion).
  - Sizes (updraft_sizes.jpg): 1080p, 720p, 1080i, 480i, 576i, 480p; numbers under "Sizes".
  - Edges at 720p and 480i (a flat field, a half-black field, the same with Falling): one delay of 48 for light and syncs; black stays 64 with
    colour 512 (505 next to smoke at 720p); the first and last columns and lines are as the rest (in the Falling test the first column's colour
    is 11 to 16 of 1023 off its neighbours'); a flat field gives no smoke and does not change from field to field.
  - Narrow marks: a search for columns that differ from a 5-pixel median on Init at 720p, and the colour's range and largest step a pixel on
    all six looks, all knob pictures and all six sizes: none after the hold (before it: on Init, Gale, Aurora at 720p and Init at 480i).
  - Power-up, 40 fields (updraft_powerup.jpg): field 0 is black (64 / 512 / 512 on every pixel), field 1 the dim scene with no smoke, the smoke
    comes in from field 2 and has about .85 of its light by field 39.
  - A moving clip, eight moments 6 fields apart (updraft_film_street.jpg): no tear. The largest step from one line to the next in the top 60
    lines is 6.7 to 7.7 against a median of 6.7 to 7.4 over the picture; the largest anywhere (21) is the scene's own railing.
  - Flicker: one frame held, fresh camera noise on every field, the last 16 of 166 fields. Mean change of the light a field of 1023 / share of
    the pixels changing by more than 16 / by more than 64:
        Init        4.63   3.96 %  0.02 %
        Incense     4.61   3.56 %  0.00 %
        Ink         2.69   0.92 %  0.00 %
        Aurora      6.72   9.78 %  0.94 %
        Lead Glass  8.07  12.26 %  1.68 %     (the very same frame on every field, no fresh noise: 6.36  10.81 %  1.65 %)
        Gale       11.49  20.76 %  2.37 %     (the same: 9.99  19.40 %  2.35 %)
    The picture's mean stays within 0.7 of 1023 over the 16 fields on every look (no pumping). What changes by more than 64 is the strands'
    own motion (it is there without the noise); the noise adds 1.5 to 1.7 to the mean.
  - The processor's numbers in an emulator (tests/sweep.py): every knob swept end to end, every number goes one way without a jump; 2,740 to
    2,752 clocks a field; the first run's numbers (Camera and veil shut), then the same numbers as before that change.
  The sheets of the page, looks, knobs, slider and sizes are from the circuit before the first field was made black; the two differ only in
  the processor's first run (fields 0 and 1). Power-up, film, the 480i edges and the flicker rows of Lead Glass and Gale are from the final program.

Not checked
  - a pixel-for-pixel comparison with a model (the law is a shader with the circuit's shortcuts, compared by eye and by mean light);
  - a hard cut in the scene; slowly crept knobs in the simulator (in the emulator only); the switches in combination;
  - flicker and tear at 1080i and SD, and on other scenes than the one each; 576p and the 24 / 25 / 50 Hz timings (their speeds are by design);
  - 1080p beyond one still at Init; Osc beyond one still.

Only hardware can tell
  - the hue. The program draws its own colours (U = Cb, V = Cr as the brief orders): if the smoke at power-up runs pink, violet, blue, green from
    left to right instead of green, blue, violet, pink, U and V are swapped.
  - thick HD HDMI bars: the strands are bright lines 3 to 8 pixels wide that move. On the pictures checked (720p, the still's frame) the light
    steps by at most 147 of 1023 from one pixel to the next at power-up, 176 on Incense, 198 on Lead Glass and 175 over all knob positions;
    colour by at most 71 (Aurora), no pixel over 120. The output [1 2 1] is in, white at 767; the wide colour smoothing is not (the brief's
    limit of 220 is not reached). If it bars: Turbulence down lowers the strands' depth; the wide colour smoothing is the next thing to add.
  - whether the smoke pumps on a real camera: its floor follows the darkest and the brightest cell of the picture, eased over 8 fields.
  - the built-in waves (S11) as a source.

Build (stock)
  8 of 8, no timing miss, default seed on all configs.
  config           Fmax MHz   LC     RAM
  HD Analog         82.60      6,720  26
  HD HDMI           85.14      6,718  26
  HD Dual           86.04      6,821  27
  HD Standalone     81.43      6,638  26
  SD Analog         82.34      6,864  27
  SD HDMI           81.87      6,752  29
  SD Dual           85.34      6,949  30
  SD Standalone     85.74      6,779  29
  HD Analog on other seeds: 81.54 (2), 86.63 (3).
  HD HDMI pin reading on seed 1 (.r31_work/tools/hs.sh, one reading): "hs-clk -0.30 data -2.89..-1.14": HSYNC 0.30 ns
  before the clock as the tool counts it.
  Built three times with the stock builder: the circuit with the hold, then twice with other words in the processor's program only (the
  black first field). All three gave the same eight Fmax and cell counts, so the pin reading, taken on the first, stands for the last.
  Deliverable: out/rev_b/ron/updraft.vmprog (628,772 bytes, 02:14 on 12-28); the six presets are in its config.
  About 280 logic cells are free under the gate of 7,000 and one block RAM under the gate of 27; the processor has 71 words left.
