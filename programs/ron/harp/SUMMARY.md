HARP (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K5 Colours has 5 named settings (Rainbow, Red, Green, Ice, White) instead of numbers; it starts on Rainbow as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.1 built 2026-12-27 (v0.1.0, an hour older, had a wrong blue in its first two columns). Concept round 31, approved by Ron from six stills. The controls are the page's; the presets Pass Through and Few in Fog are
new, and so is what the slider's upper half does with Two Lamps.

What it does
  Thin glowing strings run through the picture from the top and from the bottom, each in its own colour of the rainbow. A string stops at the first
  thing that differs from what it came through and ends there in a bright bead, so rows of beads trace heads and shoulders. The scene is dark; it is
  lit where strings end on it, in their colours. A string whose stop jumps swings for a moment.

Controls
  K1 How Many   36 .. 120 strings across the screen (default 60 %)
  K2 Sway       how far the strings lean and wander, slowly (default 30 %). At 0 % they hang straight and still
  K3 Haze       the light in the air along the strings and round the beads (default 45 %)
  K4 Reach      how strong a change must be to stop a string: 0 % the slightest, 100 % only strong ones (default 40 %)
  K5 Colours    rainbow, red, green, ice, white (default rainbow). With white the scene keeps its own colours
  K6 Camera     camera strength (default 100 %): how easily the scene stops a string, and how much of it shows. Below about 22 % the strings are
                plucked by themselves twice a second; at 0 % they hang free on black
  S7 Strings    Stop / Pass Through: strings run on beyond their beads at a third of the light, and more of the scene is lit
  S8 From       Both Ends / Above Only
  S9 Origin     Curtain / Two Lamps: fans from a lamp above and a lamp below the picture
  S10 Picture   Normal / Negative
  S11 Source    Video / Osc (soft lights that wander)
  P12 Strings   0 % four or five strings from above and from below, the scene a little dark; 50 % the whole curtain; above that two more fans come in
                from the top corners (default 50 %) (headline). With Two Lamps the upper half closes the fans up to 1.8 times as many beams and makes
                them 1.35 times as bright
  Presets: Init (Strings), Three Ways, Icicles (S8), Two Lamps (S9), White Strings, Red Leaning, Pass Through (S7), Few in Fog.

Engine (one latency in every mode: processing_delay_clks 52)
  Burst's shell: timing, input, Osc, output with [1 2 1] on Y, U and V, white at 767. Everything is measured in units of a 1080-line picture.
  strings    up to three combs on a line: the curtain (or the upper lamp's fan), the left corner's fan (or the lower lamp's), the right corner's. A comb
             is a row of intervals, a string in the middle of each, so a pixel knows its nearest string without a search
  tracer     goes along one string after the other through cells of 32 x 32 units (light and two colours, straight between four cells), 8 units a
             step, 32 clocks; when the difference from what it came through is too large it goes back a step and looks again in steps of 2 units. In HD
             every string is felt once a field or more often, at 480i and 576i once in two to four fields (How Many at 100 %: in five or six)
  glide      between two pictures the stop in use moves 1/4 (1/30 s: 3/8) of the way to the new one, if that is more than 4 units away. A jump of more
             than 65 units plucks the string
  words      one line ahead: for every string its light there, its swing, its lean, its colour, and the bead if one is near. A bead is wider than the
             strip of a string in a fan. So there a strip whose own bead is not at this height shows the bead of the string beside it
  light      two maps of 60 x 34 cells, air and scene, made row by row ahead of the beam. Only amounts of light are added up along a comb; the comb's
             colour at that place comes in at the end of the row
  pixel      nearest string and brightest bead of three combs, sums of logarithms; light = 1 - 2^-exposure for red, green and blue, which burns a string
             white in its middle and keeps its rim coloured
  processor  1,800 to 2,200 clocks a field, and the combs' numbers for every line; 380 words
  RAM        cells 8, their sums 1, records of the strings 4, words 4, light maps 5, colours 1, picture ring 2, processor 2 = 27

Learned here
  - A comb of intervals finds the nearest of many slanted lines at one addition a pixel, also for fans: width and left border of the first interval are
    both straight lines down the picture. Before the line it only needs three numbers.
  - A string's word must stay right for all the clocks in which it is used. Strings four pixels apart came out dotted, because their brightness was
    taken seven clocks after their first pixel, when the next word was there already. Take it at the fifth, and one clock before that "nobody here".
  - Two combs can read one RAM in turns if each reads a string ahead. When only one of them is in use, let it read on every clock.
  - Where strings stand closer than the box can step (a fan at its corner), leave them out and bring them in out of the dark over a few lines. A hard
    beginning shows as a horizontal edge.
  - Adding up only how much light, and giving it its colour once at the end of a row, needs one small multiplier instead of twelve products a string.
  - One worker for the words of a line, the light and the tracer: what is posted just before a line ends stands in front of the next line's words. With
    two long jobs there at SD the last comb's words began after the banks had changed places, and a fan came out as dashes. Never posting a job
    behind another one made the light late instead: bright streaks across the picture. Now, in the last third of a line, the tracer waits and light
    is posted only behind the shortest jobs. Neither fault showed in the first fields after the start; look at a second of a moving, noisy scene.
  - A light map's outermost columns must repeat the inner ones. There are no strings outside the picture, and the haze faded at the sides.
  - Strings that go through to the other end need a clear "no stop" number: with a stop just below the picture they lit the bottom edge.
  - A bead that is wider than its string's strip: "the nearest of three beads" (its own and the two neighbours') sounds right, but it punches holes where
    beads stand side by side. A strip keeps its own bead while that is within 8 units of the line (up to 12 if no neighbour's is within 4) and shows a
    neighbour's otherwise. The neighbour's place is one spacing further along the same slope, so no second multiplier is needed.
  - Where the nearest of several lines wins, a nearly dark line must not take part, or it draws a dark dotted line across the bright ones behind it. The
    limit has to ask for the string, not for its light at this pixel: a swinging string is weaker in its middle than at its ends, and with a limit on the
    pixel's light only loose pieces of it were left. Now the lowest of the seven steps in which a string comes in is not drawn at all, and from the
    second one on nothing that happens to a string takes it below the limit.
  - A colour that is read once for two pixels: if the first of them is dark, take it for the second one. Otherwise a string's left edge has dashes in the
    colour of whatever was drawn there before.
  - The built-in lights of the shared shell count from the left edge at every size, but SD shows the 4:3 middle. They start 256 units in at SD now (their
    light comes 8 pixels late, 16 units there), and the counter that also ends the line had to be told.
  - Where Cb and Cr come by turns, one number a pixel, the first pixel's Cb is the mean of its two neighbours', and the left one lies before the line: the
    first two columns were up to 138 of 1023 wrong in Cb, a violet edge on red. The first pixel takes the second one's alone now. No picture had shown it;
    it was found by comparing the outermost columns with the ones further in.

How it differs from the stills on the page
  - Light 86 to 105 % of the stills' (Icicles is the darkest), colour 87 to 100 % as strong (Red Leaning the palest). White is 767 of 1023, .8 of the
    page's.
  - No thin horizontal glints through the beads.
  - A curtain string is two halves, one from above and one from below, and at every height the brighter one is drawn. When only one of them swings, the
    two lines of its swing end in a step where the other half takes over, for a quarter of a second.
  - Where a curtain string crosses a fan it passes in front; on the page their light adds up. So the corner in Three Ways, where many beads crowd, is
    less of a white blaze.
  - Where beads of a fan stand so close that they overlap, a string's strip shows only one of them, so one of the two can lack a pixel row at its side. On
    their own they are round, also at the end of a string whose neighbours are not lit. Only where the strings of a fan stand closer than a third of a
    bead, right at its corner with How Many near 100 %, a few beads are still cut. The curtain's beads are whole at every setting.
  - A string that comes in or goes out does so between nothing and about a third of its light; on the page it rises from nothing. A nearly dark string
    would stand in front of the bright ones behind it and draw a dark dotted line across them.
  - A fan's strings begin a little away from their corner, coming out of the dark: 40 lines down at 1080p with How Many at 60 %, 80 at 100 %; at 720p and
    SD 90 and 155 of the same 1080 lines. The fans have up to two strings fewer than the page's.
  - The camera's own colours show less through coloured light: the yellow trunk in Icicles is nearly as blue as what is round it. With white strings they
    are right.
  - The haze is even; the page lets faint clouds drift through it.
  - With the camera down the strings pluck themselves, but the page's slow wave of beads that rises into the empty picture is not there.
  - Single beads settle on a slightly different edge where the difference is just at the limit.

Sizes
  1080p, 1080i and 720p give the same picture; 720p has a third fewer pixels for a string, and neighbouring strings there differ a little in hue. SD
  shows the 4:3 middle (240 .. 1680) with the same strings; the corners' fans come in at its left and right edge. A flat string of a fan is one line high at SD
  and twitters on an interlaced screen, as every thin line does.
  Two Lamps with How Many and Strings at 100 %: at SD the strings close to the lamps run into an even light. The built-in lights (S11) stand in the same
  places at every size.

Build (stock, 8 of 8, [firmware] seed = 3)
  config          Fmax MHz   cells   RAM
  HD Analog         79.03     7054    27
  SD Analog         82.99     7202    28
  HD HDMI           85.93     7059    27
  SD HDMI           86.18     7098    30
  HD Dual           80.05     7162    28
  SD Dual           82.07     7288    31
  HD Standalone     80.37     7062    27
  SD Standalone     72.21     7184    30
  Why seed 3 (tried with v0.1.0): on seed 1 the router never finishes HD Standalone (stopped after 300 s; most likely the core's own sync generator,
  which does that on some seeds), on seed 2 HD HDMI misses with 73.96 MHz. Seed 4 is good too (79.45 MHz or more, HSYNC +1.94 ns).
  HSYNC against the clock at the HDMI encoder: +1.96 ns, data -2.81 .. -1.32 ns.
  The count jumps by up to 14 cells when lines change places without changing anything they do (the optimiser). 7,680 is full; SD Dual packs about 230
  more than HD Analog.

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written, codes in blanking)
  The last change, the first two columns' Cb, came after everything below. Old and new side by side, four looks at 1080p, 720p and 480p: nothing but the
  colour of those two columns differs.
  With v0.1.0, before that change:
  - the six looks of the page beside the approved stills, same clip and moment, at 1080p, at 1:1; Three Ways and Red Leaning with the slider at 60, 70 and
    85 %, Two Lamps at 25 %; Three Ways and White Strings with How Many at 100 %; Red Leaning at 720p, Three Ways at 480i
  - the slider moved slowly at 720p: a string comes in from its corner, or for one field (1/60 s) from where the tracer met it, and grows to its stop
  - a flat grey or black picture and the first fields after power-up, 720p: the same as in the first build, pixel for pixel
  - bright shapes in an exactly black picture, 1080p, 720p and 480i: no spots and no beads in the black (a string that comes loose there carries its bead
    to the edge in about 8 fields)
  - a still scene with fresh camera noise on every field, 720p60: with Sway at 0 % the light changes by 2.2 of 1023 from field to
    field (Init, faces), .8 % of the picture by more than 16; with the preset's sway 8.5 (Three Ways, kiss). Both as in the first version
  With the version just before it, whose clocks are the same (only the faintest step of coming in was changed since):
  - clocks with How Many and Strings at 100 %, Three Ways at 480i, 480p and 576i, Two Lamps and Red Leaning at 480i, six to ten fields each: the last
    comb's words begin 82 to 115 clocks before the line ends (they have to begin before that; with Two Lamps more than 500), no row of light is late,
    34 to 146 strings are traced a field
  - the built-in lights at 480p beside the middle of the 1080p picture: the same places
  - How Many turned down from 100 %: no beads of strings that are gone
  With the first version, before the fans' beads were changed:
  - every knob and every switch; two dancers in motion at 720p and at 480i; all fifteen timings, 1080p24 to 480i and 576i, on three looks
  - the stops, the light maps and the picture against a model of the law
  - beads stand still: 32 fields long the stops of 1 in 170 (faces) to 4 in 170 (woman) move by more than 16 pixels
  - with the presets' sway the light changes by 8.5 to 15 of 1023 from field to field. That is the strings moving, not flicker: the law itself reads
    8.0 on faces and 9.1 on woman without any noise
  - a hard cut: no light left over; the beads glide to the new scene within about 8 fields
  - Strings and How Many turned slowly from end to end: strings come one after the other, the curtain spreads without a jump

Only hardware can tell
  - how still the beads stand with a real camera and its noise, and whether they follow a person as quickly as in the simulation
  - the strings' hues (the box swaps two of its colour wires; the program swaps them back at input and output like the other programs)
  - thick bars on HDMI: many bright thin lines are what brings them on. The smoothing at the output and the white limit are built in

How to change the program later
  harp.vhd is complete and readable by itself, one file with comments. It was put together from smaller parts that are easier to work on:
  .harp_work/src/*.vhd, joined in the order of their numbers by .harp_work/tools/join.sh (ana.sh does the same and lets GHDL check it). Change the parts,
  not harp.vhd, or the next join undoes it. join.sh also turns the processor's program (the lines "--|" in 12_code.vhd) into its table, with
  .harp_work/tools/cpuh.py. harp.toml is written by .harp_work/tools/mktoml.py: controls, presets, seed. The .harp_work folder is not in git; without it
  harp.vhd can be edited directly, only the processor's table needs that small assembler.
