VIDICON (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K1 Tube has 3 named settings (Three Tubes, One Tube, Colour Wheel) instead of numbers; it starts on Three Tubes as before.
  K5 Slow Tube has 4 named settings (Red, Blue, Green, Violet) instead of numbers; it starts on Red as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-27. Concept round 31, approved by Ron from six stills. The controls and six presets are the page's; K6's own scene and the presets
Burnt In and Negative are new. Two controls were changed after the approval, because they did too little: the scale of K2, and K1 at 3 (see "How it differs").

What it does
  The live picture as an old colour camera saw it. What is bright leaves a charge on the tube that fades slowly, so every light that moves draws a long
  soft tail, white at its head, coloured at its end. Round strong lights the picture goes black. The three tubes do not meet, so edges have coloured
  fringes, more toward the sides. The corners are softer and darker.

Controls
  K1 Tube           1 three tubes (colour, out of register); 2 one tube, black and white; 3 one tube behind a turning colour wheel: what stands still is
                    in register, what moves comes apart by its movement, up to 43 units and at most 26 units more than it would with 1
  K2 Black Halo     how black it goes round lights: up to 7 times the light around, x .88 (default 11 %). A light itself is spared
  K3 Registration   red and blue up to 18 units apart from green in the middle, 1.5 times that at the sides (default 30 %); Lag adds up to 30.
                    With K1 at 3 that and 26 more is how far things may come apart
  K4 Burn-In        from the brightest 5 % of the scene's range to its upper 66 % counts as a light (default 60 %)
  K5 Slow Tube      the colour of the tails' end: 1 red, 2 blue, 3 green, 4 violet
  K6 Camera         camera strength (default 100 %). Toward 0 % the program's own scene comes through: four round lights that travel over black
  S7 Ghost          Off / On: the same picture once more, 70 units to the right, a third as bright
  S8 Low Light      Off / On: the picture at 30 %, its tails as they are
  S9 Picture        Normal / Negative
  S10 Scan Lines    Off / On: a third of every six units is dark (on SD every second or third line)
  S11 Source        Video / Osc
  P12 Lag           tails from 130 to 840 units along the line and from 0.04 to 5.5 seconds in time, till a third of the charge is left (default
                    70 %); with it come contrast and fringes (headline)
  Presets: Init, Apollo (black and white, S10), Studio Ghost (black and white, S7), Electric (blue tails), Colour Wheel, Low Light (S8, violet
  tails), Burnt In (everything burns in, green tails, Lag 100 %), Negative (S9, blue tails).

Engine (one latency in every mode: processing_delay_clks 148)
  Shell of Burst (timing, input, Osc, output with [1 2 1] on Y, U and V, white at 767). A unit = a pixel of the 1080-line picture.
  store      the charge: 60 x 68 cells of 32 x 16 units, each a logarithm in 6 bits (a step is 5/63 octave, 63 = nothing). So fading is an addition,
             a tail that gets weaker along the line is an addition too, and a store of 6 block RAM holds 5 octaves
  new light  seen through a blur of about 20 units: means of four pixels, an eighth of each (a quarter at 720p) mixed into the line above, which is
             read one word to the left and right, so it spreads as it goes down. Every cell takes in that light by area: full strength once a light
             covers four fifths of the cell. Above the threshold (K4, on the scene's own range) that is a charge. Along the row a tail loses more in
             every cell, an eighth more than in the one before: it stays bright for long and then ends softly. The brighter of the new tail and what
             is left of the old one is kept
  fading     what the store loses in a field is mostly less than one step. So now and then a cell loses a whole one, the four of every 2 x 2 cells
             by turns: two on a diagonal, half a step later the other two. The same turns round the new tail to whole steps
  surfaces   the picture reads the store as a smooth surface, of the light and not of the steps, and so that even and odd cells weigh the same, or
             the turns would show as a grid: across straight inside a cell, by half of c(k + 1) - c(k - 1); down the rows with logarithms and a table
             of weights half way between that rule and a quadratic B-spline. No multiplier
  plan       a second, coarser map, 30 x 17: how much light is in a place (black rings) and how much it moves (colour wheel: a change of light above
             3 of 255, as a logarithm; camera noise is none)
  picture    a soft light and a soft colour, each line mixed with the softened line above it; red, green and blue in two rings, red and
             blue read apart; tone curves; the black ring; then the tail lies on top like light on light: picture = v - (t v)(1 - a n),
             t v = what the tail leaves of the brightness v
  processor  four clocks an instruction, 340 instructions and 172 numbers in 512 words. Once a field: knobs, times, the scene's levels, the four lights;
             between the lines the tables of the tone curves and of the tail's colours, 1,024 numbers. The words are all used
  RAM        store 6, plan 2, processor 2, tables 4, logarithms 2, soft light, soft colour and cells 6, rings for the picture 5 = 27

Learned here
  - Something that fades wants to be stored as a logarithm. Six bits hold five octaves; fading, and getting weaker along the line, are additions. But the
    smooth surface has to be drawn through the light itself: through the logarithms it shows the cells as stairs.
  - A store that loses less than one step a field: let the cells take turns. A smooth reading alone does not hide the turns. A quadratic B-spline lets half
    of the difference between even and odd columns through, a tube's curve makes 15 % of green and blue out of a step of 5.6 %, and on a large light
    that fades at Lag 80 % there stood a fine grid of dots. The cure is a reading in which even and odd cells get the same total weight; the turns then vanish.
    Across the line that is also the cheaper circuit. Down the rows it goes only half way, because the full rule would thin out narrow tails.
  - Sixteen turns (4 x 4 cells) in place of four make the fade finer in time and its texture coarser, and the texture is what one sees. Measure such
    things in visible light, not in steps, and look at a light that goes out: no still and no moving scene had shown the grid.
  - Rounding a tail to whole steps wants the same turns. Cut off alike in every row, the steps stand as upright bands.
  - How a cell takes its light decides whether the cells show. The largest light in it: the edge of a tail is a staircase. The plain mean: a seam at every
    cell. By area, with full strength from four fifths on: neither. (With full strength only at the whole cell, rows of ten lines were a step darker
    than rows of eleven.)
  - Put the light along a tail beside the still, place by place. Averages had hidden for a long time that the tails had half the page's light in their
    middle, because too many small lights made up for it. The two faults: a tail that falls by the same share in every cell (bright, then never quite
    gone) where the page's is bright all along and then ends; and lights seen too sharply. What counts as a light is a question of blur: through 20
    units a cheekbone is no lamp. Both together halved the distance from the stills.
  - The scene's upper level is found by counting cells above it. Change how a cell takes its light, and the count has to change with it.
  - The ghost must not count as a light: the cells take their light before it comes on top.
  - A light of one or two pixels (a sparkle, noise) must not count as a light, or it leaves a whole cell's tail. The cells take the mean of two words.
  - Softness belongs to the look and has to be measured at every size. A mean of four pixels is right at 720p and twice too crisp at 1080p, where a thin
    bright line came out three times, once for every tube. The line above, read 1 2 1 across its words, makes the picture softer along the line as well,
    for two adders and no delay.
  - The page's stills dim only the light and leave the colours at full strength. Compare light and colour with the still itself, as numbers. Comparing
    with the circuit's own red, green and blue had cost 18 % of the colour without anyone seeing where it went.
  - The light of a pixel and its colour come from two memories. If they aren't from the same line and place, every edge gets a second, wrong fringe.
  - A store of 60 x 68 cells in 64 x 64 words: the last four rows live in the spare columns. An address beyond the last row lands in the first ones; it
    needs a limit, or a glow from the top of the picture stands at the bottom.
  - Tables that are written between the lines take several fields to fill. Until then the picture is garish; so the first seven fields stay black. And
    nothing burns in during the first six: the knobs aren't read yet, and with K6 at 0 % the camera had stayed on the tube for five seconds.
  - Look at a knob in steps of 15 %, not only at 0, 50 and 100. Black Halo passed the three-step sheet, and yet nothing could be seen in its lower half:
    its strength moves a threshold on a logarithm, so what it does doubles with every step. The cure: measure at ten places how much the knob changes the
    picture, and bend its scale after that. The presets' numbers move along (40 % became 11 %, 70 % became 20 %), and their pictures stay.
  - A camera with a colour wheel has one tube: what stands still must be clean. "Distance of the three tubes + movement", as on the page, looked like the
    three tubes on every quiet scene. The smaller one of "distance + 26" and the movement alone shows what the wheel is, and still splits the dancer.
  - A flat picture cannot show what leaks round the end of a line. Six clips and fifteen flat pictures had passed, and yet at 1080p the first three columns
    took their green from the end of the line before: the output begins two pixels early, and a filter that looks 14 pixels to the left still held the old
    line. Test the borders with a picture whose halves differ, left and right, then top and bottom.
  - What is exactly black has to come out exactly black, also with nothing else in the picture. The corners' darkness v stands twice in v - (t v)(1 - a n);
    in black the two must cancel, but they were taken three pixels apart, and the left of a black picture was up to 7 of 1023 too bright.
  - Send grey bars through the finished circuit and read the curve off them. The roundings on a pixel's way had cost 1.5 to 2 of 255 in every dark tone.
    The table of the tone curve can take that back for nothing.
  - The slowest path was no arithmetic but a small question that many registers hang on: is this the last step of a cell? The two comparisons behind it change
    once in 16 clocks at most, so each has its own register now. Two flip-flops, and HD HDMI went from 71 .. 84 to 84 .. 90 MHz on four seeds.
  - Look at the program's own scene in motion too. No still of the page shows it, and its four lights had all been sitting in the upper left.

How it differs from the stills on the page
  - Same clip, same moment, mean light against the still's: at 1080p Init 1.01, Apollo 0.94, Studio Ghost 1.01, Electric 1.01, Colour Wheel 0.97, Low
    Light 0.93; at 720p60 1.02, 0.99, 1.02, 1.03, 0.98, 0.94. Strength of the colours 0.94 to 1.00 on the four colour looks. Blocks of 8 x 8 pixels differ
    by 5 to 14 of 255 (root of the mean square), Colour Wheel's by 16 (see below). The highlights are up to 4 % lower, on Low Light 9 to 11 %. In the
    two black and white looks the faint blue tint is 1 to 2 of 255 weaker, in the whites 4 to 7.
  - A tail stays bright and then fades out softly. On the page it falls evenly and stops at 508 units with the shape of its light, a limit of the drawing
    there. So the last third of a long tail is darker than on the page, and nothing is cut off.
  - The live picture is as soft as on the page: its fine detail at 1080p (periods of 4 to 80 units) is 0.65 to 1.6 times the
    page's, mostly 0.8 to 1.3. The one low value, 0.42, is Studio Ghost along the line at 13 to 20 units.
  - Colour Wheel: on the page everything has the fringes of the three tubes, and what moves comes further apart. Here what stands still is in register, so
    the people who stand round the dancer have lost their fringes. The dancer comes apart as far as on the page. The movement is measured in places of
    64 units, so who stands right behind him gets fringes too while he passes.
  - Black Halo: on the page the knob can hardly be seen at all, least of all where the stills have it (40 to 70 %). Here what can be seen is spread over the
    whole knob, and 100 % is stronger: 7 times the light around, 2.6 on the page. The page's 40, 50, 60 and 70 % are 11, 12, 13 and 20 % here; there the
    presets stand, and they look as approved. Mean change of the picture against 0 %, of 1023, on the concert / Electric's scene / faces: 15 % 5 / 2 / 1,
    30 % 10 / 4 / 2, 45 % 20 / 8 / 4, 60 % 38 / 12 / 6, 75 % 61 / 18 / 9, 90 % 79 / 24 / 11, 100 % 86 / 28 / 12.
  - The scene's darkest and brightest place are measured now, over a second or so; the page took them from the first four seconds of the clip.
  - With S7 the ghost is a fifth stronger than on the page. On a scene as bright as the concert S7 burns the middle to white, on the page 9 % of the picture,
    here 11 %.
  - The finest coloured detail along the line is softer, because of the output's smoothing (against the thick bars).
  - The tails are one field behind the live picture.
  - At 50 fields and at 25 or 24 pictures a second the tails last 20 to 25 % longer.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of it (240 .. 1680), with the same tails and fringes in the same places; round
  things stay round. The live picture itself is as fine as SD is. S10's dark lines are whole lines: every third at 480p and 576p, every second line of
  a field at 480i and 576i, so they are a little coarser there. S11's lights stand in the same places at every size. A change of Lag takes about four
  fields to reach the tone at 480i, one at 1080p.

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written, codes in blanking)
  - all six looks beside the approved stills, same clip and moment, at 720p60 and at 1080p, as pictures at 1:1 and as numbers; the
    light of the tails beside the page's own, place by place
  - every knob at 0 / 50 / 100 % and every switch on the concert, K1 to K4 and Lag on faces and on Electric's scene, the three tubes with each colour of
    K5 on all three: every step is a clear change; K2 in steps of 15 % on all three scenes: visible from 15 % on, least on Electric's scene
  - K1 at 3 (colour wheel) against 1: it differs on 7 % of the picture with a talking man, 14 % with the dancer, 19 to 34 % on four other scenes: what stands
    still is clean at 3. The dancer as a film, every second field: he splits smoothly, no torn columns. From field to field the distance changes by 0.15 to
    0.3 pixels in the mean. With camera noise alone (1.2 and 3 %) nothing comes apart, but for a pixel or two on less than 0.1 % of the picture
  - moving clips at 1:1, every second field, 720p60 (glow, ship, dance, Low Light, the own scene; neon and street with an earlier version): no cells, no
    stairs, no torn line. The start of a moving light's trail has a soft edge that is slightly wavy at twice the size
  - a light that is switched off: it never gets brighter, loses 2.5 % at a time (13 times a second at Lag 100 %, 26 at 70 %), and its texture is 0.5 % of
    its light at Lag 70 and 100 % (1.1 to 1.6 % with quadratic B-splines)
  - a flat picture at all fifteen timings, 1080p24 to 480i and 576i: one latency, no line of a wrong width, no colour outside the picture; the outermost
    columns within 4 of 1023 of the rest, the outermost lines within 9, at 480i and 576i within 14 (they are a little darker, as the page's corners are)
  - pictures whose halves differ, left and right, top and bottom, at 1080p, 720p and 480p with six settings: the outermost columns within 4 of 1023 of what
    the ones further in lead one to expect, the lines within 7; at 720p the last eight lines sink softly by up to 17 where a bright tail runs along them
  - exact black (code 64): a black picture is 64 / 512 / 512 everywhere, at six settings; beside a white, red or blue block at 1080p, 720p and 480p black
    stays black but for the tail
  - camera noise on a still scene, 720p60: mean step of the light from field to field (of 1023) / % of the picture that changes by more than 16; none
    changes by more than 64:
                      a man, dim     faces in a room   the concert (moving lights)
      Init            2.7 / 0.09        2.1 / 0.05         3.6 / 0.24
      Apollo          1.4 / 0.00        1.1 / 0.00         1.9 / 0.07
      Studio Ghost    1.7 / 0.01        1.4 / 0.00         2.0 / 0.53
      Electric        2.7 / 0.09        2.2 / 0.05         3.5 / 0.24
      Colour Wheel    2.8 / 0.12        2.2 / 0.07         3.8 / 0.33
      Low Light       1.0 / 0.02        0.8 / 0.00         1.6 / 0.15
      Burnt In        2.3 / 0.02        2.0 / 0.02         3.1 / 0.08
      Negative        2.8 / 0.14        2.2 / 0.08         3.7 / 0.37
    With Black Halo at 100 % on the concert: Init 4.3 / 2.4, Studio Ghost 3.8 / 3.6, Burnt In 3.4 / 0.6, Negative 4.6 / 3.1; over 64 at most 0.006 %.
  - a cut to another scene: the new picture is right in the first field, its tails are there after two, its levels after ten; what is left of the old
    scene fades at Lag's pace. Power-up: black for a tenth of a second, then the finished picture. Lag slowly from 0 to 16 %: no jump
  - S11 at 480p beside the middle of 1080p: the same lights in the same places
  - the last round changed K1 at 3, K2's scale, the corners' darkness (taken from one place now), the first columns and S11 at SD. Checked again after it: the six
    looks at 1080p (only Colour Wheel changed; the others by 0.3 of 255 in the mean), all knobs and switches on the concert, K2 in steps, the three tubes,
    the dancer, noise with K1 at 3, six sizes beside each other, the flat picture, power-up, black, the borders. Not again: the cut, the switched-off
    light, the slow Lag, the knobs on other scenes, and the noise of the other looks (the table is from before; with K1 at 3 now: a man 2.4 / 0.09,
    faces 1.9 / 0.05). Nothing of theirs was touched
  - two registers for the clock speed came last; with and without them no sample differs, at eight timings with four settings each

Only hardware can tell
  - the hue. The program draws its own colours: the tails of Init must end red (gold, then dark red) and the fringes be red on the left and blue on the
    right of a bright thing; if they come out the wrong way round, U and V are swapped.
  - thick HD HDMI bars: the fringes are hard, strongly coloured edges that move. The output smoothing is in on light and colour, white is at 767. If it
    bars, K3 down is the way out, and a wider smoothing of the colour the cure.
  - how the seconds of a tail feel, and whether Lag 100 % is too much: a tail still has 4 % of its light after ten seconds.
  - Black Halo at 100 % on very bright scenes.

Build (stock)
  8 of 8 configs on the builder's seed (1), no timing miss, no seed line in the TOML. MHz / cells / block RAM:
    HD Analog      90.4   6,425  27        SD Analog      86.0   6,574  28
    HD HDMI        87.7   6,428  27        SD HDMI        88.0   6,473  30
    HD Dual        91.3   6,551  28        SD Dual        91.6   6,655  31
    HD Standalone  92.8   6,365  27        SD Standalone  86.8   6,519  30
  HD HDMI pin timing (HSYNC against the clock) on seed 1: -0.31 ns (one reading; good above about -1.1). HD HDMI on other seeds: 2 87.8, 3
  83.9, 4 89.8 MHz.

How to change it later
  vidicon.vhd and vidicon.toml are the whole source; there is no .py hook. vidicon.vhd is complete and readable by itself. While it was made it was put
  together from parts (.vidicon_work/parts, by mk.sh); that folder is not in git, so edit vidicon.vhd itself.
  - The processor's program and its numbers are the lines in vidicon.vhd that start with "--|". After a change in them run
        python3 .r31_work/tools/cpu31.py programs/ron/vidicon/vidicon.vhd
    It writes the table r_pm into the same file and says how many of the 512 words are used. They all are: a new instruction needs another one to go. The
    top of cpu31.py explains the instructions; it is not in git either.
  - vidicon.toml is edited by hand. The presets are places of the knobs, 0 .. 1023.
  - K2's scale: the "--|" lines after "the same for the black rings" (66, 33, 22 and the 1500 below 13 %). Colour wheel: r_dm (the movement), r_dc (the limit)
    in p_reg3. New values there want a look at a quiet scene and at a dancer.
