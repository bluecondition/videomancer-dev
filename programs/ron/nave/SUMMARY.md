NAVE (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Glass has 4 named settings (Own, Blue And Red, Green And Gold, Clear) instead of numbers; it starts on Own as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-28. Concept round 30, approved by Ron from six stills. The full design did not fit the chip (8,156 cells, then 7,745 with every
cut of the spec). This is the second round, which Ron allowed on 12-27 from the sheet .r30_work/view/nave_fit_vs_approved.jpg: its right-hand
column, no more losses than those. The controls are the page's.

What it does
  The live picture is the stained glass of a row of tall pointed windows in a dark stone hall. The glass is cut into small leaded panes; each pane
  takes one colour of the scene behind it and holds it still, and the live detail is painted on the glass in black, so faces stay readable. The
  sun stands behind the wall: shafts of the glass's own colours come down through dusty air at the sun's angle, the dust drifts slowly through
  them, and the windows' light lies on the floor.

Controls
  K1 Windows       2, 3, 4, 5 or 6 windows side by side, in five steps shown as 1 .. 5 (default 3 windows)
  K2 Pane Size     a pane is about 17 .. 84 units across (17 + 67 K2^2; a unit = a pixel of the 1080-line picture) (default 40 %: 28 units)
  K3 Dust          the shafts x 0 .. 1; at 0 % only glass, stone and floor are left (default 60 %)
  K4 Sun's Place   the shafts lean up to 43 degrees either way and the windows' light on the floor goes with them; 0 % the light falls to the
                   right, 50 % straight down, 100 % to the left (default 26 %)
  K5 Glass         Scene (the picture's own colours) / Deep Blue / Green & Gold (the pane's light through a ramp of colours) / Clear (the live
                   picture x 1.2, no panes and no lead), shown as 1 .. 4 (default Scene)
  K6 Camera        camera strength (default 100 %). Toward 0 % the panes take jewel colours of their own (deep red, blue, green, gold) and the
                   painted detail fades: a church with patterned windows and no picture
  S7 Shafts Only   Off / On: the room keeps 0.4 of its light, the shafts x 1.6
  S8 Colour        Colour / Grey
  S9 Building      Building / Wall To Wall: no wall and no floor, glass over the whole screen, and the shafts take light from all of it
  S10 Picture      Normal / Negative
  S11 Source       Video / Osc: a built-in moving picture, two slow slanted waves as soft lights and one hard slanted edge, blue on one side and
                   gold on the other
  P12 Sun          0 % dusk: dim glass (x 0.55), faint shafts (x 0.25), the floor nearly dark; 100 % a blazing sun: glass x 1.75, shafts x 2.85,
                   the floor full of colour, bright glass and shafts burn toward white (default 92 %) (headline)
  Every knob is held against jitter (4 counts) and glides an eighth of the way a field.
  Presets: Init, Evening Sun, Deep Blue, Five Windows, Clear Glass, Wall To Wall (the page's six), Shafts Only (S7), Jewel Glass (K6 at 0 %: mine).

Engine (one latency in every mode: processing_delay_clks 56)
  Burst's shell (timing class, a generated avid, input latch, two rings in block RAM that carry the picture and the syncs, output with [1 2 1] on
  Y, U and V and white at 767), with a plain Osc of its own. Everything is measured in units of a 1080-line picture.
  cells      60 x 34 of 32 x 32 units (45 x 34 on 4:3): light 6 bits, Cb and Cr 5 bits. Running sums of 8 x 8 samples; at the end of a row a
             cell takes its new number only when the sum is more than a step away from the old one, so camera noise does not move it
  panes      the picture is laid out in squares of the pane size with one point in each (a table of 256 places and brightnesses). A pixel belongs
             to the nearest of the four points around it (the larger + half the smaller of the two distances, no squares); where the nearest
             wins by little there is lead. A pane shows the cell its own point lies in, so its colour is the same all over it
  enamel     the pixel's light against a wide light (a row of 60 numbers eased down once a line and eased across at the pixel), through a table
  building   the processor gives every line the arch's half width and the distance below the sill; the pixel takes its distance to the glass's
             edge from them. One table by that distance gives the soft edge, the lit rim, a pillar's round shade and the windows' light on the
             floor. Stone is blocks in bond with joints
  floor      shows the row of cells the processor names for the line, moved across by the sun's place: the windows drawn long
  shafts     one row of 128 beams, 16 units each, in a frame that leans with the sun (the processor gives every line how far it has leaned). A
             beam is renewed in place when the first pixel of its 16 units comes by: on a share of the lines it takes the glass on (the share
             is Dust x Sun), on another share it fades by one fixed step; which lines is a count read backwards, so they lie evenly. Light and
             two colours (sign and size), 14 bits. A pixel reads two beams and mixes them in 8 steps, x the dust's cloud (three waves from one
             table). Beyond the picture's two edges a beam is a copy of the outermost one inside
  a pixel    source x gain + light of its own + shafts. Everything that multiplies is added up as logarithms and goes through one table. Then
             grey, negative, and 1 - exp(-1.5 x) from two tables with the output's scale in them. Colour goes Cb and Cr by turns on one set of
             wires all the way
  processor  573 words of program and 320 numbers of 1,024: about 6,200 clocks at a field's start (knobs held and glided, windows, the arch at
             32 knots, pane size, the sun's angle, gains as logarithms) and up to 456 clocks a line
  RAM        cells 8, processor 4, beams 3, picture rings 2, cell sums 1, wide light 1, tables 8 (points, exp, enamel, end curve 2, K5's ramps,
             the distance's table, a wave) = 27

Learned here
  - The paper sum was 6,650 for a design that came to 9,449. The shafts alone were 1,589 where 700 were planned, the colour and gain stages
    1,269 for 950. For a design full of compares, real cells are LUT + FF, not "less 400": a compare takes a cell without a LUT.
  - What made it fit, without a change of the picture: everything that follows from one number (here the distance to the glass's edge) out of
    one table in block RAM instead of four pieces of logic; a wave from a table; three numbers shifted through one register instead of chosen
    by a switch; a constant factor at the output moved into the table before it. About 290 cells.
  - Shafts that fade evenly with few bits and no multiplier: take one fixed step, on a share of the lines only, and choose the lines by a
    count read backwards. Strength the same way: take the glass on on a share of the lines.
  - A row that is renewed in place needs its renewals a few clocks apart. The first cell of a line can be one pixel wide (the frame leans), so
    its renewal and the next one began a clock apart and one beam's numbers went into the other: dark teeth along the left edge, 16 units
    wide, wherever stone stood there. The first beam is now renewed after the line.
  - Beams outside the picture must not be empty: the last pixels stand between the last beam inside and the first outside, and light that
    leans into the picture starts there. Emptied, they gave a dark wedge once a beam at the right edge and a dark strip at the side the light
    comes from. Copies of the outermost beam inside behave as if the glass went on.
  - A cell's colour rounded down made everything half a step too green. Round to the nearest step.
  - A sum out of block RAM, limited, compared with the old number and written back in one clock was the slowest path on four of nine routes
    (69.7 to 75.8 MHz). In two clocks the same netlist routes at 82 to 85 MHz, and the picture is the same bit for bit.
  - A glided knob is not there after 12 fields: a run that short showed a shadow at an edge that was only the sun still moving.
  - The fast simulator keeps one build per program NAME: variants in other folders called the same share it and give the same picture.

How it differs from the stills on the page
  - The stone is a plain dark wall of blocks: no fluted pillars (one round shade a pillar), no slow mottle, and the stone beside a window does
    not take the glass's colour. The lit rim round the glass is there.
  - The floor has no chequers. The windows' light lies on it as soft bands of colour in the cells' steps (a cell is 32 units), with a darker
    line at the wall's foot. It is the weak part of the picture.
  - The shafts keep their colours and their lean. They are coarser across (beams of 16 units), the dust in them is a plain slow cloud without
    the fine streaks along the light, and there are no bright specks.
  - Panes have straight leads and are not the page's panes one for one (other points); a pane's colour is the scene's at its point from the
    field before.
  - Deep Blue is stronger in blue and red and has less of the page's yellow in the bright parts.
  - Light that leans in from beyond the picture's edge is the edge's light carried on, as if the glass went on beyond the picture.
  - K6 at 0 %: the panes are jewels, the shafts and the floor's light are white there (the approved sketch does the same).
  - Osc is this program's own picture, not the base's lights.
  - Over the whole picture the light is 0 to 10 % under the stills' (the dark plain stone and floor, and at 720p the leads, which cannot be
    thinner than a pixel); the glass itself is as bright as in the sketch of this version.

Sizes
  1080p, 1080i and 720p give the same picture. At 720p leads, bars and joints are as many units wide, so thinner in pixels.
  SD (480i, 576i, 480p, 576p) shows the 4:3 middle of the scene (units 240 .. 1680) and lays the same number of windows over its 1,440 units, as the
  spec says: every window is three quarters as wide as at HD and as tall, so the arches are slimmer. Leads and joints cannot be thinner than a
  pixel and a line, so they are heavier there. Osc shows the 4:3 middle of its HD picture.
  At 480i a pane is never less than 5 lines tall (22.5 units): the lowest 29 % of Pane Size give the same panes there. At 576i it is the lowest
  16 % (18.75 units). At 480p, 576p, 720p and 1080 the whole knob works.
  At 480i and 576i a beam cannot take the glass on on more than every line: with Dust and Sun both near 100 % the shafts are up to 14 % (480i)
  and 9 % (576i) weaker than at HD. Below about 85 % of the largest strength they are as strong.
  At 480i a line is 4.5 units tall and a beam fades once a line at most (as for 4 units): the shafts are as strong as elsewhere and reach about
  an eighth further before they have faded.

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written)
  - all six looks of the page beside the approved stills, same clip and moment, at 720p60 (.r30_work/view/nave_page.jpg), and the parts one by
    one at 1080p against the sketch of this version (glass without dust, stone, what the dust adds, the floor: light by region). Mean difference from
    the stills 14 to 23 of 255 (the sketch of this version: 12 to 16); the mean light is 0 to 10 % under the stills', colour within 15 %
  - every knob at 0 / 50 / 100 % and every switch, at Init and again with the slider at 0 % (nave_knobs.jpg, nave_knobs_slider0.jpg): each one
    changes the picture. With the slider at 0 % Dust from 0 to 100 % changes the light by more than 16 of 1,023 on 50 % of the picture, Sun's
    Place on 26 %; in Wall To Wall Dust on 73 %, Sun's Place on 18 % and nowhere strongly. With Dust at 0 % AND Wall To Wall on, Sun's Place has
    nothing to move (no shafts, no floor): the page's design
  - 1080p, 720p, 1080i, 480i, 576i and 480p (nave_sizes.jpg). At each of them: the first and last columns and lines as good as the rest; the
    first six fields after power-up (one pale field with grey panes, nothing white or garish); a cut to another scene (the first field shows
    the new detail on the old panes' colours, then it is right); the left half of the camera exactly black; Osc
  - steps from one pixel to the next: colour at most 209 of 1,023 at HD (none over 220, so no wide colour smoothing), 220 at SD; light 309
  - the shafts at the picture's two sides: three sun's places, Wall To Wall, the sun straight and settled: no dark wedge, strip or teeth
  - camera noise on a still scene, 720p60: mean step of the light from field to field (of 1,023) / % of the picture that changes by more than
    16; none changes by more than 64:
                Init       Evening Sun  Deep Blue  Five Windows  Clear Glass  Wall To Wall  Shafts Only  Jewel Glass
      man       2.1/0.65   2.3/0.74     2.0/1.27   2.1/0.57      3.6/3.88     4.5/1.50      1.4/0.09     0.1/0.00
      faces     2.0/0.62   2.1/0.75     1.9/0.87   2.0/0.57      3.3/3.31     4.3/1.50      1.4/0.07     0.1/0.00
      kiss      1.9/0.53   2.0/0.60     1.9/0.98   1.9/0.50      3.2/3.29     4.0/1.11      1.3/0.09     0.1/0.00
    Init with the slider at 0 %: 1.9/0.36; with Pane Size at 0 %: 2.0/0.55; Osc: 0.6/0.18. (The plain picture with this noise reads 7.1 / 7.1
    in Burst's summary: the panes flicker less than the camera.)
  - moving clips (dance, street, spin) at 720p, 1080i, 480i and 480p, Init and Wall To Wall, and the street clip as a film at 720p
    (nave_film.jpg): no torn strip in any picture, the first 60 lines looked at enlarged. Lines that stand out from both neighbours in only
    some of four fields: 0 to 7 a run, every one at a cross bar, at the sill or in the floor; none in the first 60 lines
  - controls thrown while it runs (K1, K2, K4, K5, K6, P12, S7 with S10, S9, S11): switches and the stepped knobs take in one field, the other
    knobs glide; S11 and K6 show one field of the old panes with the new detail; nothing broken in between
  - a line start that wanders by a clock, 720p and 480i: the same picture (light differs by 1.3 and 1.7 of 1,023 on average; two fields of
    camera noise differ by 2.0 and 5.1)
  - the processor's program in an emulator at six rasters: about 6,200 clocks at a field's start, at most 456 a line; arch, sill, pane rows,
    the beams' lean and the shafts' share come out right
  - the two changes made for speed and tidiness (the compare in two clocks, unused declarations removed): the same picture bit for bit
  - no run printed a wrong line width, a colour outside the picture or a slipped line start
  NOT checked: a pixel-for-pixel comparison with a model in whole numbers (the stages were compared with the sketch by eye and by region);
  576p and the 24 / 25 / 50 Hz timings; knobs crept slowly (Pane Size re-lays the panes as it moves, Sun's Place through 50 %); the switches
  in other combinations; the presets Shafts Only and Jewel Glass as pictures of their own (seen as S7 and as K6 at 0 % on the knob sheets).

Only hardware can tell
  - the hue. The glass takes the camera's colours and K5's ramps and the jewels are the program's own: Deep Blue must be blue and red, Green &
    Gold green and yellow. If they come out the other way round, U and V are swapped. A steady wrong tint over everything from the camera after
    a rebuild is the placement (CLAUDE.md, "Camera colour can flip with placement"): this is the first build, so there is no good one to compare.
  - thin lines across the screen that alternate red and blue: their cause is not known and no reading predicts them; please look.
  - thick HD HDMI bars: the leads are dark lines 2 units wide in bright glass and the detail moves under them. The output smoothing is in
    ([1 2 1] on Y, U and V) and white is at 767; after it the largest step from one pixel to the next is 309 of 1,023 in light and 209 in
    colour at HD. Larger panes (K2 up) or Clear glass are the way out if it bars.
  - how the cells hold on a real camera: a pane changes its colour in steps when its cell's sum crosses one (6 bits of light, 5 of colour).
    With the test's noise nothing stands out; a noisier camera or slow drifts of exposure may show panes stepping.
  - whether the shafts' way of fading (one step on some of the lines, the lines chosen by a count read backwards) shows as a fine pattern on a
    real display. In the simulator's pictures it does not.
  - how the glide of the knobs feels, Sun's Place above all (the shafts and the floor's light swing round).
  - analog sources whose lines differ in length by more than a clock: the shafts' line-end work takes about 70 of SD's 138 blank clocks.

Build (stock)
  8 of 8, no timing miss, the default seed on all configs (no [firmware] seed line).
  config           Fmax MHz   LC     RAM
  HD Analog         81.98      7,003  27
  HD HDMI           82.67      7,011  27
  HD Dual           79.88      7,132  28
  HD Standalone     84.56      6,945  27
  SD Analog         81.79      7,160  28
  SD HDMI           86.09      7,049  30
  SD Dual           83.18      7,240  31
  SD Standalone     86.24      7,073  30
  HD Analog on other seeds: 84.25 (2), 84.64 (3).
  HD HDMI HSYNC pin skew -1.55 ns on seed 1 (data -2.46 .. -1.42, all on one side).
  The chip is nearly full: 7,003 of 7,680 cells on HD Analog (the round's limit was 7,150), 440 left on SD Dual, one block RAM left there.
  The size gate of 7,000 cells and 27 RAM was passed at 6,931 before any simulation. What the simulator asked for added 72 cells in all: the
  arch above its tip, the cells' rounding and the Osc 23; the first beam of a line renewed after the line 61; the cell maker's compare in two
  clocks 12 fewer; the copies at the edges none.
