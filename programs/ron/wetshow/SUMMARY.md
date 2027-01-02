WET SHOW (programs/ron root)
v0.2.1 (2027-01-02): named settings.
  K5 Dyes has 4 named settings (Pink And Orange, Lime And Violet, Amber, Blue Room) instead of numbers; it starts on Lime And Violet as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  At program load the firmware writes the start name as its number, not a knob position; the program takes it that way until the knob first reads a position.
  Build (stock LZX flow on core 1.0.3, seed 6, 8 of 8): MHz HD Analog 82.62, SD Analog 82.20, HD HDMI 79.66, SD HDMI 85.34, HD Dual 74.48, SD Dual 77.79, HD Standalone 84.27, SD Standalone 81.21; HD HDMI HSYNC -0.57 ns. HD Analog 7131 cells, 28 block RAM.
v0.1.0 built 2026-12-23. Concept round 27, picked by Ron.

v0.2.0 (2026-12-27): the bubbles go with the oil, grow, shrink and go away. Ron on v0.1.1: "Can we make the bubbles on Wetshow move with the
shades of color like they're getting pushed around, rather than just falling down the screen" / "Move and grow/shrink/disappear".
  before   the whole grid of bubbles rose, and every row of cells swayed as one.
  now      the cells stand still. Each bubble is moved inside its cell by the push that the first oil has at that place: the field engine's
           own number, kept at 16 x 16 places, 128 pixels apart across and 64 down (p_dv, one block RAM).
           The oil itself only creeps: measured at Init, the push changes by 2 pixels a second on average, 4 with K4 at 100 %, and at full
           Heat it is hundreds of pixels large. So a bubble takes it several times over, and only what is left of it round 32 pixels:
             radius 4 .. 6 (small cells), 8 .. 12 (big cells)   5 pixels for the oil's 1, on round its cell
             radius 8 .. 12 (small cells)                       2.7 for 1, on round its cell
             radius 16 .. 24 (big cells)                        5 for 1, to and fro, up to 32 pixels from its place
             radius 32 .. 48                                    2.7 for 1, to and fro, up to 16
             radius 16 .. 24 (small cells)                      1.3 for 1, to and fro, up to 8
           At Init the small ones drift at about 11 pixels a second on average, as fast as all of them rose before (12). The push grows
           with Heat and its pace with K4, so both make the bubbles faster; at Heat 0 they stand.
  size     a bubble is never larger than the room it has to the nearer wall of its cell (less 1.5 pixels in small cells, 3 in big ones). So
           it shrinks to nothing as it goes out on one side and grows again from the other; the large ones shrink a little at the far ends
           of their way. Every cell also gives its bubble a life of 512 counts of the bubbles' clock (about 11 s at Init, half with K4 at
           100 %): it grows from nothing in the first eighth and shrinks to nothing in the last, and then the cell takes another bubble of
           the table, with another place, size and tint.
  K1       reaches 15 of 16 cells instead of 12.5 of 16, because a bubble is small or away for part of its time. Side by side on one frame
           at the defaults, count and sizes are about those of v0.1.1 (by eye; a first size rule had left a third fewer and few large ones).
  Not changed: the oils, rims, colours, the lamp, the picture underneath, every control's range, the presets, the latency of 80 clocks.
  Mine, not asked for: the K1 scale, the multiples of the push, lives as the way to make bubbles come and go, only the first oil's push.
  Known
  - the bubbles of one place (128 x 64 pixels: two small cells and part of a big one) take the same push. They go the same way, each by its
    own multiple.
  - the push comes in steps of Heat / 512 pixels, so at full Heat the smallest bubbles go in steps of 2 pixels (half a pixel at Init).
  - at Heat 0 no bubble moves. They still grow and shrink with their lives.
  - a large bubble turns round where its way ends, at once. Its ways across and down end at different times.
  - a strip of about 25 pixels at the left edge has no bubbles of the big cells (v0.1.1: up to 128 pixels, with the sway).
  - SD: the oil's map has narrower cells across there, so for the same movement of the oil the bubbles go about a third further across than
    down. Worked out from the cell sizes, not measured, not corrected.
  Checked in simulation (the real circuit): the push at every place of the screen (all 15 x 17 places written and read, 720p); frames at
  720p, 1080p, 1080i, 480i and 480p: bubbles round and whole, none cut by a cell wall; films at Init and at full Heat with full Speed, 200
  and 110 fields, and six fields in a row at full Heat: bubbles glide, shrink away and grow, none pops at size; count against v0.1.1 on the
  same frame. Latency still 80. The frames at 1080p, 1080i and SD were made before the last two changes (lives of 512 counts instead of
  1,024, and two notes in the source), which don't touch how a bubble is drawn; the last film, 260 fields at Init, is of the final source.
  Not looked at: 576i, 576p, 720p50, 1080p24 / 25 (same classes of timing as the ones above), the Osc source,
  presets other than Init, K1 turned slowly, a run across the moment the bubbles' clock runs over (by construction it has no seam: a life
  is 1/16 of the clock's round).
  Build of 0.2.0 (stock LZX, [firmware] seed 6). Seed 5, kept from v0.1.1, also gave 8 of 8, but on it the HD HDMI input would catch the
  colour pins on two different clocks; on seed 6 it catches HSYNC, DE and the colour pins exactly as v0.1.0 did, which was right on hardware
  (tools/rx_capture, twelve seeds read; 3, 5, 6, 7 and 12 agree with v0.1.0 and 6 has its very numbers).
    config           Fmax MHz   LC     RAM
    HD Analog         83.01      7,098  28
    HD HDMI           88.18      7,118  28
    HD Dual           76.07      7,222  29
    HD Standalone     82.91      7,087  28
    SD Analog         83.52      7,250  29
    SD HDMI           80.08      7,156  31
    SD Dual           82.53      7,336  32
    SD Standalone     82.17      7,226  31
    SD Standalone took 377 to 382 s where the others took 52 to 75: seed 6 ran into the stock 300-s limit there and seed 7 passed (the
    core's own Standalone stall; the stock build keeps no log, so this is read from the time). Built twice on seed 6, the second time from
    the final source: the same eight numbers.
    HD HDMI HSYNC pin skew +1.92 ns, data -2.69 .. -1.35 (good is above about -1.1).
    Free: SD Dual has no block RAM left and about 340 logic cells; 92 words of the processor.
  Only hardware can tell: how the drift reads beside real oil movement and a moving camera, whether 11 pixels a second at Init is enough,
  and the camera's colours with this placement.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 5; 0.1.0 had seed 1. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.0 did). Everything further down is of v0.1.x, except where it says v0.2.0.
  config           Fmax MHz   LC     RAM
  HD Analog         86.41      6,730  27
  HD HDMI           87.05      6,734  27
  HD Dual           82.15      6,849  28
  HD Standalone     87.75      6,734  27
  SD Analog         86.79      6,900  28
  SD HDMI           80.08      6,776  30
  SD Dual           83.35      6,967  31
  SD Standalone     85.79      6,843  30
  HD HDMI HSYNC pin skew +0.36 ns (good is above about -1.1).

What it does
  A sixties oil-and-dye light show round the live picture. Two coloured oils: one lies on the light parts of the picture, the other on the
  dark ones, both pushed about by slow currents. Over each other they give a third colour, beside each other the paper shows a fourth. Every
  edge has a dark rim and a light line inside it, all of one width; round bubbles in two sizes with a ring and a spot of light; a lamp,
  brighter in the middle; the live picture faint underneath, pushed a little by the oil's slope. No frame memory: the picture underneath is
  the arriving one, the oils come from a map of 80 x 45 cells of its brightness, one field old.

Controls
  K1 Bubbles     none .. one in nearly every cell (default 60 %)
  K2 Currents    the size of the currents, 40 .. 130 pixels a point of the noise (default 50 %). The middle of the screen stays where it is
  K3 Scene       how strongly the picture shows underneath, 150 + 1213 K3 in steps of light: almost nothing .. all of it (default 60 %)
  K4 Speed       a tenth .. full speed of the currents (default 50 %)
  K5 Dyes        1 Pink And Orange, 2 Lime And Violet, 3 Amber, 4 Blue Room (default 2). It has to be 8 counts inside a new quarter
  K6 Camera      camera strength (default 100 %). At 0 the built-in lights (as with S11), without a switch
  S7 Picture     Under / Clear Oil: no picture underneath, the shapes stay (K3 then has nothing to do)
  S8 Edges       Dark / Bright: a light line in a dark band
  S9 Dye Order   As They Are / Swapped
  S10 Wheel      Still / Turning: about 8 s from one set of dyes to the next, eased
  S11 Source     Video / Osc
  P12 Heat       0 % the colours almost on the picture .. 100 % the boil (default 26 %, headline). Even at first, held back toward the top:
                 P (1 - 0.2 P P), so that 100 % is four fifths of the page's push and noise and the scene can still be guessed
  Presets: Init (lime and violet), Oil And Dye, Blue Room, Amber, Barely Warm, Boiling, Neon Oil (S8 and S9), Gel Wheel (S10).

Engine (one latency in every mode: processing_delay_clks 80)
  Built on the round 26 base: timing, input, Osc, the map with its smoothing and automatic levels, output with [1 2 1] on Y, U and V and
  white at 767.
  fields     each dye is a smooth field worked out ahead of the picture, one value for every 16 x 16 pixels (12 x 12 at 720p, 8 x 8 at SD). A
             list of 72 steps a cell round one 12-bit multiplier: start at the cell, look up the current, push, look again, push, look at the
             map there, add a little noise, take off the dye's threshold. All looks are bilinear, one read a clock.
  reading    a quadratic B-spline through the cells, by running sums along the line: value, slope across and slope down of both dyes (dye 1
             on odd, dye 2 on even pixels). Value / slope = distance to the edge in quarters of a pixel, so rims and lines have one width
             everywhere, in any size.
  map cells  a finished cell replaces the stored one only if it differs by a step (1/256) or more: camera noise doesn't move an edge that lies
             in a flat place. The stored value is read in clocks in which the engine doesn't read.
  bubbles    two layers of cells, 128 and 64 pixels; one bubble in a cell, its place, size, tint and spot of light from a table of random
             numbers; d x d - r x r by running sums, then / r. v0.1.x: they rise, and a row of cells sways as one, in quarters of a pixel.
             v0.2.0: the cells stand, the oil's push moves each bubble in its cell, walls and its life set its size (see the top).
  light      rim, light line, lamp and picture add up as one logarithm; one table gives the soft shoulder for light and for colour.
  colours    a table of 256 places (how deep in dye 1, how deep in dye 2, inside a bubble with which tint) that the processor works out
             again and again from the four sets of dyes, so that a change of dyes is a fade.
  processor  505 instructions and 171 numbers in 1,024 words, with the bubbles' table in the last 256.
  Block RAM  27: map 8, processor 4, currents 3, fields 3, field engine 2, map making 2, rims 1, shoulder 1, colours 1, picture line 1, syncs 1.
             v0.2.0: 28, with the oil's push for the bubbles.

Learned here
  - Value / slope is a distance: rims, light lines and depth of colour all come from one number, and they stay as wide when the picture is
    stretched by the currents. In nearly flat places it is only noise; a step of hysteresis in the map's cells calmed that (over 64 of 1,023
    from field to field, at the same moment: .16 .. .40 % of the picture before, .06 .. .11 % after).
  - The automatic levels take 80 fields to come to rest. Flicker measured earlier than that is theirs.
  - Compare colours with a still by class, not by eye: the median of every dye's colour in three rings round the middle. It showed a picture
    that looked right to be 13 % too dark, and more so toward the corners.
  - Running sums that start at a cell's first pixel need that pixel's place inside the cell. Without it a slow sway steps by whole pixels,
    and all bubbles at once. A long run on a still picture, field against field, shows such things.
  - Two bits cut out of a longer number wrap: the brightest middle of a spot of light turned dark. Clamp before cutting.
  - The first pixels of a line need their own look: a mean over all lines, column by column. Three things were left over from before the line here
    (the running sums came four clocks late, the lamp still had the last line's end, pairs of pixels began one before the line): four columns up
    to 30 % too bright on the left, plain on no single picture. A flat grey input tells which of them it is.
  - One read of a line in block RAM gives light and colour if light is taken in even and colour in odd clocks.

How it differs from the stills on the page
  - Two pushes by the currents instead of three, each stronger, and cells of 16 pixels: the outlines are smoother and rounder, and the boil has
    big tongues and islands but few of the page's fine threads. At 100 % it is held back on purpose (see P12), so Boiling is calmer than its still.
  - Oil And Dye on the two faces: less of the faces can be read in the oil than on the still.
  - Where a picture is nearly flat, an edge can now and then smear into a soft dark patch (wetshow_full_neonoil.jpg, upper right). In the looks of
    the page it is as rare as on the stills: 0 to .03 % of the picture against 0 to .015 %.
  - The oils lie in the same places by and large, not the same in detail: the currents are a tile of 32 x 32 points of another noise.
  - Bubbles sit in square cells and are 4 to 53 pixels in radius; they rise and sway by rows instead of wandering in the currents. (v0.2.0:
    they wander with the currents, each inside its own cell.)
  - The picture underneath has half the resolution across in its light; it is pushed aside by up to 24 pixels only.
  - K3 goes further both ways than on the page. K2 has a wider range and also changes the noise in the edges.
  - At K6 = 0 the scene is the one of S11 = Osc. At 50 % it already wins over a dark camera picture, because it has more contrast.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle: same shapes, same widths, coarser; the smallest bubbles are 3 to 4 SD
  pixels wide.

Checked in simulation (the real circuit)
  - the six stills of the page at 720p, same clip and moment, side by side, and five presets at 1080p; every knob at 0 / 50 / 100 % and every
    switch on two clips; Init at 1080p, 1080p24, 1080p25, 720p, 720p50, 1080i, 1080i50, 480i, 576i, 480p and 576p; eight moments of the moving street
  - colours against the stills by class of dye, in three rings round the middle: within 5 % for the big areas, 10 to 20 % lighter in a few small
    or dark ones
  - camera noise on a still scene after 80 fields, K4 at 0, light that changes from field to field, 720p (mean of 1023 / % of the picture over
    16 / over 64):
      Init on the man 1.98 / .20 / .005        Oil And Dye on the faces 1.88 / .18 / .005
      Boiling on the street 1.71 / .38 / .011  Blue Room on the eye 1.46 / .12 / .002
      Init without noise .09 / .15 / .002      Init with K4 at 50 % 2.72 / 1.90 / .037 (that is the motion)
  - a cut (from another clip, from black, from white; still scene, K4 at 0): after 80 fields the same picture as without the cut (over 32 of 1023:
    .2 to .6 % of the picture), nothing stays stuck. From black it takes longest: a quarter of the picture still differs after 40 fields
  - the first and last columns and lines: the first and the last pixel of a line are a quarter darker (the output smoothing of the base, against
    the black outside the line, as in every program built on it); from the second pixel on nothing stands out, and no line does
  - line starts that wander by a clock: .06 % over 64
  - slow turns of P12, K1, K2, K3 and K6: no jumps beyond a pixel. K1 lets bubbles come in twelve batches. The last eighth of K6 moves the oil most
  - power-up: one dark field, then the dyes fade up over a quarter of a second. S10 over 520 fields, from one set to the next and on
  - the field engine's numbers and the colour table against exact arithmetic (an emulator of the processor)
  - the clocks of the currents and the bubbles run over every 47 seconds and more: started just before it, the picture shows no seam
  - moving scenes at 1080p, 720p, 1080i and 480i, line against line: no line shows where the old and the new map meet
  - run before the last repairs (left border, top of the heat) and not again, since those don't touch what is tested: the knobs on the second
    clip, the colours by class, the turns of K1, K2, K3 and K6, the cut, the emulator, the clocks running over

Not checked
  - HD HDMI input windows (rx_capture): there is no known good build of this program to compare with

Only hardware can tell
  - the colours of the picture underneath with this HD HDMI placement. The oils' own colours could turn round with it as well
  - thick HD HDMI bars: many dark rims on strong colours, slow. The output smoothing is in and white is at 767
  - how a real camera's automatic exposure stirs the oil

Build (stock)
  8 of 8 on the default seed 1 (no [firmware] entry), no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         87.54      6,726  27
  HD HDMI           83.35      6,727  27
  HD Dual           89.96      6,849  28
  HD Standalone     90.93      6,726  27
  SD Analog         89.73      6,878  28
  SD HDMI           87.05      6,771  30
  SD Dual           84.85      6,960  31
  SD Standalone     86.21      6,861  30
  HD Analog on seeds 1, 2, 3 and 4: 87.54, 84.33, 82.15 and 91.35 MHz.
  HD HDMI HSYNC pin skew on seeds 1, 2, 3 and 4: -0.13, +0.76, +0.67 and -1.29 ns (good is above about -1.1).
  Free: about 270 logic cells under the gate of 7,000 on HD Analog, one block RAM on SD Dual, 92 words of the processor.
