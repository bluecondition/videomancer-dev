REGRESS (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K5 Colours has 5 named settings (Spectrum, Bone, Ice, Two Inks, White) instead of numbers; it starts on Spectrum as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-24. Concept round 29, approved by Ron from six stills. The controls are the page's.

v0.1.1 built 2026-12-28: the left border mended (Ron: "Yes please find the fault and rebuild"; the fault was found while Recall was built on this engine).
  The fault   The key of the live picture is the mean of four pixels, this one and the three before it. At a line's first three pixels those were
              pixels from before the line, black. Where the scene at the left border was only just solid it was cut there: ticks three pixels wide
              that show the layer behind, on rows that change with the noise.
  The mend    The first pixel counts four times, the second and third take their own pair twice (a choice between flip-flops, as in Recall).
              Nothing else is changed; the version is the only change in the TOML.
  Measured    Old and new on the same input, 60 fields of a moving clip, the last 4 kept (.regress_work/edgefix, logs/cmp2.log). "Wrong rows" =
              rows whose first column differs by more than 64 of 1,023 between the two; "ticks" = rows whose first column differs by more than 100
              from the fifth, old -> new (a real thing at the border counts in both).
                1080p  street, Init      wrong rows 182 .. 194 of 1,080 a field   ticks 104 .. 124 -> 0 .. 1
                1080p  man, Init         33 .. 49                                 20 .. 28 -> 10 .. 13
                720p   street, Init      99 .. 118 of 720                         53 .. 68 -> 2 .. 3
                720p   street, Two Inks  198 .. 213                               160 .. 184 -> 39 .. 51 (flat inks: what is left are real edges)
                1080i  street, Init      70 .. 96 of 540                          36 .. 51 -> 0
                480i   street, Init      24 .. 34 of 240                          18 .. 25 -> 3 .. 6
                480p   street, Init      56 .. 63 of 480                          39 .. 52 -> 10 .. 11
              The two builds differ in columns 0 to 5 only (0 to 3 by the key, 4 and 5 through the output's smoothing and the colour pairs);
              a flat picture is 499 in every column in both. Picture: .regress_work/edgefix/regress_left_border.jpg.
  Seen too    In one of the runs (480i, man, P12 at 76 %) a patch of 16 x 4 pixels in the middle of the picture (rows 20 .. 23, columns 506 .. 521)
              differs by up to 14 of 1,023 on about every second field. It is not the mend: the OLD build differs from itself there when only the
              simulator's random numbers change (seed 7 against 11 and 23). So some value the tools treat as undefined reaches the screen there
              (a block RAM read where it is written, or a value never set). Cause not looked into; not changed.
  Not checked for v0.1.1: anything but the left border (the looks, knobs, sizes, noise and timings are v0.1.0's; the change cannot reach them),
              576i / 576p. (Only Copies and Whirl, where the live picture is not in front: old and new are the same to the pixel.)
  The v0.1.0 vmprog is kept as .regress_work/edgefix/regress_v0.1.0.vmprog.

What it does
  Behind the picture is the picture, again and again. The dark parts of the scene are holes; through them it is seen again, smaller, turned a
  little and in another colour, and through its holes once more, up to twelve deep. All of it travels into the depth, toward a place that wanders
  over the screen. The live picture stands in front (S10), cut out by its own light.

Controls
  K1 Distance     each copy 1.12 .. 1.9 times smaller than the one before it (default 12 %)
  K2 Twist        each copy turned by up to 40 degrees against the one before it, either way; the middle is straight (default -10 %)
  K3 Shading      0 % flat .. 50 % a smooth relief .. 100 % three flat steps (default 45 %)
  K4 Speed        0 % still .. 100 % 0.55 copies a second; below a quarter the place all shrinks to slows down as well (default 40 %)
  K5 Colours      1 Spectrum, 2 Bone, 3 Ice, 4 Two Inks (a copy keeps its ink as it moves up), 5 White (default 1)
  K6 Camera       camera strength (default 100 %). Toward 0 % a soft ball in a ring comes through, which drifts
  S7 Endless      Off / On: beyond its border a copy is hole, or it goes on mirrored
  S8 Holes        Dark / Bright
  S9 Travel       Moving / Held (the place all shrinks to goes on wandering)
  S10 Front       Copies / Real Picture
  S11 Source      Video / Osc
  P12 Opening     the line between solid and hole at 0.02 .. 0.80 of the scene's range (default 52 %) (headline)
  Presets: Init, Lit Side, Two Inks, Cold, Bones, Only Copies (the six stills), White Masks, Whirl (a strong twist). Their P12 is 2 to 4 points
  off the page's: the chip's map reads a little lower than the shader's, and there the pictures agree best.

Engine (one latency in every mode: processing_delay_clks 32)
  Shell, map, automatic levels and processor of Infinity. Everything is measured in units of a 1080-line picture.
  map        80 x 45 cells of light, 24 units each, 8 bits, smoothed both ways, levelled. A cell keeps its value until the new one is a step away.
             The border between this field's rows and the last one's slides down evenly: every fourth line takes the newest row a part of the way
             to its new value (1/8 .. 1/2), so it is there when the next row begins
  layers     twelve reads of that map, each from a place of its own. While four lines are drawn, the blocks of 4 x 4 pixels of the next four
             are worked out: layer after layer walks along the row, one look a clock (481 a layer at 1080, 321 at 720, 181 at SD)
  a look     height between four cells, slope both ways, a running mean 1 2 1 of three looks; distance and direction of the edge in logarithms,
             16 steps an octave, no division
  a block    the layer whose edge goes through it or that covers it: distance to 1/8 pixel, direction in 64 steps, or height; the slope; and the
             next layer behind it with its shade. Of several edges in one block the one nearest to its middle is drawn
  a pixel    distance + direction x offset = cover in eighths; height goes on along the slope, so the shading has no blocks
  colour     Cb and Cr by turns, one number a pixel, from the input to the output; it runs one pixel ahead of the light
  front      half the live light (four pixels' mean), half the map, against the line of the layers
  processor  931 of 1,024 words, once a field: knobs, levels, travel, ten words of steps and a colour for every layer
  RAM        map 8, blocks 8, processor 4, picture ring 2, layers' steps, their colours, cells, column, delays 1 each = 27

Learned here
  - A map that is renewed row by row while the picture is drawn gives moving things teeth. A layer near its own size crosses the border between
    this field's rows and the last one's, and its edge jumps there, by up to 50 pixels on the dancer. Taking the newest row in small steps, every
    fourth line, spreads the jump over the row; on the clips no tooth is left. It cost no cells: one product of the shared multiplier was free.
  - Don't force a smallest slope along one axis to keep a distance finite: it drew combs one pixel wide in nearly flat parts. Without it the
    edges are right down to a slope of one step a cell.
  - Of several edges in one block draw the nearest, not the first one met: a comparison of four bits, and thin shapes stay whole.
  - The chip's map reads a little lower than the shader's. The presets' P12 was moved until picture and still agreed best, by numbers.
  - Room: Cb and Cr by turns on one set of wires from input to output, and running means and products folded into sums that were there anyway,
    brought 7,150 cells to 6,613.
  - A sign used twice in one sum stalls the router. An inverted copy of it in a flip-flop of its own cures that.

How it differs from the stills on the page
  - Mean difference to the page's pictures (of 255; 720p60, same clip, same moment, presets as they ship): Lit Side 5.1, Two Inks 8.1, Cold 8.7,
    Bones 8.8, Only Copies 8.7. Open Darks was drawn half a step of travel further on; there the difference is 9.3.
  - The edge of the live picture is calmer and without the page's fine grain: the light is averaged over four pixels.
  - Where three layers meet in one block of 4 x 4 pixels, and on rims thinner than about 4 pixels, the picture is right to about a pixel only.
  - Hard straight edges in the scene come out slightly wavy in the copies: the map has a cell every 24 pixels.
  - With S7 Off a copy's border has round corners and a dark rim, and it lies up to 12 units further in where the scene is only just solid.
  - The copies are one field behind the live picture. Very fast edges keep teeth of 2 to 4 pixels.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of it (240 .. 1680). The blocks are 4 x 4 pixels at every size, so at SD they
  are twice as large (and at 480i and 576i each stands for eight lines): outlines far down in the depth are coarser there and look a little
  striped. The near copies and the live picture are as clean as in HD.

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written)
  - all six looks of the page beside the approved stills, same clip and moment, at 720p60 and 1080p30; every knob at 0 / 50 / 100 % and every
    switch; sixteen corners of S7, S8, S10, S11, K6 and P12 at 0 or 100 %; the dancer in motion, eight fields each of two presets
  - camera noise on a still scene, travel held (% of the picture whose light changes by more than 16 / 64 of 1023 from field to field; the aim
    was under 1.5 % over 64):
                             720p60        1080p30       1080i60       480i60
      Init, jacket           2.40 / 0.06   2.90 / 0.08   3.89 / 0.22   4.37 / 0.19
      Init, dance            2.03 / 0.01   2.21 / 0.01   2.12 / 0.01   2.23 / 0.01
      Lit Side, man          4.87 / 0.06   4.91 / 0.08   8.17 / 0.20   6.00 / 0.11
      Two Inks, dance        2.27 / 0.05   2.49 / 0.09   2.49 / 0.09   2.48 / 0.06
      Cold, street           4.28 / 0.11   4.93 / 0.16   4.65 / 0.18   5.27 / 0.31
      Bones, hall            2.51 / 0.11   2.93 / 0.15   2.93 / 0.20   2.95 / 0.19
      Only Copies, faces     1.05 / 0.23   1.02 / 0.27   1.33 / 0.42   2.87 / 0.96
      White Masks, faces     1.45 / 0.37   1.37 / 0.43   1.83 / 0.65   3.76 / 1.20
      Whirl, dance           0.12 / 0.01   0.25 / 0.04   0.21 / 0.02   0.15 / 0.01
  - the moment when every copy becomes the one in front of it (K4 at 100 %, two wraps, three presets, 138 fields each at 480p60): the largest
    change from one field to the next is 1.3 to 1.6 times the usual one, and it does not fall on a wrap
  - slanted straight edges at 1080p and 480i, bars that move 12 units a field at 1080i and 480p: clean edges, no seam between blocks, no torn line
  - on the version before the last changes to the drawing (they touch none of it): power-up (one black field, then the picture, nothing garish),
    cuts to another scene (one mixed field), P12, K1, K2 and K5 turned from 0 to 100 % in twelve fields, a line start that wanders by a clock,
    the fold of S7 On (no line, no gap)
  - the first and the last column and line as light as their neighbours, 720p60 and 480i60 (the output stage of the base took black for the
    neighbour outside the picture and made both columns a quarter too dark; here the pixel at the edge is its own neighbour, as in Burst). The
    page's looks, the noise and the timings were run just before that change; it touches the light of these two columns only
  - the same still scene at all fifteen timings, 1080p24 to 480i and 576i: at most 0.02 of 1023 apart among those of one size, and the same mean light

Only hardware can tell
  - the hue. The program draws its own colours; if the first copy is not magenta to violet in Spectrum, U and V are swapped there.
  - the tint of the live picture, which can change with the placement on HD HDMI (CLAUDE.md, camera colour).
  - thick HD HDMI bars: strong colours meet at hard edges that move. The output smoothing is in and light ends at 768.
  - how calm the edge of the live picture is with a real camera on hair, leaves and patterned clothes.

Build (stock), v0.1.1
  8 of 8 on the default seed, no timing miss (.regress_work/build_v0.1.1.log).
  config           Fmax MHz   LC     RAM
  HD Analog         91.40      6,710  27
  HD HDMI           93.43      6,694  27
  HD Dual           94.98      6,824  28
  HD Standalone     86.34      6,655  27
  SD Analog         99.00      6,850  28
  SD HDMI           93.74      6,741  30
  SD Dual           87.13      6,929  31
  SD Standalone     94.23      6,788  30
  HD HDMI HSYNC pin reading on seed 1 (93.43 MHz, the stock build's placement): HSYNC 0.82 ns after the clock, data 2.22 to 0.37 ns before it (one reading).
  v0.1.0 was: HD Analog 92.40 / 6,683, HD HDMI 93.01 / 6,677, HD Dual 95.49 / 6,795, HD Standalone 79.13 / 6,626, SD Analog 86.27 / 6,839,
  SD HDMI 87.54 / 6,726, SD Dual 91.58 / 6,909, SD Standalone 90.70 / 6,753; HSYNC +0.03 ns on seed 1 (data -2.33 .. -0.62).
  Block RAM is full: SD Dual has one left. About 290 logic cells are free under the gate of 7,000; the processor has 93 words left.
