REGRESS (programs/ron root)
v0.1.0 built 2026-12-24. Concept round 29, approved by Ron from six stills. The controls are the page's.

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

Build (stock)
  8 of 8 on seed 1, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         92.40      6,683  27
  HD HDMI           93.01      6,677  27
  HD Dual           95.49      6,795  28
  HD Standalone     79.13      6,626  27
  SD Analog         86.27      6,839  28
  SD HDMI           87.54      6,726  30
  SD Dual           91.58      6,909  31
  SD Standalone     90.70      6,753  30
  HD Analog on seeds 1, 2 and 3 before the last three small changes: 92.7, 88.3, 88.6 MHz.
  HD HDMI HSYNC pin skew +0.03 ns on seed 1 (data -2.33 .. -0.62).
  Block RAM is full: SD Dual has one left. About 320 logic cells are free under the gate of 7,000; the processor has 93 words left.
