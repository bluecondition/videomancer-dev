KRACKLE (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Colours has 5 named settings (Cosmic, Cold, Fire, Radiation, Black And White) instead of numbers; it starts on Cosmic as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-24. Concept round 28, approved by Ron from six stills. The controls are the page's; K4 at 0 % (still), S10 Bright and
the own scene come from the spec.

What it does
  The camera as a cosmic comic page. The scene's light plus a slow, wild noise is an energy, printed in five flat colours. Round black dots in
  three sizes pile up along three of the four borders between them. The picture is inked over it, live, in black and a light colour. Stars
  stand in the darkest colour, rays burst in from the rim (S8). The dots stay where they are and grow and shrink; the colours flow (K4).

Controls
  K1 Fineness     the three grids of dots 129 / 75 / 44 .. 60 / 35 / 20 units apart (1080-line pixels) (default 45 %)
  K2 Wildness     the noise x 0.25 .. 1.1 (default 34 %)
  K3 Dots         their radius x 0.5 .. 1.25 (default 66 %)
  K4 Flow         0 % still .. 100 % the noise moves 126 units a second down and 76 to the left (default 40 %)
  K5 Colours      1 Cosmic, 2 Cold, 3 Fire, 4 Radiation, 5 Black and White (default 1)
  K6 Camera       camera strength (default 100 %). Toward 0 % the program's own scene comes through: two soft lights that drift past each other,
                  with a drawn outline (from 25 % down; with Osc always)
  S7 Ink          On / Off
  S8 Rays         Off / On: 64 wedges, 26 of them drawn, all anew 12 times a second
  S9 Print        Clean / Newsprint: 45 degree dots, 9 units apart, light x 0.72, not in the darkest colour
  S10 Krackle     Black / Bright: the dots in the lightest colour, under the ink
  S11 Source      Video / Osc
  P12 Energy      0 % night with a few islands .. 100 % overload (default 50 %) (headline)
  Presets: Init, Cold, Blast (S8), Radiation, Black and White, Overload (S8), Newsprint (S9), White Hot (S8, S10).

Engine (one latency in every mode: processing_delay_clks 28)
  Shell of the round 26 base (timing, input, Osc, cells, automatic levels, output with [1 2 1] on Y, U and V, white at 772). Everything is
  measured in units of a 1080-line picture.
  map        80 x 45 cells of light, 24 units each. A cell keeps its value until the new one is two steps (of 256) away; then it goes a
             quarter of the way there, from eight steps on half of it. With 24 to 30 fields a second: half, and all of it.
  noise      42 x 24 points, 48 units apart, 10 bits: value noise in three sizes added up, written point by point all field long
  energy     one number a cell column for the next line: map and noise, each as a quadratic B-spline (the noise's points 48 apart become points
             24 apart, so one walk along the line serves both). Pixel by pixel the walk is three additions; four fixed comparisons give the colour
  dots       a row engine works out how big each dot of a row is, up to three rows ahead: energy from the four nearest cells and the noise's four
             nearest points, a table for how much a dot wants to be there, x its own size x K3. The painter draws them on the next line as chords:
             distance squared from a table, root from another, x pitch. The line's RAM holds, for every four pixels, where the first one starts and
             where the farthest ends; the reader clears it behind the beam. Up to 546 dots are asked a line
  ink        the live light, averaged over four or five pixels, against the map. Each of three pixels of the line above that has ink moves the
             bound by 8 counts, then three votes of five pixels: no specks, strokes with smooth edges
  rays       angle and distance by CORDIC (12 decisions, half of them two a clock)
  processor  1,004 of 1,024 words, four clocks an instruction, one multiplier. In the open the noise; by interrupt the numbers of each line and the
             next row of dots; once a field knobs, levels and grids. The painter reads its RAM in the clocks it leaves free
  RAM        map 8, processor 4, noise 3, line of dots 3, sizes of dots 2, squares, roots, random, colours, cells, columns, ink 1 each = 27

Learned here
  - Dots as chords: the root of a small difference is coarse, so big dots get flat tops. Taking differences below 1/4 of the scale in quarters (and
    halving the root) brought the error from about 1 pixel to under half of one, for 20 cells and no RAM.
  - A dot that asks one cell pops when that cell changes. The mean of the four nearest, a map that goes a part of the way, and a dot that
    begins small (the 1.5th power of the distance from its band's edge): 47 instead of 64 whole spots come or go in a field on the street clip,
    91 instead of 122 on the man, and the largest of them are 8 to 10 pixels in radius instead of 13 to 15.
  - A slow map is seen first in the ink: it is the light against the map, so every moving edge gets a thick band. Small changes slowly,
    big ones fast keeps both: the noise of the camera moves nothing, a moving face keeps thin lines.
  - Ink that votes with the line above needs three taps (over the pixel and two to either side); with one it grows teeth.
  - The automatic levels take 60 to 70 fields to settle. Pictures and flicker measured before that are of something else.
  - 1 / the pitch and the levels' gain by one step of Newton's a field: no division anywhere.

How it differs from the stills on the page
  - Islands of colour, dots, stars and rays lie in other places: other random numbers.
  - The ink has hard edges and is a little bolder (light ink 1.5 % of the picture on the man, page 1.2 %; tower 9.1, page 7.5; faces 7.2,
    page 7.7). It is measured against the map, not against a second, finer average, so the finest hairs and wrinkles are missing.
  - On what moves the ink is a little thicker, because the map is one or two fields behind.
  - A cluster of dots has more small ones at its rim: they begin gently, and their band is a fifth wider for it.
  - The stars are small diamonds. The colours are the page's to within a step of 32 in Cb and Cr.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of it (240 .. 1680), with the same dots in the same places and round;
  the newsprint's dots are 3 to 4 pixels apart there and look like a fine weave.

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written, codes in blanking), all on the
final code
  - all six looks of the page beside the approved stills, same clip and moment (720p60); all eight presets at 1080p; every knob at 0 / 50 / 100 %
    and every switch; the street clip in motion, eight moments
  - the same still scene at all fifteen timings, 1080p24 to 480i and 576i: the same picture, shares of the colours equal within 2 %, one latency,
    first and last lines and columns like their neighbours
  - camera noise on a still scene, K4 at 0 % (% of the picture that changes by more than 16 / 64 of 1023 from field to field):
                     720p60       1080p30      1080i60      480p60
      man            0.74 / 0.56  0.62 / 0.49  0.83 / 0.64  0.78 / 0.59
      faces          2.81 / 2.20  2.36 / 1.85  2.62 / 2.02  2.98 / 2.33
      tower          1.74 / 1.39  1.44 / 1.15  1.56 / 1.23  1.99 / 1.56
      kiss, woman, ship at 720p60: 1.8 / 1.3 to 1.5 (rays off; with rays 16 % of the picture changes twelve times a second, as meant)
    All of it is the rims of ink on fine texture. Colours, dots and borders stand still: without ink under 0.1 %.
  - dots on moving scenes, 720p60 (whole spots of 3 pixels radius and more that come or go in one field; how much of the picture the dots change;
    the largest such spot, mean radius): street 40, 1.5 %, 8 pixels; man turning his head 88, 3.9 %, 10; faces 33, 1.9 %, 9; woman 23, 3.0 %, 7
  - bars and a disc that move quickly at 1080i, 720p and 480p: straight, no torn line, dots of the row above the picture cut off cleanly
  - power-up, a cut to another scene, K1 and P12 turned from 0 to 100 % in ten fields, a line start that wanders by a clock
  - a second look, on the final code: one frozen frame at 1080p and at 720p has the same dots in the same places, and the light ink covers 1.55 and
    1.48 % (man), 10.3 and 10.1 % (street). On street, man and woman, moving, eight fields each at 720p: most dots only grow or shrink by a rim of
    about one pixel from field to field, but 21 to 26 patches a field turn black or lose it that are 3 or more pixels deep, ink and dots together,
    2 to 4 of them 5 or more; the largest was a dot of 10 pixels radius that went at once. There is no memory for single dots, so only the map can
    calm them. The flicker of the ink on a still scene is about that of Shonen's outlines, which Ron approved (its Init: 1.76 % over 64)
  - before the last changes (which touch none of it): the row engine at K1 100 % and the shortest lines is never late: the first line is painted 5,600
    clocks before it is shown at 480i, 86,000 with 1080 lines

Only hardware can tell
  - the hue. The program draws its own colours; if violet and yellow come out as other colours, U and V are swapped there.
  - thick HD HDMI bars: dots and ink are hard edges, near full swing, on moving pictures. The output smoothing is in and white is at 772.
  - how restless the ink looks with a real, noisy camera on richly textured clothes and leaves, and how much the dots pop when a scene moves fast.

Build (stock)
  8 of 8, no timing miss. Seed 1 on seven configs. SD Standalone hung on seed 1 (killed after 300 s, the core's own two carry cells) and passed on
  seed 2, which the stock Makefile tries by itself.
  config           Fmax MHz   LC     RAM
  HD Analog         90.44      6,440  27
  HD HDMI           89.65      6,433  27
  HD Dual           86.37      6,560  28
  HD Standalone     92.79      6,447  27
  SD Analog         93.09      6,616  28
  SD HDMI           91.30      6,503  30
  SD Dual           90.56      6,697  31
  SD Standalone     87.54      6,608  30
  HD Analog on other seeds: 90.33 (2), 89.31 (3).
  HD HDMI HSYNC pin skew -1.08 ns on seed 1. Other programs that read -2.4 and -2.6 on this core were clean on the hardware, so no other seed was tried.
  Block RAM is full: SD Dual has one left. About 560 logic cells are free under the gate of 7,000; the processor has 20 words left.
