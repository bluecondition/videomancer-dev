SHONEN (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K1 Page has 4 named settings (One Panel, Four Panels, Four Flipped, Six Panels) instead of numbers; it starts on One Panel as before.
  K5 Ink has 5 named settings (Black, Blue, Red, Colour Page, Spot) instead of numbers; it starts on Black as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-23. Concept round 27, approved by Ron. The controls are the page's; S10 and the meaning of K4 are new.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 9; 0.1.0 had seed 1. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.0 did). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         86.21      6,824  27
  HD HDMI           87.27      6,822  27
  HD Dual           90.07      6,936  28
  HD Standalone     82.62      6,762  27
  SD Analog         83.59      6,970  28
  SD HDMI           81.82      6,863  30
  SD Dual           81.45      7,057  31
  SD Standalone     88.95      6,893  30
  HD HDMI HSYNC pin skew +1.05 ns (good is above about -1.1).

What it does
  The camera as a page of manga: bold outlines, solid blacks, dots for shade, white paper, slanted panels, and lines of force that rush at
  the middle. One panel of every page is the live picture, drawn sharp from the pixels. The others show parts of a stored copy, up to one
  field late, at 89, 62 or 57 % of their size. What moves by itself is the drawing (K4): lines drawn anew, speed lines that run, a
  pen that presses harder and softer.

Controls
  K1 Page         1 one panel, 2 four (live: top left), 3 four the other way (live: top right), 4 six (live: middle above)   (default 1)
  K2 Pen          thin lines and dots 7 pixels apart .. a brush and dots 14 pixels apart (default 60 %)
  K3 Black        solid black below 12 .. 42 % of the light; two sizes of dots follow above it (default 50 %)
  K4 Speed        0 % everything stands still; the lines are drawn anew up to 10 times a second, each at its own moment, speed lines run up
                  to 900 pixels a second, the pen's pressure drifts (default 30 %)
  K5 Ink          1 Black, 2 Blue, 3 Red, 4 Colour Page (paper in the scene's colours, four steps each of red, green and blue), 5 Spot
                  Colours (each panel's dotted parts in one flat colour) (default 1)
  K6 Camera       camera strength (default 100 %). At 0 % a lit sphere drifts over a horizon, inked like everything else
  S7 Lines        Focus / Swapped: which panels get lines of force and which speed lines
  S8 Tone         Dots / None
  S9 Print        Positive / Negative
  S10 Paper       White / Newsprint: greyer, pinker paper with fibres, browner ink
  S11 Source      Video / Osc
  P12 Force       0 % none .. 100 % they reach far in, the middle stays free (default 60 %) (headline)
  Presets: Init, A Page, Spot Colour, All Force, Colour Page, Six Panels, Night Scene (S9, blue), Weekly (S10).

Engine (one latency in every mode: processing_delay_clks 44)
  Shell of the round 26 base (.r26_work/base/r26lite) without its map: timing, input, Osc, levels, output with [1 2 1] on Y, U and V and
  white at 767. Everything is measured in units of a 1080-line picture.
  live       columns of 4 units; two running averages down the screen (2/8 of the difference a line at 1080p and 720p, 3/8 or 5/8 where a line
             is taller). Their mean gives the slope across, their difference the slope down; |slope| = larger + 3/8 smaller. The mean is also
             the light for black and dots.
  store      128 x 90 cells of 16 x 12 units, 4 bits, in three memories (row mod 3), so three rows can be read at once. A cell keeps its old
             value until the new one is 3/4 of a step away. A finished row waits in one RAM and is carried in during the next row's last line,
             when no panel is reading. Panels above the gutter show the last field, those below it this one: none reads across the place where
             it is written.
  spline     a quadratic B-spline, at any place and size: down the screen once a column, along the line pixel by pixel; brightness and both slopes
  colours    30 x 30 cells of 4 + 4 bits for Colour Page; the sum with the light is cut into four steps each of red, green and blue
  dots       45 degrees, fixed to the page: two sums a pixel, max + 3/8 min for the round shape, soft over about a pixel
  lines      angle and distance from the panel's middle by CORDIC (12 decisions, half of them two a clock), 201 wedges a turn, one random
             word for each: thickness, start, black (5 of 8) or white. The word's address moves with the time, a wedge later than the other
  page       five slanted borders at most, each one number a line; the distance to the nearest one carries border and gutter
  processor  505 of 512 words, 672 clocks a line (SD has 858), 2,388 once a field. It puts out 19 numbers a line: borders, own scene, dots, rows
  RAM        store 12, averages 3, colours 2, rings 3, processor 2, row, line table, random, papers and fibres 1 each = 27

Learned here
  - A panel that reads a store at another size tears where it crosses the line being written. Choose the scene parts so that every panel
    lies wholly above or wholly below that line, and carry a row in only when nobody reads.
  - The numbers of the next panel must be handed on before its first column comes to the interpolation, not when its first pixel does: six
    clocks too late showed as torn pixels along a slanted border, and only on a moving picture.
  - Ink that is decided pixel by pixel turns camera noise into blinking dots. What helped: slower averages (2/8 instead of 3/8 a line: 1.8
    instead of 2.9 % of the picture blinks), a limit well above the noise, a soft step 25 wide, and dots that shrink over 8 steps of light
    where the dotted part ends.
  - A pattern for the pen's pressure that is drawn anew changed 8 % of the picture at once. Two crossed waves that drift do it calmly.
  - A tile of 64 x 64 for paper shows as a pattern. Strips of 16 x 64, chosen and shifted by a hash of the place, do not.

How it differs from the stills on the page
  - The finest wrinkles and hairs in the live panel are missing: it is drawn from columns 4 pixels wide.
  - Black and dots in the live panel follow the live light alone (page: half of it a coarse copy), so their edges are a little livelier.
  - The other panels are softer and simpler (cells of 16 x 12 pixels); their outlines are a little rounder.
  - The dots' spacing is the page's at K2 45 to 60 %, about a tenth wider at both ends of the knob.
  - Always 201 wedges a turn (page: 90 to 220 with Force). Force moves their start and lets more of them appear.
  - Colour Page: a colour cell is 64 x 36 pixels, so colours run a little past the outlines.
  - Speed lines start and end at other places: other random numbers.
  - K4 is new, as the spec asked. The pen's pressure is two crossed waves, not random cells.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of the page (240 .. 1680). There the outer panels lose their outer
  part (a third on the six-panel page), and what is left of them shows the middle of the same part of the scene.

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written, codes in blanking)
  - all six looks of the page beside the approved stills, same clip and moment; all eight presets at 1080p; every knob at 0 / 50 / 100 %
    and every switch; the street clip in motion, eight moments; Six Panels at 1080p, 720p, 1080i, 480p, 480i and 576i; Colour Page at 480i, 576i;
    A Page at 720p50, 1080i50, 1080p25 and 1080p24
  - camera noise on a still scene, light that changes from field to field, K4 at 0 % (mean of 1023 / % of the picture over 16 / over 64):
      Init 4.3 / 8.1 / 1.76   A Page 1.3 / 2.6 / 0.50   Spot Colour 1.7 / 3.0 / 0.65   All Force 3.4 / 6.7 / 1.33   Colour Page 1.4 / 2.9 / 0.53
      Six Panels 0.7 / 1.4 / 0.23   Night Scene 1.2 / 2.6 / 0.43   Weekly 1.2 / 2.4 / 0.27
    Nearly all of it is the soft flank of the live panel's outlines, trembling by about 10 % of full white. In Init 0.16 % of the picture
    changes by more than 30 % of full white within 16 fields. Flat walls and foreheads are still; the other panels hardly move.
  - the same scene without noise: nothing moves at K4 0 %. At 30 % 0.8 % of the picture changes in two fields (at most 1.3 %), at 100 % 3 to 4 %,
    at 100 % with Force at 100 % 8.5 %
  - bars that move quickly at 1080p, 720p and 480i: straight in every panel, no torn line. At 480i a notch of 2 lines at the very top
  - K2, K3, K6 and P12 turned slowly from end to end on a still scene: no jumps
  - power-up (an upper kept panel is black for one field), a cut to another scene, K1 turned from page to page, a line start that wanders by a clock
    (all of these, and the moving bars, on the final code)
  - the processor at the line lengths of seven rasters: 672 clocks at most; the shortest line has 858

Only hardware can tell
  - the camera's colours with this HD HDMI placement (Colour Page is the only look that shows them). The cure is another seed.
  - thick HD HDMI bars: dots and needles are sharp edges, near full swing. The output smoothing is in and white is at 767.
  - how restless the outlines of Init look with a real, noisy camera. A thinner pen is calmer (K2 0 %: 1.4 % of the picture
    instead of 1.8), and so is a page of panels.

Build (stock)
  8 of 8, seed 1 on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         90.07      6,816  27
  HD HDMI           85.75      6,822  27
  HD Dual           85.75      6,944  28
  HD Standalone     91.52      6,754  27
  SD Analog         85.90      6,978  28
  SD HDMI           89.23      6,859  30
  SD Dual           81.68      7,053  31
  SD Standalone     84.73      6,884  30
  HD Analog on other seeds: 86.69 (2), 82.34 (3).
  HD HDMI HSYNC pin skew -0.03 ns (good is above about -1.1).
  Block RAM is full: SD Dual has one left, the processor seven words. About 180 logic cells are free under the gate of 7,000.
