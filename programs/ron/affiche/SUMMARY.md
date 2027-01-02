AFFICHE (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K5 Posters has 5 named settings (Primary, Swiss, Night, Faded, Black And White) instead of numbers; it starts on Primary as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-23. Concept round 27, picked by Ron.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 2; 0.1.0 had seed 1. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.0 did). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         85.65      6,929  27
  HD HDMI           84.71      6,929  27
  HD Dual           83.81      7,043  28
  HD Standalone     85.65      6,858  27
  SD Analog         85.44      7,080  28
  SD HDMI           85.44      6,966  30
  SD Dual           82.20      7,155  31
  SD Standalone     85.03      7,003  30
  HD HDMI HSYNC pin skew +0.59 ns (good is above about -1.1).

What it does
  A street wall of posters pasted over posters and ripped back. Four sheets and a board, every sheet the same live picture in another
  print: the photograph, a black and white dot print, a poster of big letters, a print in four flat inks, the bare brown board. Every sheet
  is torn by a noise of its own; the edges are ragged, show the white core of the paper, curl a little and lay a soft shadow on the
  sheet below. No frame memory: the photograph and the inks come from the arriving picture, the rest from a map of 80 x 45 cells of its
  brightness, one field old.

Controls
  K1 Tear Size   620 .. 240 pixels (default 60 %, right = smaller). The middle of the screen stays where it is
  K2 Print Size  dots 17 .. 40 pixels, letters 1 .. 2.4 times 150 x 205 pixels (default 30 %)
  K3 White Edge  how wide the paper's core shows, a hairline .. thick (default 50 %)
  K4 Restless    every sheet's level swings by itself, 12 to 20 s a swing (default 30 %). At 0 only the picture moves
  K5 Posters     1 Primary, 2 Swiss, 3 Night, 4 Faded, 5 Black And White
  K6 Camera      camera strength (default 100 %). At 0 a scene of its own: big soft discs and a slanting band that drift
  S7 Tears       Anywhere / By Tone: dark parts of the picture tear first
  S8 Movement    Harmless / Tears: what moves is ripped down; it heals in 2.6 s
  S9 Paper       Fresh / Weathered: duller, with dirt run down
  S10 Photo      On Top / Underneath: the pile the other way up (inks, letters, dots, photograph, board)
  S11 Source     Video / Osc
  P12 Rip        0 % the photograph with its first small bites .. 100 % the board with a few last scraps (default 56 %, headline)
  Presets: Init, Down To Type, Torn, Night Posters, Scraps, Nearly Bare, Dig It Out (S10), Black And White (S8).

Engine (one latency in every mode: processing_delay_clks 60)
  Built on the round 26 base: timing, input, Osc, the map with its smoothing and automatic levels, output with [1 2 1] on Y, U and V and
  white at 767.
  tears      one tile of 64 x 32 points in four banks, a smooth look a clock. Eight clocks go round: four sheets, a coarse and a four
             times finer look each, the finer one pushed sideways by the coarse one. Between the eighth clocks a loop per sheet runs
             straight to the next value.
  shadow     the corner differences of the same look give the noise's slope, and with it the same noise a little further up and to the
             left: the shadow costs a loop per sheet and no look at all.
  edge       a small tile of fine noise, four pixels a point, added to all four; the core's width follows a sheet's finer noise.
  dots       a screen turned by .35 of a radian; distance from the dot's middle, squared, against the map.
  letters    sixteen, 16 x 16 points of two bits, my own shapes. Straight between the points and cut at one half: clean at any size.
  inks       the live picture 256 pixels further to the right, against three levels of the automatic levels, with a memory of the line
             above so that noise makes no specks.
  light      shadow, curl, wrinkles, dirt, darker type and the board's grain add up as one exponent; one product for light, one for colour.
  movement   a slow copy of the map on 40 x 23 points and what is left of the movement, 12 bits a point.
  processor  495 of 512 words, 3,170 clocks a field: knobs, automatic levels, the steps through the tears, dots and letters, the sheets' levels.
  Block RAM  base 13, processor 1, tears 4, fine noise 1, letters 2, inks 1, colours 1, the map late 1, movement 3.

Learned here
  - Tears that follow the picture flicker with the camera's noise, because a threshold turns one step of the map into pixels. What
    stopped it without making it slow: a cell of the map follows only a change of two steps or more, and stops one step short of it.
    The picture that changes by more than 64 of 1,023 in a field went from .8 .. 1.2 % to .1 %.
  - A value that dies away with few bits does so in jumps. All points step down together, and on the way out the part of the next step
    that is already due is taken off: 4 stored bits look like 9. Take the part that was due in the field the value was written in.
  - There are free clocks in a cell of the map: a multiplier of one adder, lowest bit first, gave 32 places between two rows for less
    than the two adders that had given 8. With 8 the edges had ledges four lines high.
  - A fine noise with a grain of single pixels makes combs of an edge. Only noise with a few pixels a point looks like paper.
  - A line buffer that is read close to where it is written must never meet the write: one column of the picture did (a thin upright line,
    only in the simulator that returns noise for such a read). Start reading on the other parity.
  - The words behind the ones the picture reads can still hold the processor's constants: that made room in 512 words.

How it differs from the stills on the page
  - The tears have the page's sizes and character but lie in other places: K1 zooms about the middle of the screen, and the noise is a tile.
  - The dots print the picture in its place. The page shows a part of it, enlarged.
  - The letters are the sixteen A B C E H I K L M N O R S T X Y in my own heavy shapes, picked at random.
  - The scratches on the board are shorter and fainter.
  - The last eighth of P12 tears faster than on the page, so that 100 % is the board with a few scraps whatever the picture is.
  - S10 was free on the page: Photo On Top / Underneath, with a preset (Dig It Out). S8 has one too (Black And White).

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle: the tears, dots and letters have the same size, but the rows show other
  letters, and edges and dots are coarser (a dot of 17 pixels is 8 SD pixels).

Checked in simulation (the real circuit)
  - the six stills of the page at 1080p, same clip and moment, side by side; every knob at 0 / 50 / 100 % and every switch; all presets; all five
    poster sets; Init at 1080p, 720p, 1080i, 480i, 576i and 480p; the moving street at 720p, 1080i and 576i, and its first 72 lines: no tear
  - camera noise on a still scene, K4 at 0, change from field to field: over 16 of 1,023 in .4 to 1.7 % of the picture, over 64 in .09 to .13 %.
    The same with S8 on: noise does not set it off. Without noise nothing changes at all. K4 at 30 % alone: .17 % over 64
  - line starts that wander by a clock: .1 to .2 % over 64
  - slow turns of P12, K1, K2 and K3: no jumps
  - power-up: one field without a map, then complete. A cut: one field shows the new picture in the old tears. The automatic levels take about a
    second, and with S8 on the whole wall is ripped and heals in 2.6 s
  - S8: a hole heals evenly from field to field; with S8 off the circuit is the same to the bit as before that change
  - the processor's steps, sizes and levels against exact arithmetic

Only hardware can tell
  - the photograph's colours with this HD HDMI placement (the posters have their own)
  - thick HD HDMI bars: many hard edges, but they move little. The output smoothing is in and white is at 767
  - how much a real camera's noise and automatic exposure stir the tears with S7 on By Tone, and set off S8

Build (stock)
  8 of 8, seed 1 on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         82.15      6,919  27
  HD HDMI           85.44      6,929  27
  HD Dual           81.82      7,049  28
  HD Standalone     85.44      6,849  27
  SD Analog         85.03      7,079  28
  SD HDMI           85.65      6,966  30
  SD Dual           84.48      7,168  31
  SD Standalone     84.97      7,000  30
  HD Analog on seeds 1, 2 and 3: 82.15, 85.44 and 83.42 MHz.
  HD HDMI HSYNC pin skew +0.16 ns (good is above about -1.1).
  Block RAM is full: SD Dual has one left. About 80 logic cells are free under the gate of 7,000 on HD Analog. The processor has 17 words left.
