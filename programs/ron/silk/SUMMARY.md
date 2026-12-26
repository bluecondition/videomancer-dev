SILK (programs/ron root)
v0.1.1 built 2026-12-23. Concept round 25, from the stills that were left out of the page's three (Ron asked for it by name).
0.1.1: no more tear at line 8 in moving scenes. Lines 0 .. 7 can only show the last field's first row of cells; the next eight lines
now go over from it to this field's, where 0.1.0 switched at once. Nothing else has changed.

v0.1.2: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.1 and 0.1.2 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.2 (stock LZX, seed 4). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         97.38      5,656  26
  HD HDMI           96.71      5,663  26
  HD Dual           95.10      5,774  27
  HD Standalone     93.68      5,684  26
  SD Analog         99.76      5,805  27
  SD HDMI           84.55      5,694  29
  SD Dual           95.33      5,886  30
  SD Standalone     96.33      5,815  29
  HD HDMI HSYNC pin skew +0.29 ns (good is above about -1.1).

What it does
  The picture as a cloth. Brightness is height, and one sheet of silk or velvet lies over it, with folds of its own, under
  one lamp. Loose, the scene is a relief under hanging folds; drawn tight, the folds go and the scene stands out in the
  sheen. No camera pixel is shown: light and colour come from two slopes at every pixel, how the cloth leans to the lamp and
  how it leans across. No frame memory: only one row of cells is remembered, so a still camera gives a still scene under
  slowly moving cloth.

Controls
  K1 Folds    how wide the cloth's own folds are, on average 200 .. 480 px from fold to fold at 1080 (default 40 %)
  K2 Lamp     near 50 % the lamp stands still, to the left it swings, to the right it circles, faster further out
              (default 30 %, a slow swing)
  K3 Depth    how deep the folds are and how high the scene stands (default 50 %)
  K4 Colour   Scarlet, Champagne, Midnight, Emerald, Pearl, Copper, Violet, Black
  K5 Smooth   how much of the scene's detail the cloth follows (default 40 %)
  K6 Camera   camera strength (default 100 %). At 0 a set of slow billows is left
  S7 Pushed   Out / In: whether light parts stand up or sink
  S8 Cloth    Satin (narrow bright sheen) / Velvet (dark face, light rims)
  S9 Draught  Light / Strong: how fast the cloth wanders
  S10 Shot Silk  Off / On: the shine and the ground in different colours
  S11 Source  Video / Osc
  P12 Draw    0 % loose .. 100 % drawn tight (default 60 %, headline)
  Presets: Init, Loose, Drawn Tight, Velvet, Shot Silk, Champagne, Black, Billow.

Engine (one latency in every mode: processing_delay_clks 84; the picture is 20 lines late, more with Smooth)
  Built on the round 25 base (.r25_work/base/r25base): cells of 8 x 8 pixels, two one-pole filters down and two across,
  automatic levels, brightness and slopes read back a line at a time, and a tiny processor for everything that happens once
  a field. The processor's program is in the .vhd, in the lines that start with "--|"; .r25_work/tools/cpu25.py makes the
  table below them and emulates it.
  folds     one 64 x 16 tile of slopes (one block RAM). Its row is the same all along a line, because the folds lean by a
            fixed 1 : 3, so a line of 64 slopes is mixed once a line: big folds, then the same ones at half the size with a
            slow offset of their own. p_across reads it twice a cell, at a place the picture pushes to the side.
  light     two slopes -> two small tables -> one product (satin) or a sum (velvet) -> palette address
  palette   256 colours worked out after every field from four colours of the chosen cloth; the gleam on top turns white
            only where it is strong
  output    light to luma with white at 767, [1 2 1] on Y, U and V

Learned here
  - The concept stills dim only the light (13/16) and leave the colour, while the output stage dims light by 11/16. Colour
    tables have to be scaled by .846 for the same look, not by .6875. The first version was pale for that reason.
  - A gleam added as white makes the cloth look like plastic. Bleaching the palette by the gleam's strength (15 - 9 g^1.6)
    keeps silk's colour in all but the brightest lines.

How it differs from the stills
  - Folds of the second size are the big ones at half size, tied to them but for a slow offset, instead of a pattern of
    their own.
  - The folds' lean is fixed at 1 : 3.
  - Osc is the round 25 base's lit globes in soft hollows: three sizes, one place in eight empty, every other row drifting the
    other way.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle, a little softer, since a cell is still 8 pixels wide.

Checked in simulation (random blanking and random RAM collisions; no hardware)
  - all eight presets beside the stills; every knob at 0 / 50 / 100 % and every switch; 1080p, 720p, 1080i, 480i, 576i, 480p
  - the same input every field: identical fields in 8 cases (Init, Loose, Shot Silk, Velvet, Billow; 720p60, 720p50, 480p,
    480i, 576p)
  - camera noise on a still scene, % of the picture changing by more than 0.12 / 0.30 from field to field: 0.00 / 0.00 in
    Init, Loose, Velvet and Black
  - 2.8 seconds of motion: heavy cloth, no jumps
  - the processor's numbers against floating point over five timings and six knob settings: worst 0.80 of what is allowed
  - 0.1.1 against 0.1.0 on the same input. A still picture, 120 .. 200 fields at 720p, 480i and 480p: not one pixel differs.
    The moving Walk clip in seven timings: only lines 8 .. 15 differ (4 .. 7 of a field when interlaced), and the step in light into
    line 8 falls from 27.6 to 5.2 of 1023 at 1080p (9.7 on the lines around it) and from 25.8 to 6.0 at 720p (10.4)

Only hardware can tell
  - whether the dark ends of Black and Midnight hold up on a real screen
  - the camera's colour with this placement (Silk draws its own colours, so a swapped input would not show)

Build (stock)
  8 of 8, seed 4 ([firmware] seed) on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         93.37      5,661  26
  HD HDMI           99.83      5,659  26
  HD Dual           98.59      5,774  27
  HD Standalone     81.70      5,678  26
  SD Analog        102.36      5,812  27
  SD HDMI           97.58      5,710  29
  SD Dual           97.18      5,893  30
  SD Standalone     95.52      5,819  29
  HD HDMI HSYNC pin skew -0.19 ns (good is above about -1.1).
  Seed 4 because the HD HDMI input then catches HSYNC and DE as 0.1.0's did (windows -0.92 and -1.06 ns; 0.1.0 -0.99 and -0.75). On seed 1 they
  are -0.31 and -1.33, and for 3 in 10 of the decoder delays that rainpane's good and bad builds allow, U and V would change
  places over the whole picture. Seeds 2, 3, 8 and 9 would do too; 5, 6 and 7 not.
  Measure again after any change of the source: tools/rx_capture_route.sh, then .r26_work/top/parity.py old.cap new.cap.
