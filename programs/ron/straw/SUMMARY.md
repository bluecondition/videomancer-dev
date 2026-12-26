STRAW (programs/ron root)
v0.1.1 built 2026-12-23. Concept round 25, from the stills that were left out of the page's three (Ron asked for it by name).
0.1.1: no more tear at line 8 in moving scenes. Lines 0 .. 7 can only show the last field's first row of cells; the next eight lines
now go over from it to this field's, where 0.1.0 switched at once. Nothing else has changed.

v0.1.2: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.1 and 0.1.2 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.2 (stock LZX, seed 10; 0.1.1 had seed 3. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.1 did). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         91.11      5,869  25
  HD HDMI           94.30      5,877  25
  HD Dual           86.32      5,993  26
  HD Standalone     83.30      5,898  25
  SD Analog         91.81      6,022  26
  SD HDMI           88.90      5,916  28
  SD Dual           93.52      6,090  29
  SD Standalone     90.47      6,029  28
  HD HDMI HSYNC pin skew -0.32 ns (good is above about -1.1).

What it does
  The picture as straw marquetry. It is cut into 3 .. 8 pieces by its brightness and every piece is laid with split straw at an
  angle of its own. Straw shines along its fibre, so how bright a piece is comes only from its angle to the lamp: turn the panel
  (P12) and the pieces flash one after the other, until what was light is dark. No camera pixel is shown. No frame memory: a
  still camera gives a still panel under a moving lamp.

Controls
  K1 Tones    3 .. 8 pieces (6 at power-up)
  K2 Lamp     near 50 % the lamp stands still, to the left it swings by 25 degrees, to the right it circles, faster further out
              (default 30 %, a slow swing). The straw stays where it is laid: only its shine moves, and with it the brass's
              glints and the window in the lacquer
  K3 Straw    how wide a straw is, 6 .. 30 px at 1080 (default 38 %, about 12 px)
  K4 Colour   Gold (one ramp for all), and seven dyed sets: Paris, Claret, Peacock, Ebony, Indigo, Rose, Olive
  K5 Smooth   how much of the scene's detail the cuts follow (default 34 %)
  K6 Camera   camera strength (default 100 %). At 0 nested lozenges are left that open from the middle
  S7 Light    Dark / Light: which end of the picture's light becomes the shiny end
  S8 Lay      Plain / Chevron: strips 64 px wide, every other one mirrored. They match at P12 = 0 and part as it turns
  S9 Inlay    Saw (a dark saw line round every piece) / Brass (a round brass wire let into it, lit by the lamp)
  S10 Finish  Matt / Lacquer: deeper colour, and a window lies in the polish
  S11 Source  Video / Osc
  P12 Turn    turns the panel in the light by up to 90 degrees (default 0, headline)
  Presets: Init, Shimmer, Negative, Chevron, Paris, Brass, Lacquer, Lozenge.

Engine (one latency in every mode: processing_delay_clks 108; the picture is 20 lines late, more with Smooth)
  Built on the round 25 base (.r25_work/base/r25base): cells of 8 x 8 pixels, two one-pole filters down and two across,
  automatic levels, brightness and slope read back a line at a time, and a tiny processor for everything that happens once a
  field. The processor's program is in the .vhd, in the lines that start with "--|"; .r25_work/tools/cpu25s.py makes the table
  below them and emulates it (all 512 words used, 11,500 clocks a field).
  pieces    brightness x the number of pieces = which piece and how far into it; that x a piece's width in pixels (from one
            over the slope) = how far away the edge is. Where a piece is narrower than 8 pixels two are taken as one, under 4
            pixels four, so strips stay whole and outlines closed.
  place     for each of the 8 pieces the processor works out how its straw runs: two steps for a pixel, two for a line, and
            where the straw stands in the middle of the first line. p_lay adds a line's step to all of them in blanking (one
            block RAM, 72 clocks). A pixel's place = its piece's number for this line + x times its steps. Chevrons fold x.
  straw     two small tables of chances, by the straw's number and by the length of straw (420 px): where it is cut, its shade, a
            few degrees of angle, four hairs. Light = |sin(angle to the lamp)|^2.4 from a table, x joints and saw lines.
  colour    a palette of 8 pieces x 64 lights, filled after every field from a few steps; the brass wire has a table of its own
  output    light to luma with white at 767, [1 2 1] on Y, U and V

How it differs from the stills
  - Outlines are cleaner: no broken lines or half strips where pieces crowd together.
  - Lacquer's light pieces are honey and cream; on the still they were clipped to pale yellow.
  - The hairs run along the whole length of a straw, not 160 px at a time.
  - The lamp moves (the stills hold it): a swing by default, and on top of it a sway of 3 degrees either way over about 6 seconds.
    In the concept's own law the lamp would have turned the straw with it. At the default swing the straw near the edges would then
    have moved 8 px a field, two thirds of its own width, and flickered; so the straw stays and the light moves, as on a real panel.
  - Osc is the round 25 base's lit globes in soft hollows: three sizes, one place in eight empty, every other row drifting the
    other way.

Sizes
  1080p, 1080i and 720p give the same picture, SD shows the 4:3 middle of it. Straws are never narrower than the raster can show: 7.5 px
  at 720 lines, 9.5 px at 576p, 10 px at 480p, 14 px at 576i, 17 px at 480i (in pixels of a 1080-line picture; 6 px at 1080). So the
  lowest part of K3 does nothing there: up to 13 % at 720p, 26 .. 29 % at SD, 46 .. 56 % at SD interlaced. At the default the straw is
  the same width on every progressive raster and a little wider at SD interlaced.

Learned here
  - Judge the motion in numbers before trusting stills: anything fine that turns about the middle moves fast at the edges.
  - K1 has labels, and a labelled knob powers up with its label's number (3), not with a position. The knob hold of the base (4
    counts) swallowed that, and the program would have started with 3 pieces instead of 6. The processor now reads K1 as a number
    until it has once stood at 8 counts or more.
  - Interlaced SD needs its own least width: a straw under 4 field lines high turns into a dashed pattern.

Checked in simulation (random blanking and random RAM collisions; no hardware)
  - all eight presets beside the stills at 1080p (lamp held; before the lamp change, which leaves a held lamp as it was)
  - every knob at 0 / 50 / 100 % and every switch at 720p; 1080p, 720p, 1080i, 480i, 576i, 480p, 576p; the thinnest straw at 720p,
    480p, 480i and 576i
  - the lamp at work over 2.8 seconds: Init, Brass, Lacquer at their defaults, Init with the lamp circling; a walking figure
  - the same input every field: identical fields in 9 cases (all presets but Shimmer; 720p60, 720p50, 480p, 480i, 576p, 576i, 1080i)
  - camera noise on a still scene, % of the picture changing by more than 0.12 / 0.30 from field to field: Init 0.05 / 0.00,
    Chevron 0.08 / 0.01, Brass 0.63 / 0.05, Paris 0.06 / 0.01
  - the processor's 90 numbers a field against floating point over seven timings and six knob settings: worst 0.79 of what is allowed
    (1 % of full size)
  - 0.1.1 against 0.1.0 on the same input. A still picture, 120 .. 200 fields at 720p, 480i and 480p: not one pixel differs.
    The moving Walk clip in seven timings: only lines 8 .. 15 differ (4 .. 7 of a field when interlaced), and the step in light into
    line 8 falls from 42.2 to 15.4 of 1023 at 1080p (23 on the lines around it) and from 46.4 to 24.0 at 720p (37)

Only hardware can tell
  - thick HD HDMI bars: fine, crisp lines all over the picture are the kind that set them off. The output smoothing is in
  - how calm the outlines are on a real camera with Smooth at 0
  - the camera's colour with this placement (Straw draws its own colours, so a swapped input would not show)

Build (stock)
  8 of 8, seed 3 ([firmware] seed) on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         90.42      5,874  25
  HD HDMI           95.05      5,867  25
  HD Dual           91.81      5,983  26
  HD Standalone     92.10      5,904  25
  SD Analog         93.11      6,009  26
  SD HDMI           88.02      5,909  28
  SD Dual           93.37      6,104  29
  SD Standalone     92.05      6,044  28
  HD HDMI HSYNC pin skew -0.79 ns (good is above about -1.1).
  Seed 3 because the HD HDMI input then catches HSYNC and DE as 0.1.0's did (windows -1.30 and -0.75 ns; 0.1.0 -1.31 and -1.06). On seed 1 they
  are -0.68 and -1.09, and for 2 in 10 of the decoder delays that rainpane's good and bad builds allow, U and V would change
  places over the whole picture. Of seeds 2 .. 9 only 3 will do.
  Measure again after any change of the source: tools/rx_capture_route.sh, then .r26_work/top/parity.py old.cap new.cap.
