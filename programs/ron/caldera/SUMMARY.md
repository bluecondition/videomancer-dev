CALDERA (programs/ron root)
v0.1.3 (2027-01-02): named settings.
  K4 Fire has 8 named settings (Lava, Sulphur, Coals, Plasma, Acid, Gold, Ice, White Heat) instead of numbers; it starts on Lava as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.2's, repacked (compared, identical).
v0.1.1 built 2026-12-23. Concept round 25, from the page's stills and live player.
0.1.1: no more tear in the first lines of moving scenes. Lines 0 .. 7 can only show the last field's first row of cells; the next eight lines
now go over from it to this field's, where 0.1.0 switched at once. Nothing else has changed.

v0.1.2: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.1 and 0.1.2 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.2 (stock LZX, seed 1). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         84.90      6,496  27
  HD HDMI           89.29      6,495  27
  HD Dual           88.62      6,616  28
  HD Standalone     97.51      6,504  27
  SD Analog         88.90      6,645  28
  SD HDMI           90.85      6,527  30
  SD Dual           89.21      6,722  31
  SD Standalone     90.51      6,657  30
  HD HDMI HSYNC pin skew +1.16 ns (good is above about -1.1).

What it does
  The picture as fire under a crust of black rock. Brightness is heat. Where the scene is hot the plates of the crust part and
  melt shows between them, its glow falls on the edges of the rock, and the big plates crack again into small ones; where it is
  cold there are hairlines, or nothing. The heat has a memory: a coarse map cools at the speed K3 gives, so whatever moves
  leaves a trail of cooling rock. No camera pixel is shown and there is no frame memory: the plates do not depend on the
  picture, only how far they stand open does.

Controls
  K1 Plates   80 .. 340 px at 1080 (default 48 %, 160 px); the small plates are .4 of that
  K2 Drift    the crust slides, left of centre to the left, right to the right, up to 260 px a second (default 56 %, 5 px a second).
              47 .. 53 % holds it. The melt goes on creeping under it
  K3 Cooling  white to black in .27 s, .9 s (default 42 %), 12 .. 14 s. Shows only where something moves
  K4 Fire     eight sets of fire and rock: Lava, Sulphur, Coals, Plasma, Acid, Gold, Ice, White Heat
  K5 Smooth   how much of the scene's detail the heat follows (default 20 %)
  K6 Camera   camera strength (default 100 %). At 0 the program's own lava field: slow bright currents and two vents
  S7 Heat from Light / Dark
  S8 Crust    Whole / Broken: with or without the small plates
  S9 Rock     Rough / Glass: basalt, or dark glass with hard glints. With glass the glow of the melt shows in the glints
  S10 Moon    Off / On: the lamp from one side, swinging 62 degrees either way with a period of 29 seconds
  S11 Source  Video / Osc (lit globes in three sizes)
  P12 Heat    how much of the scene is hot enough to open the crust (default 50 %, headline)
  Presets: Init, Night, Cold, Lake, Sulphur, Long Memory, Coals, Vents.

Engine (one latency in every mode: processing_delay_clks 96; the picture is about 20 lines late, more with Smooth)
  Built on the round 25 base (.r25_work/base/r25base): cells of 8 x 8 pixels, two one-pole filters down and two across, automatic
  levels, and a tiny processor for everything that happens once a field. Its program is in the .vhd, in the lines that start
  with "--|"; .r25_work/tools/cpu25.py makes the table below them and emulates it (498 of 512 words; at most 31,700 clocks a field at
  1080, 18,700 at 720, 12,300 in SD, inside the blanking of every timing).
  heat      the larger of the brightness and a memory of it, 60 x 34 points of 16 steps, each cooling a step on its turn of the dice,
            read back smoothly. A 256-entry table x the plate size gives how far the two kinds of crack stand open there
  plates    points on a jittered grid, the nearest and second nearest of four, on every 8th pixel of a line, large and small through
            one search (4 clocks each). Distance to the crack = (first - second) x .53 / their distance. Between two nodes it is a
            ramp; where the nearest plate has changed the next value counts the other way, so the ramp runs through nothing just
            where the crack is. That gives cracks to a fraction of a pixel from one node in eight
  tile      one 64 x 32 tile of 4-bit melt, read smoothly eight times a cell: two for the wander that keeps the plates from being
            polygons, two for the warp of the melt, two for its skin, two for the own scene. The colour sets share its memory and are
            read in blanking
  stone     two 4-bit slopes a point (tile of 64 x 32, 3.2 pixels a point), every plate its own piece and its own mirror image, lit from
            the moon's side, smoothed across and between lines
  colour    512 entries: 128 of melt by temperature, 12 levels of glow x 32 shades of rock. The processor works them out as 8 bits of
            Y, Cb and Cr, an eighth of the table a field at 720p (4 fields at 1080, 16 in SD)
  Sources of the .vhd: .caldera_work/src (pieces), gen.py (tables), mk.sh (puts them together). model.py is the page's shader in numpy.

How it differs from the page
  - Another arrangement of plates, and another arrangement of the program's own lava field.
  - The chip's automatic levels leave a little more of the scene's top end unclipped: a room with a few very bright spots comes out
    colder, the other clips the same. A bit more Heat makes up for it: Sulphur has 63 % where the page has 50 %, which gives the
    same share of melt on the page's clip (16.7 % of the picture against 17.4 %).
  - The glow on the rock takes no account of the stone's slope.
  - Glass has somewhat fewer glints.
  - Osc is the round 25 base's globes, drifting, and not the page's four globes over a swell.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of the scene; the crust there starts with another piece of the
  plates, and everything else is the same. In SD a hairline is one pixel wide, so it is a little bolder there.
  At 24 to 30 fields a second the rock cools half as fast.

Learned here
  - Yosys stops with "count_id" (abc9) at registers whose input is one of two sums chosen by a condition. One adder a register cured it.
  - A sign that flips on every new plate along a line must start each line anew. It ran on from line to line, so on a perfectly still
    input the two mirror cases, which round differently, swapped from field to field: 12 % of the pixels changed a little, unseen by
    the noise test. The test that found it: time held, the same input every field, compare whole fields. The first point of a line is no
    place to start either: on the top line it still holds what the processor read last.
  - Truncating a small signed colour leans it toward green: dark rock came out greenish. Half a step added to the stops cured it.

Checked in simulation (random blanking and random RAM collisions; no hardware)
  - the seven stills beside the page's and Cold (1080p, drift held); every knob at 0 / 50 / 100 % and every switch (720p);
    1080p, 720p, 1080i, 480i, 576i, 480p
  - the same input every field with time held: identical fields in Init (1080p, 720p, 480p), Lake (720p), Coals (720p50) and Sulphur
    (576p). In 1080i and 480i, where two different fields take turns, single points of the heat map now and then stand a step higher
  - camera noise on a still scene, % of the picture changing by more than 0.12 / 0.30 from field to field: Init 0.09 / 0.00,
    Night 0.02 / 0.00, Cold 0.05 / 0.00, Lake 0.07 / 0.00, Sulphur 0.18 / 0.01, Long Memory 0.02 / 0.00, Coals 0.31 / 0.00, Vents 0.04 / 0.00
  - the walking figure and the street at 720p; a bright disc crossing a dark room, for the trail at K3 0 / 42 / 90 %
  - the slide: stone and cracks go at the same speed (88 and 89 px a second at K2 78 %), right of centre to the right
  - the first 24 fields after power-up (black rock for five fields, then the moon comes up) and 60 fields after a hard cut (the heat settles
    in about 40); the corners of the picture. The first and last column are a quarter darker: the output's smoothing meets the black there
  - the processor's numbers and colours against the page's laws: mean error of a colour .01 .. .03
  - 2.8 seconds of Init, Night and Coals on a still scene: the crust holds still, the light on it turns with the moon
  The footage, the first fields and the cut are from just before the last fixes (colour rounding, line start), which move a colour or a
  distance by one step at most; everything else is on the final source.
  - 0.1.1 against 0.1.0 on the same input. A still picture, 120 .. 200 fields at 720p, 480i and 480p: not one pixel differs.
    The moving Walk clip in seven timings: only lines 7 .. 15 differ (3 .. 7 of a field when interlaced). In numbers the step from
    line to line hardly changes, since cracks are steep everywhere; enlarged, the notch in them at line 7 is gone
  - where the memory of heat is renewed, every 32 lines, fast motion changes by 10 of 1023 from field to field instead of 7 around it.
    0.1.0 does the same; it does not show, so it was left

Only hardware can tell
  - whether the hairlines are calm while Drift runs
  - thick HD HDMI bars: bright cracks on black (Night, Long Memory) are the kind of edge that sets them off. The output smoothing is in
  - Caldera shows no camera colour, so a swapped input would not show

Build (stock)
  8 of 8, seed 1 on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog        90.05      6,496  27
  HD HDMI          93.26      6,500  27
  HD Dual          83.28      6,612  28
  HD Standalone    87.89      6,520  27
  SD Analog        88.66      6,655  28
  SD HDMI          87.37      6,535  30
  SD Dual          87.46      6,721  31   (31 of 32 block RAMs, the tightest)
  SD Standalone    91.87      6,659  30
  HD HDMI HSYNC pin skew -1.23 ns (good is above about -1.1).
  Seed 1 stays: on this core builds at -2.4 and -2.6 were clean on hardware. HSYNC and DE are caught in the same order as in 0.1.0
  (.r26_work/top/parity.py).
  0.1.0: HD Analog on seeds 1 / 2 / 3 gave 92.02 / 88.57 / 87.11 MHz, and HD Standalone stalled on seed 1.
