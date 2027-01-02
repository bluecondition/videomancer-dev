SUKAJAN (programs/ron root)
v0.1.3 (2027-01-02): named settings.
  K4 Jacket has 8 named settings (Koi, Yokosuka, Peony, Tiger, Indigo, Neon, Cream, Silver) instead of numbers; it starts on Koi as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.2's, repacked (compared, identical).
v0.1.1 built 2026-12-23. Concept round 25, from the page's stills.
0.1.1: no more tear at line 8 in moving scenes. Lines 0 .. 7 can only show the last field's first row of cells; the next eight lines
now go over from it to this field's, where 0.1.0 switched at once. Nothing else has changed.

v0.1.2: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.1 and 0.1.2 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.2 (stock LZX, seed 1). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         98.12      6,693  27
  HD HDMI           87.15      6,683  27
  HD Dual           88.73      6,802  28
  HD Standalone     94.48      6,704  27
  SD Analog         88.90      6,834  28
  SD HDMI           95.24      6,730  30
  SD Dual           88.90      6,920  31
  SD Standalone    100.25      6,841  30
  HD HDMI HSYNC pin skew +0.75 ns (good is above about -1.1).

What it does
  The picture sewn on a silk souvenir jacket. It is smoothed (K5) and divided into 3 .. 7 tones (K1); every tone is one
  colour of thread laid in its own direction in satin stitch, a round twisted gold cord runs along the outlines, and
  bare silk in soft folds shows where nothing is sewn. One lamp (K2) lights all of it, so a whole tone turns bright or
  dark with the direction of its thread. No frame memory.

Controls
  K1 Colours  3 .. 7 tones (default 6). Tone 1 is the bare cloth.
  K2 Lamp     50 % still, left of it the lamp swings (+/- 67 degrees), right of it it goes round; faster further out, at
              100 % once in 2.2 s (default 30 %, a slow swing)
  K3 Thread   distance of the threads 4 .. 14 px at 1080 (default 40 %); the stitches grow with it
  K4 Jacket   1 Koi, 2 Yokosuka, 3 Peony, 4 Tiger, 5 Indigo, 6 Neon, 7 Cream, 8 Silver. Cream turns light and dark round.
  K5 Smooth   how far the picture is simplified first (default 34 %)
  K6 Camera   camera strength (default 100 %). At 0 it sews a scene of its own: Fuji with snow, sun in a ring, clouds, waves
  S7 Bare cloth  Dark / Light: which end of the picture is left bare (it turns the own scene round as well)
  S8 Cord     Off / On (default On)
  S9 Cloth    Silk / Denim
  S10 Boil    every stitch is laid again eight times a second
  S11 Source  Video / Osc
  P12 Sew     0 % gold outlines on bare cloth, 26 % half the stitches, 62 % all of them, from 50 % on thicker and
              thicker padding (default 78 %, headline)
  Presets: Init, Outline, Half Sewn, Padded, Peony, Cream, Denim, Souvenir.

Engine (one latency in every mode: processing_delay_clks 100; the picture is about 24 lines late at 1080p)
  Built on the round 25 base (timing, input, Osc, cells of 8 pixels, smoothing, automatic levels, output with its
  [1 2 1]), which gives every pixel its brightness, one over its slope and the lamp's light on the slope.
  tones     brightness x tones; the rest / slope = pixels to the outline below and above. Where tones would get thinner
            than 24 pixels (12) every second (three of four) outlines are left out; a cord thins out before it goes.
  threads   across = (x ty - y tx) / pitch, along = (x tx + y ty) / stitch, as line starts (processor) + x times a step.
            The row and the stitch each look up a chance: where the row's stitches begin, a stitch's shade, when it goes in.
  light     light round the thread + light along the arch of the stitch + a shine that needs both, from three small
            tables a tone; the lamp is worked into the tables. Then the shade from the two edges (table) and the cord.
  colour    64 steps of light x 8 threads, three colour stops a ramp, fitted to the page's curves.
  silk      four sine waves, three of them bent by the ones before, worked out every eight pixels; denim is half of it
            plus ribs.
  own scene mountain, snow, sun, ring, clouds and waves as slopes from their outlines, one cell every eight clocks.
  processor 512 + 256 + 256 words of 16 bits in three block RAMs / ROMs. Once a field: the knobs' glide, the lamp, all tables
            (light tables 4 tones a field at 1080, 3 at 720, 1 at SD). Once a line: where every thread, wave and shape of the
            next line begins.

How it differs from the page
  - Threads are held apart so they do not beat with the lines of the picture: at least 4.5 pixels (of a 1080-line picture)
    at 720 lines and 1080i, 6 at 480p / 576p, 8 at 576i, 9.5 at 480i. At power-up (6.5) only 576i and 480i are coarser than
    1080p; the lower part of K3 does little at SD.
  - The lamp's tables are made a few tones at a time: a turning lamp moves on 20 times a second at 1080, 15 at 720p, 5 at
    SD. With K2 near its ends the light moves in visible steps at SD.
  - Osc is the base's lit globes in three sizes, not the page's shapes.
  - The own scene is close, not the same: the sun and its ring are larger, the waves are even, the clouds are all equally thick.
    S7 turns it round too, so S7 does something at K6 = 0 as well.
  - With the cord off, one stitch in eight is always in, so P12 at 0 is never bare cloth only.
    With the cord on and P12 at 0 there are no stitches at all (as on the page), so K3 and S10 have nothing to act on there.
  - Boil repeats after 8.5 seconds.
  - Tones differ a little on some scenes, because the automatic levels are the base's: Cream on the walk scene sews a tone the
    page leaves bare, and on the street scene (Padded) the brighter parts are one tone lower than on the page. That is the
    settled state (the same after 70 and after 200 fields); after a cut the levels take about a second.
  - The first and the last pixel of a line are about a quarter darker (the base's smoothing on the way out).

Sizes
  1080p, 1080i and 720p show the same picture. SD shows the 4:3 middle; its cells are twice as large, so small shapes are
  rounder, the own scene's waves are rougher, and a few single stitches float in the gap between the sun and its ring.
  Threads are coarser at 480i / 576i (see above).

Bugs found on the way (worth knowing for similar engines)
  - A job that left the table address where it had written last shifted every table of the next line: noise and bands of
    320 lines. The last job of a field now puts the address back.
  - The light on the bare silk had a part that followed the brightness in 16 steps; it drew faint contour lines round every
    outline. The page has that part on the threads only.
  - "No cloud in this zone" was written as -2000, which does not fit 12 bits: clouds everywhere.

Checked in simulation (random blanking, random flip-flops at the start, random RAM collisions; no hardware)
  - the nine stills beside the page's, on the shipped source; every knob at 0 / 50 / 100 % and every switch; all eight
    jackets on one scene; 1080p, 720p, 1080i, 480i, 576i, 480p
  - the same input every field (lamp still): only the bare silk changes, by its own drift
  - 1080p60 / 50 / 30 / 25 / 24 and 720p60 / 50: the same picture to the pixel (nothing over 16 of 1023)
  - camera noise on a still scene, lamp still, % of the picture changing by more than 0.12 / 0.30 from field to field:
    Init 0.93 / 0.10, Outline 0.82 / 0.09, Half Sewn 0.87 / 0.10, Padded 1.03 / 0.12, Cream 0.89 / 0.11, Denim 0.61 / 0.06;
    Init with K5 at 0 1.34 / 0.12
  - a source that breaks off in the middle of a line, in the vertical blanking and after 40 lines: the picture is whole
    again, nothing sticks. Line lengths that wander by a clock: the same picture
  - K3 let go from 0 to 100 % at 1080p: no beats against the pixels
  - the processor: 36,200 clocks of work in a field's blanking at 1080 (1080i has 48,400), 28,700 at 720 lines, 13,100 at SD
    (480i has about 19,000); at most 778 clocks a line
  - 0.1.1 against 0.1.0 on the same input. A still picture, 120 .. 200 fields at 720p, 480i and 480p: not one pixel differs.
    The moving Walk clip in seven timings: only lines 8 .. 15 differ (4 .. 7 of a field when interlaced), and the step in light into
    line 8 falls from 103.7 to 72.9 of 1023 at 1080p (70 on the lines around it) and from 114.1 to 87.1 at 720p (85)

Only hardware can tell
  - whether the threads are calm on a real camera and a real display (they never move themselves; the outlines do)
  - thick HD HDMI bars: the base's output smoothing is in, but the threads are fine and high in contrast
  - the camera's colour with this placement (a steady wrong tint over everything = the pin-capture problem: try another seed)

Build (stock)
  8 of 8, no timing miss. Seed 1 everywhere but on HD Standalone, where the router stalls on seed 1 and the stock flow goes on to
  seed 2 by itself (after 300 s; the known stall of the Standalone core).
  config          Fmax MHz    LC   RAM
  HD Analog          91.75   6696    27
  HD HDMI            95.94   6686    27
  HD Dual            89.23   6816    28
  HD Standalone      88.84   6716    27
  SD Analog          87.97   6853    28
  SD HDMI            96.33   6721    30
  SD Dual            97.31   6913    31
  SD Standalone      91.40   6840    30
  HD HDMI HSYNC pin skew -0.62 ns (good is above about -1.1); 0.1.0 read +0.76, -0.57, +0.64 and -0.74 on seeds 1 .. 4.
  HSYNC and DE are caught in the same order as in 0.1.0 (.r26_work/top/parity.py).
  No [firmware] seed line. 0.1.0's HD Standalone stalled on seed 2 and passed on 1, 3 and 4. An older netlist read -2.11 ns on
  seed 1, so measure the pin skew again after any change of the source.
