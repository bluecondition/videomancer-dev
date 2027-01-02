GEODE (programs/ron root)
v0.1.3 (2027-01-02): named settings.
  K4 Stone has 8 named settings (Amethyst, Citrine, Carnelian, Emerald, Rose, Lagoon, Onyx, Fluorite) instead of numbers; it starts on Amethyst as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.2's, repacked (compared, identical).
v0.1.1 built 2026-12-23. Concept round 25, approved from the page.
0.1.1: no more tear in the first lines of moving scenes. Rows of cells above the picture were worked out from this field's first row and
the last field's next two, which jumped at lines 8 and 16. Now all three come from the last field, and lines 16 .. 23 go over from them
to this field's. Nothing else has changed.

v0.1.2: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.1 and 0.1.2 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.2 (stock LZX, seed 6). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         94.61      6,388  27
  HD HDMI           84.68      6,382  27
  HD Dual           96.39      6,504  28
  HD Standalone     91.34      6,402  27
  SD Analog         97.57      6,541  28
  SD HDMI           95.75      6,431  30
  SD Dual           97.18      6,624  31
  SD Standalone     95.24      6,547  30
  HD HDMI HSYNC pin skew +1.01 ns (good is above about -1.1).

What it does
  The picture as a stone that has been sawn through and polished. Brightness is depth in the stone: the darkest parts are
  rough rock, the rest is banded agate, and above one level, set by P12, the stone opens into hollows. A tube of gold leaf runs
  round every hollow, its shadow falls in, and the hollow is walled with flat-faced crystals that catch one lamp face by
  face. No camera pixel is shown: everything is drawn from the scene's brightness, how steep it is and how it leans to the
  lamp. No frame memory (four rows of cells, and three more kept for the top of the next field), so a still camera gives a
  still scene. What moves by itself is the lamp (K2) and the bands, which grow outward by a tenth of a band a second.

Controls
  K1 Bands    5 .. 30 bands between the rock and the hollows (default 50 %)
  K2 Lamp     near 50 % the lamp stands still, to the left it swings, to the right it circles, faster further out
              (default 30 %, a slow swing). The glints jump from face to face
  K3 Crystals size of the crystals, 17 .. 96 px at 1080 (default 50 %); the rock's grains go with them
  K4 Stone    Amethyst, Citrine, Carnelian, Emerald, Rose, Lagoon, Onyx, Fluorite
  K5 Smooth   how much of the scene's detail the stone follows (default 28 %)
  K6 Camera   camera strength (default 100 %). At 0 one big stone with two hollows of its own is left
  S7 Hollow   Light / Dark: which parts of the scene open
  S8 Lamp     Front / Behind: from behind, a soft pool of light glows through agate and crystals and the rock is black
  S9 Lip      Plain / Gilt
  S10 Rind    Off / On: rough rock in the darkest parts, or agate all the way
  S11 Source  Video / Osc
  P12 Open    0 % a solid slab, all bands .. 100 % a wall of crystals (default 42 %, headline)
  Presets: Init, Lightbox, Slab, Citrine, Crystal Wall, Onyx, Rose, Whole Stone.

Engine (one latency in every mode: processing_delay_clks 92; the picture is 20 lines late, more with Smooth)
  Built on the round 25 base (.r25_work/base/r25base): cells of 8 x 8 pixels, two one-pole filters down and two across,
  automatic levels, brightness and slopes read back a line at a time, and a tiny processor for everything that happens once
  a field. The processor's program is in the .vhd, in the lines that start with "--|"; .r25_work/tools/cpu25.py makes the
  table below them and emulates it. It is 504 of 512 words here.
  bands     one table of 1,024 steps of brightness, written after every field: up to the edge the bands, above it how much
            of the picture's light the crystals get. So a pixel costs one look-up, however many bands there are.
  crystals  scattered points in a grid of 16 x 16 cells, one to a cell or one big one to a block of four. The nearest of
            four is looked for at every other pixel, two rows of points by turns; an odd pixel takes the clearer of its
            neighbours. The direction from the point (32 of them) picks one of six faces, a table gives how each face stands
            to the lamp, and how clearly the nearest point won draws the joint and its bright bevel.
  edge      (brightness - threshold) / slope = pixels from the hollow's edge: the lip's light across it, then its shadow.
            On nearly flat ground the lip thins away in eight steps and the shadow goes with it.
  palette   four ramps of 64 colours (stone, crystals, lip, rock), one written after every field. Shade moves a colour along
            its ramp, never to grey.
  output    light to luma with white at 767, [1 2 1] on Y, U and V

Learned here
  - A table read in both arms of an if (two read expressions) becomes logic: 705 LUT for one 512 x 8 table. Choose the
    address first, read once.
  - The base holds the first row of cells for the lines above it, so the bands stood upright in the top 24 lines, plainest at
    SD (5 % of the height). Rows 0, 1 and 2 are now kept for the next field, and a row above the picture is twice row 0 less
    row 1 or 2, so the slope goes on: two more block RAMs, about 55 cells. Since 0.1.1 the three are renewed together in row 4,
    after their last use, so they always come from one field. Reading rows 1 and 2 upside down (one RAM, no logic) was tried
    first: it left a row of small flat eyes along the fold wherever the stone is nearly flat. Worth moving to the base if
    another program shows it.
  - A lip that thins on flat ground must take its shadow with it, or black specks are left; and a thin lip must show the
    bright middle of its tube, not its dark sides.

How it differs from the stills
  - The picture sits 20 lines lower (the base). Its top 24 lines are not camera picture but the slope below them carried on.
  - The shadow in the hollow is shorter where the edge is gentle (see above).
  - Six cells were tried for every point on the page, four here: now and then a joint runs straight along the grid.
  - From behind, the rock is one plain near-black; the page keeps a trace of its grain.
  - Rose opens a little less on the Room clip, because the automatic levels settle differently there (not looked into).
  - Osc is the round 25 base's lit globes in three sizes, over the built-in stone at four tenths, instead of the page's four
    globes over a swell.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle, a little softer, since a cell is still 8 pixels wide;
  a few of the finest lines in the agate are lost there.

Checked in simulation (random blanking and random RAM collisions; no hardware)
  - the seven stills of the page beside the chip's pictures at the same preset and scene (1080p): mean brightness within 4 %,
    colour 3 - 10 % weaker (the output's smoothing). Slab and Rose too, before the lip's last tuning (Rose 6 % darker)
  - every knob at 0 / 50 / 100 % and every switch (720p); P12, K1, K3 and K5 turned from end to end in two seconds: no jumps
  - 1080p, 720p, 1080i, 480i, 576i, 480p; first and last columns and lines
  - the same input every field, lamp and bands held: identical fields in 8 cases (Init, Citrine, Lightbox, Onyx, Crystal
    Wall, Slab, Rose; 720p60, 720p50, 1080p24, 1080i, 480i, 576i, 480p)
  - camera noise on a still scene, % of the picture changing by more than 0.12 / 0.30 from field to field: Init 0.13 / 0.01,
    Lightbox 0.09 / 0.00, Slab 0.02 / 0.00, Citrine 0.11 / 0.01, Crystal Wall 0.00 / 0.00, Onyx 0.18 / 0.01, Rose 0.11 / 0.01,
    Whole Stone 0.00 / 0.00
  - moving footage: Init on the walk, Onyx on the street, eight moments in half a second each; the lamp for 2.8 seconds on a
    still scene
  - power-up: the picture is complete in the fourth field, right levels after about a second. A hard cut: settled to
    the eye in under a second, in small steps, while the automatic levels find the new scene
  - the processor's numbers against floating point
  The sweeps, the street footage and the cuts are from before the last change, which only touches the top 24 lines and the ground
  of the Osc picture. Everything else is the shipped source.
  - 0.1.1 against 0.1.0 on the same input. A still picture, 120 .. 200 fields at 720p, 480i and 480p: not one pixel differs.
    The moving Walk clip in seven timings: only lines 8 .. 31 differ (4 .. 15 of a field when interlaced), and the step in light falls
    from 91.9 to 9.7 of 1023 into line 8 and from 73.7 to 23.5 into line 16 at 1080p (25 on the lines around them), from 64.5 to 12.1
    and from 52.2 to 28.7 at 720p (31)

Only hardware can tell
  - whether the thin bands and joints are calm on a real camera, K1 and K5 at their ends most of all
  - thick HD HDMI bars: the output smoothing is in, but Crystal Wall is all sharp edges and flashes when the lamp moves
  - the camera's colour with this placement (Geode draws its own colours, so a swapped input would not show)

Build (stock)
  8 of 8, seed 6 ([firmware] seed) on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         92.09      6,385  27
  HD HDMI           91.04      6,387  27
  HD Dual           89.45      6,505  28
  HD Standalone     99.00      6,399  27
  SD Analog         87.90      6,535  28
  SD HDMI           94.30      6,437  30
  SD Dual           83.48      6,630  31   (31 of 32 block RAMs, the tightest)
  SD Standalone     93.80      6,539  30
  HD HDMI HSYNC pin skew -0.07 ns (good is above about -1.1).
  Seed 6 because the HD HDMI input then catches HSYNC and DE as 0.1.0's did (windows +0.94 and +1.13 ns; 0.1.0 the same). On seed 1 they
  are -0.35 and -0.12, and for 2 in 10 of the decoder delays that rainpane's good and bad builds allow, U and V would change
  places over the whole picture. Seeds 2, 3, 4, 7, 8 and 9 would do too; 5 not.
  Measure again after any change of the source: tools/rx_capture_route.sh, then .r26_work/top/parity.py old.cap new.cap.
