MYLAR (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K4 Foil has 8 named settings (Party, Champagne, Candy, Lagoon, Ruby, Jungle, Midnight, Chrome) instead of numbers; it starts on Party as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-22. Concept round 26, approved from the page.

What it does
  The picture as foil balloons, welded along their edges. The scene's brightness is cut into 2 to 6 tones and every tone is a
  sheet of metal foil blown up between its seams. The foil mirrors a room that is not there: a window with a crossbar, two
  lamps, a dark band at eye level. The reflections bend round the balloons, break on creases that run in from the seams, and
  drift slowly as the room turns. A lighter balloon throws a shadow on the darker one next to it. No camera pixel is shown:
  everything is drawn from the smoothed brightness, how steep it is and which way it falls. No frame memory (four rows of
  cells), so a still camera gives a still scene; what moves by itself is the room (K2), the breath (S10) and the own balloons.

Controls
  K1 Tones    2 .. 6 (default 4)
  K2 Turn     50 % the room stands still, to the left it swings, to the right it goes round (default 30 %, a slow swing)
  K3 Creases  strength of the creases (default 52 %). Above half they also come up on tight foil
  K4 Foil     Party, Champagne, Candy, Lagoon, Ruby, Jungle, Midnight, Chrome. On rainbow foil it colours the welds and
              shifts where the rainbow begins
  K5 Smooth   how much of the scene's detail the balloons follow (default 54 %); the own scene: how wide the balloons' edges are
  K6 Camera   camera strength (default 100 %). At 0 balls, hearts and stars of its own go up over dark foil
  S7 Colours  Many / One: every tone its own foil, or one foil, lighter from tone to tone
  S8 Seams    None / Welded: a flat knurled weld 7.5 pixels wide on either side of every seam
  S9 Finish   Mirror / Holo
  S10 Breath  Steady / Breathing: a slow wave along the diagonal, up and down again in 5.5 seconds
  S11 Source  Video / Osc
  P12 Air     0 % slack and crumpled .. 100 % tight (default 62 %, headline)
  Presets: Init, Slack, Tight, Silver, Hologram, Liquid, Deep Breath, Balloon Man.

Engine (one latency in every mode: processing_delay_clks 112; the picture is 20 lines late, more with Smooth)
  Built on the round 25 base: cells of 8 x 8 pixels, two one-pole filters down and two across, automatic levels, brightness
  and slopes read back a line at a time, and a tiny processor for everything that happens once a field. Its program is in the
  .vhd, in the lines that start with "--|": 1,273 words with its numbers and colours, of 1,280.
  tone      brightness x tones = the tone and the place within it; that place x (pixels for a change of brightness) = how many
            pixels to the nearer seam. One product each.
  profile   256 entries by that distance, written after every field: how far the foil leans, how dark it is, how strong the
            fine and the long creases are, whether this is the weld.
  creases   smooth noise along a line, read at the nearest point of the seam (across + down), so they run square to it
  sheet     a slow bend and a crumple of flat facets, both from one tile of 16 x 16 points that lies askew, read at two sizes
  room      the lean, across and down, is the address of two small tables: a wall by height, and three lights that are each a
            pattern across x a pattern down. Hard edges at a pixel's precision, and no picture of a room anywhere
  palette   64 steps from a foil's dark through its colour to its shine, or 24 hues x 16 lights for rainbow foil
  balloons  (K6 at 0) twelve, painted into a row of cells while the lines above it are drawn. A shape is a table of depths
            inside the outline, half of it, 16 x 32 points, straight lines between them
  output    light to luma with white at 767, [1 2 1] on Y, U and V

Learned here
  - The base's table of reciprocals, 4096 / (65 + 2 k), gives 63.0, and the direction of a slope that is exactly level or upright
    then comes out as 64 of 63: it wraps to the opposite side. Here it broke the welds into short dashes wherever a seam ran dead
    level or upright. 4096 / (66 + 2 k) cures it. Geode, sukajan, straw and shan have the old line, but keep the value in 8 bits,
    so nothing wraps there.
  - Balloons looked blocky, and star tips were cut off, because the shape table had too few rows, not too few bits: 16 x 32 points
    of 5 bits beat 16 x 16 points of 8.
  - Two users in one block RAM: the base keeps 24 of 32 bits of filter state and touches them only on a row's last line, so the
    balloons' row lives in the other 8 bits and is painted on the other lines. Whoever writes puts the other's byte back.
  - A look-up that leaps over empty cells must also void what is still on its way: one old address left single stray cells.
  - Dithering an address before a table with hard edges draws a comb on every edge unless each line has the same mean:
    four pixels by two lines, not two by two.
  - The first lines of a field can only show the last field's top row of cells. Switching to the new row at line 8 tore whatever
    moved; letting the second row slide from the old one to the new one cures it (a fix for every program on this base).
  - Coarse cells make scalloped outlines. A softer edge cures that better than finer tables: the balloons' edges are as wide as
    the raster's cells need, and Smooth widens them further.
  - Cb and Cr by turns must be fetched from one address for the pair, or hard edges get green and pink fringes.

How it differs from the stills
  - S10 is labelled Breath. On the page it was Air, the same name as the slider.
  - The reflections are the same room but lie elsewhere: the bend comes from another random tile, and the turn starts elsewhere.
  - Balloon Man has 12 balloons, the page 17, and they are in other places.
  - Creases: the page's knob does almost nothing on tight foil (5 % of the picture at 100 % air). The upper half of the knob is
    stronger here (14 %). At the default it is the page's strength.
  - Foil shifts the rainbow in Holo. On the page the knob did nothing there once the seams were off.
  - One colour in Holo gives one rainbow over all tones; on the page every tone still began at its own hue.
  - Breathing: how round the foil is and how strong the creases are go up and down for the whole picture at once; only the size of
    the balloons runs across it as a wave. On the page everything ran as the wave.
  - Holo's brightest highlights are a little dimmer.
  - The picture sits 20 lines lower (the base). The top 16 lines go over from the last field's first row to this one's.

Sizes
  The same picture at 1080, 720, 576 and 480 lines, progressive and interlaced (.r26_work/view/mylar_sizes.jpg is Balloon Man).
  - Cells are 8 pixels of a 1080-line picture there, 12 at 720 and 16 x 18 at 480, so small detail and thin tones are rounder on
    the smaller pictures; the balloons' outlines at 480 lines still show a slight ripple.
  - SD shows the middle 4:3 of the wide picture.
  - Smooth moves the own balloons sideways a little while it is turned at 720 (15 pixels in all) and SD (11); not at 1080.

Checked in simulation (random blanking and random RAM collisions)
  - Eight looks beside the approved stills (.r26_work/view/mylar_page.jpg): the same pictures.
  - Every control changes the picture (.r26_work/view/mylar_knobs.jpg). Creases and Seams are the quietest.
  - Flicker, still scene with camera noise, light change from field to field (of 1023) / share of pixels over 16 / over 64:
                    room swinging as in the preset     room and breath held
      Init          5.9 /  7.5 % / 2.2 %               4.5 / 5.9 % / 1.5 %
      Slack         6.4 /  9.1 % / 2.3 %               5.5 / 7.9 % / 1.9 %
      Tight         5.4 /  8.3 % / 1.7 %               4.6 / 7.1 % / 1.4 %
      Silver        5.8 /  8.5 % / 1.8 %               4.8 / 7.1 % / 1.4 %
      Hologram      6.6 / 10.2 % / 2.1 %               5.0 / 7.9 % / 1.3 %
      Liquid        4.9 /  6.3 % / 1.7 %               4.2 / 5.1 % / 1.5 %
      Deep Breath   9.2 / 13.0 % / 3.6 %               4.7 / 7.0 % / 1.4 %
      Balloon Man   8.4 / 10.8 % / 3.7 %               (its balloons go up all the time)
    What is left is at the edges of the reflections, which move by a pixel or so with the noise. Without noise, and with the
    room held, the picture stands dead still after 60 fields.
  - Cut from one scene to another: settled after about 50 fields, no trace of the old scene; the automatic levels may stop a
    hair elsewhere than without the cut, which moves the seams by a pixel or two. Power-up: complete after about
    20 fields.
  - P12 from end to end in 120 fields: no jumps. K2 likewise.
  - First and last column and line right.
  - Page, sizes, knobs and film are of the shipped source, and so is the flicker of Init and Slack (unchanged). The other flicker
    rows, the settling, cut, power-up and sweep runs are from just before the last small changes (the own balloons' edge, the
    line's ends, the first 16 lines).
  - 480i, the tightest raster: the balloon painter needs 2,076 of the 2,574 clocks it has for a row of cells.

Only hardware can tell
  - thick HD HDMI bars: the output smoothing is in, but this program is all hard bright edges. Slack and Hologram are the ones to try
  - whether the reflections crawl on a real, noisy camera, Slack and high Creases most of all
  - the camera's colour with this placement does not matter here (Mylar draws its own colours), but a U / V swap at the output would

Build (stock)
  8 of 8. Seed 1 on seven configs; SD Standalone stalled in the router on seed 1 and passed on seed 2 (the stock fallback;
  the core is known to stall in that config on some seeds). No timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         90.47      6,498  27   (seeds 2 and 3: 94.05, 92.82)
  HD HDMI           89.73      6,494  27
  HD Dual           91.17      6,609  28
  HD Standalone     92.40      6,504  27
  SD Analog         96.98      6,646  28
  SD HDMI           90.93      6,524  30
  SD Dual           87.97      6,730  31   (31 of 32 block RAMs, the tightest)
  SD Standalone     88.79      6,654  30   (seed 2)
  HD HDMI HSYNC pin skew -1.44 ns, data -3.13 .. -1.70 (good is above about -1.1). Seed 1 stays: on this core builds at -2.4 and
  -2.6 were clean on hardware. If thin coloured lines ever show, seed 2 reads -1.04 (93.9 MHz) and seed 3 -0.06 (92.4 MHz).
