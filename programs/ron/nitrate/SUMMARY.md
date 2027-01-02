NITRATE (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K4 Print has 8 named settings (Eastman, Nitrate, Faded Pink, Day For Night, Cyan Fire, Technicolor, Sulphur, Ash) instead of numbers; it starts on Eastman as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-23. Concept round 26, approved by Ron. The controls and the eight presets are the page's.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 8; 0.1.0 had seed 1. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.0 did). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         96.08      6,431  27
  HD HDMI           91.93      6,435  27
  HD Dual           89.53      6,556  28
  HD Standalone     93.19      6,370  27
  SD Analog         94.23      6,596  28
  SD HDMI           83.40      6,480  30
  SD Dual           84.85      6,678  31
  SD Standalone     88.68      6,526  30
  HD HDMI HSYNC pin skew +0.34 ns (good is above about -1.1).

What it does
  The picture as a strip of film that has caught fire in the projector. It browns, blisters and burns through behind a thin line of
  fire, and in the holes there is nothing but the bare lamp. The dark parts of the picture go first (or the light parts, or neither);
  a slow cloud decides the rest. The film between the holes is the live picture in the colours of an old print, with grain, scratches
  and specks. No frame memory: a map of 80 x 45 cells, one field old, says how bright each place is. What moves by itself is the
  creep of the burn (K2) and the wear (S10).

Controls
  K1 Blisters     fine foam and a narrow brown seam .. large bubbles far ahead of the fire (default 45 %)
  K2 Creep        the burn crawls up above the middle, down below it, faster further out; 50 % stands still (default 62 %)
  K3 Burns First  0 % the dark parts, 100 % the light parts; in the middle the picture has no say (default 12 %)
  K4 Print        1 Eastman, 2 Nitrate, 3 Faded Pink, 4 Day for Night, 5 Cyan Fire, 6 Technicolor, 7 Sulphur, 8 Ash (default 1)
  K5 Smooth       whether the burn follows small details or only large shapes (default 26 %)
  K6 Camera       camera strength (default 100 %). At 0 a countdown leader: figures 8 to 2, a hand that sweeps round, rings, cross
  S7 Lamp         Lit / Out: with Out the holes are black and the fire glows into them
  S8 Film Edge    Hidden / Shown: the edges of the strip with their sprocket holes
  S9 Movement     Harmless / Ignites: what moves burns, and heals in about three seconds
  S10 Print Wear  Clean / Worn (default Worn): grain, scratches, specks, flicker, a strip that jumps
  S11 Source      Video / Osc
  P12 Burn        0 % clean film .. 50 % (default) .. 100 % a few last scraps in the light (headline)
  Presets: Init, First Bubble, Last Scraps, Moth, Highlights, Blue Fire, Touchpaper, Leader (Camera 0 %).

Engine (one latency in every mode: processing_delay_clks 24)
  Built on the round 26 base without the picture's slopes (.r26_work/base/r26lite): timing, input, Osc, the map with its smoothing and
  automatic levels, output with [1 2 1] on Y, U and V and white at 767.
  heat      one number a pixel: cloud and picture in shares set by K3, plus what has moved, plus the push of the blisters, minus a level
            set by P12. The map of the picture is read straight between its points, so the edge of a hole is smooth at every size.
  cloud     one tile of 32 x 32 numbers, read three times (64, 16 and 4 pixels a point) with a warp from the same tile
  blisters  one tile of 32 x 32 (height, and the lamp's spot on it), read in two sizes. Both tiles are worked out once a group of
            4 or 8 pixels by a unit with its own clock enable; it starts 57 clocks before the line.
  one table heat in 256 steps -> light and colour of what is left (lamp, fire, black, brown, the strip), share of blister, share of film.
            So browning, blisters, soot, the line of fire and its glow cost no logic at all. Two more: the print, and a blister's colours.
  movement  a slow copy of the map on 40 x 23 points; what differs heats up at once and cools over about 2.6 s
  leader    8 x 12 points of 3 bits a figure, in 256 bytes the map does not need; the hand is one sum a pixel; rings from the distance
  wear      24 times a second, like film: specks, flicker (a random number, eased) and the strip's jump
  processor 1,023 of 1,024 words. It keeps redrawing the three tables from key points, a round in about 1,100 lines (one field at 1080p,
            four at 480i), so a turned knob shows at once. Every line it also puts out the hand, the
            figure's row, the strip's holes and the scratches. The shared assembler (cpu25.py) can not do 1,024 words or this program's
            many outputs: .nitrate_work/nasm.py is a copy that can. mkmicro.py puts the program together, mktabs.py makes the power-up tables.
  Leader, strip and wear together cost about 550 cells.

Learned here
  - One table over "heat" replaces a whole shader of thresholds, and a small processor can redraw it all the time.
  - Drawing a table with long straight lines: a rounding error in the step adds up. Work the step out at double rate and add it once.
  - A share of few bits (K3's weight) makes the picture jump in steps when it is turned. Put what the share leaves out into the level,
    and one field late where the thing it weighs is a field late.
  - Taking the top bits of "x = x * 1.09 + c" gives a regular pattern, not a random one (scratches looked like a dashed line).
  - Scratches as an endless strip of pieces that is never reset: if a whole number of pieces is 36 pixels short of a picture, they run
    up by 36 pixels a field with no extra arithmetic.
  - Flicker that is multiplied on in steps of brightness leaves a faint contour in smooth greys: put noise on the step's border.

How it differs from the stills on the page
  - The picture's own colour is kept in eighths (7/8, 0, 1/2, 1/2, 5/8, 9/8, 5/8, 0 for prints 1 to 8); greens come out a touch stronger.
  - Highlights browns a little less far around the holes.
  - The figures of the leader are drawn from 8 x 12 points: finer than the plan, but slanted strokes are not quite even.
  - Scratches: pieces of 348 pixels, all three at the same speed. The flicker is smaller than the page's.
  - P12: the last 6 % at the bottom go faster, so that 0 % is clean film whatever K3 says (on the page a small burn could stay).
  - Touchpaper burns whole after power-up or a cut and is as on the page after about 3 s: every start is a "cut".
  - The first and last pixel of a line are about a quarter darker (the output smoothing of the base).

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle; the strip sits at the edges you can see there.

Checked in simulation (the real circuit, random codes in blanking)
  - all eight presets beside the approved stills, same clip and moment; every knob at 0 / 50 / 100 % and every switch; the street clip in
    motion, eight moments; Init and Leader at 1080p, 720p, 1080i, 480i, 576i and 480p; a line start that wanders by a clock
  - camera noise on a still scene, light that changes from field to field (mean of 1023 / % of the picture over 16 / over 64):
      S10 Clean  Init 6.0 / 4.6 / 0.14   First Bubble 5.9 / 3.9 / 0.06   Last Scraps 5.1 / 4.4 / 0.40   Moth 6.0 / 5.9 / 0.37
                 Highlights 5.7 / 4.1 / 0.20   Blue Fire 4.9 / 3.0 / 0.28   Touchpaper 5.7 / 3.2 / 0.00
      S10 Worn   Init 11.7 / 26 / 0.30   First Bubble 11.8 / 26 / 0.23   Moth 11.1 / 25 / 0.50: nearly all of it grain, new on every field
    The outline of the burn (Clean, K2 at 50 %, 720p) moves by 0.11 pixel, the median of 209 places; by about 2 at the most restless 5 %.
  - the same input in every field (Clean, K2 at 50 %): the burn stands still; only a fine dither changes, 2 of 1023 on average and 99.9 % of
    the picture by 17 or less
  - flicker on a flat grey: the film's light 1.6 % (standard deviation; 6.8 % from end to end), the lamp's 0.6 % (2.5 %). The page: 2.7 % and 2.3 %
  - P12 at 0 % with K3 in the middle: clean film. Super-white and super-black noise in full colour: no sum wraps
  - turned slowly from end to end over 200 fields on a still scene, no jumps: P12, K1, K3, K5, K6; K2 at 50 %: nothing creeps
  - power-up, a cut to another scene with Ignites (alight at once, healed after 2.8 s), change from Video to Osc
  - the processor at the real line lengths of seven rasters: nothing late; its tables against floating point: light within 2.5 of 255, colour 0.2
  The sweeps, power-up, cut and the five other Clean figures are from just before the last change, which touched only flicker, scratches and
  specks.

Only hardware can tell
  - the camera's colours with this HD HDMI placement. Red and blue have changed places on other programs after a rebuild; the cure is
    another seed.
  - thick HD HDMI bars: the holes are bright beside dark film. The output smoothing is in and white is at 767.
  - whether grain, scratches and flicker are pleasant on a big screen, and the creep's speed

Build (stock)
  8 of 8, seed 1 on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         95.81      6,440  27
  HD HDMI           93.98      6,457  27
  HD Dual           93.74      6,567  28
  HD Standalone     88.54      6,371  27
  SD Analog         96.85      6,599  28
  SD HDMI           92.85      6,480  30
  SD Dual           96.85      6,672  31
  SD Standalone     91.60      6,504  30
  HD Analog on other seeds: 83.79 (2), 86.40 (3).
  HD HDMI HSYNC pin skew +0.36 ns (good is above about -1.1).
  Block RAM is full: SD Dual has one left, and the processor has one word left. About 550 logic cells are free under the gate of 7,000.
