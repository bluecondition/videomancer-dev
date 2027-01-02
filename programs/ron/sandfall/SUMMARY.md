SANDFALL (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Palette has 8 named settings (Sand, Snow, Desert, Neon, Mono, Ember, Moss, Orchid) instead of numbers; it starts on Sand as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-18. Concept round 17 ("sandfall": sand piling on the picture). Ron approved it on 12-18
("build what's approved for 17", with Rainpane).

What it does
  Coloured sand pours down the screen and piles up on everything bright in the picture. The screen is a grid of
  cells (240 x 135 at 1080 lines), each empty or a grain in one of three colours. Once a field every grain tries
  to fall, else to slide to a free diagonal, else it rests. A cell is solid where the live picture is past the
  level, read fresh every field, so the pile on a hand falls when the hand moves; a grain that finds itself
  inside a solid is removed. The sand's colour changes every 1.5 s, so piles are banded. The picture is drawn
  under the sand at full resolution as a dark ground and three flat tones of card with a little of its chroma.

Controls
  K1 Flow (the spout: one column .. a sheet a quarter of the screen wide)  K2 Drizzle (grains everywhere along
  the top: none .. one cell in four a field; default 10 %)  K3 Level (how much of the picture holds sand: 92 % of
  the cells at 0, 30 % at the default, 5 % at the top)  K4 Melt (resting sand lasts about a second at 0, a minute
  or more near the top, for ever in the top sixteenth: the default)  K5 Palette 8 steps (sand, snow at night,
  desert, neon on black, mono, ember, moss, orchid)  K6 Camera (100 % = the Level share; lower, a thing must be
  further past the level to hold sand; 0 = nothing holds it)
  S7 Rests on Bright / Dark  S8 Grain Slides / Sticks  S9 Floor Open / Closed  S11 Video / Osc
  P12 Spout (where along the top the spout pours).  No S10.

Engine (processing_delay_clks 20, measured 20 / 20; own avid, parity-locked, 3 or 4 clocks after the source's)
  Grid: 32768 x 2 bits, row x columns + column; rows past the last field's row count read as empty.
  Solid: cell mean = a power-of-two window of the cell summed along the line, then down a column-sum memory; on
  the cell row's last line the mean is compared with the threshold and the solid bit goes into the top of the
  same column-sum word, which so holds the solid bits of the last three rows. No solid memory of its own.
  Level: not a brightness but a share. Three counts a field (cells past the level, 1 code back, 8 codes back)
  against Level's share: too many past it -> the level moves away by 1 .. 16 codes; too few even 8 back -> 8
  back; too few 1 back -> 1 back; else it holds. It settles in 8 .. 10 fields from power-up and then does not
  move on a still picture. A solid is 6 codes of 255 or more past the level (Camera widens the 6), so a flat
  area that sits at the level is not half solid by camera noise.
  Rule, top row first, one row a cell row of raster: a grain in a solid cell or picked by Melt is removed; it
  moves down if the cell below is not solid, not claimed and empty; else (Slides, and what is below is a solid
  or a grain that stays) to a diagonal whose target is not solid, not claimed and empty and whose side cell is
  empty, random side first, the other side if the first fails; else it stays. Arrivals do not move again that
  field. At 30 / 25 / 24 frames a second a grain with two empty cells below falls two cells, may move into a
  cell whose grain falls in the same field, and the chances of Melt and Drizzle are doubled, so sand per second
  and fall speed match the 60-field timings.
  With the raster: one tick a cell, issued one cell ahead of the pixel (column 0 at the end of the line
  before). A tick reads the line memory's word for its column: five grid rows (the row above, the line's row,
  the row below for the display; down to three rows above for the rule). On a cell row's last line every tick
  also reads the grid two rows below, writes the word back moved down a row, and the rule decides the cell
  three rows above from a three-column window: the newest row whose solid bits are complete. Arrivals and
  claims for the next row go through a 256-word memory written two columns behind. The last three rows, the
  level, the next field's numbers and the line memory's first two words are done in vertical blanking (five
  scans, a tick every 4 clocks: 4,900 clocks at 1080 lines, 3,700 at SD), then the tick for the first line.
  Nothing is drawn or decided before the first vertical blanking; the rule starts a field later.
  Random numbers: a 31-bit LFSR, 24 steps a scan tick; bits for Melt, Drizzle, the side and the spout.
  Display: luma boxed over 4 pixels (2 at SD) against three thresholds (the solid threshold and a third and two
  thirds of the way to white, or to black for Dark) -> ground (dark, a quarter of the luma) or one of three
  card tones with the picture's chroma x 2 about the card's. Sand: the four nearest cells' occupancy and two
  3-bit weights into a 1024 x 4 edge table (a smooth step at half cover), colour = the nearest occupied cell's,
  2-bit texture from a 16-bit LFSR seeded per texture row (2 pixels at 1080 / 720, 1 at SD), sand Y capped at
  760; picture + (sand - picture) x cover / 16; [1 2 1] on Y, U and V; blanked outside the avid.

Model and sims (.sandfall_work: model.py whole-number model, cmp.py, sim.sh; GHDL at full raster, decimation 1)
  Final RTL, differing pixels against the model, all three channels:
    NTSC 720 x 480, 42 fields (1,038 grains shown)                         0
    576i 720 x 576, 14 fields, Sticks, Camera 68 %, desert                 0
    720p60, 6 fields, Dark, Floor Closed, Melt on, neon, Camera 78 %       0
    1080i60, 8 fields                                                      0
    1080p30, 6 fields (two-cell falls)                                     0
    1080p29.97, 5 fields, Osc, Floor Closed, Melt on                       0
  The same engine before the 6-code margin went in: NTSC 6 / 22 / 42 fields, 480p 4 fields, 720p 6 and 9
  fields, 1080i 8 fields, 1080p30 6 fields, all 0. The Osc run first showed 809 differing pixels in columns
  0 .. 4: the Osc source's first pixel of a line still has the line counter of the line before (as in Blocks);
  the model was given that, the RTL was not changed.
  The tester captures one frame a run, so each field count is its own run.

Steadiness (model, 1080p30, three Tears of Steel scenes, fresh noise every field, sigma 0.012; 14 s)
  Cells holding a grain at 3 s / 10 s / 14 s: 11 / 22 / 25 %, 6 / 15 / 18 %, 11 / 21 / 24 %; the level is steady
  from field 9 on (107, 140, 78); solid share 25 .. 26 % of the cells at the default Level.
  Pixels changing more than 6 % between two successive fields: 4.2 / 3.9 / 5.1 % of the screen, of which 3.7 /
  3.2 / 4.6 at moving sand and 0.5 / 0.7 / 0.5 everywhere else. At three times the noise: 6.9 % (4.8 + 2.1).
  A flat wall sitting at the level (wall + lamp + doorway): before the margin 5.8 % of the screen outside the
  sand changed every field (15.8 % at three times the noise, and the sand over the wall was eaten: cover 0.9 %);
  with the margin 0.09 % (0.98 %), cover 11 %. The wall then holds no sand at all: only the lamp does (5 % of
  the cells against the 30 % asked for), because the level cannot split a flat area.

Block RAM 22 (HD Analog): the grid 16, the line memory 1, arrivals 1, column sums + solid bits 1, the edge
  table 1, the colour table 2. SD Dual is at 26 of 32.

Build (stock LZX, router1, builder seed 1, no [firmware] seed, no fallback seed used)
  HD Analog 98.96 MHz 5020 LC 22 | HD HDMI 100.42 5019 22 | HD Dual 100.49 5111 23 | HD Standalone 91.22 4915 22
  SD Analog 102.44 5146 23 | SD HDMI 97.41 5056 25 | SD Dual 99.24 5236 26 | SD Standalone 90.42 5048 25
  Each config routed in 44 .. 56 s. Standalone synthesis before the first build: 2,471 LUT, 2,160 FF,
  1,117 carry, 22 block RAM, no transparency emulation, no duplicate-input carry.
  HD HDMI pin skew at the builder's seed (one route, no sweep): HSYNC +1.44 ns, data -1.68 .. +0.13.

Different from the page
  The grid is 240 x 135 only at 1080 lines: 213 x 120 at 720p (6-pixel cells), 180 x 120 at 480 lines and
  180 x 144 at 576 (4 pixels x 2 field lines). The page said 240 x 135 at every timing.
  Level is a share of the picture kept by a slow servo, not a fixed brightness, so a dark scene and a bright
  one hold the same amount of sand. Camera is how far past the level a thing must be.
  The picture is not held: a cell whose brightness sits within camera noise of the threshold is solid in some
  fields and not in others, and sand there is removed. The 6-code margin covers flat areas; edges of bright
  things still do it.
  At 30 / 25 / 24 frames a second the rule is not the page's one-cell rule (two-cell falls, following a grain
  that falls, doubled chances). With the one-cell rule the fall took 4.5 s and the piles stood as towers.
  Run-off down a pile's side thins to every other cell (a dotted stream): a grain moves only into a cell that
  was empty before the field.
  The spout's chance tops out at 75 % a cell a field; Flow mostly widens it.
  22 block RAM against the 18 sketched; 5,020 LC with the core (2,471 LUT and 2,160 FF of program in the
  standalone synthesis) against "about 3,000".

Other rasters
  1080i: the same 240 x 135 grid (8 pixels x 4 field lines), one cell a field. 720p: 213 x 120 cells, a grain an
  eighth larger against the screen; the last 2 pixels of a line show the last column. SD: 180 x 120 (144)
  cells, a grain a third wider and an eighth taller against the screen, texture and soft edges 1 pixel. A grain crosses the
  screen in 2.25 s at 1080 lines (30 and 60), 2.0 s at 720p60 and 480 lines, 2.4 s at 720p50, 2.7 / 2.8 s at
  1080p25 / 24, 2.9 s at 576 lines. The colour changes every 1.5 s (1.44 s on 50 / 25).
  A field with lines past the last whole cell row (NTSC's 243) shows the picture but no sand in that strip.

Open
  On hardware, look for: sand resting on bright things and falling when they move; the level finding its share of a
  dim and of a bright scene within about ten fields; a plain wall (does it flicker between ground and
  card, does sand vanish over it: Camera a little under 100 % or another Level is the cure); the falling
  drizzle at HD HDMI (many small bright moving grains are the kind of picture that has made thick bars: the
  output has [1 2 1] on Y, U and V and sand luma stops at 760; a wider chroma filter is the next lever); the
  card's colour on HD HDMI (the picture is carried 16 registers deep); hue of the three sand colours.
  Known limits: sand does not pile on anything that is not a whole cell; a scene cut takes about 10 fields to
  find its level; the first three fields after loading show no sand; the Osc source's first pixel of a line is
  one line late (5 columns, a code or two).
