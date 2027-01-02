TINTYPE (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Tint has 6 named settings (Silver, Sepia, Selenium, Cyanotype, Hand Tinted, Colour) instead of numbers; it starts on Silver as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-18. Concept round 18 ("Tintype"), approved on the round-18 page 12-18.

What it does
  A long-exposure plate. The camera's picture is exposed onto a slow plate, the way a wet plate needed many
  seconds: whatever holds still comes out sharp, and whatever moves dissolves into a soft ghost or vanishes.
  The plate is toned (silver, sepia, selenium, cyanotype), has dark corners, a ragged dark edge with cut
  corners, dust and grain, and each fresh plate has its own dust. Needs a camera on a stand: a hand-held
  camera fogs the whole plate.

Controls
  K1 Fog: how much change it takes to turn a place into ghost. Bottom half of the knob = the threshold
  (66 codes of 255 down to 3); top half = fog laid over everything, still or not (0 .. all plate). Default 45 %.
  K2 Plate: the dress (dark corners, ragged edge, dust, grain), none at 0.
  K3 Blue: how blue-sensitive the plate is (0 = plain luma; up = blue sky white, skin and red dark).
  K4 Develop: darker / lighter print, -100 .. +100 %, unchanged at the middle.
  K5 Tint, 6 steps: silver, sepia, selenium, cyanotype, hand tinted (sepia plus half the camera's colour),
  colour (the camera's own colour).
  K6 Camera (camera strength: contrast about mid grey, 100 % = unchanged).
  S7 Fresh Plate (either flip wipes the plate; the picture develops again from black)
  S8 Record Average / Brightest (Brightest keeps the brightest thing seen: light trails; it fades at the
  Exposure's pace)
  S9 Sharp Still / Moving (Moving turns it over: still places are the soft plate, moving things are sharp)
  S10 Print Positive / Negative
  S11 Source Video / Osc (Osc: still bands and colour ramps, a bright bar that never stops, a dark block that
  jumps every 4 s)
  P12 Exposure: the plate's time constant, 4 fields at 0, about 2.5 s at the default 55 %, about 57 s at 100 %
  (quarter-octave steps, 40 of them; the same seconds at every timing).
  Presets: Init, Snapshot, One Minute, Light Trails, Sepia Parlour, Cyanotype, Ghosts, All Plate.

  Differences from the concept page
    The plate is 120 x 68 cells at 1080 lines, 80 x 45 at 720p and 90 x 60 (72 at 576) at SD, not 128 x 72.
    The fog map is one value per two cells along a row.
    K1's top half (fog everywhere) is new; K3 is Blue 0 .. 100 %; K4 Develop, S9 Sharp and S10 Print are new;
    there are six tints (selenium and hand tinted added).
    Brightest fades at the Exposure's pace instead of holding for ever.
    At load the plate develops from black in about half a second; after a Fresh Plate it develops at the
    Exposure's pace, the darks sharp first.
    Moving Blue or Camera, or flipping Source, re-exposes the plate quickly (16 fields at the shortest
    exposure) so a control change does not leave a long ghost of the old setting.

Engine (processing_delay_clks 16; no frame buffer)
  The plate is a coarse 8-bit picture of the scene's tone, one cell per 16 x 16 pixels (8 x 8 at SD), in
  16 block RAMs. Still places are drawn from the LIVE camera, so they are pixel sharp; only what the plate and
  the live picture disagree about is drawn from the plate. So the coarse plate is never seen as blocks: it is
  only ever the ghost.
  Gather, every line: the tone is summed per cell, added into a per-column sum, and on a cell row's last line
  the row's averages are stored (the last two finished rows are kept, by row parity).
  Expose, one cell a clock in horizontal blanking, 24 cells a line: d = new - plate, times the rate
  2^-(2 + n / 4) (a mantissa of 32 / 27 / 23 / 19 as three gated operands, then a shift), plus 16 random bits,
  then >> 16. The random bits are what let an 8-bit plate follow a rate of 1 / 3,444 a field: a difference of
  one code moves the plate one code with the right probability instead of never.
  Fog, with the plate: 0 where |d| is under the threshold, else 1 + (|d| - threshold) / 2, at least the
  everywhere-floor; it rises at most 4 a field and falls 1 a field, so a ghost fades out instead of popping.
  A row is exposed only after the display has read it for the last time in the field (the display's row
  counter is two rows past it); rows still waiting at the field's end are done in vertical blanking, and only
  then does the next field's drawing start. Each field is therefore drawn from one state of the plate, one
  field behind. (Exposing a row while the display still blended from it left a comb of bright lines in every
  changing area; found in the Osc sim.)
  Read back: for each cell column two reads (this row, the next) on the one shared read port, blended down
  the cell by the line's place in it, then ramped across the cell per pixel, for plate and fog alike.
  Pixel: v = live + (plate - live) x fog; Develop, Negative, dust and dress; luma = 64 + v x 11 / 16
  (white 765); chroma from a 256-entry tint ROM (four tints x 64 tones), plus the camera's colour x (1 - fog)
  for the two colour tints. U / V swapped at the input latch and again at the output.
  Dress: dark corners from (dx / 4)^2 + (dy / 4)^2 in 1080-line units (dx^2 stepped along the line, dy^2 by a
  serial add-and-shift between lines: no x times x, which routes as the self-add that stalls router1); the
  edge is the distance to the nearest side, or to a cut across the corner, against a width that wanders
  (two triangle waves and noise). Dust is a per-line random sequence put through (r xor c) + rotate(r), so a
  speck is one pixel (raw shift-register bits pass the same test again 3 pixels on a quarter of the time,
  which drew dashes). The line seed starts from a plate seed that changes at every wipe.

Sims (GHDL, .combo12_work/sim/tintype_*; the tester captures ONE frame, so a slow engine needs warm-up frames)
  e0  NTSC, fields 9-10 after a wipe: the plate developing, soft, toned, ragged edge and dust.
  a1  NTSC, fields 33-34, final code: the sharp live picture in silver, dress on top, both fields alike.
  osc3  NTSC, Osc source, final code: the still bands sharp, the moving bar only a soft ghost, no comb lines,
  dust as single pixels, clean left edge.
  h0  720p (16-pixel cells), field 11: correct, no cell blocks.
  No sim at 1080 lines (about 20 min a field); the 1080 path differs from 720p only in counts.

Block RAM 23 (HD Analog): plate 16, fog 4, column sums 1, row averages 1, tint ROM 1.
  No read-during-write emulation on any memory; no doubled-input adders in the program (dupin: none).

Build (stock LZX, router1, [firmware] seed = 5, no fallback, no stalls)
  HD Analog 86.69 MHz 5383 LC 23 | HD HDMI 81.89 5388 23 | HD Dual 97.94 5508 24 | HD Standalone 92.16 5319 23
  SD Analog 94.01 5530 24 | SD HDMI 98.79 5385 26 | SD Dual 97.14 5601 27 | SD Standalone 95.39 5457 26
  Seed 1 also passed all eight (89.6 .. 96.4 MHz) but its HD HDMI pin skew read HSYNC -0.43 ns. One route
  each: seed 2 -0.11, 3 -0.57, 4 -0.47, 5 +0.80 (data -2.28 .. -0.58), 6 -1.13, 7 -0.10, 8 +0.22, 9 -0.34.
  Seed 5 taken.
  The first design missed on HD Standalone (63.2 MHz, the Osc pattern's sums in one stage) and stalled the
  router on SD HDMI (the squares as x times x); both fixed in the source, not by seeds.

To look at on hardware
  How the ghost reads on a live camera: a still room with people walking through is the scene it is made for.
  A camera's auto-exposure or auto-white-balance changing the whole picture fogs the whole plate for a moment;
  lower Fog (or fix the camera's exposure).
  At long exposures the fog shimmers slightly (the random rounding); Plate's grain covers most of it.
  The plate is one field behind the live picture; at the shortest exposure a fast edge shows a one-field echo.
  Other rasters: at 720p a plate cell is 16 pixels of a 720-line screen, so the ghost is 1.5 x coarser
  relative to the screen than at 1080 lines. SD matches 1080 lines relative to the screen height (4:3, so 90
  cells across instead of 120). Dress, tone and timing are the same everywhere.
