ETCHWARP (catalogue-combo)

v1.1.0, 2026-12-31 (approved changes of the program review)
- Lines follow the warp. Smooth edges (S11 off) are found on the way in (`p_edge`), stored as a 2-bit strength per pixel in two line banks
  (`lbE0/1`, 2 RAM) and read at the displaced address without the cells (`s_uc4` -> `s_addr_e`), so K3, K4 and P12 move the line drawing too.
  The undisplaced luma ring (1 RAM) is gone. Lines only, K3 0 / 1023 and P12 0 / 1023 draw different contours now.
- Cleaner lines. Luma averaged over 4 px (SD 2), step across over 4 px (SD 2) in the mean of two lines, step down over two lines (1080p, 720p) or
  one (SD, interlaced) from `lbE2` (1024 x 16, one word per pixel pair, 4 RAM); the larger of the two counts. Strength 1 / 2 / 3 at 1 / 1.25 / 1.5
  times the threshold gives 1/4, 1/2 and the whole ink, so lines have soft sides. Grain on a still scene, lines only: 39.4 a frame before, 6.1 now.
  Threshold = 12 + 3/8 K1^2 / 1024 (12 .. 395). K1 0 / 200 / 400 / 600 / 800 / 1023: mean luma of the picture with white lines 691 582 503 476 470 469.
  The default went from 388 to 960, which draws as few lines as before.
- S7 Only has a [1 2 1] on Y, U and V (stages 13 .. 15; the outer pixels are their own neighbours). S7 Over goes round it, so that picture stays sharp.
- S10 works in both modes. White: the lines take the colour out by the ink (they stay at 940). Source: over the picture the line aims at 700 and the colour gets up to
  twice as full; lines only are capped at 700 with twice the source colour.
- No bright line at the left side: the smooth lines are never read in the 12 clamped columns, a block edge needs three pixels of picture before it.
- K6 Rows: the label index counts only until the knob has been at 4 or more once (`s_rows_live`); 0 .. 3 is Square after that.
- Presets: Block Etch, Boiling Grid and Sharp Colour rebuilt from their first values and tuned on two clips (blocks, block sides and outlines are there
  again). K1 moved to the new curve in all of them.
- Same speed in every format (1080p30 is the reference): the scroll `s_oy` counts eighths of a line, 4 / 5 / 8 / 10 a field at 60 / 50 / 30 / 24-25 fields
  a second (`f_ospd`). At 720p, 480i and 720p50 the picture equals the old one with the step of that ratio (d 1.2, 2.9, 1.2: the lines).
- Against 1.0.1 at 1080p30: power-up d = 0.43 (left line gone, the few lines bend). At 720p and SD the scroll stands elsewhere after the same number of fields.
- RAM: `no_rw_check` on the three new RAMs only. lbE2 is written two pixel pairs behind its read; the strength bank being written is never the one picked.
- Latency 16 as before (the two pad stages are used now). Size 5,456 cells (was 3,961), 24 RAM on HD Analog (was 19); Fmax HD Analog 92.28 MHz (seed 1), 92.23 (seed 2).


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 92.28, SD Analog 89.34, HD HDMI 90.59, SD HDMI 90.30, HD Dual 90.53, SD Dual 90.42, HD Standalone 93.25, SD Standalone 95.17; HD HDMI HSYNC -1.54 ns.