CARVE (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Paint has 8 named settings (Natural, Vivid, Mono, Sepia, Ice, Rose, Negative, X-Ray) instead of numbers; it starts on Natural as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-17, not flashed. Concept round 14: "Carve" was in the left-out pile of the round-14 page
(no fit rating or control list there); Ron asked for it in chat on 12-17 with the approved set.

What it does
  The screen gives its width to whatever has detail. Every line is stretched where the picture is busy and
  squeezed where it is plain, so faces swell and bare wall folds into pleats: a funhouse mirror whose shape is
  the picture's own. The warp is across the screen only; nothing moves up or down.

Controls
  K1 Reach (how far a busy area spreads its claim along the line: cell by cell .. broad swells)
  K2 Floor (detail below this share of the line's average claims nothing; default 37 %)
  K3 Lag (how slowly the shape follows the picture: at once .. a slow melt)
  K4 Swell (a slanted bulge that travels across the screen; 0 = none, the default)
  K5 Paint 8 steps (natural, vivid, mono, sepia, ice, rose, negative, x-ray)  K6 Video (camera strength)
  S7 Give Detail / Plain (Plain turns it round: the empty parts widen and the busy parts are squeezed)
  S8 Folds Off / On (squeezed parts are shaded darker, stretched parts a little lighter)
  S9 Rules Off / On (a grid carried with the picture: 30 squares across at 16:9, bent by the warp)
  S10 Map Live / Frozen (Frozen keeps the shape and lets the picture move through it)  S11 Video / Osc
  P12 Carve: how much width the detail takes. 0 = the plain picture; 75 % (default) is the concept sketch;
  100 % is a third stronger.

Engine (processing_delay_clks 20; the picture is one line down; own avid, parity-locked)
  Map: last field's detail in 80 x 24 cells (24 px x 45 lines at 1080p). Detail = |sum of 2 pixels - sum of
  the 2 pixels four on|, summed along the cell and down a column-sum memory, eased into the stored map by
  Lag (a step of 16 .. 1 sixteenths a field with random rounding). Frozen stops the writes.
  Tables: for each map row a sequencer makes 80 rates (source pixels per screen pixel), about 4,600 clocks a
  row, each row two rows ahead of the lines that use it (the first two in the vertical blanking):
    pass 1  the row smoothed against the rows above and below [1 2 1], then a one-pole filter left to right
    pass 2  the same filter right to left; the row's sum -> its mean
    pass 3  D = mean + Carve x clip(e - Floor x mean, 0, 4 x mean) + the swell (or the clip turned round)
    pass 4  rate = mean(D) / D by a 15-step divider, held between 1/16 and 0.44 of a cell a pixel
  so a line always spans the whole picture: what one part gains the others give up.
  Warp: two running source positions, one for the even map row and one for the odd, each stepping by its
  cell's rate and taking the next cell's rate when the cell is used up (rates are read two cells ahead).
  The pixel's source is the two positions mixed by the line's place between the rows, so the shape changes
  smoothly down the screen.
  Store: the line before, in two banks. Luma as even and odd pixels in separate memories, so the two
  neighbours of any position are read together; chroma at quarter width the same way; a 4-bit blend.
  Output: Folds gain from the two rates, eased along the line; Rules where the source position passes a
  thirtieth of the width, and every 64 lines of a 1080-line screen; Paint; [1 2 1] on Y, U and V.

Sim (GHDL 720p, a Tears of Steel frame, Lag 0 so the map is whole after one field)
  .combo12_work/sim/carve_a0 (defaults): matches the concept sketch .ideas_work/out/n_carve_a.png: the three
  faces and the patterned jacket are wider, the bare wall at the right is squeezed into wavy pleats.
  carve_a1 (Folds and Rules on, after the stepper change below): the same warp, the wall darker, a grid bent
  with the picture.

Block RAM 20 (HD Analog): line store luma 8, chroma 4, the map 4, column sums 1, the sequencer's row 1, the
  two rate tables 2.

Build (stock LZX, router1, builder seed 1, no [firmware] seed)
  HD Analog 92.02 MHz 5663 LC 20 | HD HDMI 89.31 5664 20 | HD Dual 89.53 5771 21 | HD Standalone 79.72 5571 20
  SD Analog 85.78 5819 21 | SD HDMI 81.94 5690 23 | SD Dual 81.42 5901 24 | SD Standalone 84.88 5720 23
  HD HDMI pin skew at seed 1 (one route, no sweep): HSYNC +0.02 ns, data -3.15 .. -1.15.
  The first full build missed HD HDMI: 69.43 MHz on seed 1 (seeds 2-4: 78.6 / 74.3 / 81.7; HD Analog 85.0).
  The path was the position stepper: (left in cell - rate), a test for <= 0, then + cell width, with the
  test also enabling 70 registers. Now the two sums are made side by side (cell width - rate is kept ready),
  the test only picks between them, and the next cell's rate takes over a clock later (cells are at least
  two clocks long, and the late switch cancels out along the line). HD HDMI 89.31.
  Before that, the sequencer's clip step (subtract, clip, turn round, in one state) limited HD Analog to
  77.9 MHz: split over two states.
  dupin: no doubled inputs. emulate_transparency 0.

Open
  Not flashed. Things to watch on hardware: the shape is one field behind the picture; on a noisy camera the
  plain parts carry a floor of noise detail (Floor is the lever, Lag steadies it); a row with nothing in it
  is carved by whatever little it has, because each row is measured against its own mean.
  The picture is one line lower than the input. The last 3 source pixels at the right are never shown.
  Other rasters: the map is 80 x 24 cells and the rules a share of the screen on every format, so the same
  picture. SD (cells of 9 pixels): the top rate is 3.9 pixels a pixel, so with Swell up or Give = Plain a
  line can fall a few per cent short and the right edge of the picture is cut; 1080i: the last 12 field lines
  use the bottom row's table.
