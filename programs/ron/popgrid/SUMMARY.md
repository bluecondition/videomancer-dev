POPGRID (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Inks has 8 named settings (Page, Neon, Pastel, One Ink, Clash, One Hue, Hot Cold, Negative) instead of numbers; it starts on Page as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-13, not flashed. Concept round 12 (tile x posterization x tritone), approved on the page
(rated Tight for the store and its blended readback).

What it does
  Store: a small copy of the picture, 128 cells across (120 at SD) by 96 .. 120 down, 4 bits of tone, in two
  block-RAM banks by row parity (8192 x 4 each). Cells are 15 x 9 pixels at 1080p, 15 x 5 at 1080i, 10 x 6 at
  720p, 6 x 2 / 3 / 4 / 5 at 480i / 576i / 480p / 576p. A cell's tone is the average of a power-of-two part of
  it (8 or 4 pixels on 8, 4 or 2 lines), summed along the line and down a column-sum RAM (read, re-register,
  add, write). Before it is stored the tone is stretched over the field's own range: t = 107 + (cell - centre)
  x gain, gain = Video x 10 / range, range = brightest - darkest cell of the last field (eased a quarter a
  field, at least 40), centre = 0.42 of the way up the range. A finished row waits in a row buffer and is
  copied into the store in horizontal blanking, from the middle of the row outwards-and-round, so the output
  (still reading the row ends for a few clocks) never reads an address being written.
  Tiles: each output pixel has a phase inside its tile, cells x 4096, stepped n / cell width a pixel, and each
  line a row phase stepped n / cell height; running off the copy starts the next tile. Both banks are read at
  the pixel's column: the two rows either side, blended by the row fraction (4 bits). Along the line the
  blend is between this column's value and the one before it (kept when the column steps), by the column
  fraction: the picture sits one cell to the right, and no second read is needed. Mirrored tiles read the row
  backwards.
  Inks: tone + the tile's pull (C_TH x Uneven) + Cut, cut at 120 (two tones), 80 / 160 (three), 60 / 120 / 180
  (four). Colourway = (3 x tile row + tile column + march) mod 8; C_ROM holds 8 sets x 8 colourways x 4
  colours. The chroma is turned by the Run angle (four small products split in two stages). Frame: 5 pixels /
  lines each side of a tile edge at 1080p (3 / 1 .. 3 elsewhere), black or white.

Controls
  K1 Grid 1 .. 4 (default 3 x 3)  K2 Tones 2 .. 4 (default 3)  K3 Cut +-128 on the tone  K4 Uneven: pull of up
  to +-60 of 240  K5 Inks 1 .. 8 (the page's inks, neon on black, pastel, black + one ink on cream, clash, one
  hue each, hot / cold, negative)  K6 Video: the tone gain, 0 = every print one flat colour
  S7 Flip Mirrored / Same  S8 Hold Live / Frozen (store, range and gain stop; inks keep running)
  S9 Frame Black / White  S10 Cells Smooth / Blocks (no blend)  S11 Video / Osc
  P12 Run (0 %), glides: below 16 the wall is still and the inks are as printed; above, a march of up to 7.5
  steps a second and a turn of up to half a round a second.

Engine (processing_delay_clks 24; own avid, parity-locked, 4 clocks after the source's)
  Input: latch, Osc, luma 0 .. 255, gather, stretch (one multiply a cell, split in two), row buffer, copy.
  Output c8-c24: tile phase, store addresses, two bank reads, re-register, blend down, blend along, pull +
  Cut, tone cut, ink table, frame, turn, [1 2 1] on Y, U, V, gate. Per line (end of the output line): row
  phase, row addresses, row fraction, frame flag, colourway base. Sequencer per field: knobs (hold +-3),
  march and turn, range, one 14-step divide for the gain, steps and frame widths for the grid, sine and cosine.

Known
  The top tiles show the last field and the bottom tiles this one. In a 3 x 3 or 4 x 4 wall the middle tile
  rows change over part-way down (one field apart): a small step on fast movement.

Sim (GHDL 720p, Tears of Steel frame, .combo12_work/sim/popgrid_def.png; popgrid_def_hw.jpg is the same frame
  with U and V exchanged, the colours the hardware shows): a 3 x 3 wall, alternate tiles mirrored, three flat
  tones with smooth outlines, each tile in its own inks (navy / pink / yellow top left, black / turquoise /
  orange beside it, as on the concept page), each pulled a little lighter or darker, black frames. A plaid
  shirt comes out as fine vertical streaks (the store averages part of each cell).

Timing
  The first build missed HD (HD Analog 67.4 MHz): the hue turn's last stage negated two products, subtracted,
  added 512 and clamped in one clock. Fix: the signs of sine and cosine choose u or -u before the products, the
  last stage is one add, and +512 is the top bit turned over. HD Analog then 89.3 MHz in a one-route profile.

Block RAM 20 (HD Analog): the store 16, column sums 1, row buffer 1, ink table 2.

Build (stock LZX, router1, builder seed 1, no [firmware] seed; no fallback needed)
  HD Analog 89.29 MHz 4324 LC 20 | HD HDMI 94.86 4323 20 | HD Dual 87.70 4424 21 | HD Standalone 92.34 4368 20
  SD Analog 88.18 4459 21 | SD HDMI 96.14 4374 23 | SD Dual 89.51 4542 24 | SD Standalone 88.18 4510 23
  HD HDMI pin skew at the builder's seed (one route, no sweep): HSYNC -0.75 ns, data -3.10 .. -1.62.

Open
  Not flashed. Same grid and share of the screen at SD, 720p and 1080p; the stored copy has 120 cells across at
  SD (128 at HD) and 96 rows at 576i. The one-field step in the middle tile rows (see Known) is untested on
  moving pictures.
