BLOCKS (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Paint has 8 named settings (Natural, Vivid, Mono, Heat, Neon, Gold, Ice, Night) instead of numbers; it starts on Natural as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-16, not flashed. Concept round 13: the sketch "skyline, smooth" from the left-out pile
(a 16-pixel mosaic, every block raised by its brightness, no storeys). Ron picked it in chat on 12-16, one of
two from that round.

What it does
  The picture is a grid of square cells (16 pixels at 1080p by default). Each cell is a square column seen from
  the front and a little above: height moves a block straight up the screen, so a block of height h covers the
  h lines above its own row. Its top carries the cell's colour, its front is in shade (darkest at the ground,
  lighter towards the top), and a nearer block covers the ones behind it. Height = (curve(luma) - Floor) x
  Height + Wave, in lines; a white block stands 3 cells at the default.

Controls
  K1 Size 8 steps (16 20 24 28 32 40 48 64 pixels at 1080p)  K2 Shade (front brightness 3 .. 24 / 32, default 10)
  K3 Floor (brightness that stays flat)  K4 Wave (travelling sine on the heights, up to 1.5 cells)
  K5 Paint 8 steps (natural, vivid, mono, heat, neon, gold, ice, night)  K6 Video (camera strength)
  S7 Raise Bright / Dark  S8 Hold Live / Frozen  S9 Edges On / Off  S10 Fronts Plain / Windows
  S11 Video / Osc  P12 Height 0.3 .. 5.4 cells (3 cells at 52 %, the default)

Engine (processing_delay_clks 12; own avid, parity-locked, 3 or 4 clocks after the source's)
  Store: last field's cell means. Luma 6 bits a cell (8192 x 4 + 8192 x 2, address = row x stride + column,
  stride 120 HD / 96 SD); U and V 6 bits per 2 x 2 cells (three 2048 x 4). Gather: a power-of-two window of the
  cell is summed along the line, then down two column-sum memories (pipelined read / re-register / add /
  write); Video scales the means; a luma row is written on the row's last line, chroma on the last line of
  odd rows. Hold Frozen stops the writes.
  Pass: every block is constant across its width, so the picture is solved once a COLUMN a LINE, in the line
  before. For a screen line in cell row R the candidates are the cells of rows R + 7 .. R in that column,
  nearest first, one store read a clock through six stages: curve table, minus Floor, x Height (one multiply
  stage), plus Wave, then compare with t_k = k x cell height - line in row. Hit when h >= t_k; the front when
  h >= t_k + cell height; the first hit wins. 8 clocks a column: 960 of the 2200 clocks of an HD line, 720 of
  858 at SD. The winner is shaded (top 36 / 32, the line along the top's lower edge 29, front = Shade + a ramp
  by the distance from the ground), painted (natural, x 2 chroma, mono, or a 32-step palette by brightness) and
  written to a two-bank line memory that the screen reads on the next line. Windows: a hash of column, row and
  storey lights 3 in 8 of two windows a storey. Edges darkens the last 2 pixels of every block (1080p).
  Output: [1 2 1] on Y, U and V, blanked outside the avid; nothing is shown until the store has a whole field.
  Rows past the last whole row are not candidates; the strip below the last whole row shows that row's fronts.
  Height tops out at 5.4 cells and Wave at 1.5 so the sum never passes the 7-cell reach of the candidates:
  the height has no upper clamp (see Build).

Sim (GHDL 720p, Tears of Steel frames, .combo12_work/sim/blocks_a0 / a1, taken before the Height range was cut
  from 7 cells to 5.4): defaults give the raised mosaic of the chosen sketch, colours natural, faces readable as
  relief, a dark strip at the very bottom (the last row's fronts); Height 100 % with Windows and Night gives
  towers with lit and unlit windows, the picture abstract. Windows are small at 720p (11-pixel blocks).

Block RAM 24 (HD Analog): cell luma 12, cell chroma 6, column sums 3, the line memory 2, the palette table 1.
  SD Dual is at 28 of 32.

Build (stock LZX, router1, builder seed 1, no [firmware] seed)
  HD Analog 93.25 MHz 5241 LC 24 | HD HDMI 90.97 5241 24 | HD Dual 91.84 5359 25 | HD Standalone 92.16 5147 24
  SD Analog 85.62 5393 25 | SD HDMI 88.15 5286 27 | SD Dual 88.05 5463 28 | SD Standalone 88.29 5296 27
  All eight routed on seed 1 (SD Dual in 60 s at 28 block RAM).
  The first build missed HD HDMI: 70.95 MHz on seed 1 (HD Analog 89.93 from the same source). The critical
  path was the height stage: a three-input add followed by an upper clamp (h > 7 cells). Height and Wave were
  bounded instead (5.4 + 1.5 cells) and the clamp removed: HD HDMI 90.97.
  HD HDMI pin skew at the builder's seed (one route, no sweep): HSYNC +0.38 ns, data -3.28 .. -1.86.

Open
  Not flashed. The blocks are one field behind the camera. Colour is 6-bit luma a block and 6-bit chroma per
  2 x 2 blocks; smooth areas may show steps in height (64 luma levels x Height).
  Other rasters: 120 x 67 blocks at 1080p, 116 x 65 at 720p (11-pixel blocks), 90 x 60 at 480i (8 pixels by 4
  field lines), so SD shows three quarters as many blocks across. Windows and the Edges line are 1 pixel at SD.
