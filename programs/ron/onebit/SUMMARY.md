ONEBIT (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Screen has 8 named settings (Paper White, Green Phosphor, Amber, Plasma, Blue LCD, Pea Green, Ice, Neon) instead of numbers; it starts on Paper White as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-16, not flashed. Concept round 13 ("Onebit": error diffusion on a one-bit screen); Ron
picked it in chat on 12-16, one of two from that round.

What it does
  A screen pixel is a cell of cw x ch video pixels (table C_SZ by timing class and Pixel step). Its tone is
  the mean of its video: a sum along the line, then a column sum in a line memory over the cell's lines; then
  (mean - 128) x Contrast x Video + 128 + Light, held to 0 .. 255 (one multiply a cell; the divide by the cell's
  area is folded into the gain, set once a field). Edges Crisp adds (tone - left neighbour) + (tone - neighbour
  above). On the last line of each cell row the cells are decided left to right: v = tone + error in;
  lit = v >= threshold; error = v - 255 x lit; error x Spread / 128 goes to the two cells to the right, the
  three below and the one two rows below (Spread 16 / 128 is the classic dither: six eighths handed on).
  Threshold = 128 + (pattern - 32) x Steady / 8, pattern = 8 x 8 Bayer or a diagonal hatch by cell column and
  row; Steady never goes below 3 / 32, so Pattern shows at every setting. The row's bits sit in a line memory
  and are shown on the next cell row as the lit or the unlit colour of the Screen.

Controls
  K1 Contrast 0.5 .. 4.4 (default 1.25)  K2 Light +-  K3 Spread 0 .. 21 / 128 (default 16)
  K4 Steady 3 .. 31 / 32 (default 10)  K5 Screen 1 .. 8 (paper, green, amber, plasma, LCD, pea, ice, neon)
  K6 Video  S7 Pattern Bayer / Hatch  S8 Invert  S9 Grid (dark gap between screen pixels)
  S10 Edges Soft / Crisp  S11 Video / Osc  P12 Pixel 16 steps (3 .. 24 pixels at 1080p; default finest)

Engine (processing_delay_clks 16; own avid, parity-locked, 3 or 4 clocks after the source's)
  The loop takes two clocks a cell, so cells may be 2 pixels wide (720p, SD). Step 1 (when the next cell's
  tone + error-in is ready): three adds in parallel (v, v - 255, v - threshold) and a pick. Step 2: error x
  Spread (one 5-row multiply), and the next cell's three sums take in the error of the cell before. One
  16-bit word a column in the error memory: the sum for the next row (9 bits) and the part for the row after
  (7 bits); column j is written after cell j + 1 is decided, and two extra steps after the line's last cell
  finish the row. The field's first line is a row of its own (decided from that line alone, with its own gain)
  so the screen has bits from the second line on; the first line is unlit. A part cell at the right edge shows
  the last whole cell. Output: [1 2 1] on luma and [1 2 2 2 2 2 2 2 1] on chroma, taken on the bit stream
  (luma = one of five levels set once a field, chroma = unlit + step x weight), blanked outside the avid.

Sim (GHDL 720p, Tears of Steel frames, .combo12_work/sim/onebit_a0 / a1 / a2): faces read cleanly at 2-pixel
  and 3-pixel cells (both loop timings: next cell 2 clocks on, and 3); ordered mode with big amber cells and
  Grid draws whole cells with gaps. onebit_b2 (8-pixel cells, Grid, Edges Crisp, a dark scene) is the
  as-built program: first line unlit, the first row on lines 2 .. 9, two-pixel column gaps. On a dark scene
  Crisp leaves mostly outlines; Light brings the rest back.

Block RAM 13 (HD Analog): column sums 4, errors 4, the row above's tone 2, the row's bits 1, the size tables 2
  (the core uses none in HD Analog; SD Dual 17).

Build (stock LZX, router1, builder seed 1, no [firmware] seed)
  HD Analog 90.82 MHz 3664 LC 13 | HD HDMI 94.61 3669 13 | HD Dual 88.78 3777 14 | HD Standalone 86.27 3677 13
  SD Analog 93.25 3821 14 | SD HDMI 93.74 3695 16 | SD Dual 98.12 3887 17 | SD Standalone 96.59 3803 16
  SD Dual took the stock fallback: seed 1 was stopped at 300 s, seed 2 routed (326 s in all). The other seven
  routed on seed 1.
  HD HDMI pin skew at the builder's seed (one route, no sweep): HSYNC +1.23 ns, data -2.46 .. -0.33.

Open
  Not flashed. Free scatter shimmers on live video (no frame memory to hold it): Steady is the cure, and
  Spread 0 with Steady 100 % is fully still. Lit / unlit swings at pixel rate are the HD HDMI bar trigger; the
  output smoothing is built in but unproven on hardware for this picture.
  Other rasters: finest screen 640 x 360 at 1080p and 720p, 480 x 270 at 1080i, 360 x 243 at 480i, 360 x 288 at
  576i. Grid at the finest setting: rows only at 720p, nothing at SD (no room in a 2-pixel cell).
