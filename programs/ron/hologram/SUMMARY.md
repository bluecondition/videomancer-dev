HOLOGRAM (programs/ron root)
v0.1.0 built 2026-12-13, not flashed. Concept round 12 (duotone x scanlines x edge glow x sync jitter), approved
on the page. First program with the glow store (.combo12_work/src/gstore_*.inc; also in spot and toner).

What it does
  light = (solid x luma + outline x edge) / 16. luma = (Y - 64) x Video / 128 (0 .. 255). edge = max(|difference
  across two pixels either side| / 2, |difference to the line above|), minus 8, x 4. The light goes into a
  512-pixel ring (0 outside the line) and is read back 145 clocks later at pixel + slip, so slipped bands leave
  black at the vacated side. Each line then has a gain (32 = 1): scanline bright 32 / dark 11, plus (or minus)
  the bar's bump of up to 22 within 127 virtual lines of its place. Colour: Y = 64 + light x ty / 64, U / V =
  512 + min(light, 192) x tu / 64 (so the brightest parts lose colour), plus 4 x (light - 192) burn to white.
  Glow: the store's blended cell average x Glow / 8, added to the light after the scanlines.

Controls
  K1 Lines 4 .. 24 virtual lines, rounded up to whole field lines, >= 2 (default about 6)
  K2 Outline 16 steps: solid 15 - o, outline 6 + o (default o 5)  K3 Light 64 hues (C_TINT, hsv s 0.8)
  K4 Glow 16 steps  K5 Bar speed, + Signal / 8; the bar comes round every 1344 virtual lines
  K6 Video gain up to 38 / 32  S7 Fringe: V += 1.5 x (light 3 px left - here), U += 1.5 x (3 px right - here)
  S8 Ground Camera: + luma (0 .. 255) on Y  S9 Bar Bright / Dark  S10 Grid: every other 4 px (2 at 720p / SD)
  at 3/8 gain  S11 Video / Osc
  P12 Signal (23 %), glides: slip chance 0.625 x P12 a band (bands 32 virtual lines), slips +-96 px at 1080,
  +-64 at 720p, +-40 at SD; a new draw every 12 .. 5 fields; line shake +-1 above 25 %, +-3 above 75 %;
  above 70 % the figure drops to outline only in half the draws.

Glow store (shared part)
  Cells 32 px wide (16 at SD), 32 / 16 / 8 field lines tall (1080p, 720p / 1080i, 480p, 576p / 480i, 576i).
  Gather: cell sums along the line, column sums in r_qa (read, re-register, add, write). A finished cell row
  (r_qf) starts a copy pass: the row before it goes to the store r_qs (64 x 64 x 8 bit) smoothed [1 2 1] down
  (r_qp holds the two rows before) and [1 2 1] along; three more passes after the field write the last rows.
  Read back: per cell column two store reads blended by the line's place between rows (one small multiply,
  9-clock sequence, one read port), along the line a straight ramp between column values (an accumulator).
  The store is written a row behind and read a row ahead, so no address is read while it is written.
  11 block RAM. The picture is one field old.

Engine (processing_delay_clks 176; own avid, parity-locked, 4 clocks after the source's)
  Input t1-t12: latch, Osc, luma x Video, line above (r_lb 2048 x 8, written back 2 clocks after the read),
  differences, light, ring write. Output r0-r17: ring reads (address of the line's pixel 0 + slip + pixel
  number), line gain, fringe taps, glow, colour products, sums, clamps, [1 2 1] on Y, U, V, gate.
  Sequencer per field: knobs, tint, pitch in whole lines (a counting loop), bar, new draw; per line (end of the
  output line): scanline counter, band draw (a 16-bit shift register stepped 8 times a band), bar bump, slip.

Sim (GHDL 720p, Tears of Steel frame, .combo12_work/sim/hologram_def.png): scanlines, four slipped bands,
  bright outlines with the fringe, glow haze, no block structure in the glow. The sim shows the light amber:
  the program's colours are BT.601 inside and swapped at the output for the hardware, where it is cyan.

Block RAM 18 (HD Analog): line above 4, rings 1 + 1, syncs 1, glow store 8 + 3.

Build (stock LZX, router1, builder seed 1, no [firmware] seed)
  HD Analog 93.49 MHz 4561 LC 18 | HD HDMI 88.32 4568 18 | HD Dual 94.51 4691 19 | HD Standalone 95.14 4625 18
  SD Analog 96.16 4721 19 | SD HDMI 95.56 4606 21 | SD Dual 98.05 4806 22 | SD Standalone 97.51 4747 21
  SD Dual: seed 1 route killed at 300 s, built by the stock fallback (seed 2).
  HD HDMI pin skew at the builder's seed (one route, no sweep): HSYNC +0.45 ns, data -2.59 .. -0.97.

Open
  Not flashed. SD: scanlines are whole field lines (2 at least), so fewer and coarser than HD. 720p: glow cells
  are 48 virtual pixels, 1.5 x wider than at 1080p.
