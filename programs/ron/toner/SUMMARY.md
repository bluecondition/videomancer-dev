TONER (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Paper has 5 named settings (White, Cream, Pink, Green, Yellow) instead of numbers; it starts on Cream as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  At program load the firmware writes the start name as its number, not a knob position; the program takes it that way until the knob first reads a position.
  Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 79.74, SD Analog 92.38, HD HDMI 88.87, SD HDMI 88.27, HD Dual 80.87, SD Dual 91.31, HD Standalone 83.57, SD Standalone 84.86; HD HDMI HSYNC -0.58 ns. HD Analog 4733 cells, 16 block RAM.
v0.1.0 built 2026-12-13, not flashed. Concept round 12 (the page's "xerox": threshold x local contrast x
generation loss), approved on the page as Toner.

What it does
  luma = (Y - 64) x Video (0 .. 255) into a 512-pixel ring; the glow store (hologram's shared part) gives the
  local average from last field. copy = (luma x a + (luma - average) x Hollow) / 16 + lift + Exposure, then a
  contrast of G / 4 about mid, to a 6-bit tone; Negative turns it over. Spread: the darkest of the pixels
  within 0 .. 4 either side. Dirt: a 16-bit shift register reseeded by the line (Fresh: and by the field)
  gives specks, drop-outs and grain; streaks come from a fixed pattern by virtual column (C_STK), rolling
  across with Drum Roll. Toner (Y 125) on paper (Y 760, five tints). Colour copier: the camera's chroma x 3
  cut to a few levels, read 3 .. 6 pixels out of register. Slip: the line is read back at pixel + a sideways
  place that drifts down the page (a shear plus a wobble, within +-90 pixels).
  Generations (C_GEN, 32 steps from one to six copies) sets a, lift, G, the spread radius and how much of
  Dirt and Slip gets through.

Controls
  K1 Exposure +-  K2 Hollow  K3 Dirt  K4 Slip  K5 Paper 1 .. 5 (white, cream, pink, green, yellow)
  K6 Video  S7 Copier Black / Colour  S8 Drum Still / Roll  S9 Print Positive / Negative
  S10 Dirt Fresh / Fixed  S11 Video / Osc  P12 Generations 1 .. 6 (default about 3)

Engine (processing_delay_clks 128; own avid, parity-locked, 4 clocks after the source's)
  Input: latch, Osc, luma x Video, rings r_l (luma) and r_c (chroma), glow store gather. Output, 99 clocks
  behind: ring reads at the line's pixel 0 + pixel + slip, copy tone, contrast, spread (a 9-tap minimum),
  dirt, paper mix, [1 2 1] on Y, U, V, gate. Sequencer per field: knobs, generation table, paper; per line
  (end of the output line): slip steps, shift-register reseed.

Sim (GHDL 720p, Tears of Steel frame, .combo12_work/sim/toner_def.png, third generation): hard black and
  white faces, solid darks partly eaten to outline, vertical drum streaks, grain. (Rendered with the paper at
  Y 800; lowered to 760 before the build, the cap for drawn luma.)

Block RAM 16 (HD Analog): glow store 11; the rest are the two rings, the sync ring and tables.

Build (stock LZX, router1, builder seed 1, no [firmware] seed; no fallback needed)
  HD Analog 86.09 MHz 4704 LC 16 | HD HDMI 88.27 4701 16 | HD Dual 82.29 4814 17 | HD Standalone 90.62 4671 16
  SD Analog 86.48 4852 17 | SD HDMI 92.02 4728 19 | SD Dual 88.32 4935 20 | SD Standalone 93.49 4811 19
  HD HDMI pin skew at the builder's seed (one route, no sweep): HSYNC -0.01 ns, data -1.99 .. +0.13.

Open
  Not flashed. A dim scene copies mostly black at Exposure 0: turn Exposure up, as on a copier. 720p: the
  local-average cells are 48 virtual pixels, 1.5 x wider than at 1080p.
