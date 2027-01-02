SPOT (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K4 Ink has 4 named settings (Black, Blue, Sepia, White On Black) instead of numbers; it starts on Black as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-13, not flashed. Concept round 12 (chroma key x halftone x bloom), approved on the page.

What it does
  Key: chroma averaged over four pixels, turned into "along" and "across" the kept hue's direction (C_HK,
  64 directions, size + sign products). Kept where along > 24 (some colour is needed) and |across| is inside
  the slice (Width, K1 >> 5, at least 1): a soft key 0 .. 16, summed over eight pixels (emptied outside the
  line). Drop turns it over. Screen: two 16-bit phases step across and down the screen in virtual 1080-line
  pixels (per-field steps from C_ANG x C_INVP, x 1 / 1.5 / 2 by raster), a cosine each (C_COS); their sum
  against the luma gives ink 0 .. 4 (a soft edge). Lines uses one phase. Print = paper + (ink - paper) x
  amount (C_INK, four sets). Out = print + (kept - print) x key / 16. Kept = the camera with chroma x 1.5, or
  one flat ink of the kept hue (C_HT). Glow: the glow store is fed luma x key; its blended cell average x Glow
  is added in the kept colour (or white).

Controls
  K1 Width (default 11 %)  K2 Dots pitch 6 .. 24 virtual pixels (default about 9)  K3 Glow  K4 Ink 1 .. 4
  (black on newsprint, blue on white, sepia on cream, white on black)  K5 Angle 0 .. 90 (default 45)
  K6 Video: gain on luma (about mid) and chroma into both the print and the key
  S7 Key Keep / Drop  S8 Kept As Seen / Flat Ink  S9 Screen Dots / Lines  S10 Glow Colour / White
  S11 Video / Osc  P12 Hue 0 .. 360, 64 steps, red at 0 (default 3: red)

Engine (processing_delay_clks 32; own avid, parity-locked, 4 clocks after the source's)
  One pipeline c1 .. c32. The camera pixel rides in a 256-entry block-RAM ring (r_px, 13 back) while the key
  is worked out. Glow store as in hologram (.combo12_work/src/gstore_*.inc), fed at c20, read at c23.
  Sequencer per field: knobs (hold +-3), hue direction, screen steps, ink set.

Sim (GHDL 720p, Tears of Steel frame, .combo12_work/sim/spot_def.png, hue set to the sim's swapped side):
  the orange lamp and warm patches stay in colour with a soft glow, the rest is a 45-degree dot screen.
  The program's colours are BT.601 inside, with U and V exchanged at the input and output for the hardware,
  so at the same Hue a sim keys the mirror-image colour (U and V exchanged), not the hardware's.

Block RAM 13 (HD Analog): glow store 11, picture ring 2 (256 x 32).

Build (stock LZX, router1, builder seed 1, no [firmware] seed)
  HD Analog 81.71 MHz 6656 LC 13 | HD HDMI 81.71 6669 13 | HD Dual 77.96 6775 14 | HD Standalone 79.12 6631 13
  SD Analog 79.74 6793 14 | SD HDMI 86.56 6699 16 | SD Dual 81.71 6884 17 | SD Standalone 86.56 6758 16
  SD Dual and SD Standalone: seed 1 route killed at 300 s, built by the stock fallback (seed 2).
  HD HDMI pin skew at the builder's seed (one route, no sweep): HSYNC -0.78 ns, data -1.53 .. -0.32.

Open
  Not flashed. Hue 0 = red relies on the usual U / V exchange; check on hardware that the default keeps red
  things. 720p: glow cells are 48 virtual pixels,
  1.5 x wider than at 1080p. Grey things have no hue: nothing to keep in a colourless scene.
