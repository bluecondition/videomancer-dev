GHOST (programs/ron root)
v0.1.0 built 2026-12-13, not flashed. Concept round 12 (luma key x sideways echo x hue rotation). It was in
the page's "left out" list (a mess on all three ordinary scenes); Ron asked for it to be built anyway.

What it does
  Key: luma averaged over four pixels (0 .. 255; Key Dark turns it over) against Cut (K2 >> 2), with a hold
  of 6 along the line; with it three bits of shading. Key + shading (4 bits) are written into six identical
  2048-pixel delay lines, one read place each: copy k is read k gaps back on the same line, and counts only
  where the pixel is more than k gaps from the line's start. Stack: the nearest copy wins. Blend: the wheel
  places of all the copies here are added, and overlap brightens. Colour: C_TINT (64 hues) x light, light =
  (0.3 .. 1 by the shading, or full on Flat) x the copy's brightness (x (1 - Fade / 2) a copy). Order on the
  screen: the live subject (camera, or the first colour), then copies, then the camera x Video behind.

Controls
  K1 Echoes 2 .. 6 (default 6); the step round the wheel is a full turn / copies  K2 Cut (default 49 %)
  K3 Hue 64 steps  K4 Fade (default 29 %)  K5 Spin: up to 1.8 turns a second either way, still within +-20 of
  centre  K6 Video 0 .. 1 (the room)  S7 Mix Stack / Blend  S8 Key Bright / Dark  S9 Front Camera / Colour
  S10 Fill Shaded / Flat  S11 Video / Osc
  P12 Spread (29 %), glides: gap 0 .. 320 virtual pixels (320 / 213 / 160 real at 1080 / 720p / SD), so six
  copies span the screen at 100 %.

Engine (processing_delay_clks 20; own avid, parity-locked, 4 clocks after the source's)
  c1 latch, c2 Osc, c3-c6 box + key, c7-c8 delay-line reads, c9 nearest copy / sum, c10-c14 hue table and
  products, c15-c16 room gain, c17 choose, c19 [1 2 1] on Y, U, V, c20 gate. The camera pixel rides in a
  256-entry block-RAM ring (10 back). Sequencer per field: knobs (hold +-3), spin, and per copy its distance,
  wheel place and brightness (one small multiply a copy).

Sim (GHDL 720p, Tears of Steel frame, .combo12_work/sim/ghost_def.png): the faces and white hair are cut
  out, six copies trail to the right at 62-pixel steps, each darker and in the next hue. The sim shows the
  hues with U and V exchanged (BT.601 inside, exchanged at the output for the hardware).

Block RAM 14 (HD Analog): six delay lines 12, picture ring 2.

Build (stock LZX, router1, builder seed 1, no [firmware] seed; no fallback needed)
  HD Analog 84.33 MHz 4135 LC 14 | HD HDMI 81.77 4132 14 | HD Dual 87.05 4236 15 | HD Standalone 86.42 4056 14
  SD Analog 81.77 4298 15 | SD HDMI 81.91 4160 17 | SD Dual 86.63 4371 18 | SD Standalone 84.13 4275 17
  HD HDMI pin skew at the builder's seed (one route, no sweep): HSYNC +1.27 ns, data -2.69 .. -1.25.

Open
  Not flashed. An ordinary, evenly lit scene gives a busy picture (as the page said); one bright subject on a
  darker ground gives the look. The copies are 1 pixel further out than the gap (harmless).
