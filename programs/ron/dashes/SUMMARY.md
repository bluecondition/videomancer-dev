DASHES (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Palette has 8 named settings (Natural, Paper, Vivid, Chalk, Ink, Blueprint, Amber, Neon) instead of numbers; it starts on Natural as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-17, not flashed. Concept round 14 ("Dashes"), approved on the round-14 page 12-17.

What it does
  The picture as rounded strokes. The screen is ruled into bands; each band is cut into strokes, and a stroke
  runs for as long as the picture keeps its colour. A bare wall is a few long bars, a face a crowd of short
  beads, each in the colour of what it covers.

Controls
  K1 Band (band height 10 .. 39 lines of a 1080-line screen)  K2 Gap (between strokes and between bands)
  K3 Ends (square .. round at 50 % .. pointed)  K4 Speed (the cuts in long strokes travel; 0 = still)
  K5 Palette 8 steps (natural, paper, vivid, chalk, ink, blueprint, amber, neon)  K6 Video (camera strength)
  S7 Stroke Filled / Outline  S8 Shade Flat / Tube  S9 Tone Flat / Follow (colour follows the picture along a
  stroke)  S10 Weight Even / By Tone (dark strokes thinner)  S11 Video / Osc
  P12 Run: how much the colour may change before a stroke ends (beads at 0, whole-width bars at 100 %)
  Differences from the concept page: S7 is Filled / Outline, not Way (strokes down the screen would need a
  second engine); K4 moves cuts in long strokes instead of sliding whole bands.

Engine (processing_delay_clks 24; own avid, parity-locked)
  A band is N lines; its first line is unlit and is the measured line. Along it the picture is averaged in
  steps (8 pixels at 1080p, 5 at 720p, 4 at SD). A step joins the stroke while |dY| + (|dU| + |dV|) / 2 from
  the stroke's running mean stays under T = Run^2 / 2048, else it starts a new one. Last field's breaks are
  kept (a bit a step per band, 2048 x 16) and move the threshold a quarter either way, so stroke ends hold
  still on a noisy picture. Tables, written during the measured line: per step its stroke and its place from
  the stroke's start and (written back when the stroke closes) from its end; per stroke the mean colour,
  length class and tone class; per step the running mean (Tone = Follow).
  Draw, every other line of the band, per pixel in half units of a 1080-line screen: dl, dr = distance to the
  stroke's ends less half the gap, r = corner radius (the smaller of half height and half width, x Ends),
  t = how far the line is into the rounded part, dx = max(r - dl, r - dr, 0); lit when
  dx^2 + t^2 + 2 c dx t <= r^2 (c = the pointed term). Outline = lit and not inside the same shape 2 units in.
  Long strokes are also cut every 512 units by gaps that travel, opposite ways on alternate bands. The shade
  down the band (flat +-12 %, or a tube lit from above) is worked out after each line and latched at the next.
  Colour: the picture's own (x 4 chroma, x 6 vivid) or two inks blended by brightness, on a ground.
  Output [1 2 1] on Y, U and V, blanked outside the avid.

Sim (GHDL 720p, a Tears of Steel frame, .combo12_work/sim/dashes_a0, defaults): matches the concept sketch:
  long bars across the plain wall, beads over the faces and the patterned jacket, colours natural.

Block RAM 14 (HD Analog): the break memory 8, step table 1, stroke length 1, stroke colour 2, running mean 2.

Build (stock LZX, router1, [firmware] seed = 2)
  HD Analog 95.43 MHz 6198 LC 14 | HD HDMI 88.18 6191 14 | HD Dual 86.90 6296 15 | HD Standalone 90.13 6084 14
  SD Analog 89.34 6361 15 | SD HDMI 82.15 6239 17 | SD Dual 84.83 6409 18 | SD Standalone 82.34 6250 17
  Seed 1 also passed all eight (81.3 .. 95.4 MHz) but its HD HDMI pin skew read HSYNC -0.79 ns. Seeds 2-7,
  one route each: +0.48 / -0.02 / -0.42 / +0.61 (data to -0.37) / -0.03 / -0.24. Seed 2 taken: HSYNC +0.48,
  data -2.08 .. -0.88, 88.18 MHz.
  The first route hung (router1, arcs frozen): six squares written as x * x gave carry cells with both
  inputs on one net, and 4x + 2x on a sign-extended value gave two more LUTs with a doubled input. Squares
  are now lookups of the two halves plus one cross product; the vivid x 1.5 is folded into a per-line gain.
  dupin: none left.

Open
  Not flashed. 6,200 LC is twice the page's estimate (the draw path carries 15 stages of geometry).
  The stroke colour comes from one line at the top of each band. Other rasters: bands are sized to the
  screen's height; at 480i a band is only 2 .. 9 field lines and steps are 4 pixels, so the ends are coarse.
