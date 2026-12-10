QUARTZ (programs/ron root)
v0.1.0 built 2026-12-10, not flashed. Concept round 10 ("year 3000" effects), chosen by Ron 2026-12-09
("Try to build Lightcone and Quartz"). Concept page: https://claude.ai/artifact/HJdm62yA6JKBVhcczzyXUC

What it does
  Everything bright in the picture grows a crystal down the screen. One stored line of heights: each scan line
  takes, for every pixel, the best of the three heights above it (up-left, up, up-right) less a decay, or the
  camera level if that is higher. Which of the three won is the crystal's face: lit on one side, in shade on the
  other, grey straight below a flat top. The camera picture stays at the tips and wherever it is brighter than the
  crystal over it. The screen's vertical axis is the crystal's growth; there is no frame memory.

Controls
  K1 Slope    how fast a crystal's sides fall away: wide pyramids .. needles (default 27 %)
  K2 Light    the lamp: left face lit (0 %) .. both even (50 %) .. right face lit (100 %)
  K3 Floor    how bright a thing must be before it grows a crystal (default 15 %)
  K4 Hue      the two face tints round the colour wheel (0 = gold and blue; the faces are always opposite colours)
  K5 Sweep    the lamp swings from side to side by itself: still at 0, about once a second at the top
  K6 Camera   camera strength: how tall the picture's crystals grow (default 100 %; 0 % = the plain picture)
  S7 Tips     Picture / Flat (Flat: no camera at all, white where a crystal starts, black elsewhere)
  S8 Shape    Cone / Extrude (Extrude: no up-right parent, so everything is pushed down and to the right)
  S9 Colour   Two-tone / White
  S10 Seeds   Bright / Dark (Dark: crystals grow from the dark things)
  S11 Source  Video / Osc (two sets of slow diagonal bands, with colour)
  P12 Length  how far a crystal runs: short bevels .. to the bottom and beyond (headline; default 68 %)
  The fall per line doubles every 12.5 % of P12: a white tip runs 14 lines at 0 %, 220 at 50 %, 880 at 75 %,
  3,500 at 100 % (1080-line units). Slope is the same curve for the fall per pixel sideways.

Engine (one latency in every mode: processing_delay_clks 24)
  "cN" = the register that holds pixel k N clocks after data_in.
  c1-c2     input latch (U/V swapped in, swapped back at the output), Osc
  c3-c9     seed level: luma boxed over 8 pixels (pair, four, eight; the middle four at SD), black outside the
            line; the box is centred 3.5 pixels back, so it is used as the level of the pixel 4 behind
  c10-c15   above black (or below white), soft floor min(level, 4 x (level - floor)), x Camera (9-bit gain in two
            halves), seed + a margin of 16 levels that lets the seed win a near tie (flat noisy areas stay "tip")
  c7-c9     the stored line r_h (2048 x 14 bits, 10.4): read address = the pixel's column, read 9 pixels ahead of
            the write, so the two never meet (no_rw_check); the window is fed zeros beyond the line's ends and on a
            field's first line
  c11-c12   first step (interlaced timings only): left - dl, centre - dc, right - dl, best of three + which won
  c14-c15   second step on the first step's results; straight down keeps the first step's face
  c16       against the seed: tip if seed + margin >= best; the new height is written back
  c17-c19   height x the face's light (8-bit, two halves); one chroma multiplier, U on even pixels and V on odd
  c19-c20   the camera's own pixel from two alignment rings; compose: tips and anywhere the camera is brighter than
            the crystal show the camera, else the face; black / neutral outside the line
  c21-c24   luma drawn toward black (x 13/16), [1 2 1]/4 on Y, U and V, blanking gate
  dc = Length's fall per line, dl = dc + Slope's fall per pixel. Both are scaled by the timing (x 1.5 at 720p,
  x 2.25 / x 1.875 per line and x 2 per pixel at 480 / 576), and interlaced timings (480i, 576i, 1080i) take two
  steps a line, so a crystal has the same shape and length on every format.
  Controls are taken once a field in vertical blanking (five one-add steps); Length, Slope and Hue hold until the
  knob moves 4 counts.

Block RAM (10 on the HD Analog line, every one no_rw_check, emulate_transparency 0)
  height line 2048 x 14 (7), luma + sync ring (1), chroma ring (2).

Build (stock LZX flow, router1, builder seed 1, no [firmware] seed line)
  config          Fmax (routed)   LC            block RAM
  HD Analog       96.07 MHz       3403 (44 %)   10
  HD HDMI         89.62 MHz       3392          10
  HD Dual         90.24 MHz       3522          11
  HD Standalone   93.80 MHz       3373          10     seed 2 (see below)
  SD Analog       76.39 MHz       3549          11
  SD HDMI         94.11 MHz       3431          13
  SD Dual         76.56 MHz       3628          14
  SD Standalone   95.71 MHz       3518          13
  HD Standalone's seed 1 route hung (the core's own sync_out_gen self-add, CLAUDE.md) and the stock Makefile's
  fallback built it on seed 2 after the 300-s kill; nothing in the program causes it and no [firmware] seed is set.
  Standalone probe before the build: 1,528 LUT, 1,180 FF, 10 block RAM, no duplicate-input carries.
  HD HDMI pin-skew reading at seed 1 (one route): HSYNC +0.58 ns, data -2.59 .. -1.11. No sweep.

Verification
  Whole-number model .quartz_work/model.py (the RTL's arithmetic, line by line). GHDL sims against it, all three
  channels, 0 differing pixels in every one: defaults at 1080p; Flat + Extrude with every knob moved; White + Dark;
  1080i (two steps a line); NTSC 720 x 480i; 720p; 576p with Extrude. Sync latency measured 24 / 24.
  Model renders at 1080p, 1080i, 720p, 480p, 480i and 576i of the same frame show the same picture
  (.quartz_work/out/res_sheet.jpg). Camera noise of 12 levels (10-bit) barely changes the default.
  Osc source checked by one sim (it draws; not modelled).

Differences from the concept page
  - K3 is Floor, not Tips: Tips (camera picture or flat white) is switch S7, and the knob sets how bright a thing
    must be to seed a crystal.
  - Added: K4 Hue, K5 Sweep (the lamp moving by itself), S9 Colour, S10 Seeds.
  - Face colours: the two lit faces are exact opposites (gold / blue at Hue 0) and the face straight below a flat
    top is grey; the page's sketch had a pale blue there.
  - The camera picture shows wherever it is brighter than the crystal over it, not only at the tips; without this a
    faded crystal end drew a black hole in a dim background.
  - Default Length is longer than the page's hero (68 % against about 56 %), so more of the screen is crystal.
  - No automatic level stretch: the sketch stretched the frame's levels, the program uses luma as it comes
    (K6 at 100 % is unity).

Resolution
  Same picture on every format by construction (see Engine). Known small differences: the seed box is 8 pixels at
  1080 and 720 (so slightly softer at 720p) and 4 at SD; the output [1 2 1] and the chroma's two-pixel step are in
  real pixels.

Not yet known (needs hardware)
  - Whether noise in real camera highlights starts thin competing crystals (the margin and the 8-pixel box are the
    levers; a 2-line average is the next one, 4 block RAM).
  - Whether the crisp face edges bar on HD HDMI: the conditioning that fixed damier is built in.
