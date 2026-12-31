QUARTZ (programs/ron root)
v0.1.0 built 2026-12-10, not flashed. Concept round 10 ("year 3000" effects), chosen by Ron 2026-12-09
("Try to build Lightcone and Quartz"). Concept page: https://claude.ai/artifact/HJdm62yA6JKBVhcczzyXUC

v1.1.0, 2026-12-31 (approved changes of the published-set review)
  Lamp stays put   p_fld step 2: with the Sweep step at 0 the lamp phase s_phs goes back to 0. 33 fields of Sweep 100 % and
                   then 0 is pixel for pixel the untouched default (d = 0).
  K6 Camera        fades the picture itself (luma above black and chroma offset x K6, c13-c18; both rings are read two
                   clocks earlier, latency still 24); the seed gain is fixed at unity. 0 % = crystals alone on black. With
                   S7 Flat the knob still sets the crystals' height, as before.
  Barcode stripes  the seed comes from a smooth copy of the luma (p_smram, p_smooth): the mean of every 4 pixels goes into
                   r_sm (512 x 16, 10.4), averaged down the picture by 1/8 a line (1080p, 720p; 1/4 on 1080i, 480p, 576p;
                   1/2 on 480i, 576i), and the level is the running sum of the 8 columns (32 pixels) round the pixel at 1080,
                   4 columns elsewhere, read ahead so that it stays centred. Each line's sum is built anew in blanking. A
                   field's first line starts the average afresh and grows no seeds. U and V of a pair now take the height
                   and the face of the even pixel. Thin stripes (2-6 pixels) a line at Length 100 %, model: faces 40 -> 6,
                   street 51 -> 8. Camera grain on a still scene (720p): face changes 14 % -> 1.6 % of the pixels a
                   frame, whole picture 6.3 -> 4.7 levels a frame.
                   Left out: the suggested few brightness steps (5 bits). In the model they made it worse (112 thin
                   stripes a line instead of 20 at the same smoothing), because every step's edge starts a stripe of its own.
  Lean             with Sweep up, each line is stored -2..2 pixels to the side (s_lean = triangle of the lamp phase, up to
                   7/8 pixel a line in 1080-line units, about 41 degrees; s_lf keeps the fraction). Reads beyond the line's
                   ends give 0. The read runs 9 pixels ahead of the write, so the two still never meet.
  Edges            the first and last pixel column are their own neighbour in the output's [1 2 1] (they were a quarter darker).
  no_rw_check on r_sm: its one read port serves the reader's column in the clock after s_eph = 0 and the writer's in the
                   others; the write comes in the clock after s_eph = 2, when the port already points at the next column.
  Unchanged        motion was even on every format already (no speed change); Osc counter as delivered centrally.
  HD Analog (route test, seeds 1 / 2): 95.20 / 93.43 MHz, 4,296 LC, 12 block RAM, emulate_transparency 0.
  Checked at 720p60, 1080p30, 480i and 1080i; sync latency 24 / 24.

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
  K5 Sweep    the lamp swings from side to side by itself and the crystals lean with it: still at 0, about once a
              second at the top
  K6 Camera   camera strength: fades the picture, the crystals stay (default 100 %; 0 % = crystals alone on black);
              with S7 Flat: how tall the crystals grow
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
  c3-c9     seed level: the smooth copy of the luma (see v1.1.0)
  c10-c15   above black (or below white), soft floor min(level, 4 x (level - floor)), x the seed gain (unity; Camera
            with S7 Flat), seed + a margin of 16 levels that lets the seed win a near tie (flat noisy areas stay "tip")
  c7-c9     the stored line r_h (2048 x 14 bits, 10.4): read address = the pixel's column, read 9 pixels ahead of
            the write, so the two never meet (no_rw_check); the window is fed zeros beyond the line's ends and on a
            field's first line
  c11-c12   first step (interlaced timings only): left - dl, centre - dc, right - dl, best of three + which won
  c14-c15   second step on the first step's results; straight down keeps the first step's face
  c16       against the seed: tip if seed + margin >= best; the new height is written back
  c17-c19   height x the face's light (8-bit, two halves); one chroma multiplier, U on even pixels and V on odd
  c19-c20   the camera's own pixel from two alignment rings, faded by Camera; compose: tips and anywhere the camera is brighter than
            the crystal show the camera, else the face; black / neutral outside the line
  c21-c24   luma drawn toward black (x 13/16), [1 2 1]/4 on Y, U and V, blanking gate
  dc = Length's fall per line, dl = dc + Slope's fall per pixel. Both are scaled by the timing (x 1.5 at 720p,
  x 2.25 / x 1.875 per line and x 2 per pixel at 480 / 576), and interlaced timings (480i, 576i, 1080i) take two
  steps a line, so a crystal has the same shape and length on every format.
  Controls are taken once a field in vertical blanking (five one-add steps); Length, Slope and Hue hold until the
  knob moves 4 counts.

Block RAM (12 on the HD Analog line, every one no_rw_check, emulate_transparency 0)
  height line 2048 x 14 (7), luma + sync ring (1), chroma ring (2),
  smooth luma r_sm 512 x 16 (2).

Build of v0.1.0 (stock LZX flow, router1, builder seed 1, no [firmware] seed line)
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

Verification of v0.1.0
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
  Same picture on every format by construction (see Engine). Known small differences: the seed box is 32 pixels at
  1080 and 16 elsewhere (24 and 32 units of the 1080 picture at 720p and SD); the output [1 2 1] and the chroma's two-pixel step are in
  real pixels.

Not yet known (needs hardware)
  - Whether noise in real camera highlights still starts thin competing crystals (since v1.1.0 the levers are the
    margin and the averages of p_smooth).
  - Whether the crisp face edges bar on HD HDMI: the conditioning that fixed damier is built in.


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 95.20, SD Analog 91.58, HD HDMI 82.05, SD HDMI 87.64, HD Dual 89.85, SD Dual 97.18, HD Standalone 90.18, SD Standalone 89.62; HD HDMI HSYNC -1.46 ns.