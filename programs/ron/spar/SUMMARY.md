SPAR (programs/ron root)
v0.1.0 built 2026-12-18, not flashed. Concept round 15 ("five more down the screen"), approved by Ron on the page
2026-12-17 ("Let's do the approved ones, and also Threads"). Concept page:
https://claude.ai/artifact/7MsqeBBELLUT629FwrDewK. A sibling of Quartz, built from its source; Quartz is unchanged.

What it does
  Quartz with the picture left in. Everything bright grows a crystal down the screen, and each crystal is cut from
  the colour of the place it grew from: a face grows skin-coloured prisms, a lamp a yellow one, grey hair a grey
  one. One stored line holds a height and a colour for every pixel. Each scan line takes the best of the three
  heights above it (up-left, up, up-right) less a decay, and the colour that goes with it; if the camera is
  higher, the pixel starts a crystal of its own and takes the camera's colour. Which of the three won is the
  crystal's face: lit on one side, in shade on the other, in between straight below a flat top. The camera picture
  stays wherever a pixel is its own tip. There is no frame memory.

Controls
  K1 Slope    how fast a crystal's sides fall away: wide pyramids .. needles (default 44 %)
  K2 Light    the lamp: left face lit (0 %) .. both even (50 %) .. right face lit (100 %)
  K3 Floor    how bright a thing must be before it grows a crystal (default 15 %)
  K4 Tint     how much of its tip's colour a crystal keeps: Quartz's gold and blue faces (0 %) .. the full picture
              colour (100 %, default), in 16 steps
  K5 Sweep    the lamp swings from side to side by itself: still at 0, about once a second at the top
  K6 Camera   camera strength: how tall the picture's crystals grow (default 100 %; 0 % = the plain picture)
  S7 Tips     Picture / Flat (Flat: no camera at all, white where a crystal starts, black elsewhere; the crystals
              keep their colours)
  S8 Shape    Cone / Extrude (Extrude: no up-right parent, so everything is pushed down and to the right)
  S9 Colour   True / Opposite (Opposite: every crystal in the complement of its tip's colour)
  S10 Seeds   Bright / Dark (Dark: crystals grow from the dark things, in their dark colours)
  S11 Source  Video / Osc (two sets of slow diagonal bands, with colour)
  P12 Length  how far a crystal runs: short chips .. to the bottom and beyond (headline; default 50 %)
  The fall per line doubles every 12.5 % of P12: a white tip runs 14 lines at 0 %, 220 at 50 %, 880 at 75 %,
  3,500 at 100 % (1080-line units). Slope is the same curve for the fall per pixel sideways.

Engine (one latency in every mode: processing_delay_clks 28)
  "cN" = the register that holds pixel k N clocks after data_in.
  c1-c2     input latch (U/V swapped in, swapped back at the output), Osc
  c3-c15    seed level, exactly Quartz's: luma boxed over 8 pixels (the middle four at SD), above black (or below
            white), soft floor, x Camera, seed + a margin of 16 levels
  c2-c15    the seed colour: the camera's pixel as an 18-bit word (Y 6 bits = (y - 56) / 16, U and V 6 bits each
            = (c - 504) / 16 - 32, so neutral is exactly 0), through an 11-deep ring to c15
  c7-c9     the stored line r_h (2048 x 32: colour 18 & height 14, 10.4), read 9 pixels ahead of the write
            (no_rw_check); the window is fed zeros beyond the line's ends and on a field's first line
  c11-c12   first step (interlaced timings only): left - dl, centre - dc, right - dl, best of three, which won,
            and the winner's colour
  c14-c15   second step on the first step's results, the same
  c16       against the seed: tip if seed + margin >= best (then the seed colour is stored); height and colour are
            written back
  c17       fade = min(128, 32 + h/4 - h/64) (h = height in 10-bit levels: 1/4 at nothing, full from 410 up);
            the face's light (lamp, 64 .. 128); the carried colour, U on even pixels and V on odd
  c18-c19   k = fade x light / 128
  c20-c21   luma above black = Y6 x k / 8 (clamped to 876); chroma gain = k x Tint / 16; True / Opposite
  c22-c23   chroma = 512 + (C6 x gain + 4) / 8 +- (luma x gold-blue share) / 64, clamped
            (gold-blue share: 15 and 10 sixty-fourths x (16 - Tint) / 16; U down and V up on left faces, the other
            way on right faces, none straight down)
  c22-c24   the camera's own pixel from two alignment rings; compose: a tip shows the camera (Flat: white or
            black), everything else the crystal; black / neutral outside the line
  c25-c28   luma drawn toward black (x 13/16), [1 2 1]/4 on Y, U and V, blanking gate
  dc = Length's fall per line, dl = dc + Slope's fall per pixel, both scaled by the timing as in Quartz, and
  interlaced timings (480i, 576i, 1080i) take two steps a line, so a crystal has the same shape and length on
  every format. Controls are taken once a field in vertical blanking; Length, Slope and Tint hold until the knob
  moves 4 counts.

Block RAM (21 on the HD Analog line, every one no_rw_check, emulate_transparency 0)
  colour + height line 2048 x 32 (16), luma + sync ring (1), chroma ring (2), seed colour ring (2).

Build (stock LZX flow, router1, builder seed 1, no [firmware] seed line; every config on seed 1)
  config          Fmax (routed)   LC            block RAM
  HD Analog       80.98 MHz       3922 (51 %)   21
  HD HDMI         82.82 MHz       3943          21
  HD Dual         78.11 MHz       4055          22
  HD Standalone   82.91 MHz       3932          21
  SD Analog       78.45 MHz       4077          22
  SD HDMI         82.15 MHz       3964          24
  SD Dual         77.35 MHz       4167 (54 %)   25
  SD Standalone   82.34 MHz       4046          24
  Standalone probe before the build: 1,823 LUT, 1,512 FF, 21 block RAM, no duplicate-input carries (Quartz:
  1,528 LUT, 1,180 FF, 10). No restructure was needed.
  HD HDMI pin-skew reading at seed 1 (one route, 82.8 MHz): HSYNC +0.11 ns, data -2.96 .. -1.16. No sweep.

Verification
  Whole-number model .spar_work/model.py (the RTL's arithmetic, line by line). GHDL sims against it, all three
  channels, 0 differing pixels in every one: defaults at 1080p; Flat + Extrude + Opposite with every knob moved;
  1080i (two steps a line) with Tint 50 %, Dark and the lamp moved; NTSC 720 x 480i with Opposite; 720p; 576p with
  Extrude and Tint 0. Sync latency measured 28 / 28 (.sdk_switch_work/tools/measure.sh).
  Model renders of one frame at 1080p, 1080i, 720p, 480p, 480i and 576i show the same picture
  (.spar_work/out/res_sheet.jpg; crystal share 41-45 % on all six).
  Steadiness: two frames of the first test scene with different camera noise (sigma 0.012 in RGB): 0.78 % of
  pixels change by more than 0.12 and none by more than 0.30 (the page's float sketch: 1.5 %).
  Osc source checked by one sim (it draws; not modelled).
  Tools: .spar_work/look.py (model renders on the round-15 scenes, "steady" = the noise figure), res.py, cmp.py,
  sim.sh, synth.sh.

Differences from the concept page
  - S9 is new: Colour True / Opposite. The page listed no S9.
  - Tint at 0 % gives Quartz's gold and blue face tints, but the brightness is still the tip's own (carried luma
    x light x fade); it is not Quartz's height shading. Tint moves in 16 steps.
  - The carried colour is 6 bits a channel (steps of 16 in 10-bit video) and is the colour of ONE camera pixel,
    so a crystal is made of one-pixel streaks, as in the sketch. Carried chroma alternates U and V by pixel and
    is then smoothed by the [1 2 1], as Quartz's tint is.
  - No automatic level stretch and no average with the line above (the sketch had both): luma is used as it
    comes, so a dim scene grows fewer crystals than the page's third picture unless Floor is lowered.
  - The camera shows only where a pixel is its own tip (the sketch's rule). Quartz also shows it wherever it is
    brighter than the crystal; here that broke up the shaded faces.
  - The whole output, camera picture included, is drawn toward black (x 13/16, white about 775), as in Quartz.
  - Size: 3,922 cells and 21 block RAMs on HD Analog (the page estimated about 4,200 and 18): the line is one
    32-bit word (16), and the seed colour needs its own short ring (2).

Resolution
  Same picture on every format by construction (see Engine). Known small differences: the seed box is 8 pixels at
  1080 and 720 and 4 at SD; the colour streaks, the output [1 2 1] and the chroma's two-pixel step are in real
  pixels, so a streak is about 2.7 times wider on the screen at SD than at 1080.

Not yet known (needs hardware)
  - Streak shimmer: each column of a crystal carries one camera pixel's colour, taken raw, so camera noise
    (chroma noise above all) will make the streaks shimmer from field to field. The lever is to take the seed
    colour from a short box (the luma box already exists; boxed luma tested equal in the model, 0.74 %).
  - Whether noise in real camera highlights starts thin competing crystals (Quartz's open question; the margin and
    the 8-pixel box are the levers, a 2-line average the next one, 4 block RAM).
  - Whether one-pixel streaks and crisp face edges bar on HD HDMI: the conditioning that fixed damier is built in;
    the next lever is a wider chroma filter (wrinkle).
  - HD HDMI HSYNC margin is small (+0.11 ns at seed 1).
  - The gold and blue of Tint 0 % are generated colours: right only on hardware (U/V swap).
