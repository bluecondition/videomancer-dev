THREADS (programs/ron root)
v0.1.0 built 2026-12-18, not flashed. Concept round 15, from the left-out pile; asked for by Ron in chat
2026-12-17 ("Let's do the approved ones, and also Threads"). Concept page:
https://claude.ai/artifact/7MsqeBBELLUT629FwrDewK. Built from Etalon's source (the complex-line engine).

What it does
  Strands of light hang down the screen wherever the picture is bright. One stored line holds the light as two
  numbers a pixel, a strength and a phase. Weak light fades on every scan line, so camera noise never grows into
  anything. Strong light feeds itself, up to a cap, and holds down the light around it, so light can only live
  as thin separate strands. A strand is lit at a fixed seed pixel when the picture there is bright enough to
  keep it, and it hangs on below for a while after the picture goes dark. The stronger a strand, the faster its
  phase turns; strength is drawn as brightness and phase as hue, so each strand is a string of rainbow beads.
  There is no frame memory.

Differences from the concept page (all of them)
  1. The page's rule (light that pulls itself into strands out of an even glow, gain a little above 1 where the
     picture is bright) was built first as a whole-number model and it reproduced the page still. It was not
     steady: on two noise frames of one still, 12 % (scene a), 39 % (b) and 47 % (d) of the screen changed
     visibly. The strands there come from an instability that amplifies anything, so camera noise picks where
     they stand. A wider or vertically smoothed level, stronger soften, fixed stripes in the gain, stronger
     fixed seeds and a lower pull were all tried; none got it under 9 %.
  2. What was built instead keeps the stored line, the pull (phase turns with strength), spread, soften and
     the look, and changes where gain comes from: a loss everywhere at small light, a bleach term that turns
     it into gain once the light is strong, a cap, a "crowd" term (strength summed over the 24 pixels around)
     that stops lit areas filling in, and fixed seed pixels. Same measure at the defaults: 1.1 % (a), 10.7 %
     (b), 0.2 % (d); what still changes is single strands at the edge of a lit area going on or off.
  3. So the picture is not the page's tangle of crossing threads with a violet haze over an even glow. It is
     separate, nearly upright strands on black, beaded with colour. The subject reads better than on the page:
     lit areas have crisp outlines and dark areas stay black.
  4. The page's Feed and Loss became Floor and Hang; Density, Flow, Seeds and Drift are new. Pull is still the
     headline.
  5. The pull's angle is a piecewise approximation of K x strength^2 (up to 11 % low between octave
     boundaries) so it needs no table; the first line of a field is black, not a lamp.

Controls
  K1 Density  how many seed pixels: a few separate strands (0 %) .. a full curtain (100 %); default 30 %
              (one seed in 16 pixels at 1080p)
  K2 Floor    how bright the picture must be to light a strand: everything (0 %) .. only the highlights
              (100 %); default 58 %
  K3 Spread   how far the light walks sideways each line: hair-thin strands, then four widths (default the
              first width)
  K4 Hang     how far a strand hangs below what lit it: about 35 lines (0 %) .. to the bottom of the screen
              (100 %); default 61 % (about 75 lines at 1080p)
  K5 Flow     the seeds' phase turns by itself, so the colours run along the strands: still at 0, about 2.4
              turns a second at 100 %; default 11 %
  K6 Camera   camera strength (default 100 %; at 0 % every strand is lit, whatever the picture)
  S7 Colour   Colour / White
  S8 Seeds    Scatter (seeds at uneven gaps, colours in a diagonal weave) / Even (even gaps: the colours line
              up into level bands across each lit shape)
  S9 Fed by   Bright / Dark (which end of the picture lights strands)
  S10 Drift   Still / Slide (the seeds walk sideways a pixel a field, so the curtain slides across the picture)
  S11 Source  Video / Osc (two sets of crossing diagonal bands that drift: a lattice of lit diamonds, each
              with its strands hanging below it)
  P12 Pull    how hard the light's own strength turns its phase (headline; default 67 %): long washes of
              colour down broad feathers at 0 % .. fine beads in a herringbone at 100 %
  Presets: Init, Feathers, Bead Curtain, Harp, Rain, White Fringe, Shadow Weave, Full Curtain.

Engine (one latency in every mode: processing_delay_clks 32, measured 32 / 32)
  "cN" = N clocks after the generated avid, which is 4 clocks after data_in. ONE = 4096; angles are 14 bits a
  turn; every shift right rounds to nearest unless it says floor.
  c1-c2     the stored line r_w (2048 x 32: R & I, 16-bit signed), read for the pixel at c0; one write
  c3-c6     strength = larger half + max(smaller / 2 - larger / 8, 0)
  c7-c8     the place of its leading one and the six bits below it; held four clocks (the crowd box needs
            the strength of the 11 pixels ahead)
  c13-c14   pull: S = 512 (place - 8) + 8 x bits + Pull, angle = (256 + S mod 256) << (S / 256 - 8),
            0 .. 2047 (at most 1/8 turn a line), nothing under strength 256
  c2-c12    the picture: luma boxed over 8 pixels (the pixel and the 7 after it), 0 .. 876 above black (Dark:
            below white), x Camera (0 .. 197) >> 10, taken from the floor constant, held to 6 .. Hang, x what
            one line does on this timing
  c13       bleach and cap from a5 = strength >> 5: clip(a5 - 160, 0, 127) - clip(a5 - 32, 0, 40)
  c7-c20    crowd: strength >> 7 (63 at most) as a running sum over 24 pixels (16 at 720p, 12 on SD), in
            less the one a box width back from a block-RAM ring, x 1.25 >> 2 .. 5; the sum is cleared whenever
            the line has been dark for a box width
  c21       gain wq = 880 + F x (picture - bleach + cap) - crowd, held to 512 .. 1023 (of 1024; 880 takes
            out the rotator's 1.16442)
  c14-c21   turn back by the angle: seven shift-and-add steps on the light as read (out of a 2-RAM ring);
            no quadrant swap, the angle is under 1/8 turn
  c22-c24   x wq in two halves, >> 10 rounded; + the seed: a counter steps by 1265 (Scatter) or by Density
            (Even) per pixel, a seed pixel is where it is under Density; the seed is added where the picture's
            loss is under 32 and both halves are within +-2048; four phases (the counter's two low bits)
  c24-c45   spread: Etalon's symmetric step at reach 1, 2 or 4; the half that waits rides three block-RAM rings
  c46-c49   soften at reach 1: 1/16 (1/8 at 1080i, 1/32 at 576p / 480p)
  c50       store (no clamp: the cap keeps the light under 8,100 in every model run); a field's first line
            stores no light
  c13-c19   display, from the line as read: strength -> 256 x 16 ROM (luma / 2 + 32, chroma scale: a linear
            glow with a knee, gamma 0.8), the two halves over the strength -> the two chroma signals
  c20-c28   [1 2 1] on Y, [1 2 2 2 2 2 2 2 1] / 16 on U and V; gate; U and V swapped at the gate
  Vertical blanking: controls latched (K1 and K3 with a 4-count hold), constants made one small step a clock;
  the seed vector turns Flow / 32 steps of 1/128 radian (p -= q >> 7, q += p >> 7).
  Generated parity-locked avid (aurora / cubist); syncs through a block-RAM ring.

Whole-number model and sims
  .threads_work/model.py (+ cx.py) is the RTL's arithmetic line by line. GHDL image sims at --decimation 1,
  compared with it pixel for pixel (Y, U, V):
    480p   defaults                                                          0 of 345,600
    480p   White, Camera 50 %, Spread 0, Pull 0, Density 100 %, Hang 0       0 of 345,600
    720p   Pull 100 %, Density 68 %, Spread 100 %, Even, Slide               0 of 921,600
    480i   Hang 100 %, Dark, Flow 39 %, Floor 29 %                           0 of 345,600 (two fields)
    1080p  defaults, Slide                                                   0 of 2,073,600
    1080i  Pull 29 %, Density 50 %, Even, Spread 59 %                        0 of 2,073,600 (two fields)
  The Osc source was simmed once at 480p and looked at, not compared (the model has no Osc).
  First sim matched. Steadiness (share of the screen changing by more than 0.12 between two noise frames of
  one still, sigma 0.012): defaults 1.1 % / 10.7 % / 0.2 % (scenes a / b / d); Pull 100 % 4.5 / 14.7 / 0.7;
  Pull 0 0.4 / 2.8 / 0.4; Density 100 % 5.6 / 16.1 / 0.9.

Build (stock LZX flow, router1, builder seed 1, no [firmware] seed, no fallback)
  Config          Fmax (routed)   LC             EBR
  HD Analog       92.11 MHz       6,362 (83 %)   24
  SD Analog       91.28 MHz       6,503 (85 %)   25
  HD HDMI         86.01 MHz       6,368 (83 %)   24
  SD HDMI         86.01 MHz       6,388 (83 %)   27
  HD Dual         86.01 MHz       6,484 (84 %)   25
  SD Dual         90.42 MHz       6,577 (86 %)   28
  HD Standalone   86.01 MHz       6,380 (83 %)   24
  SD Standalone   83.06 MHz       6,499 (85 %)   27
  Standalone probe before the build: 3,587 LUT + 3,065 FF (sum 6,652), 24 block RAMs, no emulated
  transparency, no duplicate-input carries. HD HDMI pin skew at seed 1: HSYNC +1.04 ns (positive). The critical
  path is the gain multiply (five add rows in one stage).

Fit notes (against Etalon's 6,855 LC)
  16-bit halves in the chain; the gain folded into the rotator's gain correction as one 10-bit multiply; no
  quadrant stage; no lamp mix; the display taken from the read side (one ring serves rotator and display);
  the spread's waiting halves in three block-RAM rings; an 8-pixel level box at every timing; no angle
  multiply; the pull's log and power done with shifts, no tables.

SD, 720p and interlace
  The same picture at every timing, with these differences: on SD a strand cannot be thinner than a pixel or
  two, so strands are thicker against the screen and their colour is weaker (the chroma filter is nine pixels
  wide: model U / V span 310 .. 745 at 480p against 189 .. 802 at 1080p); the crowd box is 12 pixels on SD
  (1.7 % of the width) against 24 at 1080 (1.25 %), so a full curtain has fewer strands across; what one line
  does is scaled by 2 or 4 where the exact factor is 1.9 to 4.5, so tails run 5 to 15 % long at 576 and 480.
  Each field of an interlaced timing is its own run down the screen.

Open hardware risks
  - Not flashed. Thin bright strands are pixel-rate edges in motion: the output filters are built in, but
    HD HDMI bars are possible; luma tops out near 600, chroma about +-310.
  - Strands at the edge of a lit area can go on and off from field to field with camera noise (the model's
    1 to 11 % at the defaults). If that reads as flicker, lower Density or raise Hang.
  - With a moving camera every strand is relit from the top each field; how that reads in motion is unknown.
  - The first 10 to 20 lines under any bright edge are dark while its strands light.
  - SD Dual uses 28 of 32 block RAMs.
  - Flow at 100 % cycles the colours about 2.4 times a second.

Files
  threads.vhd, threads.toml; .threads_work/: model.py, cx.py, gen.py (display ROM), cmp.py, look.py, steady.py,
  diffmap.py, sim.sh, synth.sh; proto.py / proto2.py (the page's rule), proto3.py (the strand rule).
