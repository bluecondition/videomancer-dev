SHEER (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K4 Colour has 6 named settings (Own, Spectrum, Ember, Ice, Acid, Violet) instead of numbers; it starts on Own as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-22. Concept round 24, from the page's stills and live player.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 7; 0.1.0 had seed 1. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.0 did). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         80.44      7,042  26
  HD HDMI           80.30      7,038  26
  HD Dual           79.10      7,149  27
  HD Standalone     76.55      6,908  26
  SD Analog         78.60      7,178  27
  SD HDMI           83.79      7,062  29
  SD Dual           80.66      7,260  30
  SD Standalone     79.45      7,062  29
  HD HDMI HSYNC pin skew -1.00 ns (good is above about -1.1).

What it does
  Every scan line is a sheet of coloured light, and brightness is depth. As the sheet turns away from you (P12) it
  slides sideways by its depth. Where it bunches up the light glows as a thin crease, where it is stretched it thins
  to a veil, where it folds back over itself the layers add, and where it has slid away there is black. The light
  carries the picture's own colours, or a colour set that follows depth. No frame memory: each line is worked out on
  its own (only the depth is smoothed down the screen), so a still camera with Sway at 0 gives a still picture.

Controls
  K1 Weave    how smooth the depth is, 3 .. 70 px at 1080 (default 49 %): fine wrinkles .. broad soft folds with
              faces still readable
  K2 Pleat    folds pleats into the depth itself, 0 .. 170 px either way, three turns over the range of light
              (default 0)
  K3 Glow     how strongly the light builds up (default 50 %)
  K4 Colour   1 the picture's own, 2 spectrum, 3 ember, 4 ice, 5 acid, 6 violet (2-6 follow depth)
  K5 Sway     speed of a slow rock of +/- 0.07 turn and of the pleats running through the sheets (default 25 %).
              0 stops both. The rock fades out as P12 goes to 0.
  K6 Camera   camera strength (default 100 %). At 0 the picture is one flat grey.
  S7 Near     Bright / Dark: which end of the light is nearest
  S8 Prism    Off / On: Cb slides further than Cr, so colours part at the folds
  S9 Ground   Black / Paper: light on black, or ink on pale paper
  S10 Side    Left / Right: which way the sheets turn
  S11 Source  Video / Osc
  P12 Turn    0 % the plain picture, 16 % the picture in relief, 50 % folded veils (default), 100 % long overlapping
              curtains, up to 310 px either way (headline)
  Presets: Init, Ink in Water, Pleats, Prism, Embers, Just Turned.
  S7 and S10 do exactly the same thing (both turn the slide round, and both On cancel out). That is the page's own
  law: turning the depth over and turning the other way are one move.

Engine (one latency in every mode: processing_delay_clks 24; the picture is one line late)
  Built on the round 24 base (timing, input, Osc, automatic level, output with its [1 2 1] smoothing). A sample is
  2 pixels, a group 4. Colour is kept in 4-pixel bins, light in 2-pixel bins.
  depth     one unit, s += (x - s) k, four times a group: two steps across, two against the line above. Light and
            colour wait in a ring (one block RAM) for exactly as long as the smoothing delays the depth: 4 / k - 4 bins.
            That delay is a whole number of bins and k is worked back from it.
  place     X = x + depth x slide + pleat x sin(3 turns of depth + phase), one 15 x 6 multiplier, four products a group
  light     + light / width where a sample begins and - where it ends, split over two bins; 1 / width from a table.
            Read, add and write back take three clocks, so sums on their way are handed on.
  show      a running sum along the line, then 1 - exp(-z); colour is scaled by the same curve. One line is added up
            while the one before it is shown and cleared.
  p_ctl     once a field: glide (1/8 of the way a field, 1/4 at 24-30 fields a second) and everything worked out from
            the knobs, on one serial multiplier. Its constants share the sine's block RAM.

Bugs found on the way (worth knowing for similar engines)
  - The colour ring is read once for two samples. When K1's delay was odd the pair was (-1, 0), and the line's first
    sample took its colour from blanking: about 8 pixels of random colour at the left end of some 350 lines, different
    every field. The percentages of the steadiness test did not show it. The test that did: the same input every
    field, Sway 0, random blanking, compare whole fields (they must be identical).
  - z x curve rounded up to 1.0 and wrapped: black dots in the brightest creases. The curve is a hair low now.

How it differs from the page
  - Large areas that clip to white (a hat, the sky in Embers) are softer and show more folds than the page's flat white.
  - Pleats run about 20 % faster than on the page, because Sway and Pleat share one phase.
  - Osc is the round 24 base's moving shapes, a different picture from the page's.
  - Turning K1 slowly moves the folds in small steps: up to 0.9 px sideways at 720p, one step for each bin of delay.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle, coarser, since a bin is still 2 pixels.
  1080p25 and 1080i50 are identical to their 60 Hz twins. 720p60 against 720p50, and 1080p24 against 1080p30, differ
  in 0.1 - 0.3 % of samples: at 720p, about 10 pixels at the left end of 211 lines, mostly colour, the same in every
  field. It goes with line lengths that are not a multiple of 4 clocks (1,650 and 2,750). Cause not found.

Checked in simulation (random blanking and random RAM collisions; no hardware)
  - the six stills beside the page's, on the shipped RTL; every knob at 0 / 50 / 100 % and every switch just before
    the edge and timing fixes; 1080p, 720p, 1080i, 480i, 576i, 480p
  - the same input every field: identical fields in 16 cases (K1 over its range, Pleats, Prism, Embers,
    Paper, Turn 100 %; 720p, and Init at 1080p and 480p)
  - camera noise on a still scene, % of the picture changing by more than 0.12 / 0.30 from field to field:
    Init 0.42 / 0.03, Ink in Water 0.34 / 0.02, Pleats 2.66 / 0.38, Prism 0.42 / 0.04, Embers 1.83 / 0.23,
    Just Turned 0.03 / 0.00
  - a hard cut settles in 13 fields, in steps, while the automatic level finds the new scene
  - P12 from 0 upward is smooth
  - timing changes: 0 differing samples against the RTL before them, three settings, Sway running

Only hardware can tell
  - whether the thin moving creases are calm on a real camera, Pleats and Embers most of all
  - thick HD HDMI bars: the base's output smoothing is in, but this program draws sharp moving edges
  - the camera's colour with this placement (a steady wrong tint over everything = the pin-capture problem; try
    another seed)

Build (stock)
  8 of 8, seed 1 on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog        81.63      7,029  26
  HD HDMI          77.51      7,049  26
  HD Dual          78.80      7,142  27
  HD Standalone    83.49      6,926  26
  SD Analog        77.50      7,174  27
  SD HDMI          82.53      7,062  29
  SD Dual          80.89      7,249  30   (30 of 32 block RAMs, the tightest)
  SD Standalone    82.28      7,057  29
  HD HDMI HSYNC pin skew -0.92 ns (good is above about -1.1).
  Other seeds tried by hand: seed 2 passes the four HD configs (76.07 .. 81.41), seed 3 misses HD Standalone (73.64).
  The first full build missed HD HDMI (70.77) and HD Standalone (73.75). Three changes that leave the picture the
  same to the pixel closed it: the control multiplier's operands load every clock (they only count where m_go is 1),
  the light curve's multiplier has its own select flip-flop, and the place multiplier's operand is chosen a clock early.

Review (2026-12-22): stills, sizes and the walking figure in Pleats looked at on the final source; the figure in Init and
the control sheet are from before the last edge and timing fixes.
