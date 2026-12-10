LIGHTCONE (programs/ron root)
v0.1.0 built 2026-12-10, not flashed. Concept round 10 ("year 3000" effects), chosen by Ron 2026-12-09
("Try to build Lightcone and Quartz"). Concept page: https://claude.ai/artifact/HJdm62yA6JKBVhcczzyXUC

What it does
  The screen is a spacetime diagram. One stored line is a vibrating string and every scan line is its next
  instant: light plucked at the top edge crosses the screen on 45-degree rays and weaves a diamond lattice. The
  camera picture is the medium. Bright is heavy, and a heavy string cannot hold still, so the subject rings in
  bands that follow its shape, bends the rays and leaves gold or blue blocks below it. Warm = crest, cool =
  trough. The camera picture itself is never shown. No frame memory: the string starts again at the top of every
  field, so a still camera gives a perfectly still picture.

Controls
  K1 Pluck    how many plucks across the top: about 6 .. 64 (default about 20)
  K2 Edges    how hard the picture's edges pluck the string as the scan passes them (default 0; with it the loss
              rises in four steps so the string does not fill up)
  K3 Lattice  pluck height: a faint weave .. gold, black and blue diamonds (default 22 %)
  K4 Vacuum   mass everywhere, picture or not: the whole lattice rings in level bands (default 0)
  K5 Drift    the plucks slide sideways, either way; still at the centre; top about 1.8 lattice periods a second
  K6 Camera   camera strength: scales what the picture does to the string, Mass and Edges (default 100 %)
  S7 Look     Glow / Ink (Ink: full brightness or black, no shading)
  S8 Walls    Soft / Mirror (Mirror: the picture above a threshold is one wall mass, which reflects)
  S9 Colour   Warm-Cool / White
  S10 Heavy   Bright / Dark
  S11 Source  Video / Osc (two sets of slow diagonal bands)
  P12 Mass    how heavy the picture makes the string: a perfect lattice (0 %) .. the subject rings in bands about
              19 lines apart (100 %; headline, default 60 %). In Mirror it sets how much of the picture is wall.

Engine (one latency in every mode: processing_delay_clks 36)
  "cN" = the register that holds pixel k N clocks after data_in.
  c1-c2     input latch (luma only), Osc
  c3-c9     level: luma boxed over 8 pixels (the middle four at SD), black outside the line; centred 3.5 pixels
            back, so it is used as the level of the pixel 4 behind
  c10-c12   above black (or below white), 8 bits above a fixed floor of 28, averaged with the line above (r_lv);
            the change from the line above is the edge term
  c13-c15   mass = level x depth (13 bits, three rows) + vacuum, clamped to 12 bits (1/16384); Mirror: wall or vacuum
  c11-c14   the string r_w (2048 x 32: u(t) & u(t-1), 16-bit signed), read 14 pixels ahead of the write
  c15-c19   first step (interlaced timings only):
                s    = u(x-1) + u(x+1)                 mirrored at the two ends of the line
                p    = (s x mass + 8192) >> 14         four 3-bit rows, pair sums, final sum
                loss = (s - 2 u(t-1) + dither) >> k    k = 11, or 10 / 9 / 8 as Edges rises
                next = sat16(s - p - u(t-1) - loss)
            on progressive timings this step passes the stored line through and the second step does the work
  c20-c25   second step on the first step's stream, + the edge term; a field's first line is replaced by the still
            field 4096 and a comb of two-pixel plucks of alternating sign (phase accumulator, K1 = its step,
            K5 moves its start once a field); {new, previous} is written back
  c26-c29   (u(x) + u(x-1)) / 2 joins the two interleaved lattices; size through a two-slope curve (1/4 up to
            2048, then 1/16) or Ink's threshold
  c30-c32   tint by sign, 1/64 of the luma: warm (-20, +12), cool (+17, -22); one multiplier, U on even pixels
            and V on odd; black / neutral outside the line
  c33-c36   luma drawn toward black (x 13/16), [1 2 1]/4 on Y, U and V, blanking gate
  The loss acts on the wave's speed, so a plateau stays and only ramps and waves die. Its rounding is dithered
  from a 16-bit shift register restarted every field (without dither a slow ramp is never damped; with plain
  truncation it is driven).
  Mass depth and vacuum are scaled by the timing's line height squared (x 4.125 at 1080, 9.25 at 720, 14.5 at 576,
  21 at 480), pluck spacing by its pixel width, and interlaced timings (480i, 576i, 1080i) take two steps a line.
  Controls are taken once a field in vertical blanking (seven one-add steps); Pluck and Drift hold until the knob
  moves 4 counts.

Block RAM (21 on the HD Analog line, every one no_rw_check, emulate_transparency 0)
  string 2048 x 32 (16), level line 2048 x 8 (4), sync ring (1).

Build (stock LZX flow, router1, builder seed 1, no [firmware] seed line)
  config          Fmax (routed)   LC            block RAM
  HD Analog       89.06 MHz       5044 (66 %)   21
  HD HDMI         79.37 MHz       5045          21
  HD Dual         86.21 MHz       5157          22
  HD Standalone   86.69 MHz       5089          21
  SD Analog       79.19 MHz       5188          22
  SD HDMI         83.93 MHz       5083          24
  SD Dual         83.93 MHz       5264          25
  SD Standalone   82.05 MHz       5236          24
  All 8 on seed 1, first try, about 30 s a config.
  Standalone probe before the build: 2,761 LUT, 2,057 FF, 21 block RAM, no duplicate-input cells (the first probe
  had one: the drift step as `x + x/4` on a sign-extended value; now size and sign are kept apart).
  HD HDMI pin-skew reading at seed 1 (one route): HSYNC +0.21 ns, data -2.79 .. -0.89. No sweep.

Verification
  Whole-number model .lightcone_work/model.py (the RTL's arithmetic, line by line, dither included). GHDL sims
  against it, all three channels, 0 differing pixels in every one: defaults at 1080p; Ink + Mirror + White + Dark
  with every knob moved; 1080i with Edges (two steps a line); NTSC 720 x 480i; 720p with Vacuum; 576p Mirror (the
  state reaches the rails). Sync latency measured 36 / 36.
  The fit check promised on the concept page (does the whole-number string hold): at 1920 x 1080 the state stays
  inside 16 bits at every setting tried, reaching the rails on under 0.2 % of pixels (Mirror) and then only sitting
  there; two fields with different camera noise of 6 levels (10-bit) differ in no band's sign and by 5 - 9 levels
  of luma on average.
  Osc source checked by one sim (it draws; not modelled).

Differences from the concept page
  - The lattice at 0 % Mass is gold on gold (a still field of 4096 with plucks of alternating sign on it), not the
    page's grey diamonds that got brighter down the screen. The page's plucks were all one sign and piled up without
    limit; blue now appears only where the picture has turned the field over.
  - K2 is Edges as an amount, not a three-way Source: the top plucks are always on, and Edges adds the picture's
    edges on top. The page's "edges only" picture (no top line at all) is not available.
  - Added: K3 Lattice, K4 Vacuum, S7 Look, S9 Colour, S10 Heavy. No Hue control: warm = crest, cool = trough.
  - Mirror walls are lighter than the page's sketch (mass 0.048 against 0.20 at 1080 lines) so that the same wall
    fits the multiplier at SD; they still reflect, and the bands inside a wall are about 20 lines apart, not 10.
  - The top of the Mass range is about 1.8 times the page's hero (bands about 19 lines apart on full white), for the
    same reason; the page's hero is near 60 % (the default).
  - The display curve is two straight slopes, not the sketch's gamma, and has no automatic level.
  - K6 scales the camera's level, so it multiplies Mass (and Edges). At its default 100 % it takes nothing away.

Resolution
  Same kind of picture at the same scale on every format (.lightcone_work/out/res_sheet.jpg): lattice pitch, band
  spacing and ray angle match. The exact place of each band does not: a string sampled on a coarser grid takes its
  own course, so SD, 720p and 1080p are different performances of the same picture. The level box is 8 pixels at
  1080 and 720, 4 at SD; plucks are two real pixels wide on every format; the output [1 2 1] is in real pixels.
  At 480 lines the mass of full white stops rising over the top 7 % of P12 (the 12-bit mass is full).

Not yet known (needs hardware)
  - Whether a real camera's noise makes the bands low on the screen boil from field to field (the model says no at
    6 levels of noise; the levers are a longer box and a slower average down the screen, 1 block RAM).
  - Whether Ink's full-swing edges or fine gold / blue alternation bar on HD HDMI; the damier conditioning is built
    in, and a wider chroma filter is the next lever.
  - HD HDMI is the tightest config (79.4 MHz against 74.25).
