LATENT (programs/ron root)
v0.3.0 built 2026-12-09, not flashed. Concept round 9 (the second "video effect from the year 3000"), approved by
Ron 2026-12-09 ("Give latent a try at building"). Concept page: https://claude.ai/artifact/UBEhXrKKz7JJEfY5fv69WM

v1.1.0, 2026-12-31: approved changes of the published-set review
  Levels in Hue: 4 directions below a quarter of the knob, 8 to two thirds, 16 above (s_km2 0-3 / 4-9 / 10-14, state
    machine of the class offsets). Before, 16 came at 40 % and the rest of the knob was dead. The preset Colour
    Wheel has K3 at 820 and keeps its 16 directions; the other three codes are as before.
  K2 at the bottom: 0 .. 3 now give Depth (they gave Compass, Hue, Streams). The default is the first choice, so
    the label-number decode (s_code) could go.
  K6 is called Camera on the panel; it did the same job as Depth and does so still.
  The speed was the same on every format already.
  Checked at 720p: power-up, Colour Wheel, K2 at 0, 3 and 1023, and the three Hue steps against the settings that
    gave them before: not one pixel differs. 1080p30 and 480i: power-up and Colour Wheel likewise.
  Build: 4,182 cells, 22 block RAM on HD Analog, 95.8 MHz (seed 1), 86.2 MHz (seed 2). Latency 36.

History
  v0.1.0  2026-12-09. Flashed the same day. Ron: "Latent looks cool but why at large grain settings does it not
          look like static, it is not random enough. The static on the program cleave looks way more authentic."
  v0.2.0  2026-12-09. Above the default Grain a fine layer (dashes a quarter of the size) knocked pieces out of the
          big dashes (a quarter of the area at the top). Flashed the same day. Ron: "still doesn't look correct,
          there are too many solid black areas" "and solid white areas, not very static looking except at very
          low grain settings."
  v0.3.0  2026-12-09. Static at four sizes at once, at every Grain setting: the dash, its quarters, a fine dash a
          quarter of the size and that one's quarters. Each finer size flips the dot by chance, the chance set by
          how big its cells are in real pixels, so there is always random detail 2 to 4 pixels wide and Grain
          sets how far up the clumps go. Below Grain step 7 (3.4 pixels) nothing changed. Measured on a still
          (.latent_work/mock5.py): the share of 12 x 6 pixel windows that are one solid colour was 2 % at the old
          default and 58 % at the old top; it is now under 0.1 % at every step (Cleave's 4-pixel static: 1 %).
          The hash was never the fault (neighbour correlation 0.00): plain half-white dashes of any size above
          about 4 pixels join into solid bars, and a sheet that slides a few pixels a field lets the eye follow
          them.

What it does
  A picture that is in no frame. Every output frame is plain black and white static. The camera picture only
  decides how the static moves: each grey level of the picture (or each hue) is a rigid sheet of the same static,
  sliding at its own speed and direction. The eye groups what moves together, so the picture is plain to see while
  it runs; pause it, or photograph the screen, and there is only static.

Controls
  K1 Grain     how far up the clumps go: 2 .. 24 pixels wide at 1080p and half as high, 32 steps (default about
               6). The finest detail stays 2 to 4 pixels at every setting, so low Grain is even fine static and
               high Grain is the same fine static gathered in clumps of several sizes
  K2 Code      what sets the motion. Depth: brightness is speed, bright one way and dark the other.
               Compass: brightness is direction, a half turn from dark to bright, one speed.
               Hue: colour is direction round the wheel, its strength is speed, greys stand still.
               Streams: all the static flows one way and brightness is how much of it holds together.
  K3 Levels    2 .. 16 sheets (default 6). In Hue: 4, 8 or 16 directions,
               a third of the knob each (v1.1.0)
  K4 Angle     direction of travel, the full circle
  K5 Speed     bipolar, still inside +-2 % of centre; 240 pixels a second (1080p) at the ends, default about 145
  K6 Camera    camera strength (default 100 %): how far the picture pulls the sheets apart. At 0 all the static
               drifts together and there is no picture
  S7 Motion    Drift / Rock (the speed swings as a cosine, so every sheet rocks about its place)
  S8 Dots      Static / Stars (8 % bright points in four brightnesses on black)
  S9 Colour    Blind / Tinted (the camera's colour stays under the dashes; dark dashes lift, light ones drop)
  S10 Way      Fore / Back (bright and dark exchange; Hue flows the opposite way)
  S11 Source   Video / Osc (two sets of slow diagonal bands with colour)
  P12 Vanish   how much of the picture leaves the frame: 0 = camera under a moving grain, 100 % = static only
               (headline; default 100 %)

Engine (one latency in every mode: processing_delay_clks 36, measured 36 / 36)
  "cN" = the register that holds pixel k N clocks after data_in.
  c1-c2     input latch (U/V swapped in, swapped back at the output), Osc
  c3-c4     soft picture: box of 4 pixels (2 at SD) on Y, U, V, then (line above + this line) / 2 kept in block RAM
  c5-c8     class of the soft picture: grey -> level through a 256-entry table, or hue -> 16 sectors (signs,
            larger / smaller, one 2.5 : 1 compare) x 4 strengths
  c14-c16   block grid: dash-sized blocks on a screen-fixed grid, each block row starting at its own place. A
            block's class is latched at its first pixel; the block row's first line writes it to block RAM and
            the row's other lines read it back
  c16-c18   class -> offset x, offset y, coherence (64 x 48 bits)
  c18-c22   dash coordinates: pixel position x 1/size from accumulators, less the sheet's offset; each row of
            dashes adds its own start (table by row)
  c22-c29   hash of (column, row) through three 256-entry tables in block RAM:
              a = T1[column];  (u, w) = T2[a xor row];  h = T3[u xor rot3(row) xor (riding ? 0 : field seed)]
            w against the class's coherence is the "riding" draw (Streams); h gives the dot, the star draw and
            the star brightness
  c19-c29   fine layer: the same sheet coordinates two bits lower (10-bit column and row), each fine row with
            its own start from a small arithmetic hash of the row (x 11, xor-shift 4, x 161; no table), then its
            own three-table chain F1, F2, F3 (the columns and rows above 256 go into the last index)
  c30       the dot = h(0), flipped once for each of three finer layers whose 3-bit draw is under its strength:
              quarters of the dash        draw = three bits of h chosen by the quarter (h(12:1))
              the fine dash               draw = top three bits of the fine word
              quarters of the fine dash   draw = three bits of the fine word chosen by the quarter
            Strengths (0, 1 or 2 eighths) are set once a field from the layer's cell width in real pixels: off
            under 1.7 pixels, 1/8 to 2.2, 2/8 to 4.1 (the layer that reads as the static), 1/8 above (a clump
            inside bigger clumps). In Grain steps a = step - 0 / 5 / 9 (1080 / 720 / SD):
              quarters 0 below 7, 1 to 9, 2 to 17, 1 above; fine dash 0 below 15, 1 to 17, 2 to 25, 1 above;
              fine quarters 0 below 24, 1 to 26, 2 above.
            Static only; Stars are unchanged
  c28-c33   mix: (luma - black) x (1 - Vanish) + level of this dot (five per-field levels), clamp 64 .. 940
  c31-c35   chroma x gain on one multiplier, U on even pixels and V on odd
  c34-c35   luma [1 2 1] / 4 (HD HDMI conditioning; white is 768)
  c36       blanking gate
  Once a field (starts when there has been no active video for 1024 clocks, about 1,500 clocks; Hue about 5,000):
    knobs latched (Grain, Code and Levels hold inside +-3 counts); dash size and speed scales from a table by
    timing ID; speed x cosine of the Rock phase; then for every class
        size = A + B x class value,  direction = Angle (+ class value x Depth x a quarter turn in Compass,
        + the hue sector's angle x Depth in Hue),  offset += size x (cos, 2 sin)
    on one 17 x 12 serial multiplier, sine and class-value tables in block RAM; last, the grey -> level table is
    refilled between the field's darkest and brightest (eased by a quarter a field) by a divide-free stepper.
  Grain and speed are in 1080-line units and the speed is scaled by the field rate, so the static has the same
  texture and pace on every timing.

Block RAM (22 on the HD Analog line, emulate_transparency 0)
  soft picture 512 x 24 (3), block hold 1024 x 8 (2), level table (1), offsets 64 x 48 (3), hash tables (3), fine
  hash tables (3), row starts (1), sine + class values 512 x 8 (1), scales 512 x 16 (2), luma + sync ring (1),
  chroma ring (2).

Build v0.3.0 (stock LZX flow, router1, builder seed 1, no [firmware] seed line)
  config          Fmax (routed)   LC            block RAM
  HD Analog       88.75 MHz       4200 (55 %)   22
  HD HDMI         90.60 MHz       4194          22
  HD Dual         99.58 MHz       4301          23
  HD Standalone   86.07 MHz       4182          22
  SD Analog       87.40 MHz       4332          23
  SD HDMI         84.60 MHz       4228          25
  SD Dual         90.56 MHz       4416 (58 %)   26
  SD Standalone   85.11 MHz       4310          25
  All 8 pass on seed 1 at the first attempt (HD needs 74.25 MHz), about 34 s a config.
  HD HDMI pin-skew reading at seed 1 (one route): HSYNC +1.12 ns, data -2.69 .. -1.20. No sweep.
  Earlier builds for the record:
    v0.1.0  all 8 on seed 1, HD 85.7 - 97.8 MHz, 3,899 - 4,128 LC, 19 - 23 block RAM, HSYNC +0.33.
    v0.2.0  HD 88.8 - 95.8 MHz, 4,069 - 4,305 LC, 22 - 26 block RAM, HSYNC +0.98. HD Standalone's seed 1 route
            stalled (killed at the stock 300-s limit) and the stock fallback passed it on seed 2. The cause is the
            core's own two self-add carries in sync_out_gen, present in the standalone netlists of every program
            (dupin: 2 CARRY I0==I1, both u_core_top.sync_out_gen; the HD HDMI netlist: none). v0.3.0's placement
            does not hit it.

Fit
  Rated Tight on the concept page (new engine); came in Safe. Standalone probe before the build: 1,828 LUT, 1,523
  flip-flops, 19 block RAM for the program. No restructuring was needed.
  v0.2.0 probe: 1,935 LUT, 1,636 flip-flops, 22 block RAM (the fine layer is about 110 LUT, 110 flip-flops, 3 RAM).
  v0.3.0 probe: 1,968 LUT, 22 block RAM.

Verification (GHDL image sims, .latent_work; functional, not a bit-exact model)
  A frame at Vanish 100 % against the picture it came from: r = 0.000 pixel by pixel.
  Motion measured between two fields (block matching) against the picture: r = 0.96 (patches), 0.93 (bear).
  Per patch of a test chart, two fields apart, every patch moves as one rigid piece (match 0.9 - 1.0):
    Depth, six levels: -5 -3 -1 +1 +3 +5 pixels; Angle a quarter turn: the same, vertical
    Way Back: reversed.  Depth 0: every patch +2.  Speed centre: frames identical
    Compass: up, up-right, right, right, down-right, down
    Hue: grey patches exactly still; red, green, blue, yellow, magenta, cyan in six directions, opposites opposite
    Streams: all +5; match rises 0.10 .. 0.94 from the darkest patch to the brightest
    Stars: 6 % points, luma to 752.  Tinted: luma 256 .. 704, chroma passes.  Vanish 0: picture +-96 grain
    720p, NTSC and 1080i sims: same behaviour
  Latency tool: hsync 36, vsync 36.
  v0.3.0 (no stage added; latency unchanged): frozen frames (Speed centre, every sheet at offset 0) against the
    integer model in .latent_work/mock5.py, compared by .latent_work/cmp5.py after the [1 2 1] filter: 0 pixels
    differ at Grain steps 9, 14, 22 and 31 (1080p timing), at step 31 on 720p, and at step 31 on NTSC.
    Every patch still moves as one piece at top and default Grain: -5 -3 -1 +1 +3 +5 pixels, match 0.93 - 0.99.
    A fast sheet now matches its own previous field in place at only 0.1 - 0.3 (v0.2.0 top: 0.45), which is what
    reads as static.
  Found on the way: the first-field brightness lock accepted the power-up reading (fixed, it now needs a real
  range), and a simulation-only fault (a read-modify-write RAM with no start value stays undefined).
  Not verified: hue directions against real colours (sims show U/V unswapped), anything at full 1080p raster.

Differences from the concept page
  Tinted     the camera's colour is a wash under all dashes (dark dashes lifted, light ones lowered), not colour on
             the white dots only. This avoids pixel-rate chroma swings (the HD HDMI bars case) and two multipliers
  Hue        4, 8 or 16 directions (not 4, 6, 8 .. 16)
  Rock       swings about 25 pixels at full Speed (page: 18) because the speed, not the place, follows the cosine
  Grain      32 steps; the dash is "about" its size (position x 1/size), so sizes between whole pixels exist
  Compass / Streams run at the full speed (page: 0.8 of it)
  Smoothing  box of 4 along the line and a running average down the screen (page: 9 x 3 box)
  Stars      a star halves the camera under it (page: 0.4 .. 0.67 by brightness)
  Vanish 0   the grain is +-96 codes (11 %); the page had +-11 % as well, but the camera is also softened by the
             [1 2 1] output filter at every setting

Resolution
  Grain, speed and the Osc are in 1080-line units. The picture is made of dashes, though: SD has about a sixth as
  many as 1080p, so at SD the picture the motion carries has about a third of the detail each way; 720p two thirds.
  SD's finest dash is 2 SD pixels (about 4.5 at 1080p scale). On interlaced timings a dash is whole field lines
  high. The soft picture is 480 samples wide at 1080p, 320 at 720p, 360 at SD.
  The finer layers switch on by their size in real pixels, so each timing keeps 2 to 4 pixel detail: at 1080p all
  three are in use by the top of the knob, at 720p the last one only reaches 1/8, at SD the fine quarters never
  switch on and the clumps top out at 12 SD pixels. On interlaced and SD timings the finest rows are thinner than
  a field line, so there the smallest pieces are single-line dashes and they twinkle when the sheets move up or
  down.

Hardware status: v0.1.0 and v0.2.0 flashed 2026-12-09 (Ron: looks cool; not static-looking above very low Grain,
  solid black and white areas). v0.3.0 not flashed.
  Watch: thick bars on HD HDMI (full-screen moving static is the worst case; the levers are a wider luma filter, a
  lower white than 768, or a larger smallest dash). Boil along outlines from camera noise (a block near a level
  edge changes sheet from field to field). A television's noise reduction or motion smoothing will fight it.


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 95.76, SD Analog 88.36, HD HDMI 87.50, SD HDMI 82.69, HD Dual 98.81, SD Dual 91.31, HD Standalone 90.43, SD Standalone 93.52; HD HDMI HSYNC -0.22 ns.