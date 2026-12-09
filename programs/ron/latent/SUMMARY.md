LATENT (programs/ron root)
v0.2.0 built 2026-12-09, not flashed. Concept round 9 (the second "video effect from the year 3000"), approved by
Ron 2026-12-09 ("Give latent a try at building"). Concept page: https://claude.ai/artifact/UBEhXrKKz7JJEfY5fv69WM

History
  v0.1.0  2026-12-09. Flashed the same day. Ron: "Latent looks cool but why at large grain settings does it not
          look like static, it is not random enough. The static on the program cleave looks way more authentic."
  v0.2.0  2026-12-09. Large Grain is now clumps of fine static: above the default Grain a fine layer (dashes a
          quarter of the size) knocks pieces out of the big dashes. Default Grain and below are bit-identical to
          v0.1.0. The hash was not the fault (neighbour correlation 0.00, mean run 2.0 cells): at 24 x 12 pixels the
          plain half-white dashes joined into rows of sliding bars, with no fine detail left anywhere.

What it does
  A picture that is in no frame. Every output frame is plain black and white static. The camera picture only
  decides how the static moves: each grey level of the picture (or each hue) is a rigid sheet of the same static,
  sliding at its own speed and direction. The eye groups what moves together, so the picture is plain to see while
  it runs; pause it, or photograph the screen, and there is only static.

Controls
  K1 Grain     dash size: 2 .. 24 pixels wide at 1080p and half as high, 32 steps (default about 6). Above the
               default the big dashes are broken up by fine ones a quarter of their size, a little at first and a
               quarter of the area from step 29 up, so large Grain is fine static gathered in big clumps
  K2 Code      what sets the motion. Depth: brightness is speed, bright one way and dark the other.
               Compass: brightness is direction, a half turn from dark to bright, one speed.
               Hue: colour is direction round the wheel, its strength is speed, greys stand still.
               Streams: all the static flows one way and brightness is how much of it holds together.
  K3 Levels    2 .. 16 sheets (default 6). In Hue: 4, 8 or 16 directions
  K4 Angle     direction of travel, the full circle
  K5 Speed     bipolar, still inside +-2 % of centre; 240 pixels a second (1080p) at the ends, default about 145
  K6 Depth     camera strength (default 100 %): how far the picture pulls the sheets apart. At 0 all the static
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
  c19-c29   fine layer (v0.2.0): the same sheet coordinates two bits lower (10-bit column and row), each fine row
            with its own start from a small arithmetic hash of the row (x 11, xor-shift 4, x 161; no table), then
            its own three-table chain F1, F2, F3 (the columns and rows above 256 go into the last index)
  c30       the dot = h(0), flipped where three draws agree: the big dash's bit for this quarter of the dash
            (h(6:3)), the fine word's bit 7, and the fine word's top byte under the strength
            (strength = (Grain step - 16) x 20, clamped: 0 up to step 16, full from step 29). Static only; Stars
            are unchanged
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

Build v0.2.0 (stock LZX flow, router1, builder seed 1, no [firmware] seed line)
  config          Fmax (routed)   LC            block RAM
  HD Analog       93.26 MHz       4087 (53 %)   22
  HD HDMI         88.81 MHz       4092          22
  HD Dual         95.81 MHz       4205          23
  HD Standalone   90.04 MHz       4069          22     seed 2 (see below)
  SD Analog       84.60 MHz       4228          23
  SD HDMI         84.85 MHz       4114          25
  SD Dual         92.36 MHz       4305 (56 %)   26
  SD Standalone   90.31 MHz       4198          25
  All 8 pass (HD needs 74.25 MHz). Seven on seed 1 in about 33 s each. HD Standalone took 330 s: its seed 1 route
  stalled and was killed at the stock 300-s limit, and the stock fallback passed it on seed 2. The cause is the
  core's own two self-add carries in sync_out_gen, present in the standalone netlists of every program (dupin on
  the HD Standalone netlist: 2 CARRY I0==I1, both u_core_top.sync_out_gen; the HD HDMI netlist: none). Not pinned:
  a [firmware] seed line would move all eight placements to cure one that the fallback already handles.
  HD HDMI pin-skew reading at seed 1 (one route): HSYNC +0.98 ns, data -2.37 .. -0.71. No sweep.
  v0.1.0 for the record: all 8 on seed 1, HD 85.7 - 97.8 MHz, 3,899 - 4,128 LC, 19 - 23 block RAM, HSYNC +0.33.

Fit
  Rated Tight on the concept page (new engine); came in Safe. Standalone probe before the build: 1,828 LUT, 1,523
  flip-flops, 19 block RAM for the program. No restructuring was needed.
  v0.2.0 probe: 1,935 LUT, 1,636 flip-flops, 22 block RAM (the fine layer is about 110 LUT, 110 flip-flops, 3 RAM).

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
  v0.2.0 (no stage added): default Grain, both fields: 0 pixels differ from v0.1.0. Top Grain: 23 % of pixels
    changed, 50 % white. Every patch still moves as one piece at top, middle (step 23) and default
    Grain: -5 -3 -1 +1 +3 +5 pixels, match 0.97 - 0.99. The look was chosen from a numpy mock first
    (.latent_work/mock3.py, the same integer arithmetic as the RTL).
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
  Fine layer at top Grain: 6 x 3 pixels at 1080p, 4 x 2 at 720p, 3 pixels x 1.5 field lines at 1080i. At SD its
  rows are thinner than a line (480i: two thirds of a field line), so there the pieces are single-line dashes 3
  pixels long and they twinkle when the sheets move up or down.

Hardware status: v0.1.0 flashed 2026-12-09 (Ron: looks cool; large Grain not random enough). v0.2.0 not flashed.
  Watch: thick bars on HD HDMI (full-screen moving static is the worst case; the levers are a wider luma filter, a
  lower white than 768, or a larger smallest dash). Boil along outlines from camera noise (a block near a level
  edge changes sheet from field to field). A television's noise reduction or motion smoothing will fight it.
