COMPOUND (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  The picture through the eye of a fly: rows of six-sided (or square) lenses. At the bottom of the slider each lens shows its own small piece of the
  picture, so the picture still holds together; pushed up, every lens takes in more and more, until each holds the whole picture. A wave of zooming
  runs over the eye all the time, and the glass has a beetle's colours, a rim and a small bright spot.

Controls
  K1 Lenses           4 to 22 lenses down the screen, square law; it grows smoothly (default 38 %)
  K2 Wave             how much the wave (about one wave from the middle to the side, 0.12 to 3.8 rad/s) adds to or takes from
                      each lens's zoom (default 35 %)
  K3 Lens Curve       how much more a lens takes in towards its rim: 1 + k r r, k up to 1.9 (default 40 %)
  K4 Beetle Colours   a rainbow over the eye and inside each lens, turning slowly; it also lifts the blacks a little (default 30
                      %)
  K5 Rims             the rim's width, the roundness of the light and the bright spot (default 45 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Lens Shape       Six-Sided / Square
  S8 Picture          Upright / Upside Down
  S9 Strengths        All Alike / Three: each lens is one of three strengths
  S10 Rim             Black / Silver rims
  S11 Source          Video / Osc (the test sheet)
  P12 Zoom Out        a lens takes in its own piece of the picture at 0 and 1500 units (more than the picture's height) at 100
                      %, with a power of 2.3; the lenses' middles draw together to a quarter (default 60 %)
  Presets: Init, Beetle, Whole Picture, Television Wall, Silver Net, First Facets

Engine (one latency in every mode: processing_delay_clks 52)
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  lenses     one counter along the line in lens widths. Two rows of lenses mesh; the nearer middle wins (six-sided cells from two compares). Place in the lens times its magnification times
             the bent glass (1 + k r r), added to the lens's own place in the picture
  wave       the distance squared from the wave's middle by a running sum along the line; every lens keeps the value it had at its left edge
  tables     magnification over wave phase and lens class, light and tint of the beetle colours over their phase: both in block RAM, written by the processor, one entry of each a line
  glass      the place in the lens once more, from a second counter that starts later, so it need not be carried along beside the picture
  processor  749 of 768 words. A line 810 clocks on average, 860 at most, of 858 at NTSC; it catches up

Learned here
  - A value needed again thirty stages later is cheaper from a second counter started later than carried in flip-flops (about 250 cells here).
  - Tables that the processor writes one entry a line follow the controls within a quarter of a second and cost nothing at the pixel.
  - In the processor a shift right is a rounded product: a negative number can come out one off. Never address a table with it.
  - The rim is drawn as paint under the lens's light, not as light of its own: one multiply for both.
  - The first build hung in the router, three seeds of 300 s each on HD Analog: squares of the lens place put one wire on both inputs of an adder
    (four times). The compiler now makes squares from half the rows and never lets that happen; it also saved 120 cells.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      89.21    6,864   27
  SD Analog      82.77    7,037   28
  HD HDMI        84.98    6,875   27
  SD HDMI        81.68    6,925   30
  HD Dual        85.14    6,976   28
  SD Dual        80.41    7,121   31
  HD Standalone  89.23    6,762   27
  SD Standalone  88.79    6,918   30
  HD HDMI pin reading: HSYNC 0.55 ns before the clock, data 2.54 ns before to 1.05 ns before it (one reading, no sweep).
  SD Standalone took 415 s: its first seed ran into the 300 s limit (the known stall of the core's own sync generator) and the stock fallback finished
  on the next one. It is not a property of this program.

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The picture comes from a store of 128 x 128 points (sketch: 160 x 90).
  - At the bottom of the slider the sketch faded to the live picture. Here 0 % shows the stored picture cut into facets, each a little out of
    place.
  - The lenses' own places in the picture follow the slider alone (sketch: also the wave and the three strengths).
  - Rings of the zooming wave get closer outwards, because the wave runs over the distance squared.
  - The three strengths come from a fixed pattern of thirty-two lenses.
  - Rims have a hard edge with one step between; the bright spot is an oval.

Checked in simulation
  Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; the processor on the simulated
  chip against its emulator, word by word, in all presets at NTSC (0 differences); no overflow in any preset. Long runs: 1,500 fields of the processor
  in the emulator, two presets; every phase that goes round does so at a whole period. Not checked: flicker from camera noise (the same store adds
  none in latex and globule), a full-size 1080p picture by eye.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - Whether twenty-two rows of lenses with the slider up shimmer: each lens is then about 48 lines high and holds a whole picture.
