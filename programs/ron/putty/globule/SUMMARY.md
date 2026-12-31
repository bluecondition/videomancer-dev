GLOBULE (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  Two to eight blobs of glass rise and sink over the picture, melt together where they meet and part again, like the wax in a lava lamp. In each of
  them the picture stands magnified, bent and turned by the glass; where two melt together the two pictures flow into each other. Light runs round the
  rim, two highlights sit at the top left, a glow at the bottom right, and every blob throws a soft shadow on the picture behind it. Round them stands
  the camera's own picture, in full sharpness.

Controls
  K1 Blobs            two blobs to eight, evenly spread; the next one drifts in from the right as the knob is turned up, and all
                      of them get a little smaller (default 50 %)
  K2 Heat             how fast they rise and sink: 0.08 to 1.25 radians a second, square law; no two keep the same time. They
                      also sway sideways and pulse (default 35 %)
  K3 Bend             how the glass bends the picture: 0 % makes it smaller, 33 % leaves it as it is, 100 % magnifies most
                      (default 80 %)
  K4 Glass Colour     0 %: clear glass. From 2 % on once round the colour wheel: red, yellow, green, cyan, blue, magenta, red.
                      Coloured glass takes half of the picture's own colour away (default 0 %)
  K5 Shine            light on the glass: rim, highlights and glow, from a fifth to full (default 70 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Blobs Are        Lenses / Mirrors: they bend what is behind them, or each one mirrors the whole picture, like a ball of
                      mercury, with half its colour
  S8 Room             Light / Dark: the picture behind the glass is there, or nearly dark (11 %) and without shadows
  S9 Skin             Glass / Soap: solid glass, or thin soap bubbles: they bend nothing, and rainbow bands run over their skins
  S10 Colour Fringes  Off / On: red is bent more than blue, so every edge in the glass gets coloured borders
  S11 Source          Video / Osc (the test sheet)
  P12 Size            how big they are: about 50 to 380 units from middle to rim (a picture is 1,080 units high) (default 52 %)
  Presets: Init, Lava Lamp, Mercury, Upside Down, Gin Fizz, Two Big Ones

Engine (one latency in every mode: processing_delay_clks 68)
  picture    stored whole at 128 x 128 points of 4 bits (a point 15 x 8.4 units), sharpened and dithered when written, straight lines between the points; colour 64 x 32 points. Outside the
             glass the live picture stands in its place; it waits in a ring of 256 pixels in block RAM
  blobs      eight pixels in a row look at the eight blobs, one each. A table (one block RAM, interpolated) says how much a blob counts, by the square of the distance: 3.1 in its middle, 1 at its
             rim, nothing from twice the rim on. The eight numbers of a block are added up, and from block to block it goes on a straight line: where the sum is more than 1 there is glass
  place      the same numbers times the way from the blob's middle, added up the same way: divided by the first sum they would say where in the glass the pixel lies, from the middle (0) to the
             rim (1). There is no divider: the table of the lens has the division in it
  lens       one table of 192 words, written anew by the processor in every blanking (straight pieces between ten corners): how far the picture is moved, by the first sum. The two sums of the
             place times that is the way to the point of the picture that is seen. The mirror and the phase of the soap's rainbow are other fillings of the same table
  fringes    even pixels are moved by a shorter way than odd ones (the table's words take turns). An even pixel carries red, an odd one blue; the difference in brightness between neighbours goes
             into the colour, so that black and white edges get their borders too
  numbers    the blobs' numbers (place across, for the whole field; height, for every line) turn in registers, one word a pixel. They come in through one entry, one after the other
  processor  765 of 768 words. The field part needs about 11,900 clocks (the table alone 5,000), a line 604 of 858

Learned here
  - Weighted sums need no division when the next step is a table: put 1/f into the table and multiply once.
  - The mean of the places in all blobs, each weighted by how much it counts, is smooth everywhere. The sketch took the direction of the steepest
    slope, which has a star-shaped knot between any two blobs.
  - A second highlight costs little when neighbouring pixels take turns and each pixel adds its own finding to its neighbour's.
  - One table, three fillings: lens, mirror and rainbow are the same pipeline with other numbers.
  - Eight big blobs in one row add up to 8.4, not to the 6 I had guessed: a sum's range must be looked for in the worst case, or a hole opens in
    the glass.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      82.96    6,773   28
  SD Analog      80.85    6,965   29
  HD HDMI        82.96    6,794   28
  SD HDMI        80.85    6,850   31
  HD Dual        80.85    6,903   29
  SD Dual        78.84    7,052   32
  HD Standalone  76.27    6,711   28
  SD Standalone  82.96    6,872   31
  HD HDMI pin reading: HSYNC 0.74 ns before the clock, data 2.73 ns before to 1.08 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - Between two blobs the picture flows smoothly from one into the other (sketch: star-shaped knots).
  - A blob's outline is a little rounder where two melt together: its pull ends at twice its size (sketch: reaches everywhere).
  - The blobs drift in one by one as the first knob is turned (sketch: they appear at once and all others jump).
  - Three sizes, always the same for the same blob (sketch: eight sizes, closer together).
  - The picture in the glass is the small stored copy, so it is a little softer than in the sketch.
  - Mirrors have less contrast than in the sketch.

Checked in simulation
  Six presets on moving clips in the exact simulation of the chip, beside the sketch's; every control at 0 / 50 / 100 %, twelve extreme settings and
  six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, five whole pictures at 1080p, 720p, 1080i,
  480p and NTSC, one of them soap: the same but for 0 to 2 pixels in a thousand, on the lines where the store is being written (there a point that is
  read and written at once is taken from its neighbour, on purpose); the processor on the simulated chip against its emulator, word by word, in five
  settings at NTSC (0 differences); no number leaves its range in any preset at 1080p, 720p and NTSC. Camera noise (the same moment with two different
  grains, 17 of 1,023 a pixel): 9.3 to 9.5 in the picture; averaged over 4 x 4 pixels 5.7 becomes 5.1 to 5.2. Long runs: 1,500 fields of the processor
  in the emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - Whether the glass's fine grain (the stored picture's dither, magnified) shows on a big screen.
