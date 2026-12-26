MILLEFLEUR (programs/ron root)
v0.1.0 built 2026-12-26. Ron's request: "the most highly detailed, complex, high resolution, recursive, vibrant, random flower fractal generator -
each piece should look like that of a flower and interlock with the others, but with fractalized zooming, panning and replication ... a variety of
colors and style of flower ... an option of having green flowers, bulbs or stems". Look fixed on a NumPy prototype first (.millefleur_work/proto.py).

What it does
  An endless garden. Flowers on seven grids, each grid twice as fine as the one before, so there are flowers between flowers between flowers: the
  largest up to 1,700 pixels across (of a 1080-line picture), the smallest about a dozen. The largest flower that covers a pixel owns it. The view
  dives in for ever: over one doubling the largest flowers open from the middle until nothing is left of them, the smallest ones sprout out of
  nothing, and then every grid takes the place of the one above it, without a seam. Every flower has its own design, colours, turn and a small shift
  off its place, from a hash of where it stands. Nothing is stored: no picture memory, no list of flowers.

Controls
  K1 Garden    Mixed / Simple / Daisy / Rose / Lotus / Dahlia / Star / Wild: sixteen designs each (petals a whorl 2 .. 28, one of eight petal
               outlines, whorls 1/8 .. 1 octave apart, 1 .. 14 whorls before the heart, four of the sixteen with petals in two colours)
  K2 Density   a place holds a flower with a chance of 16 % .. 100 % (default 60 % of the knob = 67 %)
  K3 Drift     the view pans by up to 180 pixels a second and turns once in 20 seconds at 100 %; nothing at 0 % (default 35 %)
  K4 Speed     the dive: the picture doubles in 1 second at 100 %, in 6.3 seconds at the default 40 %, stands at 0 % (speed = knob squared).
               The flowers' own turn: once in 68 .. 5.5 seconds, half of them twice as fast, half of them the other way round; never still
  K5 Palette   Garden / Rose / Sunset / Ocean / Neon / Gold / Frost / Night: six petal colours, a heart and a leaf colour each, eight shades of each
  K6 Camera    camera strength (default 100 %). The camera's light lights the garden: full from a little over half the range up, down to a sixth at
               black, and in the dark the petals draw back by up to 1.2 octaves so that the leaves take the flower. 0 %: the garden alone
  S7 Mirror    Off / On: four mirrored quarters about the middle (default Off)
  S8 Greenery  On: leaves round every flower, one flower in four a green one (succulents, bulbs, umbels), a stem under the flowers of five sizes.
               Off: the petals' own colour fills the flower, no green flowers, no stems (default On)
  S9 Travel    In / Out (default In)
  S10 Invert   Off / On
  S11 Source   Video / Osc (default Osc: soft shadows that wander over the garden, in which the flowers half close)
  P12 Bloom    the flowers' size: 21 % of their place at 0 % (buds on stems in a dark meadow), 91 % at the default 75 %, all of it at 100 %,
               where the flowers touch (headline)
  Presets: Init, Rose Window (S7), Night Lotus, Dahlia Dive, Daisy Meadow (S9), Frost Stars (S7), Neon Wild (S9, S10), Camera Garden (Video).

Engine (one latency in every mode: processing_delay_clks 56)
  Shell of Burst (timing, own avid, input, output with [1 2 1] on Y, U and V, white at 767). Everything is measured in units of a 1080-line picture.
  view       the place of a pixel in the garden, 31 bits an axis (8 of the largest grid's cell, 23 below). One adder an axis: a step a pixel; after a
             line a list of 16 words from the processor's memory (a line down, the width back); at the field's start the adders are cleared and the
             field's list is added. No register holds a row's start. Mirror: steps backwards up to the middle, then forwards
  ownership  for all seven grids at once: the square of the place inside the cell from nested squares (the square of k bits gives that of k + 1),
             compared with the flowers' radius squared, for both size classes; seven hashes of seven cells (16 bits, three rounds of add / rotate /
             xor, the grid's number wired into the key) say whether a flower stands there and of which class. The largest wins; the largest grid
             has a hole that grows over the doubling, the smallest grid's flowers grow with it
  stems      under the flowers of grids 1 .. 5: a curve that leans left or right by the cell, three widths
  flower     the winner's cell is read again from two small rings, hashed in full (design, colours, turn, shift), and the place inside it becomes
             log radius and angle: log2 of both sides by table with interpolation, their difference into two tables with slopes (angle inside an
             eighth of a turn; how much longer the radius is than the longer side). 512 steps an octave, 8192 a turn
  petals     angle x petals a whorl = the place across a petal; its outline's depth from a table of 64 points across half a petal, with slopes, for
             the even whorls and, half a petal on, for the odd ones. Depth below the outline / the whorls' spacing = which whorl; the upper of the
             two is seen. Whorls past the design's count are the heart, those outside the first are leaves
  colour     shade from the depth in the whorl, inner whorls deeper; rim, vein, the shadow of the whorl above; palette of 8 sets x 8 ramps x 8
             shades, 2 x 2 dither between shades; x the camera's light; Invert
  processor  4,300 clocks a field, 417 words of program in a memory of 1,024: time, knobs (held, glided), the dive with its wrap (grids renumbered,
             the middle's place doubled or halved), sine and cosine, steps and the three lists for the view, radii, hole, shift, turn, the two
             labelled knobs with their power-up numbers
  RAM        processor 4, camera ring 1, rings for the place and the flower's numbers 8, logarithm 2, angle 2, radius 1, petal outlines 4,
             designs 1, palette 2 = 25

Learned here
  - A place in an endless zooming plane needs no row register: keep one adder an axis and let the once-a-field processor leave lists of numbers in
    its memory that are added at the right moments (after a line, at the field's start). The adder is 31 bits; nothing else in the view is.
  - Disc tests for seven grids cost little together: the square of the low k bits gives the square of the low k + 1 with one short add, and each
    grid's test is one of those partial squares.
  - A hash that gets the grid's number through its key needs the key bits chosen so that two grids never agree: a first choice gave 0.50 correlation
    between neighbouring grids (the same flowers at two sizes), a searched one 0.013.
  - Log radius and angle from two table logarithms and their difference: no divider, no CORDIC, 14 stages, and a flower as wide as
    the screen shows no steps.
  - A knob glide of 1/8 a field needs about 30 fields to settle: a three-field simulation showed the camera at 67 % although the knob was at 0.
  - Camera as light over a strong pattern: only full darkness shows. With the whole brightness range mapped to light the garden went dim and
    green with any ordinary scene; full light from a little over mid-grey keeps the garden bright and lets shadows fall on it.

How it differs from the prototype
  - Petal outlines end 2 octaves down instead of 4 (10 bits); Bloom reaches down to 21 % of the place instead of 12 %.
  - The vein is 1/64 of a petal wide. The camera's response and the Osc source were set on the circuit (the prototype had neither in its final form).
  - Four designs of every garden have petals in two colours (the prototype's lists had none).

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of it; flowers are round. At SD the smallest size of flower is only 6 to 12
  lines across (3 to 6 a field at 480i), so it is a coloured dot there and not a flower; the picture is the same, with less to see in its
  finest part.
  With 480i, 576i and 1080i both fields draw the same lines (the hardware gives no field number).

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written, codes in blanking)
  - beside the prototype: the same flowers in the same places with the same designs
  - every knob at 0 / 50 / 100 % and every switch; the eight gardens, the eight palettes, the eight presets; four camera clips
  - all fifteen timings: latency 56, no colour outside the picture, every line of the right width, the hsync parity steady; with lines that wander
    by a clock (480i, 576i, 720p, 1080p) as well
  - Mirror: left against right and top against bottom, 0 pixels differ (the axis is a pixel, one to the right of and below the middle)
  - the dive's wrap, In and Out: the change from field to field shows no jump at the wrap
  - K1 and K5 holding their label's number, as after power-up, against the knob positions of the same labels: 0 pixels differ
  - 1080p, 720p, 1080i, 480p, 480i, 576i side by side: the same garden

What only hardware can tell
  - Hue. The program works in Cb / Cr and swaps at the output, as every program on this shell does.
  - Bars on HD HDMI. The picture is full of sharp, moving edges of strong colour against black. The output has the [1 2 1] on Y, U and V and white
    at 767, which was enough for Damier; if it bars, widen the chroma smoothing first (CLAUDE.md, wrinkle).
  - How the 2 x 2 dither between shades reads on a screen: in a 3 x enlargement it is a fine weave.
  - How the camera's shadows read in motion.

Build
  Stock LZX build, router1, 8 of 8 configs on seed 1 (no fallback), 2026-12-26.
    HD Analog      95.05 MHz   6,393 cells   25 block RAM
    HD HDMI        89.67 MHz   6,397         25
    HD Dual        91.11 MHz   6,513         26
    HD Standalone  90.57 MHz   6,421         25
    SD Analog      94.30 MHz   6,534         26
    SD HDMI        96.72 MHz   6,450         28
    SD Dual        87.97 MHz   6,615         29
    SD Standalone  95.05 MHz   6,546         28
  HD Analog routed on seeds 1 / 2 / 3 before the build: 90.7 / 97.3 / 95.1 MHz. HD HDMI seed 1: HSYNC against the clock -0.98 ns.
  No reversed "integer - signed" sites, no sum of a number with itself, no block RAM collision logic.
  The camera's colour is not used (light only), so a wrong tint from the input pins' placement cannot show here.
  Hardware: not reported yet.
