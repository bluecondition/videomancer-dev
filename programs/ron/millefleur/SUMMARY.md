MILLEFLEUR (programs/ron root)
v0.2.0 built 2026-12-26. v0.1.0 (the same day) was Ron's request: "the most highly detailed, complex, high resolution, recursive, vibrant, random
flower fractal generator - each piece should look like that of a flower and interlock with the others, but with fractalized zooming, panning and
replication ... a variety of colors and style of flower ... an option of having green flowers, bulbs or stems".
Ron on v0.1.0: "can the flowers not only have round circular edges, and be cut at the actual flowers themselves, that is really critical to the
look". v0.2.0 is that: every flower ends at its own petals, and what is behind it shows between them. Nothing round is left that is not a petal.

What it does
  An endless garden. Flowers on seven grids, each grid twice as fine as the one before, so there are flowers between flowers between flowers: the
  largest up to 790 pixels across (of a 1080-line picture), the smallest about a dozen. A flower covers a pixel only where one of its petals (or
  a green tip between two petals) is. The largest flower that covers the pixel is seen; where it does not, the next one behind it; behind the
  flowers a stem or the dark ground. The view dives in for ever: over one doubling the largest flowers draw back to nothing, the smallest ones
  sprout out of nothing, and then every grid takes the place of the one above it, without a seam. Every flower has its own design, colours and
  turn, from a hash of where it stands. Nothing is stored: no picture memory, no list of flowers.

Controls
  K1 Garden    Mixed / Simple / Daisy / Rose / Lotus / Dahlia / Star / Wild: sixteen designs each (petals a whorl 2 .. 28, one of eight petal
               outlines, whorls 1/8 .. 1 octave apart, 1 .. 14 whorls before the heart, four of the sixteen with petals in two colours)
  K2 Density   a place holds a flower with a chance of 16 % .. 100 % (default 80 % of the knob = 83 %)
  K3 Drift     the view pans by up to 180 pixels a second and turns once in 20 seconds at 100 %; nothing at 0 % (default 35 %)
  K4 Speed     the dive: the picture doubles in 1 second at 100 %, in 6.3 seconds at the default 40 %, stands at 0 % (speed = knob squared).
               The flowers' own turn: once in 68 .. 5.5 seconds, half of them twice as fast, half of them the other way round; never still
  K5 Palette   Garden / Rose / Sunset / Ocean / Neon / Gold / Frost / Night: six petal colours, a heart and a leaf colour each, eight shades of each
  K6 Camera    camera strength (default 100 %). The camera is light on the garden: full from a little over half the range up, down to a sixth at
               black. 0 %: the garden alone, evenly lit
  S7 Mirror    Off / On: four mirrored quarters about the middle (default Off)
  S8 Greenery  On: a green tip between every two outer petals, one plant in four a green one (rosettes, clovers, agaves, umbels, all with
               lobes or points), a stem under the flowers of five sizes. Off: no green tips, no green plants, no stems (default On)
  S9 Travel    In / Out (default In)
  S10 Invert   Off / On
  S11 Source   Video / Osc (default Osc: soft lights that wander over the garden)
  P12 Bloom    the flowers' size: 19 % of their place at 0 % (small flowers on stems in a dark meadow), 73 % at the default 65 %, 89 % at 100 %,
               where they lie one over the other (headline)
  Presets: Init, Rose Window (S7), Night Lotus, Dahlia Dive, Daisy Meadow (S9), Frost Stars (S7), Neon Wild (S9, S10), Camera Garden (Video).

What changed from v0.1.0, besides the outlines
  - No leaves round the flowers. A ring of leaves closed every flower into a disc, which was the round edge. In their place: short green tips
    between the outermost petals, half a whorl long.
  - No round green bulbs. The green plants are rosettes, clovers, agaves and umbels now. Every design that was close to a disc (broad, round or
    ruffled petals with whorls 1/8 octave apart) has its whorls twice as far apart, and the broad petal is domed, so its outline has real lobes.
  - The camera no longer makes the petals draw back in the dark. It worked a pixel at a time, and a camera picture with horizontal edges sliced
    the flowers into strips. The camera is light only.
  - No small shift of a flower off its grid point. With a shift the test of "can this flower reach the pixel" must be wider, and then more
    flowers compete for a pixel than the circuit works out. The grids are hard to see as grids anyway: seven sizes, two size classes, holes.
  - The largest flowers draw back to nothing over the dive instead of opening from the middle (the opening was a round cut too). So the
    largest flower is 790 pixels across now, where v0.1.0 had rings of petals up to 1,700 across.
  - Defaults: Density 80 % (was 60 %), Bloom 65 % (was 75 %).

Engine (one latency in every mode: processing_delay_clks 40)
  Shell of Burst (timing, own avid, input, output with [1 2 1] on Y, U and V, white at 767). Everything is measured in units of a 1080-line picture.
  view       the place of a pixel in the garden, 31 bits an axis (8 of the largest grid's cell, 23 below). One adder an axis: a step a pixel; after a
             line a list of 16 words from the processor's memory (a line down, the width back); at the field's start the adders are cleared and the
             field's list is added. No register holds a row's start. Mirror: steps backwards up to the middle, then forwards
  reach      for all seven grids at once: the square of the place inside the cell from nested squares (the square of k bits gives that of k + 1),
             compared with the square of 1.05 x the flowers' radius, for both size classes (the second has half the area); seven hashes of seven
             cells (16 bits, three rounds of add / rotate / xor, the grid's number wired into the key) say whether a flower stands there and of
             which class. This says only that a flower can reach the pixel, not that it covers it
  choice     the largest three that can reach the pixel. The largest goes to the first of two flower pipelines, the next to the second. Where
             three reach it, the second pipeline works out the second on one colour of a checkerboard of pixels and the third on the other,
             and each pixel takes the one it did not work out from its left neighbour
  stems      under the flowers of grids 1 .. 5: a curve that leans left or right by the cell, three widths
  flower     built twice. The flower's cell is read again from a small ring, hashed in full (design, colours, turn), and the place seen from its
             middle becomes log radius and angle: log2 of both sides by table with interpolation, their difference into two tables with slopes
             (angle inside an eighth of a turn; how much longer the radius is than the longer side). 512 steps an octave, 8192 a turn
  petals     angle x petals a whorl = the place across a petal; its outline's depth from a table of 64 points across half a petal, with slopes, for
             the even whorls and, half a petal on, for the odd ones. Depth below the outline / the whorls' spacing = which whorl; the upper of the
             two is seen. Whorls past the design's count are the heart. Outside the outermost whorl of both kinds the flower does not cover the
             pixel, except in the last quarter of the odd kind's next whorl: the green tip
  colour     of the first flower that covers the pixel, else the second, else the third: shade from the depth in the whorl, inner whorls deeper;
             rim, vein, the shadow of the whorl above; palette of 8 sets x 8 ramps x 8 shades, 2 x 2 dither between shades; x the camera's light;
             Invert
  processor  4,720 clocks a field, 438 words of program: time, knobs (held, glided), the dive with its wrap (grids renumbered, the middle's place
             doubled or halved), sine and cosine, steps and the three lists for the view, radii and their squares, the largest flower's drawing
             back, the sprouts, turn, the two labelled knobs with their power-up numbers
  RAM        processor 4, camera ring 1, ring of the place 2, palette 2, ring to the chooser 1; for each of the two pipelines logarithm 2, angle 1,
             radius 1, petal outlines 2, designs 1 and two rings = 9. 28 in all

Learned here
  - "Cut at the flower" means the test that says a thing can reach a pixel must be kept apart from the test that says it covers the pixel, and
    more than one thing must be worked out in full for every pixel. Two pipelines side by side were not enough: with the picture full, up to
    6 % of the pixels had a third flower that should have shown, and it was cut along another flower's disc.
  - A third answer for the price of a few registers: let the second pipeline alternate between the second and the third thing on a checkerboard
    of pixels and borrow the missing one from the left neighbour. The neighbour's answer is the same flower one pixel away. Misses fell from
    1.1 % to 0.04 % of the pixels at the defaults and from 5.8 % to 0.6 % with everything at 100 % (prototype), for about 120 cells.
  - Keep the reach test tight. A shifted middle needed a disc of 1.3 x the radius, and then three or more discs held 16 % of the pixels; with
    the flower on its grid point and a disc of 1.05 x it is 2.6 %.
  - An "interlocking" rule (no flower whose middle lies under a larger one) removes the misses altogether but leaves 30 to 50 % bare ground
    in the middle of the dive. Not used.
  - What still reads as a circle after the outlines are right: leaves in a closed ring, designs whose petals are broad and whose whorls are
    close, and round discs of any kind. All three had to go.
  - A camera that changes a shape a pixel at a time needs a line memory, or the camera's edges cut the shape. Without one, use it as light.
  - A place in an endless zooming plane needs no row register: keep one adder an axis and let the once-a-field processor leave lists of numbers in
    its memory that are added at the right moments (after a line, at the field's start). The adder is 31 bits; nothing else in the view is.
  - A hash that gets the grid's number through its key needs the key bits chosen so that two grids never agree: a first choice gave 0.50 correlation
    between neighbouring grids (the same flowers at two sizes), a searched one 0.013.
  - Log radius and angle from two table logarithms and their difference: no divider, no CORDIC, and a flower as wide as the screen shows no steps.
  - A knob glide of 1/8 a field needs about 30 fields to settle: a three-field simulation showed the camera at 67 % although the knob was at 0.

What is not perfect
  - Where four or more flowers can reach a pixel, the fourth is not worked out. If the three in front do not cover the pixel there, the ground
    shows where a small flower should: that flower is then cut along a larger one's disc. About 0.04 % of the pixels at the defaults, 0.6 % with
    Density and Bloom at 100 %.
  - A flower that lies second or third where three overlap has every other pixel of its edge taken from the pixel to its left: a comb one
    pixel deep on those edges. Not seen at 1:1 in the simulation; in a 4 x enlargement it is a slight roughness.
  - Very large flowers (Bloom at 100 %, 600 pixels and more across) show the petal table's 64 points as flat marks on the outer petals.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of it; flowers are round. At SD the smallest size of flower is only 6 to 12
  lines across (3 to 6 a field at 480i), so it is a coloured dot there and not a flower; the picture is the same, with less to see in its
  finest part.
  With 480i, 576i and 1080i both fields draw the same lines (the hardware gives no field number).

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written, codes in blanking)
  - v0.2.0 against the same circuit without the third flower, the same four settings: the flowers that were cut along a disc are whole, and
    nothing else moves except the borrowed pixels
  - Init, Density and Bloom at 100 % each and together, low Bloom, Greenery off, Mirror, the gardens, the palettes, the presets, four camera clips
  - all fifteen timings: latency 40, no colour outside the picture; with lines that wander by a clock (480i, 576i, 720p, 1080p) as well
  - the dive's wrap, In and Out, at Speed 100 %: the change from field to field shows no jump at the wrap (checked before the third flower
    went in; the third flower does not touch the dive)
  - K1 and K5 holding their label's number, as after power-up, against the knob positions of the same labels: 0 pixels differ
  - 1080p, 720p, 1080i, 480i, 576i side by side: the same garden

What only hardware can tell
  - Hue. The program works in Cb / Cr and swaps at the output, as every program on this shell does.
  - Bars on HD HDMI. The picture is full of sharp, moving edges of strong colour against black. The output has the [1 2 1] on Y, U and V and white
    at 767, which was enough for Damier; if it bars, widen the chroma smoothing first (CLAUDE.md, wrinkle).
  - How the 2 x 2 dither between shades reads on a screen: in a 3 x enlargement it is a fine weave.
  - How the camera's light reads in motion.

Build
  Stock LZX build, router1, 8 of 8 configs on seed 1 (every config in the time of one route), 2026-12-26.
    HD Analog      88.29 MHz   7,015 cells   28 block RAM
    HD HDMI        86.63 MHz   7,005         28
    HD Dual        87.54 MHz   7,106         29
    HD Standalone  87.54 MHz   7,028         28
    SD Analog      84.98 MHz   7,162         29
    SD HDMI        88.57 MHz   7,037         31
    SD Dual        90.70 MHz   7,244         32 (all of them)
    SD Standalone  87.11 MHz   7,172         31
  HD Analog routed on seeds 1 / 2 / 3 before the build: 88.3 / 88.0 / 94.0 MHz. HD HDMI seed 1: HSYNC against the clock +0.09 ns.
  The chip is nearly full (94 % of the cells on SD Dual, every block RAM): anything added must be paid for by something taken out.
  The same circuit without the third flower: 6,894 cells on HD Analog, 7,116 on SD Dual (.millefleur_work/v020_two/).
  No reversed "integer - signed" sites, no sum of a number with itself, no block RAM collision logic.
  The camera's colour is not used (light only), so a wrong tint from the input pins' placement cannot show here.
  v0.1.0's vmprog is kept in .millefleur_work/v010/.
