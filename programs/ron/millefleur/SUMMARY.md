MILLEFLEUR (programs/ron root)
v0.4.0 built 2026-12-26. v0.1.0 (the same day) was Ron's request: "the most highly detailed, complex, high resolution, recursive, vibrant, random
flower fractal generator - each piece should look like that of a flower and interlock with the others, but with fractalized zooming, panning and
replication ... a variety of colors and style of flower ... an option of having green flowers, bulbs or stems".
Ron on v0.1.0: "can the flowers not only have round circular edges, and be cut at the actual flowers themselves, that is really critical to the
look". v0.2.0 was that: every flower ends at its own petals, and what is behind it shows between them. Nothing round is left that is not a petal.
Ron on v0.2.0: "any chance that the shadows can be fixed so they're not full circles?" v0.3.0 is that: the built-in light (Source = Osc, the
default) laid soft round patches of dark over the garden, and their edges ran across the flowers. Now every flower takes the light once, as a
whole, so the shade is made of flowers and its outline is their petals.
Ron on v0.3.0: "can we change S7 from mirror to a setting that makes the flowers spin or not". v0.4.0 is that: S7 = Spin, Mirror is gone.
  How "the shadows" was read: as the built-in light's dark patches. If Ron meant the dark round green plants among the flowers, that is a
  change to the table of designs and it is not made here.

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
               The flowers' own turn: once in 68 .. 5.5 seconds, half of them twice as fast, half of them the other way round
               (12.4 and 6.2 seconds at the default); S7 stops it
  K5 Palette   Garden / Rose / Sunset / Ocean / Neon / Gold / Frost / Night: six petal colours, a heart and a leaf colour each, eight shades of each
  K6 Camera    camera strength (default 100 %). The camera is light on the garden: full from a little over half the range up, down to a sixth at
               black. 0 %: the garden alone, evenly lit. With Osc it sets how deep the built-in shade is, the same way
  S7 Spin      On: every flower turns about its own middle, as fast as K4 says. Off: every flower stands as it is at that moment, and turns on
               from there when it is switched on again (default On). The view's own turn (K3) goes on with it off
  S8 Greenery  On: a green tip between every two outer petals, one plant in four a green one (rosettes, clovers, agaves, umbels, all with
               lobes or points), a stem under the flowers of five sizes. Off: no green tips, no green plants, no stems (default On)
  S9 Travel    In / Out (default In)
  S10 Invert   Off / On
  S11 Source   Video / Osc (default Osc: shade that wanders over the garden and falls on whole flowers. About a third of the flowers are in
               some shade, a tenth in the deepest, a sixth of full light; a flower takes 3 to 10 seconds from dark to lit; ground and stems
               stay lit)
  P12 Bloom    the flowers' size: 19 % of their place at 0 % (small flowers on stems in a dark meadow), 73 % at the default 65 %, 89 % at 100 %,
               where they lie one over the other (headline)
  Presets: Init, Rose Window, Night Lotus, Dahlia Dive, Daisy Meadow (S9), Frost Stars, Neon Wild (S9, S10), Camera Garden (Video); Spin on in all.

What changed from v0.3.0
  - S7 is Spin. With it on the picture is v0.3.0's with Mirror off, sample for sample.
  - Mirror is gone from the circuit and from the processor's program. Rose Window and Frost Stars used it; they keep their other settings.

What changed from v0.2.0 to v0.3.0
  - The built-in light only. It was three waves across the screen, taken at every pixel: soft round patches that stood still on the screen
    while the garden moved under them, each with an edge of its own across the flowers. Now two waves of shade lie in the garden itself and
    zoom, pan and turn with it, and every flower reads them at one point of its own. The largest flowers each have their own time; the
    small ones go dark together with their neighbours, in pools whose outline is petals.
  - The picture is lighter overall: the old patches darkened more of it.
  - The camera (Video) is as it was: its light is taken at every pixel.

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
             field's list is added. No register holds a row's start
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
             rim, vein, the shadow of the whorl above; palette of 8 sets x 8 ramps x 8 shades, 2 x 2 dither between shades; x the light;
             Invert
  light      Video: the camera's luma at the pixel. Osc: beside each flower pipeline, five stages. The pixel's place is rounded to the
             flower's cell (half a cell added at the cell's bit, the bits below dropped) and two bits an axis of the flower's hash go into
             the dropped bits: the point where this flower reads the light, one of 4 x 4 in its cell. Two waves, each the sum of a triangle
             along x and one along y that run opposite ways: the long one's period is the largest grid's cell (864 to 1,728 pixels, 24
             seconds), the short one's half of both. Each gives sixteen steps of light: (sum / 2 + reach + carry) / 2, held to 0 .. 15;
             the darker wave counts. The carry is the pixel's parity in the line: every other pixel takes half a step more and the output's
             [1 2 1] makes one light of the two, so there are 31 steps of about 6 %, down to a sixth. The reach comes from the processor:
             58 f^2 - 26 for the long wave and 58 (1 - f)^2 - 26 for the short one (f = how far the dive is through its doubling), so the
             long wave's shade shrinks to nothing while the short one's grows, and at the wrap the short wave is the next long one (the
             waves' time is doubled or halved there). Four bits ride beside each pipeline to the chooser, which takes the light of the
             flower it shows; ground and stems get full light
  processor  4,610 clocks a field, 447 words of program: time, knobs (held, glided), the dive with its wrap (grids renumbered, the middle's place
             doubled or halved), sine and cosine, steps and the two lists for the view, radii and their squares, the largest flower's drawing
             back, the sprouts, turn, the waves' time and reach, the two labelled knobs with their power-up numbers
  RAM        processor 4, camera ring 1, ring of the place 2, palette 2, ring to the chooser 1; for each of the two pipelines logarithm 2, angle 1,
             radius 1, petal outlines 2, designs 1 and two rings = 9. 28 in all

Learned here (v0.3.0, the light)
  - A light taken at every pixel draws edges of its own. For shade that follows the things, take the light once a thing: round the pixel's
    place to the thing's grid cell and read the light there. Every pixel of the thing then gets the same answer with no memory.
  - First try: all the largest flowers went dark at the same moment. Their cell is one whole wave, so they all read it at the same phase.
    Cure: bits of the flower's hash go into the bits that the rounding drops, so each flower reads the wave at a point of its own inside
    its cell. For small flowers that moves next to nothing (they stay in step with their neighbours), for the largest it is everything.
    Because the offset is a fraction of the cell, it survives the dive's wrap.
  - First try, second fault: eight steps over a ninth of the wave's swing gave flowers that were on or off, black holes shaped like flowers.
    A ramp over a quarter of the swing reads as shade.
  - Eight steps look fine in a still, but a flower crossing the ramp in 3 seconds would jump 30 % in brightness three times a second.
    Sixteen steps and half steps between them (31 of 6 %) is what fits. Work the steps out against the time before simulating a still.
  - What a bit costs: a bit carried beside two pipelines for twelve stages is 24 cells. A half step from the adder's carry-in (alternate
    pixels, averaged by the output filter) is free. Two adders for a 2 x 2 dither cost 20 cells and would have doubled the steps again;
    with a fifth bit or those adders the chip was too full (7,173 cells on HD Analog).
  - In an endless zoom a wave must come in two octaves that take turns. No multiplier is needed for the crossfade: move each wave's
    threshold instead, and take the darker one. Each wave must read the flower's place at the same fraction of its own length (here
    1/32) and the time likewise, or the short wave of one octave is not exactly the long wave of the next.

Learned here (v0.2.0 and before)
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
  - The built-in light on a flower moves in steps of about 6 %. On a large flower that is crossing the edge of the shade this may show as
    fine stepping, a step every 5 to 20 fields.
  - Where three flowers overlap, the second and third flower's half steps of light lie on alternate lines instead of alternate pixels.
  - With Osc the ground and the stems are always fully lit.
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
  - v0.4.0 against v0.3.0, Spin on against Mirror off, the last of 4 to 12 fields at 1080p, 720p, 1080i, 480i and 576i: 0 samples differ. The
    processor emulated for 400 fields in every timing class, both ways of travel: every output and both lists the same; with Spin off only
    the turn differs, and it holds its value
  - v0.3.0, Init at 1080p with Camera at 100 % against Camera at 0 %: the light's map is whole flowers and nothing else; no round edge;
    23 % of the flower pixels in some shade in that still, mean light 90 %; in a 2 x enlargement no pattern from the half steps
  - the dive's wrap, In and Out, at Speed 100 % with the new light (720p, 50 fields each): the change from field to field shows no jump
  - the processor emulated over 1,500 fields each way: the waves' time steps 46 a field and is doubled or halved at the wrap; the reach is
    within 1 of the formula and at least 30 (full light) for the wave that leaves or arrives at every wrap
  - all fifteen timings: latency 40 (39 on two of the four cases with wandering lines, as before), the same mean brightness and share of lit
    pixels on every one; K1 and K5 holding their label's number against the knob positions: 0 pixels differ
  - Video with a camera clip, Mirror: as before
  The lines below are from v0.2.0; nothing they cover was touched, but Mirror is gone since v0.4.0.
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
  - How the built-in light reads in motion: whether the 6 % steps on a large flower show, and whether a third of the flowers in shade
    is the right amount (two numbers in the processor's program set it).

Build
  Stock LZX build, router1, 8 of 8 configs on seed 1 (every config in the time of one route), 2026-12-26.
    HD Analog      93.98 MHz   7,089 cells   28 block RAM
    HD HDMI        83.47 MHz   7,095         28
    HD Dual        91.81 MHz   7,182         29
    HD Standalone  86.11 MHz   7,071         28
    SD Analog      88.29 MHz   7,225         29
    SD HDMI        83.69 MHz   7,131         31
    SD Dual        87.86 MHz   7,314         32 (all of them)
    SD Standalone  83.19 MHz   7,224         31
  HD Analog routed on seeds 1 / 2 / 3 before the build: 94.0 / 93.7 / 91.3 MHz.
  HD HDMI seed 1: HSYNC against the clock -1.94 ns, data -4.47 .. -2.44 (v0.3.0: +0.49). One reading, seed kept: other programs that read
  -2.4 and -2.6 were clean on the hardware. If thin lines show on HD HDMI, try another [firmware] seed first.
  The chip is full: 95 % of the cells on SD Dual, every block RAM. Taking Mirror out gave back about 40 cells (v0.3.0: 7,131 on HD Analog,
  7,348 on SD Dual). Nothing larger than that goes in without something coming out.
  Tried and left out for size: a finer light of 63 steps (two adders for a 2 x 2 dither), 7,173 cells on HD Analog with Mirror still in.
  The same circuit without the third flower (v0.2.0): 6,894 cells on HD Analog, 7,116 on SD Dual (.millefleur_work/v020_two/).
  No reversed "integer - signed" sites, no sum of a number with itself, no block RAM collision logic.
  The camera's colour is not used (light only), so a wrong tint from the input pins' placement cannot show here.
  Kept builds: .millefleur_work/v010/, v020/, v030/ (the last with Mirror), v040/ (vmprog and source of each).
