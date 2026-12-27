ANTHESIS (programs/ron root)
v0.2.0 built 2026-12-27; v0.1.0 the same day. Ron, on Millefleur v0.4.0: "Let's also work on a separate version simultaneously that is a 'more extreme modulation
variant', something that gets into modulating the size of the flowers dramatically but also the internal petal parameters, etc, make it really
dynamic" / "and also morphing between flower types and petal types" / "rather than parameters controlling speed, let's try to tie the
parameters directly to changes in the flowers, growth, rotation, etc" / "and also extremities of color and palette are a must".
A separate program: Millefleur is unchanged. The name is mine (anthesis = the time a flower is open); Ron has not named it.
Ron on v0.1.0: "your morph looks more like a fade". It was one. Petal blended two stored outlines point by point, so one shape sank
while the other rose in the same place; Flower shrank a tribe to nothing and grew other kinds back. v0.2.0 makes both a morph: a shape
is a few numbers (how sharp a lobe is, how wide, how far a petal has split in two), the knobs move the numbers, and so the edges move.
Which of the two knobs Ron meant he did not say; both were changed.

What it does
  Millefleur's endless garden (flowers on seven grids, each grid twice as fine as the one before, every flower cut out along its own petals,
  the view diving in for ever), with every knob tied to a state of the flowers and none to a speed. A knob's position IS how far the flowers
  have grown, turned, changed their petals, their kind, their colours; a knob that stands still leaves them as they are. The only things that
  move by themselves are the view's dive and its pan, at one fixed pace each, on two switches. With both off the picture is bit-still.
  The flowers are of four tribes (two size classes x the grid's number odd or even). Each tribe has its own size, set by the processor;
  the tribes of the even grids and those of the odd grids (two pairs) each have their own petal outlines and their own stage of Flower.

Controls
  K1 Rotation  -100 .. 100 % (default 0): every flower turned about its own middle by up to a whole turn either way; the smaller class by two
               turns; every other colour ramp's flowers the other way round. With it the odd whorls slide against the even ones (3 petals a
               turn) and every petal leans to one side, a quarter of its width at the knob's ends
  K2 Petal     the petals' shape, along a row of eight keys (default 6 %, between the first two). A key is two numbers: how sharp a lobe
               is (0 blunt, 1 round, 2 point, 3 edge, 4 spike, and anything between) and how wide (0.5 .. 1 of its place). Between
               two keys both numbers move: the lobe's edges travel, its tip sharpens. Four rows: even and odd whorls, for the flowers
               of the even grids and those of the odd ones; where one whorl is narrow the other is mostly wide
  K3 Flower    how many petals (default 0). Every petal splits into two lobes whose middles move apart until they stand like twice the
               petals; at that point the flower IS one of twice the petals (the same picture), and it splits again. 3 .. 8 petals
               become 6 .. 16 and stand as 12 .. 32 lobes at the end. The flowers of the even grids run up the knob, those of the
               odd grids down: at 0 % the first have 3 .. 6 petals and the others 12 .. 32 lobes, at 100 % the other way round
  K4 Palette   0 % a garden's colours, soft; 100 % clashing rainbows (default 35 %): the step in hue from shade to shade along a petal goes
               from 1.5 to 33 degrees, saturation x 2.2, the darkest shade darker and the brightest brighter
  K5 Colour    turns all hues once round the wheel, the ground's too (default 0)
  K6 Camera    camera strength (default 100 %). Video: the camera is light on the garden, full from a little over half the range up, down to a
               sixth at black. Osc: the built-in light is depth: the smaller a flower's grid, the darker, sixteen steps with half steps,
               the smallest at about 0.4 of full at 100 %; it follows the dive without a jump. 0 %: evenly lit
  S7 Dive      On: the view dives in, a doubling in ten seconds (default On)
  S8 Glide     On: knob changes are eased (an eighth of the way a field). Off: taken at once, no easing at all (default On). Either way
               a knob is held until it has moved 4 counts of 1,023, so a knob at rest cannot shimmer
  S9 Pan       On: the view moves 60 pixels a second to the right and turns once in 58 seconds (default On)
  S10 Invert   Off / On
  S11 Source   Video / Osc (default Osc)
  P12 Growth   the size of the flowers, tribe by tribe (default 85 %, headline). 100 %: two tribes at their full size (as large as their place
               allows), two at 0.7 of it. 0 %: the tribes at 1/2, 1/2.6, 1/4.9 and 1/6.5 of full: buds in a dark meadow
  Presets: Init, Seedlings, Full Bloom, Dahlias, Sea Urchins, Carnival, Fireworks, Porcelain (S10); all Osc, Dive and Pan on.

What it does not have that Millefleur has
  Stems, green plants and green tips, the shade that wanders over the garden, mirror; the knobs Garden, Density, Drift and Speed and the
  eight named palettes. Travel (dive out) is gone too: the dive goes in only. All of it went to pay for the tables the processor writes.

Engine (one latency in every mode: processing_delay_clks 40)
  Millefleur v0.4.0's circuit (view, reach, choice, two flower pipelines with a third answer on a checkerboard, log radius and angle) with
  these differences:
  tribes     the reach test compares the square of the place in the cell with one of four thresholds (a tribe's radius squared), and
             separate ones for the sprouts (grid 0) and the largest flowers (grid 6), which grow in and draw back over the dive. The
             flower's log radius is its tribe's, read from four registers
  outlines   two tables of 256 x 16 (even whorls, odd whorls): bank, which pair, 64 points across a WHOLE petal; a word = depth (9 bits,
             256 an octave, two octaves at the most) and the step to the next point (7 bits, signed). The processor writes all four
             rows in every field. For a point it takes the place across the petal, goes to the nearer lobe's middle (the lobes'
             middles are +-s from the petal's, s = 0 .. half way to the next petal), divides by the lobe's width (a multiply by
             2048 / width, x (1 + split): a lobe narrows to half while the petal splits), leans it, and reads the lobe's shape
             there: 32 points blended from two neighbours of five stored shapes. A point as deep as the table goes whose next
             point is too lies between two lobes: there the circuit takes it that no whorl of this kind exists at all (e_ab), so
             narrow lobes stand free and what is behind the flower shows between them
  kinds      table of 2 banks x 4 tribes x 4 kinds, a word = petals a whorl, pair, whorls' spacing, whorls before the heart, two
             colours. 16 kinds; the processor doubles the petals of a pair's kinds at its second stage, in the same bank flip as
             the outlines that go from "split in two" back to "not split"
  colours    table of 2 banks x 8 ramps x 8 shades of Y (6 bits), Cb and Cr (5 bits each), written in every field
  banks      every written table is there twice. The pixel path reads the bank the bit s_bk names; the processor writes the other and,
             at the start of the next field in which it has finished all of them, flips the bit. A table is never seen half written
  light      Osc: seven numbers of 5 bits from the processor, one a grid; the pixel takes its flower's grid's. No pipeline beside the flowers
  processor  program 975 words in its own ROM (1,024), numbers 512 words in a RAM of their own, a ROM of 256 words it reads by its index
             register (five lobe shapes of 32 points, 16 kinds, four rows of eight keys). About 189,000 clocks a field, at the most
             190,400 (a field is 224,800 at 480i, the shortest: 13 % to spare after the view's own reads); the view's numbers are ready after 8,200. Table words wider than its accumulator's
             useful part are put together in the circuit from the accumulator and two side registers (the step; Cb and Cr)
  RAM        program 4, numbers 2, keys 1, camera ring 1, ring of the place 2, palette 1, ring to the chooser 1; for each of the two
             pipelines logarithm 2, angle 1, radius 1, outlines 2, kinds 1, one ring = 8. 28 in all

Build
  Stock LZX flow (router1), 8 of 8 configs, no seed line in the TOML (v0.2.0).
  HD Analog 85.08 MHz, 6,838 cells, 28 block RAM; HD HDMI 88.57, 6,829, 28; HD Dual 91.58, 6,943, 29; HD Standalone 88.79, 6,837, 28.
  SD Analog 88.29 MHz, 6,986, 29; SD HDMI 85.54, 6,882, 31; SD Dual 87.86, 7,060 cells and all 32 block RAM; SD Standalone 88.40, 6,961, 31.
  SD Standalone took 395 seconds where the others took 70 to 110: the builder's seed 1 was stopped at the stock 300-second limit and
  the stock fallback (seed 2) passed. The builder does not print the seed; this is read from the time. It is the core's own stall
  in the Standalone configs (CLAUDE.md, "router1 hangs forever on a self-add"), and LZX's build takes the same fallback.
  HSYNC (HD HDMI, seed 1): -0.17 ns, one reading, not swept.
  There is no block RAM left on SD Dual and about 620 cells: a new feature has to take the place of an old one.
  v0.1.0 was 6,823 cells on HD Analog at 82.86 MHz, all eight on seed 1, HSYNC +0.26 ns.

Checked in simulation (the real circuit, GHDL), v0.2.0
  - Petal and Flower at nine positions each (720p); Flower swept slowly across the middle of the knob, where the petals are doubled:
    the field-to-field difference stays even (no jump); both knobs swept end to end over 30 fields.
  - A picture with Dive and Pan off and Glide off: 18 fields without one sample of difference.
  - 480i, 576i, 1080i and 1080p at settings far from Init: the same picture, so the tables are finished inside a field at 480i too.
  - The eight presets (720p).
  - The processor against a model of its arithmetic at 180 random settings: kinds exact, sizes within 0.7 of the tolerance, colours
    within half a code, outlines within 1.4 of 511 when the place across the petal is allowed a hair of rounding.
  From v0.1.0 and not repeated (those parts did not change): Growth, Rotation, Palette, Colour sweeps, the dive's wrap, the camera
  (a street scene), Invert, Glide's easing, 480p, 576p, 720p and two more 1080p timings.
  Not checked: knob noise on hardware (a knob is held within 4 counts), the picture on hardware.

Known
  - Inside wide petals there are bands of shade (the shadow of the whorl above, repeated). Millefleur has the same.
  - At the low end of Growth and Palette the picture is dark and plain: that end is the bud, the other end is the show.
  - Broad petals carry dark radial folds: where the whorl above has the gap between two of its petals, more of the petal below
    shows, down to its dark base.
  - With narrow or spiked petals the flowers cover less and the picture is darker: what shows between the lobes is the smaller,
    dimmer flowers behind and the ground. Round petals at one end of Petal fill the picture most.
  - Petal dwells at its eight keys (the way between two is eased), so the knob moves the shapes unevenly along its travel.
  - At the point where Flower doubles the petals the outline goes from 32 table points a lobe to 64: a change of a pixel or less.
  - SD shows the 4:3 middle of the HD picture, with round flowers.

Learned here (v0.2.0: a morph, not a fade)
  - Blending two outlines point by point is a cross-fade of shapes: every feature stays where it is and only its height changes. For
    a morph the features must travel, so a shape has to be a few numbers and the knob has to move those: width (a multiply of the
    place across the lobe), sharpness (one coordinate along a family of stored shapes ordered blunt to spike, blended only between
    NEIGHBOURS, which are alike enough), split (the lobe's middle moved off the petal's).
  - Changing a count without a cut: let each thing divide. A petal of two lobes half a place apart, each half as wide, is exactly
    the picture of twice the petals not split, so the count can be doubled there with nothing to see. The odd whorls' offset has to
    go from half a petal to a quarter over the split, and anything measured in petals (the slide) doubles with the count.
  - The lean has to work in the lobe's own coordinate, or the two pictures at the doubling point differ.
  - A depth table that bottoms out draws a circle. With one octave of depth, thin lobes stood on round discs (a floor at half the
    radius, rings where the whorls repeat). Two cures were needed together: twice the range (256 steps an octave), and "as deep as
    the table goes, twice running = nothing here". The second alone cut wedges into broad petals, because their notches bottomed
    out too; with two octaves a round petal's notch closes by itself.
  - Fewer, truer shapes cover less: the old flat floors filled the flowers. Keep most keys wide (0.6 and up) and let one whorl be
    narrow only where the other is wide.

Learned here (v0.1.0)
  - A knob that is a state needs everything it sets to be a table the processor can rewrite: Millefleur's outlines, kinds and palette were
    ROMs. As RAM with two banks they cost no logic to speak of (the bank bit is an address bit) but the processor's program grew from 447
    to 944 words and its field from 4,600 to 175,000 clocks, and its memory had to be split into a ROM and a RAM (2 block RAM more).
  - Paid for with: the shade's pipelines, stems, green plants, two rings turned into flip-flops (4 stages x 16 bits each, about 105 cells).
  - (v0.1.0 only) A kind changed by shrinking its tribe 6 octaves, swapping the kinds while no pixel of it was on the screen, and
    growing it back. Ron: that looks like a fade. Gone in v0.2.0.
  - A table's word wider than what the processor's accumulator holds after a multiply: do not mask and shift in the program (two more
    multiplies a word, 11,000 clocks a field here). Two small registers the processor loads first, concatenated in the circuit, are free.
  - With a nearly empty program the synthesis folds the processor away and the size comes out 3,000 cells too low. Probe the size with
    a program ROM filled with random words until the real program exists.
