ANTHESIS (programs/ron root)
v0.1.0 built 2026-12-27. Ron, on Millefleur v0.4.0: "Let's also work on a separate version simultaneously that is a 'more extreme modulation
variant', something that gets into modulating the size of the flowers dramatically but also the internal petal parameters, etc, make it really
dynamic" / "and also morphing between flower types and petal types" / "rather than parameters controlling speed, let's try to tie the
parameters directly to changes in the flowers, growth, rotation, etc" / "and also extremities of color and palette are a must".
A separate program: Millefleur is unchanged. The name is mine (anthesis = the time a flower is open); Ron has not named it.

What it does
  Millefleur's endless garden (flowers on seven grids, each grid twice as fine as the one before, every flower cut out along its own petals,
  the view diving in for ever), with every knob tied to a state of the flowers and none to a speed. A knob's position IS how far the flowers
  have grown, turned, changed their petals, their kind, their colours; a knob that stands still leaves them as they are. The only things that
  move by themselves are the view's dive and its pan, at one fixed pace each, on two switches. With both off the picture is bit-still.
  The flowers are of four tribes (two size classes x the grid's number odd or even). Each tribe has its own size, set by the processor.

Controls
  K1 Rotation  -100 .. 100 % (default 0): every flower turned about its own middle by up to a whole turn either way; the smaller class by two
               turns; every other colour ramp's flowers the other way round. With it the odd whorls slide against the even ones (3 petals a
               turn) and every petal leans to one side, a quarter of its width at the knob's ends
  K2 Petal     the petals' outline, morphed along a row of eight key outlines (default 6 %, near the first key). Four rows: even and odd whorls,
               for flowers of few petals (up to 8 a whorl) and of many. The keys are six shapes (round, heart, point, spike, ray, thread),
               some of them folded in two (a petal with a cleft, two petals in one place)
  K3 Flower    the kinds of flower (default 0). The knob is four cycles. In each, every tribe in turn shrinks to nothing (6 octaves down over
               an eighth of a cycle), takes its next four kinds while it is gone, and grows back. 32 kinds, 8 groups of 4; a tribe shows 4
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
  outlines   two tables of 256 x 16 (even whorls, odd whorls): bank, which of two rows (few petals / many), 64 points across a WHOLE petal;
             a word = depth (9 bits) and the step to the next point (7 bits, signed). The processor writes all four rows in every field.
             A whole petal instead of Millefleur's mirrored half: the lean needs it
  kinds      table of 2 banks x 4 tribes x 4 kinds, a word = petals a whorl, whorls' spacing, whorls before the heart, two colours, row
  colours    table of 2 banks x 8 ramps x 8 shades of Y (6 bits), Cb and Cr (5 bits each), written in every field
  banks      every written table is there twice. The pixel path reads the bank the bit s_bk names; the processor writes the other and,
             at the start of the next field in which it has finished all of them, flips the bit. A table is never seen half written
  light      Osc: seven numbers of 5 bits from the processor, one a grid; the pixel takes its flower's grid's. No pipeline beside the flowers
  processor  program 944 words in its own ROM (1,024), numbers 512 words in a RAM of their own, a ROM of 256 words it reads by its index
             register (six key outlines of 32 points, 32 kinds, four rows of eight keys). About 175,000 clocks a field at the most 179,400
             (a field is 224,800 at 480i, the shortest); the view's numbers are ready after 8,200. Table words wider than its accumulator's
             useful part are put together in the circuit from the accumulator and two side registers (the step; Cb and Cr)
  RAM        program 4, numbers 2, keys 1, camera ring 1, ring of the place 2, palette 1, ring to the chooser 1; for each of the two
             pipelines logarithm 2, angle 1, radius 1, outlines 2, kinds 1, one ring = 8. 28 in all

Build
  Stock LZX flow (router1), 8 of 8 configs on the builder's seed (1), no seed line in the TOML.
  HD Analog 82.86 MHz, 6,823 cells, 28 block RAM; HD HDMI 85.34, 6,821, 28; HD Dual 83.15, 6,938, 29; HD Standalone 90.70, 6,807, 28.
  SD Analog 91.28 MHz, 6,974, 29; SD HDMI 87.59, 6,848, 31; SD Dual 86.00, 7,038 cells and all 32 block RAM; SD Standalone 89.65, 6,945, 31.
  HSYNC (HD HDMI, seed 1): +0.26 ns, one reading, not swept.
  There is no block RAM left on SD Dual and about 640 cells: a new feature has to take the place of an old one.

Checked in simulation (the real circuit, GHDL)
  - Init at 1080p; sweeps of every knob at 720p; the same picture at 480i, 576i, 480p, 576p, 720p, 1080i and three 1080p timings (SD shows
    the 4:3 middle). The tables are finished inside a field at every timing.
  - Dive and Pan off: 19 fields without one sample of difference, so a bank flip is not seen.
  - The dive's wrap (the grids move on by one): no jump in the field-to-field difference across it.
  - Growth and Rotation swept over 30 fields: even. Flower swept: the large steps are a tribe shrinking, no wrong kind in any field.
  - Glide on: a jump of Growth from 85 % to 20 % decays over about 25 fields. Camera (a street scene), Invert.
  - The processor against a model of its arithmetic at 360 random settings: sizes within 0.7 of the tolerance, colours within half a code,
    outlines within 1.25 of 32,768.
  Not checked: knob noise on hardware (a knob is held within 4 counts), the picture on hardware.

Known
  - Inside wide petals there are bands of shade (the shadow of the whorl above, repeated). Millefleur has the same.
  - At the low end of Growth and Palette the picture is dark and plain: that end is the bud, the other end is the show.
  - While Flower moves, a tribe that is gone leaves its places bare for a moment; the ground shows.
  - SD shows the 4:3 middle of the HD picture, with round flowers.

Learned here
  - A knob that is a state needs everything it sets to be a table the processor can rewrite: Millefleur's outlines, kinds and palette were
    ROMs. As RAM with two banks they cost no logic to speak of (the bank bit is an address bit) but the processor's program grew from 447
    to 944 words and its field from 4,600 to 175,000 clocks, and its memory had to be split into a ROM and a RAM (2 block RAM more).
  - Paid for with: the shade's pipelines, stems, green plants, two rings turned into flip-flops (4 stages x 16 bits each, about 105 cells).
  - Morphing a size past nothing is how a kind changes without a cut: the tribe shrinks 6 octaves, its kinds are swapped while no pixel
    of it is on the screen, it grows back. Stagger the tribes and three quarters of the garden always stands.
  - A table's word wider than what the processor's accumulator holds after a multiply: do not mask and shift in the program (two more
    multiplies a word, 11,000 clocks a field here). Two small registers the processor loads first, concatenated in the circuit, are free.
  - With a nearly empty program the synthesis folds the processor away and the size comes out 3,000 cells too low. Probe the size with
    a program ROM filled with random words until the real program exists.
  - Eight cycles of Flower over the knob made a tribe vanish within 16 counts of the knob: twitchy. Four cycles is playable.
