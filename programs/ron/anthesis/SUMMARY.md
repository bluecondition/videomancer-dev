ANTHESIS (programs/ron root)
v0.3.0 built 2026-12-27; v0.2.0 and v0.1.0 the same day. Ron, on Millefleur v0.4.0: "Let's also work on a separate version simultaneously that is a 'more extreme modulation
variant', something that gets into modulating the size of the flowers dramatically but also the internal petal parameters, etc, make it really
dynamic" / "and also morphing between flower types and petal types" / "rather than parameters controlling speed, let's try to tie the
parameters directly to changes in the flowers, growth, rotation, etc" / "and also extremities of color and palette are a must".
A separate program: Millefleur is unchanged. The name is mine (anthesis = the time a flower is open); Ron has not named it.
Ron on v0.1.0: "your morph looks more like a fade". It was one. Petal blended two stored outlines point by point, so one shape sank
while the other rose in the same place; Flower shrank a tribe to nothing and grew other kinds back. v0.2.0 makes both a morph: a shape
is a few numbers (how sharp a lobe is, how wide, how far a petal has split in two), the knobs move the numbers, and so the edges move.
Which of the two knobs Ron meant he did not say; both were changed.
Ron on v0.2.0: "this looks pretty good, the morphing is nice. Can the maximum size of the flowers be higher so that it is like an
exaggerated modulation to make it grow? I need greater density as well, a density knob would be essential. This build also has the
fine red and blue lines going all the way across the whole screen, it is glitched. Also, a full turn of K1 should only turn the
flowers 360 degrees, so that they are smoothly modulatable by internal waveforms like ramp". v0.3.0, the four things in his order:
  size     Growth also swells the whole garden, to twice its size at 100 % (the view's scale; a flower cannot outgrow its own
           cell, so "larger still" is everything a size up). A flower's full size went from 0.889 to 0.95 of half its cell and
           the small class's from 0.71 to 0.84 of that. The largest flowers were 770 pixels across at 1080p and are 1,640 now.
  density  K5 is Density: an eighth of the garden's places to all of them (v0.2.0 had four of five, fixed). New flowers grow in
           from nothing. With Growth and Density at 100 % hardly any ground is left.
           All six knobs were in use, so one had to go: K5 was Colour (the hue turn). MY choice, not Ron's: the hue turn went
           into Palette (below), so that no colour function is cut. If Ron wants Colour back as a knob, another has to give way.
  lines    not in the program: its sync and avid logic is v0.1.0's and Millefleur's, unchanged. v0.2.0's HD HDMI placement put
           HSYNC 0.17 ns before the encoder's clock edge (it counts Cb / Cr from HSYNC, so an edge on the clock swaps the two on
           single lines: red and blue lines). Built on seed 12 now, HSYNC 2.35 ns before the edge and all data 2.62 or more. See Build.
  K1       the knob's whole travel is exactly one turn for EVERY flower (the small class no longer turns twice), shown as 0 to
           360 degrees, default 0. The knob is a circle: 1023 and 0 are one count apart, the slide and the lean that ride on it
           are periodic, and with Glide on the flowers follow a jump from the top to the bottom the short way round.

What it does
  Millefleur's endless garden (flowers on seven grids, each grid twice as fine as the one before, every flower cut out along its own petals,
  the view diving in for ever), with every knob tied to a state of the flowers and none to a speed. A knob's position IS how far the flowers
  have grown, turned, changed their petals, their kind, their colours; a knob that stands still leaves them as they are. The only things that
  move by themselves are the view's dive and its pan, at one fixed pace each, on two switches. With both off the picture is bit-still.
  The flowers are of four tribes (two size classes x the grid's number odd or even). Each tribe has its own size, set by the processor;
  the tribes of the even grids and those of the odd grids (two pairs) each have their own petal outlines and their own stage of Flower.

Controls
  K1 Rotation  0 .. 360 degrees (default 0): every flower turned once about its own middle over the knob's travel; every other colour
               ramp's flowers the other way round. With it the odd whorls slide against the even ones (3 petals' places a turn) and
               every petal leans to one side and to the other (a quarter of its width at 90 and at 270 degrees, none at 0 and 180).
               A circle: the end is the beginning (1023 is one count before 0)
  K2 Petal     the petals' shape, along a row of eight keys (default 6 %, between the first two). A key is two numbers: how sharp a lobe
               is (0 blunt, 1 round, 2 point, 3 edge, 4 spike, and anything between) and how wide (0.5 .. 1 of its place). Between
               two keys both numbers move: the lobe's edges travel, its tip sharpens. Four rows: even and odd whorls, for the flowers
               of the even grids and those of the odd ones; where one whorl is narrow the other is mostly wide
  K3 Flower    how many petals (default 0). Every petal splits into two lobes whose middles move apart until they stand like twice the
               petals; at that point the flower IS one of twice the petals (the same picture), and it splits again. 3 .. 8 petals
               become 6 .. 16 and stand as 12 .. 32 lobes at the end. The flowers of the even grids run up the knob, those of the
               odd grids down: at 0 % the first have 3 .. 6 petals and the others 12 .. 32 lobes, at 100 % the other way round
  K4 Palette   a circle (default 17 %). "How far towards the colour wheel" goes 0 -> 1 -> 0 over the knob (a triangle): 0 a garden's
               colours, soft; 1 (at 50 %) clashing rainbows: the step in hue from shade to shade along a petal goes from 1.5 to 33
               degrees, saturation x 2.2, the darkest shade darker and the brightest brighter. Meanwhile all hues turn once round
               the wheel, the ground's too; the turn is zero at the default, so Init has v0.2.0's colours. 100 % = 0 %
  K5 Density   how many places hold a flower (default 86 % of the knob = 14 of 16 lots): 2 lots of 16 at 0 %, all 16 at 100 %.
               The lot the knob is in grows from nothing (5 octaves smaller) to full size across its 73 counts
  K6 Camera    camera strength (default 100 %). Video: the camera is light on the garden, full from a little over half the range up, down to a
               sixth at black. Osc: the built-in light is depth: the smaller a flower's grid, the darker, sixteen steps with half steps,
               the smallest at about 0.4 of full at 100 %; it follows the dive without a jump. 0 %: evenly lit
  S7 Dive      On: the view dives in, a doubling in ten seconds (default On)
  S8 Glide     On: knob changes are eased (an eighth of the way a field). Off: taken at once, no easing at all (default On). Either way
               a knob is held until it has moved 2 counts of 1,023 (v0.2.0: 4), so a knob at rest cannot shimmer and a slow ramp
               steps half as coarsely
  S9 Pan       On: the view moves 60 pixels a second to the right and turns once in 58 seconds (default On)
  S10 Invert   Off / On
  S11 Source   Video / Osc (default Osc)
  P12 Growth   the size of the flowers, tribe by tribe, and of the whole garden (default 85 %, headline). 100 %: two tribes at their
               full size (0.95 of half their cell), two at 0.84 of it, and the garden at twice its size. 0 %: the tribes at 1/2,
               1/2.6, 1/4.1 and 1/5.5 of full and the garden at its own size: buds in a dark meadow. From 0 to 100 % a flower of
               the first tribe grows 4 times, one of the last 9 times (v0.2.0: 2 and 4.6)
  Presets: Init, Seedlings, Full Bloom, Dahlias, Sea Urchins, Carnival, Fireworks, Porcelain (S10); all Osc, Dive and Pan on.

What it does not have that Millefleur has
  Stems, green plants and green tips, the shade that wanders over the garden, mirror; the knobs Garden, Drift and Speed and the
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
  density    four bits of a place's hash put it in one of 16 lots. The processor gives one word: the number of the lot that is being
             filled (lots below it are there, lots above are not) and what that lot's flowers lack in log radius. A flower of
             that lot carries a flag in a spare bit of its ring, and the lack is taken off the "depth below the flower's edge"
             between the first two flip-flops of the chain that only delays it (in the stage behind the ring's read it cost
             12 MHz). Its reach test is the full-size one: the pixels round a half-grown flower fall through to the next flower
             as they do between petals
  swell      Growth adds up to an octave to the view's scale: 9,709 x 2^-(dive + Growth) units a pixel. Nothing else changes; the
             dive's wrap does not see it. At twice the size a step of the place inside the largest cell is 0.85 pixel
  K1         what is used of the knob is kept at twice its scale, so the circle is 65,536 and a 16-bit store wraps it: the eased
             value goes after the held knob by an eighth of the wrapped difference. Rotation is that / 8 (8,192 = a turn), the
             slide 3 x it (wraps by whole petals' places), the lean | it + a quarter turn | - a quarter turn (a triangle)
  processor  program 1,006 words in its own ROM (1,024), numbers 512 words in a RAM of their own, a ROM of 256 words it reads by its index
             register (five lobe shapes of 32 points, 16 kinds, four rows of eight keys). About 189,000 clocks a field, at the most
             190,500 (a field is 224,800 at 480i, the shortest: 13 % to spare after the view's own reads); the view's numbers are ready after 7,600. Table words wider than its accumulator's
             useful part are put together in the circuit from the accumulator and two side registers (the step; Cb and Cr)
  RAM        program 4, numbers 2, keys 1, camera ring 1, ring of the place 2, palette 1, ring to the chooser 1; for each of the two
             pipelines logarithm 2, angle 1, radius 1, outlines 2, kinds 1, one ring = 8. 28 in all

Build
  Stock LZX flow (router1), 8 of 8 configs, [firmware] seed = 12 (v0.3.0).
  HD Analog 89.45 MHz, 6,878 cells, 28 block RAM; HD HDMI 92.17, 6,875, 28; HD Dual 83.89, 7,000, 29; HD Standalone 86.82, 6,881, 28.
  SD Analog 84.27 MHz, 7,033, 29; SD HDMI 85.19, 6,927, 31; SD Dual 88.29, 7,103 cells and all 32 block RAM; SD Standalone 88.65, 7,008, 31.
  Every config took 58 to 65 seconds, so none fell back to another seed (the builder does not print the seed it used; a stall
  shows as 300 seconds more, as SD Standalone did in v0.2.0).
  Why seed 12. Ron saw fine red and blue lines over the whole picture with v0.2.0 (seed 1, HSYNC -0.17 ns: the edge of HSYNC on the
  HD HDMI encoder's clock edge). HD HDMI of v0.3.0 was routed on seeds 1 to 14 before the build; HSYNC against the clock, then the
  data pins' range:
    1 +0.24 (-2.04..-0.83)   2 +0.27 (-2.31..-0.41)   3 -0.11 (-2.08..-0.42)   4 -1.03 (-2.27..-0.98)   5 +0.59 (-2.68..-0.87)
    6 +0.70 (-2.28..-0.38)   7 +0.14 (-2.85..-1.56)   8 -0.17 (-3.80..-1.78)   9 -1.53 (-4.52..-2.66)  10 -0.66 (-1.91..-0.47)
   11 +0.19 (-2.78..-0.80)  12 -2.35 (-4.33..-2.62)  13 -0.91 (-3.20..-1.91)  14 +0.53 (-2.04..-0.87)
  None reaches the window that has been clean before (+1.0 to +2.3 with data at -0.6 or lower). Seed 12 is the farthest from the
  edge, with HSYNC and every data pin on the same side: the two builds on this core that Ron found clean with a negative reading
  (invaders -2.42, impasto -2.60) looked like that. The reading is a weak predictor; the hardware decides. The build's HD HDMI has
  the same 92.17 MHz as the route the reading was taken from.
  There is no block RAM left on SD Dual and about 580 cells: a new feature has to take the place of an old one.
  v0.2.0 was 6,838 cells on HD Analog at 85.08 MHz, all eight on seed 1 (SD Standalone on the stock fallback), HSYNC -0.17 ns.
  v0.1.0 was 6,823 cells at 82.86 MHz, seed 1, HSYNC +0.26 ns.

Checked in simulation (the real circuit, GHDL), v0.3.0
  - Growth at 0, 50, 100 %, Density at 0, 50, 100 %, both at 100 %, Growth 100 % with Density 0 % (720p).
  - Growth swept end to end over 42 fields: the field-to-field difference rises evenly (39 to 80 of 1,023), no jump.
  - Density swept from 29 to 68 % over 40 fields: flowers grow in, lot after lot; the largest field-to-field difference is 6
    (a rotation step of two counts gives 34).
  - Rotation as a ramp over the knob's end (994 .. 1023, 0 .. 28, two counts a field): 33 to 35 at every step, 23 at the step
    from 1023 to 0 (one count). Stills every 45 degrees: 0 and 360 alike.
  - Palette at ten positions: 0 and 100 % alike, the rainbow at 50 %, Init's colours those of v0.2.0.
  - The dive passing its wrap (312 fields at 480p) with a lot of flowers half grown and Growth at 68 %: 16 to 21 right across it.
  - A picture with Dive, Pan and Glide off at settings away from Init: 18 fields without one sample of difference.
  - 1080p, 720p, 480i and 576i at Growth and Density 100 %: the same picture, the tables finished inside a field at 480i.
  - The eight presets (720p).
  - The processor against a model of its arithmetic at 210 random settings: kinds exact, sizes within 0.7 of the tolerance, colours
    within half a code, outlines within 2.1 of 511, the Density word exact in its lot and within 8 of 2,560 in what the lot lacks;
    at the most 190,468 clocks a field, the view's numbers ready after 7,560. Rotation in the processor's emulator with Glide on:
    from 1000 to 20 the value goes up through 1023, not back down.
  - Moving the growing lot's subtraction (for timing) changed no sample of a 40-field Density sweep.
  Not repeated from v0.2.0 (those parts did not change): Petal and Flower, the camera (a street scene), Invert, 1080i, 480p, 576p.
  Not checked: Rotation over the wrap with Glide on in the simulator (the emulator only), knob noise on hardware with the hold now
  at 2 counts, the picture on hardware.

Known
  - Inside wide petals there are bands of shade (the shadow of the whorl above, repeated). Millefleur has the same.
  - At the low end of Growth the picture is dark and plain: that end is the bud, the other end is the show.
  - Broad petals carry dark radial folds: where the whorl above has the gap between two of its petals, more of the petal below
    shows, down to its dark base.
  - With narrow or spiked petals the flowers cover less and the picture is darker: what shows between the lobes is the smaller,
    dimmer flowers behind and the ground. Round petals at one end of Petal fill the picture most.
  - Petal dwells at its eight keys (the way between two is eased), so the knob moves the shapes unevenly along its travel.
  - At the point where Flower doubles the petals the outline goes from 32 table points a lobe to 64: a change of a pixel or less.
  - Growth moves the view as well as the flowers: everything swells away from the middle of the picture.
  - With Density at 100 % the flowers of one size stand on every corner of their grid; the eye can find the rows, more so with
    Pan off. Below 100 % the gaps break them up.
  - Density at 0 % leaves an eighth of the places: a few flowers on bare ground.
  - Palette and Colour can no longer be set apart: a garden's soft colours come with the hue turn of the knob's ends, the rainbow
    with half a turn. A hue turn at one fixed strength of palette is gone.
  - Rotation's lean reverses at 90 and 270 degrees (a triangle): under a steady ramp the petals lean over and come back.
  - SD shows the 4:3 middle of the HD picture, with round flowers.

Learned here (v0.3.0)
  - A knob that a ramp drives has to be a circle in everything it sets, and the eased value has to take the short way round. Kept
    at twice the knob's scale the circle is 65,536 and the 16-bit store does the wrapping: 12 instructions.
  - A count that grows in: lots by the hash, one lot growing, and all of that lot's flowers lack the same amount, so it is one
    number from the processor and one flag, compare and subtract a flower.
  - The subtract went where the value only waits. In the stage behind the ring's read it cost 12 MHz (85 to 72.5); between two
    flip-flops of the delay chain it is free and the picture is the same bit for bit.
  - A flower cannot outgrow the cell its nearest-corner test gives it; in a picture that repeats an octave down, the way past
    that is the view's scale on the same control.
  - Program words came from loops written as branches: "add this once or twice" (dive, pan, the pan's step) is one multiply by 0,
    1 or 2 and reads its low word: 18 words back, which paid for a third of the new code.
  - HSYNC readings of one netlist over 14 seeds ran from -2.35 to +0.70 ns and none reached +1.0: with a centre near zero the
    choice is the seed farthest from the edge on either side, not the positive window.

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
