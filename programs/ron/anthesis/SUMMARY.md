ANTHESIS (programs/ron root)
v0.4.0 built 2026-12-27; v0.3.3, v0.3.0, v0.2.0 and v0.1.0 the same day. Ron, on Millefleur v0.4.0: "Let's also work on a separate version simultaneously that is a 'more extreme modulation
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
  lines    v0.3.0 took them for a matter of the HD HDMI placement (where HSYNC lands against the encoder's clock) and changed
           only the build's seed, to 12. That was wrong: the lines were still there. See v0.3.3 below.
  K1       the knob's whole travel is exactly one turn for EVERY flower (the small class no longer turns twice), shown as 0 to
           360 degrees, default 0. The knob is a circle: 1023 and 0 are one count apart, the slide and the lean that ride on it
           are periodic, and with Glide on the flowers follow a jump from the top to the bottom the short way round.
Ron on v0.3.0: "Still has the red and blue lines". v0.3.3 (v0.3.1 and v0.3.2 were v0.3.0's circuit on two other seeds, built
and kept, not handed over as the fix):
  wrong before   twice I put the lines down to the placement: v0.2.0 on seed 1, v0.3.0 on seed 12, and both have them. The reading
           I chose seeds by does not predict them. With every pin timed from the clock pad (the full path, not the last hop), the
           two Anthesis builds with lines have HSYNC 3.31 and 1.54 ns after the clock; the four Millefleur builds, on which Ron
           has not reported lines, 0.34, 3.20, 3.06 and 2.29. Millefleur has the same sync logic and the same output stage.
  my reading     (Ron does not share it, see "on hardware".) What differs is the picture. The largest change of colour from one pixel to the next at the output (after the [1 2 1], 1080p, in
           codes of 1,023): Anthesis 236 and 402 (Cb, Cr) at Init, 473 in five of the eight presets, and at Carnival and Porcelain
           2 to 4 % of all pixels change by more than 224. Millefleur's presets: 79 to 378, and never more than 0.07 % of the
           pixels above 224. Light changes by about 300 at the most in both. On this hardware, large pixel-to-pixel steps in
           motion are what brought bars and coloured lines on HD HDMI in other programs (Damier; Trapquant at about 224 a pixel
           of colour; Wrinkle), and what stopped them there, tried on the hardware with a switch, was a wider smoothing of the
           colour alone.
  the change     at the HD timings (720p, 1080i, 1080p) colour goes through [1 2 2 2 2 2 2 2 1] / 16 where it had [1 2 1] / 4. A
           step of colour is spread over eight pixels; the largest change is 119 a pixel whatever the picture. Light keeps its
           [1 2 1], so every edge is as sharp as it was; colour is softer by about three pixels to each side. At the SD timings
           nothing changes (not one sample). Latency 44 clocks (was 40). Nothing else is touched.
  on hardware    Ron on v0.3.3: "ok the latest doesn't have the lines", and then: "I don't think this is the color smoothing
           problem, these lines are different than that. These are thin lines that go across the entire screen, and seem to
           alternate red and blue". So the cause is NOT established. v0.3.3 differs from the builds with lines in three
           things at once: the colour smoothing, the latency (40 -> 44) and the placement (another netlist). Any of them, or
           chance, may be why this build is clean, and the lines may come back with any rebuild. The two seed-only builds
           of v0.3.0's circuit (Build, below) would tell placement from circuit if Ron flashed them.

v0.4.0: Garden
  Ron on v0.3.3: "this is looking better now but I feel like the flowers with long sharper, narrower petals are over-represented, I
  think we need a setting like Garden back". (Millefleur has a Garden knob; Anthesis had none.)
  why they were    two things. Petal's row of keys ran blunt, round, point, edge, spike with the wide shapes only at its very
           beginning. And the flowers of the odd grids ran DOWN the Flower knob, so at Flower 0 (the default) half of all flowers
           stood at two doublings: 12 to 32 narrow lobes each.
  the change     K2 is Garden (it was Petal). Every control was in use; this is my choice, not Ron's. The knob still morphs the
           petals along eight keys, but the keys are a new row from broad to fine: wide round petals at 0 %, daisies, dahlias
           and points in the middle, long narrow sharp petals at 100 %. Garden also sets how far the flowers of the odd grids
           are ahead in splitting: their stage is a triangle of Flower + Garden (0 -> two doublings -> 0), where it was
           "two doublings minus Flower". At Garden 0 and Flower 0 every flower has its few broad petals; at Garden 100 % the
           odd grids' flowers stand at 12 to 32 lobes as before. Default 25 %: mostly broad blooms, some pointed.
           What v0.3.3 showed at its default is now near the top of Garden (about 80 to 100 %). Nothing else changes.
           Presets keep their names; their Garden and Flower values are new (Sea Urchins 100 %, Fireworks 88 %, Full Bloom 6 %).
  the build      only the contents of block RAM changed (the processor's program, 1,012 words of 1,024, the key table and
           the tables' first contents). All eight bitstreams are v0.3.3's bit for bit in logic and routing (iceunpack, every
           line outside the RAM data compared): the same placement as the build on which Ron saw no lines.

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
  K2 Garden    what the garden is made of, along a row of eight keys from broad to fine (default 25 %, at the third key). A key is
               two numbers: how sharp a lobe is (0 blunt, 1 round, 2 point, 3 edge, 4 spike, and anything between) and how wide
               (0.5 .. 1 of its place). Between two keys both numbers move: the lobe's edges travel, its tip sharpens. Four rows:
               even and odd whorls, for the flowers of the even grids and those of the odd ones. The rows (sharpness, width):
                 even grids, even whorls  1/1  1.5/1  2/1  1/.9  2.5/1  3/.9  2.5/.8  4/.8
                 even grids, odd whorls   .5/1  1/.9  1/.85  2/1  1/.8  2/.75  3.5/.9  3/1
                 odd grids, even whorls   1/1  .5/1  1.5/1  2/1  2/.9  3/1  3.5/.9  4/.75
                 odd grids, odd whorls    0/.9  1/1  2/.9  1/.8  2.5/1  1.5/.7  3/.8  3.5/.9
               It is also the start of the odd grids' flowers on Flower (below): none of their splitting at 0 %, all of it at 100 %
  K3 Flower    how many petals (default 0). Every petal splits into two lobes whose middles move apart until they stand like twice the
               petals; at that point the flower IS one of twice the petals (the same picture), and it splits again. 3 .. 8 petals
               become 6 .. 16 and stand as 12 .. 32 lobes at the end. The flowers of the even grids run up the knob. Those of the
               odd grids are at stage "Flower + Garden", folded back at the top (a triangle): they start where Garden has put
               them, reach 12 .. 32 lobes where Flower + Garden = 100 % and come back down. Flower and Garden add; neither
               scales the other, and each moves the picture at any setting of the other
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

Engine (one latency in every mode: processing_delay_clks 44)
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
  output     light x 11/16 (white 767) and [1 2 1] on light and colour, as in Millefleur. Then, at the HD timings, colour goes
             through [1 0 1 0 1 0 1] / 4 as well: six flip-flop stages of the [1 2 1] value and one sum of four (the value now and
             2, 4 and 6 pixels ago), which with the [1 2 1] is [1 2 2 2 2 2 2 2 1] / 16. A line's first pixel loads all six stages,
             so it is its own neighbours on the left; after the line the last pixel stays in the [1 2 1], so it is its own on
             the right. Light waits four stages. At SD the fourth stage goes out instead of the sum: v0.3.0's picture, four
             clocks later. 280 cells
  RAM        program 4, numbers 2, keys 1, camera ring 1, ring of the place 2, palette 1, ring to the chooser 1; for each of the two
             pipelines logarithm 2, angle 1, radius 1, outlines 2, kinds 1, one ring = 8. 28 in all

Build
  v0.4.0: the numbers below are v0.3.3's and v0.4.0's alike, config for config (speed, cells, block RAM); the build took 67 to
  76 seconds a config. The bitstreams of v0.3.3 are kept in .anthesis_work/out/v033_bins/ for the comparison.
  Stock LZX flow (router1), 8 of 8 configs on the default seed 1 (v0.3.3; the TOML has no [firmware] seed line any more).
  HD Analog 93.98 MHz, 7,158 cells, 28 block RAM; HD HDMI 90.01, 7,157, 28; HD Dual 83.54, 7,281, 29; HD Standalone 88.29, 7,160, 28.
  SD Analog 87.86 MHz, 7,296, 29; SD HDMI 83.85, 7,198, 31; SD Dual 84.27, 7,393 cells and all 32 block RAM; SD Standalone 93.68, 7,278, 31.
  Every config took 64 to 75 seconds, so none fell back to another seed (the builder does not print the seed it used; a stall
  shows as 300 seconds more, as SD Standalone did in v0.2.0).
  The seed was not chosen by any reading this time: there is none that predicts the lines (below). HD Analog on seeds 1, 2
  and 12 before the build: 93.98, 88.29, 90.53 MHz.
  There is no block RAM left on SD Dual and about 290 cells: a new feature has to take the place of an old one.
  The seeds and the lines, for the record (all v0.3.0's circuit unless said):
    - v0.2.0, seed 1: lines. HSYNC's last hop against the clock's ("the reading", tools/hdmi_pin_skew.py) -0.17 ns.
    - v0.3.0, seed 12: lines. Reading -2.35 ns, chosen as the farthest from the clock edge of seeds 1 to 14 (-2.35 to +0.70).
    - Seeds 15 to 194 were then routed for HD HDMI as well: readings -2.95 to +1.41, five at +1.0 or more (41, 29, 68, 35, 53).
      v0.3.1 = seed 68 (+1.33) and v0.3.2 = seed 53 (+1.30) were built, 8 of 8 each (HD 84.9 to 89.5 and 84.8 to 89.0 MHz), and are
      kept as .anthesis_work/out/anthesis_v031_seed68.vmprog and anthesis_v032_seed53.vmprog. They are a test of the
      placement only and were not handed over as the fix.
    - The same pins timed in full from the clock pad (nextpnr --sdf, .anthesis_work/tools/fp_cal.sh; HSYNC after the clock,
      then the data pins' range, ns): v0.2.0 s1 +3.31 (-0.07..+1.95) and v0.3.0 s12 +1.54 (-0.98..+0.73), the two with lines;
      v0.1.0 s1 +1.58 (-2.01..-0.28); Millefleur v0.1.0 to v0.4.0, seed 1 each: +0.34 (-2.19..+0.25), +3.20 (-0.84..+0.82),
      +3.06 (-0.79..+1.56), +2.29 (-0.77..+1.26). Seed 68 is +5.22 (+0.99..+2.75) and seed 53 +2.62 (-1.55..+0.16): the reading
      and the full path do not even order the seeds alike. Results: .anthesis_work/skew/.
  v0.3.0 was 6,878 cells on HD Analog at 89.45 MHz (seed 12), latency 40.
  v0.2.0 was 6,838 cells on HD Analog at 85.08 MHz, all eight on seed 1 (SD Standalone on the stock fallback).
  v0.1.0 was 6,823 cells at 82.86 MHz, seed 1.

Checked, v0.4.0
  - The processor against the float model, 180 random settings over three runs: tribes 0.66, palette 0.51, outlines 1.93 of the
    limits used since v0.2.0, the kinds exact; the longest field 190,516 clocks (the limit is 224,800 at 480i), the view's
    numbers handed out by clock 7,560.
  - Stills of Garden at eight positions (720p), of 25 and 33 % at 1080p, and of the eight presets.
  - Garden swept end to end in 63 fields, and Flower end to end at Garden 0, 33 and 100 %: no field differs from the one before
    by more than the fields beside it do (no jump at the triangle's turn, at a key or where the petals double).
  - Not simulated again: 1080i and the SD timings, the camera. The circuit is v0.3.3's; only the numbers the processor works
    out differ, and they do not depend on the timing.
  - The build: every config's Fmax and cell count equal v0.3.3's, and the bitstreams differ from v0.3.3's in block RAM
    contents only.

Checked in simulation (the real circuit, GHDL), v0.3.3
  - Against v0.3.0 in the same simulator, 3 fields, Dive and Pan on: at 1080p (Init, Carnival), 1080i (Init) and 720p (Fireworks)
    light is the same sample for sample, and colour is v0.3.0's colour put through [1 0 1 0 1 0 1] / 4 with the first pixel
    repeated to the left: no sample differs from that, the first columns included (the last three columns, where the last pixel
    is repeated, were looked at for steps only). Largest change of colour a pixel: 60 / 99 at Init, 119 at Carnival and Fireworks.
  - At 480i, 576i, 480p and 576p (Init, Carnival) not one sample differs from v0.3.0.
  - The colour steps of all eight presets of v0.3.0 and of Millefleur's eight at 1080p (.anthesis_work/tools/swing.py), and the
    picture before and after on four presets (.anthesis_work/out/sheet_wide_chroma.png).
  On hardware (HD HDMI): no lines (Ron, 2026-12-27). He has not said anything about the softer colour.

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
    dimmer flowers behind and the ground. So the top of Garden is darker and emptier than the bottom (Sea Urchins, Fireworks).
  - Garden dwells at its eight keys (the way between two is eased), so the knob moves the shapes unevenly along its travel.
  - Garden does two things at once (the petals' shapes and the odd grids' lead in splitting); they cannot be set apart.
    A garden of broad petals with many-petalled flowers among them takes Flower: both halves then move.
  - With Flower + Garden above 100 % the odd grids' flowers are on their way back down: turning Flower up then gives them
    fewer petals while the even grids' flowers get more.
  - At the point where Flower doubles the petals the outline goes from 32 table points a lobe to 64: a change of a pixel or less.
  - Growth moves the view as well as the flowers: everything swells away from the middle of the picture.
  - With Density at 100 % the flowers of one size stand on every corner of their grid; the eye can find the rows, more so with
    Pan off. Below 100 % the gaps break them up.
  - Density at 0 % leaves an eighth of the places: a few flowers on bare ground.
  - Palette and Colour can no longer be set apart: a garden's soft colours come with the hue turn of the knob's ends, the rainbow
    with half a turn. A hue turn at one fixed strength of palette is gone.
  - Rotation's lean reverses at 90 and 270 degrees (a triangle): under a steady ramp the petals lean over and come back.
  - SD shows the 4:3 middle of the HD picture, with round flowers.
  - At HD colour is softer than light by about three pixels to each side (v0.3.3): a thread or a spike two or three pixels wide
    keeps its shape and loses part of its colour to what is beside it. At 720p the same three pixels are a larger part of the
    picture than at 1080p. SD has the old sharp colour.

Learned here (v0.4.0)
  - A change that is only numbers (the processor's program, a key table, a table's first contents) leaves the netlist alone,
    and the stock build then gives the same placement and routing bit for bit: only the block RAM contents differ. That is
    the way to change a look on a build whose placement must not move (here: the one build without the lines). Check it, do
    not assume it: iceunpack both, drop the .ram_data blocks, diff.
  - "Too many of one kind" had two sources, and only one was the knob that names shapes. The other was a law that put half
    the garden at the far end of another knob at its default. Look at what the default of EVERY knob does to the mix.

Learned here (v0.3.3)
  - I named a cause for the lines twice without a test that changes one thing: first the placement (a seed), then the colour
    steps (the smoothing). The first was wrong on the hardware; the second came with a new placement and a new latency in the
    same build, and Ron, who has seen both kinds of fault, says these lines are not the smoothing kind. A build that changes
    three things proves none of them. The test that would have told them apart was at hand (the same circuit on another
    seed, or the smoothing on a switch).
  - The HSYNC readings do not predict these lines: neither the last-hop reading nor the full path from the clock pad tells
    this program's two builds with lines from its sibling's four without.
  - A palette made to clash puts steps of 900 codes of colour between neighbouring pixels; after [1 2 1] that is still 473 a
    pixel, which is in the range where other programs showed bars. That is a reason for the wide smoothing by itself.
  - The wide smoothing is cheap after an existing [1 2 1]: [1 2 2 2 2 2 2 2 1] = [1 2 1] x [1 0 1 0 1 0 1], so it is six more
    stages and one sum of four values, with the first pixel loading all the stages for the left edge. 280 cells with light's
    four stages of waiting, and 4 clocks of latency (3 for the smoothing, 1 to keep the latency a multiple of 4).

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
  - (Wrong, see v0.3.3.) HSYNC readings of one netlist over 14 seeds ran from -2.35 to +0.70 ns and none reached +1.0; I took
    the seed farthest from the edge. The lines stayed.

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
