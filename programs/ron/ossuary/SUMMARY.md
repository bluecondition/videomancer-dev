OSSUARY (programs/ron root)
v0.1.0 built 2026-12-28. The third flower program, after Millefleur (v0.4.0) and Anthesis (v0.4.0), which are both unchanged. Ron: "I think both
versions of the program look good now, with maybe a few fixes later regarding shadows. I'd like to branch out and make a 3rd version. I keep
getting asked about changing the petals out for different images. Can you make a version of this that has skulls for the small rounder petals
and different sized bones for the longer petals".
Ron on the first previews: "the bones kind of look like penis and testicles - can you maybe scale down the rounded parts so they are flatter,
and can the actual skull be a little more realistic looking" and "the bones of a flower should be connected to the inner part, without a
space between". All three are in: flat flared bone ends with a small notch in the outermost ring only; a skull drawn from a skull's
proportions (orbits, pear-shaped nose, cheekbones, teeth, painted light); every bone runs down to the ring below it or to the heart, and
every skull has a neck of vertebrae that does the same.
Mine, not asked for: the name; Anthesis as the base (its knobs are states, not speeds); K2 Bones in Garden's place and K3 Jaw in Flower's;
the face in the middle of many flowers; that every flower stands upright at Rotation 0; that Jaw gives bones a joint; the palette from old
bone to a day of the dead; the presets.

What it does
  An endless garden of flowers on six grids, each twice as fine as the one before, the view diving a doubling in ten seconds. A flower is
  rings of petals towards its middle, each ring half the size of the one outside it (or a quarter, with another ring between), and a petal is
  one of a family of things: a skull with its neck, a stout bone, a long bone, a thin bone. Sixteen kinds of flower (9 to 22 petals a ring, one
  or two sets of rings, with or without a face, one or two colours).
  K1 Rotation   0 to 360 degrees, exactly one turn, every other colour backwards; a circle for ramps
  K2 Bones      each of the four kinds of ring walks along the family by its own row of eight places: skulls only at 0 %, the first bones on
                the odd grids by 14 %, skulls and bones in turn from 29 %, the rings change over between 43 and 57 % (skull for bone, bone for skull), bones only from about
                86 %. Between two things the edges move; every step between two places changes at least one ring
  K3 Jaw        everything below the teeth moves towards the middle, up to 9 of a petal's 64 rows; between the teeth it is dark. A bone, cut at the
                same row, shows a joint there and stays in one piece
  K4 Palette    a circle; ivory, honey, rust, moss, slate and plum at 0 %, the same six far apart and full at 50 %
  K5 Density, K6 Camera, P12 Growth, S7 Dive, S8 Glide, S9 Pan, S10 Invert, S11 Source   as in Anthesis

Another set of things
  The petals are tables: .ossuary_work/shapes3.py draws them, build.py puts them into the circuit. Other images in the place of skulls and
  bones (fish, leaves, hands, feathers, keys) are another shapes3.py; the circuit, and with it the size and the speed, stays. What a thing can
  be: one outline, the same on both sides of its middle line, no overhangs seen from the flower's middle (one width a row); up to two pairs of
  dark places a row; a soft light painted at 16 x 32; a cut across it that K3 opens. The family has four members. Text, faces from the side or
  anything lopsided would need the circuit changed.

How it is made (what differs from Anthesis)
  A petal's place is a wedge: the angle folded round the petal's middle line, x = 0 .. 511, and the log of the radius in 64 rows a period. A
  table says how wide the thing is in every row (9 bits and the step to the next row). Width - x is then how far inside the edge a pixel lies:
  the outline, the round light of a bone and the shadows on what lies below all come out of that one number. Two such tables a flower (even
  and odd rings), written anew every field by the processor from the family's rows, by Bones and Jaw.
  Dark places (orbits, nose) are a second table of widths round a middle that is not the petal's; the skull's light is a painted map of 1,024
  places of 4 bits, looked up with the dither in the address, so that its squares run into each other. The face in a flower's middle uses the
  same circuit with the rows round the flower's own middle.
  Six grids (Anthesis has seven): the smallest was a few pixels wide and read as dust. 14-bit hash (16): three rounds with new constants, and
  better spread than the old one (worst chi squared over its degrees of freedom among neighbours 4.6; Anthesis's 81).
  Camera light and syncs wait in one block RAM ring from their first clock on instead of in flip-flops.
  Dither: of any four pixels in a row one of each of its four levels, so the [1 2 1] at the output leaves no fine horizontal lines.

Build
  8 of 8 configs with the stock builder on the default seed (no [firmware] seed line). Latency 52 clocks.
  HD Analog 80.74 MHz, 7,329 cells, 28 block RAM; HD HDMI 87.75; HD Dual 83.89 (7,439 cells, 29); HD Standalone 89.29.
  SD Analog 84.28, SD HDMI 82.23, SD Dual 74.24 (7,545 cells, all 32 block RAM), SD Standalone 89.01; SD needs 27 MHz.
  HD HDMI pin reading on this build's seed: HSYNC 0.81 ns after the clock (readings have not predicted the red and blue lines).
  First version of the circuit: 7,835 cells, did not fit; the cuts are in TECHNIQUES.md, "A big shader made to fit".

Checked
  In simulation of the circuit itself: Init and the eight presets at 720p; Init at 1080p, 720p, 1080i, 480i, 576i and 480p, the same
  picture; every control at 0 / 50 / 100 % (before the last change of the Bones row, which touched tables only); slow sweeps at 480p of
  Bones, Jaw and Growth end to end, Rotation's last 6 % and Dive for 50 fields: no jump. Light, hsync and vsync leave with the same delay.
  The processor's numbers in an emulator at 120 random settings: widths within 2 of the model's, colours within 1, at most 148,992
  clocks a field of 224,800.
  Not checked: 576p and the 24 / 25 / 50 Hz timings except 576i, a pixel for pixel comparison with the model, the switches in combination.

Known
  - Three flowers can lie over one another at a pixel; where there are more, the lowest is missing. It costs 1.5 to 2 % of the picture: now and
    then a small flower at the back is cut off by a round edge.
  - Teeth and nose of the smaller skulls are finer than the raster at SD; at 480i and 576i the teeth of the large ones break up too.
  - SD shows the 4:3 middle of the HD picture.
  - A skull keeps the shape of its wedge: with nine petals a ring it is broad, with twenty-two narrow.
  - Jaw moves in steps of about a thirtieth of its travel (one or two pixels on a large skull).
  - The camera is light only, its colours are not used (as in Anthesis).
  - The thin red and blue lines seen on two Anthesis builds: cause unknown, any new placement can bring them; look for them on HD HDMI.
  - Shadows are those of Anthesis; Ron may ask for changes to them in versions 1 and 2 ("a few fixes later regarding shadows").
