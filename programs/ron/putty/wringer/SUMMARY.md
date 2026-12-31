WRINGER (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  The picture wrapped round upright columns with flat sides, and wrung like a wet towel. The columns turn, and what is further up or down has turned
  further: the sides run round them like the stripes of a barber's pole, and the picture runs with them. A warm lamp stands on one side, a cold one on
  the other. Neighbouring columns reach into each other. Every line keeps its full sharpness: it is only squeezed, turned over and moved sideways.

Controls
  K1 Columns          one column to seven, with a hold (default 40 %)
  K2 Turn Speed       they turn at 0.05 to 2.6 radians a second, square law (default 32 %)
  K3 Tight            wrung evenly from top to bottom, up to all of it within the middle two fifths of the height (default 45 %)
  K4 Sides            two sides (a flat strip) to six, with a hold (default 50 %)
  K5 Lamps            white light from the front, slightly from the left, over to a warm lamp on the left and a cold one on the
                      right (default 35 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Picture          In Strips / On Each: a column shows its own strip of the picture, or every side the whole picture
  S8 Neighbours       Alike / Opposed: every other column turns and is wrung the other way
  S9 Waist            Off / On: a waist; the columns grow thinner in the middle, by 30 to 68 % with the slider
  S10 Surface         Solid / See-through: the back of the column shines through, mirrored
  S11 Source          Video / Osc (the test sheet)
  P12 Wring           how far they are wrung from top to bottom: 0 to 5.2 turns, square law; it breathes by 12 % (default 36 %)
  Presets: Init, One Big Towel, Barber's Poles, Foil Strips, Wrung Dry, Six Sides

Engine (one latency in every mode: processing_delay_clks 44)
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour by groups of four pixels.
             The top line of the picture has no line before it and stays black
  sides      while a line is shown, a second pipeline works out one side of a column after the other for the next line. Angles are counted in sides, so the first side to be seen is the fraction of
             a number. By turns through one square and one product: its two corners (two parabolas in place of the sine) and the light of three lamps. Then one over its width: the leading one
             brought to the top, a table of 256 steps with the way to the next one
  seam       a column begins where it comes out in front of the one to its left: from how far in front the last corner of the one and the first corner of the other lie, a straight cut
  painter    writes a side's number over the pixels between its corners, eight pixels a clock, into a bank of two lines (8 block RAM). At most 21 sides; 306 to 415 of the 858 clocks a line has at NTSC
  pixels     the number of the side picks three words (middle and mirroring; one over the width; light and colour). Two products: the place on the side (-1 .. 1), the place in the picture.
             See-through: every other pixel reads the mirrored place, the output's filter makes one picture of the two
  processor  681 of 768 words. The field part needs 2,418 clocks, a line 412 at most

Learned here
  - A turning shape needs no true sine as long as both sides of a corner use the same curve: with a parabola the corners always meet, and nobody
    sees the 6 %.
  - Count angles in units of what repeats (a side): which side comes first and where it begins are then the whole part and the fraction of one
    number, and mirroring every other one is its lowest whole bit.
  - Two shapes that reach into each other: painting order alone gives square steps where the order changes. A straight cut that moves with the
    depth of the two corners gives the slanted seam.
  - A second reading of the line store for nothing: read by turns on even and odd pixels, and let the output's [1 2 1] filter mix them half and
    half.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      83.44    6,709   27
  SD Analog      86.82    6,898   28
  HD HDMI        90.76    6,737   27
  SD HDMI        87.11    6,790   30
  HD Dual        89.57    6,843   28
  SD Dual        93.28    6,986   31
  HD Standalone  90.47    6,679   27
  SD Standalone  87.21    6,841   30
  HD HDMI pin reading: HSYNC 0.16 ns after the clock, data 2.36 ns before to 0.92 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The sine is a parabola: a column's sides are up to 6 % wider or narrower than on a true turning shape.
  - Where two columns meet is a straight cut worked out from their corners (sketch: every pixel compares the depths).
  - The lamps tint the picture (sketch: they multiply it), so strong colours of the camera stay visible in the light of the other lamp.
  - What shines through is the back's brightness only, and the picture has half its sharpness while See-through is on (sketch: the back in
    exchanged colours).
  - Every other side is mirrored all the way round (sketch: with three or five sides two alike meet once).
  - Neighbours stand a quarter of a side apart, 15 to 22 degrees (sketch: 20).
  - The sixth preset is Six Sides (sketch: the test sheet, which switch 11 gives at any time).
  - The picture's top line is black.

Checked in simulation
  Six presets beside the sketch's looks, every control at 0 / 50 / 100 %, nine extreme settings and six sizes from 1080p to NTSC and PAL in numbers;
  the numbers against the exact simulation of the chip, four whole pictures at four sizes: every pixel the same; the processor on the simulated chip
  against its emulator, word by word, in all presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a
  pixel): 8.0 to 8.3 in the picture; averaged over 4 x 4 pixels 5.7 becomes 3.1 to 3.2. Long runs: 1,500 fields of the processor in the emulator, two
  presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues of the two lamps, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - How fine detail in the picture shimmers on sides that are nearly edge-on: they are read without a filter.
