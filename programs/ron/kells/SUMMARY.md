KELLS (programs/ron root)
v0.1.0 built 2026-12-26. Concept round 32 ("complicated pattern generators"), approved by Ron from six stills (.ideas_work/page32/img/kells-0 .. 5.jpg). The law is the
page's shader (.r32_work/brief/law_kells.glsl). A model in whole numbers came first (.kells_work/model.py), then one that follows the circuit bit for bit (exact.py),
and the simulated circuit was compared with that pixel by pixel.

What it does
  A page of knotwork without an end. The page is a lattice of tiles; in a tile two ribbons cross, or the crossing is cut open and two bends part.
  One rule on the tile's place in a mirrored panel says which. A second knot of the same kind runs in the ribbon's own plane (along it and across
  it), and a third in the plane of the second one's strands. Colours run along the ribbons and step on inside the strands. The page drifts.
  The camera is the ribbons' width: bright = swollen, dark = a thread. What a ribbon holds goes by its own width in pixels: below 76 units
  its strands get thinner and the dark between them lighter, at 30 it is one plain colour with a rim. (A unit = a pixel of the 1080-line picture.)

Controls
  K1 Knot      Iona / Durrow / Tara / Ardagh / Lichfield / Armagh / Kells / Cashel / Skellig / Lindisfarne / Echternach / Clonmacnoise: twelve rules,
               mirrored panels of 2 .. 7 tiles, three ways the colour runs; the second knot's rule goes by it too (default Kells)
  K2 Breaks    0 .. 16 of 16 crossings cut open, and 0 .. 4 of 8 in the second knot (default 25 %)
  K3 Strands   the second knot has 2 / 4 / 6 / 8 strands (default Six). How many of its tiles go into one of the page's is worked out from K3 and K4, so that
               its tiles stay square; the third has 4 strands in a second knot of two, else 2
  K4 Ribbon    the ribbon's width, 42 .. 86 % of a tile (default 70 % of the knob = 73 %), and with it the strands' own: 74 .. 56 % of theirs
  K5 Colours   Vellum / Jewel / Gold / Peacock / Rose / Moonlight: six colours, rim and ground (default Vellum)
  K6 Camera    camera strength (default 100 %): black thins a ribbon to 8 % of a tile, white swells it to 1.35 x K4's width, never above 92 % of a tile.
               0 %: all ribbons as K4 says
  S7 Upright   Off = ribbons on the diagonal, On = level and upright (default Off)
  S8 Cloth     the page waves (default Off)
  S9 Enamel    Rich = rounded, with rims and shades; Flat = flat colours without rims (default Rich)
  S10 Flow     the colours run along the ribbons: Drift, or Run, five times as fast (default Drift)
  S11 Source   Video / Osc (default Osc: three slow waves of light about a middle grey; the ribbons swell and thin a little)
  P12 Closer   a tile is 104 units at 0 %, 219 at the default 25 %, 2,048 at 100 %; the drift slows down with it (headline)
  Presets: Init, Inside a Ribbon, Gold Ropes, Peacock Mat (S7), Rings & Threads, Face in Knots (Video).

Engine (one latency in every mode: processing_delay_clks 56)
  Shell of round 32 (timing classes, own avid, Osc, smooth camera, processor, output with [1 2 1] on Y, U and V, white at 767).
  place      one adder an axis: a step a pixel; after a line 16 words from the processor's memory are added (a line down, the width back), at the field's
             start another 16. No register holds a row's start
  width      the camera's light goes through a table to the width (the processor writes it) and is then made smooth: 1/32 along the line, 1/16 down
  tile       the tile's number folded into the mirrored panel by a table; rule table; for a cut crossing the nearer of the two corners
  corner     distance and angle round it in 11 turns (CORDIC); a crossing goes through the same registers untouched
  ribbon     place across x 1 / width (table with slopes) = -1 .. 1 from edge to edge. Below 1/8 of a tile the table is read at twice the width and the
             product doubled. Rim = an eighth of the half width, at least 2.4 units. Where two bends touch: a seam. Black, then a shadow, beside a ribbon on top
  2nd knot   the same tile once more, in along / across, with straight corners
  3rd knot   once more in the plane of a strand; round a corner "along" is the ratio of the two distances (1 / sum from a table)
  how much   m = the width here: e2 = (z2 - m) x f2 and e3 = (z3 - m) x f3, 0 .. 255, four numbers from the processor. Strand width - e/2, none below 64 of 256,
             so no hairlines; the dark between them - e
  colour     shade, shadows, the camera's light and the palette are logs (64 an octave) and are added; two tables lead back. U on even, V on odd pixels
  processor  669 words of program, 323 of numbers and tables, 32 of lists: all 1,024 used. About 65,000 clocks a field at 1080p, the view's numbers after 6,500; the tables
             for width, shades and palette are written a few pieces a field
  RAM        processor 4, sync ring 1, smooth camera 1, width 1, tile numbers 2, rule 1, the cloth's wave 1, 1 / width 1, 1 / distance 2, delays 6, shades 1,
             palette 2, back from the logs 2, the processor's table 1 = 26

Build (stock)
  8 of 8 on the builder's seed 1 (HD Standalone on the stock fallback, seed 2: seed 1 stalls in the router), no timing miss.
  HD HDMI pin skew at seed 1: HSYNC -.53 ns, data -2.95 .. -1.06 (one reading, not swept)
  config           Fmax MHz   LC     RAM
  HD Analog         90.30      6,256  26
  HD HDMI           90.30      6,253  26
  HD Dual           90.30      6,382  27
  HD Standalone     89.71      6,300  26
  SD Analog         90.30      6,421  27
  SD HDMI           82.43      6,299  29
  SD Dual           90.30      6,491  30
  SD Standalone     90.30      6,437  29

Learned here
  - Three patterns, one inside the other, need no recursion: the place along and across a ribbon is a flat plane again, so the same tile circuit is written
    down a second and a third time, each behind the one before. 56 clocks deep, one pixel a clock.
  - Detail must go by pixels and not by shares of a tile. The first version thinned a ribbon's strands by its width in tiles; at a higher zoom a thread kept a
    crowd of hairlines and its rim jumped where it became a ribbon. In pixels (with the zoom in the two factors) it grows out of the thread.
  - The box carries U and V on alternate pixels: a coloured line under 2 1/2 pixels comes out in false colours. Let no strand begin that thin.
  - One over the width runs out of its table for thin ribbons (1 / x above 8). Read the table at 2 x and double the product: one more bit, exact again.
  - Colour as a sum of logs: shade x shadow x light x palette is one adder each, and U and V (sign and size) go through the same sum.
  - The page multiplied by the camera's light before its tone curve. Behind the curve, where the tables already hold its result, half of that gives the same look.
  - A program memory that is full: scalars fit into the unused places of tables that need only seven of eight words.
  - Edges without smoothing look ragged where a strand is nearly level or upright. One more bit in every position changed nothing that could be seen (tried in the
    model): the positions are already within a third of a pixel. Don't spend cells there.

How it differs from the stills
  - The third knot begins at strands 26 units wide, with lines of 3 units (page: at 24, with 2); in Init it is not there yet, in "Face in Knots" it is.
  - The page's ground is slightly cloudy, here it is one colour, as light as the cloud's middle.
  - The camera's picture is a little softer and lags a few lines; ribbons are thinned by the smooth picture only.
  - The Osc's waves (not on the page): ribbons between .43 and 1.28 of their set width.

SD and 720p
  1080p, 1080i and 720p give the same page. SD shows the 4:3 middle of it; rings are round. A unit is .67 pixels at 720p and .44 lines at SD, so the finest strands are
  thinner than a pixel there and the third knot reads as a texture. With 480i, 576i and 1080i both fields draw the same lines (the hardware gives no field number).

Checked in simulation (the real circuit at real line and field timings, random data where a block RAM is read while it is written)
  - all six presets at 1080p, and three of them at 720p under a flat grey camera of seven strengths (64 .. 520), against exact.py: no pixel different. Init and
    Peacock Mat at all fifteen timings: none either, but for one to five pixels on an edge at 480i and 576i, where the smooth width is a 4,096th of half a tile off
  - the processor's numbers against the formulas they come from: within 1 .. 3 units
  - all six stills beside the circuit at 720p; every knob at 0 / 50 / 100 % and every switch; six picture sizes; a man, dancers and a street in motion
  - camera noise: the same moment with other noise changes .6 .. 1.4 % of the pixels by more than 64 of 1,023, 3.2 % in Inside a Ribbon (edges of strands move)
  - power-up: the same picture whether the labelled knobs hold their label's number or a position, and two of them turned later act; outermost columns and lines

What only hardware can tell
  - Whether the fine strands are calm on HD HDMI while the page drifts: many sharp, coloured edges. The output is smoothed [1 2 1] and white is at 767; if it bars, widen
    the chroma smoothing first (CLAUDE.md, wrinkle).
  - How quickly the ribbons should follow the camera: they do so at once, field by field.
  - Whether the colours' Drift is lively enough at rest.
