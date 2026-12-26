ARDABIL (programs/ron root)
v0.1.0 built 2026-12-26. Concept round 32 ("complicated pattern generators"), approved by Ron from six stills (.ideas_work/page32/img/ardabil-0 .. 5.jpg). The law is the
page's shader (.r32_work/brief/law_ardabil.glsl); a model of it in NumPy came first (.ardabil_work/model/law.py, rows.py, circ.py) and the circuit was compared with it knot by knot.

What it does
  A knotted carpet. One rule that calls itself: a rectangle with four border colours gets a cross through its middle, whose colour is the sum of the four
  borders plus a number, on a ring of M colours; the four quarters are rectangles again, down to single knots. Round the field a wide border of squares
  between two stripes, made by the same rule. Every knot is a small raised bump with a dark gap round it, and a slow shine travels over the silk.
  The camera: the brightness of the scene in every block of 8 x 8 knots, in M steps, is added to the rule from some depth on, so the carpet is knotted
  differently where the scene is bright; and the scene lights the silk and shifts its shine.

Controls
  K1 Rule      the number added at every cross, 1 .. M - 1 (with 3 colours the knob has two places, with 16 it has fifteen)
  K2 Colours   M = 3 .. 16 colours on the ring
  K3 Drift     a number added once more at every depth, 0 .. M - 1; 0 % = the same rule at every depth, the most regular carpet
  K4 Knot Size 3.76 .. 14 units (a unit = a pixel of the 1080-line picture); the carpet grows and shrinks from the middle, the frame changes its size in
               steps: squares of 32, 16 or 8 knots
  K5 Palette   Ardabil / Indigo / Garden / Night / Neon / Peacock: a ring of 16 colours each, 8 set ones and the mixes between neighbours
  K6 Camera    how much the scene changes the knots and lights the silk; 0 % = the carpet alone (default 100 %)
  S7 Borders   One / Four: the field's four sides have one colour, or four, so that its four quarters differ
  S8 Frame     Off / On (default On)
  S9 Silk      Off / On: bumps, shine and highlights, or flat knots with a thin gap (default On)
  S10 Flow     (Colour Flow) Slow / Run: the ring moves on by a colour in 10 seconds or in 2.5, each change faded
  S11 Source   Video / Osc (default Osc: a dark room with one or two soft lights that wander; under them the blocks are knotted anew, in rings)
  P12 Depth    how many times the rule calls itself, from 2 (a bold cross in four quarters) to all the depths this knot size has, 6 to 8; between two whole
               depths the finer one fades in, so the slider has no steps (default 100 %)
  Presets: Init, Indigo, Garden (S7), Neon (S8 and S9 Off, S10 Run, Depth 60 %), Night (Video), Peacock (Video, Depth 85 %) = the six stills; and two that are
  not on the page: Kilim (S7, S9 Off, 5 colours, Depth 55 %, Video) and Big Knots (Knot Size 100 %, 9 colours, Video).

Engine (one latency in every mode: processing_delay_clks 76)
  Shell of round 32 (timing classes, own avid, Osc, smooth camera, processor, output with [1 2 1] on Y, U and V, white at 767).
  row machine  while a row of knots is on the screen the next one is worked out. The row's rectangles are taken depth by depth from a list (256 places): a
               rectangle gets its cross's colour (five numbers added on the ring, in pairs), writes "from here on this colour" into a row of 512 marks, and
               puts the one or two of its quarters that the row goes through at the end of the list. Four stages of two clocks; at most 495 rectangles and
               1,192 clocks a row. The frame, its stripes and squares and the thick middle lines are marks and rectangles of the same kind
  pass         runs behind the beam during the last line of a row: carries every mark on to the next one, looks the colour up and writes the finished row,
               three clocks a knot. A knot's light = its own colour + the one it fades to + its big block's, all three from one table that the
               processor fills afresh every field with the weights already in it
  camera       the smooth picture at the middle of a block of 8 x 8 knots, times M: for the lower half of the picture three rows above the block, for the
               upper half in the row after it (used in the next field). A block keeps its number until the light is a quarter of a step beyond the border
               (2,048 numbers). Range measured in the last field
  light        everything that multiplies is added as attenuation, 64 to an octave: bump, gap, row, camera, shine; one table and a shifter back. Times
               the colour's red, green, blue, plus the highlight, through a curve that bends strong light, then Y Cb Cr
  processor    about 41,000 clocks a field, 484 words of 512: knobs (held, glided), knot size and four divisions, steps, depths, the rule's numbers, the guard stripe's
               32 places, the ring's colours with their fade and the 512 places of the colour table, the shine's direction
  RAM          processor 4, camera ring 1, smooth camera 1, rectangles 4, marks 4, finished row 3, colour table 3, blocks 2, shine 1, camera's light 1 = 24

Learned here
  - A rule that divides a rectangle into four, seen one row at a time: work through the row's rectangles depth by depth from a list, not knot by knot down the
    tree. A row of 393 knots needs at most 495 rectangles; the walk for every knot would need up to eight steps a knot.
  - "From here on this colour" marks plus a pass that carries them on: the irregular work (frame, stripes, squares, thick lines, crosses) writes in any
    order, the regular pass needs no idea of what it paints. The pass wipes behind itself.
  - Fades cost nothing when the once-a-field processor writes the colours with their weights already in them: the pass adds three table words.
  - Whole numbers taken from a camera need a hold: a block keeps its number until the light is a quarter of a step beyond the border. And they must be
    taken once a field: taken in every line of a row of knots, a steep change of light inside the row led one block over the hold and back, and it
    flickered. It showed only in a long run of a still, noisy scene; the average said nothing (.02 % of the picture).
  - A shell fault (smooth camera of the round-32 base): where the camera is quite black for about 100 pixels the running mean along the line ran below 0 and so
    to full white: a bright spot in a black area. The step comes one clock late; adding 31/64 to the light in the difference cures it, without a cell.
  - The base's Osc starts its waves at the first pixel of the line. SD shows the 4:3 middle, so there they have to start 240 units on; else its lights lie
    elsewhere on the carpet than at HD.
  - A sum whose two operands share their sign bits (x + 2x, x + 8x of a signed x) can hang the router (dupin lists it): add the magnitudes below the sign
    bit and put the sign back on.
  - The first pixel's place counts from the middle, half a pixel times (width - 1) back: with width instead the rim is a pixel wider on one side.
  - Light added in steps of 1/64 octave: the depth of the gap between knots had to follow a square law of the knot's size to match the shader's.
  - Checking: the processor's program runs in an emulator and hands its numbers to a model of the row machine; the picture of the circuit is compared with
    that knot by knot, also while the knobs move. A field shows the numbers and the colour table worked out in the field before; pair them so.

How it differs from the stills
  - The carpet is the same, knot by knot, for every rule, number of colours, depth, knot size and frame (about 200 settings compared, no knot different).
  - With the camera single blocks of 8 x 8 knots have other numbers than on the page: the box's smooth camera is a little softer and a few lines late, and
    a block holds its number. The character is the same, the detail in the two Video stills is not.
  - The ring of colours never stands still, so a still shows a moment: the colours of Neon (Run) are the page's once in every round.
  - The overall light is within 3.5 % of the stills in all six.
  - Not on the page: two presets (Kilim, Big Knots) and the Osc's wandering lights.
  - The smooth camera runs on into the first pixels of blanking at the right edge. Against a cured copy (a white field and three clips, 1080p, 720p, 480p, 480i) the
    mean light of each of the last 12 columns differs by at most 1 of 1023, so it was left. The shell for new programs has it cured.

Sizes
  1080p, 1080i and 720p give the same carpet over the whole range of Knot Size. SD shows the 4:3 middle, so the frame's left and right sides are outside the
  picture; knots are square. The smallest knot is 3.76 units at HD and 576p, 4.5 at 480p, 5.2 at 576i and 5.7 at 480i (a row must be at
  least as high as the machine needs); Knot Size stands still below that. The first still's knots are 4.9 units, so Init at 480i and 576i has slightly larger and
  fewer knots than elsewhere. At SD a knot of that size is about 2 1/2 pixels wide and a line or two high: a coloured dot, its bump can't be seen.
  With 480i, 576i and 1080i both fields draw the same lines (the hardware gives no field number).

Checked in simulation (the real circuit at real line and field timings, random data where a block RAM is read while it is written)
  - knot by knot against the model, without a camera: M = 3, 5, 9, 16 at four knot sizes and nine places of the slider with random rules, drifts, borders
    and frames at 720p: 144 settings, 7.4 million knots, none different; the same list shorter at 480p and 480i; two settings at each of the fifteen timings
  - with a made-up, still camera picture: the blocks' numbers exact but for a few that sit on a border
  - all six looks beside the approved stills at 720p and 1080p; every knob at 0 / 50 / 100 % and every switch; faces, a woman and a dancer in motion
  - knobs turned slowly, knobs thrown and switches thrown while it runs (720p, 1080i, 480i): every field is one whole carpet of one setting, no torn row
  - flicker, one frame of the man held still with fresh camera noise, 720p60, knobs at rest: the light of a pixel changes from field to field by .6 to .7 of 1023 on average;
    the part of the picture that changes by more than 64 is .000 % (Init, Kilim, Night, Peacock) and .001 % (Garden: one block in the frame's corner took its new number once
    and kept it). No block took another number in 39 fields (Night, Peacock, and Big Knots with the faces)
  - the ring over the end of a step and once round, M = 3, 7, 16, S10 on Run: a field's mean change stays under .6 of 1023, no jump. The clock of the shine
    (18 minutes round) and of the Osc (2 1/4 minutes) wrap at whole waves
  - power-up: two black fields, then the picture, no flash; first and last columns and lines
  - the row machine's clocks: at most 1,192 a row; the tightest is 480i with 956 of 1,087

Only hardware can tell
  - how the colour of single knots comes through: the box sends colour at half the pixel rate, and at 1080p the first still's knots are 4.9 pixels wide.
  - whether the ring's pace (a colour in 10 seconds) and the shine are lively enough, or S10's 2.5 seconds too much.
  - thick HD HDMI bars: many hard edges, but they stand still; the output smoothing is in and white is at 767. They would show while Knot Size moves.

Build (stock)
  8 of 8, no timing miss, all on seed 2 ([firmware] seed = 2: on seed 1 the HD HDMI HSYNC pin read -1.82 ns, below the -1.1 that has been good; on seed 2 it reads -0.61 ns).
  config           Fmax MHz   LC     RAM
  HD Analog         92.61      6,207  24
  HD HDMI           91.78      6,191  24
  HD Dual           83.47      6,323  25
  HD Standalone     86.17      6,221  24
  SD Analog         87.97      6,359  25
  SD HDMI           96.53      6,233  27
  SD Dual           79.61      6,429  28
  SD Standalone     88.87      6,379  27
