RECALL (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Colours has 5 named settings (Spectrum, Bone, Ice, Two Inks, White) instead of numbers; it starts on Spectrum as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-28. Concept round 34, the contact sheet of crossbreeds: Regress's holes in the dark x Contrail's kept moments. Ron ticked it
from one still and said "build the approved". The still fixes only Init. Every control, the motion, the filling after power-up and the five other
looks are the builder's, not things Ron approved.

What it does
  The dark parts of the scene are holes, and in them stands the scene of a moment ago: smaller, as a flat shape in one colour. Its own dark parts
  are holes too, onto the moment before that, six real moments deep and then the oldest again, toward a place that wanders slowly over the screen.
  Every moment goes steadily back from hole to hole and changes its colour on the way; the newest one grows out of its lights behind the live
  picture. What moved a moment ago is still there, a little further off. The live picture stands in front (S10), cut out by its own light.

Controls (Regress's panel; K4 and S9 now mean the keeping, S10's "Copies" are "Moments")
  K1 Distance     each moment 1.12 .. 1.9 times smaller than the one before it (default 23 %)
  K2 Twist        each moment turned by up to 40 degrees against the one before it, either way; the middle is straight (default 0)
  K3 Shading      0 % flat .. 50 % a smooth relief .. 100 % three flat steps (default 50 %)
  K4 Speed        how often a moment is kept and how fast the moments go back: 0 % never .. 100 % one every 0.9 s (default 41 %, one every 2.2 s);
                  below a quarter the place all shrinks to slows down as well
  K5 Colours      1 Spectrum, 2 Bone, 3 Ice, 4 Two Inks (a moment keeps its ink as it goes back), 5 White (default 1)
  K6 Camera       camera strength (default 100 %). Toward 0 % a soft ball in a ring comes through, which drifts
  S7 Endless      Off / On: beyond its border a moment is hole, or it goes on mirrored
  S8 Holes        Dark / Bright
  S9 Travel       Moving / Held: no new moment is kept, the ones in the holes stay; the live picture and the wandering go on
  S10 Front       Moments / Real Picture (default Real Picture)
  S11 Source      Video / Osc
  P12 Opening     the line between solid and hole at 0.02 .. 0.80 of the scene's range (default 52 %) (headline)
  Presets: Init (the still), Two Inks, Whirl, Bones, Only Moments, Slow Light.

Engine (one latency in every mode: processing_delay_clks 32)
  Regress's engine whole (Burst's shell, automatic levels, twelve layers as looks into a small store, blocks of 4 x 4 pixels, edges to an eighth
  of a pixel, a processor once a field), with a ring of small pictures where Regress had its map. Everything is in units of a 1080-line picture.
  map        80 x 45 cells of light, 24 units each, smoothed both ways, levelled. It is not stored any more
  ring       the mean of every two by two cells of it: 40 x 23 cells of 48 units, four bits, eight small pictures in the map's eight block RAM.
             The two steps down have a step of their own whose lag is exactly one row, so the mean of two rows is the scene at the middle of the
             ring's row and nothing needs an offset. A cell keeps its value until the new one is 5/8 of a step from its middle; then it takes
             the new value whole, at every timing
  now        two of the eight take turns: one is written while the other, whole, is read as now (by the front layer of S10 = Moments, by the
             hold, by the map under the live picture). No reader ever meets the writing
  keeping    nothing is copied. The two move on by one small picture, the oldest moment's, and the one just filled stays behind as the newest
             moment. Six moments are kept. It can be done only in a field after the pair's first picture was written; if the travel gets there
             a field early it waits that one field (3 fields in 700 at Init)
  travel     against Regress it goes back: between two keepings every layer goes one step into the depth; at the keeping every moment is the
             layer behind from now on, at the place where it just stood, so nothing jumps. An ink stays with its moment
  layers     layer n reads the n-th moment back, behind the sixth the oldest again; while four lines are drawn the blocks of the next four are
             worked out, layer after layer, one look a clock (Regress)
  a look     height between four cells, slope both ways; two looks a quarter of a cell to either side across the corner, in turn, and Regress's
             running mean 1 2 1 take the creases off the 48-unit cells
  border     S7 Off: up to its border a moment keeps its last cell whole; beyond it the height falls to nothing over one cell
  front      half the live light (the mean of four pixels; a line's first three pixels take none from before the line), half the map, against
             the line of the layers
  power-up   the clocks start where the still was drawn (40 s). The ring is empty: six moments are kept three fields apart from field 21
  processor  1,000 of 1,024 words, once a field: knobs, levels, travel, keeping, ten words of steps, a small picture and a colour for every layer
  RAM        ring 8, blocks 8, processor 4, picture ring 2, layers' steps, their colours, cells, column, delays 1 each = 27 (Regress's)

Learned here
  - A small store made from a finer map must take MEANS. Keeping every second cell of every second row drew an edge up to 7 units to one side,
    by where it lay in the 48-unit grid; a rectangle whose edges both lay on the grid read as a shift of 7.6 across and 9.3 down. It was not an
    offset: three scratch copies with other smoothing gave -9.4 and -5.3 across where a model of the sampling said -9.3 and -5.5.
  - A mean of two rows taken through two one-pole steps lags. Give the steps down a step whose lag is one row (2 (64 / step - 1) = 1, step 42):
    then the mean of rows 2m+1 and 2m+2 is centred on the ring's row m and no reader needs an offset. Measured after: 0.6 across, 0.7 down.
  - A border where the height is half AT the border eats what is thin and bright at the picture's edge (the still's bars at the right came out
    as thin dim lines; the law cut hard at the border and did not show it). Keep the last cell whole up to the border, fall beyond it.
  - Four-bit cells rewritten in place tear. Every rewritten row changes whole levels at once, and a layer that reads the picture while it is
    written (the front layer of S10 = Moments) showed straight cuts and stairs on everything that moved. Regress's cure (the newest row in small
    steps) needs eight bits. Two pictures in turn cost one moment and no cells: the circuit already wrote every cell whenever written and read
    differ, for the field of a keeping, so it was eighteen words of the processor's program.
  - A change of the processor's program alone keeps the placement: the stock build's HD Analog is pack.sh's to the cell and the MHz.
  - The key's mean of four pixels took black from before the line into a line's first three pixels: where the picture at the left border was
    only just above the line, three columns were cut on rows that changed with the noise. The MEAN of the first columns did not show it; count
    the rows whose first column is under half of the fifth (tools/edge.py). Regress had the same; mended there in v0.1.1 (2026-12-28).
  - Put a choice between flip-flops, not on a block RAM's output in front of an adder: the first version of that fix cost 6 MHz.
  - Nothing copied: a keeping that only moves a number costs no clocks and no cells, and the layers' small pictures are a subtraction.
  - Look at the small pictures themselves at every timing class (S10 = Moments puts "now" on the screen), not only at the finished look: the
    live picture in front hides a ring that is wrong. Two faults sat behind it until the last sheet of sizes.
  - At SD a cell has 9 clocks and a pass's steps run on into the next cell. A value that is loaded once a cell (the hold's old value, at
    clock 6) is the NEXT cell's by clock 15: what a late step needs must be kept in a register of its own. It showed only when held cells
    began to be written (the two "now" pictures): at 480p and 576p the small pictures became upright stripes two cells apart.
  - A map of eight bits that goes part of the way to the new value on every pass cannot be cut to four bits as it is. A quarter of the way
    moves a four-bit cell only when it is two steps off, so at interlaced timings (the base goes "half of the way in all" there) the small
    pictures stayed up to two steps wrong: at 1080i "now" was 14 % darker than at 1080p. With a hold of 5/8 step the write can go all the
    way at every timing; the flicker did not rise (480i 0.09, 1080i 0.07 of 1,023 a field on the moments alone).

How it differs from the still on the page
  Beside it at 720p, the clip "eye", the copies in the same phase of their travel (.r34_work/view/recall_page.jpg): the same picture. Mean
  difference 8.7 of 255, light 36.4 against 40.5. (The law of this build against the still: 6.9, light 37.9.)
  - Six moments are kept, as pictures of 40 x 23 cells in 16 levels; the sketch behind the still kept twelve of 64 x 36. Behind the sixth the
    oldest is shown again. Shapes in the holes are rounder, and what is fine in a moment (a rim of the glasses, a finger) is not in it.
  - The bars at the right, far layers at their border, are there but dimmer and narrower than the still's.
  - The whole picture is a tenth darker. Measured on that sheet, a little over half of it is in the holes (the moments' coloured shapes are
    dimmer and smaller, the bars most of all); the rest is at the cut edges of the live picture. Where the live picture is solid (the face,
    the forehead, the things at the left) its light is 96 to 100 % of the still's and its colour the same.
  - A bright thing at a moment's border stands up to half a cell beyond its frame (the border keeps its last cell whole).
  - The front layer of S10 = Moments and the map under the live picture are one field older than the live picture.
  - At about every second keeping the travel waits one field (see Engine). It shows as nothing in the pictures looked at.
  - Whirl is brighter than the law's picture of it: the chip takes its levels from the scene, the law has fixed ones.
  Weak, and the builder's design, not a fault: with S10 = Moments the layer in front grows from its lights during the first 70 % of the time
  after a keeping. A layer is dark at its rim (Shading), so the new one begins as a dark patch on the brightest places (at Init dark brown
  on the crimson face, sim/p480.jpg) and opens from there. That is what the law says (its line "the nearest one grows from its lights");
  the law was not drawn beside the chip at that phase.

Sizes
  1080p, 1080i and 720p give the same picture. SD (480i, 576i, 480p, 576p) shows the 4:3 middle of it (240 .. 1680), with the same shapes in
  the same places; round things stay round. Mean light of one scene at 1080p / 720p / 1080i / 480i / 576i / 480p: 325.4 / 325.3 / 325.2 /
  324.7 / 325.2 / 324.6 of 1,023 (.r34_work/view/recall_sizes.jpg).
  What SD changes:
  - A moment is the camera's picture, and at SD that is the 4:3 middle. A hole near the left or right border, which at HD shows the side of
    an older moment, shows nothing there at SD (in the sheet the magenta shape left of the chin is missing).
  - The automatic levels are taken from that middle only: a scene whose sides are much lighter or darker than its middle is opened at
    another light than at HD.
  - Blocks are 4 x 4 pixels at every size (Regress): at SD they are twice as large against the picture, and at 480i and 576i each stands
    for eight lines, so outlines far down in the depth are coarser.
  - The place all shrinks to wanders within 0.14 of the width and 0.12 of the height of the middle, so it stays inside the SD picture.
  720p: blocks are 6 units of 1,080 where 1080p has 4; no difference shows in the sheets.
  1080i, 480i, 576i: the camera's two fields are different lines, and the live picture in front shows that as it comes; the small pictures
  do not flicker with it (see the flicker table).
  A field counts as one sixtieth of a second, at 24, 25 and 30 pictures a second as two: at 50 and 25 Hz everything runs 5/6 as fast, at
  24 Hz 4/5 as fast (by design, not timed in the simulator).

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written)
  The program was changed once more after the first full round of checks (the SD and interlaced faults above). At 1080p and 720p the
  changed circuit gives the build before bit for bit (two runs of 150 and 75 fields, no value differs), so what was run at those two sizes
  before the change stands; everything at 1080i and SD was run again after it.
  - Init beside the still, 720p, the clip "eye", 1,036 fields after power-up with the copies in the still's phase: difference 8.7 of 255
    (.r34_work/view/recall_page.jpg). The five other looks beside the law's pictures, about 1,000 fields each (recall_looks.jpg)
  - every knob at 0 / 50 / 100 % and every switch, from Init, on a moving clip (recall_knobs.jpg)
  - P12 and K1 to K6 turned from 0 to 100 % in twelve fields and back while it runs: no jump but the sweep's own; the five switches thrown
    one after another: one field of change each (Source two), then the picture as before
  - power-up: black holes until field 20, the moments come in from field 23, all six by 39, nothing garish. A cut to another scene: two
    fields of change (142 and 74 of 1,023), then about 30 calm fields in which the holes still show the old scene's moments
  - a keeping, 40 fields round it, on a still scene at 720p and 1080i and on a moving one at 720p, 1080i and 480i: no jump (still 4.5 to
    4.7 of 1,023 a field at 720p and 5.1 to 5.3 at 1080i all through; moving 6.1 to 7.7 at 720p, 10 to 11 at 1080i, 17 to 18 at 480i, the
    last two under the camera's own change). A keeping on a still scene at SD was not run
  - moving clips at 1:1: street at Init and the dancer at Only Moments at 720p, street at 1080i and 480i: no tear, no teeth, the first 60
    lines as the rest (.r34_work/view/recall_film.jpg, recall_film_dance_onlymoments.jpg)
  - the same picture at 1080p, 720p, 1080i, 480i, 576i and 480p (recall_sizes.jpg), and the small picture "now" on the screen (S10 =
    Moments) at 480p, 576p, 480i, 576i, 720p, 1080p and 1080i: the same picture at all of them
  - a still scene without noise at all fifteen timings: the progressive ones of one size at most 0.006 of 1,023 apart; 1080i against 1080p
    3.5, 480i against 480p 3.7, 576i against 576p 3.4 (a field shown with its lines doubled)
  - S7 and S8, each and both, at 480i beside 720p with Distance at 50 %: the same kind of picture at both (S7 on fills what lies beyond a
    layer's border, S8 on turns the key round); at 480i the layers' borders lie nearer the middle, as said under Sizes
  - a rectangle through the ring: its edges within 0.6 units across and 0.7 down. A layer's frame with S7 off: whole on all four sides; with
    S7 on and a twist: no dark strip at the screen's edges
  - the first and last columns and lines: a flat picture is flat to the last column at 480i and 720p; on the moving clip at 480i two or
    three rows have a dark first column, the same rows every field (a dark thing at the border). Columns and lines at the six sizes as
    light as their neighbours
  - steps from one pixel to the next: light at most 203 of 1,023 at the six sizes and 302 at Two Inks at 1080p (329 pixels over 220);
    colour at most 208, none over 220
  - the processor's program in an emulator, 8 settings x 700 fields: the picture read as now is the one written the field before and never
    the one being written, no moment is ever written, the layers' pictures, the travel within range, the longest run 32,434 clocks
  - camera noise on a held frame, fresh noise every field: mean change of the light a field (of 1,023) / % of the picture that changes by
    more than 16 / by more than 64. Travel held (S9) unless said. In Init most of it is the live picture's own noise; Only Moments shows
    the small pictures alone. At interlaced timings the camera's two fields are different lines: its own numbers are in brackets
      720p60    Init man 4.53 / 3.37 / 0.004 (travel on: 4.63 / 3.40 / 0.004)      Init jacket 2.40 / 2.79 / 0.018
                Two Inks dance 4.54 / 3.46 / 0.051     Whirl jacket 2.50 / 2.39 / 0.021     Bones hall 4.77 / 2.97 / 0.038
                Slow Light street 1.39 / 2.65 / 0.151  Only Moments faces 0.23 / 0.15 / 0.014 (travel on: 1.90 / 2.13 / 0.400)
      1080p30   Init man 4.55 / 3.30 / 0.004
      480p60    Init man 4.66 / 3.95 / 0.006           Only Moments faces 0.06 / 0.06 / 0.001
      1080i60   Init man 5.18 / 5.23 / 0.098 [12.1 / 27.1 / 0.05]      Only Moments faces 0.07 / 0.05 / 0.004     Only Moments hall 0.10 / 0.09 / 0.010
                Bones hall 12.71 / 21.83 / 3.159 [20.8 / 44.1 / 5.15]
      480i60    Init man 7.04 / 10.34 / 0.632 [14.4 / 33.5 / 0.76]     Only Moments faces 0.09 / 0.12 / 0.009 (travel on: 1.71 / 2.21 / 0.311)
                Only Moments street 0.76 / 1.11 / 0.226                Two Inks dance 9.47 / 10.63 / 2.010 [16.9 / 33.8 / 2.68]
      576i50    Init man 6.52 / 9.05 / 0.444
  Not checked: a pixel-for-pixel comparison with a model; a knob crept slowly (in the simulator only sweeps of twelve fields; the emulator
  has the processor's numbers at eight settings); the switches in combination beyond S7 with S8 and the presets' own; power-up, a cut and
  the knob sweeps at 1080i and SD; the five other looks at other sizes than 720p; 576p and the 24 / 25 / 50 Hz timings beyond one still
  scene; Osc in more than one picture; a line start that wanders by a clock.

Only hardware can tell
  - the hue. The program draws its own colours; if the first moment is not magenta to violet in Spectrum, U and V are swapped there.
  - the tint of the live picture, which can change with the placement on HD HDMI (CLAUDE.md, camera colour).
  - thick HD HDMI bars: strong colours meet at hard edges that move. The output's [1 2 1] is in and light ends at 768; colour steps from one
    pixel to the next stayed at 208 of 1,023 or under, so the wide colour smoothing was left out. Light steps reach 302 at Two Inks.
  - how calm the edge of the live picture is with a real camera on hair, leaves and patterned clothes.
  - whether a still camera makes it look like Regress: then every moment is the same picture, and only the colours by depth and the slow
    going back tell them apart.

Build (stock)
  8 of 8, no timing miss, the default seed on every config (51 to 59 s each).
  config           Fmax MHz   LC     RAM
  HD Analog         93.62      6,845  27
  HD HDMI           89.06      6,850  27
  HD Dual           96.62      6,939  28
  HD Standalone     87.54      6,764  27
  SD Analog         88.62      6,982  28
  SD HDMI           77.54      6,875  30
  SD Dual           93.34      7,073  31
  SD Standalone     95.02      6,915  30
  HD Analog on other seeds: 86.95 (2), 93.62 (3; the tool printed seed 1's number and path for it, not looked into).
  HD HDMI pin reading on seed 1 (89.06 MHz, the stock build's placement): HSYNC 1.03 ns before the clock, data 3.01 to 1.62 ns before it (one reading).
  Size gate: 6,845 cells and 27 block RAM against 7,000 and 27. No restructure, no cut. Block RAM is full: SD Dual has one left. The processor
  has 24 words left.
  Synthesis alone: 4,213 LUT, 3,200 flip-flops, 1,893 carries; no block RAM read where it is written by the tools' count; no self-add.
  This is the second stock build. The first (6,827 cells, 92.85 / 82.15 / 94.36 / 93.76 MHz on the four HD configs, HD Standalone on the
  builder's second seed after a stopped route) was of the program before the SD and interlaced faults were found; its vmprog is not the one in out/.
