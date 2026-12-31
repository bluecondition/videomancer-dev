WOBBULATOR (programs/ron/putty)
v0.1.0 built 2026-12-31. Concept round 38 (thirty warps). Ron marked it Maybe on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  The picture stands on an old television tube, and the lines of the beam show how it bends. Slow waves push them up and down and from side to side, a
  magnet can wander over the glass and drag the picture round, and every line is thicker where the picture is light. The slider curls the whole
  raster: from a flat sheet to a fan, until it closes to a ring of two mirrored pictures, and then the ring moves up into the middle of the screen.

Controls
  K1 Side Wave        two waves down the picture push the lines to the sides, by up to 300 and 105 units (a picture is 1,080
                      units high), square law (default 38 %)
  K2 Speed            the waves run once in 25 s, up to once in 1.2 s, square law (default 32 %)
  K3 Upright Wave     a wave along the lines pushes them up and down by up to 242 units, square law: two to three waves across a
                      picture, seven round the closed ring (default 36 %)
  K4 Phosphor         below 2 % a colour tube; above, a single phosphor, its hue once round the wheel, white where the beam is
                      strong (default 0 %)
  K5 Beam Lines       up to 38 % the lines come in, from there on the picture is made of them alone; at the same time they get
                      fewer and thicker, from 230 to 38 on a picture (default 48 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Turn             Still / Turning: once round in 27 s
  S8 Magnet           Off / On: a magnet wanders over the glass, twists what is under it and pushes it apart; it reaches 506
                      units
  S9 Ripple           Off / On: a ripple of 60 units, three times as fine as the wave of K3
  S10 Raster          Endless / Edges: mirrored pictures without an end, or the raster ends and the dark tube shows, with a glow
                      along the edge
  S11 Source          Video / Osc (the test sheet)
  P12 Curl            how far the raster is curled, eased: flat, a fan, at 75 % a closed ring below the picture; from there on
                      the ring moves up to the middle (default 34 %)
  Presets: Init, Closed Ring, Green Tube, Two Magnets, Flower, Hum Bars

Engine (one latency in every mode: processing_delay_clks 56)
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  curl       the raster lies on a circle, 32,800 units in radius when it is flat, 611 when it is a ring. For every 16th pixel a unit of shifts and sums (CORDIC, 15 steps) finds the distance from the
             circle's middle and the way round it, both in points of the picture: the 15 angles are stored already multiplied by the radius. Running sums draw straight lines between those pixels
  waves      one sine for four waves: two by turns in each of two places, without block RAM
  magnet     a bell across (block RAM) times a bell down (processor), one of the two times its distance
  beam       the line's thickness from the brightness. Where the pattern moves on by more than an eighth or a quarter of a line from one pixel to the next, its mean
  processor  1,011 of 1,024 words. The field part needs 5,500 clocks, a line 276

Learned here
  - The first version was too big (9,307 cells): a square root, two logarithms and an arc tangent for every pixel. A bent raster is smooth, so
    every 16th pixel is enough, and a unit that turns the pixel onto an axis in 15 small steps gives the distance and the angle together: 2,440
    cells less.
  - Two numbers that are needed again 14 clocks later would wait in 546 registers. The same two sums run a second time, 14 clocks behind, in 70
    cells.
  - The unit's first step of every line read a word its table had given for the line before: the first 16 columns were bent wrongly. The numbers
    could not show it, because they do not know of leftovers; comparing the simulated chip with them did at once.
  - Red and blue difference stand on neighbouring pixels. Where the beam's lines were close, the two saw different parts of the pattern and the
    picture broke into specks. Now each pair has one gain for both.
  - The colour of these stores counts in 8-bit steps, so a full phosphor green is about 90 of them. Scaled to 64 it came out pale.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      90.87    6,868   28
  SD Analog      91.81    7,044   29
  HD HDMI        86.36    6,872   28
  SD HDMI        87.30    6,945   31
  HD Dual        90.24    6,968   29
  SD Dual        75.59    7,131   32
  HD Standalone  89.06    6,802   28
  SD Standalone  85.88    6,965   31
  HD HDMI pin reading: HSYNC 0.75 ns before the clock, data 3.28 ns before to 1.52 ns before it (one reading, no sweep).

Timings
  The same picture at all of them but for the number of lines: a field of 480i or 576i has too few rows for 138 lines, so there are 60 and 81 of them
  at the default setting, and they are thicker. 480p, 576p and 1080i have 4 to 11 % fewer than 1080p and 720p.

Differs from the sketch
  - The picture comes from a store of 128 x 128 points (sketch: 160 x 90).
  - The ring closes first and then moves up. In the sketch it came up while it was still open, with a dark seam from its middle to the edge.
  - The magnet stands on the glass and keeps its round shape. In the sketch it lay on the curled raster and was bent with it.
  - The number of waves goes over smoothly from a flat picture to the ring; the sketch jumped half way.
  - Lines that crowd do not get brighter (the sketch: up to a third).
  - With Beam Lines at 0 the picture has nine tenths of its brightness, not seven.

Checked in simulation
  Six presets on moving clips in the exact simulation of the chip, beside the sketch's; every control at 0 / 50 / 100 %, sixteen places of the slider
  and six sizes from 1080p to NTSC and PAL in numbers; the raster's place against the exact formula in fourteen places of the slider; the numbers
  against the exact simulation of the chip, seven whole pictures at 1080p, 720p, 1080i, 480p, 576p, NTSC and PAL: the same but for 0 to 4 pixels in a
  thousand; the outer columns of the chip's pictures; the processor on the simulated chip against its emulator, word by word, in all six presets at
  NTSC (0 differences); no number leaves its range over the whole slider in four formats. Camera noise (the same moment with two different grains, 17
  of 1,023 a pixel): 10.0 to 14.0 in the picture; averaged over 4 x 4 pixels 5.7 becomes 8.7 to 12.4. The edges of the lines tremble with it, because
  their thickness follows the brightness: 3.2 % of the pixels jump by more than 60 in the third preset (camera 1.3 %). Long runs: 1,500 fields of the
  processor in the emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, and thin lines or thick bars on HD HDMI: fine bright lines are the kind of picture that has
    brought bars before.
  - How the fine lines look on a real display at 720p and 1080i.
