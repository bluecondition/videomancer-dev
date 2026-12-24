BURST (programs/ron root)
v0.1.0 built 2026-12-24. Concept round 29, approved by Ron from six stills. The controls are the page's; K6's own scene and two of the presets
come from the spec.

What it does
  A zoom blur of the live picture in which each colour flies at its own speed: red goes a short way, blue the farthest, green between them. Every
  bright edge opens into a rainbow, in big, soft, saturated beams. The live detail lies on the beams, sharp, so the scene is never lost. The
  middle is calm, the rim fast.

Controls
  K1 Colours Apart  red flies the first part of the way, blue the last: 0 .. 62 % of the way between them (default 90 %). At 0 % a white zoom blur
  K2 Blur Detail    the live detail on top x 1.25 .. 0 (default 40 %)
  K3 Lights Only    0 % the whole scene flies .. 100 % only its lights (x 3.3 m^3, m = the strongest of R, G, B), and they keep their strength on the
                    way (default 30 %). Above about 75 % Distance adds to it by itself
  K4 Centre Wander  the middle moves up to 33 % of the width and 26 % of the height away, once round in 17 and 23 seconds (default 0 %)
  K5 Saturation     colours x 1.1 .. 2.3; Distance adds up to 45 % (default 60 %)
  K6 Camera         camera strength (default 100 %). Toward 0 % the program's own scene comes through: four white round lights on slow orbits
  S7 Motion         Fly / Turn: the light swirls round the middle, up to 109 degrees
  S8 Keep Scene     Off / On: red, green and blue are each at least as bright as in the live picture (x 0.86)
  S9 Direction      Outward / Inward
  S10 Picture       Normal / Negative
  S11 Source        Video / Osc
  P12 Distance      0 % the plain, sharp picture; the effect fades in up to 12 %; at 100 % light flies to 4.5 times its distance from the middle
                    (inward to 0.43 times) (default 70 %) (headline)
  Presets: Init, Inward (S9), Turn (S7), Close-up, Lamps, Lights Only, Keep The Scene (S8), Negative (S10).

Engine (one latency in every mode: processing_delay_clks 44)
  Shell of the round 26 base (timing, input, Osc, output with [1 2 1] on Y, U and V, white at 767). Everything is measured in units of a 1080-line
  picture.
  cells      60 x 34 of 32 x 32 units (45 x 34 on 4:3), 8 bits, in five planes: red, green, blue, the plain light, and a spare one. Running sums of
             8 x 8 samples a cell; at the end of a row they become R, G, B, lifted by K3's curve
  blur       17 passes between two pictures. Green moves by half of K1's distance, blue by all of it. Then five passes for each colour: half of the
             cell and half of what lies one step further along, steps of 1/32, 1/16, 1/8, 1/4 and 1/2 of the way, so a beam is the mean of 32 places.
             The planes lie in four banks (row even / odd, column even / odd): four neighbours a clock, 2 x 2 cells in five clocks. A pass reads one
             plane and writes the spare one
  hand-over  finished rows go two rows ahead of the beam into a small RAM of four rows. On the way each colour gets its bend, light and saturation
             (one small multiplier, 40 clocks a cell), so a pixel only has to add
  surfaces   red, green and blue less the plain light, as quadratic B-splines down and across
  pixel      surfaces + live light x detail, held between 0 and 1, back to light and colour
  processor  21,300 clocks a field, 428 of 432 words: time, knobs, the four lights, the table for the bend, the steps of the blur as complex numbers
             (each the square of the one before)
  RAM        planes 20, rows for the surfaces 2, cell sums 1, picture ring 2, processor 2 = 27

Learned here
  - Seventeen passes over a map fit into vertical blanking when four neighbours come in one clock: 40,200 of 720p's 49,500 clocks. No second buffer is
    needed, only a spare plane, and which plane holds what goes round.
  - Passes of doubling length (half here, half one step on) make a smooth beam of 32 places with five reads. Rounding has to be the same pattern of 0
    and 1/2 in every field, or a still picture crawls.
  - Detail that stays sharp: subtract the plain light in the cells, add the live light at the pixel. Where nothing flies the two cancel.
  - A control joined to another by max() is dead wherever the other one is larger: K3 did nothing at high Distance. K3 + (1 - K3) x Distance's share
    works everywhere.
  - Keep Scene as a choice of the brighter one, pixel by pixel, cut patches with hard rims out of faces. The brighter of the two for each of R, G
    and B has no rims.
  - What the picture shows first must be worked out first. The own scene's lights jumped at 480i until they came before the tables.
  - The base's [1 2 1] takes black for the neighbour outside the picture, so the first and the last column are a quarter too dark. Here the pixel at
    the edge is its own neighbour, as in Krackle. The base itself still has it, and so has every program that took its output stage unchanged.

How it differs from the stills on the page
  - Light within 2 % on five of the six; Lights Only is 8 % brighter (the shader's own version with these shortcuts is 11 % brighter there). Colour
    96 to 101 % as strong.
  - The finest rainbow fringes are softer, as on the robot's arm in Inward: a cell is 32 units wide.
  - K3 and Distance are joined differently and Keep Scene works for each colour (see above); neither shows in the six stills.
  - The beams are one field behind the live detail.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of it (240 .. 1680), with the same beams; round things stay round.
  At 480i and 576i there is only time for one colour a field. Beams of something that moves fast are up to 1/30 s apart in their colours, and at a hard
  cut two fields show wrong colours (red of the new scene with green and blue of the old one) before all three agree. At every other size a cut is
  right after one field.

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written, codes in blanking)
  - all six looks of the page beside the approved stills, same clip and moment, at 720p60 and at 1080p; every knob at 0 / 50 / 100 % and every switch;
    the dance and street clips in motion
  - every stage against a model in whole numbers at 720p, 1080i, 480p, 576p, 480i and 576i, with S7, S9, S8, S10, and with K1, K5 and P12 at 100 %:
    cells and blur exact, picture within 1 to 3 of 1023 on average; first and last lines and columns as good as the rest
  - the same still scene at all fifteen timings, 1080p24 to 480i and 576i: mean difference from 720p under 1.5 of 1023, one latency
  - flat picture: flat to 1 of 1023 up to the last column. Ramps: no creases at the cells and no stripes; the rounding leaves a fixed, fine grain of at
    most 8 of 1023 with K2 at 100 %
  - clocks left between the last row of cells and the first line: 720p 2,380; 480i 2,030; 576i 3,890; 480p 620; 576p 4,360; 1080p 55,000. At 1080i the
    second row of cells is written while the first lines are on, about 1,900 clocks ahead of the beam. S7 needs no more
  - camera noise on a still scene, 720p60: mean step of the light from field to field (of 1023) / % of the picture that changes by more than 16; none
    changes by more than 64:
                Init      Inward    Turn      Close-up  Lamps     Lights Only  Keep The Scene  Negative
      man       4.7/0.7   4.6/0.6   5.7/2.3   6.3/4.0   5.3/1.6   3.4/0.2      5.4/1.9         6.0/3.0
      faces     4.5/0.5   4.4/0.5   5.5/1.9   6.2/3.7   5.1/1.3   3.3/0.1      5.2/1.6         5.8/2.6
      kiss      4.6/0.7   4.4/0.6   5.5/2.1   6.2/3.8   5.1/1.4   3.3/0.2      5.3/1.8         5.9/2.9
    The plain picture (Distance 0 %) reads 7.1 / 7.1: the beams flicker less than the noise of the camera itself
  - no torn line on dance, street and spin at 720p, 1080i, 480i and 480p. 56 runs with smooth pictures: four pixels in all stand out from their
    neighbours (Osc with Keep Scene)
  - Distance slowly from 0 to 16 %: no jump; while the slider moves the light is uneven by about 1 %
  - power-up (one plain grey field, then the effect), a cut to another scene, switches thrown and knobs jumped while it runs, a line start that wanders by
    a clock
  - a source with fewer than 24 blank lines at 720p (none does that) shows a torn strip at the top; nothing hangs

Only hardware can tell
  - the hue. The program draws its own colours: if red and blue come out the wrong way round (blue near the middle, red outside), U and V are swapped.
  - thick HD HDMI bars: the detail is lifted by up to 1.25 on hard moving edges. The output smoothing is in and white is at 767. K2 up is the way out.
  - whether the two fields of wrong colours at a cut disturb on SD, and how the 1/60 s between beams and detail looks on fast movement.
  - the built-in waves (S11) have the base's coarse grain from line to line on steep slopes; at Distance 0 % it may show.

Build (stock)
  8 of 8, no timing miss, seed 1 on all configs.
  config           Fmax MHz   LC     RAM
  HD Analog         85.45      6,160  27
  HD HDMI           89.68      6,150  27
  HD Dual           85.46      6,265  28
  HD Standalone     92.59      6,095  27
  SD Analog         91.23      6,301  28
  SD HDMI           80.99      6,199  30
  SD Dual           88.40      6,390  31
  SD Standalone     87.16      6,235  30
  HD Analog on other seeds: 92.40 (2), 91.93 (3).
  HD HDMI HSYNC pin skew -0.47 ns on seed 1.
  Block RAM is full: SD Dual has one left. About 840 logic cells are free under the gate of 7,000; the processor has 4 words left.
