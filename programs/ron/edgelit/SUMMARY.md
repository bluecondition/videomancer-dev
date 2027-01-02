EDGELIT (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K5 Light has 5 named settings (Neon, Ice, Own, Ember, Green) instead of numbers; it starts on Neon as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-23. Concept round 27, approved by Ron. Controls and looks are the page's; the last two presets are mine.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 1). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         86.06      6,763  27
  HD HDMI           86.60      6,757  27
  HD Dual           94.49      6,872  28
  HD Standalone     75.75      6,688  27
  SD Analog         92.54      6,919  28
  SD HDMI           83.81      6,806  30
  SD Dual           93.37      7,005  31
  SD Standalone     88.51      6,840  30
  HD HDMI HSYNC pin skew +2.11 ns (good is above about -1.1).

What it does
  The picture cut into four to eight clear acrylic sheets, one for each tone, lit so that only the cut edges glow: thin neon lines of the
  same width everywhere, a glow round each, a faint tint inside with fine slanted hatching. The sheets can be pulled apart in any direction;
  the front one is a little larger, the back one a little smaller. No frame memory: the lines come from a map of 80 x 45 cells, one field old.

Controls
  K1 Sheets       4 .. 8 (default 7). A change glides: all lines move to their new tones, a sheet comes in from beyond the light end
  K2 Line         half the line's width 2 .. 4.3 pixels, and the glow round it (default 40 %)
  K3 Direction    0 .. 360 degrees: where the sheets are pulled (default 216)
  K4 Turn         the direction turns by itself, one round in 18 seconds at 100 % (default 40 %; 0 stands still)
  K5 Light        1 Neon, 2 Ice, 3 Its Own, 4 Ember, 5 Green (default 1). A change runs through the sheets in 1 field (1080p) to 4 (480i)
  K6 Camera       camera strength (default 100 %). At 0 a few slow round hills
  S7 Detail       Normal / Finer: less smoothing, about an eighth more line
  S8 Etching      On / Off: Off takes the tint and the hatching away, lines and glow stay
  S9 Live Picture Off / On: the picture behind the lines, about 0.43 of it
  S10 Order       Light In Front / Dark In Front: which end of the tones is nearest. Colours and depth go with it
  S11 Source      Video / Osc
  P12 Spread      0 % one clean drawing .. 24 % (default) .. 100 % 73 pixels from sheet to sheet (headline)
  Presets: Init, Ice, Ember, Own Colours, Pulled Apart, Green, Over The Scene (Live Picture on), Dark In Front.

Engine (one latency in every mode: processing_delay_clks 84)
  Built on the round 26 base r26lite: timing, input, Osc, the smoothing and automatic levels of the map, output with [1 2 1] and white at 767.
  readers   eight sheets take turns on one pipeline, one evaluation a clock: sheet k is worked out at the pixels k, k + 8, k + 16 ..
            The map is read as a quadratic B-spline (value and slope in both directions), minus the sheet's level, times one over the slope:
            the distance to the line in quarters of a pixel. Between two of its pixels the distance runs straight.
  a pixel   eight distances, the least wins, one table by sheet and distance gives line and near glow. That is why the lines are even.
  fill      wide glow and tint of all sheets, laid over each other from back to front once in 8 pixels, straight ramps between
  map       12 bits a cell, four banks, a ring of 48 rows. Finished rows wait in a queue of five rows, so no line mixes two fields.
            A new cell moves half way from the old one, but only an eighth if the change is small. That keeps the lines still under
            camera noise. Small means 1.5 % of the range, 3 % for Finer, SD and 1080i, where a cell has fewer samples.
  processor 509 of 512 words. After each field: knobs, levels, places, sine. Then line by line, in the blanking: the places of the sheets in
            the next line and four numbers of the line and glow tables, round and round. The colours stand in free words of the block RAM that
            holds the sheets' states.

  how to change it: the .vhd is put together by .edgelit_work/go.sh from parts_*.vhd, micro.src (the processor's program, its "--|" lines) and
            rom.py (colours, line and glow by distance); mktoml.py writes the TOML. cmp.py and stat.py set the looks beside the stills.

Learned here
  - Distance to a contour = (value - level) / slope, worked out on every 8th pixel and run straight between, draws lines of even width.
    Eight sheets then cost eight adders, not eight readers.
  - The one over the slope needs a floor: too high and flat places get blobs and combs, too low and they get rings.
  - Camera noise in the map showed as lines that crawl. A step that is small for small changes took away most of it for about 60 cells, and
    dies out within a few fields when something really moves.
  - A filter that runs along the line starts every line with what blanking left in it. The simulator puts random codes there: rows of coloured
    dashes at the left edge. Each line now begins with what the one above had near its left edge.
  - The processor may only set new levels when the last rows of the old field are through (it starts after them, not at the field's end).
  - When a line's own colour is made with the page's exposure curve, strong light bleaches as on the page; adding light to a flat colour does not.

How it differs from the page
  - Where lines cross, the nearest sheet's line lies on top; on the page their light adds up, so crossings there are a little whiter.
  - Between two worked-out pixels the lines are straight for 8 pixels. At HD one can not see it.
  - Its Own colours are smoothed along the line only, so they lie in faint bands on busy pictures (the street's fence).
  - The green look's flat sky is a little more olive.
  - The hatching stands on the screen and is the same for all sheets that lean one way; it does not move with the sheets.
  - S8 Off takes the tint away as well, not only the hatching: it was hard to see otherwise.
  - S9 shows a little more of the picture than the page (0.43 instead of 0.35).
  - S10 is mine, the page had no such switch.
  - The turning (K4) starts at K3's place when the program loads.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle, and its lines are more angular: 8 pixels are 16 of HD's there, nearly
  a cell, so tight curves get corners and very small loops look like little diamonds. The hatching is twice as coarse there (22 instead of 11).

Checked in simulation (the real circuit, random codes in blanking)
  - the six approved looks beside their stills at 1080p, same clip and moment, by eye and by numbers. Share of the picture that is line, still /
    program: 28.5 / 29.0 % (neon), 24.6 / 25.5 (ice), 27.6 / 28.1 (ember), 34.6 / 35.0 (own), 26.2 / 26.1 (pulled), 23.2 / 18.1 (green: the
    still's sky is speckled). Light of the line, still / program: 0.62 / 0.61, 0.71 / 0.73, 0.70 / 0.72, 0.71 / 0.68, 0.63 / 0.62, 0.71 / 0.74.
  - every knob at 0 / 50 / 100 % and every switch on the street clip; K4 at 100 % over 7.7 seconds; K1 from 0 to 100 % at once (glides in half
    a second)
  - 1080p, 720p, 1080i, 480i, 576i and 480p with Init and Own Colours; line starts that wander by a clock (720p, 480i): lines move by a
    pixel, nothing breaks
  - tear: upright bars that run 40 pixels a field, sheets 73 pixels apart up and down, 720p and 480i: every line of the picture is the same
  - the man's clip in motion, eight moments: eyes and mouth keep up
  - power-up: right from the second field, settled after about 10. A cut: the new scene stands after 4 fields, its levels after about 15
  - camera noise on a still scene, light that changes from field to field, 720p unless said (mean of 1023 / % of the picture over 16 / over 64):
      faces neon 1.07 / 1.7 / 0.06   man ice 1.36 / 1.9 / 0.06   woman ember 1.23 / 1.8 / 0.06   street own 1.07 / 1.7 / 0.05
      eye pulled 1.06 / 1.6 / 0.08   tower green 1.43 / 1.8 / 0.18   man neon 1.11 / 1.7 / 0.06, with Finer 1.83 / 2.8 / 0.16
      man neon at 1080p 1.10 / 1.8 / 0.07, at 1080i 1.39 / 2.4 / 0.09, at 480i 3.26 / 5.3 / 0.51 (SD is the most restless). Twice the noise: 2.23 / 3.3 / 0.31
    With no noise a still scene stands perfectly still.
  Not checked: 1080p at 24 and 25 fields in motion, 1080p50 / 720p50, a source that loses its sync.

Weak spots
  - The smallest loops, where the picture is nearly flat right at a sheet's level, are now and then filled blobs or have ragged tips, a few
    pixels in size; at SD more often.
  - At SD tight curves have corners (see Sizes).
  - Strong blues in Its Own come out a little bluer and darker than on the page.
  - Fully apart (P12 100 %) a busy picture is hard to read. The page is the same.

Only hardware can tell
  - the camera's colours with this HD HDMI placement (Its Own and Live Picture). Red and blue have changed places on other programs after a
    rebuild; the cure is another seed.
  - thick HD HDMI bars: thin bright lines on black. The output smoothing is in and white is at 767.
  - whether the lines stay calm with a real, noisier camera

Build (stock)
  8 of 8, no timing miss, seed 1. HD Standalone took 363 seconds: seed 1 was stopped after 300 (probably the known self-add in the core), and the
  stock fallback to seed 2 went through. The builder does not print the seed; this is read from the time.
  config           Fmax MHz   LC     RAM
  HD Analog         91.76      6,771  27
  HD HDMI           85.57      6,771  27
  HD Dual           80.66      6,883  28
  HD Standalone     89.90      6,687  27
  SD Analog         93.09      6,924  28
  SD HDMI           95.29      6,808  30
  SD Dual           94.73      6,997  31
  SD Standalone     84.20      6,836  30
  HD Analog on other seeds: 81.77 (2), 85.67 (3).
  HD HDMI HSYNC pin skew +1.15 ns (good is above about -1.1).
  Block RAM is full: SD Dual has one left. The processor has three words left. About 230 logic cells are free under the gate of 7,000.
