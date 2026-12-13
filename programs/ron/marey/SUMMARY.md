MAREY (programs/ron root)
v0.1.0 built 2026-12-12. HW 2026-12-12 (Ron): "looks nothing like the preview, what a mess" - see Hardware
below; do not build on this engine for general camera use. Concept round 11 (two concepts that push what is possible with no frame
buffer; the other is Huygens), built from the round-11 page after a size probe.

What it does
  Chronophotography, live. The figure is everything brighter than Level. Its OUTLINE is remembered (not the
  picture): on each of 80 to 108 stored rows, the two ends of up to three bright runs, and six such pictures in
  a ring. Up to twelve past moments are drawn at once, each in one hue of a colour circle that adds up to white:
  a subject that stands still is white, and whatever moved splits into a fan of colours, newest to oldest. A
  moment that falls between two remembered pictures is made by sliding each run's ends between them, and a
  screen line between two stored rows by sliding them between the rows, so twelve smooth moments come from six
  coarse pictures.

Controls
  K1 Level    where in the field's measured tone range the figure is cut (default 45 %). Follows the knob once it
              moves 4 counts (so do all six knobs and the slider)
  K2 Hue      the present moment's hue, 64 steps round the circle (default 0, red); the others follow from it
  K3 Moments  1 .. 12 (default 12). At 1 only the present figure shows, white (black on the white ground), and
              Hue, Colours and Span do nothing
  K4 Twist    time runs down the screen: still in a +/-16-count zone round the centre; above it the bottom of
              the picture is older than the top, below it the top is older, by up to 31 fields (0.5 s) over the
              screen height (default 0)
  K5 Colours  how much of the circle the moments are spread over (default 100 %, the whole circle)
  K6 Video    camera strength: the source's tone shades the PRESENT figure (the newest moment's cells), in 32
              steps, boosted x1.5 (default 100 %; 0 % = flat colour). The past is always flat colour
  S7  Ground  Black (the moments are lights that add) / White (the moments are colour films on white: each takes
              its hue's opposite out of the paper, so a still subject is black with colour fringes)
  S8  Mix     Blend (overlapping moments add) / Stack (only the newest moment at each point)
  S9  Memory  Run / Hold (the ring and the frame count stop; the moments on the screen stay)
  S10 Now     Colour / Solid (the present figure plain white, or black on the white ground, over its past)
  S11 Source  Video / Osc (three slow triangle ramps, across, down and on the diagonal, drifting a step a field)
  P12 Span    headline: the age of the oldest moment, on a square-law scale, 0 .. 72 fields (1.2 s at 60 fields
              a second; default 71 % = 36 fields, 0.6 s)

Engine (one latency in every mode: processing_delay_clks 20)
  capture     luma (or Osc) -> one-pole smoothing along the line -> cells of 2 px, compared with Level inside
              the field's measured tone range (eased a quarter of the way a field). On stored rows (every 3rd
              line at 480i .. every 10th at 1080p) gaps of up to 2 - 6 cells are bridged and runs under 5 - 12
              cells dropped; the three best runs are kept (a run that continues one on the row above first,
              then the wider). A row is written a row late, so a run with nothing above or below it is dropped
              (sliver removal).
  pictures    r_snap, 2048 x 20: six pictures of 339 words, a word = start & end of one run. One picture is
              written every few fields (the interval follows Span and Twist: (span + twist) / 4 fields, 24 at
              most), each with its frame stamp. Reads stay ahead of the capture's writes, so the picture being
              written can be used.
  jobs        for every stored row and every moment: the moment's age (the row's twist + m x span / (n - 1), in
              sixteenths of a field) is looked up against the pictures' stamps, newest first; between two
              pictures the fraction comes from a 6-step division. One list scanner walks the two pictures' run
              lists together and slides each matched pair (x0 + ((x1 - x0) x f + 32) >> 6, 4 clocks a step).
              Of a pair the run that ends first is finished and the other may pair again, so a run that
              splits in two (or two that join) slides into both parts. A run with no partner shrinks onto its
              own middle and is shown for the nearer half. Results that touch are joined; three words a moment
              go to the row memory (r_lc, 256 x 20).
  lines       for every screen line and every moment the same scanner slides the row above and the row below
              (the line's place between them, 64 steps) and toggles the run's first cell and the cell after
              its last in the next line's mask (r_m0 / r_m1, 1024 x 12, one bit a moment). The display runs an
              XOR along the line, so each cell reads out the set of moments that cover it. The two mask lines
              swap every line; each is wiped behind the display and both are wiped in the blanking.
  colour      the set of moments (or its lowest bit in Stack) is looked up in three tables (r_tr / r_tg / r_tb,
              128 x 16, the set split in two halves and the two reads added, each channel stopped at full
              scale). The tables are refilled every field in the blanking from the hue memory (64 hues, R G B):
              14 small steps an entry, Gray-code order, so each entry is the one before it plus or minus one
              moment's colour. With 7 or more moments in Blend on black the colours are scaled 7/8 (7 - 8
              moments) or 3/4 (9 - 12) so a full overlap just reaches white. Then shade, luma = (5R + 9G + 2B)
              / 16, Cb = (B - Y) / 2, Cr = 5 (R - Y) / 8, luma scaled to 64 + 13/16 (white 769), [1 2 1] / 4 on
              Y, U and V, and neutral outside the generated active window.
  once a field  one small sum a step in the blanking: knob holds, Span squared (a serial multiply), span / (n -
              1) and turn / n (serial divides), the level inside the tone range, the twist per row, the table
              fill. A field's jobs start from a handshake that restarts the job engine and the scanner whatever
              they were doing; rows 0 and 1 and line 0 are done in the blanking, row b + 2 during band b.
  The active window is the program's own: it starts 3 or 4 clocks after the source's, whichever keeps the usual
  hsync parity, and ends on its own pixel count.

Block RAM (22 on the HD Analog line, every written one no_rw_check, emulate_transparency 0)
  r_snap 10, r_m0 + r_m1 6, r_lc 2, colour tables 3, hue memory 1.

Build
  v0.1.0 (2026-12-12), stock LZX build (./build_programs.sh ron marey through the build queue), router1,
  [firmware] seed = 2. Routed Fmax (MHz) / LC / EBR:
    HD Analog      86.92  5,783  22      SD Analog      82.43  5,941  23
    HD HDMI        82.17  5,779  22      SD HDMI        82.45  5,832  25
    HD Dual        81.79  5,866  23      SD Dual        81.56  5,997  26
    HD Standalone  82.77  5,833  22      SD Standalone  85.59  5,975  25
  Seeds: seed 2 on all eight (37 - 40 s a config, no stall and no fallback). All 8 bitstreams pass iceunpack.
  vmprog: out/rev_b/ron/marey.vmprog.
  Why seed 2: on seed 1 the same netlist routed HD Standalone at 73.15 MHz (a miss; the other HD configs 80.4 -
  89.7) and SD Standalone hung on seed 1 for the full 300 s (the core's own self-add in the Standalone configs)
  before passing on seed 2. HD configs on seeds 2 / 3 / 4, one route each: HD Analog 86.9 / 85.8 / 88.2, HD HDMI
  82.2 / 85.9 / 79.9, HD Dual 81.8 / 75.2 / 86.4, HD Standalone 82.8 / 85.4 / 79.8. Seed 2 was the first that
  passed all four. The build before the last change to the run matching (40 LC smaller) passed all eight on
  seed 1 (HD 78.1 - 90.6), so the seed-1 miss is placement spread, not a slow path: read every config's Fmax
  after any rebuild.
  HD HDMI pin-skew reading at seed 2 (one route): HSYNC -0.15 ns, data -2.28 .. -0.62. No sweep (on the stock
  core the reading has not predicted lines either way).
  Fit history: the first whole program with RGB colour tables routed HD Analog at 64.6 MHz (worst path the
  colour-table fill). One change set closed it (84.4 MHz on that config): the table fill spread
  over 14 small steps an entry, colour sums at a full scale of 1023 (the stop at white is one bit test, a film
  is a NOT), the cheap luma / chroma sums, the knob loop in two clocks a knob. Standalone synthesis now 4,696
  LC, 22 EBR.

Verification
  RTL against the whole-number model (.marey_work/model.py: field by field, the same sums; cmp.py compares a
  logging copy of the RTL with it). Compared: every picture-memory write, every job (row, moment, the two
  pictures, the fraction), every row-memory word, every run toggled into a line, the once-a-field values, the
  colour tables, and every output pixel in Y, U and V. Decimation 1, the test frame or the oscillator.
  Final RTL (v0.1.0 as built), every event identical and 0 differing pixels in Y, U and V:
    NTSC Osc, Twist +17 %, Span 29 %, 20 fields (the picture ring wraps)
    NTSC Osc, White ground, Twist +56 %, Span 49 %
    NTSC Osc, Stack, 8 moments, Hue 106 deg, Colours 68 %, Twist -61 %, Span 41 %
    NTSC video (the test frame), Solid
    720p Osc, Twist +37 %, Span 39 %
    1080p Osc, Span 59 %
    1080i Osc, Stack on White, Twist -41 %, Span 39 % (both fields)
  Before the last change to the run matching (the rest of the engine as built), the same result on twelve runs:
  NTSC video at the defaults (twice), Solid, Hold, one moment on the white ground, three Osc settings with Twist
  and Stack, 20 fields with Twist; 720p; 1080p; 1080i.
  Time: every line's runs are in its mask before the line is shown (no late paint in any run); the longest
  line paint is 515 clocks (an NTSC line is 858); line 0 is painted at least 2,273 clocks before the field.
  A moment never produced more than three runs on a row in any run (the row memory holds three).
  scan.py (GHDL integer - signed): 0 files, 0 sites. dupin on the synthesis netlist: none in the program.
  yosys emulate_transparency: 0. TOML pre-check passes.
  Look: the model run on the concept page's test film gives the same shapes and colour fans as the concept
  pictures (.marey_work/look/new_vs_concept.jpg).

Differences from the concept page
  - Six pictures of 80 - 108 rows (the concept drew 270 rows), cells of 2 px. Edges are hard, softened only by
    the output's [1 2 1]; diagonal edges show the row spacing as short straight pieces.
  - Three runs a row. A fourth bright run on a row is dropped (the weakest), and thin slivers with nothing above
    or below are removed at capture.
  - Each colour channel stops at white (the concept had a soft shoulder); the gain is in three steps (1, 7/8,
    3/4) and there is none on the white ground.
  - On the white ground the films ADD their absorption (the concept multiplied them), so a still subject on
    white is black, not a deep neutral.
  - White is 769 (80 %) by the luma-cap rule.
  - A simpler colour matrix (luma 5 / 9 / 2 sixteenths; Cb x 1/2, Cr x 5/8): hues are a little off BT.601.
  - The shade is the source tone x 1.5 in 32 steps, on the present figure only; in Osc mode it comes from the
    oscillator.
  - Twist is up to 31 fields (0.5 s) with a small still zone at the centre.
  - The present moment is one field old, and the outline lags the picture by 2 - 3 px (the smoothing).
  - Changing Span or Twist changes how often a picture is taken; the moments settle over the next second.
    For the first second after loading fewer moments show.
  - Level's default is 45 % of the measured tone range (the concept's dancer film wanted about 20 %).

Resolution
  Positions are in cells of 2 px and stored rows are spread over the screen height, so the picture is the same
  shape on every format, drawn more coarsely on smaller rasters: 960 cells x 108 rows at 1080 (p and i), 640 x
  103 at 720p, 360 x 80 at 480, 360 x 96 at 576. The [1 2 1] is in real pixels.
  Interlaced sources: each field is its own picture (field_n is tied high on this hardware), so nothing
  alternates; a field line is two frame lines.
  Time is counted in fields: on 50 Hz sources Span and Twist run about 20 % longer; on 1080p at 24 - 30
  pictures a second the counts are halved so the times stay about the same.

Hardware
  2026-12-12, v0.1.0 flashed by Ron: "marey looks nothing like the preview, what a mess". Source and settings
  not yet known.
  Reproduced afterwards in the whole-number model (which the RTL equals) on ordinary footage: live-action film
  scenes with camera noise (.marey_work/look2.py; look/busy_sheet.jpg), and the tester's own bear photo
  (look/bear_sim.jpg). Cause, a limit of the design and not a build fault:
    - Three bright runs a row on about a hundred rows can hold ONE bright figure on a dark ground. An ordinary
      picture has bright areas all over; they are chopped into slabs, and neighbouring rows keep different
      runs, so the slide between rows draws horizontal combs.
    - Noise at the cut and any camera movement change which runs are kept from picture to picture, so the
      whole screen flickers in colour instead of only the subject.
  The concept page and the look check used one clip that suits the engine (a dancer in white on black, one
  favourable frame); the checks proved RTL = model, not that the model is a good picture on a real source.
  A look-only prototype of a sturdier memory (six coarse pictures of the tone's distance from the cut, blown
  up and cut at zero; .marey_work/proto_b.py, look/proto_b_sheet.jpg) works on any picture but turns the
  figure into blobs and is still a field of colour on a busy scene or a moving camera: the idea itself needs
  figure / ground separation that ordinary scenes do not have.
  The model stays right past the 128-field counter wrap (300 fields on the dancer film, look/long_sheet.jpg).
  Only setup expected to match the preview: one bright subject, plain dark ground, still camera, Level turned
  until only the subject is cut out. Not tried on hardware.

Not yet known (needs hardware)
  - Steadiness under camera noise: the outline is a threshold, so noise at the cut makes the run ends flicker.
    The smoothing, the bridged gaps and the dropped short runs are the levers.
  - Busy pictures: only three runs a row are kept, so a bright cluttered background competes with the subject.
    It wants a subject against a darker (or, with Level turned, lighter) ground.
  - Whether saturated colour edges in motion bar on HD HDMI: the [1 2 1] on Y, U and V and the 769 cap are
    built in. Next lever: a wider chroma filter.
  - The job engine's time on real line lengths (sims: every line painted in time, with room).
  - The first fields after power-up.
