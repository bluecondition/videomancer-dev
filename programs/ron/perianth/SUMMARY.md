PERIANTH (programs/ron root)
v0.1.0 built 2026-12-28. Ron's own request: a program related to Anthesis / Millefleur, engine the builder's choice: "one big beautiful
flower that fills 90% of the screen, on a black or white background", "as realistic as possible with proper shading", that "should still
morph between different petals and flower shapes with parameters, and allow color, rotation, and other adjustments", "renders clean and
realistic". The first circuit was too large for the chip. Ron, from a sheet of what could be left out: "Try Florets, do whatever it takes
to not lose directional shadows. Use pipelining, use logic, optimize until it fits and the image still looks good". This is that version.
Ron chose from that sheet and has not seen the built version. The name, every control's name, range and default, the presets and all
that Florets changed are the builder's, not things Ron approved. (The work was called Corolla; that name and its program id belong to programs/ron/vellum/corolla.)

What it does
  One flower seen from above, in the middle of the picture, on a black or a white ground. Its petals stand in whorls round a heart of
  small florets. Each petal is a curved surface lit from one side: it curls up at the tip and down into the throat, tilts across, and
  throws a shadow on the petal under it, short on the side toward the light and long on the side away from it. On a white ground the
  flower throws a soft shadow on the ground too. Every knob is a state of the flower, so each can be driven by a ramp.

Controls (all the builder's choice)
  K1 Rotation     the flower turned once round over the knob's travel; the two ends are the same picture (default 0)
  K2 Petal        eight petal forms in a row, the outline itself changing in between: broad and overlapping (rose), round, oval, ogive
                  (water lily), narrow and pointed (cactus dahlia), ray (daisy), straight-edged (star), spike (default 0 %, the rose)
  K3 Petals       5 a whorl, then 10, then 20: a crease grows down every petal's middle and the petal divides in two (default 0 %)
  K4 Palette      a loop of eight colourings of tip, body, throat and heart, blended in between; the two ends are the same: rose pink,
                  red, orange, yellow, white, sky blue, violet, magenta (default 0 %)
  K5 Fullness     the kind of flower, eight keys: one row of petals round a large heart, two rows, semi-double, double, full, pompon
                  (whorls an eighth of an octave apart, the heart very small) (default 36 %)
  K6 Camera       Source = Video: how much of the petals' colour is the camera's picture (default 100 %: the camera's picture lies on the
                  flower, cut to its shape and shaded as its petals; 0 %: the flower's own colours).
                  Source = Osc: where the light stands, once round; the two ends are the same, up and to the left
  S7 Spin         Off / On (default On): the flower turns steadily on top of K1, once round in 24 seconds
  S8 Glide        Off / On (default On): every knob eases to its place, an eighth of the way a field, Rotation the short way round.
                  Off is no easing at all (a knob is held until it is 2 counts away)
  S9 Heart        Small / Large: the heart's radius doubled (default Small)
  S10 Ground      Black / White
  S11 Source      Video / Osc (default Osc)
  P12 Bloom       0 % a closed bud a fifth of the picture's height, its whorls close together; 75 % (default) open, the tips at 90 % of the
                  height; 100 % the flower 2.2 times the picture's height: it fills the whole screen and you look into its middle (headline)
  Presets: Init, Wild Rose, Dahlia, Daisy (white ground, large heart), Star Lily, Pompon, Bud, Camera Rose (Video, white ground).

Engine (one latency in every mode: processing_delay_clks 56; no frame store)
  Everything is in units of a 1080-line picture, sixteenths of a line; the picture is worked out a pixel at a time.
  place      the pixel's place -> log2 of its radius (2048 an octave) and its angle (16384 a turn), by a logarithm table and an arc
             tangent / correction table
  petals     two rows of petals ("lattices" A and B, B half a place on and part of a whorl further in) in (angle, log radius). The place
             across a petal reads that row's outline: the depth below the tips' circle, 64 points a place with the step to the next,
             from tables the processor writes. (log radius - depth) / the whorls' spacing is the whorl's number; the whorl nearer the
             middle lies on top
  heart      inside the heart's circle the same circuit runs with fixed numbers and a fixed table: 34 florets a row, on a dome
  shadows    for each row, how far the edge of its next whorl above is, corrected for the outline's slant there, and beside a petal the
             room to the next one; the nearer of the two edges gives the shade. Before the shade table the distance is scaled by
             1 + cos(the pixel's angle about the flower - the light's angle) / 2: shadows are short on the side toward the light and
             long on the side away from it
  surface    the place along the petal in 1/32 whorl from its tip (no multiplier: the whorl's fraction plus the outline's depth) gives
             the curl; with the tilt across the petal and the heart's dome that is the surface's slope, and the light on it comes from
             where the light stands. An edge's last pixel goes over into the shade under it
  colour     the petal's colour along its length from a table the processor writes (tip, body, throat), the camera's colour mixed in,
             the ground with the flower's shadow. The colour difference is worked out on every other pixel (Cb on even, Cr on odd)
  output     [1 2 1] on Y, U and V, white at 767, a generated active-video flag with the hsync parity vote, the blanking gate
  processor  a 16-bit accumulator machine, 806 words of 1,024, about 204,000 clocks a field. It reads the knobs, holds and glides them,
             and writes 22 numbers and the hidden bank of the tables; at the next field's start the banks change places
  doubling   K3 has three stages. In a stage every petal divides into two lobes that move a quarter of a place apart and narrow to half:
             at the stage's end that is the next stage's lattice turned by half a place. The processor turns the flower by that much
             (3/20 and 13/40 of a turn, chosen so that the heart's 34 florets move by 1/20 of a floret at most): nothing hops

What it took to fit (HD Analog, with the core)
  first circuit                                     10,398 cells
  one restructure (latency 64 -> 56)                 8,476
  Florets, as a what-if on that circuit              7,455
  Florets, rewritten                                 7,145 probed, 7,164 built
  Given up in the restructure: a wide colour smoothing, a relief knob (K6 in Osc is now the light's place), each petal's own dome,
  colour on every pixel.
  Given up for Florets: Swirl (whorls twisted against each other; S9 is now Heart), uneven petals and tints (every petal is alike),
  a light rim on the petals' edges, the shadows' slant fading with depth.
  Kept: the shadows thrown away from the light, the heart of florets, the edges' one-pixel feather, both grounds, the camera.
  What brought the last 310 cells: slant factors and the outline's fraction in 4 bits; the place along a petal in whorl units, which
  needs no multiplier (the processor writes the colour table in those units); the angle path started three stages early so that the
  radius path's waits are short; seven-stage waits of four values in one block RAM ring; the output's pad stage removed (every stage
  runs one clock late instead). A flip-flop that only delays costs a whole cell here, so the waits were the place to look.

Sizes and timing (stock build, default seed 1, all 8 configs)
  HD Analog      76.91 MHz  7,164 cells  27 block RAM
  SD Analog      74.62      7,317        28
  HD HDMI        78.94      7,164        27
  SD HDMI        77.24      7,198        30
  HD Dual        77.58      7,262        28
  SD Dual        77.08      7,390        31
  HD Standalone  82.03      7,075        26
  SD Standalone  78.39      7,204        29
  HD at 76.9 to 82.0 MHz against 74.25: the margin on HD Analog is 3.6 %. No config needed a second seed. Latency 56.
  HD HDMI pin reading on seed 1: HSYNC 1.08 ns before the clock.
  The build was run twice: the second changed the processor's program only (the doubling's turn) and gave the same eight speeds and
  sizes. The first vmprog is kept in .corolla_work/out/perianth_build1.vmprog.

Other timings
  1080p, 1080i and 720p show the same flower. SD shows it round and at the same share of the height, with narrower sides. A small
  heart's florets are a few pixels each there and read as a grain (a large heart's are clear), and the dither that carries the shading
  shows as a faint grain of two-pixel columns on plain petals. Pompon's innermost whorls run together into streaks toward the middle,
  a little at 720p and more at SD.
  Spin goes by time: the same at 60 fields and at 30 frames a second, 5/6 as fast at 50 and 25 Hz. Glide counts fields: about 0.4 s
  at 60 fields a second, twice that at 30 frames.

Checked in simulation (the circuit in the compiled simulator against the integer model, which defines the picture)
  40 settings at 1080p and three settings at each of 720p, 1080i, 480i, 576i, 480p, 576p: 0 pixels off (before the doubling's turn was
  added); after it, Init and a setting just past the first doubling at 1080p and one in the third stage on white at 720p: 0 pixels off.
  The processor's numbers against a reference at nine settings: registers equal, tables within rounding.
  The doubling points: K3 339 against 343 and 680 against 685 differed by a mean of 51 of 1,023 before the turn (22 % of the pixels by
  more than 64) and by 1.5 after, the same as four counts anywhere else on the knob.
  The circles: K1 0 against 1023 mean 2.3 (one count of a turn), K4 0.15, K6 in Osc 0.38.
  Power-up: the flower is there from the first field. Glide On: a jump of K2 and K5 eases over about 25 fields; Off: one jump.
  Sheets looked at: the eight presets, Bloom's travel, six timings, Pompon / Daisy / Star Lily at 480i, the camera on two real clips
  with both grounds.
Not checked
  Slowly crept knobs other than at the doubling points, the switches in combination, the 24 / 25 / 50 Hz timings, flicker with camera
  noise in Video, the largest light step a pixel (for the bars), 576p beyond the match with the model.
Waiting for the hardware
  The hues (the simulator's are not the hardware's), thick bars and thin red / blue lines on HD HDMI, how the camera's picture reads
  on the petals.

Weak points
  K6 does two things: the camera's share in Video, the light's place in Osc. With the camera at 0 % in Video nothing of it shows.
  At the start of a division (K3 just past 0 %, 33 %, 67 %) the crease shows as a thin dark line that is dotted at the outer petals' tips.
  Dahlia and Pompon have a very small heart at S9 = Small. The dense kinds have short shadows: Pompon reads flatter than the open kinds.
  With the camera at 100 % the heart is the camera's colour too and loses its yellow.

Work files (.corolla_work, not in git)
  model.py (the picture in integers), field.py (the processor's numbers), prog.s (its program), keys.py (petal, kind and colour keys),
  corolla_t.vhd (the circuit's template, made by florets_patch.py from the lean one), gen.py (writes perianth.vhd), cmp.py / batch.py
  (circuit against model), final_checks.py, stills.py, camcheck.py; the fast simulator is .r26_work/tools/vsim/build.sh.
