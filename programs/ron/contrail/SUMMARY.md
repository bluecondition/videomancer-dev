CONTRAIL (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Colours has 5 named settings (Spectrum, Fire, Ice, Pink And Green, White) instead of numbers; it starts on Spectrum as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-25. Concept round 29, approved by Ron from six stills. The controls are the page's; S10 Negative, the own scene and Osc come
from the spec. Engine: a relative of Edgelit's, its eight sheets are eight moments here.

What it does
  The outline of this moment is white. Behind it stand the outlines of the last moments, each in its own colour, so every movement draws the path
  it took. Around all of them glows their light, under them is the live scene, dim. With the slider above 45 % the old outlines blow away to the
  right and a little upward, and a scene that stands still leaves a trail too.

Controls
  K1 Moments       3 .. 8 outlines in time, the white one included: six steps; a new number glides in (default 80 % = 7)
  K2 Line Width    1.2 .. 9 units on either side of a line's middle (units = pixels of 1080 lines); the oldest is 0.55 of that; the glow reaches
                   farther with it (default 35 %)
  K3 Outlines      1, 2 or 3 levels of the light in each moment (default 60 % = 2)
  K4 Dim Scene     the scene x 0.75 .. 0 (default 80 %)
  K5 Colours       1 Spectrum, 2 Fire, 3 Ice, 4 Pink and Green, 5 White (default 1)
  K6 Camera        camera strength (default 100 %). Toward 0 % the program's own scene comes through: two soft discs of light, a large and a small
                   one, that circle each other in 11 seconds
  S7 Scene         On / Lines Only
  S8 Scene Colour  Off / On
  S9 Fill          Off / Filled: the inside (the darker side) of each outline as a sheet of its colour, the newest in front; now's sheet is the
                   scene at full light
  S10 Paper        Black / Negative
  S11 Source       Video / Osc
  P12 Trail        all outlines together span 2 to 7 fields at 0 %, 0.7 s at 50 %, 1.6 s at 100 %; from 45 % on the wind, 460 units at 100 %
                   (default 72 %) (headline)
  Presets: Init, Spectrum, Sheets (S9), Pink and Green, Ink (S10), Camera Moves, and two of the builder's own: In Colour (S8, three thin outlines),
  Ice Map (S7, three thin outlines in Ice).

Engine (one latency in every mode: processing_delay_clks 96)
  prints      eight small pictures, 60 x 32 cells (SD 45 x 32) of 4 bits. A cell is the mean of 8 x 8 samples, levelled automatically; for two or
              three outlines the light is folded there. It changes only when the new value is 0.7 of a step away: that is what keeps lines still.
              Nothing is ever copied: the eight are a ring. In the field in which a moment is kept, the new cells go into the slot that is no longer
              shown, while the old "now" is shown both as now and as print 1; then the ring turns by one.
              A finished row waits until no line on the screen reads the old one, so no line mixes two fields
  readers     eight take turns, one evaluation a clock; every print is worked out at every eighth pixel. Three rows of one column come in a clock (row
              mod 4 = the block RAM), a quadratic B-spline down, two earlier columns wait in block RAM, the same spline across, then height / slope
              = the distance to the outline in quarters of a pixel. Eight ramps draw it straight from one of those pixels to the next
  pixel       coverage from each distance, the greatest is drawn, the newest on a draw. The light around all eight lines is summed once in eight
              pixels (a table by distance, times each colour), bent over by y / (1 + 0.8 y)
  processor   506 of 512 words, four clocks an instruction, at most 12,350 clocks a field: time, knobs, levels, the clock that takes the prints,
              wind, widths, colours, the glow's table (a piece of 16 a field); then, line by line, the two discs of the own scene
  RAM         prints 16, picture ring 2, waiting columns 2, processor 2, colours 3, sums of cells 1, glow 1 = 27

Learned here
  - Keeping a moment needs no copy: let the new one go to the next slot of a ring, and show the old "now" twice for one field.
  - How sure a line is, in quarters every eight pixels, cuts weak lines into blocks. Taking a weak slope for even weaker instead (between one and two
    steps a cell it counts as 2 (slope - 1)) makes the line thinner until it ends in a point, and the straight ramps do that smoothly by themselves.
  - With the outline halfway between two steps (7 1/2) a ridge one cell wide often ended as a solid blob: its top lay exactly on the line. An eighth
    of a step higher (7 5/8) most of them are gone.
  - The glow of a print that has moved away needs no gate at its rim: the place is just taken to be farther and farther from the line.
  - A sheet inside a print that has moved has to fade out before the print's rim (some 40 units, four steps). Cut off at a line it leaves loose
    blocks and dashes where a line of the scene runs along the rim.
  - A scene of your own for two and three outlines has to go from dark to light over at least four cells, or the outlines meet and become chains of beads.

How it differs from the stills on the page
  - Weak lines: on the page they fade away in places; here they get thinner and end in a point. So more outlines are closed.
  - The outline lies an eighth of a step (1/128 of the range) to the light side of the page's.
  - The oldest outline fades in four steps, its colour and width smoothly.
  - The wind is up to 5 % (10 units) less than the page's in the middle of the slider.
  - Where a print has moved away from the picture's rim its sheets end in four steps over 40 units (at SD two or three of them can be seen).
  - In Sheets the colours are lighter and purer than in the still, as in the circuit's version of the shader: the sheets have the full light of
    their lines.
  - The moment at which a print was taken differs, so the colours stand elsewhere in their row.
  - Tiny spots of light or dark that just reach the level are filled dots, up to 16 pixels, some with ragged edges (now and then a few in a busy
    scene; on the page they are small rings, or not there).

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of it (240 .. 1680) with the same lines; a curve is straight for 16 units
  there, so small rings look a little angular.

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written, codes in blanking)
  - all six looks of the page beside the approved stills, same clip and moment, at 720p60; four of them at 1080p; every knob at 0 / 50 / 100 % and
    every switch on the moving dancer
  - camera noise on a still scene, without the wind (P12 40 %): % of the picture whose light changes by more than 16 / 64 of 1023 from field to
    field. With the wind the trail itself moves (Init: 21 / 8 %).
      720p60:   Init, man 2.0 / 0.01   Init, dance 3.2 / 0.38   Init, street 2.3 / 0.01   Sheets, crew 3.0 / 0.01
      1080p30:  Init, man 5.9 / 0.01      1080i60:  Init, street 4.5 / 0.29      480i60:  Init, man 7.8 / 2.3   Sheets, crew 21 / 4.1
    At 480i and 576i most of that is the source: its two fields carry different lines, so an outline stands half a line higher in one of them. Thin
    lines shimmer a little there. Two fields apart it is 1.6 and 0.9 % over 64.
  - all fifteen timings, 1080p24 to 480i and 576i: the same scene, the same mean light; at other rates the moments are others, so the old outlines
    stand a little elsewhere
  - the field in which a moment is kept is not to be seen: on a still scene the largest change from one field to the next is 1.06 to 1.20 times the
    usual one, on moving clips 1.17 to 1.64 times
  - the first and the last column and line are as light as their neighbours, 720p60 and 480i60
  - on the version before the last changes (the sheets' rims, the output's edge columns): K1, K2, K3, P12, S9 and S10 turned from 0 to 100 % while
    it runs, power-up, a cut to another scene

Only hardware can tell
  - the hue. The program draws its own colours; if red and blue come out the wrong way round, U and V are swapped there.
  - thick HD HDMI bars: thin bright lines on black, on moving pictures. The output smoothing is in and white is at 767.
  - how the lines behave with a really noisy camera, and whether the trail reads as a path at 60 pictures a second.

Build (stock)
  8 of 8 on seed 1, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         93.07      6,597  27
  HD HDMI           93.01      6,599  27
  HD Dual           90.91      6,712  28
  HD Standalone    101.93      6,519  27
  SD Analog         97.83      6,747  28
  SD HDMI           95.11      6,641  30
  SD Dual           94.42      6,836  31
  SD Standalone     91.81      6,664  30
  HD Analog on seeds 2 and 3 just before the last change (the output's edge columns): 89.73, 94.57.
  HD HDMI HSYNC pin skew +1.55 ns on seed 1 (data -3.28 .. -1.89).
  Block RAM is full: SD Dual has one left. About 400 logic cells are free under the gate of 7,000; the processor has 6 words left.
