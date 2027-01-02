CRASH (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 System has 3 named settings (Grey, Blue, Dark) instead of numbers; it starts on Grey as before.
  The name changes at 341 and 683 of 1023, the picture at 352 and 704 (1 and 2 % of the travel later); left so, to keep the circuit.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-27. Concept round 30, approved by Ron from six stills. The controls are the page's; two presets (Long Exposure, Screen
Saver) are mine.

What it does
  An old computer that has hung. The live picture is the desktop, in coarse dots of two colours. Over it lie up to ten trails; a trail is one
  window that left up to 25 copies of itself behind while it was dragged. The newest trail lies on top, in it the newest copy, and that one
  window has its title lit. A window shows the live picture, an error box (red sign, a message, two buttons) or a copying bar. Trails grow,
  end and start again somewhere else. At the top of the slider, or on S8, everything goes to a blue screen: the desktop's dots in blue, a
  darker band and a message in large letters, its last line blinking.

Controls
  K1 Trail Length   copies a window leaves: 1 + 25 x K1 x (0.3 + 0.84 x Crash, at most 1), each trail a share of that (35 .. 100 %) (default 70 %)
  K2 Window Size    everything about the windows x 0.62 .. 1.35: sizes, steps, borders, letters (default 45 %)
  K3 Spread         the step from copy to copy x 0.7 .. 1.5 (a step is 14 .. 30 units before that), and how much a trail bends (default 50 %)
  K4 Speed          a trail's life: 50 s .. 2 s (default 40 %, 4.7 s). A trail starts at 35 % of its length and has all of it after 38 % of its life
                    and then stands still until it ends (the page's law): Speed shows over time, not in a still
  K5 System         1 Grey (teal desktop, grey windows), 2 Blue (blue desktop, cream windows, red close buttons), 3 Dark (default 1)
  K6 Camera         camera strength (default 100 %): the live picture in the windows goes to mid grey in 17 steps, the dots of the desktop
                    lose their contrast until the desktop is one flat pattern
  S7 Desktop        Dots / Live: the plain live picture as the desktop
  S8 Blue Screen    Off / On: the blue screen at once
  S9 Colour         Colour / Grey
  S10 Picture       Normal / Negative
  S11 Source        Video / Osc
  P12 Crash         trails: 1 at 0 % .. 10 from 89 %; they get longer up to 83 %; from 96 % the blue screen (default 62 %, 7 trails) (headline)
  Presets: Init (It Hangs), Blue, Night Shift, One Window (S7), All At Once, The End, Long Exposure (S7), Screen Saver (K6 15 %).

Engine (one latency in every mode: processing_delay_clks 32)
  Shell of the round 26 base (timing, input, Osc, the picture carried in two rings of block RAM, output with [1 2 1] on Y, U and V). Lengths
  are units of a 1080-line picture; the windows' own units are those divided by K2's size, counted from the middle of the picture.
  processor  a tiny processor (512 words; 469 used) runs once a field in the vertical blanking, 13,034 clocks at most: knobs with their holds
             and glides, the trails' clocks, and for each trail eight numbers (first copy's place, size, kind, how many copies, step across
             and down, bend). A trail's two random numbers come from a small scrambling step each time it starts again
  scanner    during every line it walks all copies of all trails for the NEXT line (a clock a copy) and notes, for each trail, the first
             copy that line crosses, where its edge is, and the last one. After the processor it walks once more and fills a table of the
             copies' tops and kinds (25 a trail)
  units      ten, one a trail: flip-flops with the place of the trail's next window edge and the number of the copy it is in. One shared
             set of four stages steps a unit from copy to copy when the place across reaches its edge; that place runs three pixels ahead
             of the picture, so the step is done when its pixel comes. The highest unit that is inside a window is the pixel's trail
  window     from the pixel's place in its copy: borders, title bar with a close button, the inside by kind (live picture; error box;
             copying bar). Colours are numbers into a table of 3 Systems x 64; a title's gradient is dithered between table entries
  letters    a fixed-width font of 8 x 16 dots in block RAM, 12 sentences; a font dot is 1.5 window units. Titles and button words are drawn bold (a font row
             OR the same row one dot later; no extra stage, a few cells): the page's titles are bold, the fixed-width letters read lighter
  desktop    cells of 6 x 6 units, one bit each (320 x 180 in 16 block RAM), decided on a cell's first line: the mean of the cell's first
             pixels, stretched between the picture's dark and bright levels, against a 4 x 4 pattern, and kept until the pattern's
             threshold is passed by 1/64 the other way. The levels follow the picture by at most 2 codes a field
  camera     K6 on the live picture: light towards mid grey, colour towards none, 17 steps (one multiplier does Cb and Cr in turn)
  RAM        rings 2, processor 2, trail numbers 1, copies' tops 1, font 2, sentences 1, colours 1, dots 16 = 26

How it differs from the stills
  - WHERE the trails are. The page draws a trail's place and size from a hash; the program takes two numbers a trail from a scrambling step
    of its own. Same sizes, steps, bends, kinds and counts, other places: no still can be matched window for window.
  - CUT 2 of the spec taken: no window shows the picture in squares; that kind is a plain live picture window. The size gate asked for it
    (see Build).
  - The blue screen uses the desktop's dots (cut 1, allowed by the spec) and its message is in two lines plus the blinking one.
  - Window widths come in 8 classes: 624 .. 720 in steps of 16, the big one 864 (page: 620 .. 720 in steps of 4, big 880); heights 252 .. 300,
    big 560.
  - Letters are a fixed-width bitmap font, 0.4 % narrower than the page's cells; which title and message a window carries may differ.
  - K6 has 17 steps in the live picture (a slow sweep shows them as faint steps); the page fades smoothly.
  - Drawn things (windows, desktop, letters) have their light in 44 table levels; the live picture keeps all of its own.
  - The last line of the blue screen blinks at 0.94 Hz (page 1.2), the copying bar moves with the field counter.
  - Two trails whose edges fall on the same pixel: the lower one's edge is a pixel late there.

What SD and 720p change
  - 720p: the same picture; a pixel is 1.5 units, so the letters at the smallest Window Size are coarse but readable, thin borders 2 pixels.
  - 1080i: the same picture, each field half the lines.
  - SD (480i, 576i, 480p, 576p) shows the 4:3 middle: trails near the left and right sides are cut off or gone. A pixel is 2 units wide and
    a line 2.25 units (480) or 1.875 (576), twice that in an interlaced field: titles are hard to read below about half of Window Size,
    and the desktop's dots are 3 pixels wide.
  - SD only: with Spread near 0 and Window Size near 100 % a step from copy to copy is under 4 pixels, less than the four clocks a unit
    needs; the copies' edges then come up to a pixel or two late, more towards the end of a long trail.

Checked in simulation (the fast simulator with real blanking, the page's clips)
  - the processor's program in an emulator against the law's numbers: 0 trails off at Init; over 60 random settings in four timing
    classes 3 first-copy places 4 units off; the longest field 13,034 clocks (the shortest blanking, 480i, has 19,305)
  - the six stills' presets beside the page (view/crash_page.jpg): the same things in other places
  - every control at 0 / 50 / 100 % from Init (view/crash_knobs.jpg) and with the slider at 0 % (pix/knobs_p12_0.jpg): each one changes
    the picture
  - 1080p, 720p, 1080i, 480i, 576i and 480p side by side (view/crash_sizes.jpg): one picture, SD its 4:3 middle. 576p was not run
  - eight moments of a moving clip (view/crash_film.jpg): calm; a trail that ends goes all at once
  - the two presets of mine at 720p (view/crash_full_longexposure_man_6.png, crash_full_screensaver_man_6.png)
  - a still frame with fresh camera noise on every field, luma change from field to field (mean of 1,023 / share of pixels over 16 /
    over 64): Init 2.82 / 1.07 % / 0.045 %, Blue 2.64 / 0.98 % / 0.046 %, Night Shift 2.57 / 0.98 % / 0.071 %, All At Once 3.08 / 1.24 % /
    0.309 %, The End 0.24 / 0.09 % / 0.083 %. Most of it is the noise of the live picture in the windows and the trails moving: with Speed
    at 0 the share over 64 is 0.008 %, and with the live desktop as well 0.000 %
  - the first five fields after power-up at 720p and 480i: the whole picture from the first field, nothing flashes
  - letters one to one at Window Size 0 / 45 / 100 % at 1080p and 720p, one trail with the full bend, ten trails, the tightest trails
    (Spread 0, Window Size 100 %) at 1080p, 720p and 480i, the blue screen with its last line lit (all in pix/)
  - the first and last columns and lines beside their neighbours. Found and mended: the first pixel of a line inside a live-picture
    window had a wrong colour at every raster (its Cr came from the blanking); the colour is now read a pixel ahead and nothing from
    outside the line is taken
  Not checked: a pixel-for-pixel comparison with a model of the picture (the windows were judged by eye); 576p, and the 24 / 25 / 50 Hz
  timings; slow sweeps of the knobs (only still settings); a hard cut in the scene (the dots' levels follow by 2 codes a field, so after a
  cut to a much darker or brighter scene the desktop is too dark or too bright for a second or two); Osc with every System; the switches in combination (for example the live desktop with the blue screen).

Only hardware can tell
  - whether the thin, hard window borders and letters make bars or coloured lines on HD HDMI. Colour steps above 220 from one pixel to
    the next are on 0.001 to 0.011 % of the pixels in the stills' presets (the red close buttons and signs on blue), under what brought lines elsewhere,
    so the colour's smoothing was left at [1 2 1]
  - the colours of the three Systems on a real screen, and whether the camera's colour is right on HD HDMI with this placement (HSYNC below)
  - how the desktop's dots behave on a noisy camera: in simulation a few dots of some 30,000 change from field to field on a still frame
    (the 0.008 % above); a dot holds until its threshold is passed by 1/64 the other way
  - K5's first setting after power-up (it is read as a position; the start name is the first one, so its number, 0, is also position 0)

Build
  Size gate (7,000 cells, 27 RAM on HD Analog). The first design (ten independent units, two banks of the trail table, squares) came to
  8,062 cells / 27 RAM. The one restructure: the units share one set of stepping stages, window sizes in 8 classes, one table written in
  the blanking, K6 in 17 steps with one colour multiplier, light kept on the output's scale, comparisons with fixed numbers as plain
  logic, the units' edges kept turned round so the comparison needs no inverters: 7,043 / 27, still 43 over. Then cut 2 of the spec's
  order (no squares): 6,892 / 26. Cuts 3 and 4 were not needed.
  Stock build, 8 of 8 on the default seed (no [firmware] seed line), no timing miss:
    HD Analog      79.92 MHz   6,848 cells   26 RAM
    HD HDMI        88.70 MHz   6,846         26
    HD Dual        79.74 MHz   6,966         27
    HD Standalone  84.60 MHz   6,765         26
    SD Analog      78.00 MHz   6,995         27
    SD HDMI        84.45 MHz   6,889         29
    SD Dual        78.43 MHz   7,087         30
    SD Standalone  79.82 MHz   6,912         29
  HD Analog routed alone on seeds 1 / 2 / 3: 79.92 / 82.12 / 78.98 MHz. The slowest path is from the place across through the ten
  units' comparison to the choice of the unit that steps.
  HD HDMI pin reading (one, seed 1; hs.sh's numbers as printed): hs-clk -0.67 ns, data -2.78 .. -1.74 ns.
  out/rev_b/ron/crash.vmprog, 618,998 bytes.
