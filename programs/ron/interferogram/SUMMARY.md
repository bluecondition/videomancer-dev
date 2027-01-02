INTERFEROGRAM (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K4 Light has 8 named settings (Neon, Laser, Argon, Oil, Ice, Ember, Candy, Ink) instead of numbers; it starts on Neon as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-22. Concept round 26, from the page's stills and live player.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 1). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         91.89      6,009  27
  HD HDMI           95.65      5,999  27
  HD Dual           90.56      6,115  28
  HD Standalone     93.74      5,983  27
  SD Analog         94.92      6,168  28
  SD HDMI           91.28      6,037  30
  SD Dual           88.85      6,232  31
  SD Standalone     90.67      6,122  30
  HD HDMI HSYNC pin skew -1.17 ns (good is above about -1.1).

What it does
  The picture now against a remembered moment, as in a double-exposed hologram. The moment is a small soft picture that follows the
  camera slowly, or stands still when it is held. Where the two differ the screen fills with rings of coloured light, like height
  lines round a hill: one ring for each step of difference, on a scale that grows ever slower. Where nothing has changed there is a
  quiet, slightly tinted photograph. A still scene shows no rings at all.

Controls
  K1 Memory   how fast the moment follows: time constant .1 .. 8 s (default 42 %, .63 s)
  K2 Flow     the rings run: left of centre they close in, right of it they open out, up to 3.2 rings a second. In the middle they stand
  K3 Fringes  straight fringes across the picture, none at 0, then 1 .. 44 over the width. They bend where something has changed
  K4 Light    eight sets of colours: Neon, Laser, Argon, Oil, Ice, Ember, Candy, Ink. Laser and Argon are one colour of light with a
              fixed fine grain; the rings are cut out of it as dark lines
  K5 Smooth   how closely the rings follow the picture (default 22 %)
  K6 Camera   camera strength (default 100 %). At 0 the program's own scene: five soft lights that drift between the screen's edges
  S7 Moment   Follows / Held: the moment of the flip is kept until it is let go
  S8 Ground   Picture / Black
  S9 Style    Bands / Lines
  S10 Colours One set / Two sets: one for what got lighter, one for what got darker
  S11 Source  Video / Osc (three waves clipped into soft lights)
  P12 Rings   rings from black to white: 2.2 .. 60 (default 48 %, 11, headline)
  Presets: Init, Neon Lines, Hologram, Fringe Field, Oil Film, Before/After, Ink, Drift.

Engine (one latency in every mode: processing_delay_clks 32; the picture is not a line late; the map is one field old and lies exactly on it)
  Built on the round 26 base (.r26_work/base/r26base): 80 x 45 cells of 8 x 8 samples (24 pixels wide at 1080, 16 at 720, 9 in SD), two
  one-pole filters down and two across, a smooth reader of the map (quadratic B-spline), and a tiny processor for everything that happens once a field. Its program is in the
  .vhd, in the lines that start with "--|"; .r25_work/tools/cpu25.py makes the table below them (506 of 512 words; at most 29,100 clocks
  a field at 24 to 30 Hz, 15,600 at 50 and 60, inside the blanking of every timing).
  moment    10 bits a cell; steps toward the picture by m / 64 or m / 512 once a field, rounded by a threshold of 7 bits that goes round by
            the golden ratio, each of four neighbours a quarter of the way ahead of the last
  map       10 bits a cell: 128 log2(1 + (difference - 42) / 512), 3,504 = black to white; up to 42 is noise and counts as nothing
  walk      the map's columns for a line x a gain with the cell's width folded in, then two sums a pixel. The number of rings at every pixel
            is a slice of the second sum: whole numbers, exact, no multiplier in the pixel path
  rings     place in the ring from the phase, colour 7/32 of the wheel a ring; from 1/5 of a ring a pixel on rings melt into their average,
            at 7/16 they are gone. The slope down for that sits in the last 256 words of the moment's memory
  colour    64 colours round the wheel x 2 (the second half for what got darker), 128 steps of ground, both filled by the processor
  grain     a shift register, four steps a place, that starts each line with what it held at place 704 of the line above: the same grain at
            the same place in every field, and no memory
  Sources of the .vhd: .interferogram_work/parts (pieces), micro.txt (the processor's program), colours.py, make.sh (puts them together).

How it differs from the page
  - Drift: another scene, five round lights between the screen's edges where the page has lights over a swell. Its rings are smoother.
  - Before/After: fewer stray spots than on the still, because the test catches the held moment one second before the picture and the page
    2.4 seconds before. The preset is called Before/After (a name has 15 characters at most).
  - Laser and Argon with Two sets: rings are dark where it got darker, pale light where it got lighter. On the page the switch did nothing there.
  - Flow goes the way the page's tip says (left closes in, right opens out).
  - Neon Lines, Hologram, Ink, Oil Film, Fringe Field and Init agree with the stills to small details.
  - S9 is labelled Style. On the page it was Rings, the same name as the slider.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of its own scene, with round lights, and the whole camera picture.
  From an interlaced source the map is the mean of the last two fields, so rings follow a field later. At 480i and 576i a change has to be
  2.5 % of black to white to count, everywhere else 1.2 %.
  Fine rings melt earlier in SD, where a pixel is larger: at 100 % more of the picture is an even glow.

Learned here
  - A follower that steps by 1/512 and rounds to the nearest stops short: whatever is less than half a unit a field never arrives. At 8
    seconds a change kept 1.8 rings for ever, and every test at the default memory looked right. Its threshold has to go round over all
    the bits the product has; put into the adder's rounding constant it costs nothing, and nothing is left over.
  - 9 bits of moment gave small waves along wide rings, 10 bits took 40 % off them. The block RAM for the tenth bit came from the 256 words
    an 80 x 48 map leaves free in 4,096: a small table that had a RAM of its own went there.
  - The two fields of an interlaced picture see a level edge half a line apart. Rings are drawn from differences, so every level edge
    trembled at 30 Hz. Averaging the map with the last field's cured nearly all of it.
  - A table of 12-bit row values put teeth on wide rings at 100 %; 14 bits did not.

Checked in simulation (random blanking and random RAM collisions)
  - all eight looks beside the page's (720p); every knob at 0 / 50 / 100 % and every switch, with the Neon and with the Laser set (720p);
    Init and Drift at 1080p, 720p, 1080i, 480i, 576i and 480p (Fringe Field too, on the version before the last change to the moment)
  - the number of rings at every pixel against a whole-number model of the walk: the same in 13 cases on seven timings; from the exact smooth
    curve it is off by .003 .. .007 of a ring on average up to 11 rings, .055 at 60
  - the same input every field: identical fields at 1080p, 720p and 480p, normal and Laser sets, Bands and Lines
  - camera noise on a still scene at 720p: no ring, nothing crawls. % of the picture changing by more than 16 / 64 of 1023 from field to field:
    Init 0.35 / 0, Hologram 3.62 / 0, Fringe Field 0.15 / 0, Ink 0 / 0; what is left is the camera's own noise in the photograph
  - the same with interlaced sources: at the default nothing is drawn. The street with its railings at Rings 100 %: 0.73 % of the picture lit
    at 480i, 0.48 % at 576i, 0.11 % at 1080i; with Smooth at 0 as well, 7 to 8 % (level edges, which flicker there)
  - a change that then stands still: its rings are gone 2.6 s later at the default memory, 5.6 s at 62 %, 12.5 s at 80 %, 31 s at 100 %
  - slow sweeps of P12, K1, K3 and K5, four codes a field: no jumps, but for the first fringe that appears when K3 leaves 0
  - the rings of its own scene tremble by .013 of a ring from field to field at the default, .075 at 100 %
  - the street as eight moments of a clip, the first 24 fields after power-up (black, then the colours fill in, normal after 16 fields), a hard
    cut, Held switched on while things move. The first and last column are a quarter darker: the output's smoothing meets the black there

Only hardware can tell
  - thick bars on HD HDMI. The rings are bright, saturated and in motion; [1 2 1] is on Y, U and V and white is at 767. If bars come with
    P12 near 100 %, widen the smoothing of U and V first
  - a camera that sets its own exposure, or lamps that flicker: a change of the whole picture fills the whole picture with rings. Lock the
    exposure if the camera can
  - whether 1.2 % is a good noise limit for Ron's camera: too much noise would show as sparks of the first ring on a still wall
  - flicker of level edges from interlaced sources with Rings at 100 % and Smooth at 0

Build
  stock LZX builder, seed 1, 8 of 8, no timing miss, 566,206 bytes
                  Fmax MHz   cells   RAM
  HD Analog         86.96    6,018    27
  HD HDMI           97.78    6,000    27
  HD Dual           93.58    6,125    28
  HD Standalone     92.46    5,978    27
  SD Analog         94.46    6,169    28
  SD HDMI           87.80    6,050    30
  SD Dual           97.68    6,225    31
  SD Standalone     90.53    6,136    30
  HD HDMI HSYNC pin skew +0.02 ns (good is above about -1.1). Seed 2 read +0.85. HD Analog on seeds 2 and 3: 89.17 and 90.21 MHz.
