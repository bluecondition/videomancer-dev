REEDED (programs/ron root)
v0.1.0 built 2026-12-13, not flashed. Concept round 12 (catalogue combos: lens array x mirror x chromatic split),
approved on the page. Skeleton from kilim (timing class, generated avid, Osc, output stage).

What it does
  The screen is a row of flutes. A phase counts across the line (2^20 a flute). A 256-entry table, refilled every
  field, says for each place across a flute how far sideways to read the picture: d = -(shape x half flute x
  Distance) in eighths of a pixel, Distance 0 .. 2.6. 0 = clear, 1 = every flute reads one column (a streak),
  above 1 = mirrored, each flute showing more than its own width. A second read at d x (1 + Fringe/32) + Fringe/2
  pixels gives the fringe: (second luma - first) goes on as +V / -U (5/8) and +Y (1/8).

Controls
  K1 Flutes: 64 steps, 96 .. 16 virtual pixels a flute (20 .. 120 flutes), held +-3 counts (default about 44)
  K2 Tilt: tan up to +-0.97, still +-12 of centre, turns about the middle line (540)  K3 Fringe 16 steps
  K4 Wave: two slow oscillators down the screen (402 and 201 virtual lines), up to +-0.75 flute
  K5 Slide: bipolar, still +-20, up to 1.8 flutes a second (default about one flute in 6 s)
  K6 Video: (x - 512) x gain / 32 + 512 on Y, U and V, default 32
  S7 Round (table: u (1 + 0.2 u^2)) / Prism (+-half: strips step sideways and swap)  S8 Clear Strip (middle third)
  S9 Frosted (+-8 px shake at 1080, +-6 at 720p, +-4 at SD)  S10 Ribbed (shading table) / Flat  S11 Video / Osc
  P12 Distance (23 %), glides 1/8 a field.

Engine (processing_delay_clks 272; own avid, parity-locked, 4 clocks after the source's)
  Input t1-t6: latch (U/V swapped), Osc, Video gain, 8 bits, ring word = luma & step to the next pixel; the
  line's last pixel is held through blanking. Three 512-pixel rings (luma+step 16 bit, luma 8, chroma 16) and a
  sync ring; the output side runs 250 clocks behind, so a flute reads up to 240 pixels either side on the SAME
  line. Read address = (ring address of the line's pixel 0) + max(0, pixel + whole pixels of d).
  Output r0-r14: phase, table read, read places, ring reads, luma between two pixels (3-bit fraction), fringe,
  flute shading (x table / 128 on luma above black), [1 2 1] on Y, U, V, blanking gate.
  Sequencer: per field knobs, flute size (tables C_INC / C_HP, x 1 / 1.5 / 2 for 1080 / 720 / SD), tilt step,
  Kd, slide; then the table fill (256 entries, 6-stage pipeline). Per line (end of the output line): one step a
  virtual line of tilt and the two oscillators, then the next line's start phase.

Sim (GHDL, .combo12_work/sim): flat glass (Distance 0, Flat, Fringe 0) returns the input at shift 0; default and
  far-back / tilt / wave / clear-strip pictures on Tears of Steel frames look as designed.

Block RAM 9 (HD Analog): rings 2 + 1 + 2, syncs 1, table 2, shape ROM 1.

Build (stock LZX, router1, builder seed 1, no [firmware] seed)
  HD Analog 84.28 MHz 4615 LC 9 | HD HDMI 78.28 4612 9 | HD Dual 90.56 4716 10 | HD Standalone 81.87 4584 9
  SD Analog 80.85 4769 10 | SD HDMI 79.32 4650 12 | SD Dual 92.38 4843 13 | SD Standalone 89.85 4717 12
  HD HDMI pin skew at the builder's seed (one route, no sweep): HSYNC -0.37 ns, data -2.59 .. -1.16.

Open
  Not flashed. Raw camera video goes 6 FFs deep, then block RAM. No luma scaling on the output; if HD HDMI bars
  at fast Slide, add the luma scale of the bars fix.
