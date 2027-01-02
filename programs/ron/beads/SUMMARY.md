BEADS (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Palette has 8 named settings (Natural, Vivid, Glass, Wood, Bone, Jade, Amber, Neon) instead of numbers; it starts on Natural as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-18, not flashed. Concept round 16 ("Beads"), approved on the round-16 page 12-17.

What it does
  A bead curtain with the picture on it. The picture is strung on hanging threads; on each thread a bead runs
  downward for as long as the picture keeps its colour, so a bare wall is long tubes and a face a crowd of short
  beads. Every bead is glossy, and the whole curtain swings: a wave travels through it and the picture bends
  with the threads.

Controls
  K1 Threads (spacing 11.5 .. 31.5 pixels of a 1080-line screen)  K2 Gap (between threads and between beads,
  5 .. 48 % of the spacing)  K3 Breeze (how far the curtain swings at the foot of the screen, 0 .. 96 pixels;
  0 = it hangs still)  K4 Speed (the wave, up to about one swing a second)
  K5 Palette 8 steps (natural, vivid, glass, wood, bone, jade, amber, neon)  K6 Video (camera strength)
  S7 Finish Glass / Matte  S8 Thread Shown / Hidden  S9 Ground Black / White
  S10 Beads Discs / Pearls (the shortest bead: one row, a flat disc, or two rows, a round pearl)
  S11 Video / Osc
  P12 Run: how much the colour may change before a bead ends (every row its own bead at 0, long tubes at 100 %)
  Differences from the concept page: the spacing starts at 11.5 pixels, not 10; a unit row is half a thread
  tall, not six lines; the picture sits one thread spacing low (16 lines at the default), not 18 lines; a
  bead takes the colour of where it starts (the sketch used the whole bead's mean); S10 is new, and P12 at 0
  gives round pearls only with S10 at Pearls (at Discs it gives stacked flat discs); the palettes are named.

Engine (processing_delay_clks 24; own avid, parity-locked)
  Threads and unit rows are laid out in half-pixel units of a 1080-line screen, so every raster gets the same
  curtain. A unit row is half a thread tall.
  Measure, every line: each thread's middle 16, 8 or 4 pixels are averaged, then averaged down the unit row
  (half the new line, half the old; a per-thread memory). Camera strength is applied to the result.
  Decide, on a unit row's last line, a thread at a time: the row joins the thread's bead while
  |dY| + (|dU| + |dV|) / 2 from the bead's own colour stays under T = Run^2 x 64 codes of 255, else it starts
  a new bead in the row's colour. A bead is at most 63 rows; the count starts from the thread number's bits
  reversed, so the joints of long tubes are staggered. Last field's breaks are kept (one bit a decision, in
  the order they are made, 32 768 bits) and move the threshold a quarter either way.
  Draw, two unit rows behind the measure: when a row is decided its entry is written as (the colour of the
  bead in the row BEFORE, did that row begin a bead, does this row begin one), which is everything the row
  before needs: its colour, a rounded top, a rounded bottom. Two banks by row parity, so the draw never reads
  a bank that is being written.
  Per pixel: x' = x - A(y) sin(kx x + phi(y)), A growing down the screen, phi lagging down the screen and
  advancing each field (a quarter sine wave in block RAM, one multiply). x' is not divided by the spacing:
  each pixel adds (its step + the change in offset) to a place-in-thread counter that wraps a thread at a
  time; between lines the first pixel's place is loaded and brought into range by adding or taking whole
  threads. u = offset from the thread's middle x 2048 / bead width (32 = the edge); v = distance into a rounded
  end over its radius, worked out per line for the three cases (top, bottom, a one-row bead) on one shared
  multiplier; lit when u^2 + v^2 <= 1024. The same sum is the shade (glass: 1 at the middle to 1/2 at the
  edge), and a highlight runs down the left side at u = -0.38, fading into the rounded ends.
  Colour: the picture's own (x 4 chroma, x 6 vivid) or two inks blended by brightness, on a black or white
  ground, with the thread one pixel wide where no bead covers it. Output [1 2 1] on Y, U and V, blanked
  outside the avid.

Sim (GHDL 720p, a Tears of Steel frame, .combo12_work/sim/beads_a0, defaults): matches the concept sketch:
  long tubes down the plain wall, short beads and flat discs over the faces and the scarf, a highlight on
  every bead, the threads leaning toward the foot of the screen. One sim, right first time.

Block RAM 17 (HD Analog): the break memory 8, the rows' entries 4, the thread's row mean 2, the thread's bead
  2, sine and reciprocals 1.

Build (stock LZX, router1, [firmware] seed = 3)
  HD Analog 93.31 MHz 5636 LC 17 | HD HDMI 93.74 5635 17 | HD Dual 89.06 5735 18 | HD Standalone 89.17 5511 17
  SD Analog 85.82 5779 18 | SD HDMI 96.46 5634 20 | SD Dual 92.94 5863 21 | SD Standalone 93.46 5682 20
  Seed 1 also passed all eight (88.8 .. 96.7 MHz) but its HD HDMI pin skew read HSYNC -0.78 ns. Seed 2 read
  -0.44, seed 3 +0.76 (data -2.55 .. -0.65, 93.74 MHz). Seed 3 taken.
  No doubled-input adders in the netlist (dupin: none); no read-during-write emulation on any memory.

Open
  Not flashed. What a still cannot show: how steady the bead ends are on a live noisy camera (the break
  memory is there for it), and how the swing feels.
  The top two unit rows of the screen are bare thread (the draw runs two rows behind), and the picture's
  bottom two rows are not drawn.
  Other rasters: the same curtain at 720p. At SD the screen is 4:3, so the default is 90 threads (not 120)
  of 8 pixels, and at 480i a unit row is under two field lines, so rounded ends and discs are coarse.
