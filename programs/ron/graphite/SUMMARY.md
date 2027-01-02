GRAPHITE (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Pencils has 8 named settings (Colour, Graphite, Sepia, Blue, Sanguine, Three Pencils, Neon, Crayons) instead of numbers; it starts on Colour as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-29. Ron's request: "Let's also try this pencil drawing filter", with a Shadertoy shader by Florian Berger (flockaroo), 2016,
pasted in ("trying to resemble some hand drawing style": 3 directions x 16 samples along the stroke on both sides, 96 looks a pixel into the stored
picture). The name, every control and default, the pencil sets, the board, the built-in picture and the presets are the builder's, not things Ron
asked for or approved.
Licence of the shader: CC BY-NC-SA 3.0 (its own header). That does not go together with a GPL-3.0 release. This program copies none of its code and
draws in another way, but it was made to look like it: ask the author before any community release.

What it does
  Strokes in three directions (two steep, one nearly level) land on the edges of the live picture and run on past them, bent in slow waves. Under them
  the picture's light as pencil shading, streaked along the same bent lines, and its colours, smeared the same way. Squared paper. The waves turn
  slowly and the page is drawn again ten times a second, so the drawing "boils" like hand-made animation.

Controls
  K1 Pressure       weight of a stroke (6 + 22 K1)(1 - .65 P12) of 16; an edge counts from 8 - 6 K1 + 5 P12 on (default 50 %)
  K2 Slant          -1.25 .. +1.25 on the lean of the two steep directions (.73 and -.45 in the middle: they cross)
  K3 Bend           height of the triangle waves in the leans, 0 .. 2 (default 40 %)
  K4 Shading        how dark the shading gets, 0 = bare paper and lines only (default 47 %)
  K5 Pencils        eight sets, 1 .. 8: Colour, Graphite, Sepia, Blue, Sanguine, Three Pencils (blue, ochre, red by direction), Neon, Crayons (the
                    camera's colours tripled). Steps with a dead band; both ends reach their set
  K6 Camera         Video: the camera over the built-in picture (default 100 %). Osc: the built-in picture over an empty page
  S7 Hand           Moving / Still (moving: the waves turn once in 5.0, 4.0 and 6.7 s; new strokes every 6 fields)
  S8 Squares        On / Off (54 units, a unit = a line of a 1080-line picture)
  S9 Ground         Paper (dark on white 767) / Board (light on dark)
  S10 Green         Drawn / Left Out (pixels with Cb + Cr more than 18 of 8 bits under neutral stay empty paper)
  S11 Source        Video / Osc (drifting coloured shapes, light in steps of 32 of 255 so that there are contours to draw)
  P12 Stroke Length 8 x 2^(4.4 P12) units: 8 .. 169 (default 42 %: 29) (headline)
  Presets: Init, Lead Pencil, Blackboard, Three Pencils, Red Chalk, Crayons, Neon Board, Long Hair

Engine (one latency in every mode: processing_delay_clks 76)
  No picture store. Ink runs: every slanted line of a direction owns one running darkness in block RAM. The columns lean; column address = column minus how
  far the columns have leaned by this line. When the beam meets a column it reads its ink, darkens it half the way at once where there is an edge of that
  direction, else lets it fade by a x m / 64 (m dithered between two whole numbers), and writes it back. A second average rounds the landing.
  A column = 2 pixels at HD, 1 at SD; a new column every 2 clocks at HD.
  level strokes  the same along the line; every time their lean has gathered a line the ink is handed one line down through a boundary RAM
  shading        light against a fixed grain (0 or 1), averaged down the same columns, so every column is one line of the pencil
  colour         averaged down direction 3's columns
  edges          slopes from two stored lines (at 480i / 576i one step across; the slope down is halved there)
  borders        a column that comes in from outside starts empty; the last columns run on after the line has ended
  output         white 767; [1 2 1] on Y; [1 2 2 2 2 2 2 2 1] / 16 on U and V at HD, [1 2 1] at SD; generated avid with the source's parity
  processor      226 of 512 words, once a field, at most 2,050 clocks: glides, waves, leans, fade, pressure, threshold

Learned here
  - Running averages down leaning columns give long bent strokes at a constant cost, whatever their length. The price: strokes run one way (down, and to
    one side), where the shader's run both ways from an edge.
  - Redrawing the moving waves every field shimmered at 60 Hz; every 6 fields reads as a hand.
  - Longer strokes add up to more ink: weight must fall and the threshold rise with the length, or 100 % is mud.
  - A smooth source has no edges to draw: the built-in picture needed steps of light.
  - A ring's read address must not start at the write address (power-up), and a column counter must not restart while the line's last columns are still in
    the pipe (dark last pixels, frozen colour).

Sizes and speed (stock build, default seed, 8 of 8 configs)
               MHz     cells   block RAM
  HD Analog    90.81   6,405   27
  SD Analog    87.70   6,560   28
  HD HDMI      90.37   6,417   27
  SD HDMI      89.46   6,458   30
  HD Dual      93.22   6,497   28
  SD Dual      92.23   6,614   31
  HD Standal.  91.22   6,429   27
  SD Standal.  84.83   6,559   30
  HD HDMI pin reading on seed 1: HSYNC 1.87 ns after the clock, data 1.99 to 0.56 ns before it (one reading).

Timings
  1080p, 1080i, 720p, 480p and 576p show the same drawing. At 480i and 576i a stroke is made of field lines two frame lines high: the drawing is coarser,
  the paper's level lines are thicker, and the shading's grain is larger.
  At 50 Hz the waves turn 5/6 as fast.

Checked in simulation
  every control at 0 / 25 / 50 / 100 % on two clips, the eight pencil sets, each switch, the eight presets; seven sizes; no simulator warnings at the
  other timing IDs run (1, 5, 8, 9, 11, 12, 13); power-up fields; a moving clip; knobs that jump; the processor's numbers against the law at 7 timings; a flat two-colour picture right
  to the first and last pixel at 1080p and 480i; with the same input every field and the hand still every field is identical (720p, 480p; two settings).
  Flicker from camera noise on a held frame, hand still (mean change of light a field, of 1023; the camera itself 11.8): Init 13.5 at 720p, 15.6 at
  1080p, 11.5 at 1080i, 11.4 at 480i; Blackboard 19.7, Neon Board 17.6, Lead Pencil 15.9, the others 8 to 13 (720p). Hand moving: 20 to 22 at a redraw.
  Largest step from pixel to pixel in the presets: light 208 to 331 of 1023, colour 0 to 80.
Not checked
  a pixel-for-pixel comparison with a model (the circuit leaves the float model on purpose; compared by eye); random settings of all controls together;
  very slow knob movements; 24 / 25 / 30 Hz pictures by eye.
Waiting for the hardware
  the hues; thick bars or thin lines on HD HDMI (black strokes on white are steep steps); the camera's colour with this placement (CLAUDE.md, "Camera
  colour can flip"); how strongly a noisy camera makes Blackboard and Neon Board flicker.
Weak
  Strokes start at an edge and run down or sideways only one way. Pressure changes little between 25 and 50 %. Bend at 100 % with long strokes makes
  upright edges into chains of waves (Long Hair is that on purpose).
