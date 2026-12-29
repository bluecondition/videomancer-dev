BONFIRE (programs/ron root)
v0.1.0 built 2026-12-29. Ron's request: "Still trying to make a decent fire effect in Videomancer - let's try based on this shader", with XorDev's
Shadertoy shader "3D Fire" (a hollow cone marched in 50 steps, bent by a turbulence loop, glow added up as 1 / distance, tanh at the end). The name,
every control, the wide fire, the camera part, the colours beyond fire and the presets are the builder's, not things Ron asked for.
The shader's licence has not been checked: clear it with XorDev's terms before a release.

What it does
  Osc (the default): the shader's flame. Thin glowing sheets, folded and torn by four sizes of rising turbulence, seen through one another; the front
  half of the flame yellow to orange, the back half orange to red. Blaze widens the shader's single cone into a bonfire and then a wall of fire.
  Video: the bright parts of the picture burn. A map of heat rises from them and is the flame's shape; the picture's own light goes into the
  fire's brightness, so a face can be read in the flames. Behind the fire the scene stays dimly visible, brighter near the flames.

Controls
  K1 Size        half the picture's height is 4.5 .. 1.3 units of the shader (default 62 %); the floor stays where it is. Video: also longer flames (a row
                 of 32 lines costs 20 .. 6 of 255 heat)
  K2 Turbulence  height of all waves x .45 .. 1.6 of the shader's (default 54 %: 1.07)
  K3 Wind        lean, growing with the square of the height, to both sides (centre upright), with a slow gust. Video: from a third of the travel
                 out the heat rises to that side too
  K4 Speed       .08 .. 2 x the shader's, square law (default 55 %: .65)
  K5 Colour      once round a wheel; red, green, blue exposure = 27/32 - 250/32 (distance on the wheel)^2 octaves, another place for the back half
  K6 Camera      Video: the share of the camera (heat, brightness, scene); the burner on the floor sinks as it comes up. Osc: -3.2 .. 0 octaves of
                 light (default 100 %)
  S7 Burner      Floor / Both (the picture's lower half and its mirror image)
  S8 Flame       Smooth / Shards (the waves four times as steep and cut off)
  S9 Light       Glow / Threads (contrast 2 / 4 in the logarithm)
  S10 Mirror     Off / On (left and right alike)
  S11 Source     Video / Osc (default Osc)
  P12 Blaze      Osc: the burner's half width 36 (b - .25)^2 units, narrower higher up; height .2 + .9 b, from 70 % on 7.4 (b - .7) more. Video: the
                 floor above which a cell burns, 5 .. 100 % down from the brightest cell of the scene (default 60 %) (headline)
  Presets: Init, Torch, Burning Scene (Video), Wall of Fire, Gas Flame, Storm, Burning Glass (Video, Shards), Furnace (Both, Threads, Mirror)

Engine (one latency in every mode: processing_delay_clks 40)
  No frame store. The picture is drawn in cells of 4 x 4 pixels (4 lines of a field); a cell is one ray of 17 places, one place a clock, 17 clocks a
  cell. 481 cells a row at 1080p take at most 8,281 of the 8,800 clocks of four lines. Rows are made two ahead of the beam in three row stores.
  the light  the shader adds 1 / d over 50 short steps. Between two places the distance F is taken as a straight line; then the light of that piece is
             |P(F2) - P(F1)| / |F2 - F1| with P(F) = F / (e + |F|): 16 long pieces give the picture of the 50 steps. P and its slope are one table,
             1 / n another; one product of 12 x 6 bits
  the bend   the ray looks straight ahead (the camera is far away), so x and height are fixed along it and what depends on them alone is worked out once
             a column or a row. Left: six looks a place into the waves' tables (sizes 1, 1 / 1.75, 1 / 3, 1 / 4.5), six more a column. The
             shader's twist and moving camera are left out
  wide fire  distance to a segment instead of a point: |x| - half width; three slow waves along x make tongues of different height and put the
             columns' waves out of step (without them a wide fire is a zigzag). The flame's width is held at 520 / 326 units, or the sheet leaves
             the depth that is looked at and the floor goes dark
  a cell     log2 of the light (16 an octave) and the back half's share (16 steps). They are drawn as a surface; exposure per colour, camera light
             (12 x camera / 16 of 1/32 octave a step of 1/256), gain and contrast are sums in the logarithm; tanh is a table for each of the three colours
  heat       60 x 34 cells of 32 units (45 x 34 on 4:3), 8 bits: the hotter one of its own light above the floor and the three cells below less the loss;
             a quarter of the way a field. The levels (darkest, brightest cell) and the steepness are eased by the processor
  waves      512 x 8 tables, two banks: the processor writes 128 places x 4 sizes a field while it waits, the circuit adds the other half upside down
  output     white 767, [1 2 1] on Y, U and V, generated avid with the source's parity
  processor  511 of 512 words. Once a field: glides, phases, sizes, colours; then a set of nine numbers a row of cells
  RAM        waves 7, row store 4, heat 4, tanh 3, P 2, 1 / n 1, processor 2, picture rings 2, sums 1 = 26
  The program's rules (lines with "--|"): ld, add, sub, st; mul = a x m / 65536; mulq = a x m / 32768 for a >= 0; shr n; jmp, jn (a < 0), jp (a >= 0);
  <name an input, >name an output, name[x] with the index register.

Learned here
  - A glow summed over a march does not need the march: integrate 1 / (e + |F|)^2 exactly over long pieces.
  - A sum of logarithms does the work of five multipliers (exposure, gain, contrast, camera, tip).
  - Camera light added to the logarithm of the fire's light keeps faces readable where the flame's shape alone is only a blob.
  - Two near colours (front and back) matter more than one good palette: with the back half close to the front the fire was a flat yellow.
  - Offsets of phases (constants in sums inside the pipeline) can go into the phases' first values; accumulators replaced three depth adders.
  - Size: 6,060 cells on the first pack, no restructure.

Sizes and speed (stock build, default seed, 8 of 8 configs)
               MHz     cells   block RAM
  HD Analog    89.34   6,061   26
  SD Analog    81.82   6,212   27
  HD HDMI      83.10   6,066   26
  SD HDMI      82.48   6,101   29
  HD Dual      79.75   6,175   27
  SD Dual      86.53   6,290   30
  HD Standal.  80.08   5,775   26
  SD Standal.  84.73   5,926   29
  HD HDMI pin reading on seed 1: HSYNC 0.84 ns before the clock, data 3.01 to 1.62 ns before it (one reading).

Timings
  1080p, 1080i, 720p show the same fire; SD the same height of fire on its 4:3 picture. A cell is 4 units of a 1080-line picture at 1080p, 6 x 6 at 720p,
  4 x 8 at 1080i, 8 x 9 at 480p, 8 x 18 at 480i: threads get coarser in that order, and at 720p and 1080i thin slanting ones look a little like beads.
  30, 25 and 24 Hz frames count double. At 50 Hz everything runs 5/6 as fast.

Checked in simulation (720p60 where nothing else is said)
  every control at 0 / 33 / 67 / 100 % and every switch, Osc and on a face; the eight presets; 48 random settings of all controls together; all 15
  timings; power-up (the fire is there in the first field, the camera's fire grows over the first five or so); sweeps of K1, K2, K3, K6, P12 from end to
  end in a second and K5 over its end: no jump. Camera noise moves the light by 4 to 5 of 1023 on average (720p, 1080i, 480i).
  Largest light step from pixel to pixel: 141 to 208 of 1023 in the presets, 289 in the random settings.
Not checked
  a pixel-for-pixel comparison with the arithmetic model (the pictures were compared by eye); very slow knob movements; hard cuts.
Waiting for the hardware
  the hues; thick bars or thin lines on HD HDMI; whether the camera's colour is right with this placement (CLAUDE.md, "Camera colour can flip").
Weak
  S7 and S10 with the camera mirror only the flames' pattern, not the picture. Turbulence at 0 % is close to a flat glowing slab. A quick turn of
  Size makes the pattern far from the floor rush. Blaze grows faster above 70 %.
Note
  After the last full build two names in the comments (the processor's program) were changed, and the category "Generator", which LZX's list does not have,
  was dropped (repacked with the same bitstreams). The circuit and the program's words are the same.
