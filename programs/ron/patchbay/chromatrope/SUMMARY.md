Chromatrope - the Victorian magic-lantern slide: two painted glass discs that a crank turns against each other

v0.1.0 built 2026-12-06, not flashed. Patchbay, concept round 4 (approved by Ron from the concept renders).

v1.1.0, 2026-12-31 (approved changes of the published-set review)
- Star lines: the star's table is 512 steps of 1/2048 a half arm (was 128 of 1/256). Upper half of C_CT_SHP, now 16 bits
  wide: the even step's ten bits and how much less the odd one is (stage 58, p58_f); q x f in three partials (59, 60),
  with the interpolator's two finer bits of q (p58_qs, star only). Same size and form; the other seven patterns are
  bit-exact. 512 x 16 per disc = 1 block RAM more each.
- Pattern in light areas: four camera levels (p_cam: 92, 143, 199 of 255). Level 2 = disc B's paint over the clear glass,
  level 3 = plain glass (p_pix, stage 64). S8 Single keeps level 2 plain. Plain glass on the dance clip: about a third of
  what it was.
- K4 Paint: eight sets (Neon, Ocean, Sunset, Black + White added; PAINT and LAMPS in chromatrope.py). The first four are
  unchanged. Colour table 1024 x 32 (8 block RAMs, was 4). K4 through f_step8; presets moved to the new zone middles
  (Victorian 192, Jewel 320, Sepia 448): same pictures.
- Outer columns: the first and the last pixel are their own neighbours in the luma [1 2 1] (p_out, s_yd(4) and s_yd(6)).
- Top edge: on the field's first line the camera's one-pole loads its input and the pixel side takes the cells just
  measured (k_fl, p_cam). Carry-over from the last field's bottom: 39 rows -> 1 row plus traces of the black line under it.
- Same speed: crank, slow turn, disc B's breathing and the Osc drift carry three fraction bits and step by 4, 5, 8 or 10
  eighths a field (60, 50, 30, 24 / 25 fields; m_f8, sequencer slots 127 and 128). 1080p30 is bit-exact.
- Chip (HD Analog, LZX's current core): 6,704 cells, 23 block RAMs (SD Dual 27), 0 transparency cells; seed 1 82.8 MHz,
  seed 2 90.7 MHz. Latency 84, unchanged.
- Left out: nothing.

THE PATCH
- Polar module (zoetrope's): virtual 1080-line X and Y about the screen centre -> one vectoring CORDIC every 16th
  pixel -> angle theta (16-bit turns) and radius M; interpolated back to every pixel (theta the short way round).
- Scale (K3) -> exponential band pitch pA (3 octaves): 1 / pA and 0.6 pA per field -> R = M / pA for each disc (one
  radix-4 multiplier per disc per sample) and log2 (M + 0.6 pA) (normaliser + correction ROM per sample).
- Twist (P12) -> W ~ t^1.6 per field -> wind = W x (log2 (M + 0.6 pA) - log2 0.6 pA): zero at the centre, growing
  outward (the prototype's 5 t^1.6 log1p (r / 0.6 pA)).
- Slow LFO (the slide's turn, 1/100 turn a second) + crank motor (K5) + wind -> the two disc angles, wound in
  opposite directions: A = theta - turn - crank + wind, B = theta - turn + crank - 1.15 wind.
- Second slow LFO (13 s triangle) -> disc B's band pitch breathes +-5 %.
- Two band shapers (K1, K2) -> band index + 2-bit class per disc: arm count n x theta, one shape ROM read (petal |sin|,
  wave sin, star f), radial phase q = R + camera push; alternate-sector bands for petals / rings / waves / star,
  chequer = ring + sector, spokes = sector, spirals = q + n theta, log spiral = 3.96 ln (1 + q / 0.6).
- Paint (K4) -> one 1024 x 32 colour table: (paint set, Gel / Glow, A paint, B paint) -> Y U V. Gel = lamp x A x B
  per channel (stacked gels); Glow = 1 - exp (-1.25 x 0.62 (A + B)) (two lanterns adding).
- Leading -> {class, age} keyer (cleave's): class = {A class, B class, camera level}; horizontal run from a class
  history, vertical run from a line buffer of {class, age}; a distance table per timing class turns the two runs
  into an even-width black line on every band edge of both discs. Black hub (the crank's axle) over the centre.
- Camera (kikuchi's filter-then-quantise) -> 8-pixel cells, vertical one-pole, two horizontal one-poles, x K6 ->
  four tone levels (stencil: dark = both discs, mid = disc A only, light = disc B only, brightest = clear glass) and a push added to
  both discs' radial phase (the bands bend round the subject). The levels join the keyer's class, so every cut gets
  its own black line.
- Lantern (S10) -> round mask of 0.47 screen height from the unbent radius, vignette 1 - 0.35 (r / R)^4.
- Output conditioning (the shell's): chroma [1 2 2 2 2 2 2 2 1] / 16, luma [1 2 1] / 4 and 13/16, blanking gate.

WHAT IT DRAWS
The whole screen is the slide. At the defaults disc A's eight spokes are wound against disc B's six petals at
Twist 50 %: curved arms crossing in lens shapes, the Primary paints (yellow, magenta, cyan, white glass) multiplying
like stacked gels wherever they overlap, and both discs' black lines crossing each other. The slide turns slowly,
the crank turns the discs against each other (1/60 turn a second), so the crossings bloom outward or inward, and
disc B breathes. P12 runs from straight spokes over petals (0 %) to a tight double vortex (100 %).

CONTROLS
Control      Module                        What it does
K1 Disc A    band shaper A                 Spokes, Petals, Rings, Waves, Star, Chequer, Spiral, Log Spiral (stepped,
                                           end exceptions, label-index default decode). Default Spokes.
K2 Disc B    band shaper B                 The same eight for disc B. Default Petals.
K3 Scale     band pitch (exponential)      Both discs' band size over 3 octaves: a few broad bands to many fine ones.
K4 Paint     colour table                  Primary, Victorian, Jewel (opaque black bands), Sepia, Neon, Ocean, Sunset,
                                           Black + White. Default Primary.
K5 Crank     crank motor                   Bipolar with a +-24 deadband, log speed: the discs turn against each other
                                           one way or the other. Centre = crank stopped (the slide's turn and disc
                                           B's breathing carry on). Default 672 = the concept's slow crank.
K6 Camera    camera gain                   How strongly the picture cuts the slide and pushes its bands. 0 % = the
                                           plain slide. Default 100 %.
S7 Lines     keyer width                   Fine (5 virtual px) / Bold (12, heavy leading).
S8 Discs     disc B gate                   Pair / Single (disc A alone).
S9 Light     colour table half             Gel (paints multiply) / Glow (paints add, softer and lighter).
S10 Frame    lantern mask                  Full screen / Lantern (the round slide on black, vignetted).
S11 Source   camera source                 Video / Osc (two drifting triangle oscillators cut the slide instead).
P12 Twist    wind (opposite on each disc)  0 % straight spokes over petals, 50 % lens-shaped crossings (default),
                                           100 % the double vortex. Glided (1/16 per field).

VIDEO
The camera reads luma on a stream 51 clocks behind data_in, in 8-pixel cells: a one-pole of 1/8 down the screen
(state in a cell store), two one-poles of 1/8 across, x the K6 gain. The filtered tone picks a level (0.36, 0.56, 0.78):
dark areas show both discs, mid areas disc A only, light areas disc B only, the brightest clear glass, and adds 3.5 x tone to both discs'
radial phase (1.25 x on B), so the bands bend round the subject. The picture is made only of the slide's own
paint. S11 Osc puts two slowly drifting triangle oscillators (x and y, summed: a diamond lattice) in the camera's
place. A black input (or K6 0 %) gives the plain slide.

ENGINE
- processing_delay_clks 84 (measured hsync / vsync latency, the same in every mode). Generated avid (cubist's
  parity-locked start), blanking gate, output conditioning, virtual 1080-line coordinates from the timing ID.
- Per field (vblank sequencer, one shared serial multiplier): 1 / pA and 0.6 pA (piecewise-linear exponentials),
  1 / pB (breathing), W (two multiplies), log2 0.6 pA (the same log unit with the radius forced to 0), the turn,
  the crank, the oscillators, the K6 gain.
- Per sample (every 16th pixel): 16-bit vectoring CORDIC (16 clocks), R = M x 1/p for both discs (radix-4, 8
  steps), log unit (normaliser + 512-entry correction ROM), wind = W x (log - log 0.6 pA) (radix-4, 7 steps).
- Per pixel (stages 54 .. 73): theta / R / M interpolators, n theta, shape ROM, band phase, star product, band and
  class, paint index (mod 3 / 5 / 6 by digit sums), colour address, keyer ({class, age} line buffer, distance
  ROM), paint ROM, leading, hub, lantern, vignette; stage 73 = the colour, then the output filters.
- Per line: the camera's cell store update; the keyer's line buffer.
- Block RAM: colour table, shape ROM, log correction ROM, distance ROM, keyer line buffer, camera cell store,
  sync / camera delay rings, output filter store. Two triangle LFOs and a 20-bit crank accumulator drive the motion.

STATUS
- Built 2026-12-06 with the stock LZX flow (build_queue.sh -> build_programs.sh, nextpnr router1), 8/8 configs on
  seed 1 (no [firmware] seed line), every config first time, no timing warnings.
  Config          Fmax (routed)   LC            EBR
  HD Analog       98.39 MHz       6121 / 7680   17
  SD Analog      102.48 MHz       6260          18
  HD HDMI        107.33 MHz       6120          17
  SD HDMI         96.39 MHz       6139          20
  HD Dual         98.32 MHz       6206          18
  SD Dual         89.85 MHz       6339          21
  HD Standalone   95.43 MHz       6177          17
  SD Standalone   95.43 MHz       6293          20
- Standalone synthesis (program only): 3593 LUT, 2638 FF, 1554 carry, 17 EBR; 0 emulate_transparency, 0
  self-adds (dupin), scan.py 0 sites. processing_delay_clks 84 = the measured hsync / vsync latency.
- Verification: every GHDL frame is bit-exact with the integer model (imodel.py), 0 differing pixels each: 720p
  decimation 1 at the defaults (black input, S11 Osc, selfie.jpg in, and a second capture 4 fields later: the discs
  move, 17 % of pixels change), 1080p decimation 1, NTSC (both fields), 1080i decimation 2 (both fields), and K1,
  K2, K4 at 0 and 1023 (720p decimation 2). Single-row dark-line check (thincheck) on the model: 0 runs at the
  default, Twist 0 % and 100 %.
- The first RTL-against-model diff found two RTL faults, both fixed before the build: the radius interpolator for
  the hub / lantern started each 16-pixel span from the wrong sample (the hub sat one span off), and the output
  syncs were 8 clocks early against the filtered picture (the picture would have sat 8 pixels right of the source's
  frame, with a black strip at the left); the syncs now leave at the filters' centre (latency 84).
- SD and 720p show the same picture as 1080p (virtual 1080-line coordinates, round discs on 4:3); Full loses the
  sides on 4:3, and the black hub keeps about the same size in screen pixels (it covers the centre where bands get
  finer than ~2 px), so it is relatively larger at 720p, 1080i and SD.
  Interlaced modes draw each field as a whole picture (field_n is not used), so there is no field comb.
- vmprog: out/rev_b/ron/patchbay/chromatrope.vmprog. Rebuild: ./build_set.sh patchbay chromatrope
- Not flashed. Hardware unknowns: the HD HDMI bars (output conditioning built in from the start), the colours (the
  model's hardware U/V convention; previews are in hardware hues).

CUT / DEVIATIONS
- Nothing from the cut order was cut: the breathing LFO, Glow's soft limit, all eight patterns, the full-resolution
  keyer and the camera's radius push are all in.
- Spokes have 8 arms (the concept's Lantern frame used 12); the log spiral is 3.96 ln (1 + q / 0.6) (the concept's
  ln (q + 0.3) at a different offset: a rotation of the same spiral).
- Breathing is a triangle of +-5 % (the concept: a sine of +-4 %).
- Theta is not bent by the camera (only the radial phase), as the spec says.
- The lantern vignette is exact in luma (32nds) and coarser in chroma (eighths).
- Scale has no visible effect with Spokes on both discs at Twist 0 (no radial structure to scale).
- K3 has no glide (+-1 count hold), K5 no glide; P12 glides 1/16 per field (no hold).


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 82.84, SD Analog 83.44, HD HDMI 96.01, SD HDMI 77.39, HD Dual 83.68, SD Dual 74.17, HD Standalone 94.54, SD Standalone 91.21; HD HDMI HSYNC -1.23 ns.