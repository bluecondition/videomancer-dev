PHASOR (programs/ron root)
v0.1.0 built 2026-12-09, not flashed. Concept round 8 ("a video effect from the year 3000"), approved by Ron
2026-12-08 ("OK let's try to build it"). Concept page: https://claude.ai/artifact/2cXjMMFFhGah7wX7EYo2iY

v1.1.0, 2026-12-31: approved changes of the published-set review
  K3 Angle (real-angle). The field's direction vector is turned by K3 per pixel in two added stages (s_f1 -> s_f2
    products with |cos| and |sin| from C_COS, 0 .. 32 -> s_f3 sums); the field is worked out earlier (s_ncx, luma
    tap s_nt5), so the latency stays 112. Zoom and Swirl keep the detail of both axes full. In Pan, Part, Shear and
    Luma each axis' detail follows its share of the direction, so K3 = 0 is the old picture and edges that don't
    flow rest. No glide. Zoom at 90 degrees is Swirl. The presets Zoom and Swirl have K3 = 0.
  Neon on black (neon-on-black). In Neon the pedestal follows K6 (C_PED, 414 x Video / 16). Relief keeps its grey.
  Coarse up / down band (big-vertical-flow). A store of the picture, 64 row slots x 64 columns x 8 bits (r_cs), rows
    of 18 virtual lines. The new picture is written 5 slots away from the shown one, so all eight rows of a pair
    come from the field before. Per cell the rows are read one after another and weighted from a ROM (C_CW, p_cw,
    p_rcf .. p_cr), the result is interpolated between lines and columns and joins at c92 (s_vd, s_vq). S8 Counter
    turns it the other way, like the coarse sideways band. It moves in Zoom, Swirl and every direction that is not
    exactly sideways.
  Outer pixel columns as bright as the rest (s_yo2, s_w2y). K2 at the bottom gives Pan (label-number decode gone).
  The speed was the same on every format already.
  Checked: 720p and 1080p30, power-up and presets except Zoom and Swirl: not one pixel differs apart from the outer
    columns (Luma Split: 1.2 of 1023, its brightness is read one tick later). Flow direction measured on a frozen picture:
    K3 0 / 90 / 180 / 270 = right / down / left / up, 360 = 0.
  no_rw_check: r_cs: a new row goes into the slot of the row five back, and the display reads three back at most;
    r_cf (column filter): the value is taken four clocks before the write to the same cell; C_CW is a ROM. emulate_transparency 0.
  Build: 6,023 cells, 25 block RAM on HD Analog, 83.5 MHz (seed 1), 77.1 MHz (seed 2); HD Dual 6,144 cells, 90.2 MHz;
    SD Dual 29 block RAM. Latency 112.

What it does
  Motion without movement. The picture's detail is split into quadrature pairs (the detail D and its quarter-wave
  partner Q) at three horizontal scales and two vertical, and the pair is turned in phase:
      out = picture - D + drive x (D cos phi + s Q sin phi)
  An edge becomes a line, then the reversed edge, then a line again, so the whole picture appears to stream in the
  direction of the field while nothing in it travels. A paused frame looks like a relief of the picture. Colour
  fringes come from the same turned pair (K4).

Controls
  K1 Twist     the phase differs across the screen: none .. four turns left to right
  K2 Field     which way things flow: Pan / Part / Zoom / Swirl / Shear / Luma (bright goes one way, dark the other)
  K3 Angle     turns the direction of the flow, one whole turn, ends alike (Pan: right, down, left, up; Zoom: out,
               swirl, in, swirl back)
  K4 Spectrum  colour fringes off the turned detail, 0 .. 3.9x (default 30 %)
  K5 Flow      bipolar turn rate, centre = still; top about 8.6 turns a second, default 65 % = 2.4 turns a second
  K6 Video     how much of the camera picture stays under the detail (default 100 %)
  S7 Motion    Smooth / Step (the phase moves in quarter turns)
  S8 Bands     Linked / Counter (the coarse band flows the other way)
  S9 Lines     Relief / Neon (the turned detail folded to bright lines on a slightly darker picture; on black when
               K6 is down)
  S10 Way      Out / Cross (the sideways direction flips, the up / down one stays)
  S11 Source   Video / Osc (diagonal triangle planes with colour)
  P12 Depth    fine band only -> + middle band -> + coarse band, then the drive rises to 2.6x (headline)

Engine (one latency in every mode: processing_delay_clks 112)
  "cN" = the register that holds pixel k N clocks after data_in.
  c1-c4     input latch (U/V swapped in, swapped back at the output), Osc, one-line luma buffer: the bank runs on
            the line ABOVE (8-bit luma), so the picture sits one line low and a field's first line is black
  c5-c8     vertical pair on three lines of half-width luma (line above from a second buffer), x Angle
  c8-c10    band 1 pair at pixel rate; bands 2 and 3 are the same 7-sample pair on box-4 and box-16 decimations:
              2D = (2 x0 + 1 - (x-2 + x+2)) / 2        2Q = (14 (x-1 - x+1) + 3 (x+3 - x-3) + 8) / 16
  gains     bands 2 and 3 x 0..12/16 (P12), then linear interpolators back to pixel rate (running sums that land on
            every sample exactly; band 3 goes 1/16 -> 1/4 -> 1/1)
  c91-c94   bands summed; Q steered by the field (sign + 5-bit size, sideways and up / down), D kept
  c94       phase = per-line accumulator (Twist) + the field's Flow phase; a negative field mirrors the quadrant and
            reverses the residual rotation, which is exactly -phi
  c95-c100  quadrant turn + 5 CORDIC steps on 12-bit lanes (gain 1.164, folded into the drive)
  c95-c103  body = (picture - detail - mid grey) x Video, waiting in a ring
  c101-c104 Neon fold; drive in two 3-bit halves; colour axes E = R - P/2 and H = R + P/2 x Spectrum; sums
  c105      clamps by top bits (luma 64..831, chroma 64..959), neutral outside the active line
  c106-c111 output conditioning: luma [1 2 1]/4, chroma [1 2 2 2 2 2 2 2 1]/16
  c112      blanking gate
  Flow is a 20-bit accumulator stepped by an ~18.1 kHz tick made from the pixel clock, so it runs in real time on
  every format (480p / 576p assumed 27 MHz).
  Fields come from virtual 1080-line coordinates (timing ID), so Twist and the field shapes are the same picture at
  SD, 720p and 1080p.
  Every multiply is a row-per-bit shift-add (f_mul); subtracts run on inverted stored operands (f_add1).

Block RAM (15 on the HD Analog line, every one no_rw_check, emulate_transparency 0)
  luma line buffer 2048 x 10 (5), half-width line buffer 1024 x 8 (2), band-1 ring (1), band-2 ring 256 x 32 (2),
  vertical ring (1), main luma ring (1), chroma + sync ring (2), body ring (1).

Build (stock LZX flow, router1, builder seed 1, no [firmware] seed line)
  config          Fmax (routed)   LC            block RAM
  HD Analog       94.35 MHz       4965 (65 %)   15
  HD HDMI         98.32 MHz       4958          15
  HD Dual         92.17 MHz       5079          16
  HD Standalone   92.34 MHz       4948          15
  SD Analog       97.45 MHz       5102          16
  SD HDMI         95.43 MHz       4992          18
  SD Dual         96.46 MHz       5175 (67 %)   19
  SD Standalone   96.66 MHz       5074          18
  All 8 pass on the first attempt (HD needs 74.25 MHz), about 29 s a config.
  HD HDMI pin-skew reading at seed 1 (one route): HSYNC +0.47 ns, data -2.36 .. -1.25. No sweep.
  Fit history: first RTL probed at 6,251 packed LC for the program alone (over the gate); the arithmetic was
  rewritten (row-per-bit multipliers, inverted-operand subtracts, top-bit clamps, new interpolators, a real-time
  Flow tick) to 3,457; with the chroma output filter the program is about 3,700.

Verification
  GHDL image sims against a bit-exact integer model of the RTL (.phasor_work/model2.py): 0 differing pixels in Y, U
  and V over the full frame for Depth 0 / 40 / 100 %, Angle, all six fields, Counter, Neon, Cross, Spectrum, Video
  and Step; Flow checked by fitting the phase of two successive fields (4/256 turn a field at full Flow in the test
  raster, 4.35 expected). Osc is not in the model.
  Two faults were found that way: the vertical band's delay ring only advanced during active video, so the right 82
  pixels of every line were wrong (fixed: it runs every clock); and a simulation-only double driver on the band-1
  registers.

Different from the concept page
  - S8 is Linked / Counter, not Linked / Split; S10 is Out / Cross, not Out / In (Flow is already bipolar).
  - Matched 7-sample pairs per band instead of the page's 15-tap Hilbert filter: a little less clean a quarter-wave
    at the band edges.
  - The fine up / down band has a 3-line window (v1.1.0 added a coarse one).
  - Fringe gain follows Spectrum only (not the drive), and the two colour axes are rounded to R -/+ P/2.
  - Luma is clipped at 831 (bright camera whites flatten) and the output smoothing is always on (HD HDMI bars rule).
  - The picture is one line low with a black first line; chroma is not delayed by that line.
  - Bands 2 and 3 sit half a pixel to the right of ideal; coarse detail fades in over the first pixels of a line.

Resolution
  The filter bank works in pixels (wavelengths about 4, 16 and 64 px). At 720p the bands are 1.5x coarser relative to
  the picture than at 1080p, at SD about 2.7x. Twist, the fields and Flow are resolution-independent.

Hardware status
  NOT flashed. To watch on HD HDMI: thick bars at high Depth / Spectrum (next lever: lower the luma ceiling from 831
  toward 770), camera noise shimmering in the fine band at low Depth, strobing at fast Flow with Step.


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 83.45, SD Analog 87.29, HD HDMI 88.50, SD HDMI 86.27, HD Dual 90.20, SD Dual 76.64, HD Standalone 90.42, SD Standalone 81.61; HD HDMI HSYNC -0.31 ns.