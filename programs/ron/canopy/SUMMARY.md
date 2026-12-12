CANOPY (programs/ron root)
v0.1.0 built 2026-12-11, not flashed. Concept round 10 ("year 3000" effects), built from
.ideas_work/build/spec_canopy.txt with quartz as the start-from program.

What it does
  Growth that lives in the bright and dies in the dark. The screen is directed percolation run downward: one row
  of cells per generation, and a cell lives if one of the three cells above it lives and a random draw comes in
  under the odds the camera sets for that spot (or, rarely, it is born from nothing in the bright). In the lit
  parts the odds sit above the tipping point (about 0.535) and the growth fills in as lace that starts in
  fir-tree points; in the dark they sit below it, so threads that stray in from above thin out and stop. The draws
  are a hash of (cell column, cell row - Fall's scroll), the same every field, so the lace holds still unless the
  camera moves or Fall streams the draws down the screen. Nothing is kept between frames.

Controls
  K1 Cell       cell size 2 .. 8 in 1080-line pixels, seven steps (default 3); 24-count deadband at each step edge,
                not at the ends of the knob
  K2 Contrast   the steepness of the tone -> odds curve about its middle (tone 425 above black); the curve gain
                doubles every ~170 counts (4 .. 252): at the default 25 % the ramp spans about +-170 levels, at
                100 % about +-8 (a hard switch at one tone). It shapes the curve between fixed end odds.
  K3 Sprout     births from nothing in the bright: 0 .. 8.3 x the default (default 34 %, the concept's 0.004)
  K4 Lean       bipolar, upright inside +-16 counts of the centre; toward either end the three parents are taken
                one cell to the side with rising odds (to 0.96 at the ends), so the growth sweeps diagonally
  K5 Fall       bipolar, still inside +-16 counts of the centre; the draws' row index scrolls each field,
                exponential: 3.8 px/s at the first count past the deadband, 35 px/s at the default (+43 %),
                124 px/s at +66 %, 825 px/s at the end (1080-line pixels; scaled per field rate). Left = climbs.
  K6 Camera     camera strength (default 100 %): scales the curve's output (its slope, middle and top) toward
                "no camera" (curve 0 = the dark-end odds, no births); 0 % = the bare threads from the top
  S7 Fill       Lace / Outline (only living cells with a dead neighbour left, right or above)
  S8 Lives      Bright / Dark (the tone is inverted before the curve)
  S9 Colour     White / Age (cream -> green -> blue by how far the thread has come, block RAM palette)
  S10 Roots     Top / Picture (Top: the first row is 30 % alive; Picture: empty, everything grows from sprouts)
  S11 Source    Video / Osc (quartz's two sets of slow diagonal bands, luma only, full range)
  P12 Fertility the odds window across the tipping point (headline; default 50 %, the concept's DEFAULT frame):
                0 % = 0.38 .. 0.55 (a few threads off the brightest things), 50 % = 0.50 .. 0.66,
                100 % = 0.53 .. 0.85 (dense lace in the bright, long threads into the dark, never solid)

Engine (one latency in every mode: processing_delay_clks 32)
  "cN" = N clocks after data_in; "G+N" = N clocks after the program's own avid (G = the generated pixel time).
  c1-c6     input latch, Osc, the camera level: luma boxed over 8 pixels (the middle four, doubled, at SD),
            black outside the line, minus black
  G         the program's own avid (aurora recipe): starts 3 or 4 clocks after the source's avid rise, whichever
            keeps the hsync -> start parity at the source's usual value; its width is the longest source line
            of the previous field (right on every raster and source)
  G+0       column DDA (fixed step per timing in 1080-line units, Q8), three pre-strobes before each line; row DDA
            at each line end (fixed step per timing); generation line = the first line of a cell row
  G+0..G+4  camera slew: a one-pole per cell column down the screen (1024 x 16 block RAM; shift 3 at 1080p / 720p,
            2 at 1080i / 480p / 576p, 1 at 480i / 576i); the first line of a field loads directly
  G+5..G+11 odds: tone about the curve's middle (inverted for Dark), x (Contrast's gain x Camera) in three 4-bit
            parts, + middle x Camera, clamp to 0 .. 63 x Camera (birth curve 0 .. 47 x Camera), the window
            x curve and the sprout x curve in halves -> odds p (10 bits) and birth threshold (12 bits)
  G+5..G+11 draws: (row x B) mixed once per row in blanking; (that + column x A) mixed per cell (three
            shift-adds, three xor-shifts, one per stage); r1 (odds, 10 bits), r2 (births, 12), r3 (lean, 8)
  G+8..G+14 the stored line r_c (1024 x 16: alive, above, age 9): read three cells ahead, window k-1 .. k+3,
            parents of cell k+1 (shifted one cell when Lean's draw says so), alive / oldest parent, the new word
            written at G+14 on generation lines; age = oldest parent + the cell height
  G+15..G+19 display window, Outline test, palette ROM (256 x 30), compose
  G+20..G+23 luma drawn toward black (x 13/16, white ~775), [1 2 1]/4 on Y, U and V, blanking gate on the
            program's own avid = c32 (the syncs come out of a 256 x 4 ring at c30 + two fabric stages)
  Controls are taken once a field in vertical blanking (no avid for 1024 clocks): switches, K1's zone, the
  1/8-a-field glides (K2-K6, P12; the first field loads directly), then six one-op steps for the per-field terms
  (Contrast's gain x Camera as three 3-bit partial products), then the Fall scroll, one cell row a clock.

Block RAM (9 on the HD Analog line, every one no_rw_check, emulate_transparency 0)
  cells 1024 x 11 (3), camera slew 1024 x 12 (3), sync ring 256 x 4 (1), age palette 256 x 30 (2).
  SD Analog / HD Dual 10, SD HDMI / SD Standalone 12, SD Dual 13.

Build (stock LZX flow, router1; builder seed 1 on every config, no fallback, no [firmware] seed line)
  config          Fmax (routed)   LC            block RAM
  HD Analog       96.01 MHz       4596 (60 %)   9
  HD HDMI        101.75 MHz       4597          9
  HD Dual         92.89 MHz       4710          10
  HD Standalone   97.28 MHz       4638          9
  SD Analog       96.26 MHz       4747          10
  SD HDMI         98.05 MHz       4630          12
  SD Dual         93.55 MHz       4823          13
  SD Standalone   94.61 MHz       4773          12
  Standalone yosys before the build: 2,537 LUT, 1,810 FF, 1,310 carry, 9 block RAM, emulate_transparency 0,
  dupin: no duplicate-input carries or LUTs. All eight bitstreams unpack (iceunpack).
  Fit probe before writing the pixel path: 2,342 LUT, 1,689 FF, 9 block RAM (projected ~4,980 LC). No restructure.
  HD HDMI pin-skew reading: not taken here (the orchestrator takes it).

Verification
  Whole-number model .canopy_work/model.py (the RTL's arithmetic, line by line). GHDL sims against it, all three
  channels:
    720p defaults 0 differing pixels (the deliverable rtl_default.png); 720p Camera 50 % + Contrast 68 % + Lives
    Dark + Sprout 88 % 0; 720p black input 0; 720p bear.png 0; 1080p defaults 0 (hd_default.png, the per-line
    engine at the full HD raster); NTSC 480i both fields 0; 1080i (decimation 2) both fields 0; Cell 0 and 1023
    (decimation 2) 0; a motion pair (frames 3 and 13 at the defaults, Fall's scroll 0 and 2) 0 and 0 (38 % of
    pixels differ between the two). Osc checked by one sim (it draws; not modelled).
  Sync latency (.sdk_switch_work/tools/measure.sh): hsync 32, vsync 32 = processing_delay_clks.
  The vblank sequencer, transcribed at the RTL's widths, matches the model's per-field terms for every count of
  every knob at eight timings (.canopy_work/seqcheck.py; it found K2's last count wrapping to a softer curve,
  fixed).
  Thin-line check (thincheck.py's test, both polarities): no 1-row runs at the default, P12 0 / 100 % or Outline
  (720p and 1080p); Cell 2 at 720p has 1-row runs of at most 4 px.
  Camera noise (sigma 6 of 10 bits, two independent fields, 720p): 0.36 % of pixels differ at the defaults,
  0.03 % at P12 75 / 100 %, 0 at Cell 8. The default sits near the tipping point in the mid tones, so a flipped
  cell can change the thread below it.

Differences from the spec / concept
  - Lean shifts the three-parent window one cell sideways with Lean's odds instead of ignoring one parent:
    ignoring a parent moves the tipping point to ~0.71 and kills the growth at every Lean setting.
  - K6 Camera scales the curve's OUTPUT (slope, middle and top) rather than the camera level before the curve.
    Scaling the level left K6 dead below ~45 % on real pictures (everything read as dark until the level reached
    the curve's middle). K6 = 0 is the bare threads from the top in both Lives modes; under Lives Dark that is
    not the black-input picture (black input under Dark is full lace).
  - No automatic level stretch: the concept stretched the frame's levels, the program uses luma as it comes.
  - Lace is cream and luma is capped (~775) under the [1 2 1] conditioning, so it is softer and greyer than the
    concept's pure white pixels.
  - Different random draws from the concept, so the threads fall in other places.

Resolution
  Same picture on every format by construction (fixed per-timing column and row steps in 1080-line units, fall
  speed per field rate, interlace from the timing ID only). Differences: SD and interlaced SD clamp a cell to one
  field line, so at 480i a cell is at least 4.45 units tall and Cell 2, 3 and 4 look alike there (coarser rows);
  the camera box is 4 pixels at SD; the [1 2 1] is in real pixels.

Not yet known (needs hardware)
  - Whether the crisp, near-full-swing lace bars on HD HDMI: the damier conditioning ([1 2 1] on Y/U/V, luma x
    13/16) is built in; the next lever would be a wider chroma filter (wrinkle's [1 2 2 2 2 2 2 2 1]/16).
  - Whether live-camera noise makes thread tips sparkle at the default (0.36 % of pixels a field in the model);
    the slew shift and P12 are the levers.
