OXBOW v0.2.0 (Patchbay) -- the live river                                              2026-12-21
programs/ron/patchbay/oxbow/  (oxbow.vhd, oxbow_pkg.vhd GENERATED, oxbow.toml, gen/)
vmprog: out/rev_b/ron/patchbay/oxbow.vmprog   (v0.1.0, the still: .patchbay_work/rb_oxbow/b/oxbow_v0.1.0.vmprog)

WHAT IT DRAWS
Fisk's 1944 map of the Mississippi's old courses, alive. Power-up is stage A's still without the halo: six old
courses in survey colour (flat ribbons, thin dark banks, the newest on top) and the river in pale blue. From the
first field the river is a chain of up to 254 points that meanders across its valley by its own curvature lagged
down the stream (mig = rate x (-r0 + G r1)), held in the valley by a soft wall and a gentle pull toward the valley
line. Where a loop closes on itself (two points 6+ apart nearer than R) it is cut off: the loop is left behind as
an oxbow lake (in the river's colour, plane 6) until the next cut-off or lay-down. Every D px of migration the
river lays its present course down as the newest old course (each keeps its colour for life; the oldest goes).
The inlet at the left wanders up and down (15 s period), the outlet at the right is held on the valley line.
The camera moves the valley line away from the bright half of the picture.

CONTROLS (as built)
K1  Width      4 .. 31 px ribbons (default 417 = stage A's 15 px); the river and the lake 3/4 of it; glided
K2  Interval   D = 40 .. 380 px of migration between lay-downs, exponential (default 895 = ~285 px, ~32 s at the
               default speed; six courses hold about three minutes of the river's past)
K3  Valley     the belt, 150 .. 480 px either side of the valley line (default 868 = 430 px), glided 1/16
K4  Colour     Survey / Night / Blueprint / Dusk (label default decoded as an index, four 256-count zones)
K5  Speed      0.03 .. 1.2 px a step, exponential (default 448 = 0.15 px = 9 px/s), scaled per timing ID
K6  Camera     how far the light moves the valley line, up to 250 px (default 100 %)
S7  Lakes      Off / On (default On)
S8  Banks      Off / On (default On): the dark bank lines (ink gate in the pixel path)
S11 Source     Video / Osc (default Video); Osc = the balance swings 0.6 sin(2 pi t / 40 s)
P12 Wander     G = 1.3 .. 3.7 (how hard bends grow) and the inlet's swing 30 .. 110 px (default 50 %), glided 1/16
S9, S10 not in the TOML.  Presets: Init, Calm, Wild, Tight Nests, Wide Gaps, Night, Threads, Narrow Valley.

ENGINE
Bishop II's 24-bit microcoded engine (4 clocks an instruction), 762 of 768 words, 232 of 256 registers
(b/words.txt by routine). Multiplier widened to 12 x 24 with a round flag; new ABS op; CTL ports for the active
table's per-field peak and the camera's top / bottom light sums. Point RAM X / Y Q10 about the centre; work RAM
tables (reciprocal, exp, rate per timing ID, camera floor, lay-down ring, busy map, split list). Per field: read
controls -> camera balance -> edge guard -> cut-off scan (16 candidates, 11 at 480i) + lake re-step + removal ->
ONE forward step pass (move, drop, keep, split list, 80-px re-step into the back region) -> split pass ->
watchdog -> lay-down -> headers / codes / flip. Pass clocks (emulator max, worst setting): 480i 214.6 k of
225.2 k, 576i 232.5 k of 270 k, 720p / 1080i 225.8 k of 1,237.5 k, 1080p30 267.5 k of 2,475 k. A late pass
delays the flip one field (never seen in 4,000-pass runs).
Edge guard: active-table peak > 208 hides the oldest visible course; under 150 for 60 fields shows one more;
never fewer than 3.

CHECKS
- integer model (gen/oxriver.py) = emulator, 5 runs of 250-400 passes, 0 mismatches.
- RTL engine = emulator (every course-store write and OUT, clocks + 2): defaults 6 fields; 90 fields at K5 / P12
  max, K2 min, camera on, with lay-downs (42, 75) and cut-offs + lakes (66, 81, 88): 0 mismatches.
- GHDL image sims, RTL = model, 0 differing px: 720p fresh (n = 2), after 31 s with an 18-step lake just cut,
  Night + Banks Off, 1080p29.97, NTSC both fields, Video with a top-bright picture. The very first frame after
  configuration = the still except rows 0-11 and the last column (nothing measured yet).
- Long runs, 20,000 steps (333 s): defaults 92 cut-offs, 22 lay-downs, 140-254 points; P12 0 12 / 22;
  P12 100 % + K5 max 3,438 / 174; K3 min + P12 100 % 269 / 22; K2 min 92 / 76. Watchdog reloads 0 in all.
  Active-table peak 1080p 120-150, 720p 132-162, 480i 194-219 (guard hid a course 0-8 times). 30 min at the
  defaults: 640 cut-offs, still meandering (lapse.png).
- Float reference vs integer, 12,000 steps (partial scan): base 172 / 167 cut-offs, G 1.2 0 / 0, G 1.8 29 / 28,
  G 3.5 858 / 848, belt 200 112 / 117, rate x 4 (3,000 steps) 250 / 222.
- Pack-only HD Analog 6,238 LC / 26 RAM; emulate_transparency 0; scan.py 0 sites; dupin 0 in program logic.

REVIEW CHANGE (same day, TOML only; the netlist and the microprogram are the builder's)
The builder's default Interval was 560 (~140 px, ~15 s). Over 30 model minutes at that default the six courses
lie against the river in tight bands and the picture covers 0.51-0.64 of the screen (16 x 9 tiles with ribbon in
them, mean 0.59; the power-up still covers 0.88). At 895 the courses spread and the cover is 0.64-0.73 (mean
0.70), at the knob's top 0.70. P12 does not change the cover (it doubles the cut-off rate at 63 %). So the default
is 895 and the presets that leave K2 alone inherit it. Tried and dropped (integer model with patched constants,
.ideas_work/r23build/oxtune): bigger loops by a longer lag (0.4 -> 0.28 / 0.2 / 0.15 a point), a wider point
spacing (36 / 40 px), more curvature gain and a weaker valley pull; each draws full-height bends for the first
five minutes and then straightens (cover 0.19-0.5 by 10-15 min). The river rules stay as built.
The CHECKS above ran before this change: 'defaults' there means Interval 560; K2 enters only the lay-down count.

DIFFERS FROM THE PAGE / THE FLOAT MODEL
- A pull toward the valley line (strength x (G - 1) x speed) that the float model lacks: without it the river
  (and the float, given minutes) pins itself straight along a wall and stays there (b/scratch/lapse_def_s.png).
- The outlet is held on the valley line; the start river's off-screen tail bends down to it.
- Most cut-offs at the defaults are small necks (lakes of 80-160 px, every few seconds); a big oxbow (1-2.5 k px
  of loop) comes about every half minute. At the defaults the loops are smaller than r23_oxbow_5's full-height
  ones; after the first minutes the picture is a braid of courses over the middle two thirds of the screen,
  not the still's full-height bends (the still is only how it starts).
- The halo plane is gone (plane 6 is the lake). The lake is drawn in the river's colour.

WATCH ON HARDWARE
- The camera is slow and weak by design: at 60 s the three K6 frames of the sheet are nearly the same picture.
- The camera path (sparse luma sums) is new: a bright top should push the river down over tens of seconds.
- 480i pass margin 4.7 % at the worst point count; a late pass = one field of the river standing still.
- Seed 4 pinned (seed 1 missed HD Analog at 71.5 MHz). HD HDMI HSYNC +0.41 ns on seed 4.
- Edge guard at 480i in the wild settings (peaks 216-219 > 208): an old course may blink off and back.

BUILD (stock LZX flow, router1, [firmware] seed = 4; 2026-12-21 16:36-16:48, the rebuild after the Interval default
change: the same netlist and seed, every figure identical to the builder's 16:12 build)
  config          Fmax MHz   LC      RAM   seed
  HD Analog       82.31      6,238   26    4
  SD Analog       83.74      6,375   27    4
  HD HDMI         77.01      6,218   26    4     HSYNC +0.41 ns of the clock (data -3.01..-1.53; re-read at review)
  SD HDMI         69.30      6,272   29    4     (SD Fmin 27 MHz)
  HD Dual         82.67      6,351   27    4
  SD Dual         84.80      6,460   30    4
  HD Standalone   77.94      6,166   26    4
  SD Standalone   82.32      6,279   29    5     (seed 4 stalled 300 s on the core's own self-add; stock fallback)
  out/rev_b/ron/patchbay/oxbow.vmprog, 623,419 bytes. Seed 1 missed HD Analog (71.49 MHz): HD Analog seed spread
  1-6 = 71.5 / 79.4 / 76.5 / 82.3 / 75.9 / 82.5. scan.py 0 sites, dupin 0 in program logic, emulate_transparency 0.

STATUS: timing-closed, sims = model.
