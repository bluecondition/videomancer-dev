Survey - the camera read as height and drawn as a shaded survey map, sea level on the slider

v1.1.0, 2026-12-31: approved changes of the published-set review
- The camera is read from true black: luma >> 2 minus 16 (it took 64 away, so everything under a fifth of white was one flat
  height). The shadows get their own contours and slopes. CAMK 2600 -> 2030 keeps the camera's share against the built-in
  terrain. The camera's black level (k_xmn) follows the field's darkest cell by 1/8 of the gap a field (a jump of 512 or more
  is taken at once; the Osc terrain's too, it has no grain), so grain in the dark no longer shakes the map.
- The amount of sea stays: P12 default and Init 389 -> 510 (38 -> 50 %), Swiss Relief 250 -> 370, Island 420 -> 320, Engraved
  Chart 480 -> 360 (both Dark high). Dry Land, Archipelago and Thermal Osc unchanged. Matched on the share of land in three
  clips (720p60, settled): faces 25 % before, street 37, dance 71; at 490 it is 27 / 35 / 73, at 530 23 / 29 / 71, at 569 (the
  same grey, the review's first number) 21 / 24 / 68, too much sea wherever the picture has no true black.
- K2 above 40 %: the dark limit of the hill shading follows the knob, 141 of 256 up to 40 % to 214 at 100 % (engine: fq, sent in
  ALU bits 31 .. 24; pixel stage 28: c_dk). Up to 40 % nothing changed.
- Hachures: every second row stands half a stroke to the right (d_hodd, hx start), with a half stroke at the left edge.
- K1 glides the short way round (the difference modulo one turn), so 1000 -> 20 is a turn of 15 degrees.
- K4: a register under 4 counts as the label index only until the knob has first moved (s_k4_live): the bottom of the knob is
  Atlas, not Thermal.
- The outermost picture columns are as light as their neighbours (the luma [1 2 1] took black from outside the line).
- One speed in every format, 1080p30's: terrain drift, sun, tide and surf step by the field's length (f_rt, engine input RT;
  the terrain adds its step 0, 1 or 2 times a field). 60 Hz formats now move at half their old speed.
- 500 of 512 microcode words, 110 registers. HD Analog 6,841 cells, 21 RAM; seed 1 84.18 MHz, seed 2 88.43 MHz.

v0.1.0 built 2026-12-06, not flashed. Patchbay, concept round 4 (approved by Ron from the concept renders).

THE PATCH
- Camera luma (tapped at the input) -> 8-pixel cells (box sum) -> two vertical one-poles (V1, V2) in the shared
  slew unit -> x'' (S7 Dark high inverts it; S11 Osc swaps in the oscillator terrain instead) -> black level
  removed (the field's minimum, eased 1/8 a field) -> x K6 (a square-law camera gain from the engine).
- Base terrain: four oscillator octaves (phase accumulators drifting slowly, 6-bit sine ROM, products of
  across x down sines) summed 1, 1/2, 1/4, 1/8 -> 13-bit base. Osc (S11) feeds a re-weighted copy
  (o1 - o0/2 + o2/2 + o3/4) in the camera's place at full level.
- Height mixer: K6 x camera + base, then AUTO-RANGED: the field's min / max are measured and the engine eases
  the gain and offset 1/8 a field (two snaps at program load, re-centring on a flat or clamped field), so a
  black input or K6 0 % stretches the base terrain to a full map.
- Two horizontal one-poles (H1, H2) along each line -> tone line (block RAM), then a vertical one-pole on the
  tone line itself (the line above is its state) -> no line-to-line slope noise.
- Display cell engine (per 8-px cell of the line above): band position kf = (h - sea) x 1/I (K3), slope across
  and down, |grad| (max + min/2), the fall line's direction, the hill shade a = Lambert against the sun (K1, the
  LFO swing, K2), waterline index (depth through the (n + phase)^1.75 table), contour width g; all lerped back
  to every pixel.
- Band keyer: distance to the nearest band edge against g -> even-width contours, every fifth bold, the coast
  boldest; Hachures (S8): 16 x 16 px cells, one stroke each from a stroke ROM, direction + weight per cell,
  every second row half a cell to the right.
- Colourizer: one palette table per map (K4) for land bands (green, tan, brown, snow) and sea bands (pale
  shallows to deep blue) or the chart's white sea; shade toward black (shadow) or white (light side).
- Sea: P12 sets the sea level; the tide LFO (K5, bipolar with a deadband) moves it a little; the surf /
  waterlines run in toward the beach (S9 Waterlines: nine lines that echo the coast on a white sea).
- Graticule (straight parallels and meridians) and the border: paper margin, two neatlines, a piano-key scale
  (S10 Grid).
- Output conditioning (the shell's): chroma [1 2 2 2 2 2 2 2 1] / 16, luma [1 2 1] / 4 and 13/16, blanking gate.

WHAT IT DRAWS
The camera becomes a coloured relief map: bright parts are hills (Light high), the darkest parts flood as the
sea, with layer tints, hill shading from the upper left, brown contours (every fifth bold), a bold black coast,
a navy graticule and a black-and-white border scale. With no camera the oscillator terrain is the map. The
sun swings slowly (the shadows creep), the tide rises and falls and the surf lines run toward the beach; the
base terrain drifts. P12 runs from dry land with every contour (0 %) to a few island peaks (100 %).

CONTROLS
Control      Module                        What it does
K1 Sun       light direction               Hill-shading light all the way round (+ the LFO's 20 degree swing).
K2 Relief    slope gain                    Flat map at 0 to deep relief, near-black cliffs at 100; with Hachures, the stroke weight.
K3 Interval  band reciprocal               Contour spacing, about 8 to 40 bands across the height range.
K4 Map       palette / overlay set         Atlas, Swiss, Nautical, Thermal (stepped, end exceptions, label default).
K5 Tide      tide LFO + surf               Bipolar tide speed with a deadband; centre = slack water.
K6 Camera    camera gain                   Camera share of the height, 0 % = base terrain alone. Default 100 %.
S7 Land      tone inverter                 Light high / Dark high.
S8 Lines     keyer select                  Contours / Hachures.
S9 Sea       sea style                     Tints / Waterlines.
S10 Grid     overlay                       Graticule + border on / off.
S11 Source   source select                 Video / Osc (fractal oscillator terrain).
P12 Sea Lvl  sea-level comparator          Dry land (0 %) .. only islands (100 %). Default 50 %.

VIDEO
Same picture at SD, 720p and 1080p (virtual 1080-line coordinates). Interlaced classes draw per field line and
weight the vertical slope by line height. Processing program: the camera is used in every mode (S11 Osc
replaces it). processing_delay_clks 44.

ENGINE
Per-field microcoded engine (Hardline flute's, as kikuchi / shadowbox), started at every zone start with a
watchdog: knob glides, camera gain, auto-range, sun / relief, tide, interval, hachure thresholds. 500
microcode words; default run about 8,250 clocks, worst case 8,926 over a 1,680-run knob sweep (real NTSC
vblank about 14.5k).

STATUS
- Build (stock LZX flow, .kinetic_work/tools/build_queue.sh patchbay survey, router1, seed 1 on every config,
  no [firmware] seed needed): 8/8 Completed, out/rev_b/ron/patchbay/survey.vmprog.
  Config          Fmax        LC          EBR
  HD Analog       85.70 MHz   6757        21
  SD Analog       88.07 MHz   6901        22
  HD HDMI         88.51 MHz   6757        21
  SD HDMI         87.46 MHz   6819        24
  HD Dual         85.08 MHz   6883        22
  SD Dual         81.08 MHz   7006        25
  HD Standalone   82.47 MHz   6805        21
  SD Standalone   85.95 MHz   6932        24
  The first build missed HD (72.55 / 74.17 / 70.30 MHz): the critical path was the border's side distance (a
  12-bit compare, a halving mux, a saturation and a 6-bit compare in one stage). Each side is now saturated to
  6 bits by zero tests first (bit-exact), and every HD config gained 11-15 MHz.
- HD HDMI pin skew of the shipped placement (seed 1, byte-identical re-route): HSYNC +1.04 ns, data -2.59..-0.89 ns,
  88.5 MHz: inside the usual window.
- Standalone synthesis (program only): 3806 LUT, 2628 FF, 1445 carry, 21 EBR; 0 emulate_transparency, 0
  CARRY self-adds (dupin; the one duplicate-input LUT, the sea shade a/4 + a/8 on a signed value, was removed by
  making the sea shade a/4), scan.py 0 sites. processing_delay_clks 44 = the output sync latency.
- Verification: every GHDL frame is bit-exact with the integer model (imodel.py), 0 differing pixels each:
  720p decimation 1 at the defaults (black input), S11 Osc, selfie.jpg in, a second capture 4 fields later (81 % of the pixels change); 1080p decimation 1 (black); NTSC
  decimation 1 (both fields); 1080i decimation 2 (both fields); K4 Thermal (720p decimation 2). The first diffs
  found three RTL faults, all fixed before the final build: the contour widths took effect one pixel late at
  every cell start, the chroma box skipped the line's first sample (a constant V offset, per-line chroma streaks
  with Grid off), and the output syncs left 4 clocks before the picture (a 4-pixel black strip at the left).
  The Osc diff showed the model, not the RTL, was off: the RTL's first field after load is camera-less (the zone
  latches the running minimum's power-up value), and the model now does the same.
- Single-row dark-line check (thincheck-style, on the model): 0 runs >= 24 px at the defaults, P12 0 % and
  100 % (black input and bear) and on the selfie; one 27-px run in the bear Nautical Waterlines case.
- Bands present (model, 4 fields): black 21, bear 23 / 22, selfie 20 / 22, stim_c 23 / 22, stim_d 23 / 22
  (Light / Dark high); a black input at Dark high also gives the full 21-band map.

CUT / DEVIATIONS
- Cut order 1-4 taken: hachure jitter, the Swiss violet shadow tint, the graticule's curvature (straight
  parallels and meridians), the octave warp of the oscillator terrain.
- 6-bit sines in the terrain unit; the hill shade is an unnormalised Lambert (CX dx + CY dy) with 3-level chroma
  shading; the piano keys are 87.5 virtual px; the border distance on interlaced classes counts px pairs (within
  about 12 % of the design widths).
- Added: the camera's black level is removed (the field's minimum, a field late) before the spec's min / max
  auto-range, so a bright or flat picture does not push the map out of range. At program load the first field
  is camera-less and the range snaps twice (the second snap with the camera); a flat or clamped field re-centres
  the range at the same span instead of being skipped (no camera at Dark high used to stick as one blue band).
- Added: a vertical one-pole on the tone line (the line above is its state). It removed horizontal shading
  streaks from line-to-line slope noise, at the cost of a little more vertical softness than the concept.
- Hachure weights use an approximation of the H2 threshold (h3 x 37042 >> 16).
- Line widths: every contour shoulder reaches 2g and the coast shoulder is 3/4 ink, the neatlines are at least
  two lines and the graticule has 1.45 px quarter-ink shoulders, all so no line is a single-row hard line; the
  graticule is a lighter slate than the concept's navy. The sea's relief shading is a/4 (the concept had 3/8).
- The picture's syncs leave 4 clocks after its pipeline (C_SLAT = C_LAT + 4) so the generated window lines up
  with the source's: no black strip at the left, nothing cut at the right.
- Hardware doubts: none flashed. The auto-range's load behaviour (camera-less first field, two snaps) and the
  camera's black-level removal are simulated only; on a noisy analog camera the field minimum follows the
  darkest cell, so heavy noise lifts the whole map slightly (the auto-range absorbs it).


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 84.18, SD Analog 80.74, HD HDMI 83.44, SD HDMI 88.51, HD Dual 84.73, SD Dual 85.14, HD Standalone 81.35, SD Standalone 86.53; HD HDMI HSYNC -0.41 ns.