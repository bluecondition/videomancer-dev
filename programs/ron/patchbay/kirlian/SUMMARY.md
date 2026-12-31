KIRLIAN (patchbay)
v0.1.0 built 2026-12-09, not flashed. The reduced ("basic but as advanced as fits") Kirlian Ron approved on 2026-12-08.

v1.1.0, 2026-12-31 (approved changes of the published-set review)
- Arcs: whole bolts from outline to outline. The weak-field test (g_fg < 2) is gone from the colourizer (p_col, stage 18);
  2 .. 7 of 16 rows carry a bolt (b_sh, p_disp: grows with the voltage, dealt by the epoch); they start at P12
  64 % and are there all the time (before: a breathing voltage of 665; P12 breathes down to 86 %, so 65 % gave none).
  The bolt's line is three zigzags (64, 82 and ~20 px, the last pushed about by the second; r_z1..3, r_zs in p_fld)
  instead of two: jagged, no chevron pattern. Past u 192 (wide gaps) only its core is drawn and it ends at 230. The first
  try with up to 11 of 16 rows of the old two-zigzag line read as wallpaper on open floors.
- Halo: C_KP_GLW is 64 x 6 bits, 46 x an exponential (decay 24 entries), two fraction bits added against noise before they
  are dropped (stages 16 .. 18): no terraces. The voltage slides the table's index (c_go, 0 .. 15): it grows gradually, no
  double step at 25 %. Lightning and Negative start 16 entries down (half as bright). Halo Off: no glow,
  the root line bit for bit as before.
- Branching: two zigzags of the distance, phase drifting over the plate, bend the stripe coordinate itself (p_q, q_z1 /
  q_z2 / q_w / q_cb), x c_bd (0 .. 7 below the middle, 8 .. 22 above), so whole streamers bend; also in Lightning. The
  share that forks runs 0 .. 8/8 (c_fk; Lightning 4/8 .. 8/8), no step on the default. The old wander inside the stripe
  (clamped to 30) and the fork-spread cases are out.
- Negative: big round tufts: the x3 pitch table, tufts 19 (core) and 23 (halo) of 32 half-stripes wide, rounded at the
  end, about half a reach long, no forks or tip sparks (E2 .. E4). Preset Tufts keeps its values and shows them.
- Left line: in blanking the wide pole also gets the last cell it aims at (l_lw from pr_f): no black line at x = 5 .. 9.
  The mask that kept the root line off the first 16 px is out.
- Outer columns: the first and the last pixel are their own neighbours in the luma [1 2 1] (p_out).
- K4: a register under 4 no longer picks a colour by itself (the default is the first zone, so the load is right).
- Same speed: breathing, crackle, crawl and the Osc drift step by 4, 5, 8 or 10 eighths a field (60, 50, 30, 24 / 25
  fields; c_f8, c_lfs, sequencer states 8 .. 11, o_t). 1080p30 as before.
- Chip (HD Analog, LZX's current core): 7,094 cells, 17 block RAMs (HD Dual 7,224 / 18), 0 transparency cells; seed 1 90.2 MHz,
  seed 2 83.6 MHz; HD Dual 89.3 / 88.3 MHz.
  Latency 36, unchanged.
- Left out: nothing. For Ron's eye: the darker light areas (the discharge now leads, as in the approved pictures).

The patch
  camera (or Osc: three triangle-wave planes summed into frame-filling polygon rings, K6 crossfades Osc -> camera)
  -> KEY: 8-px cell means, two vertical poles (fine 1/4 line, wide 1/16), along-line ramp, auto-range per field;
     object = darker than mid-range (or the wide pole 1/8 darker: the size filter)
  -> COVERAGE MAP (2048 x 4, one sample per 32 x Cv cell, 16-px cells at SD)
  -> VBLANK CHAMFER (two-pass 3 x 3 distance transform into dm 2048 x 8; reach-scaled steps a, 1.41a)
  -> DISPLAY JOB: per pixel the distance u lerped between two map rows, plus the map gradient -> 8 orientation sectors
     (22.5 deg) and a field strength (straight outline / corner)
  -> STRIPE SET: q = x cos + y sin over the grain pitch (K3), crawl (K5) and the bend by the distance (K2) added
  -> EVALUATOR: per stripe hash -> reach, fork (K2), tip spark; Lightning / Tufts profiles; fur at the root
  -> COLOURIZER: level x palette ROM (K4 x distance), white-hot root line from the key's threshold band, glow from u (S10)
  -> ARCS (P12 above ~65 %): horizontal jagged bolts across the whole light gaps, phased per epoch
  -> output conditioning ([1 2 1] luma, [1 2 2 2 2 2 2 2 1]/16 chroma, white ~770), blanking gate.

What it draws
  The subject goes black; violet streamers radiate perpendicular from its outline, forking and wandering, over a
  violet halo, with a white-hot line on the edge. Low Voltage = a glow hugging the outline, high = long streamers,
  at the top arcs jumping across the background. The corona breathes (~6.5 s LFO) and crackles (K5).

Controls
  K1 Reach      (evaluator)   streamer length (35 .. 265 % of the base reach; Lightning 200 .. 620)
  K2 Branching  (stripe set)  bend of the stripes + fork share: straight bristles -> strongly bent, forked streamers
  K3 Grain      (stripe set)  stripe pitch 24 .. 6 px (Lightning x 3): sparse thick streamers -> dense fine hair
  K4 Colour     (colourizer)  Kirlian (violet/white) / Plasma (magenta-orange) / Ice (cyan-white) / Rack (rainbow by distance)
  K5 Crackle    (evaluator)   bipolar; centre = still; away from centre the streamers re-deal faster and crawl
                              round the outline (left / right = crawl direction)
  K6 Camera     (source)      Osc -> camera crossfade into the key (default 100 %)
  S7 Polarity   (evaluator)   Positive streamers / Negative: big round tufts beaded on the outline, half the glow
  S8 Discharge  (evaluator)   Corona / Lightning: half the stripes, 3x pitch, long bushy forked bolts, no fur
  S9 Object     (key)         Silhouette / Glass: the subject's interior tone contours light up as glowing lines
  S10 Halo      (colourizer)  On / Off (glow removed, streamers on black)
  S11 Source    (source)      Video / Osc
  P12 Voltage   (field ctrl)  glow hugging the outline -> long streamers -> arcs (headline)

Video
  Camera luma only (8-bit), keyed per 8-px cell; the subject is whatever is darker than the field's mid-range.
  Osc (S11, or K6 low) substitutes a frame-filling triangle-wave polygon field; a black input shows the Osc picture
  because black keys nothing (K6 crossfade).

Engine
  processing_delay_clks 36 (one latency in all modes). Per field (vblank): sequencer on one serial multiplier
  (voltage with the LFO, reach, cell step, widths, epoch/crawl, K2 params, arc strength) and the chamfer pass.
  Per line: pole RAM, coverage accumulation, two map rows per column job. Per pixel: key, distance lerp,
  orientation, stripe coordinate, 4-stage evaluator, 4-stage colouriser, conditioning.

Status
  router1 (stock LZX build_programs.sh via build_queue.sh), seed 1 on all 8 configs (no [firmware] seed).
  HD HDMI HSYNC skew on seed 1: hs-clk +0.30 ns (data -2.58..-0.88), bitstream identical to the build; no seed sweep needed.
  Fmax (post-route): HD Analog 83.44, SD Analog 83.93, HD HDMI 83.01, SD HDMI 83.01, HD Dual 77.81,
  SD Dual 82.29, HD Standalone 86.01, SD Standalone 83.74 MHz.
  LC: HD Analog 6985 / 7680 (91 %), HD Dual 7085, SD Dual 7221. EBR 17 (HD Analog) .. 21 (SD Dual).
  vmprog: out/rev_b/ron/patchbay/kirlian.vmprog. Rebuild: ./build_set.sh patchbay kirlian

Cut / deviations
  From the approved concept (phase 1 probe ~9,200-10,450 LC, gate failed): the coarse potential field (bending
  round corners, the dark gap) became a chamfer distance map with 8 fixed orientation sectors and one stripe set;
  the coin relief / rose Osc became a triangle-wave polygon Osc; the previous-field map (add-back 7) is not in.
  Add-backs 1-6 are all in (wander + forks, horizontal arcs, Glass, fur, Lightning, Tufts).
  No numpy proto / integer model for the reduced build (it went straight to RTL under the one-restructure budget),
  so there is no model-vs-RTL diff; the sheet and strip are RTL renders (720p, decimation 2).
  The strip uses copies whose time accumulators (LFO, epoch, crawl) start 30 fields apart (the tester writes only
  the last captured frame); a real motion pair (fields 2 vs 5) changes 26 % of pixels.
  SD (NTSC dec 1, fields woven by hand) shows the 4:3 centre of the 720p picture, no comb; 1080i dec 2 matches
  1080p, no comb (field-to-field 1.4 vs line-to-line 3.8-7.3).
  Camera: the bear keys cleanly (black silhouette, streamers off every outline). selfie.jpg's busy skull-collage
  background keys into many small bright islands, each with its own fan: busy pictures read as a lit mosaic.
  K5 shows mainly in motion (re-dealing speed / crawl); stills at its ends look alike.


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 91.28, SD Analog 88.81, HD HDMI 88.29, SD HDMI 85.31, HD Dual 86.79, SD Dual 82.69, HD Standalone 86.92, SD Standalone 87.37; HD HDMI HSYNC -1.54 ns.