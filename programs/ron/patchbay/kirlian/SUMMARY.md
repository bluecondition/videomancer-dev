KIRLIAN (patchbay)
v0.1.0 built 2026-12-09, not flashed. The reduced ("basic but as advanced as fits") Kirlian Ron approved on 2026-12-08.

The patch
  camera (or Osc: three triangle-wave planes summed into frame-filling polygon rings, K6 crossfades Osc -> camera)
  -> KEY: 8-px cell means, two vertical poles (fine 1/4 line, wide 1/16), along-line ramp, auto-range per field;
     object = darker than mid-range (or the wide pole 1/8 darker: the size filter)
  -> COVERAGE MAP (2048 x 4, one sample per 32 x Cv cell, 16-px cells at SD)
  -> VBLANK CHAMFER (two-pass 3 x 3 distance transform into dm 2048 x 8; reach-scaled steps a, 1.41a)
  -> DISPLAY JOB: per pixel the distance u lerped between two map rows, plus the map gradient -> 8 orientation sectors
     (22.5 deg) and a field strength (straight outline / corner)
  -> STRIPE SET: q = x cos + y sin over the grain pitch (K3), crawl added (K5)
  -> EVALUATOR: per stripe hash -> reach, wander (K2), fork, tip spark; Lightning / Tufts profiles; fur at the root
  -> COLOURIZER: level x palette ROM (K4 x distance), white-hot root line from the key's threshold band, glow from u (S10)
  -> ARCS (P12 above ~65 %): horizontal zigzag bolts in the background rows, phased per epoch
  -> output conditioning ([1 2 1] luma, [1 2 2 2 2 2 2 2 1]/16 chroma, white ~770), blanking gate.

What it draws
  The subject goes black; violet streamers radiate perpendicular from its outline, forking and wandering, over a
  violet halo, with a white-hot line on the edge. Low Voltage = a glow hugging the outline, high = long streamers,
  at the top arcs jumping across the background. The corona breathes (~6.5 s LFO) and crackles (K5).

Controls
  K1 Reach      (evaluator)   streamer length (35 .. 265 % of the base reach; Lightning 200 .. 620)
  K2 Branching  (evaluator)   wander amplitude + fork share + fork spread: straight spikes -> crooked, forked bushes
  K3 Grain      (stripe set)  stripe pitch 24 .. 6 px (Lightning x 3): sparse thick streamers -> dense fine hair
  K4 Colour     (colourizer)  Kirlian (violet/white) / Plasma (magenta-orange) / Ice (cyan-white) / Rack (rainbow by distance)
  K5 Crackle    (evaluator)   bipolar; centre = still; away from centre the streamers re-deal faster and crawl
                              round the outline (left / right = crawl direction)
  K6 Camera     (source)      Osc -> camera crossfade into the key (default 100 %)
  S7 Polarity   (evaluator)   Positive streamers / Negative: round tufts beaded on the outline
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
  The halo has visible 4-bit steps (contour bands) in its outer falloff.
  No numpy proto / integer model for the reduced build (it went straight to RTL under the one-restructure budget),
  so there is no model-vs-RTL diff; the sheet and strip are RTL renders (720p, decimation 2).
  The strip uses copies whose time accumulators (LFO, epoch, crawl) start 30 fields apart (the tester writes only
  the last captured frame); a real motion pair (fields 2 vs 5) changes 26 % of pixels.
  SD (NTSC dec 1, fields woven by hand) shows the 4:3 centre of the 720p picture, no comb; 1080i dec 2 matches
  1080p, no comb (field-to-field 1.4 vs line-to-line 3.8-7.3).
  Camera: the bear keys cleanly (black silhouette, streamers off every outline). selfie.jpg's busy skull-collage
  background keys into many small bright islands, each with its own fan: busy pictures read as a lit mosaic.
  K5 shows mainly in motion (re-dealing speed / crawl); stills at its ends look alike.
