Bouquet v0.1.0 (Acetate #2, concept round 6) -- built 8/8 at seed 1, timing-closed, NOT flashed; RTL = integer
model bit for bit (720p default frame: 0 of 921,600 pixels differ)

WHAT IT DRAWS
Thirty-two true double pendulums (RK4 at 600 steps a simulated second, in a per-field vector engine) hang from one
pivot 46 % down the centre line and are mirrored to 64. They are released together, each a hair apart, from
theta0 = 25 + 153 x P12 degrees: for a few seconds they swing as one folded fan of coloured film, then chaos frays
the fan into a symmetric bouquet of panes. Fan look: a web of film stretched between each pair of neighbouring
pendulums, pale where it is pulled wide and rich where it is folded (film density = weight / area), with thin
ribs (the rods) and small beads (the bobs) on top, on warm paper (Gel: the films filter the light) or on black
(Light: the films add toward white). Every 24 s of simulated time a 2-s gather eases every angle back to the start
pose and the fan is released again. Power-up is the model's state 15 s after a release at the defaults (the
concept's default frame, the full bloom); the cycle runs on from there.

CONTROLS
| Control     | What it does                                                                                | Default        |
|-------------|---------------------------------------------------------------------------------------------|----------------|
| K1 Spread   | how far apart neighbours start, exponential: a tight bundle that holds ~6 s .. an open fan  | 640 (= hero)   |
|             | that parts at once; turning it gathers the bouquet and re-releases 0.5 s after it settles    |                |
| K2 Arms     | rod ratio (l1 = 2 / (1 + r), l2 = 2 - l1): short upper arms with long whips .. long upper    | 512 (1:1)      |
|             | arms with short tips; live, the running swing keeps its angles                              |                |
| K3 Count    | 8 .. 32 pendulums a side, exponential (SD stops at 24): a few big panes .. fine pleats       | 1023 (32)      |
| K4 Colour   | film sets graded across the bundle: Dusk / Garden / Ember / Ice (4 zones, ends included,     | Dusk           |
|             | label-index default decode)                                                                 |                |
| K5 Time     | bipolar: real speed in the centre deadband, up to 2x right, slow motion left to 1/8 (never   | 512 (1x)       |
|             | stops); the 24-s cycle follows it                                                           |                |
| K6 Camera   | how far the picture's light tilts each half's gravity (0 = straight down = black input)     | 1023 (100 %)   |
| S7 Glide    | On eases Arms, Count and Energy (1/16 of the gap a field); Off = no easing                  | On             |
| S8 Look     | Fan (webs, ribs, beads) / Trails (rods and bobs, each bob trailing a tapered ribbon of its   | Fan            |
|             | last 0.6 s)                                                                                 |                |
| S9 Blend    | Gel (films filter light on warm paper) / Light (coloured light on black, adding to white)   | Gel            |
| S10 Edge    | Clean / Leaded (a dark keyline on every web, rib and bead: stained glass)                   | Clean          |
| S11 Source  | Video (the camera tilts) / Osc (a slow wave swings the tilt: the bouquet breathes)          | Video          |
| P12 Energy  | release height 25 .. 178 deg: two calm fans that never part .. a fall from nearly upside    | 665 (65 %,     |
|             | down that whirls over the top; moving it pumps energy into / out of the running swing       | 124 deg)       |

CAMERA
Felt, not seen (as approved): per field the program measures the share of the picture's light in the outer half
of the frame (32 px x 16 line grid, threshold tracking the median) and tilts each half's gravity outward or inward
by 1.5 rad x K6 x (share - 0.5), clipped to +-0.6 rad, eased 1/8 a field. Strength at K6 25 / 50 / 100 %:
selfie.jpg -1.6 / -3.2 / -6.3 deg (light in the middle: the halves close a little), bear.png +4.4 / +8.8 /
+17.6 deg (bright sides: the halves open; the concept's bear frame was 16 deg). Black input = 0 deg = the
default picture. Osc substitutes a +-0.4 rad (+-23 deg) sine with a 20-s period. See camera.png.

ENGINE
- Vector engine (bouquet_ve.vhd, microcode assembled and emulated bit for bit by bouquet.py): 16 x 32 x 24-bit
  register file, 18 x 18 serial multiplier, restoring divider, quarter-sine / reciprocal ROM, 393-word microcode.
  Per field: the cycle, the knobs' glides, K1's gather, the release, the energy pump, the camera tilt, then
  N RK4 steps (N from K5) and the geometry pass into the shape table (16 words a pendulum). HD Fan worst field
  15.3k clocks, SD Fan ~12.9k (NTSC vblank ~14.5k).
- Line engine (bouquet.vhd): one slot per pendulum per line on a fixed schedule; every web / rod / bead edge
  deposits its own crossing with a signed film weight (winding-number fill) into a 2-px cell buffer that holds only
  the right half (deposits left of centre are mirrored, the line's centre value starts the running sum); the
  pixel side reads the cells backward for the left half. Films: Gel multiplies transmittances (exp table),
  Light adds. Trails: a 32 x 8 ring of bob samples, 7 tapered segments.
- Output: [1 2 1] smoothing on Y, U and V plus luma scaled to 13/16 (the HD HDMI bar conditioning), blanking gate,
  latency 20 clocks in every mode, own avid with the hsync parity vote.

RTL CHECKS (GHDL image tester on the final sources; the integer model imodel.py is the reference)
- 720p60, decimation 1, black input, TOML defaults (rtl_default.png): 0 of 921,600 px differ from the model over
  the whole frame. The motion pair's second frame (6 fields later): 0 px. K4 = 1023 (Ice): 0 px.
  Source = Osc 30 fields in (a sim-only copy whose wave starts at its peak, a 23 deg tilt): 0 px.
- 1080p29.97, decimation 1 (hd_default.png; 100 % crops hd_crop_centre.png, hd_crop_outer.png): 0 of 2,073,600 px.
- NTSC (decimation 1) and 1080i59.94 (decimation 2): each field is the model's next field (the fields carry the
  whole picture at half height) except at the very end of the line pass: 44 px at NTSC (the pivot bead) and
  ~1,650 px at 1080i (the bead and one web triangle's edges). The tester's fake 64-clock hblank makes those lines
  784 and 1,024 clocks long, while the pass needs ~825 (SD) and ~1,080 (HD Fan) and draws the pin last; real
  lines are 858 (NTSC), 864 (PAL) and 1,650 .. 2,750 (HD). Sim only.
- The same limit makes 720p60 at decimation 2 useless here (a 704-clock line cuts the last third of every pass),
  so every 720p render above is decimation 1.
- Source = Video with selfie.jpg, 30 fields in: 0 px against the model with its camera fed the tester's own luma,
  so the camera path (grid samples, median-tracking threshold, outer-half flag) matches end to end; the tilt
  settles at about -6 deg. It also showed one start-up quirk, left as is: the field after load counts every bright
  sample as outer (the picture width is not measured yet), so that one field aims the tilt at +0.6 rad and the
  1/8 easing takes ~4 deg of it before it eases back: a small one-off nudge at load.

STATUS
- Stock LZX build (router1, 8 configs), seed 1 on every config (no [firmware] seed, no fallback seed):
    HD Analog 81.03 MHz   SD Analog 81.23   HD HDMI 84.28   SD HDMI 80.17
    HD Dual   81.91 (its ADV7611 input domain 85.70 in a seed-1 re-route)   SD Dual 81.14
    HD Standalone 79.85   SD Standalone 78.84
  LC 7,063 HD Analog / 7,071 HD HDMI / 7,177 HD Dual / 7,005 HD Standalone (SD Dual 7,271, the most);
  EBR 26 on HD Analog (SD Dual 30). vmprog: out/rev_b/ron/acetate/bouquet.vmprog.
  Rebuild: ./build_set.sh acetate bouquet
- Earlier tries (see notes.md "Timing closure"): seed 1 missed HD Analog (67 MHz, the divider's saturation test)
  and then HD Dual's core input domain (72.4 MHz); seeds 2 and 3 each missed HD Standalone (73.9 MHz). Ten
  restructures in all (Booth multipliers in the evaluator and the vector engine, registered decodes, one-hot
  sequencer states, the divider's saturation test moved into the divider): the final netlist closes all four HD
  configs at seed 1 with 5.6 .. 10 MHz to spare.
- dupin: 0 CARRY I0==I1 in the program (HD Standalone's 2 are the core's u_core_top.sync_out_gen);
  emulate_transparency 0; scan.py 0 files, 0 sites; TOML pre-check OK.
- Per-field engine (GHDL testbench against the emulator, 0 mismatches in 4 modes): HD Fan geometry pass 15.3k
  clocks (HD vblank ~99k); SD Fan 12.1k + the row-0 line pass ~0.8k = ~12.9k inside NTSC's ~14.5k vblank; the
  physics runs during the picture. The line pass (kicked at each source avid rise, for the next row) ends
  ~1,080 clocks after it in HD Fan, ~1,460 in HD Trails (720p lines are 1,650 clocks) and ~825 at SD (NTSC 858).

CUT / DEVIATIONS (from the spec's cut order and the build; nothing Ron approved is missing)
- Trails: the ribbon tapers but does not fade (cut 1); 7 segments over 0.6 s from 8 samples a bob (SD: 4
  segments); no elbow discs; the two rods share one nib width.
- Fan: no vignette; the paper is a darker warm grey than the concept's (luma scaled to 13/16 by the HD HDMI bar
  conditioning; Gel sky tint quantized to the exp table's steps, 1 / 2 / 5).
- Rendering: 2-px cells with no interpolation between them, 1/4-cell anti-aliasing at edges, a two-term colour
  matrix; deposits past the picture's half-width are dropped; the films are drawn from the shape table a field
  after the physics (one field of lag, invisible).
- SD: 24 pendulums a side (K3's top stops there) and the RK4 step count capped per field (480i 8, 576i 10, so
  coarser steps at real speed: the same kind of bloom, a different chaotic path).
- Camera: measured as the share of the light in the outer half (median-tracking threshold on a 32 px x 16 line
  grid); the spec's gain gave the bear 34 deg against the concept's 16, so it was halved (+17.6 deg now).
- S7 Glide only shows in motion (a turned knob eases in); its stills are identical.
- The power-up state is the integer model's own bloom 15 s after the release, not the float prototype's: same
  release, stage and density of panes, different chaotic instant (see the comparison in cmp_final.png).

ON HARDWARE (not flashed; what to watch)
- The first and last pixel of every row are a little darker than the paper (Y 575 against 746): the shell's [1 2 1]
  conditioning sees the black forced outside the generated avid (Fountain's shell does the same; kept as is).
- SD: the line pass ends ~825 of NTSC's 858 clocks (~30 to spare against analog line-length jitter) and the
  per-field engine ~12.9k of the ~14.5k-clock NTSC vblank.
- HD HDMI pin skew (HSYNC) is the orchestrator's screen; no seed was swept for it.
