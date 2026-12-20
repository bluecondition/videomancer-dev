Soliton v0.1.0 (Acetate, concept round 19) -- built 8/8 at seed 1, timing-closed; RTL = integer model bit for bit (720p default frame:
0 of 921,600 pixels differ)

WHAT IT DRAWS
A twisted chain: 32 rods a side (31 drawn plus the centre web's mirror lane) hang from one horizontal spine 48 %
down the screen, each turned by its own angle, the left half the odd mirror image of the right. The rods are coupled
through the spine's torsion (a sine-Gordon chain: gravity against stiffness, symplectic Euler at 600 steps a
simulated second, run in Bouquet's vector engine during the picture). Both ends are cranked by P12, so the twist
gathers into kinks: whole 360-degree turns packed into a few rods each, with calm pleated skirts between them.
A slow tide pushes every rod back and forth so the kinks slide along the spine, collide and bounce. Bouquet's Fan
film path draws it: between each pair of neighbouring rods a web of coloured film (tail j, tip j, tip j+1,
tail j+1), pale where the rods stand wide and rich where they fold (density = 9800 x 32/m / area, clamped
0.11 .. 0.55); a thin rib on every rod, a bead at each tip, and the spine as a grey band of film. The rod's sideways
reach is a x L x sin(theta), so a kink seen from the side reads as a tall loop of panes. Power-up is the hero:
the chain wound two turns, relaxed, then 1.5 s of running: two separate loops a side.

CONTROLS
| Control      | What it does                                                                                 | Default        |
|--------------|----------------------------------------------------------------------------------------------|----------------|
| K1 View      | a = 0.2 .. 0.9: how far round you stand; low = flat pleats, high = the kinks open into full   | 512            |
|              | loops (glided)                                                                               |                |
| K2 Grip      | gravity against the spine, g = 0.15 .. 30 (expo, c = 110): low spreads the twist evenly,      | 460            |
|              | high packs each kink into two or three rods (glided)                                         |                |
| K3 Count     | 8 .. 31 rods drawn a side, expo; the chain always has 32, drawn by interpolated sampling, so   | 1023 (31)      |
|              | the kinks keep their place when it turns                                                     |                |
| K4 Colour    | six film sets Dusk / Garden / Ember / Ice / Neon / Prism (6 zones, ends included, label-index | Ice            |
|              | default decode)                                                                              |                |
| K5 Tide      | the push that slides the kinks: one tide every 40 s .. 2.5 s (expo), never still             | 358            |
| K6 Camera    | how hard the picture's light pushes the kinks toward it (0 = no push = black input)          | 1023 (100 %)   |
| S7 Glide     | On eases K1, K2 and P12 (1/16 of the gap a field, 1/8 at 24-30 Hz); Off = no easing           | On             |
| S8 Colour by | Place (colour along the spine) / Twist (the rod's angle, 0.5 - 0.5 cos theta; a web takes   | Place          |
|              | its two rods' mean angle: each kink a rainbow)                                               |                |
| S9 Blend     | Gel (films filter light on warm paper) / Light (coloured light on black, adding to white)     | Light          |
| S10 Edge     | Clean / Leaded (a dark keyline on every film edge: stained glass) | Clean          |
| S11 Source   | Video (the camera pushes) / Osc (sw = K6 x sin(2 pi t / 20 s): the kinks sway)               | Video          |
| P12 Wind     | the crank at both ends: 0 .. 5 whole turns (followed at <= 1.6 turns/s, so kinks are fed in  | 409 (2.0 T)    |
|              | or taken out one at a time); 0 hangs straight, 100 % is nearly a helix                       |                |

CAMERA
Bouquet's measure, unchanged: per field the share of the picture's light in the outer half (32 px x 16 line grid,
threshold tracking the median) gives AL = 1.5 rad x K6 x (share - 0.5), clipped to +-0.6 rad, eased 1/8 a field;
sw = AL / 0.4 rad and every rod gets the torque -0.35 g sw. Light in the outer half (sw > 0) pushes the kinks
outward, light in the middle pulls them in. Model at 5 s (camera.png): sw -1 / 0 / +1 puts the two kinks at
5.1 / 19.3, 6.1 / 21.5 and 7.3 / 23.1 rods from the centre. Black input = sw 0 = the default picture.

ENGINE
- Vector engine (soliton_ve.vhd = Bouquet's, the Trails ring ports removed; microcode assembled and emulated bit
  for bit by soliton.py): 315 code words, 55 scalars. Per field: glides of K1/K2/P12, K1's reach, K2's g (33-entry
  table, interpolated), K5's tide (17 entries), camera / Osc, the crank (slew 1.6 turns/s), then NSUB substeps
  (round(600 / field rate): 10 at 60 Hz .. 25 at 23.976) of the chain: angle in turns Q0.24 with true neighbour
  differences, the spine term, gravity from the sine ROM, the push, centre odd image; then the gather (24 lane
  rotations, interpolated sample of 32 lanes at m points) and the geometry pass into the shape table.
- Line engine (soliton.vhd): Bouquet's Fan slots, word layout and evaluator kept; six 4-clock slots a rod (24-clock
  windows at every timing, so SD keeps 31 a side); the order is the centre web (lane 31), rods 0 .. m-1, then the
  spine in the pin's slot (a band on the rows within 1.6 px of y 520, deposited from x 0 past the right edge). New:
  a deposit at or past the last cell lands in it (a film running off the right edge closes there).
- Output: Bouquet's [1 2 1] Y/U/V smoothing, luma 13/16, blanking gate, latency 20 in every mode, own avid.

RTL CHECKS (GHDL image tester on the final sources; the integer model imodel.py is the reference)
- 720p60 decimation 1, black input, TOML defaults (rtl_default.png): 0 of 921,600 px differ. The same 5 fields
  later (motion): 0 px. S8 Twist: 0 px. S9 Gel + S10 Leaded: 0 px.
- 1080p29.97 decimation 1 (hd_default.png; 100 % crops hd_crop_centre.png, hd_crop_outer.png): 0 px.
- NTSC decimation 1: each field is the model's next field except rows 116-117 (1,436 px): the spine lands one row
  late. The tester's fake 64-clock hblank makes a 784-clock line and the spine slot drains ~830 clocks after the
  kick; with the spine one row late the model gives 0 px. Real NTSC lines are 858 clocks. Sim only.
- Per-field engine (vetb, RTL VE against the emulator): 0 shape-table mismatches over S8 both ways, Osc, camera
  counts, Gel/Light, sets 0/3/5, timings 0/9/14, knob extremes, S7 off. Geometry pass 9,884 clocks at every timing
  (Bouquet Fan 15.2k HD / 12.1k SD); whole field 47.5k clocks at 60 Hz, 69.1k at 23.976.
- Model physics: relaxed kinks 7.39 / 23.16 rods (concept 7.38 / 23.13); 60-s runs at Grip 10/45/90 % x Wind
  20/100 % keep their kinks and widths (Grip 90 % Wind 20 %: 1 .. 3, pairs stick, the known high-Grip limit);
  creep with tide and camera at zero: < 0.01 rod in 30 s.

STATUS
- Stock LZX build (router1, 8 configs), seed 1 on every config (no [firmware] seed; every config finished in
  52-74 s, so no 300-s fallback), no restructure needed:
    HD Analog 82.71 MHz   SD Analog 81.91   HD HDMI 84.47   SD HDMI 82.29
    HD Dual   78.49       SD Dual   83.44   HD Standalone 81.54   SD Standalone 78.88
  LC 6,643 HD Analog / 6,642 HD HDMI / 6,758 HD Dual / 6,603 HD Standalone (SD Dual 6,892, the most);
  EBR 24 on HD Analog (SD Dual 28). vmprog: out/rev_b/ron/acetate/soliton.vmprog. iceunpack OK on all 8.
  Rebuild: ./build_set.sh acetate soliton
- Fit probe before any image sim (pack-only, HD Analog): 6,643 LC, 24 EBR (gate 7,150 / 26). EBR: cell buffer 8,
  exp tables 2, keyer line 1, VE register file 3, microcode/scalars 4, CRAM 2, shape table 4 (Bouquet's Trails
  ring, 2, removed).
- dupin 0 duplicate-input cells in the program; emulate_transparency 0; scan.py 0 files, 0 sites; TOML pre-check
  OK (12 parameters, 7 presets: Init, Five Kinks, Soft Twist, Tight Knots, Stained Glass, Rainbow Tide, Few Rods).

CUT / DEVIATIONS
- Push sign flipped against the spec's "+0.35 g sw": in the concept's own model a positive torque moves the kinks
  toward the centre while sw > 0 means light in the outer half, so + would push them away from the light; - matches
  "the camera pushes the kinks toward the light".
- 31 rods a side at the top of K3 (lane 31 is the centre web's mirror rod; on the spec's cut list). SD keeps 31.
- The crank reaches 4.995 turns at 100 % (1.997 at the default). sw carries a x 1.0186 gain (one shared constant).
- Film colours: 12 positions a set (nearest), not a continuous ramp.
- The spine is a full-width band with no doubling at the centre; the last 2-px column at each edge shows no
  crossing film.
- The centre lap is taken mod 1 turn (fine while |theta1 - 3 theta0| < 1/2 turn: always, near the centre).
- Gel's paper is Bouquet's tint (a little darker than the page: the 13/16 luma conditioning).
- The power-up is the integer model's hero with no camera sway (the page's hero has a little Osc-like sway:
  ~0.2 rod).

SD / 720p
Same picture from virtual 1080-line coordinates. 720p is identical (the spine 2 rows thick); SD draws all 31 rods a
side, the spine 1 row thick.

ON HARDWARE (what to watch)
- SD line pass: 32 windows x 24 + drain ends ~830 of NTSC's 858 clocks (~28 to spare against analog line jitter;
  PAL 864). A late spine would show as the spine band one row low.
- K6 in the Osc position sways the kinks about one rod either way; on a camera the push follows where the light is.
  Watch that it is felt (Bouquet's measure, as approved there).
- Grip near 100 % with little Wind: kink-antikink pairs can stick between rods until the tide frees them (physical).
- Count 8 with five turns wound: neighbours more than half a turn apart, the webs tangle (as the demo does).
- HD HDMI pin skew at the builder's seed 1 (one route, tools/hdmi_pin_skew.py): HSYNC +0.67 ns, data -2.28 .. -0.57;
  no seed was swept.
