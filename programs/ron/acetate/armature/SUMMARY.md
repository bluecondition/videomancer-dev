Armature v0.1.0 (Acetate, concept round 21) -- built 8/8 at seed 1, timing-closed; RTL = integer model bit for bit
(720p default frame: 0 of 921,600 pixels differ)

WHAT IT DRAWS
Physics sticks, eight ways, in coloured film. One table-driven machine runs 32 sprung pendulum links a side (the left
half the mirror image of the right), grouped into arms of 1 .. 8 links (K2); K6 picks the form, a row of 29 constants:
Curtain (arms hanging from a rail across the top, swinging into crossing fans), Fan (arms from one pivot at the
bottom, opening and bunching like a hand fan), Suns (two rings of arms round two suns, turning on a slow conveyor, the
wind running round them), Twist (a cranked spine across the middle, the twist gathering into starbursts; the spine
drawn as a grey band), Reeds (tall reeds rooted along the bottom, bending in gusts), Whirl (two pinwheels of spinning
arms), Toss (a juggler's conveyor: sticks carried on high arcs from the centre out to the edges, each re-thrown from
the centre when it lands) and
Plume (a pleated plume rising from one root, breathing in the wind). Each link is driven by a van der Pol pump (P12's
speed), damping, joint and shoulder springs, gravity (K1), a travelling wind and, with Couple or in Twist, the
neighbouring arms. Bouquet's Fan film path draws it: a web of film from each link to the same link of the next arm
(pale where they stand wide, rich where they fold), a thin rod on every link, a small bead at each elbow and a big
one at each tip. Power-up is Fan at the defaults, 1.5 s after a restart.

CONTROLS
| Control      | What it does                                                                                 | Default        |
|--------------|----------------------------------------------------------------------------------------------|----------------|
| K1 Gravity   | G = 7 x 0.16 .. 6.2 rad/s^2 (expo) x the form's own factor: low floats and swings wide, high  | 512 (1.0 x)    |
|              | hangs heavy and quick; also the conveyor's pace in Suns / Toss (glided)                       |                |
| K2 Elbows    | 1 .. 8 links an arm (labelled); a change restarts the form; arms = up to 32 / links           | "2"            |
| K3 Arms      | arms a side, 2 (Toss 6) .. as many as fit                                                     | 1023 (all)     |
| K4 Colour    | six film sets Dusk / Garden / Ember / Ice / Neon / Prism (label-index default, ends included) | Dusk           |
| K5 Speed     | simulated time 0.14 .. 2.6 x (expo), never stopped                                            | 409 (0.45 x)   |
| K6 Form      | Curtain / Fan / Suns / Twist / Reeds / Whirl / Toss / Plume (labelled); a change restarts     | Fan            |
| S7 Glide     | On eases K1 and P12 (1/16 of the gap a field, 1/8 at 24-30 Hz); Off = no easing              | On             |
| S8 Colour by | Place (along the arms and down each arm) / Angle (the link's swing, (1 - cos phi) / 2)       | Place          |
| S9 Blend     | Gel (films filter light on warm paper) / Light (coloured light on black, adding to white)     | Light          |
| S10 Edge     | Clean / Leaded (a dark keyline on every film edge: stained glass)                            | Clean          |
| S11 Couple   | Off / On: the arms pull on their neighbours (+26 to the coupling; Twist's spine always does)  | Off            |
| P12 Energy   | the pump's speed 0.22 .. 9.5 rad/s, the wind x 0.2 .. 2.7, Twist's crank 0 .. 5 turns         | 460 (45 %)     |

Presets: Init, Curtain, Suns (Gel, Prism), Twist (Ice), Reeds (Gel, Garden, 6 links), Whirl (Neon), Toss (Garden),
Plume: each form at the page's preset (r21_core.js PRESETS).

CAMERA
None (Ron: the camera option is not needed here). Nothing reads data_in's y / u / v; the source gives the timing
and the engine makes its own avid. program_type is processing, as in every sibling (the same firmware path as
Soliton). K6 is the Form selector.

ENGINE
- Vector engine (armature_ve.vhd = Soliton's, UMEM grown to 768 words: CODE ROM 512 x 32 + DATA RAM 256 x 32 with
  the forms table and the scalars; a stride latch set by OUT port 3 gives ADD the offset +S / -S, "the same link of
  the next arm"): 495 code words, 62 scalars, 125 table words. Per field: glides of K1 / P12, the form and S
  (restart on a change), the speed, the conveyor, the wind phase, Twist's crank; the setup folds every coefficient
  with f^2 h per lane; NSUB substeps (round(600 / field rate): 10 at 60 Hz .. 25 at 23.976) of symplectic Euler,
  angle in turns Q0.24, om in turns/s Q20 (clamped at 7); then the prep (links by running sums, shoulders from the
  form's line / arc / circle, head mirror or ring closing arm, colours, web gains) and the geometry pass in the vblank.
- Line engine (armature.vhd): Soliton's (Bouquet's Fan slots, 24-clock windows at every timing so SD keeps all 32
  lanes, lane 31 first, the deposit clamp at the right edge); the spine in the pin slot only when the engine sets it
  (Twist); the bead slot reads the rod weight's bit 31 for a joint's small bead; Apsis's first-line zone fix.
- Output: Bouquet's [1 2 1] Y/U/V smoothing, luma 13/16, blanking gate, latency 20 in every mode, own avid.

RTL CHECKS (GHDL image tester on the final sources; the integer model imodel.py is the reference)
- 720p60 decimation 1, black input, TOML defaults (rtl_default.png): 0 of 921,600 px differ. The same 7 fields
  later (motion): 0 px. Twist preset: 0 px. S9 Gel + S10 Leaded: 0 px. Plume preset: 0 px from row 3 down; rows 0-2
  (592 px, the plume's tips) are blank in the sim because the tester's 8-line vblank (10,752 clocks) ends before the
  11.4 k-clock geometry pass and the line engine waits for it. Sim only: real vblanks are 49.5 k (720p), 99 k
  (1080p), ~19 k (NTSC) clocks.
- 1080p29.97 decimation 1 (hd_default.png; 100 % crops hd_crop_centre.png, hd_crop_outer.png): 0 px.
- NTSC decimation 1: both fields = the model's fields 4 / 5, 0 px over the whole frame.
- Per-field engine (vetb, RTL VE against the emulator): 0 shape-table mismatches in 9 runs (29 fields): defaults,
  Twist restart + crank + spine, Toss seam, Suns Gel Prism Angle, Reeds 6 links + Couple, SD Plume Glide off,
  1080p30 Whirl 8 links, Curtain with K1 / K5 / P12 at max, NTSC Twist with everything at 0. Geometry pass
  10,474 .. 11,452 clocks (32 lanes at every timing); whole field 69.2 k clocks at 59.94 Hz, 108.7 k at 29.97.
- Model: forms.png (every form at its preset 22 s after a restart beside the page still: same mechanism, same
  stage); sweep.txt / sweep.png (8 forms x P12 0 / 1023, K1 0 / 1023, K2 1 .. 8, K3 0 / 1023, 20 s each): nothing
  blank, no lane ever at the om clamp, everything moving (slowest: Twist at P12 0, 2.4 px/s; Reeds at P12 0,
  3.6 px/s).

STATUS
- Stock LZX build (router1, 8 configs), seed 1 on every config (no [firmware] seed; every config finished in
  51-60 s, so no 300-s fallback), no restructure:
    HD Analog 77.97 MHz   SD Analog 82.64   HD HDMI 82.00   SD HDMI 79.99
    HD Dual   80.35       SD Dual   81.70   HD Standalone 78.48   SD Standalone 77.23
  LC 6,490 HD Analog / 6,490 HD HDMI / 6,619 HD Dual / 6,603 HD Standalone (SD Dual 6,746, the most);
  EBR 26 on HD Analog (SD Dual 30). vmprog: out/rev_b/ron/acetate/armature.vmprog. iceunpack OK on all 8.
  Rebuild: ./build_set.sh acetate armature
- Fit probe (pack-only, HD Analog): 6,490 LC, 26 EBR (gate 7,150 / 26). EBR: cell buffer 8, exp tables 2, keyer
  line 1, VE register file 3, UMEM 6 (CODE ROM 4 + DATA RAM 2), CRAM 2, shape table 4. Cut #1 (UMEM 768) taken.
- dupin 0 duplicate-input cells; emulate_transparency 0; scan.py 0 files, 0 sites; TOML pre-check OK
  (12 parameters, 8 presets).

CUT / DEVIATIONS
- All eight forms kept; the camera removed (spec).
- Couple's ring closure omitted in Suns / Whirl (the arms couple as an open chain).
- The restart pose puts every link at the form's opening angle (the model's 0.6 x on the inner links of free arms
  dropped: visible only in Curtain with 2+ links). Conveyor forms start at phase 0 (the model: 0.13).
- Web colour in the conveyor forms is the arm's place + 1/2 arm (the model: the arm's own t).
- Twist with many links wraps the coupling (5 turns over 3 arms: the webs tangle).
- Gravity is quantized at the Whirl / slowest corner; the sine ROM gives ~3 px tip steps on the longest rods.
- Angle colouring's centre web is film position 6 of 11.
- Toss seam: found while checking forms.png (the web from the oldest stick to the newest drew a big pane along the
  bottom: the seam test wrapped in Q24 turns); fixed in the microprogram (t' to Q18 first, +1 code word).
- program_type: first built as synthesis, then set to processing like every other program in the library and
  rebuilt the same day (TOML only: the same netlist, seed and bitstreams).

SD / 720p
Same picture from virtual 1080-line coordinates; 720p is identical. SD is the 4:3 centre crop of the 16:9 layout
(as Cadence): Curtain, Twist, Reeds and Toss reach past the crop, so their outermost arms are cut off at SD; Fan,
Suns, Whirl and Plume fit. SD draws all 32 lanes a side (24-clock windows: 32 x 24 + 4 = 772 of the 858-clock NTSC
line).

ON HARDWARE (what to watch)
- A K2 / K6 change restarts the form in the same field (reset, setup and prep run before the next geometry pass),
  so no frame mixes two forms; the zones have 8-count hysteresis. Watch for a one-field flash on a change anyway.
- Energy 0 is calm, not still: Twist hangs straight with no crank and drifts slowly, Reeds barely sway.
- SD line pass ends ~772 + drain of NTSC's 858 clocks; the Twist spine in the pin slot is last (Soliton saw it one
  row late only in the tester's 784-clock line).
- Toss at 7-8 links leaves few, short arms (6 % of the screen): small but moving.
- HD HDMI pin skew, seed 1 (one reading, no sweep): HSYNC +0.62 ns, data -2.59..-0.69. Thin coloured lines on
  HD HDMI would be the cue to try another [firmware] seed.
