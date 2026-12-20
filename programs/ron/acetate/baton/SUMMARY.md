Baton v0.1.0 (Acetate, concept round 19) -- built 8/8 at seed 1, timing-closed; RTL = integer model bit for bit (720p default frame:
0 of 921,600 pixels differ)

WHAT IT DRAWS
Harold Edgerton's strobe photograph of twirled batons. Three lanes a side (K3: 1 .. 5) throw batons from the right
hand across to the left one (Cascade; the mirror half is the other hand's throw coming back) or straight up and down
on each side (Columns). Each baton's middle flies on a parabola (g = 2400 px/s^2, the tallest throw 880 px high at
the default, the lanes below it 1 - 0.66 f as high) and it turns at one steady rate for every baton, alternate throws
of a lane the other way. A strobe on its own clock (8 flashes a second at the default) catches it: the present
baton (a bold rod, a big bead at one end, a small bead at the other) and its last K flashes (thin rods), with a
pane of coloured film from each drawn state to the next of the same throw, fading with age (no pane across a catch,
to a baton in the hand or between lanes). Where a baton turns fast against its travel the panes cross into bow
ties. Nothing is integrated: every pose is the closed form from the time into the lane's throw, so lanes, flashes
and panes always agree. Power-up is the page's hero state (the concept at t = 11.37 s + 1.5 s): three nested
arcs a side, pink over yellow over blue (Garden).

CONTROLS
| Control      | What it does                                                                                 | Default        |
|--------------|----------------------------------------------------------------------------------------------|----------------|
| K1 Height    | the tallest throw 300 .. 1000 px (its flight 1.0 .. 1.8 s); glided                           | 880 (902 px)   |
| K2 Strobe    | 5 .. 36 flashes a second (exponential): low = few widely spaced flashes and a long ribbon,   | 244 (8 / s)    |
|              | high = a fine, short ribbon                                                                  |                |
| K3 Count     | 1 .. 5 batons a side; the 32 drawn states a side are shared: 31 / 15 / 9 / 7 / 5 flashes     | 512 (3)        |
|              | each (SD 23 / 11 / 7 / 5 / 3)                                                                |                |
| K4 Colour    | six film sets Dusk / Garden / Ember / Ice / Neon / Prism (6 zones, ends included, label-index | Garden         |
|              | default decode); colour by lane                                                              |                |
| K5 Time      | slow motion 0.12 x (left) .. real speed in a 6 % centre .. 2.2 x (right); never stops        | 389 (0.83 x)   |
| K6 Camera    | how far the picture's light moves the hands apart or together (x (1 + 0.12 sw))             | 1023 (100 %)   |
| S7 Glide     | On eases K1 and P12 (1/16 of the gap a field, 1/8 at 24-30 Hz); Off = no easing              | On             |
| S8 Pattern   | Cascade (across the middle to the other hand) / Columns (up and down on its own side)        | Cascade        |
| S9 Blend     | Gel (films filter light on warm paper) / Light (coloured light on black, adding to white)     | Light          |
| S10 Edge     | Clean / Leaded (a dark keyline on every film edge: stained glass)                            | Clean          |
| S11 Source   | Video (the camera spreads the hands) / Osc (sw = K6 x sin(2 pi t / 20 s): the hands breathe) | Video          |
| P12 Spin     | 0 .. 3.2 turns in the tallest throw's flight, the same rate for every baton; 0 = flat smooth  | 409 (1.28 T)   |
|              | arches, 100 % = chains of rosettes; glided                                                   |                |

CAMERA
Bouquet's measure, unchanged: per field the share of the picture's light in the outer half (32 px x 16 line grid,
threshold tracking the median) gives AL = 1.5 rad x K6 x (share - 0.5), clipped to +-0.6 rad, eased 1/8 a field;
sw = AL / 0.4 rad (x 1.018) and every lane's hand distance is x (1 + 0.12 sw). Light in the outer half (sw > 0)
spreads the hands (and so every arc) wider, light in the middle draws them in: +-12 % at sw = +-1, up to +-18 % at the
clip (camera.png). Black input = sw 0 = the default picture.

ENGINE
- Vector engine (baton_ve.vhd = Soliton's = Bouquet's less the Trails ring; microcode assembled and emulated bit for
  bit by baton.py): 331 code words, 56 scalars. Per field (fs, in the picture time): glides of K1 / P12, Tmax (33-entry
  table over the glided K1, interpolated), the strobe period (33 entries over K2), the K5 rate, the step (field period
  x rate), the strobe clock ts (mod the period), K3's lanes and elements, the camera / Osc, the hands' scale. prep (in
  the picture time): the five lane clocks (v_i = +-(u_i + 1) in scalars: time into the throw, the sign its parity;
  past Tf + 0.12 s the next throw), spread to 32 elements, then every element's pose in closed form (its flash age,
  the previous throw when before this one began, s = u / Tf, the angle from a per-lane start angle, sin/cos, the
  ends), drawn flags, web gains, rod / bead densities and films. Geometry pass (vblank): Bouquet's Fan pass on 32
  elements (E := end A, B := end B; next element = E', B'), the web's density clamp(6000 / net area, 0.13, 0.5) x
  gain, the present's rod nib flagged. 8.5 .. 9.3 k clocks (Bouquet's Fan pass 12.1 k at SD).
- Line engine (baton.vhd): Soliton's (Bouquet's Fan slots and evaluator, 4-clock slots, deposit clamp at the right
  edge), seven slots a window: the big bead at E (new slot 0: P0 = P1 = word 0, film word 8, radius 10 px), the rod
  E-B (the present's nib twice the flash's from bit 15 of its half-width), the bead at B, four web edges. No centre
  web, no spine. 28-clock windows: HD 32 elements (896 clocks), SD 24 (672 of 858).
- Blend / set: the engine's Blend and set latch at its GEND and the pixels' Blend follows at the next zone, so every
  film of a field agrees (a switch shows two fields later).
- Output: Bouquet's [1 2 1] Y/U/V smoothing, luma 13/16, blanking gate, latency 20 in every mode, own avid.

RTL CHECKS (GHDL image tester on the final sources; the integer model imodel.py is the reference; rows 16 down)
- 720p60 decimation 1, black input, TOML defaults (rtl_default.png): 0 of 921,600 px differ (whole frame). The same
  5 fields later (motion): 0 px. S8 Columns: 0 px. S9 Gel + S10 Leaded: 0 px (row 0: 16 px of keyer ink the model
  lacks, from the tester's 8-line vblank: the row-0 pass runs into the first line).
- 1080p29.97 decimation 1 (hd_default.png; 100 % crops hd_crop_centre.png, hd_crop_outer.png): 0 px.
- NTSC decimation 1: field A = model field 4, field B = model field 5, 0 px each.
- Per-field engine (vetb, RTL VE against the emulator): 0 shape-table mismatches in 14 runs: S8 both ways, Osc at
  K6 100 % and 0, camera counts (light outer and centre), Gel / Light, sets 0/1/4/5, timings 0/3/4/8/13/14, K3
  0/300/512/800/1023, knob extremes both ways, S7 off. Geometry pass 8,451 .. 9,251 clocks; whole field ~26.4 k.
- Model by eye against all 13 page stills (look.py -> out/look.png): the same arcs, pleats, bow ties and rosettes;
  fewer flashes per baton (the 32-state budget) and the page's small Osc sway absent.

STATUS
- Stock LZX build (build_queue.sh -> ./build_set.sh acetate baton; router1, 8 configs), seed 1 on every config (no
  [firmware] seed; every config finished in 57-74 s, so no 300-s fallback), no restructure needed. Fmax = each
  config's last (post-route) "Max frequency" line, as the stock builder reports it:
    HD Analog 83.74 MHz   SD Analog 87.21   HD HDMI 80.80   SD HDMI 82.81
    HD Dual   75.67       SD Dual   79.63   HD Standalone 82.29   SD Standalone 79.28
  LC 6,667 HD Analog / 6,660 HD HDMI / 6,776 HD Dual / 6,610 HD Standalone (SD Dual 6,892, the most);
  EBR 24 on HD Analog (SD Dual 28). vmprog: out/rev_b/ron/acetate/baton.vmprog. iceunpack OK on all 8.
  Rebuild: ./build_set.sh acetate baton
- Fit probe before any image sim (pack-only, HD Analog): 6,667 LC, 24 EBR (gate 7,150 / 26); no restructure used.
  EBR: cell buffer 8, exp tables 2, keyer line 1, VE register file 3, microcode/scalars 4, CRAM 2, shape table 4.
- dupin 0 duplicate-input cells; emulate_transparency 0; scan.py 0 files, 0 sites; TOML pre-check OK (12 parameters,
  7 presets: Init, Rosettes, Flat Arches (Gel), Five Columns, Fine Strobe (Gel), Stained Glass (Gel + Leaded),
  Slow Motion).

CUT / DEVIATIONS
- Flashes per baton: K + 1 = floor(32 / nL) (the spec's plan): 9 flashes at the default 3 batons where the page draws
  13; K2's default (8 / s) keeps the page's ribbon length in time (1.13 s). 5 batons: 5 flashes (page 8).
- SD: 24 drawn states a side (the spec's first cut): 23 / 11 / 7 / 5 / 3 flashes.
- Power-up = the hero with no camera sway (the page's hero has Osc sway sw 0.45: hands 5 % wider).
- Lane clocks run on through K1 / K3 changes (the page recomputes phases from absolute time and jumps); a throw cut
  short by a lower K1 lands within a field or two.
- Film colours: 12 positions a set (nearest of f = 0, 1/2, 1 at 3 batons), not a continuous ramp.
- The last 2-px column at each edge shows no crossing film (the deposit clamp).
- Known (spec): at low strobe with 1 baton the oldest flashes fall outside the throw and are not drawn; Spin 100 %
  folds the panes into bow ties.
- NOT FIXED in v0.1.0 (found by Cadence after this build had started; left for the next revision, with Bouquet
  and Soliton, which carry the same line): the line
  engine's zone branch (baton.vhd p_seq, `if s_zone = '1' then`), inherited from Bouquet / Soliton, swallows row 0's
  avid rise, so row 0 shows the empty bank and row 1 shows row 0's films (only the top two rows; the rows below are
  right). The fix is one line: `if s_zone = '1' and s_avr = '0' then` (as in Cadence). The built vmprog and the
  source both carry the defect; the image sims did not show it (the default picture leaves the top rows black and the
  compares start at row 16).

SD / 720p
Same picture from virtual 1080-line coordinates (round beads round on 4:3). 720p is identical; SD shares 24 drawn
states a side instead of 32, so each baton keeps fewer flashes (23 / 11 / 7 / 5 / 3) and its ribbon is shorter in
time; the rods' nib rounds to one row at SD.

ON HARDWARE (what to watch)
- The top two rows (the unfixed zone-branch defect under Cut / deviations): with Height high the films reach the
  top, and row 0 then shows blank, row 1 row 0's films.
- HD Dual closed at 75.67 MHz (1.9 % margin, seed 1): the thinnest of the four HD configs.
- K6 is a spread of the hands, +-12 % (+-18 % at the clip): visible, not bold; on Osc the arcs breathe over 20 s.
- SD line pass: 24 windows x 28 + drain ends ~690 of NTSC's 858 clocks (PAL 864).
- Columns at 5 batons with high Spin: the panes of neighbouring lanes overlap densely in the middle columns.
- HD HDMI pin skew at the builder's seed 1 (one route, tools/hdmi_pin_skew.py): HSYNC -0.43 ns, data -3.01 .. -1.65;
  no seed was swept. A negative reading alone has not predicted lines on the stock core, but if thin coloured lines
  flash across the films on HD HDMI, a [firmware] seed is the first thing to try.
