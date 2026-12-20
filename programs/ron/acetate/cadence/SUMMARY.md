Cadence v0.1.0 (Acetate, concept round 19) -- built 8/8 (seed 1; SD Standalone on the stock fallback seed 2),
timing-closed; RTL = integer model bit for bit (720p default frame 0 px below the sim's fake vblank, 1080p
default frame 0 of 2,073,600 px)

WHAT IT DRAWS
The pendulum wave. A row of 32 pendulums a side (mirrored about the centre line) hangs from a rail 14 virtual px
above the top of the picture, each a little shorter and quicker than the one beside it (V: the longest in the
middle; Arch: at the sides). Every angle is a closed-form function of two phases, nothing is integrated: the
swing's phase ph0 (period 2.4 s x the true pendulum's amplitude factor) and the crept step psi between
neighbours. Each pendulum follows the true pendulum's waveform (it lingers at the top of a wide swing). Between
each pendulum and the next is a pane of film, pale where neighbours hang open like a curtain, rich where they
cross and the film folds; thin rods and small beads on top. Light: coloured light on black, adding toward white;
Gel: films filter light on warm paper. Over ~110 s at the defaults the row passes through travelling waves,
interleaved fans, two crossing fans and back to one curtain. Power-up = the concept's hero frame (its state at
1.5 s): hanging tents where neighbours cross.

CONTROLS
| Control     | What it does                                                                                | Default        |
|-------------|---------------------------------------------------------------------------------------------|----------------|
| K1 Rail     | how far apart the pivots hang: 0 = all from one point in the middle (one fan) .. the rail    | 1023 (100 %)   |
|             | spans the screen; glided                                                                    |                |
| K2 Swing    | amplitude 8 .. 172 deg; wide swings slow down and linger at the top; glided                 | 174 (36 deg)   |
| K3 Count    | 8 .. 32 pendulums a side, exponential (SD shows the inner 24 a side)                         | 1023 (32)      |
| K4 Colour   | Dusk / Garden / Ember / Ice / Neon / Prism (6 zones, ends included, label-index decode)     | Dusk           |
| K5 Drift    | bipolar creep of the step between neighbours, +-1/400 .. +-1/12 turn/s; a 6 % dead centre    | 634 (62 %)     |
|             | holds the pattern while the row swings on                                                   |                |
| K6 Camera   | how far the light in the picture (or the Osc sway) leans the row, each half its own way     | 1023 (100 %)   |
| S7 Glide    | On eases Rail, Swing and Wave; Off = no easing                                              | On             |
| S8 Hang     | V (long pendulums in the middle) / Arch (long at the sides)                                 | V              |
| S9 Blend    | Gel (films filter light on warm paper) / Light (coloured light on black)                    | Light          |
| S10 Edge    | Clean / Leaded (a dark keyline on every pane, rod and bead)                                 | Clean          |
| S11 Source  | Video (the camera leans the row) / Osc (a 20-s sway of +-0.30 rad leans it)                 | Video          |
| P12 Wave    | phase step between neighbours, 0.5 x P12 + psi turns: 0 = each half one sheet .. travelling | 143 (14 %)     |
|             | waves, interleaved fans .. 100 % = every other pendulum opposite its neighbours (two fans    |                |
|             | crossing, the climax); glided                                                               |                |

CAMERA
Bouquet's measure: per field the share of the picture's light in the outer half (32 px x 16 line grid, threshold
tracking the median) sets a lean AL = 1.5 rad x K6 x (share - 0.5), clipped to +-0.6 rad, eased 1/8 a field;
every pendulum's angle gets 0.75 x AL (the left half mirrored, so the halves lean opposite ways). sw = +-1
(lean +-0.30 rad) at a share of 0.77 / 0.23; a fully one-sided light leans up to 0.45 rad. Black input = no lean.
Osc substitutes a 20-s sine with AL +-0.4 rad (+-0.30 rad lean), x K6. See camera.png (sw = -1 / 0 / +1).

ENGINE
- Vector engine (cadence_ve.vhd = Bouquet's VE without the Trails ring ports; microcode assembled and emulated
  bit for bit by cadence.py): 333 / 400 microcode words, 48 table words (Q, drift rate, count), 56 / 64 scalars.
  Per field: glides, drift, the camera lean, the wave's Fourier coefficients (C1, C3 via DIV, C5, C7 from the
  nome's root Q, a 32-entry table over K2) and period factor, then the geometry pass (pivots, bob angles via the
  sine table with a linear correction, lengths r^2 from one DIV a lane, pane densities, film weights) into the
  shape table, 16 words a pendulum. Geometry ends ~11.5k clocks after the field start at HD (32 lanes), ~9.0k at
  SD (24 lanes); the motion law for the next field (~17k clocks) runs during the picture.
- Line engine, film path, output: Bouquet's (Fan schedule, 8 slots a pendulum; slot 3 is now the centre pane's
  diagonal E -> B_m; the pin never draws). [1 2 1] smoothing on Y, U, V and luma 13/16 (bar conditioning),
  blanking gate, latency 20 in every mode, own avid with the hsync parity vote.

RTL CHECKS (GHDL image tester on the final sources; the integer model imodel.py is the reference)
- 720p60 dec 1, black input, TOML defaults (rtl_default.png): 0 px against model field 2 from row 3 down; rows
  0-2 are blank in the sim only (its fake 8-line vblank, 10.7k clocks, is shorter than the 11.5k geometry pass;
  real 720p vblank ~49k). Later field (warmup 9): 0 px (model field 9). S8 Arch: 0 px. S9 Gel + S10 Leaded:
  0 px from row 4 (row 3's keyline sees the sim's blank row above it).
- 1080p29.97 dec 1 (hd_default.png; 100 % crops sims/hd_crop_centre.png, sims/hd_crop_outer.png): 0 of
  2,073,600 px over the whole frame.
- NTSC dec 1 (the tester stacks two 240-line fields): top = model field 4, bottom = field 5, 0 px each from row 8
  (the rows above are the sim's short vblank).
- Vector engine testbench (vetb.py, GHDL against the emulator, 3 fields each): 720p V and Arch, SD Osc, NTSC Arch
  with every knob at an extreme and a Video camera, 1080p24 Video camera at K6 512: 0 shape-table mismatches.
- One fix found by the 1080p sim: the first line's avid rise fell inside the vblank zone's last clock, so the
  line engine skipped it (row 0 showed the empty bank, row 1 the zone pass's row 0). The zone branch now yields
  to that rise. Bouquet has the same one-line defect (its sims never ran the zone pass).

STATUS
- Stock LZX build (router1, 8 configs), no [firmware] seed:
    HD Analog 78.58 MHz   SD Analog 84.73   HD HDMI 81.91   SD HDMI 80.89
    HD Dual   83.98       SD Dual   79.62   HD Standalone 81.53
    SD Standalone 79.53 (seed 1 killed at 300 s: the core's sync_out_gen self-add; the stock fallback seed 2)
  LC 6,744 HD Analog / 6,749 HD HDMI / 6,845 HD Dual / 6,701 HD Standalone (SD Dual 6,969, the most);
  EBR 24 on HD Analog (SD Dual 28). vmprog: out/rev_b/ron/acetate/cadence.vmprog.
  Rebuild: ./build_set.sh acetate cadence
- Fit probe (full synthesis + pack-only, HD Analog): 6,735 LC / 24 EBR on the first probe; no restructure.
- dupin: 0 CARRY I0==I1, 0 duplicate-input LUTs (HD Analog netlist); emulate_transparency 0; scan.py 0 files,
  0 sites; TOML pre-check OK.

CUT / DEVIATIONS (nothing Ron approved is missing)
- SD: 24 a side drawn (the spec's first cut); spacing, lengths, colours and density follow the full count, so
  SD shows the centre 3/4 of the HD layout (the 4:3 crop) with the same geometry, not a squeezed row.
- Waveform: a 4-term Fourier series in the nome (max 0.30 deg off the true swing, 0.40 deg at 172 deg; period
  within 0.27 %), not a table of shapes.
- Drift at the default is 0.00452 turn/s against the concept's 0.00489 (a 32-entry table, no interpolation): the
  round of patterns takes ~110 s instead of ~100 s.
- K3 Count: Bouquet's table (K3 30 % = 11 a side; the concept's still had 12).
- Camera: a one-sided light can lean up to 0.45 rad (sw 1.5) with Bouquet's measure; sw = +-1 = 0.30 rad.
- Rendering: Bouquet's 2-px cells, the outermost 2 px of each row show the ground; Leaded keylines are thicker
  than the concept's; the Gel paper is flat (no vignette).
- The power-up frame carries the concept's Osc lean at 1.5 s (7.8 deg); with Source = Video and black input it
  eases away in the first ~0.3 s.

ON HARDWARE (what to watch)
- The top line of the picture (the fix above) and the SD crop at Rail 100 % (the outer 8 a side are off screen).
- SD: the line pass ends ~825 of NTSC's 858 clocks (Bouquet's schedule) and the geometry pass ~9.0k clocks after
  the field start, inside NTSC's ~14.5k-clock vblank.
- Wave 100 % with Rail 0: up to ~250 cells a frame fall outside the film sum's range (mostly small negatives on
  the centre line, shown as 0); every other setting stays clear.
- HD HDMI pin skew at the builder's seed 1 (one route, tools/hdmi_pin_skew.py): HSYNC +0.73 ns, data -2.91 .. -1.46;
  no seed was swept. The HD HDMI capture windows (camera colour) were not screened: Source = Video only measures
  luma, so a chroma flip would not show.
