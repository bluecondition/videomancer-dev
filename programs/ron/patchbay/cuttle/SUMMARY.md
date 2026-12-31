Cuttle - the camera on cuttlefish skin: three layers of pigment sacs opening over shimmering iridophores

v1.1.0, 2026-12-31: approved changes of the published-set review
- Seed 5 (TOML): on core 1.0.3 seed 1 misses HD Dual (73.93 MHz); seeds 2 / 4 / 5 pass, 5 is the best (slowest HD config 77.1).
- K2 Layers weighs the camera's share of each layer too (cuttle.py, the activation tables): GML = GM x (0.5 .. 1.5), the
  reverse for yellow, red unchanged, exactly 1 at the middle of the knob. At Camera 100 % (faces, 720p) K2 0 now differs from
  the old picture by 123 codes a pixel and K2 100 % by 87; before, K2 hardly did anything there. At Camera 0 % K2 is as before.
- The flashes at the top of P12 keep their full strength at any camera setting: E_KF is the constant 32 (it was KC >> 3,
  3 at Camera 100 %). Hunting changes by 45-52 codes: bright shimmering streaks where the sacs snap shut over the picture.
- S8 on Reef shows or hides the blue rings (E_GON from S8 and P12; it ignored S8 there).
- K4: a register under 4 counts as the label index only until the knob has first moved (s_k4_live), so the bottom of the
  knob is Cuttlefish and not Reef.
- The outermost picture columns are as light as their neighbours: the luma [1 2 1] took black from outside the line (p_col
  holds the last pixel, p_out loads the first pixel as its own left neighbour). The wide chroma filter still fades to neutral.
- Speed: Cuttle already moved in real time in every format (f_rate); nothing changed.
- 443 of 512 microcode words. Same picture otherwise: power-up and the other presets differ by 0.14-0.25 codes, all of it in the
  two outer columns. Latency still 64 (lat.sh PASS).
- HD Analog 7,126 cells, 26 RAM; seed 1 82.27 MHz, seed 2 79.70 MHz.

v0.1.0 built 2026-12-07, not flashed. Patchbay, concept round 6 (approved by Ron from the concept renders).

THE PATCH
- Three jittered-grid dot generators are the chromatophore layers: small yellow sacs over orange-red over big
  dark brown (pitches 16 / 22.5 / 34.5 px at 1080 lines at the default K3). Brown: columns of cells at x = k c
  (+-c/4 jitter), each column with its own row phase, so a sac reaches the two nearest columns and the two
  nearest rows in each (4 radial evaluators). Yellow / red: columns 0.84 c apart (+-c'/8 jitter), rows 1.35 c
  apart, so a sac reaches the two nearest columns and the nearest row in each (2 evaluators each).
- One load pipeline is shared by the three layers (a 4-phase round robin, one cell per request); each sac's
  radius is captured one row ahead at its own centre from the activation there, held in a per-layer cell store
  and installed at a fixed delay. Each evaluator steps d^2 with one adder and grades it: dense core, thin body,
  rim pile-up (S10 Keyed: a flat disc).
- Activation (the body pattern) per layer = activation tables (block RAM, written by the engine) indexed by
  the body mottle (one value noise, folded per layer), the passing-cloud VCO (travelling bands along K1's
  direction, or rings spiralling out of a point, S7), the flash wave (above 55 % Display) and the camera code.
- Camera: input luma -> two horizontal one-poles (a light blur and a wide one) -> aperture corrector
  L = 2 light - wide -> a 32-level code -> the camera activation table (dark opens the brown sacs, mid the red,
  light the yellow), mixed with the body pattern as act (1 - 0.9 k) + k cact (0.45 + 0.55 P). It also thickens
  the iridophore film a little over the subject. A presence detector (>= 4096 px with luma >= 128 per field)
  lets the camera in; K6 glides 1/8 a field toward its value while a picture is present.
- Skin under the pigment: thin-film iridophores (film thickness = the skin's rest + drift + a tilted travelling
  sine + the noise + the camera; colour from a film table) in patches of the noise, blazed by the flashes; the
  leucophore grid (17-px jittered spots of 2-4.8 px with a 4-px halo that brightens the skin round each, absent
  where the noise is lowest; S8) or, on Reef, blue rings with a dark rim on a 132-px grid.
- Colour is a dye in the log domain: base density (cream / film / leucophore) + the three pigment densities
  (one ROM per layer by skin), Reflected = base + 2 x pigment (through each sac twice), Backlit = a tint + 1 x
  pigment + a quarter of the base (S9); one exp table per channel -> RGB -> YUV (luma 13/16, white ~776).
- Output conditioning (the shell's): chroma [1 2 2 2 2 2 2 2 1] / 16, luma [1 2 1] / 4, blanking gate.

WHAT IT DRAWS
A cuttlefish's skin seen close up: a pale cream skin covered in sacs of pigment, small yellow ones over
orange-red over big dark brown, each a ring with a dark core. Dark brown clouds sweep across in slow bands
(the sacs open as a band passes and close behind it), the body mottle drifts underneath, and blue-green-gold
iridophore patches shimmer between the sacs with white leucophore specks. With a camera, the picture opens the
sacs: dark parts of the subject open the brown sacs, mid tones the red, highlights the yellow, so a face or a
bear is drawn in pigment over the moving skin. P12 runs from a relaxed pale skin with rainbow patches (0 %)
through a resting display (55 %) to every sac open, clouds racing and flashes snapping the sacs shut (100 %).

CONTROLS
Control        Module                         What it does
K1 Clouds      wave direction                 Cloud and flash direction through about 125 degrees; on Rings, the centre they spiral out from.
K2 Layers      layer balance                  Yellow-and-red skin with brown held small (0) to a dark skin, brown wide open (100).
K3 Cell Size   grid pitch                     All three pitches together, exponential, by screen height; fine skin to big sacs.
K4 Skin        skin / pigment set             Cuttlefish, Octopus, Squid, Reef (stepped, end exceptions, label-index default).
K5 Wave        cloud VCO speed                Bipolar cloud speed and direction; the centre deadband still drifts slowly.
K6 Camera      camera mixer                   How far the picture opens the sacs; 0 % = the bare skin. Default 100 %.
S7 Clouds      VCO shape                      Bands / Rings (rings spiralling out of a point).
S8 Leucophores spot grid                      On / Off: the white spots (and the brightened skin round them); on Reef the blue rings.
S9 Light       dye law                        Reflected (through each sac twice) / Backlit (once, glassy).
S10 Edge       sac keyer                      Soft (graded sacs) / Keyed (flat hard-edged discs).
S11 Source     source select                  Video / Osc (the flash VCO's travelling bands open the sacs).
P12 Display    display level                  Relaxed (0 %) .. resting display (55 %, default) .. every sac open, flashes (100 %).

VIDEO
Same picture at SD, 720p and 1080p: every pitch, radius, cloud wavelength and the noise scale come from virtual
1080-line coordinates (the timing ID); SD draws the 4:3 window of the same skin. Interlaced classes step their
rows per field line. Processing program: the camera is used in every mode (S11 Osc replaces it).
processing_delay_clks 64.

ENGINE
Per-field microcoded engine (24-bit instructions in block RAM, register file in block RAM, one adder shared by
the ALU and a serial multiplier), started at every zone start with its own watchdog: knob holds, the camera
glide, the motion phases (real time from the field rate), the wave VCO steps, the ring centre, the iridophore
gain, the spot grid constants, and, round robin one layer per field, that layer's geometry, its radius table
and its activation tables. 430 microcode words; default run 9,795 clocks on NTSC (9,219 on 1080p), worst case
10,521 over a knob sweep (real NTSC vblank about 14.5k).

STATUS
- Build (stock LZX flow, .kinetic_work/tools/build_queue.sh patchbay cuttle, router1, no [firmware] seed; final
  build 2026-12-07 21:49-22:04, after the camera glide fix below): 8/8 Completed, no "HD timing not met",
  out/rev_b/ron/patchbay/cuttle.vmprog (656,698 bytes); all 8 bins iceunpack OK.
  Config          Fmax        LC          EBR   seed
  HD Analog       77.54 MHz   7109        26    1
  SD Analog       83.18 MHz   7254        27    1
  HD HDMI         79.83 MHz   7116        26    1
  SD HDMI         78.56 MHz   7158        29    1
  HD Dual         78.30 MHz   7239        27    1
  SD Dual         82.18 MHz   7338        30    1
  HD Standalone   81.63 MHz   7146        26    1
  SD Standalone   75.77 MHz   7291        29    2 (seed 1 killed at 300 s, the core's sync_out_gen hang; the
                                                stock fallback)
  The log prints no seed lines: SD Standalone's "Completed in 371 s" is the 300-s kill plus the second attempt.
  Rebuild: ./build_set.sh patchbay cuttle (or .kinetic_work/tools/build_queue.sh patchbay cuttle).
- Timing history: the first build missed HD HDMI / HD Dual (67.45 / 68.39 MHz) on the engine's execute stage; its
  adder controls, accumulator select and OUT strobes are now decoded a stage early (verified identical by a GHDL
  testbench comparing every engine write). A later build missed HD Analog (70.62 MHz) on the per-line row step
  (three chained adds into a clock enable, routed across the die): the step is now worked out ahead in registers,
  behaviour unchanged (GHDL frame bit-exact with the model before and after). Final HD margins 3.3-7.4 MHz.
- Synthesis of the final logic (HD Analog, stock make target): 26 SB_RAM40_4K, 0 emulate_transparency, dupin {}
  (no CARRY I0==I1, no duplicate-input LUTs from the program); the glide fix changed only the microcode ROM's
  contents. scan.py: 0 files, 0 sites.
- Budget: HD Analog 7,109 LC (over the 7,000 aim, under the 7,250 hard limit), 26 EBR (SD Dual places at 30).
- Engine: 430 microcode words; 9,795 clocks per field on NTSC (9,219 on 1080p), worst 10,521 over a knob sweep,
  inside the real NTSC vblank (~14.5k from the zone start). The sim's 8-line vblank is shorter: at rasters under
  1280 px the engine runs into the first lines of the next field in sim only (the model reproduces it, but for
  5 pixels of row 0 on Reef).
- First synthesis of the engine core (shell + 3 layers x 4 evaluators + per-layer load pipelines, stand-in
  compose): LUT 4,539, CARRY 2,131, FF 3,161, 12 EBR, ~8,220 packed LC: over budget, so the load pipeline became
  one shared round robin and yellow / red one cell per column (notes.md).
- EBR ledger (26): microcode 3, constants 1, wave table 1, register file 1, radius table 1, activation tables 3,
  cell stores 3, squares 2, spiral angle 1, pigment 3, base / film 2, exp 3, sync ring 1, chroma ring 1.
- Camera glide bug, found by the Osc and selfie renders and fixed before the final build: the microcode stored
  the signed step (K6 - KE) in the 16-bit register file and loaded it back zero-extended, so the camera strength
  ran away (about +8,000 a field) whenever its target was below it (K6 turned down, or the picture going away).
  The step now stays in the 17-bit accumulator: ROM contents only, the same instruction count and clocks, and
  the rebuild routed every config to the same Fmax and LC. A sweep of every multiply and register store over the
  knob extremes at all three pixel scales finds no other truncated operand and no other signed store (the three
  left are the wrapping cloud / flash phases and the ring centre, meant to wrap).
- Model vs RTL (imodel.py simulates every register clock by clock; mdiff2.py): 0 px on the default 720p frame,
  the 1080p frame, two 720p motion frames 6 fields apart, Reef at 1280 px, and the selfie (K6 100 %, with the
  RTL's one-field presence lag modelled). Osc: 246 px, all in the top-left 22 x 13 px (the first sac, set up on
  line 0 from the previous field's flash phase, which the model only approximates). Reef at 640 px differs on 5
  pixels of row 0: the engine running past the sim's 8-line vblank (sim only; 0 px at 1280 px).
- Rasters: 720p60 and 1080p29.97 at full size (two 100 % crops of the 1080p frame viewed: round sacs with rims and
  cores, picture from the first column to the last), NTSC at full size (the same skin as the 720p frame's 4:3
  window, round sacs on 4:3), 1080i59.94 at half size (both fields drawn alike: a mean 2-code difference between
  the woven fields against 22 between neighbouring lines, no comb). The hardware-hue preview of an interlaced sim
  (sim.sh's raw2hw.py) stacks the two fields instead of weaving them, so it looks squashed 2x; woven by hand here.
- Motion: two 720p frames 6 fields (0.1 s) apart differ on 60 % of the pixels (13.5 % by more than 32 codes):
  the clouds sweep and the sacs open and close behind them. K4 at 1023 selects Reef (the end exception).

CUT / DEVIATIONS
- Cut order taken, all of it: the radial folds and the rim lobes (round sacs, graded core / body / rim, no soft
  1.6-px rim), the sheen, the papillae relief (cut, not a cheaper lit noise) and the mantle shading, the 3 x 3
  window (brown 2 x 2 with +-c/4 x jitter; yellow and red one cell per column: columns 0.84 c apart, rows 1.35 c,
  +-c'/8 x jitter, no y jitter), the Reef rings' iridescent fill (flat blue). Nothing on the never-cut list.
- One value noise (NA, folded per layer) stands in for the concept's 48 / 70 / 150 / 230 / 120-px noises: the
  body mottles, the iridophore patches and the leucophore mask all come from it.
- S8 was nearly invisible in the first builds (the spots were masked to the cream skin, where white barely shows:
  3 % of the pixels changed at P12 0). The spots now cover all but the lowest quarter of the noise, so they sit
  over the iridophore patches too (as in the concept's P12 0 frame), and a halo of 4 px (at 1080 lines)
  brightens the skin round each: 33 % of the pixels change at the defaults, 28 % at P12 0 (7 % by more than 48
  codes). Still the quietest flip, clearest on the iridophore patches and at low Display.
- Sac size: the first builds drew every sac 1-1.6 px under the concept's radius law (the opening curve scaled by
  0.925 and a -0.5 px offset), so yellow and red covered half the area they do in the concept and the frame was
  much paler (mean luma 125 against the concept's 88 on 0-255). The curve is now the concept's a^0.8 and the
  radii match its R within 0.1 px at 720p and 1080p (ROM contents only: the same placement and Fmax). Coverage
  is now 51 / 51 / 54 % (yellow / red / brown) against the concept's 61 / 60 / 58 % (its soft 1.6-px rims count
  there), the pigment per covered pixel within 10 %, and the frame is still lighter (mean luma 106 against 88;
  35.6 % of the pixels darker than 70 against 47.6 %): the cut mantle shading, papillae and soft rims.
- Camera: two horizontal one-poles (light 1/4, wide 1/32) instead of the cell store + vertical pole; the
  aperture gain is 1.0 (concept 1.1), x 17 (-5.6 %), in units of 16; the camera is sampled where the sac is set
  up (one row ahead, offset from its centre). Presence = 4,096 or more pixels with luma >= 128 in a field
  (decided from the field before), and K6 glides 1/8 a field toward its value while a picture is present, toward
  0 while none is (the concept: the field's mean luma above ~3 %, glided).
- Osc = the flash VCO's travelling bands (1-D), not a separate oscillator pattern.
- The engine updates one layer's geometry, radius table and activation tables per field (round robin), so a
  knob change reaches all three layers within three fields (50 ms at 60 Hz).
- Integer details: one's-complement jitter, a 3-step angle normaliser and 10-bit ring coordinates for Rings, a
  new 12-bit cell hash (add-rotate + two S-box rounds), luma 13/16 folded into the RGB -> YUV conversion.


Build (stock LZX flow on core 1.0.3, seed 5, 8 of 8): MHz HD Analog 78.41, SD Analog 74.19, HD HDMI 77.08, SD HDMI 76.75, HD Dual 78.22, SD Dual 77.20, HD Standalone 83.96, SD Standalone 75.37; HD HDMI HSYNC +1.05 ns.