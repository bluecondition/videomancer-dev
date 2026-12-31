# Tomogram: a moving plane cut through the Menger sponge family

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **P12 Depth deepens evenly** (`tomogram.vhd`, p_lvl state 1): a level of holes grows in over its whole step of 12 depth units instead of half of it: the clamp to 0 .. 6 takes (dd + 3) / 2
  instead of dd. Settled pictures at 720p, P12 0 to 1023 in steps of 64, difference from one to the next:
  before 0 26 66 34 0 0 17 63 16 0 11 38 0 0 0 0, now 24 25 33 31 33 16 0 60 0 15 12 11 27 0 0 0. The two rests that are left inside the travel come from the hole dither (four shades a level);
  the longest is 95 counts by the program's formulas (it was 166).
  At 0 % the second size of holes is a shade paler. The top of the slider still rests (from about 880 at 1080p, 790 at 720p): the next level is finer than the pixels allow. The slider's
  law in the microprogram is unchanged.
- **Same speed in every format** (1080p30 is the reference): `s_spd` = 4 / 5 / 8 / 10 eighths at 60 / 50 / 30 / 24-25 fields; the slice, tilt and sway phases have three more fraction bits (Q3) and step
  by `s_ipsl`, `s_spd` x 64 and `s_ipph`; the Osc drift `s_ot` counts eighths (14 bits). Times given for 60 Hz further down (23, 17 and 31 s) are now twice as long. At 480p
  the picture after 48 fields equals the published one after 24, bit for bit.
- Old against new at 1080p30, street: power-up and all eight presets d = 0 once the glide has settled (Snow Lines and Deep Zoom differ for
  about a second after they are chosen, while P12 travels); Osc d = 0.
- Size 6,334 cells, 26 RAM (HD Analog). Fmax HD Analog 91.6 MHz (seed 14, pinned), 88.9 (seed 1). Latency check PASS, 28.
- Build (stock LZX flow on core 1.0.3, seed 14, 8 of 8): MHz HD Analog 91.60, SD Analog 88.14, HD HDMI 95.11, SD HDMI 89.74, HD Dual 81.97, SD Dual 87.33, HD Standalone 90.88, SD Standalone 78.21; HD HDMI HSYNC -0.62 ns.

**v0.1.0 built 2026-11-26, not flashed.** Tenbit 2. A plane drifts and tilts through a three-dimensional fold
fractal (the Menger sponge and seven relatives) and the screen shows the cut, like a CT scan: a crystalline lattice
of stars, triangles, diamonds and squares, holes inside holes over five to six scales, every region toned by the
level at which the solid removed it. Presets are hand-written placeholders.

## The machine

The spec asked for a kaleidoscopic IFS (abs, three compare-swaps, scale, offset, z fix-up, eight unrolled
stages). On paper that was 350-450 LC a stage; the shell and the core leave about 3,300 LC for the whole look,
so the machine is the same family in its exact multiply-free digit form, the **digit sponge**:

- The Menger sponge with offset (1, 1, 1) is separable: a point is removed at level k exactly when at least two
  of its three coordinates have the middle base-3 digit at level k (the sort in the KIFS only finds the two
  smallest). In offset binary, h = coordinate mod 1 (an unsigned fraction), one level is `s = 3h` (h + 2h, one
  adder), the digit is the top bits of s and h' is the low bits. No abs, no sort, no multiplier, exact integer
  arithmetic; the periodic lattice of solids is the free mod-1 wrap. Scale 2 is `s = 2h` (free).
- Each level has a 4-bit rule: removed iff MASK[c], c = the number of "class" axes (base 3: the middle digit; base 2:
  the high digit). Every member of the family built from translated sub-cubes is one mask: Menger {2,3}, Cantor
  dust {1,2,3}, the girder sponge {0,2,3}, the Mosely snowflake {0,3}, Vicsek {0,1}, the Sierpinski tetrahedron
  (base 2, odd parity) {1,3}, an octahedral base-2 rule {0,3}, and mixed base-3 / base-2 lattices.
- The class boundary is moved by a signed cut eps (per pixel: K5 plus the camera), so holes grow, shrink and
  reconnect continuously without changing the sub-cell geometry.
- The diagonal cut through the cube centre reproduces the six-pointed hexagram cut (checked in the proto first).

Block by block:
- **Per field (vblank zone)**: a microcoded field engine (16-bit instructions, 32-bit accumulator, 64 x 32 register
  file and 512-word program in block RAM, one serial 32 x 18 shift-add multiplier, the sine and exp2 ROMs; ISA,
  assembler, program and emulator in `tomogram.py`; ~350 instructions, ~4,500 clocks, started from PC 0 at every
  zone start) computes: the camera field mean; the slice triangle LFO (23 s), the tilt sway (17 s) and the in-plane
  sway (+-6 deg, 31 s); sin / cos of the tilt and the sway (quarter-wave ROM, interpolated); the zoom 27^K4 x the
  mode's bias (exp2 ROM); the plane basis U, V and normal n; the per-pixel and per-line steps in virtual-1080
  units; the origin (the mode's anchor + slice / zoom along n - the screen centre's offset); the cut; the depth.
  A fabric level loop then builds the per-level alpha tables (Nyquist fade from the level's cell size in
  pixels: log2 accumulated per level; depth from P12 and zoom) and line alphas.
- **Per line**: three 30-bit line-start DDAs.
- **Per pixel**: three 30-bit DDAs (h = the top 18 bits); 8 levels, each one adder per axis (s = 2h + (base 3 ?
  h : 0)), a signed class distance u (9-11 bits + eps), a popcount and the level's mask; the state carried down
  the pipe is the first removal level r and the next removal level r2 inside the hole (the "ghost": the removed
  matter's own next level, a faint tint, so big holes are never flat). Then screen-space edges: r against its
  left / right / upper neighbours (the two lines above from two chained 2048 x 4 block-RAM r stores) gives the
  edge, its level
  (the coarser side) and its emboss side; a horizontal run since entering a hole from higher ground gives the
  relief's inner shadow. The hole alpha is drawn as one bit through a 2 x 2 ordered dither (the output filters
  cancel it exactly) into a 1024-word palette ROM.
- **Stored**: palette ROM (1024 x 32), program ROM, register file, sine and exp2 ROMs, the two r line stores, camera
  cells (12-bit vertical slew per 8-px cell), the chroma box ring, the vertical-mix line stores, the sync ring.

## What it draws

At the defaults: the cut through a lattice of Menger sponges at 87 % of the way to the body diagonal, zoomed 2x:
large blue triangular and diamond holes (level 1), green three-armed holes (level 2), maroon stars and tripods
(level 3), and a fine grey lace of level 4-5 triangles in the pale mineral matter between them; every hole carries
a faint ghost of its own next level, and every boundary a dark 4-px hairline. Three scales read at once and a 100 %
crop at 1080p still shows the fourth and fifth.

Motion at the defaults: the plane slides back and forth through the solid (a third of the slice travel, 23 s), so
holes open, split, merge and close everywhere at once; the tilt sways (17 s) and the cut turns +-6 degrees in its
own plane (31 s).

## Controls

| Control | What it does and its range |
|---|---|
| K1 Mode | the solid (one fold stage, eight control words, each with its own anchor and zoom bias): **Sponge** (Menger) / **Tetra** (Sierpinski tetrahedron, base 2) / **Octa** (octahedral base-2 rule) / **Cross** (girder sponge: the edges' middles only) / **Dust** (Cantor cubes) / **Snow** (Mosely snowflake) / **Vicsek** (centre + faces) / **Lattice** (Menger and tetrahedral levels alternating, scale 3 / 2). Eight equal zones with edge hysteresis, not at the two ends |
| K2 Slice | the plane's offset along its normal, 0 .. 1 cell (one full period of the lattice), scaled by 1 / zoom so the scan stays local when zoomed in; sweeping it runs the scan |
| K3 Tilt | the plane's orientation, 0 % axis-aligned (Sierpinski carpets) .. 100 % the body diagonal (triangles and hexagrams), continuous |
| K4 Zoom | 1x .. 27x, logarithmic, about the mode's anchor; deeper levels fade in at the Nyquist limit as they grow, and depth rises with zoom so the lace stays as fine |
| K5 Cut | the class threshold: 0 % holes shrink to small islands in solid matter .. 50 % the canonical solid .. 100 % holes swell, merge and the lace thins |
| K6 Camera | camera luma, AC-coupled, moves the cut per pixel at every level: darker than the picture's average opens the holes, brighter closes them; 0 % = exactly the black-input picture; default 100 % |
| S7 Render | **Solid** (flat tone by removal level, dark hairlines) / **Lines** (dark ground, only the edges of every level, luminous, coloured by level) |
| S8 Light | **Flat** / **Relief** (the slab carved: holes darker by depth level, an inner shadow inside the hole's upper-left walls, lit rims on the far side) |
| S9 Invert | **Solid** (the matter lit, holes coloured) / **Void** (the matter dark, the holes lit pastel: the removed matter becomes the object) |
| S10 Palette | **Mineral** (cool grey matter, one deep mineral colour per level) / **Thermal** (deep navy ground, levels through a hot ramp from cream to dark red) |
| S11 Source | **Video** / **Osc** (the shell's drifting triangle lattice into the same cut, at twice the camera's level) |
| P12 Depth | recursion depth: 0 % only levels 1 and 2 (bold triangles and diamonds on plain matter) .. 70 % the default .. 100 % every level down to the Nyquist limit, lace to the pixel; a hole of level k fades in over half a level (glided) |

## Video

- **Video (default)**: camera luma, (Y >> 2) - 16, averaged over 8-pixel cells, slewed down the screen (one pole a
  line, 1/32 at HD, 1/16 at 720p and progressive SD, 1/8 at interlaced SD; the state in a block RAM), slewed across
  by two one-pole filters (1/16 a pixel), times K6, minus the field's own average (the AC coupling), x 53/64 into
  the cut of every level. The subject is redrawn in hole size: with bear.png the bear's head and body read as one
  merged blue level-1 hole with its dark nose and mouth, on a ground where the light background has closed the
  smaller holes to matter; with selfie.jpg the bears read as hole-shapes. Edges stay the solid's own clean
  straight edges.
- **Osc**: the shell's drifting 640 x 540 virtual-px triangle lattice into the same cut at twice the camera's level:
  holes balloon and close in a slow drifting quilt.

## Engine

- Pixel path (C_LAT 24 = processing_delay_clks; the output register is stage 25): 2 the beam; 3-12 the eight levels
  (one adder per axis per level; class at the next stage; the state at the next); 13 alpha / ghost lookups, the r
  line stores; 14 neighbours; 15-17 the edge-level min tree, emboss side, shadow run; 18 palette address (2 x 2
  dither); 19 palette ROM; 20 black off the generated avid; 21-22 luma [1 2 1]/4 and chroma [1 2 2 2 2 2 2 2 1]/16
  (running sum with the per-line resync); 23 luma 13/16; 24 vertical [1 1]/2 with the line above; 25 blanking gate.
- Word widths: positions 30 bits (Q30 cells), the engine input 18 bits, losing one bit a level; class distances
  11 / 11 / 10 / 10 / 10 / 9 / 9 / 9 bits; the cut Q12; no multiplier in the pixel path. Per field: one serial
  32 x 18 multiplier (about 40 products a field).
- Block RAM (26): palette 8, the r line stores 4, program 2, register file 2, sine 1, exp2 1, camera cells 1,
  chroma box ring 2, vertical-mix stores 4, sync ring 1. Every written RAM carries `no_rw_check` (0 transparency
  emulations in the standalone yosys log of the 24-EBR revision; the second r store, added last, has the first's
  shape: the same addresses, a two-clock read / write offset, an initialised read register).
- Contracts: generated avid; one latency in every mode and switch state; virtual 1080-line coordinates (SD shows
  the centre 4:3); colours in the hardware convention (U = Cr, V = Cb); drawn luma <= ~777 after the 13/16 scale;
  the field engine starts at every zone start from PC 0 (straight-line program); the vblank zone is "no avid for
  1024 clocks"; field_n is not used.

## Resolution

- **Same picture at SD, 720p and 1080p** from virtual 1080-line coordinates (the timing ID's x / y steps): 720p is
  the 1080p picture at 2/3 scale; SD shows the centre 4:3 window (1440 virtual px wide) of the same picture, round
  things round, at its lower resolution.
- **The finest levels follow each mode's sampling**: the Nyquist fade is computed in real pixels of the mode's
  coarser axis (0 at 1080p, +0.6 octave at 720p, +1 at 1080i field rows and 576p, +1.2 at 480p, +1.9 at 576i,
  +2.2 at 480i field rows). At the defaults 720p and 1080i draw the same hole levels as 1080p (only the level-4
  hairlines fade to half); 480i draws level 4 at two thirds and drops level 5: the same structure, minus what the
  display cannot resolve. Zoomed in or at P12 100 % the difference grows by one level per octave of sampling.
- **Lines**: about 4 virtual px wide on vertical edges in every mode (4-5 px at 1080p, 3-4 at 720p, 2-3 at SD);
  2 rows on horizontal edges, i.e. 2 virtual lines at 1080p, 3 at 720p, 4 at 1080i and about 9 at 480i (field
  rows), so horizontal hairlines are bolder at interlaced SD. The relief's inner shadow is 24 virtual px wide
  everywhere. Interlace: both fields draw the same picture (field_n is not used), as on hardware.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router1 seed 36 (HSYNC +2.03 ns, data <= -0.94 ns, 84.51 MHz); the builder's router1 seed 1 (HSYNC +0.98 ns) was just outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh tomogram router1 36 hd_hdmi. Screen data: .heirloom_work/rb_tomogram/skew/.

- **v0.1.0 built 2026-11-26 03:01 with router1 (`NEXTPNR_ROUTER="--router router1"`), all six configs on seed 1, not
  flashed.** Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh tenbit tomogram` ->
  `out/rev_b/ron/tenbit/tomogram.vmprog` (473,931 bytes). dupin on the HD Analog netlist: 0 `CARRY I0==I1`, 0
  duplicate LUT inputs. iceunpack OK x6; the packed config carries the labels and the eight presets.

  | Config | Router / seed | Post-route Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | router1 / 1 | 83.56 | 6,616 |
  | SD Analog | router1 / 1 | 92.85 | 6,603 |
  | HD HDMI | router1 / 1 | 84.90 | 6,606 |
  | SD HDMI | router1 / 1 | 90.62 | 6,608 |
  | HD Dual | router1 / 1 | 84.15 | 6,611 |
  | SD Dual | router1 / 1 | 76.44 | 6,621 |

  6,603 - 6,621 / 7,680 LC (86 %), 26 / 32 EBR. No pin-skew screening (the orchestrator's step).
- **Checks** (working files in `.tenbit_work/rb_tomogram/`):
  - `check.sh` clean; `scan.py`: 0 files, 0 sites.
  - GHDL renders of the final sources against the integer model `imodel.py` (Y, U and V, rows 1 on, the tester's
    4-px capture offset): **bit-exact (0 differing pixels)** for the 720p default (`rtl_default.png`, field 3), the
    default at field 9 (`sims/mot.png`; 521,567 pixels changed against field 3: it moves exactly as the model
    does), each switch flipped alone (S7, S8, S9, S10), P12 1023, K1 1023 (Lattice: the end exception of the
    hysteresis works), two middle Modes inside their zones (Cross at 448, Snow at 704; the first tries at 384 / 640 sat on the zones'
    lower edges, where the hysteresis correctly kept Sponge, and match the Sponge model exactly). P12 0 was captured mid-glide (field 3: P12 at 47 % on its way down from 70 %) and
    is bit-exact with the model at that glide value. Both 480i fields (720 x 243 each) and both 1080i fields (1920 x
    540 each): 0 differing pixels. One 1080p frame (`hd_default.png`): 0 differing pixels; its 100 % crops
    (`hd_crops.png`) are clean, with five scales of structure.
  - Source Osc and selfie.jpg match the model's renders in structure, not bit for bit (the model's camera path is
    approximate: cell / slew start-up and the camera's pixel alignment).
  - The field engine's port values match the Python emulator exactly (a focused testbench, `tb/`); the program
    runs in about 4,700 clocks a field (fits the tester's fake NTSC vblank).
  - Thin-line check (`thin.py`, the set's definition): 720p 0 runs; 1080i field rows 1 run of 24 px (S8 Relief,
    one time sample).
  - `sheet.png`, `strip.png` (8 frames over 3.9 s), `camera.png`, `presets.png`: integer model at 720p.
- **Fit / timing history**: see `notes.md`. The first RTL (a hard-wired 33-slot sequencer, analytic per-axis
  edges) packed to 8,780 LC; the field engine and screen-space edges brought it to 6,472 - 6,621. The first
  router1 build made 48.9 MHz (a serial min chain in the edge logic, then the field engine's ALU); after the
  pipeline splits 83.6 - 92.9 MHz. A router1 hang on SD Analog was a self-add (`x + 2x` on a sign-extended camera
  term, found by dupin) and is fixed (sign-magnitude).
- **Watch on hardware**: crisp moving edges at HD HDMI (the conditioning is in: luma [1 2 1], chroma 9-tap, luma
  13/16, vertical mix); the camera cut follows the picture's field-average luma, so a scene cut shifts every hole
  at once.

## Cut / deviations

- **The engine is the digit form of the KIFS, not the generic fold stage.** The spec's stage (3 abs, 3
  compare-swaps, scale mux, offset subtract, z fix-up, plane folds) was not built: at its paper size eight stages
  alone would have overrun the room the shell leaves. The digit sponge gives the same Menger sponge exactly (the
  separable digit test), the same family by masks, and costs one adder per axis per level. What it does not
  draw: the plane-fold members (the true Sierpinski tetrahedron and octahedron flake pre-fractals). **Tetra** and
  **Octa** are the base-2 digit solids instead: their limits are the tetrahedron / an octahedral 6-of-8 dust,
  but the coarse levels are cubes, so the cuts are triangle and hexagon lattices rather than nested tetrahedra.
- **K5 Cut moves the class threshold, not the fold offset.** In the digit form the offset becomes the boundary of
  the middle third; moving it grows and shrinks the holes of every level continuously (the spec's "lace thickens,
  thins and reconnects") while the sub-cells stay canonical.
- **K6 drives the cut, not the depth.** The spec asked for luma -> recursion depth (+-3 levels). In the proto that
  read weak and blurry (the depth fades are soft and the deep levels sit near the Nyquist limit, so the subject
  became a smudge of fine lace); luma -> the cut (AC-coupled, every level) redraws the subject as hole size with
  the solid's own crisp edges and passes the bear test.
- **Edges are screen-space, not analytic.** The spec's per-level distance-to-wall compares (with coverage AA and
  a relief from the wall distance) were built first and cost too much (per-axis compares at eight levels plus the
  threshold tables). The edges now come from the removal level r against its neighbours (left / right 1-2 px, the
  two lines above from two block-RAM r stores): 3-5 px lines on vertical edges, 2 rows on horizontal ones, drawn
  on the finer side's pixels; the relief's inner shadow is a horizontal run from the upper-left wall (24 virtual
  px), not a true distance. Anti-aliasing is the output filters' (luma [1 2 1], chroma 9-tap, vertical [1 1]).
- **The hole alpha is one bit through a 2 x 2 ordered dither** (fades by level in quarters; the output filters
  average it away): the palette index needed the bit for S8.
- **Output conditioning slimmed** under the Tenbit relaxation of 2026-11-26: luma [1 2 1]/4 (was two 9-tap boxes),
  chroma one [1 2 2 2 2 2 2 2 1]/16 box with the per-line resync (was two), luma 13/16 and the vertical mix as
  the shell. Latency kept at 24.
- **No hash tones** (spec CUT ORDER item 2): the per-cell hash speckle looked noisy in the proto; the "ghost" next
  level inside every hole replaced it as the in-hole texture.
- **The vblank sequencer is a microcoded field engine** (allowed by the relaxation): the shell's slot sequencer
  with 33 hard-wired multiply slots cost ~4,600 LUT; the engine does the same arithmetic in ~350 instructions.
- **K2 Slice is scaled by 1 / zoom** so the scan stays local when zoomed in (at 27x an absolute slice would put
  the window inside a hole most of the travel). **Each Mode has its own anchor and zoom bias** so the sparse
  solids (Dust, Cross, Vicsek, Tetra, Snow) fill the frame at the default zoom.
- **Thin lines**: 0 one-row hard runs >= 24 px at 720p in every case checked (defaults, P12 0 / 100 %, all eight
  Modes, all 16 switch states, Modes at P12 100 %, two times each); at 1080i field rows 1 run (24 px) with S8
  Relief at one time.
