PAPERCRAFT (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Palette has 8 named settings (Natural, Vivid, White Card, Kraft, Pastel, Neon, Mono, Blueprint) instead of numbers; it starts on Natural as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-17, not flashed. Concept round 14 (approved on the page; fit rating there: Tight).

What it does
  The picture folded out of paper. The screen is a sheet of flat triangles; the corners of the triangles are
  pulled onto the picture's own edges, each triangle takes the colour under its middle, and each is lit by the
  brightness across it, like a fold toward a lamp. Nothing of the original raster is shown.

Controls
  K1 Snap (how strongly corners are pulled onto edges; 0 = a regular lattice)
  K2 Fold (the light on the folds; 0 = flat colour)
  K3 Apart (a gap opens along every edge and the ground shows; widest gap 31 % of a face's width)
  K4 Speed (the corners drift, so the sheet breathes; 0 = still)
  K5 Palette 1-8 (natural, vivid, white card, kraft, pastel, neon, mono, blueprint)   K6 Video (camera strength)
  S7 Crease Off / On (a dark line along every edge; with Apart, one side of each gap is a face's side in shade)
  S8 Ground Black / White   S9 Lamp Left / Right (the fold light, and which side of a gap is in shade)
  S10 Draw Faces / Wire (Wire: the joins alone, in the faces' colours, on the ground)   S11 Video / Osc
  P12 Faces: the size of the faces, 64 px (0 %, default) to 160 px (100 %) at 1080p: about 30 to 12 across.

Engine (processing_delay_clks 24; the picture comes from a store, so only the syncs are delayed; own avid)
  Store: last field's picture as 80 x 45 cells (80 x 48 at SD), 6-bit luma a cell, 6-bit U and V per 2 x 2
  cells, from column sums. A stored value changes only when the new mean leaves its step by half a step.
  Mesh: a staggered lattice of corners, pitch = Faces, rows 0.875 pitch apart. A sequencer makes it a row at a
  time, two rows ahead of the scan. Each corner reads a 4 x 4 block of cells, takes the grid corner with the
  strongest diagonal difference (Roberts cross), and moves toward it by Snap x strength, at most 0.28 pitch
  each way (so no triangle can turn over). The move is eased a quarter a field against a memory of every
  corner's offset, and a triangle-wave wobble is added (Speed).
  Strips: two rows of corners make a strip of triangles in zigzag order. For a strip the sequencer writes every
  zigzag edge's slope (17-step serial divider) and start, every face's colour, and the lower row's outline as
  segments (end x, start height, slope). Four strips are kept. A face's colour: the cell under the middle of
  its corners, x camera strength, x the fold light 1 + clip(brightness across it) x Fold, then the palette
  (a floor and full or half range for the brightness; the palette's colour strength is in the gain).
  Lines: a line ahead of the scan, every edge of the two strips the line can be in is stepped (x += slope
  while the line crosses it) and the ones that increase are written as a list: x, face to the left, join
  width (the gap's width x 1 / 1.5 / 2 / 3 by how far the edge slants).
  Pixels: two list walkers (one a strip) and one outline stepper (the row of corners between the two strips,
  a running height above the line). Below the outline the pixel is the lower strip's. A join is the run of
  pixels right of an edge, and the lines across the outline (half above, half below). Crease alone draws it
  as the face at 5/8; with Apart it is the ground, and with Crease on one half of it is a face's side in
  shade: the side away from the lamp (the left face's colour is kept for it), and the upper face's lower
  side. Output Y = 64 + 12 x Y6 (white 820), C = 512 + 28 x C5; [1 2 1] on Y, U and V.

Fit (the story of the day)
  First synthesis: 8,302 LC against 7,680 (108 %), 23 block RAMs: did not place. One restructure, measured
  first with ablated copies (.combo12_work/abl: knob holds + camera gain out 7,792; joins out 7,320) and a
  cone count of the netlist by process (.combo12_work/cone.py):
    - joins were made inside the walkers (zones before and after each edge, width x slope by multipliers) and
      by two outline steppers with their own join heights. Now a join is a counter loaded at each crossing
      and two comparisons on the one outline's height: the second stepper, the zone logic and the multipliers
      are gone. Geometry differs a little: a gap lies to the right of its edge (not across it) and its width
      follows the slant in four steps.
    - camera strength was six multipliers on the store's means. It is now three products per face on the
      sequencer's shared multiplier, and Snap and Fold are scaled by it once a field.
    - knob holds only on the slider (its pitch moves the whole mesh); the other knobs are taken as they are.
    - the sequencer: both slopes from one pair of differences (registered a clock ahead: without that HD HDMI
      routed at 70 MHz), one cell-address sum for three store reads, edges that start above the picture
      stepped down a line a clock (no multiplies), the fold difference as one subtraction, simpler palette.
  Result 6,969 LC (90 %), all controls kept. The picture at the first synthesis and after match by eye;
  the final timing fix is pixel-identical to the version before it (0 of 921,600).

Sim (GHDL 720p dec 1, a Tears of Steel frame; .combo12_work/sim/papercraft_t*.png)
  t7 defaults; t6 / t13 Faces 50 % + Apart 59 % (raised tiles, shaded sides right and below, even gaps);
  t8 the same with Lamp Right; t5 Wire on a white ground; t9 Video 29 %; t10 Osc; t11 NTSC; t12 1080i dec 2.
  The mesh matches the hardware model .ideas_work/src/round14e.py (out/e_papercraft_a.png) by eye.
  In sims the first 2 lines (720p, smallest faces) or 8 lines (NTSC, Faces 29 %) are ground: the simulator's
  vertical blanking is 8 lines and the first two strips need about 12,000 clocks at the smallest faces. At
  720p with larger faces (fewer corners) the same sim is whole. Real blanking: 18,000 (NTSC) to 99,000 clocks.

Block RAM 23 (HD Analog): store luma 6 + chroma 3, column sums 2, corner ease 3, corner table 1, edges 2,
  edge heights 1, lists 2, face colours 1, outline 2.

Build (stock LZX, router1, builder seed 1, no [firmware] seed)
  HD Analog 91.49 MHz 6969 LC 23 | HD HDMI 83.98 6958 23 | HD Dual 83.76 7058 24 | HD Standalone 82.96 6873 23
  SD Analog 88.90 7119 24 | SD HDMI 83.26 6990 26 | SD Dual 78.36 7188 27 | SD Standalone 77.89 7005 26
  HD HDMI pin skew at seed 1 (one route, no sweep): HSYNC +0.30 ns, data -2.37 .. -0.88.
  dupin: no doubled inputs. emulate_transparency 0.

Where it differs from the concept page
  Smallest faces 64 px (the page's hero size), not 48. A staggered lattice, not a square one with a diagonal
  chosen per square. Corners travel at most 0.28 pitch. Snap targets are the store's cell corners. Crease
  with Apart draws a shaded side, not a rim. Two palettes more than the page (mono, blueprint); Draw
  Faces / Wire is new.

Open
  Not flashed. To watch on hardware: corners hopping between two snap targets on a noisy camera (the ease and
  the store's hold are the levers); colour in steps at low Video (faces are stored as Y6 U5 V5); at SD with the
  smallest faces the top lines, if the first strips are late (they show as ground).
  Other rasters: the mesh is laid out in store cells, 80 across on every format, so the same picture. At SD a
  cell is 9 px x 5 or 6 field lines, so faces are about a fifth narrower in proportion than at 16:9 HD; join
  widths are scaled per format and halved in field lines on interlaced formats.
