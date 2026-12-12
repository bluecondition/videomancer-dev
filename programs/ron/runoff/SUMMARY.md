RUNOFF (programs/ron root)
v0.1.0 built 2026-12-11, not flashed. Concept round 10 ("year 3000" effects), built from the round-10 page and the
spec .ideas_work/build/spec_runoff.txt (Scheidegger's river model, one stored line).

What it does
  Rain falls on the picture and runs down it. The screen is a grid of cells (2 x 2 units of a 1080-line screen);
  every scan line is the next row of cells, and each cell hands its water to whichever of the three cells below it
  is darkest. Trickles that meet join into streams and streams into rivers, drawn brighter and wider the more water
  they carry. Bright parts of the picture are solid ground: rain does not start there, and water that reaches them
  dries up or slides along their edges, so the subject is the dry shape the rain goes round. Water that reaches a
  side of the screen runs off it. Dashes of light travel down every stream (Flow). No frame memory: the whole
  network is rebuilt down the screen every field from the live picture.

Controls
  K1 Shelter  how solid the bright parts are: rain stopped and water lost on them (default 45 %; at 0 % rain falls
              everywhere and only the tones route it, so the subject's inner shapes show as river courses)
  K2 Wander   the cost noise: straight rain bending only at the picture's tones .. meandering, braided streams
              (6 .. 63 half-codes, doubling every 29 %; default 56 % = 23)
  K3 Rivers   how much water a stream needs to be drawn: a dense full-screen mesh .. only the main rivers (default 45 %)
  K4 Width    thin threads .. the bigger rivers drawn up to 7 cells wide (default 44 %)
  K5 Flow     drops: still at 0, dash depth full from 12.5 %, then faster; default 9 % = one dash period about
              every 2.2 s (real time on every field rate)
  K6 Camera   camera strength (default 100 %; 0 % = the black-input picture, a full-frame river network)
  S7  Ink     Glow / Ink (dark streams on a pale paper, Y 700)
  S8  Rule    Shelter / Seek (Seek: water runs to the bright side)
  S9  Colour  White / Water (cool blue 0.55, 0.85, 1.0; the biggest rivers whiten)
  S10 Rain    Even / Shaded (the rain a cell gets falls with its level: full on black, 1/16 from 47 % grey)
  S11 Source  Video / Osc (quartz's diagonal bands, luma only)
  P12 Rain    headline: how much rain falls, 1/16 .. 5.5 units a cell, doubling every 17 % (default 60 % = 1 unit).
              0 %: a few long threads; 100 %: a dense sheet of streams with the subject as a dry island.

Engine (one latency in every mode: processing_delay_clks 24; "cN" = the register holding source pixel k N clocks
after data_in; the generated avid is at c4)
  c1-c2     input latch, vertical blanking = no avid for 1024 clocks, the source's line width, Osc
  c3-c5     luma above black, x Camera (9-bit gain in two halves)
  c6-c10    box tree: pairs, fours, eights, sixteens; 8-back taps from a block-RAM ring (r_bx). At HD the fine level
            is the 16-pixel box and the coarse level the 32-pixel box; at SD 8 and 16 (Q.4)
  c24       the camera's cell DDA (hs = 2 / 3 / 4 half-units a pixel at 1080 / 720 / SD)
  c24-c28   per cell, both levels slewed down the screen through r_s (1024 x 32): fine 1/8, coarse 1/32 a line at
            1080p (x 1.5 at 720p, x 2 at 1080i and SD progressive, x 4 at 480i / 576i, so the same screen height)
  c29       r_c (1024 x 16): E = the coarse level's step from the cell to the left (half codes, +-127), L8 = fine level
  engine    at each generated-avid fall, a row DDA (1080p 0.5, 720p 0.75, 1080i / SD progressive 1, 480i / 576i 2
            rows a line) starts a pass of one cell a clock (nc + 3 clocks):
    P0-P6     r_w (1024 x 16, the last row's water; 16 everywhere on a field's first row) and r_c read; the rain /
              loss table r_t by L8; Seek negates E
    hash      Weyl sequence (column x 0xBFCB + row x 0x6EC1), three xor-shift / multiply-add rounds, x Wander (8 x 8)
    step      S1 window; S2 costs A = -e(j) + nz(j-1) - nz(j), B = e(j+1) + nz(j+1) - nz(j) (off the screen's sides
              counts as -2: water runs off them) and the loss F x sk (16 x 7, two halves); S3 left if A < -1 and
              A <= B, right if B < -1; S4 kept water F - F/128 - loss; S5-S6 the cell below sums its rain and what is
              handed to it, saturating at 65535. Two steps in a row (A then B, 8 clocks apart through the r_ab ring);
              with one step a line, A passes the water through unchanged
    write     r_w, and the water's eighth-octaves (leading one x 8 + 3 bits) to the display line r_d (1024 x 8)
  c8-c10    display: a 7-cell window of r_d (pre-loaded with cells 0 .. 3, then one read per new cell)
  c10-c14   per cell a 20-step smoothstep ramp from the Rivers level; neighbours 1 / 2 / 3 cells away count if their
            water is Width's 1st / 2nd / 3rd level above it; the brightest wins
  c15-c19   x the drops' dash factor of the line (96-entry ROM over the virtual row, phase per field), luma x 2.75
            (white 764), Ink, Water colour (the U port carries Cr, the hardware's order)
  c20-c24   black / neutral outside the generated avid, [1 2 1]/4 on Y, U and V, gate
  Controls are read once a field in vertical blanking: P12 and K1-K6 each hold until the knob moves 4 counts and
  glide 1/8 of the way a field (exact settle; the first field loads them), then the control values one add a step,
  the drops' phase, and the rain table (256 levels x 12 steps on one shared 9 x 9 multiplier, which also makes each
  line's dash factor during the picture).

Block RAM (25 on the HD Analog line, every one no_rw_check, emulate_transparency 0)
  r_w 4, r_c 4, r_s 8, r_d 2, r_t 1, sync ring 1, drops ROM 1, box-tree ring 2, step A -> B ring 2.

Build
  v0.1.0 (2026-12-11), stock LZX build (./build_programs.sh ron runoff through the build queue), router1, no
  [firmware] seed. Routed Fmax (MHz) / LC / EBR:
    HD Analog      85.59  6,726  25      SD Analog      81.73  6,888  26
    HD HDMI        84.93  6,728  25      SD HDMI        80.85  6,754  28
    HD Dual        83.69  6,843  26      SD Dual        79.94  6,963  29
    HD Standalone  80.52  6,774  25      SD Standalone  80.38  6,913  28
  Seeds: seed 1 on seven configs. SD Standalone took 365 s against ~45 s for the others: seed 1 hit the
  Makefile's 300-s kill and the stock fallback routed it on seed 2 (the builder deletes the make log, so this is
  read from the time; it is the core's own Standalone self-add, u_core_top.sync_out_gen, see CLAUDE.md).
  All 8 bitstreams pass iceunpack. vmprog: out/rev_b/ron/runoff.vmprog.
  HD HDMI pin-skew reading at seed 1 (one route): HSYNC -0.46 ns, data -2.91 .. -1.29. No sweep.
  Fit probe before the program (engine core, standalone yosys): 2,085 LUT, 2,647 FF, 20 EBR, projected 5,404 LC.
  The first full standalone synthesis projected ~7,300 LC, so the box tree's delay chains and the step stage's
  carried values moved into two 256 x 32 block-RAM rings before the first build (6,698 LC on the HD Analog
  probe). The one allowed restructure after the first full build was not needed.

Verification
  RTL against the whole-number model (.runoff_work/model.py), test frame unless named, 0 differing pixels in Y, U
  and V in every run: 720p dec 1 defaults; 720p dec 1 black input; 720p dec 1 bear.png; 720p dec 4 defaults;
  720p dec 2 with S7 Ink, S9 Water, K1 10 %, K2 / K4 / P12 100 %; 720p dec 2 with S8 Seek, S10 Shaded, K3 0,
  K5 100 %, K6 40 %, P12 0; NTSC dec 1 (480i, both fields); 1080i5994 dec 2 (both fields); a motion pair at
  720p dec 2, captured after 3 and 8 fields (each matches the model at its own drops phase; between them 11.7 % of
  the pixels change by more than 8 codes as the dashes slide down, 0.4 % by more than 64).
  HD: 1080p2997 dec 1 at the defaults (hd_default.png), 0 differing pixels against the model (the 30-field rate
  class doubles the drops' step).
  Sims run 3 warmup fields: the first field after power-up uses the default width (1920), so a frame captured
  after 2 fields still has the 1080 width's cell count at 720p (the last columns differ from the model).
  The picture's first and last columns (0 and 1279 at 720p) are inside the generated avid window.
  Camera noise (model, +-6 codes of 10-bit Gaussian per field on the test frame, defaults): 2.6 % of the pixels
  change by more than 64 codes between two noisy fields, 4.6 % by more than 8 (sigma 3: 1.1 %); no growth down
  the screen.
  thincheck (.heirloom_work/rb_velvet/thincheck.py): 0 single-row runs >= 24 px at the defaults, P12 0 and P12 100 %,
  720p and 1080p.
  scan.py (GHDL integer - signed): 0 files, 0 sites. dupin on the synthesis netlist: 0 CARRY I0==I1, 0 LUT
  duplicate inputs from the program. yosys emulate_transparency: 0.

Differences from the concept page
  - The screen's sides drain (water runs off them) instead of acting as walls: walls collected a bright river down
    each edge of the screen.
  - Costs are the camera's coarse level (32-pixel box, slowly slewed), not 3 x a fine level: costs from the fine
    level re-routed streams with every few codes of camera noise (19 % of the pixels blinking field to field). The
    fine level still decides what is solid and where rain falls.
  - Rivers (K3) starts at a dense mesh, not every trickle: below about 3 units of water every wet cell lit and the
    screen went white. Width (K4) is a real widening (up to +-3 cells) and its top stops short of a white screen.
  - P12 100 % rains 5.5 units a cell: a sheet of streams with the mesh still visible, the subject a dry island.
  - The prototype's cells are fixed 2-pixel cells; here they are 2 x 2 virtual units (2 pixels at 1080, 1.33 at
    720p, 1 at SD).

Resolution
  Cells and rows are in 1080-line units, slews are scaled per line, and 480i / 576i take two rows a line, so the
  network has the same shape on every format. SD differs: cells are 1 pixel (720 across, 2.25 virtual units instead
  of 2) and a 480-line screen has 480 cell rows instead of 540, so streams are about 10 % coarser, and the boxes are
  8 and 16 pixels. The [1 2 1] and the window are in real pixels. On 1080i / 480i / 576i each field is a whole
  network (field_n is tied high), drawn from that field's lines.

Not yet known (needs hardware)
  - Steadiness under a real camera's noise (model: 2.6 % of pixels change by more than 64 codes between two fields
    with +-6 codes of noise; the coarse level's 32-pixel box and slow slew are the levers).
  - Whether the drops' dash bands, the crisp 1-cell streams or the Water colour bar on HD HDMI: the damier
    conditioning ([1 2 1] on Y, U, V; luma drawn toward black, white 764) is built in. Next lever: a wider chroma
    filter ([1 2 2 2 2 2 2 2 1]/16 on U and V, wrinkle).
  - The picture settles on the second field after power-up or a timing change (the first field uses a default
    width).
