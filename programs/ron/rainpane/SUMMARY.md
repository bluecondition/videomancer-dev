RAINPANE (programs/ron root)
v0.3.2 (2027-01-02): named settings.
  K5 Tint has 8 named settings (Neutral, Cold Blue, Sodium, Green, Rose, Violet, Teal, Night) instead of numbers; it starts on Neutral as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.3.1's, repacked (compared, identical).
v0.3.1 (2026-12-19): the stretch follows the drop's speed (Ron on v0.3.0: "the stretch looks appropriate but it
should be about 50% slower and maybe aligned with the speed shift").
v0.3.0 (2026-12-19): every drop surges, half of them stretch while they do; S9 Flow (Steady / Surging) replaces
Shape (the Hanging teardrop is gone); [firmware] seed 53. v0.2.1 2026-12-19 (seed 104 for HD HDMI colour), v0.2.0
2026-12-19, v0.1.0 built 2026-12-18. Concept round 17 ("another 5 concepts ... different paths"),
approved by Ron on the page 2026-12-18 ("build what's approved for 17": rainpane + sandfall).
Concept page: https://claude.ai/artifact/QrxApL2TxaUYPH5Ld5nHGw
v0.2.0 built 2026-12-19: S10 Focus (Soft / Sharp). Ron, 2026-12-19: "does the picture in the background have
to be blurred?  Can we put that on a switch?" Soft is v0.1.0's picture, unchanged (sim against the model, 0).
v0.2.1 2026-12-19: v0.2.0 on hardware showed a steady green tint over the whole picture (HD HDMI, every mode,
Soft and Sharp). Cause: input-capture placement, not the RTL. Fix: a build seed (below).
v0.3.0 2026-12-19. Ron: "Is there any capacity within Rainpane to have individual falling speeds for each drop -
like the way a natural raindrop falls down a screen ... sometimes speeding up a little, then it will slow down
until it builds motion and speeds up again, and repeats as it goes down", then (yes to the surge) "if we have to
cut something we can discuss what to cut", then mid-build: "one of the things we should cut is the triangular
teardrop shape ... it just looks unnatural. if anything instead of a perfectly round raindrop some of them should
be stretched vertically a bit and go back and forth between stretched and round, similar to how the per-drop
surge works".

What it does
  Rain on a window. The camera scene is behind the glass, out of focus. Drops of four sizes sit on the pane and
  slide down it, each column of drops at its own speed, and every drop is a small lens: it holds the whole scene,
  upside down, with a dark upper rim, a bright lower rim and one highlight. So a face in the room appears once,
  soft, behind the glass, and again, tiny and inverted, in every drop. Lens turns each drop from "the whole
  scene" into a magnifier of what is behind it. No frame memory of the picture at full size: the drops look into
  a stored copy of 80 x 45 cells.
  Each drop also keeps its own pace (v0.3.0): it falls a little behind its column for most of a cycle, then
  catches up in a quick run, over and over; half the drops stretch up to 1.3 x taller during the run, in step
  with how fast they are going, and are round again while they gather.
  Focus = Sharp puts the camera itself, at full resolution, behind the drops. Mist then frosts the glass: a
  fine speckle of the soft milky scene over the sharp one, more of it as Mist goes up, all of it at 100 %.

Controls
  K1 Size     the drops' size, half .. twice; the pane zooms about the screen centre (default 67 %)
  K2 Run      how fast the drops slide down; each column of cells has one of four speeds; still at 0 (default 16 %)
  K3 Lens     what a drop holds: the whole scene (0 %, default) .. a magnified patch of what is behind it (100 %)
  K4 Mist     the glass between the drops: clear .. milky, with grain (default 19 %). With Focus = Sharp:
              how much of the glass is frosted, none at 0 % .. all of it at 100 % (the frost is the soft scene
              with Mist's own contrast and lift)
  K5 Tint     1 neutral, 2 cold blue, 3 sodium, 4 green, 5 rose, 6 violet, 7 teal, 8 night (teal and a quarter
              darker). Held +-3 counts so a step does not chatter.
  K6 Camera   camera strength: the picture's contrast about mid grey, behind the glass and in the drops. At 0
              the scene is one grey and the drops are grey glass beads (default 100 %). With Focus = Sharp
              the sharp picture is not scaled: turning Camera down frosts it over instead (Camera 0 = all
              soft, so one grey, as in Soft).
  S7 Drops    Upside Down / Upright (what a drop holds is turned round, or not)
  S8 Fall     Straight / Slanted (the lattice leans a quarter: wind)
  S9 Flow     Steady / Surging (default): Surging = each drop's own speed cycle and the stretch (v0.3.0);
              Steady = every drop at its column's even pace, all round (v0.2.x's motion). v0.2.x's S9 Shape
              (Round / Hanging teardrop) is gone (Ron: "it just looks unnatural")
  S10 Focus   Soft / Sharp: the scene behind the glass out of focus (default), or the camera itself. With
              Source = Osc the switch does nothing (the bands are smooth already).
  S11 Source  Video / Osc (two sets of slow diagonal bands)
  P12 Rain    how much rain: a few big drops (0 %) .. a crowded pane of all four sizes (100 %; headline, default
              59 %). The three smaller sizes come in at 8 %, 25 % and 41 %. Glides.
  Presets: Init, Drizzle, Downpour, Big Drops, Magnifier (Sharp, Mist 0 since v0.2.0), Fogged, Night Bus,
  Running (v0.3.0, in place of Hanging: bigger drops, Run 55 %, Rain 68 %). All presets are Surging.

Engine (one latency in every mode: processing_delay_clks 44, measured 44 / 44)
  "Stage n" = n clocks after the generated avid (parity-locked start, fixed-width end, the aurora / cubist
  block), which is 4 clocks after data_in. The input side is Blocks': 8-bit luma above black and 8-bit chroma
  at stage 1; U and V are exchanged at the input latch and again at the output.

  Columns (p_bg). The picture is taken as 8-pixel column means at every timing (240 / 160 / 90 columns). A
  3-bit phase counts the pixel within its column and runs on through blanking; each step of a column's work
  sits at a fixed phase, so three serial multipliers do what per-pixel ones did:
    phase 0-5  mean about mid grey x camera gain (0 .. 32), a bit a clock
    phase 6    one pole down the screen: S += ((v << 6) - S) >> kv, S in a 256 x 48 block RAM (Y, U, V, 8.6);
               a field's first line loads it. kv 4 at 1080p, 3 at 1080i / 720p / 480p / 576p, 2 at 480i / 576i
    phase 7    S back to its memory; on a store row's last line a sampled column goes into the stored copy
               (Y 6 bits, U and V 5 bits about neutral, one 16-bit word a cell, 4096 x 16). Sampled columns:
               one in three at 1080, one in two at 720p, eight in nine at SD = 80 cells a row; rows of 24 / 12 /
               16 / 5 / 10 / 6 / 12 lines = 45 rows (48 on SD)
    phase 7-5  (S / 16 - 512) x the mist's contrast, a bit a clock; + lift; that is the column's value
    every clock  one-pole filters along the line on that value (two for luma, one for each chroma; >> 4 at
               1080, >> 3 else), started each line from column 0's value of the line before. Stage 34 / 35:
               Y held to 760, + grain (4 bits of the pixel noise x Mist)
  Drops (p_crd, p_eng, p_rd). Lattice coordinates in "drop units" (a 1080-line screen is 3840 x 2160 at Size
  50 %): x 13.6 stepped per pixel, y 13.8 per line, zoomed about the screen centre by Size; Slanted adds y / 4
  to the line's start. Four lattices with cells of 512, 256, 128, 64 units. ONE engine serves the four in turn,
  a size a clock (2-bit phase, restarted every line), 12 stages:
    1     the cell column of this size at the x under stage 0; the column's speed step (4 values, period 16)
    2-3   how far the column has slid: time x (1 + step) / 32, time shifted 0 / 1 / 3 / 5 by size
    4     the lattice y less the slide: cell row, and the place down the cell (512 = the cell)
    5-7   a 16-bit hash of (column, row, size), three adds: a drop or none (against Rain's threshold for this
          size), one of four radii (80 / 104 / 128 / 160 units of a 512 cell), centre across and down (8 x 8)
    8-9   the offset down from the centre; Slanted moves the centre by a quarter of it
    10    (v0.3.0) the stretch: an offset inside 2d is halved, one beyond it less d
    11-12 the drop's half width on this line from a 1024 x 8 ROM (radius, |stretched offset|)
    13    left for its size: a drop here or not, left edge, right edge, radius index, offset down
  (v0.2.x: 12 stages, stage 10 made Hanging's upper half radius - |offset|.) The 13th stage costs nothing in
  lead: the engine was 1 to 4 pixels ahead and is now 0 to 3, still never late (sims below, 0 differing).
  The surge (v0.3.0), beside the hash in stages 4-7, so the centre's move is ready for stage 8:
    4     the column's slide within a cell of this size, 9 bits (512 = a cell)
    5     by row & 15 and column & 15, two 16-entry tables: a 4-bit phase offset (added), "twice as often"
          (xor) and "this drop stretches" (xor); the slide, or twice it
    6     phase = slide + 32 x offset (9 bits). Slow pieces 0 .. 383: y = distance from the nearer end
          (0 .. 191); fast pieces 384 .. 511: y = 3 x distance (0 .. 189). Flow = Steady zeroes it all
    7     r = 31.5 (y / 4 / 47)^2 from a 64-entry table (0 .. 32); the move is r, or 63 - r (r's bits flipped)
          on the slow piece's first half and the fast piece's second; place down the cell less the move
    7     (v0.3.1) the stretch's bump b = 3/4 of y / 4 in the fast pieces (0 .. 34), which is in step with the
          drop's speed over its column's (the speed there is linear in y); v0.3.0 used the square r, which came
          late and left early: visibly stretched for about half the run, now about three quarters, and at the
          peak it changes half as fast
    8     a stretching drop in its fast pieces: d = b x (3 + k) / 4 (k = radius index: 1.3 x taller at the peak)
  So a drop's speed against its column's is 0.62 .. 1.94 x (cycle once a cell) or 0.25 .. 2.9 x (twice a
  cell): slower for three quarters of the cycle, a quick run for the last quarter. The cycle is clocked by the
  slide, not time: Run 0 holds every drop still, and higher Run runs the cycle faster in step. The centre
  table moved for room (v0.3.1: 85 + 39 h, 113 + 31 h, 142 + 23 h, 181 + 12 h; v0.3.0 80 / 104 / 136 + 24 h /
  176 + 13 h), so a drop never leaves its cell at any phase (gen.py checks every phase).
  Per size a second register set takes the engine's latest entry when the pixel at stage 16 is in that entry's
  cell (the engine is 1 to 4 pixels ahead). Stage 17: the pixel against the two edges. Stage 18: the biggest
  size with a drop here wins.
  Lens and shading (p_win, stages 19-35). Offset across = half the difference of the two edge distances.
  Squared distance from two 512 x 8 ROM reads (one per axis) -> 5 bits. A 128-entry table filled every vertical
  blanking (lens strength x radius x 0.62 .. 1 by squared distance, across and down) x the offset = where the
  stored copy is read, about a lens centre that goes from the screen centre (whole scene) to the pixel's own
  place (Lens 100 %); +- half a cell of scatter from the pixel noise. Shading from a 1024-entry ROM (squared
  distance, offset down / radius): 0.78 + 0.5 sqrt(1 - q), less a dark upper rim, plus a bright lower rim.
  Colour = cell x shading (Y x 7 / 16, chroma x 9 / 8); a small highlight up and to the left of centre (core
  Y 880, halo half way).
  Screen (p_out). Drop, soft scene or camera (36), tint (37), [1 2 1] / 4 on Y, U and V (38-39), the gate
  (40).
  Focus (v0.2.0). The syncs and the camera go round one 256 x 32 block-RAM ring (2 block RAMs; v0.1.0's ring
  was 256 x 4 for the syncs alone): 3 sync bits, luma 9 bits, U and V 8 bits each, written from the input
  latch. It gives the camera back 39 clocks after data_in, which is stage 35; the syncs go on through four
  registers (44 in all, as before). The raw picture is never carried in flip-flops. Stage 34 -> 35 chooses
  soft or camera for the pixel: six bits of the pixel noise (the sequence the grain uses, 8 pixels on)
  against a threshold of 0 .. 64 set once a field = Mist (0 .. 64) + 64 - 2 x camera gain, held to 64; 64
  (always soft) when Focus = Soft or Source = Osc. At 1080 and 720 lines the choice is made at even pixels
  and held for the odd one (2-pixel grains); at SD every pixel. The camera pixel skips the grain and the 760
  hold; the tint, Night's darkening and [1 2 1] follow as for the soft scene. A dither and not a blend
  because a per-pixel blend is three more multipliers and the chip is full.
  Sequencer (p_seq). Once a field, 1,024 clocks into vertical blanking: 274 products through one serial 8-step
  multiplier (steps, zoom origin, lens centre and steps, mist, the slide's step, then the 128 lens-table words),
  about 2,750 clocks.
  The model (.rainpane_work/model.py) is the same arithmetic in whole numbers; the VHDL is generated from
  rainpane.vhd.in and the model's tables by gen.py (edit the .in file).

Build (stock LZX flow, router1)
  v0.3.1: [firmware] seed = 194; HD Standalone on the builder's fallback seed 195 (194 ran into the 300-s limit,
  the core's own Standalone hang; no camera input there). out/rev_b/ron/rainpane.vmprog, 633,669 bytes.
    HD Analog      79.61 MHz   7,397 LC   28 EBR
    HD HDMI        75.88 MHz   7,386 LC   28 EBR
    HD Dual        75.85 MHz   7,506 LC   29 EBR
    HD Standalone  87.41 MHz   7,245 LC   27 EBR   (seed 195)
    SD Analog      72.42 MHz   7,523 LC   29 EBR
    SD HDMI        80.34 MHz   7,459 LC   31 EBR
    SD Dual        72.42 MHz   7,642 LC   32 EBR   (99.5 % of the logic, every block RAM: nothing more fits)
    SD Standalone  73.57 MHz   7,412 LC   30 EBR
  HD HDMI encoder pin skew at seed 194: HSYNC -1.41 ns, data -2.78 .. -1.07.
  Seed: of HD HDMI seeds 1-330, five give the good capture outcome for every consistent decoder delay (92, 194,
  207, 255, 322; all with the 1.62 ns clock). 92 misses HD Analog (71.44), 207 / 255 / 322 miss an HD config
  (68.96 / 73.92 / 70.31 worst); 194 meets every one, with HD Standalone passing on 195 (87.41) as the builder
  falls back. Seeds 1-60 alone had none at 100 % this time (best 79.8 %); 129 (86.2 %) was the fallback choice.
  The stock build's numbers are the seed test's to the hundredth.
  v0.3.0: [firmware] seed = 53, all 8 configs on it, no fallback. out/rev_b/ron/rainpane.vmprog, 631,189 bytes.
    HD Analog      79.19 MHz   7,332 LC   28 EBR
    HD HDMI        78.19 MHz   7,370 LC   28 EBR
    HD Dual        78.85 MHz   7,516 LC   29 EBR
    HD Standalone  82.80 MHz   7,249 LC   27 EBR
    SD Analog      84.58 MHz   7,499 LC   29 EBR
    SD HDMI        81.69 MHz   7,406 LC   31 EBR
    SD Dual        64.81 MHz   7,596 LC   32 EBR   (98.9 % of the logic, every block RAM; 27 MHz needed)
    SD Standalone  71.21 MHz   7,407 LC   30 EBR
  HD HDMI encoder pin skew at seed 53: HSYNC -0.10 ns, data -2.05 .. -1.11.
  Cost of v0.3.0 over v0.2.1, HD Analog packed: surge alone +135 LC (7,313); the stretch with the Hanging logic
  taken out +19 more (7,332). Block RAM unchanged. The surge's squares table costs 28 LUT with its unused
  entries at 0 (43 LUT with them filled by the formula).
  Seed: v0.3.0 on v0.2.1's seed 104 put the ADV7611 clock at 3.88 ns (the green-tint side, 20 % against the
  good / bad pair) and missed HD Dual (73.57 MHz). Of seeds 1-60 on HD HDMI (tools/rx_capture_route.sh, scored
  against v0.1.0 seed 1 good / v0.2.0 seed 1 bad), two give the good outcome for every consistent decoder
  delay: 53 (clock 1.62 ns as v0.1.0, DE at s_phase -2.75, DE at s_avid_d1 +0.25, HSYNC -0.38, chroma
  -0.12 .. +0.57) and 44 (clock 3.69). Seed 53 meets timing on all 8 (seedhunt), 44 stalls HD Standalone. The
  capture table re-routed from the committed file is byte-identical to the scanned one.
  v0.2.1: [firmware] seed = 104, all 8 configs on it, no fallback (65-81 s each). out/rev_b/ron/rainpane.vmprog,
  618,617 bytes. Same netlist as v0.2.0 (LC and EBR identical); only the placement moved.
    HD Analog      82.07 MHz   7,178 LC   28 EBR
    HD HDMI        80.66 MHz   7,195 LC   28 EBR
    HD Dual        84.73 MHz   7,327 LC   29 EBR
    HD Standalone  83.01 MHz   7,056 LC   27 EBR
    SD Analog      74.11 MHz   7,357 LC   29 EBR   (27 MHz needed)
    SD HDMI        85.59 MHz   7,208 LC   31 EBR
    SD Dual        84.93 MHz   7,443 LC   32 EBR
    SD Standalone  87.75 MHz   7,166 LC   30 EBR
  HD HDMI encoder pin skew at seed 104: HSYNC -1.42 ns, data -2.79 .. -1.40.

  Why seed 104 (CLAUDE.md "Camera colour can flip with placement"; tools/rx_capture_route.sh, rx_capture.py).
  The core captures the HDMI decoder's pins in fabric flip-flops with no input constraints, so their capture
  windows move with placement. v0.1.0 (seed 1) was right on hardware; v0.2.0 (seed 1) was green. At v0.2.0
  seed 1 the clock reached the capture flip-flops at 3.69 ns against v0.1.0's 1.62, and DE into the 4:2:2
  converter's s_phase and HSYNC / DE into s_avid_d1 sat on the other side of a clock: U and V swapped over
  everything drawn from the camera. 145 seeds of the HD HDMI route were scored against the good and the bad
  build over every decoder delay consistent with both:
    seed 6    100 %   clock 1.62 ns. Hand test (v0.2.0 with only HD HDMI routed on seed 6, version byte 0.2.1,
                      .rainpane_work/rainpane_v0.2.1_test_seed6_hdhdmi.vmprog): colours right on hardware,
                      2026-12-19. Can't be the TOML seed: HD Analog meets only 71.55 MHz on it, and the
                      builder packs a timing miss without retrying.
    seed 104  94.7 %  clock 1.62 ns, every capture window the closest of all seeds to v0.1.0's (DE at s_phase
                      -1.76 against v0.1.0's -1.81, chroma -0.12 .. +0.57 the same). Meets timing on all 8.
    seed 96   86.2 %  HD Standalone stalled past the 300-s limit.
    seed 13   79.8 %  HD Dual 73.41 MHz (miss).
  Seed 104 is a different placement from the seed-6 test, so its colours want one look on HD HDMI.
  The analog configs' capture (ADV7181C) was not compared: there is no hardware verdict on v0.2.0's analog
  colour to use as a reference.

  v0.2.0: 8 configs on builder seed 1 (no [firmware] seed). out/rev_b/ron/rainpane.vmprog, 615,877 bytes.
    HD Analog      90.30 MHz   7,178 LC   28 EBR
    HD HDMI        83.97 MHz   7,195 LC   28 EBR
    HD Dual        81.89 MHz   7,327 LC   29 EBR
    HD Standalone  91.25 MHz   7,056 LC   27 EBR   (348 s: seed 1 ran into the builder's 300-s limit, the
                                                    fallback seed 2 routed; the other seven took 64-79 s)
    SD Analog      87.97 MHz   7,357 LC   29 EBR
    SD HDMI        84.90 MHz   7,208 LC   31 EBR
    SD Dual        82.84 MHz   7,443 LC   32 EBR   (every block RAM on the chip, 96.9 % of the logic)
    SD Standalone  85.87 MHz   7,166 LC   30 EBR
  The HD Standalone stop is the stock core's own Standalone hang (CLAUDE.md, router1 self-add), read from the
  elapsed time; the builder deletes the route logs.
  HD HDMI pin skew at seed 1 (one route): HSYNC -0.61 ns, data -2.59 .. -1.11. Seeds 2-7 were routed once
  each and all read negative too (-0.78 .. -1.62; 75.4-93.0 MHz), so seed 1 stays. On the stock core a
  negative reading has not predicted lines (invaders, impasto, fringe were clean on hardware, 12-10). If thin
  coloured lines show on HD HDMI, the cure is a [firmware] seed.
  Standalone synthesis: 4,184 LUT, 2,926 FF, 1,903 carry, 28 block RAM, emulate_transparency 1 (the stored
  copy, on purpose: it is read at any address while it is written), dupin clean. The switch cost 71 LUT, 29
  FF and one block RAM in the probe, about 140 LC routed.
  This is a full chip (92-97 %), and SD Dual has no block RAM left. Nothing more goes in without taking
  something out.
  v0.1.0 (2026-12-18), for reference: 8 configs on seed 1, no fallback; HD Analog 85.06 MHz 7,040 LC 27 EBR,
  HD HDMI 86.03 / 7,052 / 27, HD Dual 81.21 / 7,201 / 28, HD Standalone 83.33 / 6,973 / 27, SD Analog 83.76 /
  7,234 / 28, SD HDMI 91.34 / 7,083 / 30, SD Dual 85.78 / 7,335 / 31, SD Standalone 86.80 / 7,094 / 30; HD
  HDMI HSYNC +0.57 ns. Its vmprog is kept at .rainpane_work/rainpane_v0.1.0.vmprog.

History of the fit
  The first design (a pipeline per lattice, soft shadows, a separate thumbnail gatherer, per-pixel multipliers)
  synthesised to 6,446 LUT + 4,263 FF, about half as big again as the chip. Ablations: a lattice ~490 LUT +
  290 FF, shadows ~440 + 200, the multipliers ~1,000 + 250. The one restructure: the shared engine above, the
  stored copy taken from the blur's column state, per-column serial multipliers, tables in block RAM.
  First route (HD HDMI seed 1) 75.5 MHz with the grain multiply and its add in one stage; the product moved a
  stage earlier: 86.0 MHz.

Sims (GHDL, full raster, against the whole-number model, Y / U / V)
  Seven runs, 0 differing pixels in every one (two warm-up frames, one captured; the drops slide in all of them,
  3 or 5 fields of slide at the capture):
    480p        720 x 480     defaults (the first run, before the last two edits of the RTL)          0
    480p        720 x 480     Size 0, Lens 100, Mist 88, Tint 8, Camera 50, Upright, Slanted,
                              Hanging, Rain 100                                                        0
    480p        720 x 480     Size 100, Run 68, Lens 39, Mist 0, Tint 3, Rain 20, Hanging             0
    NTSC 480i   720 x 480     two fields; Lens 59, Slanted                                             0
    720p60      1280 x 720    Lens 29, Tint 5, Slanted, Hanging                                        0
    1080p29.97  1920 x 1080   defaults                                                                 0
    1080i59.94  1920 x 1080   two fields; Lens 78, Rain 88, Upright                                    0
  The hardware description matched the model in its first sim. The Osc source is Blocks' code and is not in the
  model (not compared). cmp.py <tag> <image> <timing id> [k=v ...] [fields=2].
  v0.2.0 (runsims2.sh), same method, 0 differing pixels in every one:
    480p        720 x 480     Soft, defaults (v0.1.0's picture)                                        0
    480p        720 x 480     Sharp, Mist 0                                                            0
    480p        720 x 480     Sharp, Mist 49, Camera 68, Tint 4, Hanging                               0
    NTSC 480i   720 x 480     two fields; Sharp, Mist 29, Lens 59                                      0
    720p60      1280 x 720    Sharp, Mist 39, Camera 78, Slanted                                       0
    1080p29.97  1920 x 1080   Sharp, other controls at defaults                                        0
    480p        720 x 480     Osc: Sharp against Soft, sim against sim                                 0
  Right in the first sim again. Latency measured 44 / 44.
  v0.3.0 (runsims3.sh), same method, 0 differing pixels in every one:
    480p        720 x 480     Surging, Run 100, Rain 88 (the debug run's luma: d480)                  0
    480p        720 x 480     Steady, Run 100                                                          0
    NTSC 480i   720 x 480     two fields; Surging, Run 68, Size 98, Rain 100                           0
    1080p29.97  1920 x 1080   Surging, Run 100, Slanted, Size 88                                       0
  v0.3.1: 480p Surging, Run 100, Rain 88: 0 differing pixels.
  A first 480p Surging run differed inside every drop: it had compiled while an older sim of the same program
  was being stopped. A debug copy writing each drop's offsets into U / V showed the engine's offsets equal to
  the model's on every drop pixel, and its own luma matched the model exactly. Run sims of one program one at
  a time to its build dirs, or with distinct tags only.

Differences from the page
  - v0.3.0: no Hanging (teardrop) shape any more; drops surge and stretch instead.
  - No soft shadow under the drops (it was about 440 LUT + 200 FF).
  - The copy in the drops is softer than the page's: it is sampled from the blurred column state, not gathered
    separately.
  - The scene behind the glass is a live blur (column means, then filters down and along), not the stored copy
    drawn smooth. It follows motion a little slowly down the screen (the pole per column) by design.
  - Tint has eight steps. Size zooms the whole pane about the screen centre.
  - At the very left edge a cut-off cell 1 to 4 pixels wide draws no drop.
  - Focus = Sharp is not on the page (added 12-19).

SD and 720p
  - All four sizes are kept at every timing; drop sizes and spacing are set in 1080-line units, round at 4:3.
  - SD: the stored copy is 80 x 48; the blur's columns are 8 pixels (90 columns), so the scene behind the glass
    is coarser against the screen than at HD, and the miniature in a drop is built from fewer source columns.
  - 720p: 160 columns, 80 sampled.
  - Interlaced timings: each field is drawn on its own (the drops' edges are computed per field line).
  - Focus = Sharp: the frost's grains are 2 pixels wide and one line tall at 1080 and 720 lines (so half as
    large again against the screen at 720p), one pixel at SD. The sharp picture itself is the timing's own
    resolution everywhere.

For hardware
  - v0.3.0: watch a drop for a few seconds at the default Run: it should lag behind its column, then run to
    catch up; about half of the drops should stretch taller during the run and be round again after.
    v0.3.1: the stretch starts as the run starts, peaks at its fastest and eases off with it. Flow =
    Steady gives v0.2.x's even motion for comparison. Run 0 freezes the drops in whatever phase they are in
    (some stay stretched).
  - v0.3.0 colours on HD HDMI: seed 53 was picked by the capture windows (the same method that picked v0.2.1's
    seed 104). A green cast would mean the capture model missed, not the program.
  - Colours: the drops and the glass take the same path to the output, so a wrong hue would show in both.
  - A drop's picture is rewritten once a field, row by row, so a fast pan shows a drop holding the last
    field's scene for the rows below the scan line: one field of lag, as intended.
  - HD HDMI: the pin-skew reading above; small bright highlights (Y 880) and dark rims move with the drops,
    with [1 2 1] on Y / U / V at the output.
  - Lens at 100 % with Mist at 0: the drops should read as magnifiers over a soft scene.
  - v0.2.1: check the colours on HD HDMI (Soft, Mist 0): skin and a known coloured object should look right,
    with no green cast. A green cast again means the capture placement (see Build), not the program.
  - Focus = Sharp, things to look for on HD HDMI: (1) the sharp picture is raw camera video 39 clocks deep, in
    block RAM. v0.2.0's green was first read as this class (cascade, rollthebones); it was the input-capture
    placement, and the seed-6 test fixed it with the RTL unchanged. (2) The frost is a pixel-rate switch between two
    pictures; where they differ a lot (mid Mist over a contrasty scene) that is the kind of edge that has
    raised thick bars. The 2-pixel grains and [1 2 1] are there to keep it down. Mist at 0 has no frost.
  - Sharp at the default Mist (19 %) already shows a light frost; the clean sharp picture is Mist 0.

Files
  programs/ron/rainpane/rainpane.vhd, rainpane.toml, SUMMARY.md
  .rainpane_work/: model.py, rainpane.vhd.in, gen.py, cmp.py, look.py, sim.sh, synth.sh, runsims.sh,
  runsims2.sh (the v0.2.0 set), runsims3.sh (the v0.3.0 set), surge/ (curve check design.py, debug compares),
  cap4/ (the v0.3.0 seed scan: hd_hdmi_s1..60.cap, score.txt), cap6/ (v0.3.1: seeds 1-330), model_v020.py / rainpane_v020.vhd.in (v0.2.x),
  hsweep.sh (HD HDMI routes at several seeds with the pin-skew reading),
  cap/ (the input-capture study: per-seed tables v020_hd_hdmi_s1..145.cap/.sum, v010_*.cap, score_all.txt),
  rainpane_v0.1.0.vmprog, rainpane_v0.2.0.vmprog (seed 1, green), rainpane_v0.2.1_test_seed6_hdhdmi.vmprog
  (model_v1.py and rainpane_v1.vhd.in are the first design; model_v010.py and rainpane_v010.vhd.in are
  v0.1.0; all kept for reference)
