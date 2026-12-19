RAINPANE (programs/ron root)
v0.1.0 built 2026-12-18. Concept round 17 ("another 5 concepts ... different paths"), approved by Ron on the
page 2026-12-18 ("build what's approved for 17": rainpane + sandfall).
Concept page: https://claude.ai/artifact/QrxApL2TxaUYPH5Ld5nHGw

What it does
  Rain on a window. The camera scene is behind the glass, out of focus. Drops of four sizes sit on the pane and
  slide down it, each column of drops at its own speed, and every drop is a small lens: it holds the whole scene,
  upside down, with a dark upper rim, a bright lower rim and one highlight. So a face in the room appears once,
  soft, behind the glass, and again, tiny and inverted, in every drop. Lens turns each drop from "the whole
  scene" into a magnifier of what is behind it. No frame memory of the picture at full size: the drops look into
  a stored copy of 80 x 45 cells.

Controls
  K1 Size     the drops' size, half .. twice; the pane zooms about the screen centre (default 67 %)
  K2 Run      how fast the drops slide down; each column of cells has one of four speeds; still at 0 (default 16 %)
  K3 Lens     what a drop holds: the whole scene (0 %, default) .. a magnified patch of what is behind it (100 %)
  K4 Mist     the glass between the drops: clear .. milky, with grain (default 19 %)
  K5 Tint     1 neutral, 2 cold blue, 3 sodium, 4 green, 5 rose, 6 violet, 7 teal, 8 night (teal and a quarter
              darker). Held +-3 counts so a step does not chatter.
  K6 Camera   camera strength: the picture's contrast about mid grey, behind the glass and in the drops. At 0
              the scene is one grey and the drops are grey glass beads (default 100 %).
  S7 Drops    Upside Down / Upright (what a drop holds is turned round, or not)
  S8 Fall     Straight / Slanted (the lattice leans a quarter: wind)
  S9 Shape    Round / Hanging (round bottom, pointed top)
  S11 Source  Video / Osc (two sets of slow diagonal bands)
  P12 Rain    how much rain: a few big drops (0 %) .. a crowded pane of all four sizes (100 %; headline, default
              59 %). The three smaller sizes come in at 8 %, 25 % and 41 %. Glides.
  No S10.
  Presets: Init, Drizzle, Downpour, Big Drops, Magnifier, Fogged, Night Bus, Hanging.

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
    10-11 the drop's half width on this line from a 1024 x 8 ROM (radius, |offset|); Hanging's upper half is
          radius - |offset|
    12    left for its size: a drop here or not, left edge, right edge, radius index, offset down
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
  Screen (p_out). Drop or glass (36), tint (37), [1 2 1] / 4 on Y, U and V (38-39), the gate (40). The syncs
  go round a 256 x 4 block-RAM ring.
  Sequencer (p_seq). Once a field, 1,024 clocks into vertical blanking: 274 products through one serial 8-step
  multiplier (steps, zoom origin, lens centre and steps, mist, the slide's step, then the 128 lens-table words),
  about 2,750 clocks.
  The model (.rainpane_work/model.py) is the same arithmetic in whole numbers; the VHDL is generated from
  rainpane.vhd.in and the model's tables by gen.py (edit the .in file).

Build (stock LZX flow, router1)
  8 configs on builder seed 1, no fallback, 70-87 s each. out/rev_b/ron/rainpane.vmprog, 607,823 bytes.
    HD Analog      85.06 MHz   7,040 LC   27 EBR
    HD HDMI        86.03 MHz   7,052 LC   27 EBR
    HD Dual        81.21 MHz   7,201 LC   28 EBR
    HD Standalone  83.33 MHz   6,973 LC   27 EBR
    SD Analog      83.76 MHz   7,234 LC   28 EBR
    SD HDMI        91.34 MHz   7,083 LC   30 EBR
    SD Dual        85.78 MHz   7,335 LC   31 EBR
    SD Standalone  86.80 MHz   7,094 LC   30 EBR
  HD HDMI pin skew at seed 1 (one route): HSYNC +0.57 ns, data -3.01 .. -0.89. That is between the known-bad
  +0.48 and the known-clean +0.67; no seed sweep was run. If thin coloured lines show on HD HDMI, the cure is a
  [firmware] seed.
  Standalone synthesis: 4,113 LUT, 2,897 FF, 1,867 carry, 27 block RAM, emulate_transparency 1 (the stored
  copy, on purpose: it is read at any address while it is written), dupin clean.
  This is a full chip (92-96 %). There is no room for more features without taking something out.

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

Differences from the page
  - No soft shadow under the drops (it was about 440 LUT + 200 FF).
  - The copy in the drops is softer than the page's: it is sampled from the blurred column state, not gathered
    separately.
  - The scene behind the glass is a live blur (column means, then filters down and along), not the stored copy
    drawn smooth. It follows motion a little slowly down the screen (the pole per column) by design.
  - Tint has eight steps. Size zooms the whole pane about the screen centre. "Hanging" is a round bottom and a
    pointed top.
  - At the very left edge a cut-off cell 1 to 4 pixels wide draws no drop.

SD and 720p
  - All four sizes are kept at every timing; drop sizes and spacing are set in 1080-line units, round at 4:3.
  - SD: the stored copy is 80 x 48; the blur's columns are 8 pixels (90 columns), so the scene behind the glass
    is coarser against the screen than at HD, and the miniature in a drop is built from fewer source columns.
  - 720p: 160 columns, 80 sampled.
  - Interlaced timings: each field is drawn on its own (the drops' edges are computed per field line).

For hardware
  - Colours: the drops and the glass take the same path to the output, so a wrong hue would show in both.
  - A drop's picture is rewritten once a field, row by row, so a fast pan shows a drop holding the last
    field's scene for the rows below the scan line: one field of lag, as intended.
  - HD HDMI: the pin-skew reading above; small bright highlights (Y 880) and dark rims move with the drops,
    with [1 2 1] on Y / U / V at the output.
  - Lens at 100 % with Mist at 0: the drops should read as magnifiers over a soft scene.

Files
  programs/ron/rainpane/rainpane.vhd, rainpane.toml, SUMMARY.md
  .rainpane_work/: model.py, rainpane.vhd.in, gen.py, cmp.py, look.py, sim.sh, synth.sh, runsims.sh
  (model_v1.py and rainpane_v1.vhd.in are the first design, kept for reference)
