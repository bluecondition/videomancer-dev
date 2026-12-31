# QUILT (v1.0.0 — recursive-subdivision improv quilt)

**STATUS: FINAL except presets — signed off by Ron 2026-10-11** ("Quilt can be
marked as finalized and ready"). v1.0.0 = the v0.6.0 bitstreams (byte-identical)
repacked with the version bump. The 8 presets are hand-written placeholders —
capture real ones from the device with `./capture_preset.sh` and rebuild. No
hardware notes were recorded for v0.2–v1.0 (v0.1 was HW-tested in June); the
flash checklist at the bottom is what to look at first if anything seems off.

A generative patchwork: every pixel marches a fixed-depth pipeline (coarse
grid cell → optional off-grid overlap → 4 levels of hash-driven BSP splits →
leaf colour + embossed texture). No per-pixel multiply. Full history in the
Claude memory file `quilt_milestone.md`.

## v1.1.0, 2026-12-31 — approved changes of the published-set review

* **The right half is no longer a copy of the left** (`init_seed`). The cell
  hash read bits 9..2 of each origin, so x + 1024 gave the same cell. It now
  reads 9..3 and 10. Origins are multiples of 32, so on the square grid every
  cell left of x 1024 and above line 1024 keeps its hash: 0 pixels changed
  there at 1080p (power-up, Log Cabin, a third layout). The halves matched in
  100 % of pixels, now in 3 to 17 %, the same as any two places. Off-Grid
  changes a few rectangles at the left edge as well.
* **K4 Threshold cuts at 0..62 % brightness** (`s_lum_thr` = K4/8 + K4/32,
  0..158 of 255; was K4/4). Preset Luma Mod moved from 512 to 824, the same
  cut (128).
* **K5's last step is Camera**: every patch takes the colour of the picture
  under its centre; weave, seams and relief stay (`p_cam_rd`, S11). K5 is now a
  named knob (0..14, Camera), so the old step 15 of the tint is gone.
  * Brightness: a second copy of the luma map (`cam_ram`, 4096x8, 32-unit
    blocks) with its own read port, addressed by the leaf's centre
    (`s10a_sx/sy`). Colour: `chr_ram`, 1024x16, U and V of 64-unit blocks.
  * The three channel averages share the one line-average pipeline (E0..E4) on
    consecutive clocks; `est_ram` is 256 words (Y 0..63, U 64.., V 128..).
    Colour blocks take two events a line and decay by 1/64 (1/16 at SD).
  * Brightness is drawn as 7/8 + 64 so the weave shows on dark patches.
    S11 Rainbow doubles the colour strength there (else the switch would be
    dead in this mode); my choice.
  * No added latency: the read runs beside S10h..S10b and the pads.
  * `no_rw_check`: `cam_ram` and `chr_ram` read the bank `not s_bank` and write
    `s_bank`; `est_ram` never reads a word again for at least 16 clocks and its
    write lands 4 clocks after the read, other channels use other words.
* **Preset Snake** has its own quilt: small grid, seed 900, log-cabin piecing,
  rainbow colours (K3 stays 260).
* **Evolve runs at one speed** in every format (`s_evo_step`: 1080p30 as before,
  60 fields half steps, 50 5/8, 24/25 10/8).

Checks: 1080p30 left of x 1024 and above line 1024 unchanged bit for bit
(power-up, evolving and snake layouts, 0 pixels); at 60 fields the new
program after 60 fields shows the old one after 30; latency 32, HSYNC in
step. HD Analog 6,780 cells, 21 block RAMs, 85.2 MHz on seed 1 (79.1 on
seed 2); HD Dual 6,893 cells, 84.3 MHz on seed 1 (79.3 on seed 2).

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 85.24, SD Analog 82.90, HD HDMI 87.11, SD HDMI 81.03, HD Dual 84.33, SD Dual 79.99, HD Standalone 79.99, SD Standalone 85.23; HD HDMI HSYNC -1.33 ns.

## v1.0.3 (2026-10-18) — fit for the stock SDK SD Standalone (bit-exact; built, not flashed)

v1.0.2 packed the stock SDK's SD Standalone config (whose core is ~600 LC
larger than the HD cores) to 7716/7680 LC, so it could not place. v1.0.3 is
the same picture bit for bit with ~430 pure-delay registers removed (the map
RAMs already had `no_rw_check`; `emulate_transparency` was 0):
* **Pixel position no longer carried down the pipeline.** px/py (24 bits) rode
  every node from S0 to S10a. Each consumer now reads its own delayed copy
  (`p_qpos`): x is a second column accumulator that replays pixel_xa's update
  k clocks late (reset on the hsync edge seen in pipe(k-1)/pipe(k), step on
  gv(k-1)), y is pixel_y loaded on the hsync/vsync edge seen k clocks late
  (exact while successive sync edges are more than 17 clocks apart). Copies
  at k = 3 (S1b), 7/10/13/16 (descend levels 0-3), 17 (S10a).
* **Luma-map dens/hide step moved 3 clocks later** (on gv(2), s_xcol delayed
  3, column-0 test on q_x3), so S1c reads L_* directly instead of three
  copied stages (s1a_dh / s1a2_dh / s1b_dh). The next column's prefetch lands
  4 clocks after the column start, so the late step reads the same values.
* **Leaf seam/puff/texture features built in S10h**, two stages early: 22
  bits go through S10h2/S10a2 instead of lx/ly/m1/m2 (48); S10b is just the
  16-way texture pick by the evolved number.
* **The three IO-align pad stages moved from after s_io (32 bits) to after
  S10b (12 bits)**; pipe/gv grow by 3, so the total latency is still 28.

Stock SDK SD Standalone (0a65d53, seed 1): **7716 → 7270/7680 LC (94%)**,
9/32 EBR; full place and route passes (47.75 MHz post-route, target 27).
Dev configs 6949–6962 → 6493–6512 LC.

Bit-exact proof: GHDL side-by-side of v1.0.2 and v1.0.3 on the same stimulus,
data_out (y/u/v, syncs, avid) compared every clock, knobs re-rolled in the
middle of a field and line (bench: `.scaling_work/quilt_fit/equiv/`). The only
differences are the first 3 clocks after configuration, where v1.0.2 outputs
its uninitialised pad registers. A 1-unit emboss change is caught (16691
mismatches), so the bench can see a difference.

| Run | Timing ID | Fields | Clocks | Mismatches | Lit px |
|---|---|---|---|---|---|
| 1080p, Random evolve, Luma Mod, Not Square; knobs re-rolled in field 2 | 3 | 4 | 9.90 M | 0 | 3.62 M |
| 720p, Snake evolve, Log Cabin, Small cells, Fine; re-rolled in field 2 | 5 | 5 | 6.19 M | 0 | 1.14 M |
| 480i, field_n toggling, half-line vsync, knobs re-rolled every field | 0 | 14 | 3.16 M | 0 | 1.18 M |
| 576i, as 480i, Large cells, all switches on | 8 | 10 | 2.70 M | 0 | 0.93 M |
| 1080i, as 480i | 1 | 4 | 4.95 M | 0 | 1.71 M |
| 1080p, knobs re-rolled every field (K4 < 256) | 3 | 3 | 7.43 M | 0 | 5.26 M |
| 720p, knobs re-rolled every field (K4 < 256) | 6 | 4 | 4.95 M | 0 | 3.30 M |

Build (router1, **seed 1 on all 6 configs**), 6493–6512/7680 LC (85%),
9/32 EBR:

| Config | Fmax (MHz) | Target |
|---|---|---|
| HD Analog | 79.31 | 74.25 |
| HD HDMI | 87.31 | 74.25 |
| HD Dual | 82.82 | 74.25 |
| SD Analog | 87.43 | 27 |
| SD HDMI | 87.11 | 27 |
| SD Dual | 84.43 | 27 |

## v1.0.2 (2026-10-17) — resolution scaling (built, not flashed)

Quilt was drawn in fixed pixels, so at 720p every patch was 1.5x too big
(relative to screen height) and at SD each piece was huge and 2:1 tall
(field lines). Now the picture column/row counters (and the luma map's source
column) run in **virtual 1080-line units** stepped from the timing ID
(`registers_in(8)`): x 1 / 1.5 / 2 units per pixel at 1080 / 720p / SD, y
1 / 1.5 / 4.44 units per field line at 1080p / 720p / 480i. Cells, pieces,
textures, seams, puff and the Snake path keep their size relative to screen
height; 720p is the 1080p quilt, and SD is the left 1440 units of it (4:3,
square cells stay square). Details:
* `(x and cellmask) = 0` and `y(4:0) = 0` became crossing flags (`s_xcol`,
  `s_yfst`); luma map blocks are 32 virtual units, box sum weighted by the
  step (1080p average bit-identical; a 22-px 720p block saturates at 255).
* Horizontal seam half-width is 3 units at 480i (one field line); thin texture
  lines (pinstripe / cross-hatch / woven) keep at least one field line but
  never more than 1/4 of their period (Fine stays 2).
* 1080p render bit-identical (0 px); latency unchanged (28).
* Known limit: the Fine texture (8–16-unit periods) is ~2–4 SD field lines, so
  at SD it aliases into horizontal ridges; the coarser settings resolve.

Build (router1, **seed 1 on all 6 configs**), 6949–6962/7680 LC (90.6%,
+~220), 9/32 EBR: HD Analog 77.88, HD HDMI 81.63, HD Dual 83.59; SD Analog
82.20, SD HDMI 82.77, SD Dual 83.40 MHz.

## Controls

| | Control | Notes |
|---|---|---|
| K1 | Grid Scale | Large / Big / Medium / Small (256 / 128 / 64 / 32 px cells at 1080p; scale with screen height) |
| K2 | Seed | re-randomises the whole layout |
| K3 | Evolve | bipolar: centre freezes the quilt as it stands; right = one random piece at a time changes colour OR texture; left = the change snakes from piece to touching piece along a Hilbert path (new path each lap) |
| K4 | Threshold | Luma Mod: 0 = off; above, input luma drives piecing density and cells darker than the threshold (0..62 % brightness) go black. Needs a video input |
| K5 | Palette Tint | 0–14 xor-permute the palette; last step = Camera (patches take the picture's colours) |
| K6 | Texture Scale | Fine / Small / Medium / Coarse (16–128 px periods at 1080p) |
| S7 | Seams | black seam lines on / off |
| S8 | Relief | Flat (soft emboss) / Puffed (deep emboss + patches shaded darker toward their seams) |
| S9 | Grid | Square / Not Square (jittered, overlapping, 1–2 cell rectangles) |
| S10 | Piecing | Crazy (random split axis) / Log Cabin (alternating, concentric frames) |
| S11 | Palette | Fabric / Rainbow (Camera: natural / doubled colour strength) |
| P12 | Density | master recursion control |

## v0.6.0 (2026-10-11) — Snake walks piece to piece; Puff

* **Snake (K3 left) is now piece-centred**, at Ron's request ("should be
  centered on individual pieces rather than going down the screen line by
  line"). The slot is the Hilbert-curve index of the leaf's CENTRE on a 16 px
  grid; the screen is two 64×64-cell squares side by side (rows below 1024
  fold into the last row), each walked by a Hilbert curve, joined edge to
  edge. Consecutive slots are adjacent cells, so the change hops from piece to
  touching piece and fills small regions before moving on. The lap count picks
  one of 8 orientation/order variants (all with an adjacent junction), so each
  lap takes a different path. Two pipeline stages (S10h, S10h2; LATENCY 22 →
  24); the state machine and all 8 variants were checked against a reference
  Hilbert implementation (0 mismatches, every step adjacent). The curve fills
  the ring, so the v0.5 band wrap is gone. SD only uses part of the left
  square, so SD Snake still pauses between passes.
* **Puff, folded into S8 Relief (Flat / Puffed)** — Ron's pick. Puffed = the
  old Deep emboss plus luma pulled down toward each patch's edges, quadratic
  profile (150·(t/15)², 150 at the edge), radius by grid scale (8 / 16 / 16 /
  32 px) read as fixed slices of the edge distance. Flat = the old Soft emboss.
  Emboss and puff are one signed delta built in S11; S12 is a single add plus
  the 64..880 clamp. The seam test is now a 1-bit flag from S10b.

## v0.5.0 (2026-10-10) — finalisation pass (built, not flashed)

* **Luma Mod works on hardware.** `program_type` is now `"processing"` (it was
  `"synthesis"`, so the input read 0 and any K4 above 0 blacked the screen).
  Processing brings two contracts with it:
  * **Generated avid** (cubist/aurora recipe): start 3–4 clocks after the
    source avid rise at the voted hsync parity, end on the per-field width.
    `pixel_x` counts it; the output avid is it, delayed by LATENCY.
  * **Blanking gate**: neutral 64/512/512 outside the generated avid.
* **Luma Mod rebuilt as a per-frame block map** (was: one luma pixel per cell,
  sampled on the cell row's top line). 32×32 block averages of the input luma
  (a box across 32 pixels, an IIR down the lines that stays a true mean in a
  partial bottom block row) go into one bank of a 2-bank map (4096×8, 8 EBR,
  index row·60 + col); the picture reads the previous frame's bank, so every
  reader of a block sees one value all frame. A cell takes its centre block.
  Fixes: single-pixel noise (piece popping / hide flicker on live video), the
  half-cell vertical offset, the half-cell top-line glitch, and — the big one
  — **Not-Square rectangles fractured along the hidden grid** because each
  pixel used its own grid cell's luma. Each candidate rectangle now carries
  its own cell's dens/hide (prefetched per column: own row + up row, the left
  pair is the previous column's), and S1c picks the winner's.
* **Rows anchored to the first active line** (was: counted from vsync, ~41
  blank rows at 1080p). The quilt sits ~41 px higher than v0.4; the top row of
  cells is now whole.
* **Luma range**: shadows and hidden cells floor at 64 (were 0 — below black);
  highlights cap at 880 (the brightest palette entry; were up to ~950).
* **K3 centre is a true freeze** — no longer snaps every evolved piece back to
  its base colour, and the Random/Snake choice is held at centre.
* **Snake no longer idles ~45% of each lap**: in Snake mode the cursor wraps at
  the measured last band with a carry into the lap count. (Superseded in v0.6
  by the Hilbert key, which fills the ring.)
* **S1c argmax without carry chains** (the HD HDMI critical path after the
  map went in): the coverage-free pairwise priority compares are registered in
  S1b; S1c combines them with the coverage bits in single LUTs. Exhaustively
  checked against the old pairwise tree (0 mismatches). Per-frame cell sizes
  are registered instead of computed in S1b.
* TOML: categories `Pattern, Craft, Demo` ("Generative" is not a valid
  category); header comments and descriptions brought up to date; the Luma
  Mod preset uses Medium cells so a silhouette reads.

## Build

Build with router1 (router2 never closed Quilt):
`NEXTPNR_ROUTER="--router router1" ./build_programs.sh ron quilt`

v0.6.0 (2026-10-11, router1, **seed 1 on all 6 configs**), 6723–6741/7680 LC
(88%), 9/32 EBR (8 luma map + 1 line IIR):

| Config | Fmax (MHz) | Target |
|---|---|---|
| HD Analog | 80.17 | 74.25 |
| HD HDMI | 80.62 | 74.25 |
| HD Dual | 76.51 | 74.25 |
| SD Analog | 81.82 | 27 |
| SD HDMI | 79.71 | 27 |
| SD Dual | 78.19 | 27 |

v0.5.0 (same flow, seed 1 everywhere, 86% LC): HD Analog 84.48, HD HDMI
81.59, HD Dual 81.95. Before the S1c rewrite the same design ran HD HDMI 72.7–77.5 across seeds 1–4
and HD Dual needed seed 4. v0.4 (for reference): HD Analog seed 6, HD Dual
seed 8, ~78% LC.

## Flash checklist (v0.5.0)

1. Default look, P12 sweep, S9 Off-Grid, S10 Log Cabin, S8 Relief.
2. K3 right (Random) and left (Snake): Snake should hop piece to touching
   piece, meandering through regions (not sweeping rows), with no long pause;
   returning K3 to centre should freeze, not reset.
3. S8 Puffed vs Flat: patches should read as padded (darker toward seams),
   with seams on and off, across all four grid scales.
4. With a video input: K4 up from 0 — patches should follow the picture's
   brightness and dark areas go black, stable (no flicker or popping); try it
   with S9 Not Square (big rectangles should stay whole).
5. No thin coloured lines across flat patches (generated-avid fix), no colour
   cast on analog out (blanking gate).
6. Brightest fabric (cream/yellow) highlights no longer blow out to white.
