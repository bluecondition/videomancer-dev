# Triangulator — triangle pixelation (v1.2.0)

## v1.2.0, 2026-12-31 (second round of the published-set review)

- **idea-split: S11 Detail Split, in place of Bypass** (Ron's answer). Off is v1.1.0 bit for bit (checked at 720p60, 1080p30 and 480i, power-up, all
  presets, and sizes 8 / 15 / 129 / 256 with gate, wireframe and Faceted). On: a triangle breaks into four where the picture under it has detail.
  - **Geometry.** A half-size lattice shares every edge with the big one. It runs in half units with the big cell's own numbers (half cell = Wc x H half
    units): `subx` / `subx_h` count beside `cellx_la`, `suby` / `suby_h` are derived per line. Its diagonal is "/" where `subx_h xor suby_h`. In a half
    cell the big diagonal runs through (`h0_own`) the big side is taken, so no pixel of a small triangle falls outside its big one.
  - **Colours.** Windows half as long as the big ones, on the small triangles' axes, into `sbuf` (2 half-row banks x 512). The lower half row is
    sampled on the last line of the upper one (`mid_last`). Screen edges take the big lattice's first / last block. Bit 30 of the big colour word is the
    split flag; St1 picks the word, so latency stays 12.
  - **Detail measure.** On every line each small window's average goes to the big triangle it stands in; `mm` holds the lowest and highest per
    column. A row's first line reads the finished pair, moves the split state and starts the new pair. The screen's edge columns take the flag of the
    nearest whole column.
  - **Threshold** (10-bit luma): 96 + 2 Wc (158 at the power-up size, at most 416), so large triangles need more contrast and the big sizes stay
    mixed. From 3/2 of it a triangle splits at once, from the threshold itself after 6 fields in a row; it closes after 8 in a row below 3/4 of it
    (4 and 5 fields at 24 / 25 / 30 a second). Below Wc = 16 (the slider's last 3 %): 168 / 96 without counting, a borderline triangle may change in
    one field of 16 only.
  - **State** `st`: 64 rows x 128 columns x 4 bits, counted from the screen centre (columns and rows now count from there, `an_xcol` / `an_yrow`), so
    states stay with their triangles while P12 zooms. Below Wc = 16 one bit per triangle, picked by the quarter of the lattice.
  - **Lines** inside a split triangle are about half as wide as its outline (`n_lwin`, `n_mid2`), never thinner than a sample.
  - **Grain.** Still scene, grain that never repeats, 400 fields (model of the rule, 720p60; the RTL agrees over 60 fields), last 200: at the power-up size
    0.03 of 1,180 triangles open and none close per field (grain of 16 codes), 0.06 at 29 codes; at Wc 18 0.07 of 3,570 (0.29); at Wc 15 0.5 of 5,250 (5 at
    the strong grain). The share of split triangles stays put (0.42 -> 0.44). A first rule (split on one field over the threshold, close at 5/8)
    did not flicker either, but grain opened triangle after triangle that never closed again (0.42 -> 0.61 in 7 s, 0.96 at the strong grain); the looping
    `noisy` clip hides that, so test holds with grain that does not repeat.
- 5847 cells, 21 RAM on HD Analog (SD Dual 6072 / 25), HD Analog 92.1 MHz (seed 1), 81.6 (seed 2), HD Dual 85.8 (seed 1).
- Limits: colour detail without a luma step does not split a triangle. At the very finest sizes the split is hard to see (small triangles of 4 px).
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 92.11, SD Analog 85.31, HD HDMI 91.25, SD HDMI 87.14, HD Dual 85.78, SD Dual 84.60, HD Standalone 90.13, SD Standalone 89.87; HD HDMI HSYNC -0.57 ns.

## v1.1.0, 2026-12-31 (approved changes of the published-set review)

- **faceted-blocks.** S9 Faceted read a colour per cell on both sides of the diagonal, so it drew upright blocks. Now both settings read the
  triangle's own (left) cell (`p_comb`); Faceted marks the half right of the axis (`c_shade`, `shade_pipe`) and `f_shade` takes a quarter of
  (luma - 64) off at St3b, after the K3 lift and before Duotone / Posterize (the lifted level has its own shaded copy, `s_floor_sh`).
  Fine Triangles, Duotone Pop and Posterized now show folded triangles; Wireframe (also Faceted, gate on) outlines whole triangles.
- **zoom-from-corner.** The lattice is anchored at the middle of the screen. `p_anchor` runs once per field after the geometry latch (at most 161
  clocks): cell widths are added to -960 (SD -720) until the sum is no longer negative; the rest is the left edge's place in its cell, the
  parity of the count its orientation; then the same with row heights and -540. Lines start at `an_xo` in column 1 (column 0 is the cell off
  the left edge), the field at `an_yo` / `an_ypar`. Measured with the mesh on black at 9 sizes from 8 to 256: the row edge lies on the middle line
  and the two triangle edges below it are at equal distances left and right (within a pixel or two) at 1080p and 720p; at 480i the fixed point is 4
  lines below the middle at every size (the step counts on 486 lines). The top row samples on the first (black) line into both banks,
  since that line can be the row's only one.
- **colour-from-a-speck.** The averaged strip is the largest power of two that fits the cell: 8 / 16 / 32 / 64 px at 1080p, half at 720p and SD, centred
  on the triangle's axis and written to the cell where it began (`w_idx`). Pixels are scaled on the way in (`f_scale`), so the sums always end
  at x64. A strip cut by the screen edge is replaced by the first / last whole block of the line (second accumulator `bacc`), so edge
  triangles are averaged too. Flicker from camera grain (still scene, 720p60, frame difference): power-up 17 -> 12, size 512 20-23 -> 8, size 1000
  20 -> 7; the outer 40 columns are as calm as the middle.
- **knob-bottom.** K6: raw 0..3 is the label index only until the knob has sent a position (`k6_live`).
- **init-preset.** Init first, all twelve controls in every preset.
- Luma Gate below 1080p: a lit triangle draws only its own half of an edge, so lone triangles (now also in the Wireframe preset, which is Faceted)
  had dashed sides and no base at 720p and SD. With the gate on each half is now at least one sample wide (`n_lw2`, `n_hf`, `g0_rl`); 1080p
  and the gate-off picture are untouched by this.
- 4866 cells, 4 RAM, HD Analog 96.0 MHz (seed 1), 93.7 (seed 2). Latency unchanged (12). Bypass is unchanged.
- No motion of its own, so nothing to do for equal speed.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 96.03, SD Analog 89.29, HD HDMI 90.82, SD HDMI 93.49, HD Dual 93.74, SD Dual 93.74, HD Standalone 92.82, SD Standalone 90.59; HD HDMI HSYNC -1.32 ns.

**STATUS: v1.0.0 FINAL — signed off by Ron 2026-10-11, HW-validated** ("it
looks good now, let's finalize with this version"). v1.0.0 is the v0.2.0 RTL
and bitstreams (the screened HD seeds below) repacked with the version bump;
the bitstream files are md5-identical to the build Ron approved. Defaults are
HW-captured. The 4 presets are still hand-remapped placeholders, so capture
real ones with `./capture_preset.sh --preset N --name ...` and repack (do NOT
run `./build_programs.sh`: it would revert the HD seeds to seed 1).

The picture is rebuilt from a lattice of flat-coloured upright and inverted
~equilateral triangles (cell Wc wide x Wc*7/4 tall, one diagonal per cell,
orientation flipped per column and per row). Each triangle's colour is an 8-px
average of the source taken on the line just above its row, held down the row.
There's no frame buffer and no per-pixel multiply in the geometry.

## Controls (v0.2)

| Control | Function |
|---|---|
| K1 Grid Colour | Black / White / Red / Orange / Yellow / Green / Blue / Violet (scope-verified ROYGBIV values) |
| K2 Contrast | Fill contrast about mid, always on (50% = unity) |
| K3 Luma Level | S8 off: darker fills are lifted to this level. S8 on: triangles below it are hidden. 0 = no-op |
| K4 Colorize | Original / Duotone / Posterize / Hue Spin |
| K5 Colorize Param | Original: saturation (50% = bit-exact unity). Duotone: colour pair (4 zones). Posterize: rainbow shift (7 zones) + grey (top zone). Hue Spin: 20..340 deg, never identity |
| K6 Line Width | 1 / 2 / 3 / 4 px |
| S7 Grid Lines | Triangle edges in K1 colour |
| S8 Luma Gate | Show only triangles at or above K3 |
| S9 Fill Mode | Faceted (right half of each triangle a quarter darker) / Flat (one colour per triangle) |
| S10 Wireframe | Edges only. With the gate off, edges take the live video colour |
| S11 Detail Split | A triangle with detail under it breaks into four small ones (v1.2.0; Bypass before that) |
| P12 Triangle Size | 8..256 px, with hysteresis |

## v0.2.0 (2026-10-10) — finalization pass

**Hardware contracts:**
- **Blanking gate.** Output is 64/512/512 whenever the aligned avid is low.
  v0.1 drove effect pixels through blanking.
- **No raw video carried deep.** The P12 dry/wet Mix is gone, so there's no
  dry path. Bypass is the SDK 1-cycle passthrough (rollthebones v0.6 fix), and
  wireframe live-video edges read a short tap (`pipe(3)`, 8 px ahead).
  v0.1 carried raw video 10-12 FFs deep, the HD-HDMI green trap.
- **Size hysteresis.** The lattice is anchored at the left edge, so one step of
  cell width moves column k by k px. Pot noise could shake the right side of
  the frame by up to ~240 px. P12 now only moves when it changes by 4 or more
  counts (10-bit).

**Sampling:**
- **8-px area average** per triangle (the C64/rollthebones denoise) replaces
  the single-pixel point sample, which flickers with analog noise.
- **Flat mode samples on the triangle axis** (the cell's right edge). v0.1
  sampled the cell centre, which for ▲ triangles sat inside the neighbouring
  ▽, half a cell left of the ▲.
- **Row-parity banks** (rollthebones scheme). The last line of each row samples
  the next row into the other bank, so a row never reads the bank being
  written. v0.1 showed a 1-px seam of the previous row's colours on every
  row's top line with the grid off. The frame's first active line (row 0's
  sample line) is drawn black. The buffer is one 512 x 32 RAM (Y/U/V packed,
  padded) with `no_rw_check`.
- **Partial right-edge cell.** If the line ends before a cell's window closes,
  the last active pixel is written instead, so the right-edge strip is never
  stale.

**Controls:**
- P12 Mix dropped. **P12 = Triangle Size** (was K1).
- K2 Contrast is always on (it was gated by S8). K3 is a lift with the gate
  off and a threshold with it on (it was gate-only).
- K5 is split from the grid colour, which moved to K1. In v0.1 the duotone
  pair and the grid colour shared K5's top bits, Hue Spin's bottom quarter was
  the identity, and K5 did nothing in Original.
- Hue Spin is a continuous rotation (64 angles) through a 3-multiply complex
  product. Original mode uses the same datapath for saturation. Both reuse the
  three Duotone multipliers via a per-mode operand select.
- Black is 64 (it was 0 / 48).
- The presets were hand-remapped to the new layout and need re-capturing.

**Pipeline:** LATENCY 12 -> 11 (one latency in every mode except S11's
passthrough). The effect is now exactly aligned with the sync (v0.1 was 2 px
early). Every multiply has its own stage. The three colorize products split
operand B hi/lo across two stages (St4a/St4b): as a single-stage 11x12 multiply
it was the HD HDMI critical path (13.7 ns, 9.6 ns of it routing; seeds 1-2
missed).

## Build (v0.2.0, 2026-10-10, router2 via `./build_programs.sh ron triangulator`)

| Config | Seed | Post-route Fmax | LC |
|---|---|---|---|
| HD Analog | 1 | 83.13 MHz | 4572 / 7680 (60%) |
| SD Analog | 1 | 86.41 MHz | 4563 |
| HD HDMI | 1 | 82.01 MHz | 4572 |
| SD HDMI | 1 | 82.39 MHz (Fmin 27) | 4581 |
| HD Dual | 1 | 80.93 MHz | 4585 |
| SD Dual | 1 | 81.02 MHz | 4579 |

(Rebuilt after the defaults capture. The build just before it needed seed 2
on HD Analog: router2 seed spread, not a real deficit.)

4 EBR (one 512x32 buffer); 0 `emulate_transparency` in yosys, so
`no_rw_check` took effect. v0.1 was ~4900 LC with HD Analog closing only on
seed 10 at 74.60 MHz.

## HD encoder pin-skew re-seed (2026-10-11)

Ron's first look at the seed-1 build: "colours weird, horizontal lines
flashing all over". `tools/hdmi_pin_skew.py` put two shipped HD placements in
the danger zone:

| Config | Seed 1 (shipped) | Re-seeded to |
|---|---|---|
| HD HDMI | HSYNC +1.19 ns, but closest data bit **+0.11 ns** | **seed 9**: HSYNC +1.34, data <= -0.72, 81.99 MHz |
| HD Analog | HDMI HSYNC **-0.08 ns** (on the clock edge) | **seed 20**: HDMI HSYNC -1.19, data <= -1.22; analog encoder also clean; 76.38 MHz |
| HD Dual | HSYNC -1.37, closest data bit -0.29 (marginal) | **seed 6**: HSYNC -2.13, data <= -1.11, 87.36 MHz |

Damier's "lines over everything" build had its closest data bit at -0.20 ns.
No HD Analog seed in 1-22 gave a positive HSYNC margin with clean data, so
seed 20 is the negative-side pick. These were hand-installed (icepack of
the screened .asc + `vmprog_pack.py --no-sign`). **`./build_programs.sh`
reverts them to seed 1**, so re-screen after any rebuild. SD configs stay on
seed 1. If the lines persist on the re-seeded build, the next suspect is the
drape row-parity swap: each row replays its sample line's U/V on rows whose
hsync->avid parity may differ.
**HW result (2026-10-11): the re-seeded build looks good.** The lines were
placement skew; no parity fix was needed.

## v1.0.2 (2026-10-17) — resolution scaling

The lattice runs in virtual 1080-line units (stepped per pixel / per field
line from the timing ID in `registers_in(8)`: 1.0 at 1080p, 1.5 at 720p, SD
2.0 across a 1440-wide 4:3 window and 1080/486 per frame line). Triangles keep
their size relative to screen height and stay equilateral on a 4:3 screen.
Before, they were 1.5x too big at 720p and 2:1 tall at SD (the "Watch on first
flash" interlace item below is now fixed).

- X: a Q.1 accumulator; a cell wraps at `la >= 2Wc - step`.
- Y: each field line's Q4.8 step runs its integer part as UNIT steps after the
  h edge. The sample line is the first line at/after `H - ceil(step)`; at
  1080p that is the last line, H-1.
- Line widths are virtual units, clamped so SD/720p sampling can't skip an
  edge:
  - the diagonal band is at least 2;
  - a horizontal edge whose two half-bands (wt + wb) are narrower than one
    field-line step is drawn as each row's first line, exactly one line.
    At 480i that is every width; at 720p, Thin only.
- The denoise window is counted in REAL pixels: 8 at 1080, 4 at 720p/SD
  (the smallest cell is 4-5 px wide there).
- 1080p is bit-identical at the test settings (diff1080 = 0).

Build: `./build_programs.sh ron triangulator` (router2), then the HD seeds were
re-screened with `tools/hdmi_pin_skew.py` and hand-installed with
`vmprog_pack.py --no-sign`.
- Screen size: HD HDMI 31 seeds, HD Analog 47, HD Dual 12.
- Netlist JSONs: `make` into a scratch BUILD_ROOT. Re-routing seed 1
  reproduced the builder's .bin byte-exact.
- HD HDMI has no positive-side seed with clean data in 1-32, so it takes the
  negative side.

| Config | Seed | Fmax | Skew (ns) |
|---|---|---|---|
| HD Analog | **43** | 78.65 | HDMI HSYNC −1.14, data ≤ −1.13; analog HSYNC −0.96, data ≤ −1.69 |
| SD Analog | 1 | 80.35 | |
| HD HDMI | **31** | 86.48 | HSYNC −1.16, data ≤ −0.62 |
| SD HDMI | 1 | 77.25 | |
| HD Dual | **9** | 81.27 | HDMI HSYNC −2.79, data ≤ −1.45 |
| SD Dual | 1 | 78.11 | |

4680-4740 LC (61-62%), 4 EBR. A plain rebuild reverts the HD configs to
seed 1/2: re-screen after any rebuild. Not flashed.

## Defaults (HW-captured 2026-10-10)

Captured from the device with `./capture_preset.sh --defaults`: K2 Contrast
1023, K3 Luma Level 126, K5 1023 (Original = max saturation), K6 Bold, S9
Flat, P12 95 (~31 px). The rest are unchanged (K1 Black, K4 Original, S7 Grid
on). K6's default label is index 2, and the firmware loads labelled defaults
as the raw INDEX, so the K6 decode treats raw < 4 as the label index (the
edgelab fix).

## Watch on first flash

- Lattice alignment, grid thickness (H vs diagonal), and the U/V-swapped hues
  of the posterize/duotone palettes (not HW-verified; the grid palette is).
- Thin coloured grid lines on HD: per-line U/V swap lines (aurora; fix =
  generated avid) or one-axis chroma on 1-2 px strokes (revenant/bishop 4:2:2
  pair averaging).
- Triangles are ~2x too tall on interlaced sources (the row counter counts
  field lines). This is the SD/1080i follow-up.
