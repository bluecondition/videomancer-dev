# Crystallite — a nearest-point search drawn as glass, cracks and facets

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **One tone per plate** (`crystallite.vhd`, p_beam, w_* and m_bk): the camera map is two banks of 64 x 64 x 4. One is written while the other
  is shown; they change places once per field in the vblank zone (s_zgo). On every line up to a cell row's centre and at every 8-pixel average up
  to a cell's centre the cell is written again, so the last write is the one at the centre. Cells whose centre lies off the screen take the
  nearest average inside it: the row before on the field's first lines, the column before on each line's first average, one more write at the line's
  end. The plates follow the picture one field later.
- **Colours stay with the plates** (wash fold, p_wh): the wash across the screen has a fixed scale (x 4, the default's), and five bits of the
  plate's random number (up to four hue steps) are added, so plates change hue one after another, not all in one field
  (with three or four bits the great plates at P12 0 all had one colour). Rings (Cones) and echo lines
  (Shatter) have a fixed spacing. Both followed 2^(size octave) before and jumped at P12 25, 49, 74 and 99 %, also at rest through the breathing.
- **K2 Jitter fills its travel** (zone counts 48 .. 60): A = limit x (K2 + 1) / 1024, limit = 0.55 - 2 B, or 112 / 1024 in Offset. It was
  min(0.547 K2, limit). K2 1023 is what it was; preset Honeycomb moved from K2 230 to 1023 for the same look.
- **S9 Halo is a share of the plate** (c_hg, y2a_hp): the glow's slope follows 1 / S (one more exp2 law, floor 18), 32 px wide at the default
  size as before, 10 px at P12 100 %. A dither of half a step (pixel and line parity) hides the terraces the wide glow would show in great plates.
- **Plates stop below the lines** (C_CAMC): in Ember the camera level is 12 m up to m = 4 as before, then 6 m + 24, so white ends at 114 (it was
  clipped at 127, above the line's 120). The work order's 8 m would have darkened the middle tones by a third too. Glaze is unchanged.
- **Outer columns** (FIR, s_gav_sr): the first and the last pixel are their own neighbours in the [1 2 1]; they were a quarter too dark.
- **Same speed in every format** (tk_n, s_tk): all clocks count eighths of the 1080p30 step (4 at 60 fields, 5 at 50, 8 at 30, 10 at 24 / 25).
  1080p30 is the reference. Times at the default: orbits 14 and 28 s, breathing 54 s, light 80 s a turn, wash 90 s, rings 12 s.
- Old against new at 1080p30 on black: power-up d 32, Neon Shatter 34, Basalt 42, Enamel 10, Bevel Tiles 70 (the plates' own hue steps), Facet Gems 90 and
  Cone Field 88 (the Halo too), Honeycomb the same figure. The shapes are the same in all of them.
- Size 6,954 cells, 27 RAM. Seed 1: HD Analog 84.1 MHz, HD HDMI 86.3, HD Dual 77.7. Latency check PASS, 48.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 84.08, SD Analog 84.43, HD HDMI 86.32, SD HDMI 89.68, HD Dual 77.72, SD Dual 79.67, HD Standalone 83.69, SD Standalone 84.98; HD HDMI HSYNC -2.13 ns.

**v0.1.1 built 2026-11-28, NOT flashed.** Tenbit 6. All six configs closed at the full 74.25 MHz clock with router2, every one on seed 1; 7,229–7,241 LC (94 %), 23 EBR; `out/rev_b/ron/tenbit/crystallite.vmprog`. v0.1.0 (2026-11-26) is superseded.

## v0.1.1 (the orchestrator's review of v0.1.0)
- **Camera:** K6 now cross-fades each plate's VALUE from its hashed tone (0 %) to the camera level held for that
  plate (100 % = 15/16 camera). The camera level is floor + 12·max(m − 2, 0) from the 4-bit map value m (Glaze
  floor 36, Ember 12: a black picture gives dark glass, a light one the bright end). The plate's own random hue step
  fades with K6 too, so only the broad wash family is left at 100 %. The bear reads as a dark head with ears inside a
  light surround (camera.png, model). 0 % is exactly the black-input picture.
- **S8 Offset** now also caps the jitter at 0.11 cell, so the hexagonal honeycomb reads plainly.
- **S9 is now Halo: Off / On.** On is a full-strength 32-px glow of the line colour into every plate: glowing
  pillows in Ember, shaded tiles in Glaze. The Nest inset tube (v0.1.0's S9 Two) is always on, so the default frame
  keeps its double tube.
- **Thin lines:** the line coverage takes a causal vertical [1 2 1] down the two lines above (two 2048 × 4 line
  buffers), in 32nds, so no feature is one row tall. The requested check now finds 0 hard one-row runs ≥ 24 px:
  every Mode and every switch alone, each at P12 0 / 59 / 100 %, two fields each (78 frames). The full 384-frame
  sweep finds 1 (27 px, Inlay + Manhattan + Glaze at P12 0).
- **To fit and close timing** (the first v0.1.1 pack was 7,471 LC and 70 MHz):
  - the camera-map write waits out the one clock whose read is consumed, so `no_rw_check` replaces the
    read-during-write emulation;
  - the per-field exp2 laws share one exponent adder (operands set up one zone count earlier, decoded from the low
    bits) and one pan subtractor;
  - the X2 and Y1 stages are single again, and the two output pads are gone (C_LAT 48 → 44);
  - the cross-fade is a single multiply, Bh + (Bc − Bh)·k/16;
  - Shatter and Cones share one barrel shifter;
  - the Nest inset is the min of two clips.
  The picture is unchanged by these: the RTL matches the model bit-exactly.

A Voronoi diagram of drifting hashed points, searched per pixel (nearest and second nearest point, Euclid or
Manhattan), drawn as plates, cracks and facets in eight Modes, with the camera entering every plate at its own
cell as a stained-glass mosaic. The default frame is Glass in the Ember palette: dark tinted plates in neon
outlines (each crack a glowing tube with an inset second tube), the colours drifting in broad hue families
across the screen while the points orbit and the plates rearrange.

## The machine
- **Per field** (vblank zone; every law through one exp2 ROM and one shifter, Q8 log constants, no multiplier):
  - cell size S = 2^(lgs/256) virtual px, lgs = 2304 − (P12 + P12/64) ± 2 % breathing (54 s): 512 px at P12 0,
    ~30 px at P12 100 %;
  - grain: K3 adds up to ±1.6 octaves to one axis's log step (×3 stretch, ±8 deadband);
  - Offset lattice: odd rows shifted half a cell, the row step shortened by 2^(−53/256) (hexagonal rows);
  - jitter A = (0.55 − 2B)·(K2 + 1)/1024 (Offset: 112/1024 in place of 0.55 − 2B) and orbit amplitude B = K5/8 (Q10 cell), written as two 256-entry
    tables TA[h] = A·(h − 128)/256 and TB[t] = B·(t − 128)/128 into four EBR copies (zone count 220);
  - two orbit clocks (+48 + 2B and +28 + B per 1080p30 field: 14 / 28 s per orbit at the default, 7 / 14 s at Drift
    100 %), read in quadrature by each point's two coordinates;
  - line half-width hw (K4), Nest inset distance 3 hw + 24, Cells core radius, D normaliser (Manhattan half),
    light angle (80 s per turn), wash phase (90 s), ring phase (12 s), pan (1/120 cell per second);
  - the Offset jitter cap; K6's camera share k (0..15 sixteenths).
- **Per line**: the V DDA gives the cell row and sub-row; stream A is the line's own row, stream B the nearer
  neighbour row (with the Offset half-cell shift by row parity); a flag marks the line through each row's centre
  (where the camera map is written).
- **Per sample** (every 4th pixel, 4 clocks, ONE hash unit and ONE distance lane):
  - 4 candidates = 2 columns (the sample's cell, the neighbour toward the pixel's half) × 2 rows (A, B);
  - cell (i, j) → 32-bit hash, `a = (j<<16 | i) + (j<<8) + (i<<21)`, then three add / xor-shift rounds
    (worst neighbour correlation 0.014) → point = cell centre + TA[hash bytes] + TB[tri(phase + clock)] (Q10);
  - key = Euclid dx² + dy² or Manhattan (|dx| + |dy|)² (the metric mux sits before the one squarer; 14-bit
    saturating, Q10 cell²);
  - a sequential top-2 merge → F1², F2², the winner and the second cell;
  - crack distance D = (F2² − F1²) · S · 75 / 2^14 (Q3 virtual px, saturating at 1023) by a 4-step serial
    shift-add. D is linear across a Voronoi edge, so it interpolates exactly between samples and every line has
    a constant width along its edge;
  - the camera map read at the winner's cell, and the winner's wash indices;
  - the plate value Bh + (Bc − Bh)·k/16: the hashed tone Bh (tone + wash) cross-faded to the camera level Bc, and the
    plate's hue step faded by (16 − k)/16.
- **Per pixel** (stages 31–45):
  - D interpolated between samples s and s + 1: the same winner → linear; the two winners facing each other
    across one boundary → signed linear (the crack where it crosses 0); otherwise the nearer sample held;
  - line coverage with a 2-px ramp each side, a 16-px halo, the S9 halo (a third of the cell size), the Nest inset tube, Shatter
    echoes (a soft tent per period of D, fading out by 64 px), the facet shade (a hashed per-plate tilt against the
    turning light), cone rings of D, the Cells nucleus ramp, the plate value (+ the Glaze dome);
  - the line coverage's vertical [1 2 1] with the two lines above (0..32);
  - the Mode as a recipe → level 0..127 and hue → the palette ROM (2 palettes × 16 hues × 32 levels, a 2-pixel
    dither of half a level);
  - output: [1 2 1]/4 on Y, U and V (cancels the dither exactly), luma ×13/16 (the palette is pre-scaled
    16/13, so white sits at ~768), blanking gate.
- **Stored**: feeder tables 4 × 256 × 16, camera map 2 × 64 × 64 × 4 (two banks, cell space), palette 1024 × 32, exp2 ROM
  256 × 16, the avid / sample-phase ring and the sync ring 256 × 4 each, the coverage of the two lines above
  2 × 2048 × 4: 27 EBR.

## What it draws
- **Glass** — plates in their value (hashed tone ↔ camera), outlined by the line (Ember: glowing neon tubes with a
  halo).
- **Cracks** — a dark ground (8 + plate value / 4: the camera glows dimly in it) crossed by bright glowing cracks.
- **Facets** — every plate shaded by a hashed tilt against a slowly turning light: a cut-gem mosaic.
- **Cones** — concentric rings of D in every plate, moving outward (12 s).
- **Cells** — membranes (the halo ramp) around a bright or dark nucleus, no lines.
- **Plates** — bevelled tiles (shade × halo at the edges), dark grout.
- **Inlay** — half the plates (hash parity) a solid inlay material (Glaze sage, Ember violet), the other half
  glass carrying the camera; bright metal lines.
- **Shatter** — a dark ground with neon crack lines and echo lines parallel to them, moving outward.

## Controls
| Control | What it does | Range |
|---|---|---|
| K1 Mode | Glass / Cracks / Facets / Cones / Cells / Plates / Inlay / Shatter | 8 zones, ±8-count hysteresis, both ends exempt |
| K2 Jitter | how far the points sit off the square grid | 0 = a perfect grid .. 100 % = the most perturbed that Drift (see K5) and Offset allow; the whole travel is live |
| K3 Grain | stretches one axis | −100 = tall columns (basalt) .. 0 = square .. +100 = wide rows; ×3 at the ends |
| K4 Line | the line width | 2 .. 18 virtual px; at 100 % the plates shrink to islands |
| K5 Drift | orbit amplitude and speed of every point | 0 = still .. 100 % = 0.12-cell orbits at 7 / 14 s; above ~0 it also caps the jitter (A ≤ 0.55 − 2B), so the lattice gets more regular as it churns |
| K6 Camera | cross-fades every plate's value from its hashed tone to the camera at its own cell (and the plate's hue step to the wash family) | 0 = hashed tones only (exactly the black-input picture) .. 100 % (default) = the camera's value |
| S7 Metric | Euclid / Manhattan | polygons / stepped, diamond-cornered plates |
| S8 Lattice | Square / Offset | Offset: odd rows shifted half a cell and compressed, the jitter capped at 0.11 cell: a plain honeycomb |
| S9 Halo | Off (default) / On | On: a full-strength glow of the line colour into every plate, a third of the cell size wide (Ember pillows, Glaze shaded tiles) |
| S10 Palette | Glaze / Ember (default) | ceramic glazes with umber lead / neon on near-black |
| S11 Source | Video / Osc | Osc = a moving triangle lattice in place of the camera |
| P12 Shatter | cell size, the headline control | 0 = a handful of great plates .. 100 % = fine grain (~30 virtual px); default 59 % |

## Video
The camera luma ((Y >> 2) − 16) is tapped at the input and summed over 8-pixel blocks; each cell's slot of a 64 × 64 × 4 CELL-space map takes the block sum / 128 at the cell's centre (the
last write up to it). One bank of the map is written while the other is shown. Every sample reads the map at its winner's cell (m), and the plate value cross-fades from the
hashed tone to the camera level (Glaze 36 + 12·max(m − 2, 0), Ember a table that ends below the lines) by K6. So each plate carries one camera value: a
stained-glass mosaic of the picture's light and dark. The camera never moves a point, a threshold or a
coordinate. **Osc** substitutes a moving triangle lattice (the sum of an x and a y triangle wave, about three
cycles across and two down, drifting).

## Engine
- **Latency** C_LAT = 44 (`processing_delay_clks = 48` with the four clocks HSYNC and VSYNC wait), the same in every Mode and switch state; the syncs ride a
  256 × 4 block-RAM ring, the generated avid and the sample phase a second ring, then a fabric shift register.
- **Per sample** (4 clocks): candidate pipeline C0–C12 — C0 the candidate cell, C1 the hash input (the j terms
  prepared per line, so one adder), C2–C4 the three hash rounds, C5 the table addresses, C6 the fabric copies of the
  four table reads, C7 the point, C8 the offsets, C9 |dx|, |dy| and the metric's operands, C10 six 5 × 5 squarer
  partial products, C11 the key (two adder levels), C12 the running top two. Post: the D product on a 4-step serial
  shift-add (partial product registered, accumulated one clock later), the plate value over four phases (Bh;
  floor − Bh and m − 2; Bc − Bh; (Bc − Bh)·k and the hue fade), the wash fold, the sample bundle (tone bits,
  sector, plate value, wash, D) loaded at T + 24 with the interpolation's case and target.
- **Per pixel** (stages 31–45): X1 / X2 the interpolation, Y1 the terms (per-field constants registered), Y2a /
  Y2b the recipe, the clip and the coverage's vertical [1 2 1], Y3a / Y3b the line lerp in 32nds as two 7 × 6
  products and a sum, the dither and palette address, the palette ROM, a fabric copy, the black-off, the [1 2 1]
  FIR, the luma scale, the gate.
- **Word widths**: U / V DDAs 32 bits (12-bit cell index, 10-bit fraction), points and offsets Q10 cell, keys 14
  bits, D 10 bits (Q3 virtual px), plate and line levels 0..127 (9-bit working), hue 4 bits, palette words 32 bits.
- **Multipliers**: none per field (every law is an exp2 lookup with a Q8 log constant through one shifter); per
  sample the six 5 × 5 squarer partial products, the 4-step serial D and the 10 × 5 cross-fade product; per pixel
  the 8 × 5 bevel product and the two 7 × 6 lerp products. No DSPs.
- **Memories** (27 EBR): feeder tables 4 × (256 × 16, `no_rw_check`), camera map 2 × 4096 × 4 (`no_rw_check`: the bank being written is
  never the one being read), palette ROM 1024 × 32, exp2 ROM 256 × 16, two 256 × 4 rings
  (`no_rw_check`), two coverage line buffers 2048 × 4 (`no_rw_check`: written three pixels behind the read).

## Resolution
Virtual-1080 coordinates throughout: cells, lines and halos are sized to screen height, so 720p and 1080p show
the same picture, and SD shows the same picture cropped to 4:3 (fewer columns, the same cell size relative to
the height). Differences, plainly:
- **SD (480i / 576i)**: the lines (2–18 virtual px) and their 2-px anti-aliasing ramps are much thinner than a
  field line (one 480i field line ≈ 4.5 virtual px), so thin lines alias into dashes and stair-steps,
  especially the Nest inset and Shatter echoes, and P12 near 100 % (~13 SD px cells) turns to noise. Raise K4
  for SD. (The coverage's vertical [1 2 1] works on field lines there, so it softens SD lines a little more.)
- **720p**: the 2-px ramps are 1.3 px; the picture is otherwise identical.
- RTL checked at NTSC (`--video-mode ntsc`) and 1080i5994: both show the same picture as 720p / 1080p (the tester
  stacks the two fields; each is the whole picture at half height). NTSC shows the 4:3 crop and the line aliasing
  described above.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router1 seed 26 (HSYNC +1.73 ns, data <= -1.30 ns, 84.41 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh crystallite router1 26 hd_hdmi. Screen data: .heirloom_work/rb_crystallite/skew/.
- **Higher-margin HD Analog / HD Dual placements (orchestrator, after the build).** The builder's router2 seed 1 closed HD Analog at 76.06 MHz and HD Dual at 74.35 MHz (0.1 MHz margin). From the pin-skew screen, installed HD Dual = router1 seed 2 (93.74 MHz, HDMI HSYNC -1.43 ns, data <= -0.87 ns) and HD Analog = router1 seed 3 (83.18 MHz, -0.98 / <= -1.23 ns). A plain rebuild gives the builder's placements again: re-run .heirloom_work/skew_tools/install.sh crystallite router1 2 hd_dual and ... router1 3 hd_analog (and router1 26 hd_hdmi).
- **Build** (`./build_set.sh tenbit crystallite`, through `.kinetic_work/tools/build_queue.sh`, router2,
  MAKE_TIMEOUT 900, 2026-11-29). The Fmax figures are the builder's, taken from the LAST post-route
  "Max frequency" line, and its pass test requires that line to pass:

  | Config | Seed | Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | 1 | 76.06 | 7,229 |
  | SD Analog | 1 | 77.41 | 7,234 |
  | HD HDMI | 1 | 76.09 | 7,234 |
  | SD HDMI | 1 | 70.57 | 7,233 |
  | HD Dual | 1 | 74.35 (thin margin) | 7,232 |
  | SD Dual | 1 | 73.98 | 7,241 |

  - 23 / 32 EBR. iceunpack OK ×6.
  - scan.py: 0 sites. TOML pre-check: OK (8 presets; S9 relabelled Halo Off / On).
  - v0.1.0 needed seeds 2 (HD HDMI) and 3 (SD HDMI); v0.1.1 needed none.
  - dupin (v0.1.0 netlist): one LUT with duplicate inputs, `pr_f3 = (pr_df >> 1) + (pr_df >> 2)` (a sign-extended
    self-add). It is still present and harmless for router2. Rewrite it on the magnitude before any router1
    rebuild.
- **Timing history.**
  - v0.1.0's first build reached only 47 MHz. The pipeline splits listed in v0.1.0 closed it at 78–86 MHz.
  - v0.1.1 first packed at 7,471 LC and 70 MHz, failing on routing congestion. The fit work listed under v0.1.1
    above brought it to 7,229 LC and 76 MHz.
- **Checks (v0.1.1, GHDL 720p60, decimation 1):**
  - The default frame (black input, TOML defaults) is bit-exact with imodel.py: 0 of 921,600 pixels differ.
  - A K6 50 % + S8 Offset + S9 Halo frame (the cross-fade, the jitter cap and the halo) is also bit-exact: 0
    pixels differ.
  - The RTL bear frame (`sims/v11_bear.png`, `bear_rtl.png`) matches the model's camera mosaic in structure: a dark
    head-and-shoulders mass and dark ear plates in a light surround. The model's camera input is an approximation,
    so this one is compared by eye.
  - v0.1.0's renders (each switch, P12 ends, K1 1023, NTSC, 1080i, motion, 1080p) were not re-run. The changed
    paths are covered by the two bit-exact frames above.
  - Start-up (seen in v0.1.0): in the first ~3 fields after load the camera map is still filling, and one cell row of
    the camera / Osc mosaic can read dark.
- Leftover (harmless, synthesised away): unused signals (`p_d`, `x1_ds`, `x1_fr`, `x2a_*`, `ya_*`, `p_ca`, `p_cb`,
  `p_cam`, `p_bc`) and the helper `f_norm` remain declared in the VHDL.

## Cut / deviations
The spec's engine (sized on paper) measured 179 % of the chip in the first synthesis; the cut order went as
follows, with the machine kept (eight Modes, four switches, P12, the camera, anti-aliased edges):
- **Search window 2 × 2, not 3 × 3**, with the jitter capped at A ≤ 0.55 − 2B (Drift). Verified in winexp3.py: no
  F1 misses and no F2 misses within four line widths of a crack. K2 at 100 % is a strongly perturbed grid, not
  fully random points.
- **One hash unit and one distance lane**, time-shared over the 4 clocks of a sample (every 4th pixel), with D
  interpolated per pixel. D is linear across an edge, so the interpolation is exact on edges, and vertices hold
  the nearer sample.
- **The second generation (S9's sub-shards) dropped**: an inset outline is drawn inside every plate instead (always
  on since v0.1.1; S9 became Halo).
- **F1 dropped**: Cones are rings of D (the distance to the crack, not to the point), and the Cells nucleus is a D
  threshold.
- **Facets** shade each plate by a hashed tilt, not by the winner-to-second direction.
- **D is normalised by a per-field constant** (S × 75 / 2^14), not per edge, so line width varies from edge to
  edge (edges between far-apart points are thinner). Manhattan uses half the constant. Since v0.1.1 the coverage's
  vertical [1 2 1] removes the one-row lines this caused (see v0.1.1 above).
- **Camera held per cell**: one 4-bit, 8-px block average per cell in a 64 × 64 cell-space map, so the camera is
  a stained-glass mosaic of plate values, never a per-pixel image. Picture content that differs mainly in hue
  rather than luma (the selfie's coloured figures on a grey ground) separates only partly.
- **P12's finest cell is ~30 virtual px** (the spec asked ~16), which keeps the map at ≤ 64 columns.
- **Shatter** draws echo lines of D, not a fractal re-crack.
- **Shell**: the output conditioning is the plain FIR form ([1 2 1]/4 on Y, U, V and luma 13/16); one shared
  glide; the vmix-style mixer is gone.
- **Two orbit clocks**, not one per point (the points' phases are hashed).
