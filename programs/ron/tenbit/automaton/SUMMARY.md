# Automaton: one-dimensional cellular automata, scrolling forever

**v0.1.1 built 2026-11-29, not flashed** (v0.1.1 = the orchestrator's review round: camera halftone, no empty pictures, new Reversible list, start-up fill; see "v0.1.1" under Status). Tenbit 4. The screen is the space-time diagram of a 1-D cellular automaton:
x is space, down is time, one generation per cell row. The diagram scrolls up through the screen and never restarts.
Eight rule families, eight rules each, alloyed between neighbours. Seeds sit at golden-ratio positions, and a renewal
light cone restarts the central fractal about once per screen height. Cells are coloured by state and by how long they
have held it. Presets are hand-written placeholders.

## The machine

- **Stored (20 EBR).**
  - Two 1024 x 8 line stores, ping-pong by cell-row parity: the row above and the current row, one word per cell
    {state 2, camera pick 1, age 4, camera side 1}.
  - A 1024 x 8 seed store carries row 1 of this field to the top of the next.
  - A 1024 x 8 rank RAM holds each cell's golden-ratio seed rank, rebuilt every field.
  - The rule ROM, 4096 x 2: mode 3, rule 3, then the left, centre and right states, 2 bits each.
  - The palette ROM, 256 x 32: palette x colour state x age index.
  - An exp2 ROM (256 x 16) and the camera's cell store (256 x 16).
  - Delay rings: chroma box, syncs, avid, cell coverage, and one carrying the row-above word and three flags from
    stage 4 to stage 11.
- **Per pixel (pipeline stages 1 .. 24).**
  - A cell DDA in Q8 virtual px walks the row. Any cell size works, and the edges are coverage-blended. At a
    boundary pixel the old cell's share is carried as lam / 16.
  - On the first scan line of a cell row (the generation line), each cell's next state comes from the rule ROM.
    - The address is the row above's (left, centre, right), taken from a streaming 3-cell window. On the right half
      under Mirror, left and right are swapped.
    - The rule index is the K2 position, plus one where a 16-bit cell hash of (cell, generation) falls below the
      alloy fraction. Alloy mode adds a diagonal band bit.
    - The result is then cleared where the renewal front passes (and on the Wall columns).
    - It is overwritten where a seed fires: the cell's rank is below the P12 count and its phase falls in this
      generation's window. On the renewal generation (t = 0) the cone centre(s) always fire, and during the first
      epoch after power-up or a Mode change the 32 lowest-rank cells fire too (start-up seeding). At high P12 it is
      also randomised along the cone's inner edge.
    - Then it is aged: age = age + 1 (saturating at 15) if the state held, else 0. The word is written back to the
      current bank and, on row 1 of a scrolling field, to the seed store.
  - The other scan lines of the row re-read the bank.
  - The shown state is the stored state, or the camera's tonal end where the camera halftone picks the cell (see
    Video).
  - The colour is palette[state][age index]:
    - live cells: age x K5 / 1024, heating toward white-hot;
    - dead cells: age x (64 x 16384 / K5) / 1024, an afterglow tail about 15 K5 generations long.
  - Contour draws the boundaries instead: live / dead boundaries in the lineage-coloured families (Elementary,
    Percolate, Alloy), boundaries between unlike colour states in the others. Strokes are 2 virtual px vertical
    against the left cell and 2 lines horizontal against the row above; interiors take a dim afterglow step per
    colour state (dead cells the ground).
- **Per line (blank before the line, about 36 clocks).**
  - The virtual-1080 row accumulator (+ys per line, a new row at cv8), row parity, generation, epoch phase t, and
    the skew offset (Q8 cells, -sg per row).
  - The seed window for this generation.
  - The DDA start: CW - frac x CW on one serial multiplier, and on the same multiplier the row hash g x 0x6D2B.
  - Two priming reads that fill the neighbourhood window before the first pixel.
- **Per field (vblank zone, "no avid for 1024 clocks").**
  - A shared glide (K2 .. K6, P12; 1/8 of the gap per field).
  - The K1 zone latch with end exceptions; a Mode change clears the row and restarts with one renewal.
  - One 18 x 17 serial multiplier (28-bit accumulator) over its slots:
    - the cell count N = 960 x 2^-e (720 at SD);
    - the cell width at 720p;
    - the scroll step, 0.4 rows per field;
    - the K2 position and its plateau ramp;
    - the wall columns at the thirds;
    - the seed count 1 + (N/4) P^2.5, plus the (mode, rule)'s minimum N >> base;
    - the golden step 0.618 x ring;
    - the epoch phase base.
  - One serial divider, used three times: 65536 / EP (the epoch phase step), the camera mean (cell-state sum /
    cells), and 16384 / K5 (the dead-tail gain).
  - The seed-rank sweep: clear 1024 entries, walk the golden sequence 255 steps forward from the ring centre (the
    quarter point under Mirror), then walk back writing rank i at P_i, so a revisited cell keeps its smallest rank.
  - The scroll for the next field (phase, generation, epoch, skew origin).
- **Scroll.** The phase ph (Q8 virtual lines) gains 0.4 cell rows each field. When it crosses a row, the stored row
  becomes row 1 of this field (one generation on) and the picture moves up continuously. The diagram is recomputed
  from the stored row every field. With nothing changing, the result is a pure scroll.
- **Renewal light cone.** Every EP = N/2 + 8 generations, the centre seed fires and a 2-cell dead V front sweeps
  outward at the speed of light (|x - c| = t + 1, t + 2). The new fractal grows in a clean window carved into the old
  diagram, and the seam is the automaton's own 45-degree geometry. Under Wall, each of the three chambers has its own
  renewal centre (at its middle) and cone, so no chamber is ever dead.

## What it draws

At the defaults (Elementary, rule 182, 4 seeds, cells about 4.3 virtual px, 443 across at HD), the screen is a cascade of nested
Sierpinski triangles with solid, glowing interiors: hot pink with a white-hot core, amber and cyan. The colour follows
each seed's lineage, so colliding cones keep their own colours. A large central cone grows out of the top. Older cones
from earlier renewals and from the golden-ratio seeds fill the rest of the frame. Fine triangle lattices sit along every
edge, and soft afterglow trails hang below every edge that dies. At least three scales show at once: the screen-wide
cones, the nested triangles inside them, and the 2-4 px cell lattice.

Motion at the defaults:
- From power-up the frame is full on the first field (start-up seeding), settling into the normal seeding after the
  first epoch (about 10 s).
- The whole diagram scrolls upward continuously, 24 generations a second, so a new screen height of history arrives
  about every 10 s.
- The renewal cone opens out of the top-centre about once per screen height.
- Seeds re-fire on their own phases.
- The cones lean back and forth slightly (skew sway, 23 s).

## Controls

| Control | What it does and its range |
|---|---|
| K1 Mode | eight rule families, each a list of eight tables (tame .. wild): **Elementary** (182, 126, 90, 18, 150, 54, 110, 30, with lineage colours) / **Totalistic** (3-colour codes 1635, 2159, 1676, 237, 1365, 2049, 1020, 777) / **Cyclic** (cyclic CA with 4, 3 and 5 states on two-sided, three-sided and one-sided neighbourhoods: travelling chevron walls) / **Reversible** (second order 150R, 105R, 106R, 30R, 214R, 62R, 110R, 73R: symmetric diamond crystals at the default) / **Percolate** (directed percolation; a live cell is born from live parents with probability set by K2: branching lightning) / **Traffic** (184, a 4-state exclusion rule, annihilating and ballistic two-species particles, 226; a particle row re-fed every 8 generations: dense lanes and jams) / **Pascal** (sums mod 4, 3, 2 and weighted sums: multi-colour Pascal-triangle fractals) / **Alloy** (150, 90, 30, 110, 54, 18, 126, 73: two neighbouring elementary rules in diagonal bands of 32 cells). Equal eighths with hysteresis; 0 and 1023 select Elementary and Alloy |
| K2 Rule | which rule of the family. Each rule is held over the middle 40 % of its eighth and alloyed with the next over the rest (each cell takes the next rule where its hash falls below the fraction), so density and style change gradually. The exact cells re-roll while it turns. Percolate: the birth probability, 0.72 .. 0.97 (dying out .. critical branching .. dense) |
| K3 Cell | cell size 2 .. 16 virtual px, exponential (960 .. 120 cells across at HD). It works as a zoom into the top of the diagram; the ring is resized, so the edges re-roll while it turns |
| K4 Skew | each generation shifted by up to +-0.98 cell (+-8 deadband): the light cones lean left .. upright (centre) .. right. A display-side shear with coverage-blended edges |
| K5 Age | colour by age: 0 = flat state colours; rising, the afterglow tail behind every dying edge lengthens (to about 15 generations) and long-lived cells heat toward white-hot |
| K6 Camera | the depth of the camera halftone: 0 = exactly the black-input picture; rising, a growing share of cells is drawn at the camera's tonal end, in proportion to how far the (AC-coupled) luma is from the picture's mean; 100 % = 3x the deviation, so strong highlights and shadows are solid and greys a matching density. Visible from about 15 % |
| S7 Render | **Cells** (flat crisp cells) / **Contour** (only the boundaries, as 2-px lines; interiors a dim tint of their colour: the diagram as line art) |
| S8 Mirror | **Off** (one centred renewal cone) / **On** (the right half runs the mirrored rule and the seeds are folded: two symmetric cones from the quarter points collide at the centre, giving perfectly symmetric totems) |
| S9 Edge | **Wrap** (the row is a ring) / **Wall** (dead cells at the screen edges and two dead wall columns at the thirds: three chambers, each with its own renewal cone, whose structures reflect off the walls) |
| S10 Palette | **Signal** (dark navy ground; amber, cyan and hot pink states; age toward white-hot; navy afterglow) / **Litho** (warm paper, blue and red inks and their violet overprint; fresh ink dense, settling lighter; a slate afterglow) |
| S11 Source | **Video** / **Osc** |
| P12 Seeds | seeds fed to the diagram, at golden-ratio positions that never move: 0 % = the fewest seeds that still fill the frame in this Mode and rule (one seed, the renewal cone, where a cone spreads over the screen; a sparse row of N/4 .. N/64 seeds where structures do not spread, e.g. Traffic, Cyclic, Percolate, Pascal mod 3); rising, more seeds appear one at a time (1 + N/4 x p^2.5); above 75 % random states are injected along the renewal cone's edge, up to every cell of it at 100 %: full turbulence, the climax |

## Video

- **Where the camera enters.** Camera luma, as (Y >> 2) - 16, is averaged over 8-px cells. It is slewed down the
  screen (one pole: 1/16 per line at HD, 1/4 at 480i, 1/8 at 576i and progressive SD; a 12-bit state per cell in block
  RAM), then across by two one-pole filters (1/8 per px).
- **Depth.** Per pixel, depth = min(255, 3 |luma - mean|), where mean is the previous field's average camera level
  (AC-coupled); the side is whether the luma is above the mean. Per cell, the depth's top 4 bits are scaled by K6's
  top 4 bits (a 4 x 4 product, in sixteenths).
- **The halftone.** Per CA cell on the generation line, the cell is picked where its hash (a function of the cell and
  its generation, so the dither travels with the cell as the diagram scrolls and never swims) falls below the scaled depth
  (16 levels). Picked cells are drawn at the camera's tonal end:
  - bright side: a dead cell becomes state 3 at the bright end of its ramp (live cells stay);
  - dark side: a live cell drops to the ground.
  On Litho the sides are reversed (paper is the light end). The pick is stored with the cell for the rest of its row.
  Greys become a density of picked cells: a halftone made of the automaton's own cells, which carries real tone at
  the default cell size.
- **The automaton itself is untouched.** It scrolls cleanly through the subject. Measured in the proto: letting the
  camera choose the evolving rule changed 23-45 % of all shown cells every field (every contour flip re-rolls its
  light cone: boiling noise below the subject). The view pick changes only cells whose dither threshold the moving
  diagram carries across the picture's tones.
- **How the subject reads.** With bear.png at K6 100 % the bear is recognisable: head outline, both ears, eyes and
  the dark nose and mouth are dense dark halftone, and the bright rock around it lightens. K6 0 / 25 / 50 / 100 % is a
  smooth series (camera.png). With selfie.jpg the four bear figures and their heads read as halftone shapes.
- **Osc.** The shell's drifting triangle lattice, retuned to about two lobes across, feeds the same path at twice
  the camera's level.

## Engine

- **Latency.** C_LAT = processing_delay_clks = 32 in every mode and switch state. The pixel path is 24 stages; the
  output conditioning puts the output register at stage 29, and the chroma box centre lags its input by 4 px. The
  syncs come through a block-RAM ring (C_LAT - 2), and the late avid taps through a second ring.
- **Generated avid; virtual 1080.** The avid is generated with a parity-locked start and a field-latched width.
  Coordinates are virtual-1080, from the timing ID.
- **Word widths.**
  - Cell DDA: Q8 virtual px (14 bits).
  - Skew offset: Q8 cells (19 bits).
  - Row accumulator: Q8 virtual lines (14 bits).
  - Generation: 16 bits. Epoch phase: 9 bits.
  - Cell hash: 16 bits (three shift / xor / add rounds, h / v / diagonal correlations < 0.04).
  - Age: 4 bits.
- **Multipliers.** No pixel multipliers. The coverage blend on luma is two shift-add partial sums of a 4-bit
  coverage (eighths), the age index two shift-add partial products of 4 bits x 14 bits, and the camera depth x K6 one 4 x 4
  product per cell. There is one 18 x 17 serial
  multiplier in the sequencer, one 16-bit serial multiplier in the line engine, and one serial divider.
- **Output conditioning.** Luma [1 2 1]/4 and chroma one [1 2 2 2 2 2 2 2 1]/16 box, as a running 8-sum with the
  per-line resync. Luma is scaled 13/16, then the blanking gate. Drawn luma is at most about 776 (the Litho paper and the white-hot core).
- **Start-up.** Nothing free-runs from configuration. The line engine is kicked at every line end and once per field
  in the zone; the sequencer runs every zone. The first zone clears the row, and a K1 change does the same.
- **Block RAM.** 20 EBR. Every written RAM carries `no_rw_check` and none reads the address being written. The
  standalone yosys log shows 0 transparency emulations.

## Resolution

- **720p.** Same picture as 1080p, with the same cell count across, except that the smallest cell is 3 virtual px:
  two real lines per row, against 2 at 1080p. The bottom 20 % of K3 therefore shows the same picture as K3 ~20 %.
- **1080i.** Same picture as 1080p. A 2-virtual-px row is one field line, shown on two display lines.
- **SD (480i / 576i).** SD shows the centre 4:3 of the canvas (1440 virtual px wide), so 3/4 as many cells across
  as HD. The smallest cell is one field line, 4.44 virtual px at 480i and 3.75 at 576i. The bottom ~38 % of K3
  (480i) / ~30 % (576i) therefore shows the same, larger cells, and the default (K3 37 %) draws cells about 4.4
  virtual px at 480i, close to HD's 4.3.
- **The tester's 1080i stimulus.** It toggles field_n, but the program never reads field_n, so the picture is the
  same as 1080p.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI pin-skew screen: the built placement (router1 seed 1) is inside the window (HSYNC +1.23 ns, data <= -1.30 ns); kept.

- **v0.1.1 built 2026-11-29 with router1 (`NEXTPNR_ROUTER="--router router1"`), all six configs on seed 1, not
  flashed.** Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh tenbit automaton` ->
  `out/rev_b/ron/tenbit/automaton.vmprog` (456,862 bytes). iceunpack OK x6; the packed config carries the labels and
  presets.

  | Config | Router / seed | Post-route Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | router1 / 1 | 93.68 | 6,944 |
  | SD Analog | router1 / 1 | 91.58 | 6,944 |
  | HD HDMI | router1 / 1 | 91.19 | 6,936 |
  | SD HDMI | router1 / 1 | 90.84 | 6,956 |
  | HD Dual | router1 / 1 | 95.46 | 6,955 |
  | SD Dual | router1 / 1 | 92.40 | 6,948 |

  6,936 - 6,956 / 7,680 LC (90-91 %), 20 / 32 EBR. Each config passed on its first seed by the builder's
  last-report-per-clock check. dupin: 0 `CARRY I0==I1`, 0 duplicate LUT inputs. Full-design yosys: 0 transparency
  emulations.
- **v0.1.1 fit history.** The first v0.1.1 RTL (camera halftone + tone ramp, per-chamber renewal, family seed minima,
  start-up seeding, per-family contour) packed to 7,421 LC. Three rounds of cuts followed. At 7,059 - 7,235 LC,
  nextpnr could not legally place every config: SD Analog at 7,235, SD Dual at 7,110 and HD Analog at 7,059 each
  failed "Unable to find legal placement", while the other configs routed at 84 - 91 MHz. The shipped netlist at
  6,936 - 6,956 placed and routed everywhere on seed 1.
- **v0.1.0** (2026-11-26, superseded): router1 seed 1 everywhere, 82 - 94 MHz, 6,904 - 6,918 LC, 19 EBR.

## Checks (working files in .tenbit_work/rb_automaton/)

- `scan.py`: 0 files, 0 sites. GHDL analyse / elaborate clean.
- **GHDL against the integer model `imodel.py`, the final RTL.** All of these are **0 differing pixels** over every
  pixel of rows 1 .. end (the tester's capture sits 4 px left of the generated avid, as in every shell program), at
  field 3 from power-up:
  - the TOML defaults at 720p (`rtl_default.png`): a full frame (the start-up seeding);
  - 1080p (`hd_default.png`) and 480i (`rtl_ntsc.png`);
  - S8 Mirror;
  - Traffic + Contour at P12 0;
  - Cyclic K2 300 + P12 0 + Contour + Mirror + Wall + Litho (all four switches);
  - K5 100 % + P12 100 %.
- **Checked on an earlier v0.1.1 revision (also 0 px).** S9 Wall, at 720p. The revisions since changed only exact
  restructurings and the seed phase, all re-verified by the renders above.
- **Camera.** RTL with bear.png at K6 100 % (`rtl_bear.png`): the bear's head, ears, eyes, nose and mouth are
  clearly readable as halftone. Matched to the model in structure; the model's camera path is approximate (cell and
  slew start-up, alignment).
- **Osc.** `rtl_osc.png`: the two lobes sweep a light halftone across the diagram, with dark cores.
- **Flat-ground survey (`randflat.py`, model, 720p, field 900).** It covers the eight Modes, each switch, the 16
  S7 .. S10 combinations and 16 random (Mode, switches, K2, P12) samples, six of them at P12 0 %. No sample is more
  than 25 % flat ground; the worst is 20 % (Alloy + Contour + Litho, P12 0).
- **Thin-line check (`thincheck.py`, model, 720p, fields 60 and 300).** No runs of 1-row lines >= 24 px in any of
  the cases checked:
  - the defaults;
  - P12 0 and 100 %, K3 0 and 100 %, both ends of K4;
  - Mirror + Wall, and Litho;
  - all eight Modes, in Cells and in Contour.
- **Model renders at 720p.** `sheet.png`, `strip.png`, `camera.png` (selfie and bear at K6 0 / 25 / 50 / 100 %) and
  `presets.png` (8 different pictures).

## Cut / deviations

- **v0.1.1 cuts, made for fit / placement.**
  - The camera's per-pixel tone ramp: picked cells still jump to their tone's end. Without the ramp the bear reads
    the same; the ramp only added a faint glow.
  - The 13 s age breathing: K5 is now static. The skew sway (23 s), the scroll, the renewal cones and the seed
    re-fires remain as motion.
  - The camera depth is 16 levels, scaled by K6 at 4 bits (16 steps, glided).
  - The coverage blend is in eighths.
  - The seed phase is the bit-reversed rank (a van der Corput spread, no multiply).
  - Several exact restructurings, with no picture change:
    - the DDA's right-side counters derived from the cell index;
    - the contour proximity taken from the remaining-distance register;
    - a block-RAM ring for the stage-4 -> 11 carries;
    - a narrower field multiplier.

- **The camera picks which cells are drawn at its tone's end, not the rule that evolves them** (measured; see Video):
  a halftone made of the automaton's cells over the undisturbed, scrolling automaton.
- **A renewal light cone was added** (not in the spec). Without it, seeds re-firing into a never-restarting ring do
  not keep the single-seed fractal: within N/2 generations every rule settled into its soup. A hard periodic clear
  showed a horizontal seam.
- **The spec's 19 s alloy breathing is dropped.** Any change to the evolving rule re-rolls the whole diagram below
  it, so it would boil chaotic rules every field. The remaining modulator is display-side: the skew sway (23 s).
- **Scroll is 0.4 cell rows per field, not about 1.** At 1 row per field, any period-2 row pattern sits at the
  temporal Nyquist limit (a 30 Hz flicker).
- **Output conditioning differs from the heirloom shell.** Luma is [1 2 1] (the shell's two 9-tap boxes on luma erase
  2-4 px cells), chroma uses one 9-tap box (wrinkle's hardware-validated chroma fix), and there is no vertical mix
  (rows are always at least 2 lines). The coverage blend is on luma only.
- **The Reversible family needs no second past row.** A second-order rule is a 4-state first-order table with
  state = cur + 2 prev, so the spec's cut item never arose. Age stays at 4 bits.
- **Fit.**
  - The first complete RTL packed to 7,717 LC (100 %).
  - Two rounds of restructuring, with no picture change, brought it to 6,902 LC (89 %, full-design pack-only):
    - narrower and shorter pipeline carries;
    - the cur-row read replayed at stage 12 instead of carried;
    - the per-line values computed straight into the line registers;
    - one shared line-engine multiplier;
    - the coverage carried in a block-RAM ring;
    - no centring shift of the carried row when K3 changes (the stored row keeps its cell indices; the next renewal
      recentres);
    - no interpolation in the P12 curve (64 steps).
- **Wall adds two dead wall columns at the thirds**, so the switch is a clear look-flip at the defaults. Each of the
  three chambers has its own renewal centre and cone, so no chamber is ever dead.
- **P12 0 % is "the fewest seeds that fill the frame".** Each (Mode, rule) has its own minimum, N >> base, measured
  in the model so that no Mode at P12 0 % is more than about a quarter flat ground.
- **Start-up.** For the first epoch after power-up or a Mode change, the 32 lowest-rank golden seeds also fire on
  the renewal generation, so the first field is a full frame (`rtl_default.png`, field 3). Normal seeding takes over
  after that epoch (about 10 s).
- **Contour.** Rows shorter than 4 scan lines (the smallest cells at 720p) draw the horizontal contour over the whole
  row, never as a single-line stripe.
- **Watch on hardware.**
  - The default palette has large saturated solid areas next to fine 2-4 px lattices, scrolling vertically. Luma is
    kept within about 120 .. 776 and chroma is boxed; if HD HDMI shows bars, widen the luma filter or lower K3.
  - K2 and K3 re-roll the diagram while they turn, by nature.

Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh tenbit automaton` (plain `./build_set.sh tenbit automaton` uses router2, which closed with retries).
