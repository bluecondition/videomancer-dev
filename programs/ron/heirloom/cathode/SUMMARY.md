# Cathode — a cycling S&H colour mosaic with three-tube purple flames

**v0.7.0 (2026-12-15): uniform Heirloom controls (bulk run), not flashed.** No per-program review: the BRIEF's
bulk-run rules decided each call.
| Was (v0.6.4) | Now (v0.7.0) |
|---|---|
| K1 Cells (cell width 160 .. 12 px, square law, default 487 = 42.2 px), K2 Rows (row height 64 .. 4 lines, square law, default 502 = 13.9 lines) | **K1 Cells sets both** (`pairs.txt` REAL, yolk pattern): the rows take the old K2 law at K1 + 15 (saturated at 1023), so K1 487 gives exactly the old 487 / 502 and **the default picture is unchanged**. Rows over K1 0 / 487 / 1023: 63.8 / 13.9 / 4.0 lines (cells 160 / 42.2 / 12 px). Label kept |
| K5 Flames (1 .. 4 across, latched per field, default 351) | **K2 Flames** (same law, same per-field latch, same default) |
| S7 Patch RGB / BGR | **K5 Palette**, 10 steps: Photo (= RGB) / BGR / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| (S7 freed) | **S7 Shape Photo / Tall** (default Photo): Tall halves the rows' rate, so rows are twice as tall for the same cells (27.8 lines at the default; 127.8 / 8.0 at the K1 ends): the ratio the shared knob gave up, one flip away |
| S11 Source, default Video | **S11 default Osc** (TOML) |

K3 Cycle, K4 Speed (already Speed; no Ron note makes it hand-played), K6 Camera (default already 1023), S8 Glow,
S9 Core, S10 Flip and P12 Flames are unchanged. The Controls table further down predates this pass.
- **Displaced control.** `pairs.txt` REAL, so nothing is frozen: K1 drives the rows (`k2v` = sat(K1 + 15) into the
  same two serial-multiply states), K2 is free for Flames, and S7 takes the ratio flip (state 6 halves `s_rinc`). The
  glide lost its Rows channel (K1, K6, P12 remain). With Tall the rows' break-up below row 48 in the flame columns
  moves lower, as the old K2 did at the same row height.
- **Palette: keyed on the mosaic's colour index (rule 3), not the yolk block.** The mosaic is drawn from an 8-entry
  RGB palette. The yolk block (tone band + warm side of the finished picture) would put green (cool, band 24), mint
  (cool, 26) and yellow (warm, top) all near each palette's lightest colour, and the purple flames (warm, bands 4-17)
  on the same ramp as the pink cells: two or three colours, flames merging into the mosaic. It would also have cost
  +4 latency and an estimated ~180 LC on a 98 %-full program. Instead the stage-9 palette case became **`C_PAL`** (256 x 24, 2
  EBR): K5 step (4 bits) & fringe & colour index. The address is formed from the stage-7 registers in front of the
  block RAM, whose own address register replaces `p_idx8` / `p_fr8`; stage 9 is its fabric copy, so **no latency
  change**.
  - Colours (`.heirloom_work/rb_cathode/k5pal/palgen.py`, KPAL from the shared snippet): each palette's four colours
    sorted by luma take the photo's four sorted by luma (pink < green < mint < yellow); orange = mid(pink's,
    yellow's), lime = mid(yellow's, mint's), violet = 3/4 pink's + 1/4 mint's; the fringe = green's colour at half
    brightness (a shadow on those cells' leading edge). Steps 0 / 1 (and the unused 10..15) hold the photo's own
    colours exactly, so Photo and BGR are the old RGB / BGR bit for bit.
  - **The flames keep their own purple** in every shared step: the tubes' red / blue are generated, not indexed. The
    keyer still turns the mosaic in the flame gaps into its R-for-B version (magenta / black). BGR is the old patch
    on the whole picture.
- **K5 decode** as yolk (`s_k5p` = K5 x 10, step = bits 13..10, an eighth-of-a-step hysteresis, both ends excepted).
  Default index 0 (Photo), so no load-time special case. BGR follows the NEW step in the field it latches.
- **Osc drift counter: not applicable** (no `s_ot`).
- **dupin.** The old netlist had 2 LUTs with `s_sp(10)` on two inputs: the tube-phase increments sp/8 + sp/16 and
  sp/8 + sp/32 add two sign-extended copies (yosys also merges `s_sp(9)` into `s_sp(10)`). Rewritten as two operands
  that never carry the sign at the same bit (896 s on bits 9..7 of one, 32 s / 48 s on bit 5 / bits 5..4 of the
  other), bit-exact over the whole range -512 .. 511 (`k5pal/dupcheck.py`). dupin on the new netlist: 0.
- **Presets** (K5 set explicitly on all five). Pillars: K5 Flames 180 -> **K2 180**. Embers: S7 BGR -> **K5 154**; its
  K1 700 now also sets the rows (13.9 -> 7.7 lines on Photo), so **S7 Tall** is set: 15.4 lines, the nearer to the old
  13.9 (in `presets_to_redial.txt`). **Default gets S11 = Video** explicitly: under the Osc default it would otherwise
  be identical to Generator. Generator and Pillars keep Osc; Embers and Rising follow the new default (Osc).
- **Latency** 24 -> 24 (unchanged; `processing_delay_clks` 24).
- **Cost** (standalone synthesis vs v0.6.4): LUT 4,361 -> 4,322, DFF 2,911 -> 2,908, CARRY 1,769 -> 1,751, RAM 2 -> 4;
  `emulate_transparency` 0. Pack-only HD Analog on the stock core: 7,239 -> 7,178 LC.
- **Build** (stock flow, router1, 8 configs, all seed 1, iceunpack OK x 8, config binary identical): HD Analog 95.71 /
  HD HDMI 81.37 / HD Dual 82.41 / HD Standalone 91.66 MHz, SD Analog 93.03 / SD HDMI 91.02 / SD Dual 83.37 /
  SD Standalone 91.66 MHz; 7,072-7,406 LC (92-96 %), 4 EBR on HD Analog (8 on SD Dual).
- **HD HDMI line-risk reading** (record only): router1 s1 81.37 MHz | HDMI hs-clk +0.07, data -2.79..-0.81 ns |
  analog hs-clk +0.92, data -0.70..+1.08 ns (same route as shipped).
- vmprog: `out/rev_b/ron/heirloom/cathode.vmprog` (574,560 bytes); v0.6.4 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/cathode_v0.6.4.vmprog`.

**v0.6.3 (2026-11-15), K6 camera pass:** K6 is now Camera (gain on the camera, 25 % = the shipped
strength, default 50 % = 1.53×); Patch moved to S7 as RGB / BGR; Fringe is fixed at Blue. See
[K6 camera pass](#k6-camera-pass-2026-11-15).

**v0.6.1 (2026-10-31, phase 2 round 1): built, NOT flashed** (see [Phase 2](#phase-2)).
v0.5.0 (2026-10-27) was the rebuild from the photo. Heirloom #23, from
`photos/WIN_20230407_23_48_05_Pro.jpg`. The v0.1.0 version (posterized video plus two parabolic
tubes) was judged too abstract and replaced. The photo is a sample-and-hold colour mosaic whose
colours cycle down every column, with two purple flames keyed over it. Each flame is three shaded
tubes. Presets are hand-written placeholders.

## Reading of the photo (measured)
The work is in `.heirloom_work/rb_cathode/` (notes.md):
- `rows.py` / `cols2.py` / `grid.py` / `letters.py` / `colfit3.py`: the cell grid and colourizer.
- `tubefit2.py` / `edgeprof.py`: the flames.
- `fringe.py` / `spikes.py`: the fringes.
- `flstat.py` / `share.py`: statistics against the photo.

**Cell grid.**
- Cells are 42.2 px × 13.88 lines: 45.5 across and 77.8 rows. The first boundaries are at x 12 and
  y 10. Row edges are hard. The per-row horizontal jitter is about 2 px (sd).

**Colourizer.** The mosaic is a CYCLIC four-colour map of a per-cell phase:
- The four colours are green (0,255,0), pink (255,12,188), yellow (254,240,1) and mint (2,250,135),
  then back to green.
- It is a 2-bit Gray code, and the red channel is one of the two bits.
- In-between colours appear at about 10 %: orange (242,117,54) between pink and yellow, lime
  (130,229,31) between yellow and mint, and a violet-magenta (232,11,254).
- Centre-of-frame shares: green 28–33 %, yellow 27 %, pink 14–17 %, mint 13–14 %, violet-magenta
  3–5 %, lime 4 %, orange 3 %.

**Columns.** Each column's phase ramps down the screen at its own rate: 0, ±1/32, ±1/8, ±1/4 or
±1/4 ± 1/32 cycle per row, i.e. a vertical ramp oscillator times a horizontal sample-and-hold
waveform.
- The per-column fits match 0.56–1.00 of cells (about 0.7 in the centre).
- x 50–135 is solid yellow.
- The column at x ≈ 120 runs the whole green → pink → yellow → mint cycle in 8-row bands; the column
  at x ≈ 1860 runs it backwards.
- What the ramps don't explain is mostly the red bit (pink snapping to green, mint to yellow).

**Fringe.** A blue spike sits at the leading edge of every green cell entered from another colour:
- blue 0.94, green dipping to 0.2, about 12 px wide, centred 4 px into the cell;
- present at 93–100 % of boundaries into green, 19 % of green→green, never green→other.
- Other transitions are 8–12 px wide (10–90 %).

**Flames.** The pattern repeats horizontally every 947 px (teardrop centres 535 and 1482). Each flame
is three opaque tubes:
- a teardrop: centre +4, half-width 82, ending at y 670;
- a body: centre +168 → 0 at y 1100, half-width 57–70, with a magenta stripe (R 0.86, about 20 px)
  on its left edge;
- a left arm: centre −184 → −56, half-width 20 → 44 → 30, ending about y 880.

**Tube shading.** Edges ramp over about 30 px with a 16 px dark rim. Blue is saturated inside. Red
peaks at 0.57 at the teardrop centre and is about 0.4 in the body and 0.36 in the arm.

**Inside the flames' outline.**
- The mosaic loses its green and its blue becomes its red: pink and yellow cells turn magenta,
  green and mint cells turn black, and the blue fringe lines survive.
- In the upper gaps this shows as 4-on/4-off magenta stripes; the lower V between the tubes is black.
- A dark-green halo fades the mosaic back over about 80 px outside the outline.
- Per 120-line band, the purple / magenta / dark shares in the flame windows match the photo within
  a few %: top band 60/11/12 in the photo against 57/11/14 here.

## What it does
1. **Cell grid.** A Q16 cell-phase accumulator anchored at virtual x 12, with cell numbers 0–63. A
   row accumulator anchored at virtual y 10 marks each row's first line.
2. **Phase per cell.** `phi = ph(i)·128 + rate(i)·Jk (mod 8192)`.
   - `ph` and `rate` come from a 64-entry column table fitted to the photo.
   - `Jk = ((row << 8) + roll)·cycle >> 8`.
   - The top two bits of `phi` pick green / pink / yellow / mint.
3. **Osc noise.** A hash of (cell, row, seed) applies the photo's red-bit statistics, at a per-column
   level from the table:
   - mint → yellow or pink → green with probability 0.75·n / 0.44·n;
   - yellow → orange or lime with 0.36·n;
   - pink → violet-magenta with 0.3·n;
   - the flame-region columns also break up below row 48.
4. **Video.** The cell-sampled camera luma (held per row through a 64-entry cell RAM) sets the red
   bit: on above its running mean, with an in-between colour within ±10 of the mean. The ramp keeps
   the other bit.
5. **Edges and fringe.** An 8-entry RGB palette. The blue fringe covers the first 7 virtual px of a
   green cell entered from another colour (S7). Then a 2-px box.
6. **Flame tables.** Per line: five 80-entry tables at 16-line steps (teardrop width, body centre and
   width, arm centre and width), linearly interpolated at `y / length` and scaled by `width`. The
   flame coordinate is periodic with period `W / count`.
   - **Motion (v0.6).** A wave runs down each tube from its base to its tip: 1.45 turns down the
     screen, its amplitude growing from 0.19× at the base to 1× at the screen's far edge. Each tube
     rides it at its own phase and rate, so the three writhe out of step and cross.
   - Each tube's length flickers ±32 on `sy8`, on a triangle LFO taken from the next tube's wave
     phase, and its width scale moves the other way (thinner as it stretches).
7. **Tubes per pixel.** Three tubes in parallel; teardrop over body over arm, all opaque.
   - Blue ramps over the rim (±16 px).
   - Red is a shift-add tent (the body's left 22 px are magenta). In Video mode red is the live
     camera luma.
8. **Halo key.** K in 32nds; the halo fades 3.25 per px (S8 Off: a 4-px edge).
   - Mosaic green becomes G·(1−K); blue becomes a lerp toward max(R, fringe).
   - Lower flame (table-y ≥ 720): the inside of the outline is black.
9. **Output.** Tubes over the keyed mosaic → RGB patch (K6) → YUV in the hardware convention (u = Cr)
   with luma pre-boosted 16/13 and capped at 940 (white 777 after the shell's 13/16) → shell
   conditioning → blanking gate.

## Controls
| Control | Photo element | Function |
|---|---|---|
| K1 Cells | the mosaic cells | cell width 160 → 12 px, square law (42.2 px at 487) |
| K2 Rows | the mosaic rows | row height 64 → 4 lines, square law (13.9 at 502) |
| K3 Cycle | the colours cycling down each column | ramp gain 0 → 3× (1× at 342). 0 = every column one flat colour |
| K4 Speed | motion | bipolar, still in the centre ±8: column colours roll down/up, noisy cells re-roll, the flames writhe (tube waves at 0.75 / 1 / 0.625 × speed, travelling base → tip; tip → base when turned left) and their tips lick |
| K5 Flames | the two flames | flames across, 1 → 4 (2.03 at 351) |
| K6 Camera | the camera (v0.6.3, K6 camera pass) | a gain on the camera luma that feeds the mosaic's red bit, the tubes' red and the flame warp: 0 % = a black input, 25 % = the shipped strength, 50 % = 1.53× (the strongest that stays clean), 100 % = 1.97× (see [K6 camera pass](#k6-camera-pass-2026-11-15)) |
| S7 Patch | the whole palette | (v0.6.3, was K6) RGB cable patch: RGB (photo) / BGR (red flames on a cyan mosaic, the old Embers preset). The old S7 Fringe (the blue spike on green cells) is fixed at Blue |
| S8 Glow | the dark-green halo | On (photo) / Off (hard 4-px key edge) |
| S9 Core | the teardrop tube | On (photo) / Off |
| S10 Flip | the flames' direction | Down (photo) / Up |
| S11 Source | the mosaic's red bit, the tubes' red, the flames' shape | Video (default): the camera also bends the flames (below) / Osc: the flames run on their own waves only |
| P12 Flames | the flames (headline) | 0 % = short stubs at the top (×0.35 length, ×0.75 width, barely writhing); 50 % = the photo's flames, writhing up to ~73 px; 100 % = two tall purple pillars (×2.2, ×1.25) writhing like tentacles (up to ~135 px), with the mosaic only between them |

Defaults: K1 487, K2 502, K3 342, K4 600, K5 351, K6 512 (v0.6.3), labelled switches at label 0, P12 512.

## Video
The photo's mosaic is synthetic: per-column ramps no camera scene would produce. So the camera is
woven in rather than used as the mosaic's source.
- **Mosaic.** The camera's cell-sampled luma, held for each row through a 64-entry cell RAM, drives
  the colourizer's red bit. Cells above the picture's running mean turn pink or yellow, cells below
  turn green or mint, and those near the mean get orange or lime. The column ramps keep the other
  bit, so the photo's column rhythm stays.
- **Tubes.** The tubes' red is the live camera luma at full resolution, a purple/blue duotone
  picture inside the flames.
- **Flame shape (v0.6.1).** The camera's luma, low-passed along the line (lp += (L − lp)/8, about
  8 px) minus the running mean, pushes the flame coordinate sideways by g/4 virtual px per level:
  bright parts of the picture push the tubes right, dark parts left. g = 1 below P12 25 %, then 1,
  2 (the default, ½ px per level) and 3 (¾ px per level) by P12's top two bits. The tube outlines,
  their halo and the dark lower gaps all follow, so the flames trace the picture's shapes while
  they writhe. Off in Osc.
- **Tested alternatives.** Adding luma to the phase, or replacing the phase with luma, were both
  illegible (`cmp_pfv*.png`).
- **Osc.** Substitutes the photo-fitted per-column base phase plus the hashed red-bit noise. Every
  mosaic control (K1, K2, K3, K4) acts identically in both modes.

## Engine
- **Field sequencer.** Runs in the vblank zone, about 260 clocks, with one serial shift-add
  multiplier (25-bit) and one restoring divider (quotient shifted into the dividend register). It
  computes:
  - the cell and row increments (two-step k² products) and the increment per real line;
  - length (from P12), `isy = 65536/length`, width;
  - the virtual width and flame period `Pf = Wv·1024/(1024 + 3·k5)`, and the flame origin;
  - three per-tube `isy = 65536 / (sy8 ± tri)` divisions (the length flicker) and the writhe
    amplitude `aw = 16 + 3·p12/16`;
  - the grid anchors and the cycle gain.
  - Motion: roll += sp/8 + sp/32 (Q8 rows); re-seed every 8192/|sp| fields; the three tube
    phases (10-bit turn) += sp × 3/16, sp/4, sp × 5/32.
- **Per-line engine.** Kicked at the source avid rise; it computes the next line in about 260 clocks
  (inside SD's 858). It does:
  - the row step and first-line flag;
  - Jk;
  - the wave position (yv·11/8) and amplitude (aw·(yv + 256)/2048), then per tube a parabolic
    sine h·(512 − h) of (position − phase) times the amplitude, which becomes the tube's centre
    offset;
  - five table reads (one flame-table EBR), each at its own tube's length (yv·isy), with 4-bit
    linear interpolation, ×width for the centres and ×(width ∓ tri) for the widths;
  - the outline left/right edges, plus the lower-flame and alive flags.
- **Pixel path, 24 stages, one latency in every mode:**
  - 1–6: 16-bit 3-round add/xorshift hash; column ROM; rate × Jk as shift-adds; noise thresholds;
    tube distances and edge ramps; halo K.
  - 7: colour index (Osc noise or Video red bit) and tube priority.
  - 8: previous-cell tracking and the fringe; tube red = r·(eb >> 2) >> 3.
  - 9: palette. 10: 2-px box. 11–13: keyed lerps on K. 14: tube mux and patch.
  - 15–17: RGB→YUV in Q6.
  - 18–23: the shell's chroma [1 2 2 2 2 2 2 2 1]/16 and luma [1 2 1].
  - 24: luma 13/16 and the blanking gate on the generated avid.
- **Contracts.** damier's generated avid; virtual 1080-line coordinates from the timing ID; the cell
  RAM carries `no_rw_check`, since its reads on first-of-row lines are discarded.
- **Fit history.**
  - First build: 7846 LC (102 %; the core alone is 1145).
  - Cut to about 7020 by: the 16-bit hash; a 2-px box (was 4); latency 28 → 24; K3/K5 latched rather
    than glided; no length flicker; narrower serial units; 8-bit line registers; the halo in 32nds
    with one lerp multiply each; tube red as an 8×4 multiply; YUV in Q6.
- **Hash.** Correlations < 0.05 (`imodel.py` checks).

## Phase 2
Ron's note 2026-10-31 (on v0.5.0): instead of the flames just lightly swaying back and forth, they
need more dynamic shape and movement. His biggest complaint with the program so far.

**v0.6.0 (round 1, built, superseded by v0.6.1 before flashing):**
- **The sway is gone.** It bent the whole flame group by ±40 px at the bottom, slowly.
- **A wave runs down each tube** from its base to its tip (1.45 turns down the screen), its
  amplitude growing toward the tip: 0.19× at the base, 1× at the screen's far edge. In virtual
  pixels: up to ~73 px at the photo's P12, 10 at 0 %, ~135 at 100 %.
- **Each tube rides its own phase** at 0.75 / 1 / 0.625 of the K4 rate (teardrop / body / arm),
  starting a third of a turn apart. The tubes writhe out of step and cross. Teardrop over body
  over arm stays the priority, so they pass in front of each other, and the magenta / black gaps
  between them open and close. At the default speed the body wave takes ~0.8 s per turn.
- **Tips lick.** Each tube's length moves ±32 on `sy8` (±12.5 % at the photo's length, ±35 % for
  the 0 % stubs) on a triangle LFO, the next tube's wave phase. Its width scale moves ∓32, so a
  tube thins as it stretches.
- **K4 turned left** runs the waves tip → base. The centre (±8) still freezes everything.
- **P12** now also sets the writhe: `aw = 16 + 3·p12/16`. 100 % gives tall pillars writhing like
  tentacles.
- **Controls unchanged otherwise.** No control was re-assigned. The amount of writhe rides on P12
  rather than a knob of its own; if Ron wants it separate, a control would have to give way.
- **Implementation.** The line engine computes the wave position and amplitude per line, then for
  each tube a parabolic sine h·(512 − h) of (position − phase) times the amplitude. That becomes
  the tube's centre offset (the teardrop centre is now a per-line value). The five table reads each
  use their own tube's `isy`. The field sequencer does three `isy` divisions instead of one. The
  sway's sine ROM, vy² product and per-line flame-origin wrap are gone, and the beam takes the
  field's flame origin directly.
- **Fit.** 7298 LC (95 %, v0.5: 7020). Trims: the tube offsets go straight into the next-line
  centre registers; 10-bit phases; the amplitude's +256 as an accumulator preload. A `rom_style`
  attribute did not move the column table (64 × 15) into EBR.
- **Checks.**
  - `proto6.py` (imodel.py with the new flame functions) gave the amplitudes: `p6_motion.png`,
    `p6_amp.png`, `p6_int.png`.
  - The GHDL render (720p60, decimation 1, Osc, defaults; `rtl6_osc_def.png`) draws the writhing
    tubes, halo and dark lower gaps as the proto does. K6 sat at 512 in that sim (patch GBR), so
    its colours are green / red; on hardware K6 defaults to RGB.

**v0.6.1:** Ron asked (2026-10-31) whether the flames could be more affected by the incoming
video. Until now the camera only coloured them (the tubes' red).
- **The camera now bends the flames** (Video mode; see [Video](#video)): its low-passed luma,
  minus the running mean, displaces the flame coordinate by g/4 px per level, g from P12 (1 / 1 /
  2 / 3 by quarters). The tube outlines trace the picture (on the test collage, the bears'
  silhouettes and the computer show in the flame edges), and the flames keep writhing on their
  waves. Osc is unchanged.
- **Implementation.** On the video side: an 8-bit IIR, the mean subtraction, a gated 2-bit product
  and `s_pfd2 = 2·pf + g·dv`. The beam's stage-1 subtract then uses `s_pfd2` (4× dx). It sits a few
  pixels behind the beam, which is invisible on a low-passed signal.
- **Tested alternatives** (`imodel7.py`, `sheet7.py`; `p7_a.png`, `p7_b.png`, `p7_c.png`):
  - a swell, where bright areas widen the tubes. Also legible, but four more pixel-path adders;
  - both together;
  - a 32-px low-pass, which smears;
  - twice the gain, which shreds the flames over busy textures.
- **Fit.** 7387 LC (96 %).

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. Cathode had no camera-strength control,
so K6 is new (**v0.6.3**).

- **What K6 does.** A gain on the camera luma L8 at the input, so all three camera uses follow it: the
  mosaic's red bit (cell luma against its running mean; a stronger camera leaves fewer in-between
  cells), the tubes' red (the purple duotone picture inside the flames) and the flame warp (low-passed
  luma minus the mean, pushing the tube outlines). The input register is folded into the black
  subtract, so the new 8 × 8 product stage keeps the camera at its old depth (no shift). In Osc the
  program has no camera term (hashed red-bit noise and generated tube tents), so K6 does nothing there.
- **Gain law.** K6 is glided with the program's own glide (1/8 of the gap per field, deadband 4,
  snapped on the first field). In 64ths on luma / 4 (76 = 1×): 0.297 k to 25 %, then 76 + 0.156 (k − 256)
  to 50 %, then 116 + 0.07 (k − 512) to 100 %.
  - 0 % = a black input: pure blue tubes, no warp, the mosaic's camera bit flat.
  - 25 % = 1×, the shipped strength.
  - 50 % = 1.53× (default), **not 2×**: on the selfie, 1.75× starts to break the flame gaps into noise
    blocks and 2× shreds the flame edges and turns the frame into a magenta mess (the v0.6.1 notes
    found the same for a doubled warp). 1.5× is as clean as the shipped look, with redder tubes and more
    of the picture in the mosaic.
  - 100 % = 1.97×: the bold end, ragged flames and a magenta-heavy picture. 3.4× washed everything
    magenta, so the top is capped near 2×.
- **K6's old function.** Patch (six RGB permutations) moved to **S7** as **RGB / BGR** (the photo / the old
  Embers preset's red flames on a cyan mosaic). A switch holds two of the six; the other four (RBG, GRB,
  GBR, BRG) are gone. The old **S7 Fringe** was the weakest control (Blue and Off are nearly the same
  picture on the sheet) and is **fixed at Blue** (the photo). The Embers preset now sets S7 = BGR.
- **Fit.** 7482 LC pack-only on HD Analog (v0.6.2: 7389): the product stage and K6 glide, less the
  six-way patch mux.
- **Sheet:** `.heirloom_work/rb_cathode/k6/k6sheet.png` (selfie, 720p60 at decimation 2, which shows the
  top-left quarter of the canvas at the real pixel scale). The first law's renders are kept as
  `k6_v512_law1_2x.png` and `k6_v1023_law1_3.4x.png`, with `k6_v320.png` / `k6_v384.png` /
  `k6_v448.png` at 1.25× / 1.5× / 1.75×.
- **Build (v0.6.3, 2026-11-15):** router1. HD Analog s1 90.88, SD Analog s1 85.97, HD HDMI s1 88.48,
  SD HDMI s1 89.37, **HD Dual s2** 90.07 (seed 1 stalled router1 into the make timeout), SD Dual s1 89.37
  MHz (worst HD 88.48). 7506-7537 / 7680 LC (98 %), 2 / 32 EBR. The earlier hand-installed pin-skew HD
  seeds are gone (new netlist); if HD HDMI shows the hsync red lines, re-screen seeds as in v0.6.1.
  **Not flashed.**

## Status
- **v0.6.2 built 2026-11-01: output-filter resync fix, NOT flashed.** The output running-sum filters now take neutral input off the generated avid and snap back to neutral once the box is full of blank samples, so a glitched block-RAM / clock sample can no longer leave a permanent wrapped colour offset (fern_diag hardware capture 2026-11-01). Post-route Fmax: HD Analog s1 81.93, SD Analog s1 77.90, HD HDMI s1 79.45, SD HDMI s1 77.74, HD Dual s1 76.58, SD Dual s1 79.23 MHz; 7363-7394 / 7680 LC. Earlier hand-installed HD seeds are gone (new netlist).
- **v0.6.1** built 2026-10-31, router2, all six configs on **seed 1** in the builder. 7357–7392 /
  7680 LC (96 %), 2 / 32 EBR, iceunpack OK × 6.
  - Builder: HD Analog 80.96, SD Analog 78.03, HD HDMI 80.95, SD HDMI 79.69, HD Dual 78.90,
    SD Dual 78.77 MHz.
  - **HD seeds from a pin-skew screen** (`.heirloom_work/rb_cathode/skew61/`: HD HDMI s1–48, HD
    Analog / HD Dual s1–12), hand-installed and repacked:
    - HD HDMI **s32**: 77.41 MHz, HSYNC +1.62 / data ≤ −0.79 ns, the most positive of the 48 that
      met timing and the data rule (s1 sat at −0.01).
    - HD Analog **s6**: 77.34 MHz, HDMI HSYNC −1.90 / data ≤ −0.74 ns (s1 had a data bit at +0.33).
    - HD Dual s1 kept: 78.90 MHz, −2.55 / ≤ −1.48 ns.
  - To reproduce: route the regenerated json with `skew61/route.sh` (`RT=router2`) at those seeds;
    s1 reproduced the builder's bins byte-exact. The builder's vmprog is
    `skew61/cathode_v061_builder.vmprog`.
  - `out/rev_b/ron/heirloom/cathode.vmprog` (443,128 bytes). Not flashed.
- **v0.6.0** built 2026-10-31, router2 (superseded before flashing). 7268–7298 / 7680 LC (95 %), 2 / 32 EBR, iceunpack OK × 6.
  - Builder seeds: HD Analog s1 75.79, SD Analog **s2** 85.67 (s1 ran into the 360 s timeout),
    HD HDMI s2 77.91, SD HDMI s1 82.77, HD Dual s1 79.33, SD Dual s1 84.35 MHz.
  - **HD seeds re-picked for HDMI pin skew** (router2 screen of HD HDMI s1–24 and HD Analog / HD
    Dual s1–12, `.heirloom_work/rb_cathode/skew/screen.txt`), hand-installed and repacked:
    - HD HDMI **s8**: 79.42 MHz, HSYNC +2.14 / data ≤ −1.00 ns. The only seed inside the window;
      the builder's s2 sat at −0.66 / ≤ −0.58.
    - HD Analog **s9**: 77.96 MHz, HDMI HSYNC −1.01 / data ≤ −1.26 ns (s1 was −1.15 / ≤ −0.87).
    - HD Dual **s2**: 79.95 MHz, −2.93 / ≤ −1.86 ns (s1's data reached −0.34).
  - A plain rebuild gives the builder seeds; to reproduce the shipped HD bitstreams, route the
    regenerated json with `skew/route.sh` (`RT=router2`) at those seeds (byte-exact: s1 / s2
    reproduced the builder's bins). The builder's vmprog is kept as
    `skew/cathode_v060_builder.vmprog`.
  - `out/rev_b/ron/heirloom/cathode.vmprog` (438,307 bytes). Not flashed.
- **v0.5.0** built 2026-10-27, router2, all six configs on **seed 1**.
- Fmax (last post-route line): HD Analog 86.16, **HD HDMI 75.15 (thin)**, HD Dual 79.65, SD Analog
  77.94, SD HDMI 81.56, SD Dual 79.02 MHz.
- 7020–7041 / 7680 LC (91.6 %), 2 / 32 EBR, iceunpack OK × 6.
- `out/rev_b/ron/heirloom/cathode.vmprog` (426,527 bytes). Not flashed.
- An earlier build of nearly the same RTL needed seed 2 on HD HDMI, and on SD HDMI, where seed 1
  stalled router2. If HD HDMI regresses, try `SEED=2` or router1 before restructuring.
- **Verified in GHDL** at 720p60 decimation 1 (full virtual canvas):
  - Osc defaults match the float proto and the integer model;
  - Video (selfie) shows the camera in the tubes;
  - motion: 5 % of pixels (19 % in the centre) change over 6 fields at default speed;
  - NTSC: each field is the full picture.

## Deviations from the photo
- **Mosaic realisation.** The cells match by statistics, not one for one: colour shares within
  about 3 %, 4×4 region means within about 20 levels. The fitted column table reproduces the column
  structure (yellow column, cycling columns, green column) at 0.56–1.0 per column.
- **Identical flames.** The pair is one periodic pattern. In the photo the right flame's left arm is
  dimmer and partly hidden, and the two differ slightly.
- **Opaque tubes.** The photo has magenta mosaic blocks crossing the lower teardrop in some rows;
  here they show only in the gaps.
- **Edges.** A 2-px box plus the shell filters gives crisper luma edges than the photo's ~10 px
  (chroma ~9 px).
- **Top end.** Yellow peaks at 777 output luma (the HDMI-bar scale) against about 810 in the photo.
- **Video.** It can't be "the photo's processing on the camera", because the photo's mosaic is
  synthetic. The camera enters as the red bit and the tubes' red. At default Cycle the column
  ramps dominate; lower K3 shows the camera's posterized shapes.
- **Resolution.** 720p is the 1080p picture. On SD (4:3, 1440 virtual px) the mosaic shows the
  photo's left 34 of 45 columns, and the flames (sized to height) take a larger share of the width.
- **Grid jitter.** The per-row sampling jitter (about 2 px) isn't modelled.

## Working files
`.heirloom_work/rb_cathode/`:
- `ref.jpg`: the photo.
- `notes.md`: look, measurements, proto log, controls, model, RTL, build.
- `proto_final.py` / `proto_final.png`: the float proto. `sheet.py` / `sheet.png`: the control
  sheet.
- `imodel.py` and `tables.py`: the integer model and the fitted tables; `mkvhd_tables.py` emits the
  VHDL constants.
- `rtl_osc_final.png`, `rtl_vid_final.png`, `rtl_mot_final.png`, `rtl_sd_final.png`: GHDL renders.
- `cmp_final.png`: photo / proto / RTL Osc / RTL Video.
- `ys/pack.sh`: a 75-s LC count (full yosys + `nextpnr --pack-only`).
- `old_v010_*`: the replaced v0.1.0.


## K6 top +25 % and default 100 % (2026-11-15)

Ron (2026-11-15): the camera effect at K6 = 100 % 25 % stronger; K6 default 100 % (initial 1023, v0.6.4).
- **Classification: mixed.** The K6 gain on L8 feeds the mosaic's red bit and the tubes' red (the camera picture)
  and the flame warp (the camera bending the tube outlines). Only the warp is boosted.
- **Change.** The flame warp is ×1.25 at every K6 position (0 stays 0): `s_pfd2 = 2 pf + g dv + (g dv)/4`, one
  adder in the existing s_pfd2 register (no new stage, no multiplier). The worst warp is now ±956 (was ±765) in
  14 bits. The mosaic bit and the tubes' red keep the old camera gain law.
- **Look check** (bear, 720p60 / 4, K6 1023): `.heirloom_work/rb_cathode/k6b/k6b_cmp.png`: the same picture with
  more ragged, further-pushed flame outlines; mosaic and tube colours unchanged; no wrap.
- **Build:** router1; HD Analog s1 82.93, SD Analog s1 78.83, HD HDMI s1 79.47, SD HDMI s1 84.01, HD Dual s1 90.04, SD Dual s1 82.25 MHz; worst HD 79.47 MHz; 7535-7560 / 7680 LC; all seed 1. vmprog: out/rev_b/ron/heirloom/cathode.vmprog.
