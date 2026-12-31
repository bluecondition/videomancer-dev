# FRINGE

**A moiré interference instrument.**  Two independent layers of programmatic
black-and-white line-work are combined by a **boolean blend** into a single
mask and painted against a solid ground; when their pitches, forms or phases
approach one another, large-scale interference fringes bloom across the frame.
No video in — a pure generator (`program_type = "synthesis"`).

**Nothing animates by itself.**  When no control is moving and the glide has
settled, the image is completely static.  Every movement you see was performed.

## Controls

| ctl | name | what it does | |
|---|---|---|---|
| **P12** | **Sweep** | Y phase of layer B — the primary gesture, rakes one pattern across the other (reversed: slider up moves B the other way) | **glided** |
| K1 | **Texture A** | 10 textures, equal zones | snap, 8-count deadband |
| K2 | **Scale A** | pattern pitch, 1024 px → 4.0 px | **continuous**, glided |
| K3 | **Phase A** | X phase, 16 periods per travel (one turn for spokes; circles / squares: centre ±1024 px) | **continuous**, glided |
| K4 | **Texture B** | 10 textures | snap |
| K5 | **Scale B** | pattern pitch | **continuous**, glided |
| K6 | **Phase B** | X phase, the same | **continuous**, glided |
| S7 | **Glide** | On: 1/16 per frame (~0.8 s to land) / Off: none, the frame uses this vsync's knob values directly | |
| S8 | **Meet** | with S9, a 4-way blend of the two masks | |
| S9 | **Fringe** | | |
| S10 | **Weight** | Bold (50 % ink) / Fine (half of everything) | |
| S11 | **Ground** | white / black — inverts the composite | |

### Blend (S8 + S9)

| S8 | S9 | mode | mask | what you see |
|---|---|---|---|---|
| off | off | **Over** | A ∨ B | union — two transparencies stacked |
| on | off | **Meet** | A ∧ B | intersection — sparse jewels at the beats |
| off | on | **Fringe** | A ⊕ B | pure interference — the classic beat field |
| on | on | **Cut** | A ∧ ¬B | A carved by B |

With S11 polarity on top, that reaches NOR, NAND, XNOR and ¬A ∧ B by De
Morgan — ten of the sixteen boolean functions of two masks.

The slider needs no target switch: only the **relative** phase of the two
layers makes fringes, so driving layer B's Y phase alone reaches every
interference state.  The only thing given up is a global vertical shift of the
whole composite.

**Textures**, radial → linear → tiled: Circles · Squares · Spokes · Wavy H ·
Wavy V · Diagonal · Anti-Diag · Grid · Hex · Checker.

**The colouriser (old S11) was removed in v1.1.0** (2026-11-15) to make room
for the Glide switch.  It painted ink by *which layer made it*: subtractive
process ink on white (cyan over magenta going deep blue), additive light on
black (red plus green going yellow).  Output is now mono only, chroma neutral.

**What is deliberately absent: per-layer mask invert.**  For a 50 %-duty
grating, inverting the mask is mathematically identical to shifting the phase
by half a period — which the phase knob already does, more finely.  It only
differed on the thin-line textures (grid, hex), which is not worth
a switch; Cut covers the useful negations and Ground covers global inversion.
That, plus the fact that black ink on a black ground draws nothing, is why the
original invert/order/background trio felt dead.

Presets: 8. "Init" = the power-up look (HW-captured 2026-11-18, v1.1.0; the two
phase numbers converted in v1.2.0): Texture A Anti-Diag, Scale A 484, Phase A
770, Texture B Spokes, Scale B 322, Phase B 449, Sweep 697; Glide on, Fringe
(XOR) blend, Bold, black ground.

## One phase, one comparison

Every texture reduces to a 10-bit **phase** — 1024 units = one pattern period —
and a comparison.  There are two roads to it, and neither costs what it looks
like it should:

- **Cartesian textures ride DDA accumulators.**  22 bits per axis per layer,
  carrying `(x − cx)·step − phase` in Q10 modulo 2²².  No pixel multiplier at
  all.  The trick that makes them free: the DDAs are clocked by the **avid
  delayed to exactly the stage that consumes them**, so they present the right
  pixel to the window stage without a single delay register of their own.
- **Radial textures ride a CORDIC.**  8 vectoring iterations per layer give r
  and θ; **one** 13×16 multiplier per layer then turns either `r·step_r`
  (circles) or `(θ+rot)·blades` (spokes) into the same 10-bit phase.  The
  CORDIC's 1.6468 gain is undone inside the per-frame constant `step_r`, never
  in the pixel path.

Because the DDAs wrap they carry no sign — **and none is needed**.  Concentric
squares want `max(|px|,|py|)`, and since both axes are scaled by the same
positive step, the CORDIC's own `|dx|` vs `|dy|` comparison has already picked
the winner.  Winner and the two signs ride down as three bits, and the
magnitude fold becomes a ten-bit complement plus one borrow.  That removes
every wide absolute value from the pixel path — worth ~240 LCs.

**Scale** is a mantissa/exponent split of the glided knob: `step = (256+2m) << e`
in Q8 phase units per pixel.  One sweep spans a period of 1024 px down to
4.0 px, continuously and monotonically, at constant octaves per degree of
rotation with no dead zone at either end.

**Honeycomb** is the hex Voronoi of a half-offset (brick) point lattice, so
both edge families fall out of linear bisector tests — `|u| = 512` for the
vertical edges, `|u| + 2|v| = 1280` for the slanted ones.  No squares, no
divides, no cell rounding.  Cells land 1024 × 1280 phase units, within 8 % of
regular.

## Everything per-frame goes through one shift-add engine

A fat combinational cone in per-frame logic caps Fmax exactly like a pixel-path
one does, so **nothing** here is left as a cone.  A single 12-iteration
shift-add engine sequences all eight products a frame needs — the 0.7071
diagonal fold ×2, the 0.6094 CORDIC-gain fold ×2, and the four DDA start
values — in ~110 cycles inside a ≥17000-cycle vertical blank.  The rest of the
frame terms come off a 6-step ladder at one adder level per cycle.

That engine is also the fit story.  The first build came in at **104 % LC**.
Three changes took it to 92 %: twelve 24-bit constant-fold registers collapsed
into the shift-add engine (~350 LCs), the 30-bit absolute-value registers gave
way to the sign/winner-bit trick above (~240 LCs), and the DDAs narrowed from
30 bits to 20 once it was clear nothing downstream needed the un-wrapped
magnitude (~150 LCs).

## Architecture

Streaming, **C_LATENCY = 16**, **no BRAM**, two pixel-path multipliers (one per
layer, shared between the circle and spoke roads) and one vblank shift-add
engine.  Everything else is adders, shifts, compares and slices.

```
acc         dx/dy per layer (pixel domain)      DDA px/py (phase domain,
c1/c2       abs -> max/min + octant flags        clocked at avid tap 10)
c3..c7      CORDIC, 2 iterations per stage
c8          gain strip + octant fold -> r, theta
c9          operand select (r | theta+rot)
c10/c11     two partial products -> 10-bit radial phase
c12         phase windows, sine table, diagonal fold
c13         stripe phase mux + hex/brick cell space
c14         all ten ink rules -> one mask per layer
c15         boolean blend -> ink / ground luma (chroma neutral since v1.1.0)
```

## Judgment calls

- **Duty cycles.**  The six grating textures run 50 % ink — classic moiré
  gratings, and the ratio that beats hardest against a second layer.  The tiled
  ones use line weights instead, tuned so cells read as cells: grid 18.75 % per
  axis, honeycomb ≈16 %, brick mortar 12.5 %.  Checker is a true 50/50 fill.
  **Weight** (S10) halves every one of those, which is also what turns the
  checkerboard into a windowpane — one threshold drives both.
- **Spokes phase mapping.**  The centre stays put and the phases rotate: X winds
  the fan a full turn, the slider counter-winds it a half turn.  Radial
  breathing was the alternative; counter-rotation won because it keeps the
  slider doing what it does everywhere else — sliding the front pattern against
  the back one — so the same gesture rakes fringes whatever is loaded.  Blade
  count (4–63) comes off the scale knob, so that knob *steps* on this texture
  alone; a blade count is an integer.
- **Alias clamp.**  4.0 px is the deliberate fine limit: 2 px ink, 2 px gap, still
  fully resolvable.  The interference at that end comes from the two layers
  beating against each other, not against the raster.
- **No anti-aliasing.**  Ink is binary.  Coverage estimation would need a
  reciprocal of the per-pixel phase step per layer, and the result would then
  have to survive a binary-transparency composite of two layers under two
  invert modes.  Grey fringing at every edge is a worse failure than a hard
  edge, so edges are hard and the fine clamp does the alias control.
- **Glide.**  One pole per frame at shift 4 — a ≈16-frame constant, ~0.27 s to
  63 %.  Fast enough to feel connected, slow enough that a flick reads as a
  swing.  Scale, X phase and Y phase glide; texture select and all five
  switches snap.  Since v1.1.0, S7 Glide Off bypasses it entirely: the
  frame sequence reads the targets latched at this vsync (no easing, and none
  of the glide path's one-frame lag), so modulators pass at full depth.  A
  0.2 s ease was rejected (Ron, 2026-11-15): it low-passes modulation above
  ~3 Hz.  Moire magnifies pot jitter (fringe spacing ~ pA*pB/|pA-pB|); if a
  resting knob shimmers, the fix is a +/-1-count hold (no delay), not easing.
- **Nothing trimmed.**  All ten textures shipped.
- **Switch rework (v1.1).**  The original Invert A / Invert B / Draw Order trio
  was replaced after it proved dead in use: invert is a half-period phase shift
  on seven of the ten textures, draw order is meaningless once the layers
  combine by boolean logic, and the background switch could only ever produce
  black-on-black.  Blend + Weight + Ground + Colour replaced them.

## Verification

**Sim-verified pixel-exact against the model.**  `fringe_model.py` is a
bit-accurate NumPy replica of the same integer pipeline.  Eight GHDL renders —
covering **all ten textures**, both invert modes, both backgrounds, both draw
orders, and a non-zero phase/slider frame — each match it **0 pixels different
out of 129600**.  That pins the DDA/CORDIC alignment, the shared multiplier,
the phase windows, every ink rule and the composite.

The phase test also nails the glide: the frame matched the model exactly at
**three** one-pole steps, which is what a four-frame sim should produce given
that the first vsync still glides toward the previous target.

Two real bugs fell out of it, neither of which a build catches:

1. `s_mbit` was declared `range 0 to 12` while the shift-add loop counts to 13.
2. `resize(-v_u, 10)` on a 12-bit signed folded the honeycomb's `|u| = 512`
   into 256 — a wrong-ink line through the cell edge once per period, wherever
   the phase landed exactly on zero.  Negate at full width and slice.

Worth recording for next time: two of the first test frames were **degenerate**
— black ink over a black ground renders nothing, so the layer under test was
invisible and matched the model trivially.  A composite test is only a test if
both layers are actually on screen; check the white fraction before believing
a 0 % mismatch.

## Timing (HX4K, no DSP)

All 6 configs pass, seed 1–2: HD **77.98 / 77.95 / 75.57**, SD
**74.87 / 76.99 / 73.10** MHz.  **7243–7274 / 7680 LCs (94.7 %)**, 0 EBR, no
PLL on HD analog or dual.  Not yet hardware-tested.

The v1.1 switch rework cost ~190 LCs (92 % → 94.7 %): the ink thresholds became
per-frame signals rather than constants, so five comparators per layer widened,
and the palette added three colour registers plus a chroma output path.

Read those HD numbers as **run-to-run** figures, not a property of the design.
An earlier build of nearly the same netlist landed at 74.64 / 74.56 / 80.79 —
router2 is nondeterministic and this design is **congestion-bound, not
depth-bound**: the critical path on the thin run measured **1.65 ns logic,
11.75 ns routing**.  So the lever for margin here is fewer cells, never more
pipeline stages — adding stages at 92 % fill regresses it, per the HX4K
high-utilisation rule.  The two CORDICs (~1200 LCs together) are the only block
big enough to matter, and cutting them below 8 iterations puts a visible wobble
on the spoke edges (~15 px at the frame edge for 6 iterations).

## v1.2.0, 2026-12-31 (approved review changes)
- **slow-sweeps-hop.** The glide's six fraction bits reach the picture. Scale: `v_kf(12 downto 0)` is the
  mantissa, `s_sb` / `s_step` / `s_stepy` in Q10 (seq state 4); DDAs `s_px` / `s_py` 22 bits; spoke rotation
  `s_rot` 14 bits a turn, blade factor `s_n16`; the start products take a 17-bit multiplier (`s_mplr`, 17 steps).
  The glide step (`s_grot`, `s_gph`) is rounded away from zero, so it lands exactly from both sides (it used to
  stop one count short from below). Measured, Diagonal on Diagonal, Sweep 697 to 701 at 720p: today three jumps
  of 3.7 % of the picture with still frames between, now 1.3 % down to 0.2 % in every frame. Circles and Squares
  still move their centre in whole pixels (the CORDIC takes integers).
- **ramps-jump.** Phase A, Phase B and Sweep travel 16 pattern periods at every Scale (one count = 2^14 in Q10,
  loaded into the start product's sum), Spokes one full turn on all three. The review proposed "the multiple of
  1024 nearest to 2 x step" per count; that number changes while Scale moves, and each change would throw the
  pattern by several periods, so the travel is one fixed number. A coarse pattern now slides farther per count
  than before and a fine one less; at the default Scale it is close to today's (20 periods). `s_loop` marks the
  looping textures; their glide takes the distance modulo 2^16 (short way round). Circles and Squares keep the
  old path (`s_mx` / `s_my`). Defaults converted: Phase A 769 -> 770, Phase B 543 -> 449.
- **knob-bottom.** `s_livea` / `s_liveb`: raw 0..9 is a label number only until the knob has read 10 or more.
- **more-presets.** Eight: all ten textures, all four blends, Fine and both grounds appear.
- **Once per field.** The glide steps only when active video was seen since the last step (`s_fresh`).
- Checks: Glide off, phases at the centre: old and new bit-identical for circles, squares, wavy, grid / hex at
  720p; diagonals differ by 0.6 % of the pixels (the step has two more bits). Power-up d = 16 / 15 / 12 at 720p /
  1080p30 / 480i (1.5 % of the pixels, the phase knob's rounding). Knob ends 0 and 1023 look alike.
- Speed: nothing moves by itself, so the same-speed rule does not apply. Stepped once per field: only the glide
  (`s_gacc`, in `p_frame`).
- HD Analog 6470 / 7680 LC, 2 RAM; 81.06 MHz (seed 1), 79.76 (seed 2). Latency 16.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 81.06, SD Analog 78.78, HD HDMI 88.79, SD HDMI 88.40, HD Dual 85.29, SD Dual 81.45, HD Standalone 75.36, SD Standalone 88.13; HD HDMI HSYNC +1.06 ns.

## Community port — fit for the stock SDK (v1.0.2, 2026-10-15)
- The stock LZX SDK builds 8 configs; its SD Standalone core is ~600 LC larger
  than HD. v1.0.1 packed to 8071/7680 LC there (HD Dual 7489).
- v1.0.2, two bit-exact changes:
  1. **CORDIC angle from a ROM.** The angle is Sum(+-atan_i) over the 8
     iteration directions (no wrap: |z| <= 1131). So instead of accumulating
     it stage by stage (`cordz`, 16 adders), the direction bits ride down the
     pipe, and a 256-entry ROM per layer (`C_ZROM`, 1 EBR each) turns them
     into z on the last stage's clock.
  2. **Serial glide.** The five glide accumulators step on one datapath while
     the arrays rotate (5 clocks). That happens at the end of each frame's
     sequence, after it has read them, using the targets latched at that
     vsync: exactly the update the next vsync used to make. There is no
     power-up pass: the initial accumulators already equal their initial
     targets x 64, so the original's first update was a no-op. An early build
     did a power-up pass, which raced the first frame sequence; the GHDL proof
     caught it.
- Proven bit-exact against v1.0.1: GHDL side-by-side, 40 frames (403 x 201
  raster), knobs and switches changing mid-picture, 0 mismatches in 3.24 M clocks.
- Packed LC (stock SDK): SD Standalone 8071 → 7620, HD Dual 7489 → 7056.
- Stock build: all 8 configs on seed 1; own HD timing (core without the Sync
  Out generator) 83.5/90.4/84.4 MHz Analog/HDMI/Dual.

## Resolution scaling (v1.0.3, 2026-10-17)
- **Before:** ring/spoke pitch, phase offsets and the centre were all counted
  in raw pixels and field lines. 720p came out 1.5x coarser than 1080p. SD was
  coarser still, and its circles were 2:1 vertical ellipses: interlace was
  detected from field_n toggling, and the core ties field_n high, so every
  field line counted as one line.
- **Now:** every coordinate runs in virtual 1080-line units, stepped from the
  timing ID (`registers_in(8)`, `f_vstep_x`/`f_vstep_y` as in mondrian). The
  steps are 1.0 at 1080p, 1.5 at 720p, and at SD 2.0 across (a 1440-wide 4:3
  window) by 1080/486 per frame line.
  - The CORDIC dx is a Q.1 accumulator. dy is the line's integer virtual row
    from one shared Q.8 accumulator.
  - The measured W/H that place the centre are counted the same way: SD reads
    1440 x 1080, 720p 1920 x 1080.
  - The vblank shift-add engine gains four products (12 in all). 8/9 give the
    per-line DDA step `step x ystep >> 8`. 10/11 overwrite `s_step` with the
    per-pixel step `step x xstep >> 1`, after its last plain-step use. Both
    are exactly `step` at 1080p.
  - The field_n interlace logic (`s_ilace`, `s_fpar`, the 2x DDA step, the
    odd-field +1) is gone. The timing ID's y step already spans two frame
    lines.
  - No bottom-field half-step offset: field_n never reads '0' on hardware.
- 1080p is bit-identical (diff1080: 0 px). The DDA/step changes reduce to the
  old values exactly at 1080p.
- At the finest Scale (4 px at 1080p) SD now aliases (~2 px horizontal,
  <1 line vertical periods). That is inherent; the defaults are clean.
- Build: `./build_programs.sh ron fringe` (router2). HD Analog seed 2 at
  78.60 MHz, HD HDMI 78.70, HD Dual 76.31. SD Analog 73.70, SD HDMI 75.30,
  SD Dual 71.28 (Fmin 27). All others on seed 1. 6591-6611 / 7680 LC (86 %),
  2 EBR. In standalone yosys it is smaller than v1.0.2 (LUT 4318 -> 4068),
  because the dead interlace muxes went.

## Glide switch, colour removed (v1.1.0, 2026-11-15)
- Ron's request: drop the S11 colour mode, move S7..S10 up one place, put a
  Glide on/off switch on S7. Map is now S7 Glide, S8 Meet, S9 Fringe,
  S10 Weight, S11 Ground.
- Glide On is unchanged (1/16 per frame on Scale A/B, Phase A/B, Sweep). Off is
  ZERO easing. Seq states 4 and 3 read `s_gtgt` (latched this vsync) instead of
  `s_gacc`, so it also drops the serial glide's one-frame lag. The rotation
  writes acc := target so a later switch to On glides from the knob position.
  A first draft used a 1/4-per-frame ease; Ron rejected it before it was
  flashed (it low-passes modulators).
- Colour removal: the 3-slot palette, the per-pixel source-region mux and the
  chroma path are gone. Output is `s_ink_y` / `s_gnd_y` with U = V = 512
  constant. The old mono path rendered exactly this, so the mono look is
  unchanged.
- Build: `./build_programs.sh ron fringe` (router2). HD Analog 74.82, HD HDMI
  75.06, HD Dual 77.86, SD Analog 73.45, SD Dual 79.28, all seed 1.
  **SD HDMI seed 3** (77.74; seeds 1-2 hit the 360 s router2 timeout).
  6510-6530 / 7680 LC (85 %, −80 vs v1.0.3), 2 EBR. HD Analog / HD HDMI
  margins are thin (+0.6 / +0.8 MHz); if a rebuild misses, re-run seeds before
  restructuring.
- **HW-validated 2026-11-15** (Ron flashed v1.1.0: "look good").
