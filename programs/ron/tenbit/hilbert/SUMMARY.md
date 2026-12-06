# Hilbert: one endless line

**v0.1.1 built 2026-11-28, not flashed.** Tenbit 3. Space-filling curves from a digit-by-digit transducer: the
screen is one line folded into a square-cornered labyrinth (Hilbert and seven relatives), drawn with one-pixel
anti-aliasing, the hue running along it and comets riding it. Presets are hand-written placeholders.

## The machine

- **Per pixel: the beam.** U (30 bits: 6 tile + 24 fraction) steps dU per pixel, V (24 bits) dV per line, in
  virtual 1080-line coordinates; a late copy of the beam at stage 10 feeds the sub-cell coordinates. The 8-bit cell
  index holds 4 x 4 tiles of 64 x 64 cells; tiles chain left to right (the Hilbert curve leaves a tile at the corner
  where the next one starts), so the colour and the line run on across the whole 16:9 frieze.
- **Per pixel: the transducer.** Six levels, two per pipeline stage. Each level reads one bit of cx and of cy and a
  3-bit state (one of the eight dihedral transforms of the canonical Hilbert square) and gives two bits of the curve
  position d, the next state and the directions of the steps into and out of that child (a 32-entry table, f_tt3).
  The cell's entry (exit) direction is the step at the deepest level whose child index is not the first (last).
  Top patterns (8 x 8 block paths in one EBR: Moore loop, column serpentine, double spiral) replace the tile's levels
  1..3; bottom patterns (4 x 4 Hamiltonian paths in the block's own frame, two EBR: serpentine, ring, Greek key)
  replace the two deepest. Snake (the raster) is direct logic.
- **Per pixel: the drawing.** The cell's piece (a straight run or a turn) in a canonical frame (a turn toward +a +b,
  a run along +a); distance to the legs with square ends at the chamfer, the chamfer's diagonal (x 0.6875 in its
  segment), Wall = the iso-line half a cell out. Weight w = clamp(K2 + 32 x camera, 1 px, 1/2 cell - 1 px);
  coverage = 8 + (w - D) / (one pixel / 8, rounded to a power of 2), 4 bits.
- **Per pixel: the colour.** d_cont = tile | d | progress along the piece (a mitre at turns); a 10-bit window of it
  (barrel shift by the K5 exponent) times (16 + m) / 16 (a 4-bit shift-add mantissa, exact wrap) plus the field's
  phase addresses the palette ROM (1024 x 32, tints precomputed); four comets per colour cycle from the same product
  (a 256 x 16 profile ROM) lift the luma. Compose: palette side and constant side blended by the coverage; output
  conditioning ([1 2 1] on Y, U, V; luma toward black), blanking gate.
- **Per line.** V += dV; the line start U += dUl (K4's shear).
- **Per field (vblank zone, "no avid for 1024 clocks").** Seven slots on one 34-bit serial multiplier: dU, dV, the
  half-width offset, the lean's per-line and start offsets, the K5 exponent, the camera mean; between them plain
  laws (P12 -> ez = 1.5 (1023 - p12) octaves Q8 with a per-raster floor, zoom from a 256-entry exp2 ROM; the mode's
  pattern selects; the K2 weight law; the K3 chamfer; colours). One shared glide (1/8 per field) for K2..K6, P12.
  Motion: colour phase (a cycle in 9 s), comets (a faster phase), the adaptive wave, drift 0.375 px per field.
- **Stored.** Palette 8 EBR, top patterns 1, bottom patterns 2, exp2 1, comet profile 1, camera cell store 1, sync
  ring 1, avid ring 1: 16 EBR.

## What it draws

At the defaults: Hilbert tiles one screen tall, chained across the frame, cells ~17 virtual px with a 0.37-cell
line; the spectrum runs along the line in patches that show the curve's locality (each 16-cell block a related
hue), comets running the path, the frieze drifting sideways (one tile in ~48 s at HD).

## Controls

| Control | What it does |
|---|---|
| K1 Mode | Hilbert (plain) / Moore (closed loop per tile) / Meander (serpentine of 8 x 8 blocks, each a 4 x 4 serpentine weave) / Spiral (double-spiral loop of blocks, ring blocks) / Key (Hilbert with Greek-key blocks) / Weave (Hilbert with serpentine blocks) / Snake (the boustrophedon raster itself) / Fret (Moore loop with Greek-key blocks) |
| K2 Weight | line weight: a 2-px hairline .. so fat the gaps become the hairlines (the maze inverts); in Wall the walls stay thin over the first half |
| K3 Corner | corners: square .. a 45-degree chamfer across the whole cell (the curve becomes an octagonal meander) |
| K4 Lean | the maze sheared left (0) .. upright (centre, deadband) .. sheared right (100 %) |
| K5 Flow | colour wavelength along the line: a few big patches per screen .. a tight band every couple of cells |
| K6 Camera | camera luma (AC-coupled) -> line weight and brightness, 0 .. 100 %: bright = fat lines closing to seams, dark = dim hairlines; a halftone made of one line |
| S7 Draw | Line (the curve) / Wall (the walls between cells that are not consecutive: the curve becomes the corridor of a perfect maze, pale walls on dim corridors) |
| S8 Depth | Uniform / Adaptive (blocks one level coarser, picked by a slow drifting wave, side by side like a quadtree) |
| S9 Fill | Stroke (colour on the line, dark ground) / Cell (every cell a tone from d, the line drawn dark: a mosaic of the curve's locality) |
| S10 Palette | Spectrum (full hue along d on a deep ground) / Duotone (indigo and vermilion inks by a high bit of d on paper) |
| S11 Source | Video / Osc (a slow two-lobe field at twice the camera's depth) |
| P12 Order | the visible recursion depth, a continuous log zoom over 6 octaves: 0 % a few bold cells per screen .. 100 % a line every ~4 virtual px (64 x 64-cell tiles, four rows) |

## Video

The camera makes the line a halftone of the picture: an 8-px luma box per camera cell, a one-pole vertical slew down
the screen (1/16 per line at HD), a horizontal slew, minus the field mean (AC-coupled, so a black input or K6 0 gives
exactly the camera-less picture), times K6. It sets the line weight (x32 into the Q12 weight: 2-px hairlines in the
darks, the gaps closed to thin seams in the lights; the sign per draw mode keeps the subject positive) and, in the
modes where the line is the light element, the line's coverage (x clamp(1 + camera / 64, 1/4, 1)), so dark areas also
sink toward the ground. A bear in front of a bright background reads as a dark bear with its ears, head outline and
muzzle at K6 100 %. The geometry, the curve and the colour never see it, so edges stay clean. Osc substitutes a slow
two-lobe field at twice the camera's level.

## Engine

Latency 27 clocks (C_LAT = processing_delay_clks), one latency in every state. Pipeline: 1 beam; 2-4 cell and block
coordinates, the adaptive wave, the top-pattern ROM; 5-9 transducer (two levels per stage); 9-11 bottom-pattern ROM;
10-12 the piece; 13-16 canonical frame, legs, chamfer, distance, progress; 13-16 weight; 17-18 coverage; 16-21 colour
window, shift-add mantissa, palette and comet ROMs (+ fabric register); 22 compose sides; 23 (Y - X) x coverage
(3 x 12 x 4 bits); 24 add; 25 clamp / off-avid; 26 [1 2 1]; 27 luma toward black; 28 gate. Generated avid (parity
vote) for the encoders. Multipliers: one serial (vblank), the three coverage products, the camera gain.

## Resolution

Virtual 1080-line coordinates: SD, 720p and 1080p show the same picture (4:3 SD the centre of it). P12's finest end is
held where cells would fall under ~3.6 real px: at 720p the top ~6 % of the slider and at SD the top ~13 % change
nothing (HD resolves the full climax). The drift is 0.375 real px per field, so relative to the picture it runs 1.5x
faster at 720p and 2x at SD than at HD. Interlace is detected from the timing ID only (field_n is tied high on hardware).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 26 (HSYNC +1.95 ns, data <= -0.97 ns, 85.32 MHz; chosen over seed 27 at +1.96 ns, which closed at only 76.21 MHz); the builder's router2 seed 1 was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh hilbert router2 26 hd_hdmi. Screen data: .heirloom_work/rb_hilbert/skew/.

v0.1.1 built 2026-11-28, not flashed. All six configs closed on router1, seed 1 (on v0.1.0 router2 stalled on SD Analog
for seeds 1 and 2, 900 s each, so the build uses NEXTPNR_ROUTER="--router router1"; dupin: no duplicate-input carries). Post-route
Fmax: HD Analog 88.68 MHz, HD HDMI 85.88, HD Dual 85.06, SD Analog 90.61, SD HDMI 89.03, SD Dual 84.80 (Fmin 74.25 / 27).
LC 7,190 .. 7,209 / 7,680 (93.9 % max, SD HDMI); 16 / 32 EBR.
vmprog: out/rev_b/ron/tenbit/hilbert.vmprog. Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh tenbit hilbert`.
GHDL renders against the integer model .tenbit_work/rb_hilbert/imodel.py (black input): 0 differing pixels at the
defaults at 720p and 1080p (hd_default) on v0.1.1 (the colour path changed); on v0.1.0, also with each of S7..S10 flipped, P12 at 0 and 100 %, and in
Hilbert, Moore, Meander, Spiral and Fret (K1 = 1023, the end-trap check). The diff found two RTL bugs, both fixed
before the final build: the coverage ran one stage ahead of the colour, and the top-pattern ROM word was one pixel
late after the curve moved to 6 levels. The camera / Osc path of the model is an approximation (same lobes, ~20 % of
pixels differ by weight at the lobe edges). SD (480i) and 1080i: the same picture; each field matches the model's field
raster except along horizontal edges (3 % / 5 % of pixels), the per-field half-line offset the model leaves out.
Key, Weave and Snake were not re-rendered after the top-pattern fix (it only touches top-pattern Modes).
v0.1.1 changed only the camera (gain, coverage, vertical slew) and the K5 mantissa: the default frames were re-diffed
(0 px), and one RTL bear frame matches the model's camera.png at K6 100 % (sims/v011_bear.png).

## Cut / deviations

- Modes: Luxburg, Z-order, Gray and Dragon are not in the set. Gray read like Z in the proto; Z-order and the Dragon (a
  closed (1 + i)-adic form) were built in RTL and cut for fit (the spec's cut order names Dragon); Meander, Key, Weave
  and Fret (table-driven top / bottom patterns) took their places; Spiral is table-driven (a double-spiral block loop
  with ring blocks).
- K3 is a chamfer (square .. a 45-degree cut across the cell), not quarter arcs (true arcs with sqrt ROMs were in v1,
  cut for fit). The glow skirt is cut (spec cut order). The weight breathing (+-10 %, 13 s) is not built.
- K4 is Lean (a shear), not Zoom: P12 is the zoom. P12 is a continuous log zoom over the self-similar curve rather than
  an order 1..8 cross-fade; its 0 % and 100 % pictures are the spec's (one bold U per tile .. a line every ~4 virtual
  px). The curve inside a tile is order 6 (64 x 64 cells) so the whole tile, and so every Mode's top pattern, is on
  screen at the default; the climax comes from four rows of small tiles.
- K5 moves in 1/16-octave steps (a 4-bit shift-add mantissa instead of a multiply, v0.1.1; v0.1.0 had quarter
  octaves), so turning it still recolours the line in small steps.
- S8 Adaptive is driven by the slow wave only (the camera does not raise the local order); blocks are one level
  coarser, at a fixed block size.
- The first ~4 columns at the left edge are black, and this is structural: the shell's generated avid starts 2-3
  clocks after the source's (its start is picked to keep the hsync parity the encoders pair U / V by, HW-confirmed on
  cubist and aurora), and the blanking gate must send neutral black outside it. It shows as a thin dark edge on the
  Duotone paper and a sliver where a line meets the left edge; left as is.
- Thin-line check (hard one-row features >= 24 px that are flat above and below): none at the defaults, P12 0 / 100 %,
  K2 0 / 100 %, any Mode or switch. The 2-px anti-aliased hairlines (K2 0, Wall, the P12 climax) are lines by design.

## v0.1.2: stock LZX SDK rebuild (2026-12-05)

- Latency 27 -> 28 clocks: 1 IO-align pad stage after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 86.90 / 91.67 / 82.43 / 84.71 MHz (analog / HDMI / dual / standalone), max 7,149 LC. Not yet flashed on the new core.
