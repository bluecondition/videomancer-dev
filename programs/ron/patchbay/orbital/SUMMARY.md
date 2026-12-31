# Orbital: hydrogen orbitals as a patch

## v1.1.0, 2026-12-31 (approved changes of the published-set review)

- Camera: the octave offset of the camera's log level is +760 instead of +1536, so K6 = 100 % is what 35 % was
  (Osc too). Below 4 counts K6 now switches the camera off (the glide stops 1-2 counts short of 0).
- Paper (S9): the colouriser is written with its ramp the other way round, pale rims to dark cores (63 - 3/4
  level); in Lines the ink keeps to the dark half. Black is untouched and the pixel path is the same.
- Contour lines: the slope is now taken from the band phase itself (Q8), across over two pixels and down against a
  running average of the rows above in the line store; a line is every pixel within one slope of the band edge, so
  it is two pixels wide at any slope. The interpolation fractions of the angle and ratio tables went from 3 to 5
  bits: the 3-bit angle fraction was the main cause of the comb. The width half of the K4 table is gone.
- Presets: Neon Lines has K1 = 512 (middle of 3d) on Black; Big 1s has K2 = 760, K6 = 700. Init comes first.
- K1 and K5: the label-index decode holds only until the knob has first been past the labels (s_live0, s_live4).
- Top edge: on the field's first line the slews take the plain cell average (s_fln), nothing from the last picture.
- Same speed in every format: 1080p30 is unchanged; spin and beat count eighths of its step per field (s_spd).
- Timing: the level clamp moved one stage ahead, to 32 (same values), which cleared the slowest path.
- Numbers: 6,815 cells, 23 block RAMs, HD Analog 91.2 / 91.0 MHz (seeds 4 / 1), HD Standalone 89.2 MHz (seed 4), SD Dual
  7,059 cells and 27 block RAMs. Nothing left out.
- Build (stock LZX flow on core 1.0.3, seed 4, 8 of 8): MHz HD Analog 91.17, SD Analog 88.18, HD HDMI 86.16, SD HDMI 86.06, HD Dual 84.63, SD Dual 79.99, HD Standalone 89.17, SD Standalone 88.06; HD HDMI HSYNC -1.15 ns.

**v0.1.0 built 2026-11-29, not flashed.** Patchbay (wave 3). A polar coordinate generator drives a radial
function generator (a damped wavefolder, r^l (c0 + c1 r) e^(-r/n)) and an angular waveshaper (associated Legendre
lobes); their product psi is banded on log density by a staircase colouriser, the sign of psi picks a warm or a
cool hue family, and an LFO at the beat rate mixes the next angular state into the cloud so it sloshes and beats.
Presets are hand-written placeholders.

## The patch

    H / V ramps (centred, virtual 1080-line coordinates) -> polar coordinate generator (log2 r and angle,
         from log2 |x|, log2 |y| and a ratio ROM: no multiplier, no divider)
    log2 r -> RADIAL function generator (damped wavefolder, n - l - 1 zero crossings), evaluated in the log
         domain per pixel: log|R| = l log r + log|c0 - r| - r log2e / n + LN (two exp2 converters, one log
         converter); K1 picks the rung, K2 Zoom shifts log r
    angle + SPIN integrator (K3) -> ANGULAR waveshaper: a 128-entry table Y(t) = c0 + sum c_j sin(j t),
         rewritten every field
    LFO at the beat rate (P12 EXCITE sets mix and rate) -> cos -> the next angular state l + 1 mixed into Y
    RADIAL x ANGULAR -> multiplier (in the log domain, an adder) -> psi, its sign from both factors
    camera luma -> 8-px cells -> vertical slew -> horizontal slew -> AC coupling (minus the field mean)
         -> x K6 -> + psi (log-number-system adder)      (S11 Osc: a drifting triangle lattice instead)
    log |psi| -> staircase quantiser (K4 Bands) -> colouriser RAM (S10 palette, S8 Sign / Mono)
         -> chroma transform (K5 Colour)
    |grad log psi| (finite differences) -> anti-aliasing class (soft band edges, fine bands blend flat)
    below the 2^-8 floor (the nodal planes and ring, the far cloud) -> the ground (S9 Black / Paper)
    S7 Lines: the staircase edges only, on the ground (a contour plot)

## What it draws

At the defaults: the 4d orbital (m = 1 slice) filling the screen height. Four big outer lobes in alternating
warm (orange, scarlet, crimson rim, gold core) and cool (cyan, azure, navy rim, pale core) families, banded
from a hot core to a dim rim with about ten contour bands per lobe and thin pale fringes on the band edges;
a black nodal cross through the centre and a black nodal ring around a small inner four-lobe rosette with
the colours reversed (the nodes are where |psi| falls through the floor to the ground). The rim bands carry the cloud out to the screen edges; black only past the 2^-8 floor
in the corners.

Motion at the defaults: the whole cloud turns slowly (one turn in 42 s, so the 4-lobe figure
repeats every 21 s) while a 3-s beat mixes in a little of the 4f state: the lobes swell and shrink in
alternate pairs and the figure sloshes from side to side. The two rates never lock together.

## Controls

| Control | Module | What it does |
|---|---|---|
| K1 Orbital | radial generator + angular waveshaper (rung selector) | nine stepped rungs 1s, 2s, 2p, 3p, 3d, 4d, 4f, 5f, 5g (zones of 1024 / 9, 8-code hysteresis, both ends always reachable); each rung auto-scaled to fill the frame; 640 = 4d (default) |
| K2 Zoom | polar generator (radius scale), bipolar | log r shifted by +-1.5 octaves (0.35x .. 2.8x), glided; 0 = a small orbital on black, 1023 = the core lobes fill the screen |
| K3 Spin | angle integrator (rotation rate), bipolar, square law, +-8 deadband | right of centre turns one way, left the other; centre stops the turn (the beat keeps going); full = one turn in 1.7 s; 620 = 42 s per turn |
| K4 Bands | staircase quantiser (step) | bands per density octave, square law, 5.6x range: 0 = four or five broad bands per lobe, 1023 = fine lace that fades into a smooth gradient where bands fall under 2 px |
| K5 Colour | colouriser output (chroma transform) | eight colourings (U / V swap and inversions): Magenta, Green, Azure, Coral, Textbook (centre, default), Reverse, Lime, Orchid; 8-code hysteresis, the ends always reachable |
| K6 Camera | source level into the psi adder | 0 % = exactly the black-input picture; 100 % (default) = the subject's light and dark areas push psi positive / negative: the scene appears in the two hue families with black outlines, the orbital core stays on top |
| S7 Look | colouriser mode | Bands (default) / Lines: only the band edges, as thin coloured contour lines on the ground (the spec's Cloud look was cut for fit) |
| S8 Phase | colouriser family select | Sign (default: warm + lobes, cool - lobes) / Mono (all lobes warm; the nodes still show) |
| S9 Ground | floor comparator's ground | Black (default: black nodal lines, ring and corners) / Paper: a cream ground, the orbital as a textbook plate; the nodes become paper-coloured gaps (with S7 Lines: coloured contours on paper) |
| S10 Colours | colouriser palette | Textbook (orange / cyan) / Neon (green / magenta) |
| S11 Source | adder's source input | Video (default) / Osc: a drifting triangle lattice replaces the camera: a quilt of warm / cool diamonds with the orbital core in the middle |
| P12 Excite | superposition mixer + beat LFO (headline) | mix angle 4 deg .. 52 deg and beat period 5 s .. 1.5 s: 0 % = a nearly pure orbital with a faint beat; 50 % = strong sloshing from side to side; 100 % = past an equal mix: lobes merge and split into an asymmetric shape that swings hard (the climax) |

## Video

- **Video (default).** Camera luma, (Y >> 2) - 16, summed over 8-pixel cells, slewed down the screen (one
  pole, 1/8 per line, a 12-bit state per cell in a block RAM) and across (one pole, 1/8 per pixel), minus the
  previous field's mean luma (AC coupling: the sum times 2^26 / pixels on the writer's multiplier), times K6, is added to psi
  by a log-number-system adder (Mitchell log of the camera, the F+ / F- correction ROM). Bright areas push
  psi positive (warm family), dark areas negative (cool), with a black nodal outline where the camera
  balances the cloud (the floor). Because psi falls off exponentially, the camera rules the outer cloud and the orbital
  core stays on top. The bear is recognisable at 100 % (camera.png). With a black input the picture is the
  patch alone.
- **Osc.** The shell's drifting triangle lattice takes the camera's place at the camera's gain.
- The displayed camera runs about 30 px ahead of the orbital (invisible); at each line end it holds the last
  cell for 31 clocks, so there is no stripe at the right edge.

## Engine

- **Per field (vblank zone, "no avid for 1024 clocks").** Glides on K2, K4, K6, P12 (1/8 per field, +-2-code
  deadband); stepped K1 and K5 with end exceptions; rung constants from ROM (l, c0, the sign, log scale,
  LN, decay); zoom and frame scale; the spin integrator (20 bits); the excitation angle and beat LFO; the
  K4 table (band step, its reciprocal, the anti-aliasing thresholds). One serial shift-add multiplier (a load
  clock + 10 bit-steps, 13 clocks a product) forms beta = sin(e) cos(beat), the six coefficients c_j = (cos e B_l[j] + beta B_l+1[j])
  / 256, streams the 128-entry angular table Y and its slope into a block RAM, then scales the camera mean;
  about 9,400 clocks from the zone start (the real NTSC vblank allows ~14,500). The colouriser job fills a
  256-entry RAM (family x band x sub-step) from the palette ROM.
- **Per line.** The camera's vertical slew (cell store); the quarter-resolution line store of log |psi| for
  the vertical gradient.
- **Per pixel (44 clocks, one latency in all modes).** Beam in virtual coordinates; log2 |x|, log2 |y| (msb,
  normalise, correction ROM); ratio ROM -> log r and the angle; two exp2 converters and a log converter
  give log |R|; the angle plus spin reads Y (interpolated, 3-bit fraction) -> log |Y|; log |psi| =
  log |R| + log |Y|; the camera's LNS add; level -> band phase (one small multiply) -> band and sub-step;
  the gradient from horizontal differences and the line store gives the anti-aliasing class (bands under
  2 px blend flat); colouriser RAM; K5 transform; the ground below the floor; output conditioning
  (chroma [1 2 2 2 2 2 2 2 1] / 16 with the per-line resync, luma [1 2 1], luma 13/16) and the blanking gate.
- 24 / 32 EBR.

## Resolutions

Virtual 1080-line coordinates from the timing ID: the same picture at 720p and 1080p. SD (NTSC rendered at
decimation 1): each field draws the whole cloud with the ring round once woven; the 4:3 frame shows less of
the 16:9 width, so the outer lobes are cropped at the sides (the rim bands still reach the edges). 1080i: both
fields draw the same lines (field_n is tied high on hardware), same geometry as 720p. The vblank writer needs
~9,400 clocks: fine on hardware (NTSC ~14,500) but longer than the tester's fake 8-line SD vblank, where a run
finishes over two fields (sim only).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router1 seed 18 (HSYNC +1.91 ns, data <= -1.32 ns, 80.62 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh orbital router1 18 hd_hdmi. Screen data: .heirloom_work/rb_orbital/skew/.

Built 2026-11-29 with router1 (NEXTPNR_ROUTER="--router router1"; the polar-chassis rule, and router1
beat router2 on the pre-fix netlist: 69.2 vs 66.4 MHz). All six configs closed on seed 1. Post-route Fmax
(Fmin 74.25 HD / 27 SD):

  | Config | Seed | Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | 1 | 77.64 | 6,978 |
  | SD Analog | 1 | 80.35 | 6,989 |
  | HD HDMI | 1 | 77.72 | 7,003 |
  | SD HDMI | 1 | 83.30 | 6,988 |
  | HD Dual | 1 | 74.79 (thin margin) | 7,001 |
  | SD Dual | 1 | 76.64 | 6,999 |

6,978 - 7,003 / 7,680 LC (91 %), 24 / 32 EBR. iceunpack OK x6; the packed config carries the new labels
(Ground / Paper, the K5 names, the presets). No pin-skew seed screening. dupin: 0 duplicate-input cells; scan.py:
0 sites. Rebuild: `./build_set.sh patchbay orbital` (router1: `NEXTPNR_ROUTER="--router router1"`).

## Cut / deviations

- K1 is a stepped selector of the nine rungs, not a continuous crossfade between them. The crossfade needs
  two radial states at every pixel; that version did not fit (10.5k LC). Each rung is auto-scaled, so a step
  changes the figure, not its size.
- S7 Cloud (sampled-and-held noise against the density) was cut, the spec's first cut; S7 is Bands / Lines.
- The second state shares the angular table, the spec's second cut: P12 mixes the next ANGULAR state
  (l + 1) into one table, and both states use the base rung's radial function. The beat is a real
  superposition beat of the angular parts.
- S9 Nodes (the explicit nodal-line comparator) was cut, the spec's third cut, to bring the program from
  7,439 to about 7,000 LC. The nodal lines and ring still show at the defaults as the gaps where |psi| falls
  below the 2^-8 floor (slightly thinner near the core than the drawn lines were). S9 became Ground: Black /
  Paper (a cream textbook-plate ground), a near-free look flip.
- Default rung 4d, not 3d: 3d has no radial node, and the spec's default picture asks for four lobes AND a
  black nodal ring.
- Banding is on log |psi| (equal density ratios per band) down to 2^-8 of the peak, so the dim rim bands
  reach the screen edges instead of a single figure on black.
- The camera adds to psi (signed, AC-coupled), not to the density: the density add never made the bear
  readable in the model.
- Angular parts are the m = 1 slices for l >= 1 (lobes plus nodal cones as straight lines through the centre).
