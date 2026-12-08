# Chirp: two black holes merging, a two-armed spiral of gravitational waves shaking a grid in perspective

**v0.1.0 built 2026-12-07, not flashed.** Tenbit #15, concept round 6 (Ron approved it from the concept renders).
Two black holes circle ever faster. The gravitational waves they send out form a two-armed spiral of stretched
and squeezed space that shakes a grid laid across the orbital plane, seen in perspective. As the orbit shrinks the
arms wind tighter and the strain grows; at the top of the slider the holes merge and ring down. A scope along the
bottom draws the waveform: the rising chirp the LIGO detectors recorded. Presets are hand-written (Init, Early
Inspiral, Merger, Neutron Stars, Lab Rings, Dark Grid, Background).

## The machine

- **Per field: the binary's physics.** A microcoded engine works out the binary's state for the field. The
  physics is a leading-order inspiral (Omega ~ (eta tau)^(-3/8), phase ~ tau^(5/8), amplitude ~ Omega^(2/3)),
  joined at the peak to a ringdown. It then fills a radius table, 128 entries over log r (16 per octave, r = 16 ..
  4096 plane px). Each entry holds what a point at that radius sees in RETARDED time (the binary as it was r / c
  ago): the orbital phase, its step to the next entry, the strain size, the push size and the emitted frequency.
  - The engine also writes the scope trace (W / 8 + 2 samples of the waveform over the last 612 M) and the
    field's constants: the horizons' screen circles, the camera's delay, the Osc blob's place, and the floor.
  - The table goes into the idle bank of two; the banks swap at the next vblank after the engine halts.
- **Per line: the perspective floor.** The engine's LINE routine runs once per line, in front of the field program.
  - T = N / den is the floor's reciprocal for the row. From it come X0 and dX (so X is a DDA along the line, with
    no per-pixel multiply) and the row's plane Y.
  - It also produces the grid's anti-aliasing gradients and the far-edge fade, the scope band's rows, the
    horizons' rows, and the Background wave's start and step.
  - It leaves a record of 11 words that a copy sequencer moves into the pixel path in hblank.
- **Per pixel (one pixel a clock, 46 stages).**
  - The polar step: X DDA -> log2|X| -> u = log2|X| - log2|Y| -> g(u), theta(u) tables -> log2 r and the angle phi
    (a log-domain polar converter, no CORDIC).
  - The spiral: the radius-table read at log2 r, with the phase interpolated between entries ->
    psi = 2 Phi_ret - 2 phi (+ the camera's delay) -> the strain shape and sign from a psi table.
  - The transverse push: the push = strain x 22 px x K4 along the unit tangent, as exp2 of log sums (two exp2
    units, no multiplier). The grid is drawn at the pushed coordinates.
  - The grid line: coverage = (log distance - log gradient) through a 1024 x 4 AA table, faded to its mean where the
    lines crowd under ~3 px (toward the far edge).
  - Horizons: a square DDA of d^2 - R^2 in each hole's screen window gives the shadow disc and the photon ring (a
    neutron star in Neutron stars mode).
  - Colour: the ground takes the strain's colour. The side picks warm or cold, the size the brightness, and the
    emitted frequency the temperature, from a 512 x 24 palette table. Then one max-weight mix of grid line / seam /
    horizon / scope trace.
- **Stored:** the two radius-table banks, the scope trace (one bank at HD and 720p, two at SD), the register
  file, and the camera's 8-px cells.

## What it draws

- **Default** (Binary, Mass ratio 1:1, Grid 57 %, Strain 50 %, View 69 % = about 36 deg down, Camera 100 %, Ember,
  Grid, Tint and Scope on, Merger 50 %):
  - two black horizons with thin photon rings near the centre;
  - a two-armed spiral wound tighter toward the middle, amber on one side of each arm and blue on the other, on a
    pale grid that swings sideways across every arm and fades into the far edge;
  - a green trace along the bottom drawing the same wave as a slowly rising tone.
- **Motion:**
  - The binary orbits and the arms turn with it: slowly at 0 % and about once a second near the merger.
  - The view wobbles +-2.5 deg.
  - All rates are scaled by the field period from the timing ID, so the motion runs at the same speed in seconds
    on every timing.
  - A motion pair 1 field apart at 720p changed 53 % of the pixels.
- **P12 Merger** is the binary's life on a logarithmic clock:
  - 0 %: a wide slow orbit, long faint arms and a slow sine on the scope.
  - Rising: the orbit shrinks, the arms wind tighter and brighter, and the tone climbs.
  - The top 8 %: the plunge, the last burst racing out, one hole and the ringdown. Held at the top, it replays
    every ~8 s.

## Controls

| Control | Does |
|---|---|
| K1 Mode | Binary (two black holes; default), Neutron stars (no horizons: two bright stars, then a kilonova debris spiral after the merger), Extreme mass ratio (a small body on a zoom-whirl orbit round a big hole: bursts, zoomed out), Triple (the inner pair's spiral circling a third body), Lab (the detector's view: a far source's long plane wave through the grid, looking straight down, rings forced), Background (a second, far source's plane wave crossing the spiral: an interference field), Precessing (the arms swell and fade with a wobble in time), Flyby (two holes passing once on an open orbit: one burst and the step it leaves). 8-way stepped, label-index default decode, end exceptions on the hysteresis |
| K2 Mass ratio | equal masses .. 1:10: the lighter hole swings wide, the arms go lopsided, the chirp comes on more slowly; default 1:1 |
| K3 Grid | grid pitch: a few big cells .. a fine mesh (3.7 octaves); default 57 % (the hero's pitch) |
| K4 Strain | how big the shown strain is: straight grid lines and faint colour .. the grid swinging about half a cell across every arm; default 50 % |
| K5 View | the view's tilt: straight down onto the orbit (0 %, 90 deg) to a low grazing look (100 %, 12 deg); default 69 % = 36 deg down |
| K6 Camera | how far the subject delays the waves: 0 % = the clean machine, 100 % (default) = half a cycle |
| S7 Palette | Ember (amber and cyan, hotter for faster waves) / Aurora (violet and green) |
| S8 Grid | Grid (lines) / Rings (a ring round every node, pulled into an ellipse by the strain) |
| S9 Tint | On (the ground takes the strain's colour; default) / Off (a dark ground, the strain's colours on the grid lines) |
| S10 Scope | On (the waveform along the bottom, with graticule and ticks; default) / Off |
| S11 Source | Video (default) / Osc (a slow drifting diamond blob through the camera path: a mass passing across the waves) |
| P12 Merger | the binary's life on a logarithmic clock: 0 % early inspiral .. 92 % the peak .. merger and ringdown; held at the top (99 %+) the merger replays every ~8 s; default 50 %. Extreme mass ratio and Flyby run their own clocks, so there P12 sets the whirl count (1.5 .. 4 turns a pass) and how close the holes pass |

## Video

The camera is mass: where the subject is bright, the waves arrive late (filter-then-quantise, as kikuchi).
- Each 8-px cell sums its luma. A vertical one-pole (1/4 per line) per cell is held in block RAM, and horizontal
  slews (1/8 per clock) smooth this line's and the last line's states.
- The result is quantised to ONE step: bright or dark. A bright cell adds K6's delay to psi, so at 100 % the arms
  flip crest for trough over the subject.
- A bright seam is drawn where the level changes, from 2 px back or from the last line: the wavefronts break
  along the subject's outline.
- A black input is all dark, so Video with no signal is the clean machine.
- Osc substitutes a soft diamond blob (about 600 virtual px corner to corner) that drifts on a slow Lissajous
  path through the same cells.

## Engine

- **Field engine (hardline/flute lineage).**
  - 16-bit microcode words (1,507 of 1,536), a 37-bit accumulator and a 256 x 32 register file.
  - Serial 18 x 18 multiply (17 steps: a shift through the adder's A input), a 17-step non-restoring divide (two
    clocks a step), normalise, a 3-deep call stack.
  - A table interpolator (a 9-step serial lerp on the 256 x 16 function table: log2, exp2, sine, the inspiral's
    log P(u) and log Omega(u), the ringdown phase, the envelopes).
  - The line routine is taken in front of an LD, LDI, IN or HALT (the accumulator is dead there); a vblank FRAME
    routine sets up the floor.
  - One adder writes the accumulator; every decision reads registered values: the divide's quotient bit and next
    step are read from the accumulator the last step left.
- **Run length.** HD and 720p finish a run inside every field. SD is slower: 480i takes 3 fields a run (4 in
  Extreme mass ratio, Precessing and Flyby), 576i 3, 480p and 576p 2.
- **Shell (lozenge / argand lineage).**
  - A generated, parity-locked avid and the sync delay in a 256 x 4 block-RAM ring.
  - Output conditioning: [1 2 1]/4 on Y, U and V, luma 13/16, the blanking gate.
  - Virtual 1080-line coordinates; colours in the hardware convention (u = Cr).
  - Latency: picture 48 clocks, syncs 52; processing_delay_clks = 52.
- **Memories (26 EBR on HD Analog):** sync ring 1, camera cells 1, pixel delay rings 4, radius table 2 (2 banks x
  128 x 32), scope 1, register file 2, log2 1, g / theta 2, psi 1, AA 1, palette 3, function table 1, microcode 6.
  Every written RAM has no_rw_check.
- **First engine-core synthesis** (the spec's plan in the shell): LUT 5,563 / CARRY 1,715 / FF 3,739 / 25 EBR,
  about 9,658 packed LC, twice the budget. This led to the lean redesign: one per-pixel log unit, the per-line
  floor in the field engine, no lens.

## Resolution

- **1080p** is the reference.
- **720p** shows the same picture (virtual coordinates). Grid lines and the trace are in real pixels, so they are
  relatively about 1.5x heavier.
- **SD** shows the centre 4:3 of the same picture: round horizons, the sides lost. Lines and the trace are
  relatively heavier again. The scope has one sample per 8 real px, so its trace is a little more faceted.
- **SD update rate:** the spiral updates every 3 fields at 480i (20 Hz), 4 fields (15 Hz) in Extreme mass ratio,
  Precessing and Flyby; 576i every 3 fields; 480p and 576p every 2. Motion keeps real-time speed, just in
  coarser steps.
- **Interlaced timings:** field_n is tied high on the hardware, so 480i / 576i / 1080i draw each field whole: half
  the vertical detail, the same picture in both fields.
- **Start-up:** for the first run after power-up or a source change (one run, under 0.1 s at SD) the engine has not
  yet measured the width, so the scope shows only its first segment.

## Status

- **Build** (stock LZX flow, router1, `.kinetic_work/tools/build_queue.sh tenbit chirp`, 2026-12-07) with
  `[firmware] seed = 2`: 8/8 Completed, no "HD timing not met", every bitstream iceunpack OK,
  `out/rev_b/ron/tenbit/chirp.vmprog` (682,208 bytes). Rebuild: `./build_set.sh tenbit chirp`.

  | Config | Fmax (routed) | Seed | LC / 7680 | EBR / 32 |
  |---|---|---|---|---|
  | HD Analog | 85.14 MHz | 2 | 7,219 | 26 |
  | SD Analog | 86.68 MHz (27 MHz target) | 2 | 7,405 | 27 |
  | HD HDMI | 83.63 MHz | 2 | 7,247 | 26 |
  | SD HDMI | 89.06 MHz | 2 | 7,304 | 29 |
  | HD Dual | 84.42 MHz (ADV7181C); ADV7611 87.94 MHz | 2 | 7,378 | 27 |
  | SD Dual | 74.02 MHz | 2 | 7,498 | 30 |
  | HD Standalone | 79.72 MHz | 2 | 7,320 | 26 |
  | SD Standalone | 78.88 MHz | 3 (seed 2 killed at 300 s) | 7,452 | 29 |

  - The stock log prints one Fmax per config. HD Dual's second clock (ADV7611, 87.94) comes from routing the
    same netlist (byte-identical json) with the same nextpnr command and seed 2.
  - SD Standalone closed on the Makefile's fallback seed 3: its bin is byte-identical to a seed-3 route of the
    same netlist. Seed 2 hung on the core's own self-add carries (u_core_top.sync_out_gen: dupin's only 2 hits);
    dupin shows 0 `CARRY I0==I1` from program logic in every HD netlist and in SD Standalone.
  - **Seed 1** misses HD Standalone (72.52 MHz; HD Analog 81.80, HD HDMI 80.85, HD Dual 75.96 / 88.90 pass),
    so the TOML pins seed 2. A seed-3 HD Standalone route of the final netlist was stopped unfinished once seed 2
    had passed all four HD configs.
  - **Earlier netlists:** lean3e and lean3f were also routed on seeds 2 and 3, and each seed missed HD Standalone
    or HD Dual's ADV7181C clock (65-74 MHz). lean3h (seed 1) missed HD Analog 71.11, HD HDMI 73.71 and HD Dual
    66.94 (HD Standalone 76.39), with the divide's sign path critical; lean3i made the divide two clocks a step, so
    every decision reads the registered accumulator.
- **Over the LC target:** 7,219 LC on HD Analog (94 %) is above the 7,000 target, just under the 7,250 ceiling.
  SD Dual is at 7,498 (98 %). HD HDMI (7,247) leaves 433 free cells for a pin-skew re-placement. No pin-skew
  screening was done (the orchestrator's step).
- **Checks:**
  - GHDL 720p60 decimation 1 against the integer model (imodel.py, the RTL's widths): the final RTL's default
    frame is bit-exact (0 px differ).
  - Earlier revisions whose 720p default is bit-identical to the final's (the later changes were engine-internal
    and timing work) also matched the model at 0 px: every switch flipped alone, P12 0 % and 100 % (lean3f),
    K1 1023 Flyby, K1 320 Extreme mass ratio, K1 576 Lab (lean3e), and the selfie camera frame (lean3e).
  - A motion pair one field apart: 53 % of the pixels change.
  - NTSC (480i, decimation 1, final RTL, 4 warm-up frames) draws the centre 4:3 of the same picture. The
    captured pair straddles a table swap: the later field shows the full scope trace from its own run's bank,
    the earlier one still shows the start-up run's stub (see Resolution). No torn trace.
  - 1080i5994 (lean3e) draws the same picture.
  - hd_default.png: 1080p2997 decimation 1 (lean3e RTL), clean at 100 % (system centre, scope).
  - scan.py: 0 files, 0 sites. check.sh clean.

## Cut / deviations

- **The lens is cut entirely** (the spec's cut order allowed the weak lens and one hole's lens). The grid is not
  bent round the horizons; the horizons are shadow discs with thin photon rings. It was cut to fit.
- Also cut, all from the cut order: the highlight, the flux glow, the shading, and Background's second far source
  (Background has one plane wave crossing the spiral).
- **The merger flash is cut** (no light field left in the table word). The merger itself is kept: the plunge,
  the last burst and the ringdown over P12's top 8 %.
- **Thin-line check** (integer model, 1-row hard horizontal runs of 24 px or more): clean at the default, P12 0 /
  100 %, Modes 0, 1, 3, 4, 5, 6 and every switch flip. Extreme mass ratio has 5 short runs (rows 132-134, 26-28
  px; rows 609-610, 32-48 px) and Flyby 2 (row 288, 67 px). These are worth a look on HD HDMI for bars.
- **Hardware uncertainties:**
  - Nothing has been flashed.
  - The scope's SD double bank and the engine's multi-field runs at SD have only been checked in sim (NTSC frames
    after 4 and 2 warm-up frames).
  - The table interpolator and the line routine's slack at SD (112 clocks a line) are model numbers.
