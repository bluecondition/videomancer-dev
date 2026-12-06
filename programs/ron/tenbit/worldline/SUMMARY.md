# Worldline: the wave equation stepped down the screen

**v0.1.0 built 2026-11-26, not flashed.** Tenbit 5. A string of cells obeys the one-dimensional wave equation; each
row of the picture is one time step, so the screen is a space-time diagram: pulses from emitters along the top draw
their world-lines as slanted bright lines that cross in diamond lattices, reflect off the walls and bend in the medium
(a space-time lens by default, eight media on K1). The camera slows the medium and exposes the waves. Presets are
hand-written placeholders.

## The machine

**Per cell (every token of the row; 960 cells of 2 px at 1080p, 640 of 2 px at 720p).** A leapfrog step in the
conservative flux form, one multiply per cell:

    F[j]   = c2[j] (u[j] - u[j-1])            the flux through the interface left of cell j
    u'[n]  = 2 u[n] - u_old[n] + F[n+1] - F[n] + src[n]  (- (u[n] >> 4 - u_old[n] >> 4) in the sponge bands, Open walls)

- c2[j] = 4 c2tab[j] - camera luma x K6 - lens(x) x lens(t), floored at c2tab / 2 (10 bits, 1.0 = 1024).
- u is 16-bit signed (1.0 amplitude = 10240), saturating; sum(u) is conserved exactly by the flux form, so a varying
  medium leaves no tails and nothing drifts.
- src: each emitter injects F_e into its cell and F_e / 2 into each neighbour ([1 2 1] / 4).
- Display: the gained value of the cell and its left neighbour interpolated at the pixel's half-cell fraction;
  |u| / 0.8 in 64 levels and the sign pick a palette word (palette x display x sign x level).

**Per row.** The row's decay (d -= d x g / 65536, the K4 fade), its lens / horizon factor (Lc x profile(row)), the
emitters' drive time E = t x dq.  The source scanner walks the 16 emitters left to right with the row's cells; for
each it reads the cell, the phase P, and two pulse-table samples g(E + P), g(E + P - dq); F = their difference
(Drive: a quarter-period Hann pulse each period, alternating sign, starting at the emitter's first full period;
Pluck: one pulse at the top).

**Per field (vblank zone).** One serial multiplier (20-bit, a right-shifting accumulator with preloadable high half)
runs 12 global slots (wave speed squared, decay, camera gains, camera mean, drive rate from an exp2 ROM, emitter
amplitudes, lens strength, medium pitch and phase, taper span), 2 slots per emitter (the phase P = PHK + drive phase -
k x stagger; the cell = position x cells per virtual cell, rounded) and 64 pulse-table slots (Hann x amplitude, one
table for the full emitters and one for the newest, fading-in emitter).  Then the table writer walks 1024 virtual
cells and writes {c2tab, lens x-profile} at each mode cell (Layers / Crystal / Glass / Taper from one phase DDA).

**Stored.** u: two 1024 x 16 block-RAM line stores, ping-pong by row parity (the new row is written over u_old at the
cell whose reads are done). Medium table 1024 x 16. Emitter table (cells, phases, two 32-entry pulse tables).
Palette 512 x 32. Sequencer ROM 256 x 16 (exp2, Hann, sine, amplitudes, phases). Profile ROM 256 x 8. Per-mode
constants 256 x 32. Camera cell store 256 x 16.

## What it draws

At the defaults: five emitters in mirror pairs about the centre fire alternating crest / trough pulses (cyan and
amber on deep navy, white where they pile up); their world-lines fan out as nested chevrons, cross in a symmetric
diamond lattice, reflect off the side walls lower down, and pass through a space-time lens (the medium slows in a
round region around the screen centre), where the lattice bends into a caustic. Three scales: the big fans, the
diamond lattice, and the bent fine weave inside the lens.

Motion at the defaults: the drive phase advances every field, so the chevrons stream down the fans; the emitters
breathe in and out as mirror pairs on a 30 s drift; the lens drifts (23 s / 31 s) and breathes with K5 (17 s).

## Controls

| Control | What it does and its range |
|---|---|
| K1 Mode | the medium, eight stepped zones: **Lens** (a round space-time slow region: the lattice bends into a caustic) / **Horizon** (the medium slows toward the bottom: world-lines curl down into arches) / **Layers** (wide fast / slow vertical stripes: partial reflections, combs of echoes) / **String** (uniform: clean crossings and wall echoes; K5 staggers the emitters' start times) / **Crystal** (a periodic row of near-mirror posts: waves trapped between them) / **Glass** (random stripe speeds: scattering) / **Taper** (speed ramps across the screen: every fan leans) / **Channel** (a slow vertical channel: waves bend into it). Zones are equal eighths with hysteresis; a knob at either end selects Lens / Channel |
| K2 Pitch | the emitters' pulse period, 260 .. 36 virtual lines (exponential): broad soft fans .. dense fine chevrons |
| K3 Slope | the wave speed, c = 0.25 .. 0.99 cells per step: steep, nearly vertical world-lines .. shallow wide fans |
| K4 Decay | the waves fade down the screen: lossless .. gone by mid-screen (square law) |
| K5 Grain | the medium's own parameter, by Mode: lens strength / horizon depth / stripe pitch / stagger / post spacing / stripe width / taper depth / channel depth |
| K6 Camera | the camera slows the medium (up to 84 % of c2) and sets the display gain (AC-coupled: brighter than the field mean exposes the waves up to 2x, darker hides them). 0 = the black-input picture exactly; default 100 % |
| S7 Walls | **Mirror** (reflecting walls, emitters in mirror pairs: a symmetric diamond lattice) / **Open** (absorbing sponge walls, emitters at golden-ratio positions: fans that leave) |
| S8 Display | **Amplitude** (signed glow: crests one colour, troughs the other) / **Contour** (iso-amplitude lines every 0.11 of amplitude: the field as an engraved topographic map) |
| S9 Emit | **Pluck** (one pulse per emitter at the top, then left alone: clean world-lines) / **Drive** (the emitters pulse every period for ever: streaming chevron fans) |
| S10 Palette | **Sonar** (deep navy ground, cyan crests, amber troughs, white pile-ups) / **Loom** (light ground, crimson and indigo threads) |
| S11 Source | **Video** / **Osc** (the shell's drifting triangle lattice fed into the same camera path at 2x on the medium) |
| P12 Sources | the number of emitters, 1 .. 16, appearing one at a time (the newest fades in) at mirror / golden positions without moving the others: 0 % one emitter at the centre, a single clean light cone; 100 % sixteen, a dense woven lattice |

## Video

The camera luma ((Y >> 2) - 16, 8-pixel box, one-pole vertical slew per line in a cell store, two horizontal slews)
enters the machine twice: it lowers c2 at its cell (waves slow down, bend and partly reflect at bright edges: the
camera is the medium, row by row, so it varies in time too), and it sets the display gain, AC-coupled against the
field mean of the cell states, so the subject is drawn as where the waves show and where they hide. Osc feeds the
shell's drifting 640 x 540 virtual-px triangle lattice into the same path; its c2 term is doubled.

## Engine

- Pixel / token path: issue (bank reads by row parity, table read, camera luma and gain of the token), fabric copies
  (zero-forced on rows 0 / 0-1 and the ghost token after the line), stencil, difference / velocity / 2u - u_old,
  c2 - lens, floor, one 14 x 10 multiplier time-shared over the cell's two clocks (the display gain x u, then c2 x
  the difference), the flux and sums, saturation, write-back 11 clocks after the issue. Display: half-cell lerp,
  level, palette (block RAM), ground off the generated avid, [1 2 1] / 4 on Y, U, V, blanking gate.
- Latency: C_LAT = 15 = processing_delay_clks in every Mode and switch state; syncs in a C_LAT-deep shift register;
  generated avid; virtual 1080-line coordinates (per-mode cell size and row step from the timing ID).
- Multipliers: per cell one (time-shared) plus the camera c2 product (8 x 5) and the lens product (8 x 5); per pixel
  the camera gain (9 x 5) in the camera path; per field / per row two serial multipliers.
- Block RAM: 22 (u banks 8, medium table 4, palette 4, constants 2, sequencer ROM 1, profile ROM 1, emitter table 1,
  camera cells 1).

## Resolution

- 1080p: 960 cells (2 px) x 1080 steps. 720p: 640 cells (2 px) x 720 steps: the same picture (the physics is
  scale-free: speeds in cells per step, positions and periods in virtual units). A 720p cell and step are 1.5
  virtual units, so the finest K2 chevrons are 1.5x coarser relative to the picture than at HD.
- 1080i (both fields identical on hardware): 480 cells of 4 px x 540 steps: the same picture at half the detail.
- SD: the centre 4:3 at 162 (480i) .. 360 (576p) cells; 480i runs 243 steps of 4.4 virtual lines and cells of
  4.4 px, so SD shows the same composition with about a quarter of the detail; fine K2 settings get blocky there.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI: the builder's router1 s1 (HSYNC -0.98 ns, data <= -0.25) was outside the +1.0..+2.3 ns window, and so were all 78 placements of router1 + router2 seeds 1-40. Extended to seeds 41-160 (310 routed, 190 timing-clean): ONE window placement, router2 seed 66 (HSYNC +1.07 ns, data <= -0.67 ns, 77.91 MHz), at the window's lower edge, installed. HD Analog: router1 seed 8 (80.78 MHz, HDMI -1.68 / <= -0.75, analog -1.41 / <= -2.53) replaces s1 (75.13 MHz, data <= -0.52). HD Dual: router1 seed 13 (83.37 MHz, -2.06 / <= -0.66) replaces s1 (76.37 MHz, data <= +0.13). A plain rebuild gives the builder's placements again: re-run .heirloom_work/skew_tools/install.sh worldline router2 66 hd_hdmi, router1 8 hd_analog, router1 13 hd_dual. Screen data: .heirloom_work/rb_worldline/skew/, ranking .tenbit_work/skew/worldline_rank2.txt.

v0.1.0 built 2026-11-26, not flashed. All six configs closed on router1, seed 1 (NEXTPNR_ROUTER="--router router1":
router2 missed HD Analog on five seeds of an earlier netlist; dupin: no duplicate-input carries). Post-route Fmax (the
builder's last line per config): HD Analog 75.13 MHz, HD HDMI 79.21, HD Dual 76.37, SD Analog 75.32, SD HDMI 83.76,
SD Dual 77.28 (Fmin 74.25 / 27). HD Analog's margin is thin (1.2 %). LC 7,013 .. 7,040 / 7,680 (91.7 % max,
SD Dual); 22 / 32 EBR. All six .bin unpack (iceunpack). vmprog: out/rev_b/ron/tenbit/worldline.vmprog.
Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh tenbit worldline`.

GHDL renders (720p, black input, from a copy with only the knob glide bypassed) against the integer model
.tenbit_work/rb_worldline/imodel2.py: 0 differing pixels at the defaults, with each of S7..S10 flipped, P12 at 0 and
100 %, K1 at 1023 (Channel, the end-trap check), Layers and Glass (two middle Modes), String + Pluck + P12 0 + K6 0,
and Crystal + Contour + Loom + P12 100 %. Osc matches in structure only (the model's Osc pattern is an approximation).
The diffs found five RTL bugs, all fixed before the build: an emitter-position overflow (19-bit product), a 16-bit
read of the 17-bit cell-rate constant, the field-start sine one clock late, the Pluck amplitude overflowing 8 bits,
and the P12 wrap (the emitter count x 64 was 10 bits, so P12 100 % = 1024 wrapped to zero
emitters; now 11 bits). P12 0 / 25 / 50 / 75 / 100 % = 1, 4.75, 8.5, 12.25, 16 emitters (checked for every P12
code at the RTL's widths; .tenbit_work/rb_worldline/p12_sweep.png). The fix is in v0.1.0 itself (worldline.vhd
saved 04:21:03, build started 04:21:21); the sources have not changed since.
Final RTL frames (same copy): the 1080p default (hd_default.png) is 0 px against the model. A capture six fields later
at 720p is also 0 px, and it differs from the default frame in 75 % of pixels (the drive phase streams the chevrons
down the fans). SD (NTSC 480i, decimation 1) and 1080i: both fields of each are 0 px against the model's field
raster, and each field holds the whole picture. The SD field-6 diff found that the model's LFO laws had drifted from
the RTL's (the RTL cuts its sine phases from the field counter T): a 1-virtual-px lens-centre difference. The model
was corrected on 11-29 (no RTL change) and sheet / strip / camera were re-rendered from it.

## Cut / deviations

- Modes: Mass (Klein-Gordon) is replaced by Horizon (the medium slows toward the bottom; it shares the lens path):
  a third multiply per cell did not fit. Cavity is replaced by Channel (spec CUT ORDER 1).
- Contour lines have a fixed width in the palette, not scaled by the local gradient (spec CUT ORDER 2). Thin-line
  check on the model (1-row runs >= 24 px over 8 Modes x 16 switch states x P12 0 / 100 %): 10 of 256 states show
  one or two 24..28 px runs, all in Contour with Crystal, Glass or Layers; Amplitude and the defaults are clean.
- 16 emitters kept (CUT ORDER 3 not taken). They drift together (the mirror pairs breathe on one 30 s LFO, the Open
  layout as a whole), not on 16 separate LFOs. Drive is an alternating quarter-period Hann pulse per period, not a
  sine (a sine filled the screen with interference blobs; the pulses give crisp chevrons). Mirror also places the
  emitters in mirror pairs (golden-ratio positions only under Open) so S7 reads at the defaults.
- K4 Decay is a display-side fade down the screen (the row's gain), not damping in the equation: the physics stays
  lossless, the picture fades. No 1-LSB leak is needed: the conservative flux form (one multiply per cell, as the
  spec asks) conserves sum(u) exactly in integer arithmetic.
- One time step per line (960 x 1080 at 1080p), not 960 x 540; the display interpolates between cells at the
  half-cell, with no bank averaging between lines.
- No medium tint: the ground does not show the medium; the camera instead also sets the display gain (AC-coupled),
  the spec's fallback for a recognisable subject. The camera's c2 term is not scaled by K3.
- Osc is the shell's drifting triangle lattice at 2x camera depth, not a moving bar pattern at 3x.
- K5 under String staggers the emitters' start times (String has no medium parameter).
- Output conditioning: [1 2 1] / 4 on Y, U, V and the luma scale (folded into the palette, white 777).
- Presets are hand-written placeholders (not captured on hardware).

## v0.1.1: stock LZX SDK rebuild (2026-12-05)

- Latency 15 -> 16 clocks: 1 IO-align pad stage after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 5): HD Fmax 80.19 / 76.28 / 76.01 / 74.81 MHz (analog / HDMI / dual / standalone), max 6,970 LC. Not yet flashed on the new core.
