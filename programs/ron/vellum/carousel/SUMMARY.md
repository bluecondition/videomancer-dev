# Carousel (Vellum)

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **Fine stays a string of pearls on a camera** (`carousel.py`, the cap and the gain; `s_rmn` in `p_r2`): in Fine the gain is 6 rho0^2 per full luma swing (GFINE; it was 1 bead^2, about 24 rho0^2 at the
  defaults), so it follows the pearl's own size at every Scale; the largest bead is 1.5 x the resting radius, at most 0.45 bead (it was 0.5 bead for every Fine setting), the smallest 1/4 of
  the resting radius, so dark places keep a dot instead of nothing. Osc still has twice the gain. Bold is unchanged.
- **Softer camera splinters** (`p_src`, step 3): two one-poles per 8-px cell down the screen, each with half the lag of the old single one (shift 2 + mode instead of 3 + mode), so a level edge starts
  moving the bead size gently. The cell store is 32 bits wide now (first pole 27..16, second 11..0; +1 block RAM); the running mean is taken from the second pole. It softens the flat slivers, it does not remove
  them all: that would need the camera read at each bead's centre, which does not fit.
- **K4 Beads: the bottom of the knob is 6** (`s_k4mv` in `p_lbl`): a value under 6 is the label's number only until the knob has first moved.
- **Same speed in every format** (1080p30 is the reference): `s_spd` = 4 / 5 / 8 / 10 eighths at 60 / 50 / 30 / 24-25 fields; the microprogram (IN SPD, port 14) scales the zoom and the turn, the Osc drift
  `s_ot` counts eighths (14 bits). Times given for 60 Hz further down are now twice as long.
- Preset Init first (the defaults).
- Checks: 1080p30 on black, power-up and all six presets equal to the published program.
- Microcode 480 of 512 words. Size 6,819 cells, 25 RAM (HD Analog). `[firmware] seed = 9`: HD Analog 80.8 MHz (seed 1: 80.8, seed 2: 81.6), HD Standalone 82.6 (6,802 cells; seed 1: 86.3). Latency check PASS, 44.
- Build (stock LZX flow on core 1.0.3, seed 9, 8 of 8): MHz HD Analog 80.82, SD Analog 79.16, HD HDMI 80.59, SD HDMI 85.98, HD Dual 86.92, SD Dual 78.30, HD Standalone 82.55, SD Standalone 74.23; HD HDMI HSYNC -2.47 ns.

**v0.1.0 built 2026-11-29, not flashed.** Flash `out/rev_b/ron/vellum/carousel.vmprog`.

## What it draws

Concentric rings of translucent discs on a conformal log-polar lattice: every ring has the same number of
discs (18 by default), and ring radius and disc size grow by the same factor from ring to ring, so the discs
are as large as the screen allows at the edge and dwindle to dust (a flat grey) at the centre, a little above
and left of the screen's middle. Adjacent rings overlap where their discs meet: the overlaps are white lenses
(translucent films: dark rings weigh 1, light rings 2, both 3 = white). Alternate rings turn against each other,
so the lenses form and dissolve as they pass, and the whole lattice zooms outward forever.
Art reference: Islamic and Mughal rosettes of concentric bead rings; Kusama's infinity dots; the conformal
log-polar lattice of circles, in which every ring of discs is a scaled copy of the last.

    bead units    Ub = ln r N / 2pi (out), V = theta N / 2pi (round): conformal, so the discs stay round
    ring k        at Ub = (k + Z) alpha, beads at V = j + c_k (Counter: +-(phi + 1/8); Locked: phi)
    candidates    the nearest bead of ring k0 = floor(Ub / alpha - Z) and of ring k0 + 1 (R <= 1/2 bead)
    disc          d^2 = du^2 + (dv - sigma_k du)^2 < R^2  (sigma: the Twist shear; +- by ring under Counter)
    coverage      clamp(1/2 + (R^2 - d^2) pi r / (rho0 N)), half-octave steps: 1 .. 1.4 px edges, 17 levels
    tone          Grey: films 1 / 2 by ring parity (Counter) or bead parity (Locked); Ink: overlap parity
    fade          to the mean grey where the beads fall under ~4 px

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | X | the centre, +-1.5 screen widths (a screen off-frame at the ends); 512 = 0.04 screen left of centre |
| K2 | Y | the centre, +-1.5 screen heights; 512 = 0.06 screen above centre |
| K3 | Scale | ring spacing alpha 0.45 .. 1.4 bead, exponential (disc radius 0.62 alpha, at most 0.46 bead): dense radial chains of discs .. separate rings. Default 380 (alpha 0.68) |
| K4 | Beads | N = 6 8 12 18 24 32 discs per ring (stepped; hysteresis 8 counts with both end exceptions; the first field latches unconditionally). Default 18 |
| K5 | Drift | bipolar (Hypnos v1.1.0): +-24 counts still, then 2^-12 .. 2^-3 ring per field, exponential: the rings zoom outward (inward below centre) while alternate rings turn against each other at half that rate (bead units). Default 660 (+29 %) |
| K6 | Camera | how far the box-filtered luma swells / shrinks the discs (0 = the clean figure). Default 100 % |
| S7 | Glide | On (default): X, Y, Scale, Camera, Twist ease 1/16 of the gap per field (at least one count, landing exactly, behind a +-1-count hold); the Drift speed 1/8. Off: no easing |
| S8 | Turn | Counter (default): alternate rings turn and lean against each other; dark and light rings. Locked: all rings turn and lean together; the films alternate by bead, so the rosette becomes dark and light spokes |
| S9 | Tone | Grey (default): four stepped greys from the overlap films. Ink: pure black and white, overlap parity |
| S10 | Weight | Bold (default): discs 0.62 alpha. Fine: small beads (0.3 alpha), strings of pearls on a black ground |
| S11 | Source | Video (default) / Osc: the shell's drifting triangle lattice at twice the camera's gain |
| P12 | Twist | the shear 0 .. 1.2: 0 % round discs in concentric rings; 50 % leaning ovals winding as spiral arms; 100 % a tight vortex (Counter: the two lean directions cross into a woven herringbone; Locked: a single spiral galaxy). Default 205 (20 %) |

Presets: Carousel (default), Vortex (P12 100 %, N 24), Spokes (Locked), Pearls (Fine, N 32), Ink Lace (Ink,
slow drift, P12 59 %), Big Six (N 6, P12 68 %: a six-armed pinwheel).

## Motion

Two per-field accumulators in the engine's register file, advanced once per field at the vblank zone start:
Z (rings, Q20, wrapping at exactly 2 rings: the period of the Counter ring parity) and phi (beads, Q20, wrapping
at exactly 2 beads: the period of the Locked bead parity), phi at half Z's rate. The speed is the Hypnos decode
(mantissa 64 + f, octave shift), 2^-12 .. 2^-3 ring per field (the top capped at 1/8 ring per field rather than
1/4: a quarter of a large outer ring per field strobes). Default 660: about one ring every 13 s at 60 Hz. Drift
below centre zooms inward and reverses the turn. Only the dead centre of K5 stops it.

## Camera

Never shown: it sets the disc radius about the camera's running mean (the cells' mean over about a frame,
latched per field): R^2 = rho0^2 + G (camera - mean), clamped to 0 .. min(1/4, (0.953 alpha)^2) bead^2 (the cap
keeps the two candidates exact). Bright areas swell the discs toward touching (more white lenses), dark areas
shrink them to points; G = 0.25 / 0.5 / 1.0 bead^2 per full luma swing at K6 25 / 50 / 100 %. Luma
(Y >> 2) - 16 -> 8-px cells -> a one-pole vertical slew per cell (1/32 per line at 1080, 1/16 at 720p, 1/8 SD,
12-bit state in one block RAM) -> two horizontal one-poles (1/16 per pixel) -> read about 33 px ahead of the
pixel (unaligned; it is never shown). A black input, or K6 0 %, is exactly the clean figure. With bear.png the
dark head and body empty to black points while the bright background keeps (and swells) its discs: the head and
ears read as a silhouette with the lighter muzzle as small discs (camera.png). Osc substitutes the shell's
drifting triangle lattice at twice the gain.

## Engine

Polar chassis: hypnos v1.1.0 by way of hardline dipole (timing-ID virtual-1080 steps, generated avid with the
parity-locked start, the log-polar front end, output conditioning), Hardline flute's microcoded per-field
engine (as in Vellum corolla), and a separatrix-style camera path.

- Per field (vblank zone start = no avid for 1024 clocks; restarted every field): the engine (37-bit
  accumulator, 256 x 32 register file in block RAM, 457-word microprogram in carousel.py, serial 18 x 18
  multiply; about 2,550 clocks) does the knob holds and glides, Beads (zone, hysteresis), the centre, alpha and
  1 / alpha (2^x table, interpolated), rho0^2, the camera cap and gain, the Twist sigma, the AA scale and fade
  logs, the fade grey, the drift accumulators and the four bead-phase constants (ring turns, half bead, sigma
  alpha). When it halts, a 256-clock fill writes the ring table (1 block RAM): for each 1/4-bead bin of Ub the
  last ring at or below it and its parity.
- Per pixel, latency 40 clocks in every mode: |dx|, |dy| -> two 12-bit log2 units -> log2 r and the angle
  (tables, interpolated) -> Ub (CSD + shifts by N + the mode's offset), V (theta N) -> the ring table, one
  correction -> du0, du1 -> the shear sigma du0 (two 4-row Booth halves) -> the bead phases -> |dv| -> four
  squares (256-entry tables + cross terms) -> two d^2 -> R^2 (camera) -> coverage (saturating shifter, 17
  levels) -> films / Ink parity -> tone -> fade -> luma [1 2 1]/4 -> 13/16 toward black (white 775) -> blanking
  gate. U = V = 512.
- 24 EBR: log / angle tables 8, squares 4, engine (microprogram 2, register file 2, table 1), ring table 1,
  delay lines 5 (log2 hi + flags 2, V, AA / fade, syncs), camera cell store 1. Every EBR read is copied into a
  fabric register before arithmetic.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 34 (HSYNC +2.07 ns, data <= -0.83 ns, 79.56 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh carousel router2 34 hd_hdmi. Screen data: .heirloom_work/rb_carousel/skew/.

- v0.1.0 built 2026-11-29 08:56 through the shared queue with **router1**
  (`NEXTPNR_ROUTER="--router router1"`, MAKE_TIMEOUT 900), every config on **seed 1**. Not flashed.
- Post-route Fmax (the builder's routed figure): HD Analog 80.28, HD HDMI 79.11, HD Dual 85.36 MHz (Fmin 74.25);
  SD Analog 78.64, SD HDMI 82.26, SD Dual 74.93 MHz (Fmin 27). 6,911 .. 6,936 / 7,680 LC (90.3 %), 24 / 32 EBR.
  All six .bin pass iceunpack; no `emulate_transparency`; dupin.py: no duplicate-input cells; scan.py: 0 sites.
- An earlier build of the same design before a bit-exact retiming (08:37) closed HD Analog only on seed 3 at
  74.34 MHz: the critical path was the width measurement's `W +- 2` compare into W's clock enable (routing-bound)
  plus arithmetic straight off three delay-line EBR outputs. W +- 2 is now registered and every delay-line read
  gets a fabric copy (the Ub line became flip-flops); the picture is unchanged.
- vmprog: `out/rev_b/ron/vellum/carousel.vmprog` (479,897 bytes), built from these sources.
- Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh vellum carousel`

Verification (GHDL image tester against the integer model `.vellum_work/rb_carousel/imodel.py`, which runs the
microprogram's emulator from carousel.py once per field; the capture sits 4 columns right of the model; RTL
field f is rendered after f + 1 engine runs, one of them in the stimulus' initial blanking):
- 720p decimation 1, every control at its power-up default (Glide On, Drift 660 moving, K4 set to 597), black
  input, frame 3: 0 of 918,720 pixels differ. This frame is rtl_default.png.
- 720p decimation 2, frame 3: bear.png as the camera at K6 100 % (the tester's stimulus luma): 0 of 228,960;
  Source = Osc: 0; Drift 1000 (fast, Glide Off) at frames 3 and 6: 0 each against the model with
  exactly 4 and 7 engine runs (rtl_motion.png: the rings grow outward and turn); K4 at 0 (N 6) and 1023
  (N 32), Glide Off: 0 each (the end exceptions take the end zones).
- NTSC 480i decimation 1 (two 720 x 243 fields, 7 and 8 engine runs): 0 of 173,988 each; shown 4:3 it is the
  centre 4:3 of the 720p picture (cmp_ntsc.png). 1080i59.94 decimation 2 (two 960 x 270 fields): 0 of 258,120
  each.
- An earlier 720p decimation 2 render (Glide Off, Drift still) of the pre-retiming RTL: 0 of 228,960.
- Power-up transient: the first two engine runs see the power-up height (480) before the first measurement
  latches, so the first two fields after configuration draw the eye too high (frames rendered after one warm-up
  frame show it; 0 px against the model fed those heights). From the third field on the picture is steady.
- The camera's running mean is tuned per mode for full rasters; on the tester's decimated rasters it converges
  4 x slower, so decimation-2 camera frames show a weaker camera than hardware will (the 720p tiles in
  cmp_final.png are decimation 1).
- Thin-line check on the model (default, P12 0 / 100 %, Ink, Locked, Fine, K3 ends, N 32; fields 3 and 200): no
  single-row hard runs >= 24 px (longest 10 px).
- Not simulated: 1080p, a glide in motion (the tester's knobs are static), knob changes mid-run, hardware.

## Cut / deviations

- Two disc candidates (the spec's cut order: 4 -> 3, then further): the nearest bead of each of the two nearest
  rings, with the disc radius capped at half a bead so they stay exact. The spec's lenses (where adjacent rings
  cross) are kept exactly; discs of the same ring no longer overlap (they just touch at most).
- Fine (spec cut #3, taken for the fit): Fine is small beads (0.3 alpha) instead of thin outlines; the outline
  datapath (|d^2 - R^2| band per candidate) did not fit.
- The default Counter stagger is +-1/8 bead (adjacent rings offset by a quarter bead) so lenses show at rest;
  S8's flip at the defaults comes from the films (rings vs spokes).
- X / Y 512 is the spec's slightly above-left eye (0.04 W left, 0.06 H up), not the screen centre.
- The camera can swell the discs only up to the half-bead cap (from 0.42 to 0.5 bead at the defaults); most of
  its picture comes from shrinking dark areas.
- SD: the centre 4:3 of the same picture. On SD fields near-horizontal disc edges are slightly stepped: the
  anti-aliasing width follows the x pixel, and a field line is 2.2 x pixels (a chassis property).
- The camera is read about 33 px ahead of the pixel (unaligned, never shown): the subject sits ~2.5 % of the width
  left of where it is in the source.
