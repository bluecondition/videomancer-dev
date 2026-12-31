# Encoder — polar data rings: an optical encoder disc whose every track turns on its own

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **K2 Pitch keeps every ring bright** (`encoder.vhd`, f_dipcl_init): the dip of a ring near a change of its count is 12 of 15 at the five threshold
  steps only and 15 everywhere else. It dimmed 35 of the 64 steps and was 0 at five of them, at rest too. The count classes and thresholds are
  the same. 0 is never used by a ring: it marks the hub (below).
- **No jump once a minute** (z_phi 29 bits, c_mstep 21 bits): the Barcode / Morse stepper runs through all 2048 values of the segment index, so its
  wrap is the index's own wrap. The sway's turning point is formed in 14 bits (f_mc, + 1 on z_sw): it wrapped to 0 there and threw the
  outer rings by 2 degrees a ring for one field.
- **K4 Duty sets Radar's tails** (encoder.py rad_rom, C_EN_RAD 1024 x 4, r_rad_q in p_rom's clock): the light by position and duty, both in 32 steps:
  a fifth of the tail at 0 %, exactly the old table at 50 %, a glow round the whole ring at 100 %. The duty carries the camera, so the tails do too.
- **The picture in the hub** (p_hub, C_HUB): the input's luma, a mean of two pixels, x K6, through five more bits of the sync ring (no more block
  RAM) in six flat tones of the rings' inks: Platter black, violet, magenta, orange, yellow, white; Print paper, spot colour, black. The hub is "track 63", whose
  record is never written, so its dip 0 marks it at stage 56 and its rim comes anti-aliased out of the ring path (p38_*, p54_ur). S7 makes it
  an octagon. With S11 Osc it shows the Osc's light. K6 0 is the empty hub of before (Print: paper).
- Speed was the same in every format already.
- Old against new at 1080p30 on black: power-up, Encoder, Gray Disc, Vernier and Morse Slant d 0; Radar 9 (longer tails), Weave 49 (four rings are back), Binary
  Clock 9 and Lock Dial 6 (Print: a black picture in the hub is a black disc). Radar with K4 at 50 % d 0. Both wraps (steps and sway) forced in simulation:
  the change from field to field stays 85 .. 108 through them; it was 150 and 168 there before.
- Size 7,020 cells, 24 RAM (was 6,878 and 23). Seed 1: HD Analog 81.2 MHz, HD HDMI 80.4, HD Dual 79.0. Latency check PASS, 68.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 81.17, SD Analog 83.93, HD HDMI 80.35, SD HDMI 82.37, HD Dual 78.97, SD Dual 79.19, HD Standalone 81.73, SD Standalone 87.59; HD HDMI HSYNC -1.71 ns.

**v0.1.0 built 2026-11-29 (router1, every config on seed 1), NOT flashed.** Tenbit 9. A great disc of concentric data tracks around a hub hole. Each
track is one register (Gray code, binary counter, barcode, vernier, Morse, quadrature pair, radar sweep or index
marks), and each turns at its own rate and direction, so alignments form and dissolve across the disc.
Presets are hand-written.

## The machine
Per pixel (stages 1–63, latency 62):
- **Beam.** Virtual-1080 X and Y, already scaled into track units and divided by the CORDIC gain, so the CORDIC
  radius *is* the track coordinate. X steps by G' per pixel (×1 / 1.5 / 2 at 1080 / 720 / SD), Y per line.
- **Polar.** One vectoring CORDIC shared at 1/16 of the pixel rate, 22-bit x / y.
  - It runs 8 full iterations (shifts 0–7). The radius is x after those 8.
  - x is then rescaled >> 8 and frozen, and 6 more iterations turn y only (shifts 0–5 of the rescaled x, which
    equals shifts 8–13). The angle has 14 iterations and 16-bit turns.
  - The left half-plane is turned half a turn by one's complement (−x−1, −y−1).
  - Radius and angle are interpolated linearly over the 16 pixels between samples (the angle difference is taken
    mod one turn).
  - S7 Polygon takes x after two iterations (1.5·max + 0.5·min: an octagon).
- **Radial.** v = radius − hub hole. The Mode's width map (a 1024 × 16 ROM) maps half units of track width to
  the track (0–59), its width class (0.5 / 1 / 1.5) and the position across it.
- **Record.** The track's record is in block RAM, rewritten every field: rotation ψ, the count's ladder terms,
  the dip, the angular AA scale, ink and code bits.
- **Angle × count without a multiplier.** a = ((θ+ψ) << j >> 6) ± ((θ+ψ) << k >> 6), a 21-bit window: the segment
  index (11 bits) and the position in the segment (10 bits).
- **Shear.** One 6 × 8 multiply: the position across the track × (K3's lean ± the slant). The S8 slant flips sign
  on alternate tracks; Quadrature's pairs slant opposite ways. Barcode and Morse add the stepper.
- **Marks.**
  - Gray, Binary and Quadrature are square waves (clock tracks at 50 %, data tracks at the duty).
  - Barcode, Vernier, Morse and Index use a hash of (index, ink) to pick a class from a table of half-widths.
  - Radar is a sawtooth light (C_EN_RAD: position and duty -> light).
- **Anti-aliasing.** The signed distance to the mark edge is scaled to pixels in the log domain on both axes
  (fixed bit slices, saturated), giving coverage 0–16. The two coverages take a min.
  - Segments under ~3 px fade to their mean coverage.
  - S9 Invert flips the angular coverage.
  - The ladder dip and the camera light also take a min.
- **Palette.** A ROM of {S10, ink (15 colours + white), coverage}.
- **Output.** Chroma through one [1 2 2 2 2 2 2 2 1]/16 box (per-line resync), luma [1 2 1] and 13/16, then the
  blanking gate.

Per line: the camera's 8-px cells pass through a one-pole vertical slew (a 12-bit line store), and the beam Y
advances.

Per field (vblank zone, from zone clock 30):
- **Glides.** A rotating ring of six glides, 1/8 of the gap per field.
- **Serial multiplier.** One serial multiplier computes:
  - S = 3·2^(4·P12), the track scale;
  - P = 2^((K2−512)/256);
  - the duty;
  - the twist τ (K3 plus a 29 s sway) and the lean τ/128;
  - the camera mean;
  - G' (S × the K5 ROM scale) and the hole;
  - the beam's x start, Y start and line step.

  log2 G' comes from a serial normaliser.
- **60 track records, 64 clocks each.** For each track:
  - The count is N = the Mode's count law × P, rounded to the ladder 2^j, 2^j+2^(j−3), 2^j+2^(j−2), 2^j+2^(j−1),
    2^(j+1)−2^(j−2). Each step is ≤ 20 %.
  - A slight dip (a table by mantissa, 12 of 15) marks each rounding threshold.
  - Derived tracks: the Vernier partner is the next ladder step and the coarse scale is base / 4.
  - ψ = k × the 60 s phase (k = −7…7) + the twist accumulated per track.
  - The angular AA scale is taken at the track centre.
  - The ink walks per Mode.

## What it draws
At the defaults (Barcode, P12 60 %):
- About 15 concentric tracks fill the 16:9 frame, running off every edge (5 within the half-height, the rest out
  into the corners). Fat arcs sit near the hub and hairline barcodes at the rim.
- Each track has its own colour on a near-black platter, with white index bars.
- Every track turns at its own rate (periods 8–60 s), and the barcodes step one segment about every second.
- The twist sways the whole disc slightly (29 s).

## Controls
| Control | What it does |
|---|---|
| K1 Mode | 8-way, bold switches: **Barcode** (hashed bar widths, stepping) / **Gray** (reflected Gray-code tracks with clock tracks) / **Binary** (counter tracks: the four inner ones turn at 7, 4, 2, 1 turns a minute, the rest hold) / **Vernier** (main scale + a partner one ladder step finer + a coarse scale: sweeping coincidences) / **Morse** (centred dots / dashes / gaps, stepping) / **Quadrature** (A/B pairs a quarter segment apart, slanted opposite ways: a weave) / **Radar** (sawtooth sweeps with a bright leading edge and fading tails) / **Index** (wide index blocks with white references: a lock). Power-up = Barcode |
| K2 Pitch | segments per track × 2^−2 … 2^+2, on the ladder; every track stays at full brightness; segments under ~3 px fade to their mean |
| K3 Twist | bipolar. A phase offset per track (spokes shear into spirals either way) plus a lean of every mark across its track; centre = straight |
| K4 Duty | data marks' duty / bar widths: thin dots … nearly closed rings (clock tracks stay 50 %); in Radar the length of the tails |
| K5 Hub | the hub hole, 2 % … 48 % of the radius (square law); the tracks move outward; the hub shows the picture |
| K6 Camera | camera strength, default 100 %: luma widens / narrows the duty, thins the rings and dims the light where dark |
| S7 Shape | **Circle** / **Polygon** (octagonal tracks) |
| S8 Cut | **Straight** / **Slant** (alternate tracks sheared opposite ways: a herringbone; Quadrature doubled) |
| S9 Marks | **Solid** / **Invert** (the gaps become the marks) |
| S10 Palette | **Platter** (15 spectral inks + white on near-black) / **Print** (ink on paper with a spot colour) |
| S11 Source | **Video** / **Osc** (a two-lobe angular triangle turning once per ~23 s, at the camera's full scale) |
| P12 Density | the track scale 3·2^(4p): 0 % = four fat tracks with bold arcs … 100 % = 48 hairline tracks (the climax). Continuous: the tracks slide in from the rim |

## Video
- The camera luma goes into 8-px cells, then a one-pole vertical slew down the screen (shift 2 interlaced, 3
  progressive), then two horizontal slews (>> 3).
- The field mean is subtracted, the result × 5 and clipped to ±256, then × K6.
- It widens or narrows the duty (×2), thins each ring where dark and dims the light.
- With bear.png at K6 100 % the bear reads as a large dark head-and-shoulders mass through the rings (the face is
  not legible).
- Osc substitutes a slowly turning two-lobe angular triangle at the same scale.

## Engine
- C_LAT 62 (TOML processing_delay_clks 68: 2 pad stages, and HSYNC / VSYNC wait 4), one latency in every Mode and switch state.
- Generated avid, blanking gate, output conditioning with per-line resync, sync / avid ring (EBR).
- Multipliers:
  - two small ones per pixel: camera × K6 (10 × 6) and the shear (6 × 8);
  - one constant ×13 shift-add;
  - one serial shift-add multiplier per field.
- Memories (24 EBR):
  - records (64 × 32 + 64 × 16);
  - camera cells 256 × 16;
  - box ring 16 × 32 and luma ring 16 × 16;
  - sync ring 256 × 9 (the hub's picture level beside the syncs);
  - two pixel rings (256 × 32, 256 × 16; stage 43 → 50 / 55);
  - ROMs: palette 512 × 32, count law 512 × 16, rotation / code 512 × 8, K5 512 × 16, width map 1024 × 16, Radar light 1024 × 4.

## Resolution
- Geometry is in virtual-1080 coordinates (from the timing ID), so the disc is the same size and round at SD,
  720p and 1080p. The picture is the same.
- Pixel-scale differences:
  - At SD, and less at 720p, the hairline rim tracks and the finest barcode bars fade to their mean sooner (the
    3-px fade is in screen pixels), so the rim reads softer.
  - The CORDIC samples every 16 *screen* pixels, i.e. 32 virtual px at SD and 24 at 720p. Close to the hub the
    rings are therefore slightly polygonal at SD (a chord sagitta under 1 SD pixel at the default hub).
  - SD is line-doubled on hardware (field_n is tied high), so its vertical detail is half.
- **SD check.** The GHDL NTSC frame (dec 1) matches the integer model at 0 differing pixels. It is the same disc as
  a 4:3 crop: the outer tracks leave the sides sooner than at 16:9.
- **Camera offset (all modes).** The camera stream leads the pixel path by 47 px, so the camera image sits 47 px
  left of where it falls on the input. That is 2.4 % of the width at 1080p, 3.7 % at 720p and 6.5 % at SD. The
  camera is blurred into 8-px cells and slews, so this reads as a small offset, not a defect. The integer model
  includes it.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 19 (HSYNC +1.22 ns, data <= -0.89 ns, 85.24 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh encoder router2 19 hd_hdmi. Screen data: .heirloom_work/rb_encoder/skew/.
- **Build** (2026-11-29, `NEXTPNR_ROUTER="--router router1"`, `build_queue.sh tenbit encoder`). All six configs
  passed on seed 1, with no retries. Fmax is the last post-route line, checked by the builder:

  | Config | Fmax |
  |---|---|
  | HD Analog | 78.71 MHz |
  | HD HDMI | 78.67 MHz |
  | HD Dual | 81.59 MHz |
  | SD Analog | 80.11 MHz |
  | SD HDMI | 77.77 MHz |
  | SD Dual | 77.01 MHz |

  - 7,143–7,177 / 7,680 LC (93 %), 23 / 32 EBR, iceunpack OK on all six.
  - `out/rev_b/ron/tenbit/encoder.vmprog`; the packed config carries the new labels and presets.
  - scan.py: 0 files, 0 sites. dupin: no duplicate LUT or carry inputs.
- **Timing history.**
  - The first full build (router2, 2026-11-26) missed HD at 64 / 60 MHz. The critical path was the CORDIC loop:
    a 4-level variable shifter, then the adder, then two muxes.
  - The fixes:
    - 8-position shifters (the 8 + 6 schedule) with a separate select register per shifter;
    - one's complement pre-rotation, so the load is a single mux;
    - the AA shift decoded straight from the exponent;
    - the half-width's second term moved to stage 50;
    - the record writer split into one operation per step;
    - three self-adds rewritten in offset binary, because router1 hung on them.
  - Before the last fix (a 2-bit sign extension in the record writer), hd_analog routed router1 83.3 / 77.7 MHz
    (seeds 1 / 2) and router2 79.7 MHz (seed 1). The first router1 build of that netlist gave HD 83.3 / 86.2 /
    78.2 MHz.
- **Verification.** GHDL 720p60 at decimation 1, black input, against `.tenbit_work/rb_encoder/imodel.py`:
  - 0 differing pixels for the default (Barcode), Gray, Vernier, Radar, Index (K1 = 1023), S7 Polygon, S8 Slant,
    S9 Invert, S10 Print, Source = Osc, NTSC, and 1080p (hd_default.png).
  - P12 at 0 and 1023 also match at 0 px, against the model at the glided P12 the captured field has reached (401
    and 739: the glide moves 1/8 per field).
  - Settled P12 ends rendered at decimation 4 after 24 fields show fat tracks and dense hairline tracks, with no
    wrap. The decimated stream shows only the top-left corner of the fixed virtual raster.
  - The camera frame (selfie, K6 100 %) differs from the model on 2.3 % of pixels once the 47-px stream offset is
    modelled; the rest is the cell grid's phase.
  - 1080i was 0 px on the previous RTL; the changes since are resolution-independent and verified at 720p, 1080p
    and NTSC.
  - Motion: a capture six fields later matches the model at 0 px, and differs from the first capture on 66 % of
    pixels.
  - The 9 o'clock angle seam is clean at 1080p.
- Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh tenbit encoder` (router1, seed 1 on all six configs).

## Cut / deviations
- **K5 Hub: dish / tunnel crowding cut.** K5 opens the hub hole only; the track widths are fixed per Mode.
- **S8 Twin cut, with its XOR overlap.** S8 is now Cut: Straight / Slant (a herringbone shear).
- **Morse is a Barcode variant**: centred dots, dashes and gaps from the hash, not a decoded message.
- **S9 Frame (outlined boxes) cut.** S9 is now Marks: Solid / Invert.
- **Pitch is a fine ladder.** Counts are 2^j ± 2^k (steps ≤ 20 %), with a brief dip as a count changes; there is
  no angle × count multiplier. So K2 moves in small steps that fade across, not a continuous count.
- **The Vernier partner is the next ladder step** (about +12–25 %), not exactly N+1.
- **The angular AA scale is per track** (at its centre), not per pixel. Wide tracks are slightly soft or hard at
  their inner and outer edges.
- **Lean added.** K3 also leans every mark across its track: in Barcode a pure per-track phase twist was
  invisible.
- **CORDIC.** Eight full iterations plus six y-only. The radius lacks the last six x updates (< 0.01 track); the
  left half-plane is off by one LSB (one's complement). The rings are linear chords every 16 screen pixels.
- **One chroma box**, not two.
- **60 tracks maximum.**
- **Thin-line check (integer model, run before the final CORDIC schedule, which moves edges by < 0.01 track).**
  - The default frame has 2 runs of 28 px on the first field (0 on field 90). Osc gives 4 (≤ 31 px). K4's ends
    give up to 46 px and K2 at 100 % gives 45 px.
  - These are the flat tops of rings under ~2 px wide (anti-aliased arcs), not drawn rows. Watch for them on
    hardware.

## v0.1.1: stock LZX SDK rebuild (2026-12-05)

- Latency 62 -> 64 clocks: 2 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 86.21 / 84.13 / 79.90 / 85.73 MHz (analog / HDMI / dual / standalone), max 7,096 LC. Not yet flashed on the new core.
