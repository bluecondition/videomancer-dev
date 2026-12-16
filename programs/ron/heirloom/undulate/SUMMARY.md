# Undulate — green sine ripples bent into S-curves over a blue fold, red flecks crawling up their flanks

**v0.2.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron 2026-12-15: apply the set's
standard by the BRIEF's rules, re-dial later): K4 Speed, K5 Palette, K6 Camera at 100 %, S11 default Osc, with the
old Flecks knob moved to a switch.
| Was (v0.1.4) | Now (v0.2.0) |
|---|---|
| S8 Palette Neon / Ember | **K5 Palette**, 10 steps: Photo (= the old Neon) / **Swap** (= the old Ember, the RGB cables swapped: red ripples, green fold, blue flecks; renamed so it doesn't clash with the shared Ember at step 7) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Flecks (knob, default 680) | **S8 Flecks Scatter / Flood**: Scatter = the old knob at 680 (Ron's dialled default, threshold 106 / 256), Flood = the old knob at 1023 (34 / 256: red flooding every flank). No pairs.txt line, so bulk rule 2: a two-way switch whose first setting keeps the default picture. Flood is the contrast because the "Red Flood" preset already used it, and the noise comparator keeps the flecks crawling at both settings. Both thresholds are bit-exact with the old knob's settled glide; K5's glide arm and the sequencer's threshold product (slot 13) went |
| K4 Flow | **K4 Speed** (name only). The default stays register 0 = full-speed reverse (Ron's 11-20 capture); no Ron note makes it hand-played |
| K6 Etch | **K6 Camera** (name only; the default was already 1023) |
| S11 Source, default Video | **S11 Source, default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the Osc lattice no longer lurches every 256 fields (same drift speed; `s_ot` has no other use) |

S7 Flip, S9 Wobble and S10 Wave are unchanged (Flip is not a mirror; there is no Invert).

**Presets.** Ember: S8 Palette Ember -> **K5 154** (Swap, step 1's centre; the preset keeps its name), and its
K5 Flecks 300 -> **S8 Scatter** (the nearer of 680 / 1023, so it now has more flecks than before: in
`presets_to_redial.txt`). Red Flood: K5 Flecks 1023 -> **S8 Flood** (exact). No preset sets S11, so all follow the
new Osc default; none becomes identical to another.

**The shared palette steps (2..9)** are the same block as yolk v0.4.0: `C_KPAL` (512 x 16, 2 EBR) from the
`kpal_snippet` pasted unchanged into `undulate.py`, emitted with `post13` (luma 13/16 comes after it). K5 is decoded
as in yolk (`s_k5p` = knob x 10, step = bits 13..10, eighth-step hysteresis with both ends excepted; the default
label is index 0, so no load-time index rule), with the step flags taken from the new step in the same field.
The stage sits before the output box: the address is registered at stage 14, beside the RGB -> YUV stage (band =
1.25 (Y - 64) / 32 from Y', the same value yolk takes from the composed Y; warm = Cr >= 512 from the same Cr), the
table reads at 15, the fabric copy at 16 and the select at 17 (black off the generated avid, so the box still snaps
back). The box's two pure delay stages (old 18 and 19, kept "as the two-box shell") went, so **the latency stays
20** in every mode (`C_LAT` 20, `processing_delay_clks` 20).

**Router1 self-adds rewritten (bulk rule 6).** dupin flagged 6 duplicate-input LUTs (the kelp shape, there since
v0.1.0): the wobble `258 sinv`, the jitter `20 pj`, the red `clip(5 ws)`, the fold's `80 u`, and the prefetch's
`3 de` / `3 dr`. They are rewritten bit-exactly:
- sign-flipped unsigned operands, with the bias folded into a constant that already exists (`c_base` + 520193, the
  `n_dq` reset 187139, the fold constant -31744);
- the red clip on 6 bits (0 below 0, 255 above 51);
- owlet's `f_x3` for 3 d.

Exhaustive check: `.heirloom_work/uniformity/rollout/undulate_work/selfadd_check.py` (34,087,968 cases, 0
mismatches). dupin on the new netlist: 0.
Cost (standalone synthesis against HEAD): LUT 4,127 -> 4,099 (-28), DFF 2,699 -> 2,722 (+23), CARRY 1,535 -> 1,542
(+7), RAM 21 -> 23. `emulate_transparency` stays 1 (the line buffer's, as before; `C_KPAL` is a ROM).
Build (stock flow, router1, 8 configs, all seed 1 at 62-71 s each, no fallback): HD Analog 81.46 / HD HDMI 93.71 /
HD Dual 85.54 / HD Standalone 79.99 MHz, SD Analog 96.89 / SD HDMI 91.08 / SD Dual 93.46 / SD Standalone 93.21 MHz;
6,694-6,943 LC (87-90 %); RAMs 23 / 32 on HD Analog, 27 / 32 on SD Dual (v0.1.4: 21 in synthesis; it had no
stock-core build). iceunpack OK x8; `program_config.bin` identical to a fresh converter run.
HD HDMI line-risk reading (record only, builder's seed 1): router1 s1 93.71 MHz | HDMI HSYNC-clk -0.19 ns, data
-3.00..-0.88 ns (analog side HSYNC +0.77, data -0.87..+1.56); same placement as the shipped bitstream.
vmprog `out/rev_b/ron/heirloom/undulate.vmprog` (636,457 bytes); v0.1.4 archived as
`out/rev_b/ron/_archive/heirloom_2026-12-15/undulate_v0.1.4.vmprog`.

**v0.1.1 built 2026-11-04, not flashed.** Heirloom (video phase), from the clip `WIN_20230301_23_17_23` at 0.5 s
(`photos/vid/WIN_20230301_23_17_23_t0p5.png`). A field of green sine ripples sweeps from vertical stripes on the
left into S-curves, a saddle and fine horizontal lines at the top right, over a blue 45-degree fold that is black
in the bottom-left corner; red and pink flecks sit on one flank of every ripple, and the ripple brightness
breathes down the screen. Presets are hand-written placeholders.
v0.1.1: S10 Wave = Square is now a hard look-flip. The ripples become hard full-level green bars (48 % duty) and
the flecks hard red bars (28 % duty) in the gaps. Only the pulse ROMs changed, plus one ROM address bit.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_undulate/` (`notes.md`, `phasefit.py` .. `tabsolve2.py`, `bfit.py`,
`genv2.py`, `redamp.py`, `proto.py`, `imodel.py`).
- **The ripple is one phase field.** The local wavevector was measured on a 32-px grid (structure tensor +
  profile FFT, neighbour-consistent periods), and the phase was solved by weighted least squares on the local
  wrapped phases into a 60 x 34 node table (32-px cells).
  - Plane fit: phi = -2.581 + 0.009395 x - 0.01180 y cycles (x, y in px). The residual D runs -7.7 .. +9.2
    cycles; the ripple period runs from 23 px (top right) to 110 px (bottom left), ~30 cycles across the frame.
  - cos(table phase) correlates 0.73 with the still's high-passed green (0.84 for the per-pixel refined
    phase). Analog generators were tried first: sums, products and quadrature tensors of sines, and polynomial
    phases, reached only 0.07–0.40; a rank-3 separable phase leaves 0.17 cycle rms. So the bend is a measured
    table, scaled and modulated like an oscillator (the plane is the patch's ramp, D its undulation).
- **Green** is ((1 + cos phi) / 2)^2 (the phase-aligned profile), times a slow envelope (table, G peak 25 .. 244)
  times a vertical sine: the Y oscillator, period 222.5–225 lines, phase 168, depth 0.30.
- **Blue** is a folded 45-degree ramp: B = clip(36 + 131.8 |v| + 28.8 v^2 + 77.2 u), v = (X + Y) / sqrt2,
  u = (X - Y) / sqrt2, X and Y in -1 .. 1 (rms 7.7 per 32-px cell). Blue dips under the green peaks by ~25 % of G.
- **Red** has the green's period (median ratio 1.006 over 47 cells) and sits on its flank, offset from the green
  peak by 250 + 142 X - 12.5 Y degrees (the XY term fits to 2 degrees), within +-40 degrees of that centre.
  - Coverage 8.1 % (R > 128): 4 % on the left to 15 % on the right, peaking on the envelope maxima.
  - Per-line phase std 11 degrees, correlated over ~7–10 lines (the wiggly magenta lines at the top left).
  - Blobs: area p50 28 / p90 353 px, width 8 / 52, height 4 / 20; blobs over 200 px hold 77 % of the red.
- **Palette** (k = 12): blue (10,19,148) 15 %, black (11,19,18) 14.5 %, deep blue (12,18,83) 12.4 %, bright blue
  (5,26,212) 10.7 %, teal (8,77,113) 9.3 %, green (6,83,28) 8.1 %, cyan-green (10,115,180) 7.9 %, green
  (4,145,97) 6.6 %, pink (157,66,148) 5.7 %, bright green (10,189,23) 4.4 %, red (212,33,43) 3.5 %, yellow
  (141,128,17) 1.8 %. The picture is RGB-native: G = ripple, B = fold, R = flecks.
- Capture border: columns 0–2 and row 0 dark.

## Motion in the clip
- **The ripple field is static.** Cross-correlating the green+blue of the m-frames (t - 0.5 .. t + 1.5 s) in 12
  regions gives dx = dy = 0 (frame differences 8–17 levels, noise).
- **The red flecks crawl up the ripples**: the red mask moves dy -32 .. -52 px per 0.5 s (64–104 px/s) in the
  top regions, drifting 40–60 px along the stripes in the centre; the red fraction stays at 7.9–8.4 %.
- The clip's sibling stills are the same patch with Ron's knobs elsewhere: `23_15_53` (large red horizontal sine
  ripples with green rings) and `23_18_49` (vertical rainbow bands wobbled by a ~237-line sine), i.e. the X / Y
  oscillator frequencies and the shaper mixes were being turned.
- **The program:** at the default Flow the ripples stand still; the flecks scroll up 1.19 virtual lines per field
  (71 px/s at 60 Hz, 59 at 50 Hz) and their jitter re-targets per 8-line group as they go. Checked in the RTL:
  8 lines per 10 frames at 720p (7.9 expected), stripes static (correlation 0.999).

## What it does
1. **Phase.** phi = N plane + N U D(x, y) + Etch luma + flow (+ Wobble sin theta_y).
   - The plane is a Q20 DDA, and D comes from the 60 x 34 table, interpolated bilinearly.
   - N = Ripples, U = Undulate.
2. **Green** = E(x, y) (1 + depth cos theta_y) wave(phi). wave is ((1 + cos) / 2)^2; with Wave = Square it is
   a hard full-level bar of 48 % duty.
3. **Blue** = clip(36 + 144 |v| + 80 u) Blue - green / 4. The fold is a Q14 DDA along the line.
4. **Red** is a comparator: A(x, y) pulse(phi + delta) + noise > threshold.
   - pulse is ((1 + cos) / 2)^6; with Wave = Square it is a hard bar of 28 % duty.
   - delta = 0.335 + 0.394 X - 0.035 Y cycles, plus a per-line jitter of up to +-0.04 cycle.
   - The noise is two LFSR streams seeded per 8-line group, blended down the group and smoothed along the line.
   - Everything scrolls up 1.19 lines per field.
   - A is the fitted fleck-amplitude table (the still's coverage per 64-px cell).
5. **RGB to YUV** (luma 80 / 144 / 32, BT.601 within 4 %), then one [1 2 2 2 2 2 2 2 1]/16 box on Y, U and V,
   luma 13/16, and the gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Ripples | the ripples' density (N on the whole phase): x0.4 .. x2.5, exponential; 512 = the clip |
| K2 Bands | the breathing brightness bands (the Y oscillator): 1.6 .. 14 bands per screen (exponential, 512 = 4.8), depth 30 % at the centre rising to 100 % at both ends (0 = one dark lower half, 1023 = a dotted lattice) |
| K3 Blue | the blue fold's level: none (black ground, the ripples alone) .. the clip (512) .. x4 (cyan-washed); square law |
| K4 Flow | bipolar (+-8 deadband, square law): the ripples stream through the field, up to ~1 cycle/s at the ends; centre = still, as in the clip |
| K5 Flecks | red fleck density (the comparator threshold 0.85 .. 0.55 .. 0.13): bare ripples (0) .. the clip (512) .. red flooding every flank (1023) |
| K6 Etch | how far the camera (or the Osc) bends the ripples: 0 .. 3 cycles per full luma, square law; 320 = 0.29 |
| S7 Flip | the ripple field (phase, envelope and fleck tables) upside down; the blue fold stays |
| S8 Palette | Neon (the clip) / Ember: the RGB cables swapped (red ripples, green fold, blue flecks) |
| S9 Wobble | the band oscillator (K2) also bends the ripples +-0.5 cycle: wavy stripes, toward the sibling still 23_18_49 |
| S10 Wave | the ripple and fleck waveforms: Sine (the clip's glowing ripples) / Square (hard-keyed neon: full-level green bars of 48 % duty with sharp edges, and solid red bars of 28 % duty in the gaps) |
| S11 Source | Video / Osc |
| P12 Undulate | the undulation's depth, x0 .. x2.2 (465 = the clip): 0 % = the bare ramp (plain parallel diagonal stripes), 100 % = the S-curves and saddle overdriven into whorls |

Glides (1/8 of the gap per field, +-2 deadband) on K1, K2, K3, K5, K6 and P12.

## Video
- **Video mode (the default).** Camera luma, as (Y >> 2) - 16 from a one-line buffer, is added to the ripple
  phase at Etch: the ripples bend around the picture, while the clip's composition reads clearly at the default
  Etch. With no input, Video mode is the still.
- **Osc mode.** A drifting 2-D triangle lattice (640 x 540 virtual px) feeds the same etch path: the ripples
  wobble gently, and Etch scales it.

## Engine
- **Per-field sequencer** (vblank zone): one serial shift-add multiplier, 20 slots, the slot decoded two clocks
  ahead.
  - The exp2 ROM gives N (Ripples) and the band frequency.
  - It computes U, N U, the plane's x / y steps and base (Q20, with N), the band depth (square law), Blue,
    Flow, the fleck threshold and Etch.
  - Per mode: the plane / fold / red-offset start values and line steps.
  - It shares the glide with the knobs.
- **Per-line engine**: it computes the NEXT line on a 24-bit serial multiplier, in ~135 clocks (it fits SD's
  858-clock line).
  - The table rows and line fraction, and the plane start (c_base + c_syl y, plus flow and wobble).
  - The band oscillator: a cos / sin ROM, giving the band modulation (Q4) and the wobble.
  - Two hashed noise seeds (the 8-line group and the next) and the jitter target, eased per line.
  - The red-offset start. Line accumulators carry the fold (v, u - v) and the red offset.
- **Prefetch unit**: per 32-px cell, in 13 clocks, into lane P.
  - It reads the two table rows of a node (D 12-bit Q7, E and A 4-bit each) and interpolates vertically: D on
    5 bits of the line fraction, E and A in 8-line steps.
  - It scales D by N U on a radix-8 serial multiplier, E and A by the band modulation, and computes the slope
    to lane B, and x xs.
  - In hblank it fetches the line's first two nodes, and the lanes shift twice.
- **Beam** (forward DDAs): table coordinate, plane (Q20), red offset (Q20), fold v (Q14). The D lane restarts
  at every cell entry at lane B with lane P's slope. That is exact at a cell's first h, which is where the HD
  and SD lookup starts; at 720p a cell entry lands 0–2 h in.
- **Pixel path** (15 stages):
  - E / A horizontal interpolation (2-bit fraction).
  - Phase = plane + D, plus etch.
  - Pulse ROM addresses (Wave picks both tables' half).
  - Fold sum, then fold x Blue.
  - Envelope x pulse, amplitude x pulse, and the fleck noise.
  - Comparator, palette, then RGB to YUV.
  - The envelope / amplitude pair rides a 256 x 16 block-RAM ring from stage 3 to 8.
- **Output**: one [1 2 2 2 2 2 2 2 1]/16 box on Y, U and V. The 8-back tap is a block-RAM ring, and the running
  sums snap back to black on 8 blank samples (resync). Then luma 13/16 and the blanking gate on the generated
  avid.
- **ROMs** (`undulate.py` writes `undulate_pkg.vhd`):
  - phase / envelope table 2048 x 16 (8 EBR) and fleck amplitude 2048 x 4 (2);
  - pulses: green 512 x 8 (sine | square) and red 512 x 8 (sine^6 | square);
  - cos 256 x 8 and exp2 256 x 16;
  - line buffer 2048 x 8 (4) and three rings (3). 21 EBR in all.
- **Contracts**:
  - the generated avid (parity-locked start, field-latched width);
  - one latency, C_LAT 20, in every mode;
  - virtual 1080-line coordinates (SD shows the centre 4:3);
  - colours in the hardware convention (U = Cr, V = Cb).
- **Verified**:
  - GHDL 720p, decimation 1 (v0.1.0; defaults are unchanged in v0.1.1): Osc and Video renders match the integer
    model `imodel.py`. The 3 x 5 region means agree within 1–2 levels, red coverage is 8.1 % against 8.2 %, and
    the remaining difference is the noise realisation.
  - Motion pair at decimation 2: see above.
  - The control sheet `sheet.png` is rendered from `imodel.py` (the RTL arithmetic); the S10 row is re-rendered
    for v0.1.1.

## Status
- **v0.1.1 built 2026-11-04 with router2 (the builder's default); all six configs on seed 1. Not flashed.**
- Post-route Fmax:

  | Config | Fmax (MHz) |
  |---|---|
  | HD Analog | 81.96 |
  | HD HDMI | 74.31 |
  | HD Dual | 90.33 |
  | SD Analog | 76.64 |
  | SD HDMI | 84.93 |
  | SD Dual | 80.35 |

- 7,054–7,072 / 7,680 LC (92 %), 21 / 32 EBR. iceunpack OK x6. The packed config is byte-identical to the
  v0.1.1 TOML.
- Output: `out/rev_b/ron/heirloom/undulate.vmprog`.
- Rebuild: `MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh undulate` (or `./build_heirloom.sh undulate`).
- **HD HDMI's margin is thin (74.31 MHz).** It routed under a machine load of ~31; v0.1.0's near-identical
  netlist routed this config at 87.27. If a rebuild misses, re-route HD HDMI alone with seed 2–3 and repack with
  `vmprog_pack.py`, or rebuild under less load.
- v0.1.0 (2026-11-04, superseded): seed 1 everywhere; HD Analog 84.30, HD HDMI 87.27, HD Dual 85.06,
  SD 78.51–87.82 MHz.
- **Fit history**:
  - The first RTL multiplied N U D per pixel and had a Mirror switch (bidirectional DDAs): 8,574 LC (111 %).
  - Now D is pre-scaled per node in the prefetch and the beam is forward-only (Mirror became Wave).
  - The plane, offset and fold DDAs are narrowed, and the output is one box: the documented contract, where
    lozenge used two.
  - The YUV and fold constants use fewer signed digits, and the noise is blended at the IIR's input.
  - Standalone-yosys ablation guided the cuts (`notes.md`).
- No pin-skew screen was run. If HD HDMI shows lines, re-seed that config.

## Deviations from the photo
- **The fringe-birth band** (x 1250–1550, top half), where the still's stripes split as the period drops from
  40 to 23 px, can't be one smooth phase. The table smooths it, so the top right has ~20 stripes against the
  still's 25–29 along x = 1500–1700, and is coarser.
- **Fleck shapes** are blobs from a smoothed noise comparator: coverage and run lengths match (h 10 / 40, v 6 / 14
  against 9 / 30, 4 / 11). The still's flecks are more ragged and stringy along the stripes (camera and chroma
  artifacts).
- **Blue** is the fitted fold with simplified coefficients (144 |v| + 80 u, no v^2 term); cyan tints under the
  green come from that fold.
- **Softness and luma.** Horizontal softness is one 9-tap box (sigma ~2.4 px) against the still's ~1.6 px.
  Luma uses 80 / 144 / 32 weights, and drawn whites are ~777 after the 13/16 scale.
- **Small constant shears**: the phase is read 2 px late and the red offset 4 px late.
- **Not drawn**: the capture border, and the bright streaks in the still's left 40 px at the top.
- **Resolutions**: 720p shows the same geometry as 1080p (sub-pixel D shifts at cell entries). SD shows the
  centre 4:3 (x 264–1704 virtual px), so the left and right sixths are off screen.
- **Cut for budget**: the planned Mirror switch (replaced by Wave) and the red offset's XY term (2 degrees).

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 320 -> 512 (v0.1.2). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 loads at 100 % (initial_value 1023, set by the orchestrator, with the version bump), and the camera effect at the top of the knob is 25 % stronger on bend / element programs. Bend-type: the camera's luma is added to the ripple phase. The etch constant is 771 -> 964 (x1.25), so c_eg peaks at 962 (was 769) and still fits 10 bits. Top: 3 -> 3.75 cycles per full luma. The ripple phase wraps by design. The camera and the Osc share this gain, so both are 25 % stronger. The gain is computed per field (no new pixel-path multiplier, latency unchanged). Checked: a GHDL render of old against new code at K6 = 100 % (the K6 glide bypassed in the scratch copies), `.heirloom_work/rb_undulate/k6b/k6b_cmp.png`: the same picture with a stronger camera bend, with no wrap and no new artifacts.

- Build: router1; SD HDMI on seed 3 (seeds 1-2 stalled router1, timeout; dupin: 0 CARRY I0==I1), the other five on seed 1; worst HD 89.31 MHz (HD Analog; HD HDMI 91.79, HD Dual 98.32); SD 90.99-91.37; 7064-7071 LC, 21 / 32 EBR.

## v0.1.4: HW-captured defaults (2026-11-20)

Ron dialled the look in on hardware (v0.1.3), captured with `./capture_preset.sh --defaults`:
K1 Ripples 389, K2 Bands 604, K3 Blue 546, K4 Flow 0 (−100, full-speed reverse), K5 Flecks 680, S9 Wobble On,
P12 Undulate 661 (K6 Etch, S7, S8, S10, S11 unchanged). The vmprog was repacked from the v0.1.3 bitstreams (only the
settings block differs, 203 bytes), so timing, seeds and LC are as in v0.1.3 (SD HDMI seed 3). Presets are unchanged.
