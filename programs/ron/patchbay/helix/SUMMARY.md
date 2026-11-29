# Helix: DNA double helices

**v0.1.0 built 2026-11-29, not flashed.** Patchbay (wave 3). Flash `out/rev_b/ron/patchbay/helix.vmprog`.
Presets are hand-written placeholders.

## The patch

    H ramp -> sawtooth divider (K2 Columns) -> one helix per column, a helix on the centre line
    V ramp -> sine VCO A, synced to V (K1 Pitch); per column +0.29 turn, a slow detune LFO drifts the columns apart
    VCO A -> phase-shift network (S7 Form: 130 deg B-DNA / 180 deg Ladder) -> sine VCO B
    VCO A, B sine x radius (K4 Radius, + the camera swell) -> the two backbone x positions
    VCO A, B cosine (quadrature) -> depth -> comparator zA vs zB -> which strand is in front; depth -> dimming
    window comparators |x - xs| / half-width (half-width from a table over |cos|: wider where the strand slants)
        -> rounded soft-key tube profile (16 signed steps: dark rim, body, side highlight) + a glow ring to 2 widths
    pulse train synced to V (10 a turn; Ladder 5 thick), gated between the strands -> base-pair bars, split at the
        middle into A-T / G-C halves; colour = 4-step sequencer addressed by a noise hash of the rung index,
        clocked one step every 48 fields (S8 Bases)
    S9 Lay: odd columns mirrored, half a turn on, keyed to the second strand colour pair (a woven chevron)
    P12 UNZIP: fork depth (+ a triangle LFO per column, +-64 lines) -> smoothstep ramp u above the fork ->
        the strands splay apart (s = u (cap - Rs)) into single helices (radius x (1 - 0.44 u)), the bars break
        into half-bars that stay on their strands; the splayed strand B rides in front
    camera luma -> 8-px cells -> vertical slew (1/32 a line, 12-bit line store) -> 2 horizontal slews -> knee
        + K6 gain (Lq) -> (a) swells each helix's radius (sampled at its axis, two lines back)
                       -> (b) keys the base-pair pulse train out past the strands as a line screen (tint lines,
                              thicker where brighter), and fades the DNA towards it by Lq/64 quarters
    S11 Osc: the shell's drifting triangle lattice at 1.6x the camera gain, at the same point
    K5 Colour: chroma transform of the drawn elements (8 zones: U / V swap, invert U, invert V); the ground stays
    S10 Colours: colour ROM bank (Neon on deep blue / Textbook on cream, where the glow becomes a drop shadow)

## What it draws

Five vertical double helices on a deep blue ground: two glowing backbone tubes per helix (magenta and cyan,
the strand behind dimmer), crossing over and under with the unequal major and minor grooves of B-DNA, short
four-coloured base-pair bars between them, a faint glow round the strands. Neighbouring helices sit at
different phases. Motion at the defaults: the helices turn (K3 at 680, about 0.15 turn/s, the bars travel up
the helices), the columns slowly detune against each other, and the base sequence clocks on (a colour step
every 0.8 s); the replication fork's LFO drifts too, visible once P12 opens it.

## Controls

| Control | Module | What it does |
|---|---|---|
| K1 Pitch | VCO A / B frequency (V-synced) | 0.8 .. 6.4 turns a screen height, linear (default 292 = 2.4 turns); glided |
| K2 Columns | H sawtooth divider | 2 .. 8 helices, continuous spacing: they slide apart from / together into the centre; glided |
| K3 Spin | VCO phase LFO | rotation, bipolar, square law, +-8 deadband; full = 1.5 turns/s; centre = still (the detune and the base clock keep moving) |
| K4 Radius | VCO output level | helix width 0.30 .. 0.92 of the column's room (thin twisted cords .. fat helices touching); glided |
| K5 Colour | colouriser chroma transform | 8 colourings of strands, glow and bars (swap / invert U / invert V), stepped, 8-code hysteresis, the two ends always select the end zones; 512 (zone 4) = the designed palette; the ground does not change |
| K6 Camera | camera level | 0 % = the black-input picture exactly; 100 % (default): radius swell + line screen + fade (see Video) |
| S7 Form | phase-shift network | B-DNA (130 deg, grooves, 10 thin bars a turn) / Ladder (180 deg, symmetric, 5 thick bars a turn) |
| S8 Bases | pulse-train gate | On / Off (backbones only; the camera's line screen goes with the bars, the fade stays) |
| S9 Lay | column parity | Parallel / Staggered (alternate helices mirrored, half a turn on, gold / lime strands) |
| S10 Colours | colour ROM bank | Neon (magenta / cyan on deep blue) / Textbook (orange / blue on cream, drop shadows) |
| S11 Source | camera input | Video / Osc |
| P12 UNZIP | replication fork | 0 % tight double helices .. 50 % the fork half way down, strands splayed above it .. 100 % every pair splayed into single helices fanned apart from the bottom, half-bars bristling inward; glided |

Stepped knob: K5 only (zone hysteresis with end exceptions, separatrix's code).

## Video

- **Video (default).** Camera luma ((Y >> 2) - 16) through the shell's 8-px cells, a vertical one-pole slew
  (1/32 a line, 12-bit state per cell in a block RAM) and two horizontal one-poles (1/16 a pixel), then a knee and
  the K6 gain: Lq = min(255, (lum - 55) G / 256), G = 17/32 K6. Lq does three things: (a) at each column's axis it
  swells that helix's radius (R0 + 0.81 R0 Lq / 256, capped), so helices bulge over bright areas; (b) the base-pair
  pulse train (at twice the bar rate) leaks out past the strands as tint lines whose thickness grows with Lq, so
  the picture is redrawn as a line screen locked to each helix's base pairs; (c) the DNA fades towards that screen
  by Lq/64 quarters (up to 3/4). With bear.png at 100 % the bear reads as a vivid-DNA head-and-ears silhouette on a
  pale hatched ground (camera.png); selfie.jpg (mid-grey collage) gives a milder pattern. Every edge stays a clean
  curve (all three effects come from the slewed luma).
- **Osc.** The drifting 640 x 540 triangle lattice at 1.6x the camera gain: a diamond lattice of vivid and ghosted
  DNA with the line screen in the ghost zones.

## Engine

- **Per field (vblank zone, "no avid for 1024 clocks").** Glide (K1, K2, K4, K6, P12; 1/8 per field), knob decodes,
  11 products on ONE serial multiplier (Pitch, line phase step, column phase step, fork depth, camera gain, fork
  ramp gain, radius, slope coefficient, spin), one serial divider (column pitch 15728640 / N8, tube width
  131072 / w), then the 32-entry tube-width table on the same serial multiplier, the camera column store cleared,
  and the line engine kicked once for line 0 (zone clock 3100; the zone needs about 3,500 clocks after the idle
  test, every real timing gives 14,000+).
- **Per line.** Kicked at every line start, the line engine computes the NEXT line's 9 column records (26 clocks a
  column, 234 clocks a line) into the other bank of a ping-pong column store (80-bit records, 5 block RAMs): column
  phase, quarter-wave sine ROM (4 lookups), camera swell, fork ramp, unzip shrink and splay, the two positions,
  front / depth, two width-table reads, bar on / shade / colour hash / half-bar length / direction, the line-screen
  phase; one pipelined 12 x 12 multiplier (7 products a column).
- **Per pixel (stages 1 .. 14).** Beam x and column phase; column record read; two distances; |d| / 2 and the
  half-bar windows; two 8 x 8 width products (two partial products each); inside / profile / glow; the element
  (front strand > half-bar > back strand > glow > ground; depth dithered by pixel parity) -> one colour-ROM read
  (2 palettes x 448 shaded colours, 8 block RAMs); the K5 chroma transform; the camera fade.
- **Output.** U and V through a [1 2 2 2 2 2 2 2 1]/16 box (8-bit samples, per-line resync), luma [1 2 1]/4 at the
  same group delay, luma 13/16, the blanking gate. One latency (C_LAT 16) in every mode; generated avid; virtual
  1080-line coordinates; colours in the hardware convention (U = Cr); drawn whites ~777.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 36 (HSYNC +1.84 ns, data <= -1.75 ns, 81.59 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh helix router2 36 hd_hdmi. Screen data: .heirloom_work/rb_helix/skew/.

- **v0.1.0 built 2026-11-29 with router1 (`NEXTPNR_ROUTER="--router router1"`), all six configs on seed 1, not
  flashed.** Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh patchbay helix` ->
  `out/rev_b/ron/patchbay/helix.vmprog` (451,800 bytes). router2 was not tried.
- Post-route Fmax (the builder's last report per config, PASS on seed 1):

  | Config | Seed | Fmax (MHz) | LC |
  |---|---|---|---|
  | HD Analog | 1 | 92.95 | 6,763 |
  | SD Analog | 1 | 92.68 | 6,767 |
  | HD HDMI | 1 | 89.53 | 6,771 |
  | SD HDMI | 1 | 100.46 | 6,777 |
  | HD Dual | 1 | 90.39 | 6,778 |
  | SD Dual | 1 | 94.92 | 6,788 |

  6,763 - 6,788 / 7,680 LC (88 %), 19 / 32 EBR, iceunpack OK x6, the packed config carries the presets.
  No pin-skew screening.
- **Checks** (working files in `.patchbay_work/rb_helix/`):
  - `check.sh` clean; `scan.py`: 0 integer-minus-signed sites; standalone yosys of the final sources: 19
    SB_RAM40_4K, 0 transparency emulations; dupin: 0 CARRY I0==I1, 0 duplicate LUT inputs.
  - GHDL 720p60, decimation 1, black input, every control at its default: **bit-exact with the integer model
    `imodel.py`** (0 of 917,444 compared pixels differ, rows 1 .. 719; the capture sits 4 px left of the generated
    avid, as in every shell program). `rtl_default.png`.
  - A later default frame (warm-up 8, field 9): **0 differing pixels** against the model at field 9; 581,525 of
    921,600 pixels changed against the field-3 frame, so the helices move exactly as the model moves them
    (`rtl_motion.png`).
  - NTSC (480i, `--video-mode ntsc --decimation 1`, 720 x 243 field): **0 differing pixels** (`rtl_ntsc.png`): the
    centre 4:3 of the same picture. 1080i (`--video-mode 1080i5994 --decimation 2`, 960 x 270 field): **0 differing
    pixels** (`rtl_1080i.png`).
  - The stepped knob K5 at 0 and at 1023 (720p, decimation 2): **0 differing pixels** each (`rtl_k5lo.png`,
    `rtl_k5hi.png`; the end zones select).
  - Osc (`rtl_osc.png`) and selfie (`rtl_selfie.png`) frames match the model's renders in structure (the lattice's
    vivid / ghosted diamonds, the line screen) but not bit for bit (camera-path alignment, see below).
  - `thincheck.py` (1-row lines >= 24 px, on the model): none at the defaults, P12 0 / 100 %, Ladder, K2 max, at
    720p and 480i; only K1 at its maximum on 480i gives 1-row bars (12 - 24 runs of 24 - 49 px: 64 bars a screen
    on 243 lines).
  - `sheet.png`, `strip.png`, `camera.png`: control sheet, 8-frame motion strip, camera strengths (bear + selfie),
    all from the integer model.

## Cut / deviations

- **Free bases at 100 % cut** (spec cut order item 2) to fit: the first full RTL (with a per-field colour-table
  writer for a continuous K5 hue rotation and the free bases) measured about 10,400 LC. The climax keeps the fan of
  single helices and the half-bars. The cut order's first item (Staggered) was kept because it costs almost
  nothing; the back-strand dimming was kept.
- **K5 Colour is eight stepped colourings, not a continuous palette rotation** (a continuous rotation needs the
  per-field writer, ~1,300 LC). It recolours strands, glow and bars and leaves the ground.
- **B-DNA uses 130 degrees, not 150**, so the major / minor grooves read at a glance; **Ladder also halves the bar
  count and thickens the bars**, so S7 is an unmistakable flip.
- **Pitch is linear in turns** (0.8 .. 6.4), not exponential (saved two multiplier slots).
- **The camera does more than the spec's radius swell**: the swell alone (one value per helix) could not make the
  bear recognisable, so the slewed luma also keys the base-pair pulse train out as a line screen and fades the DNA.
- The tube width follows the strand's slope with the nominal radius (not the camera-swollen or unzipped one).
- The fork depth LFO is a triangle per column (+-64 lines); all columns share one fork law.
- **SD (480i / 576i) shows the centre 4:3 of the 16:9 picture** (3.75 of the 5 helices at the defaults), same size
  and shape; 720p and 1080p draw the same picture.
- Row 0 of each field uses the camera column samples cleared in the zone (lines 0 - 1 have no swell).
- The camera path's per-pixel alignment against the pixel stages is a few pixels (it runs on the source avid); the
  model does not reproduce it, so camera / Osc renders match the model in structure, not bit for bit.

## Unsure on hardware

- Crisp moving tube edges at HD HDMI: the shell's conditioning is in (single chroma box + luma [1 2 1]); if bars
  show, widen the chroma first (add the second box back: +1 EBR, ~+100 LC).
