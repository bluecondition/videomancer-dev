# Overlook

**The Overlook Hotel carpet (David Hicks' "Hexagon" from The Shining) as a
zoomable pattern generator** — v1.0 built from the user's exact vector
spec (`proto/proto_v22.png` is the accepted prototype); v1.3 (2026-10-05) adds a
corridor-floor perspective, a video halftone and the hardware contracts.

**Status: v1.3.1 signed off by Ron 2026-10-06; v1.4.0 (2026-12-31) holds the
changes he approved in the review.**
Presets are hand-set placeholders; recapture with `./capture_preset.sh`.
Build with router1.

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 80.69, SD Analog 82.96, HD HDMI 88.13, SD HDMI 85.85, HD Dual 79.18, SD Dual 82.48, HD Standalone 76.64, SD Standalone 83.20; HD HDMI HSYNC -0.20 ns.

## The pattern (definitive spec)

- The orange figure is a set of identical horizontal **serpentine
  polylines** stacked vertically at the same phase.  Their upward peaks
  and downward V-tips interlock without touching.  The hexagon "cells"
  are pure **negative space** — there are no closed shapes.
- Solid red hexagons float in the dark field; none touch the orange.
- User tile 100×142 px, stroke 12.5, **miter joins**; scaled ×10.24 →
  1024×1454 texture units, stroke 128.  Half-period polyline (x-fold
  symmetric about 0 and 512):
  `A(0,0) B(374,210) C(374,650) D(143,773) E(143,1213) F(512,1423)`.
- Red hexagons: regular pointy-top, circumradius 169, at (0,430) and
  (512,993) per tile.
- Colors (user spec): plum #341A23, orange #F05632, red #B41E37.

## v1.4.0, 2026-12-31 (approved review changes)
- **halftone-ragged**: `p_half` + `p_hram`. The camera's luma goes through a one-pole along the line, is sampled once
  per 8 virtual px and mixed into a column memory (`h_ram`, 256 x 16, one block RAM) down the picture. The pattern
  reads that memory a few columns ahead, which takes back the lag. Width 8 / 16 / 32 / 64 virtual px by the row's
  hexagon size (`s_hk` from the row's du), so neighbouring cells stay apart. The first line of a field is taken as it
  is (`s_top`). Radius = luma x (40 + K5/16) / 16: white at K5 100 % reaches the orange lines, at 0 % it leaves a dot.
  - `no_rw_check` on `h_ram`: while column c is written, the read address is c + 1 or a column at least 3 further on.
- **halftone-preset-hides-camera**: Zoom 200, Night On; Hex Size 1023, not 900: with the smoothed halftone faces read
  best there (compared at 700 / 900 / 1023).
- **perspective-jumps**: `s_kg` = K3 with 4 fraction bits and the zoom's 1/16 glide (vblank steps 56..54); `|s'| x K`
  is multiplied in two parts (line steps 63, 62). K3 40 -> 44 was one 6 px hop at 720p, now it is spread over some 40 fields.
- **camera-above-horizon**: only with S9 on. `p_cam` taps `data_in`, 5 clocks to R5, and fades it to 64 / 512 / 512 with
  `s_cf` (0..63), full 126 virtual rows above the horizon row found in the field before (`s_hrow`). The blanking gate
  comes first in R5, the latency stays 8. Mirror has no rows beyond the horizon, nothing changes there.
- **knob-bottom**: `s_k6live`; K6 below 5 is a label index only until the knob has once read 5 or more.
- **same-speed**: drift step x 1 / 1.25 / 2 / 2.5 for 60 / 50 / 30 / 24-25 fields a second, and the base step is half
  of what it was, so 1080p30 keeps its speed bit for bit (`s_dst`, `f_spd`). At 720p60 the picture after 20 fields is
  the one of 10 fields before the change (d = 0.00), in the corridor too. The zoom and K3 glides are per field as before.
- Checks: flat carpet (K3 = 0, drift at the centre) bit-identical at 720p, plain, Weave + Gold Room and Night +
  Inverse + Lobby Blue. 1080p30: power-up, Gold Room, Room 237 and Wall to Wall d = 0.
  Corridor, Lobby Drift and Valley with the drift still: d = 0 at 720p once the K3 glide has settled; at K3 = 1020
  0.06 % of the pixels differ, on edges.
- 6943 / 7680 LC, 1 RAM on HD Analog: 80.7 / 83.1 MHz (seeds 1, 2); HD HDMI 88.1, HD Dual 79.2 (7095 LC), seed 1.
  HD Standalone does not route on seed 1 (router1 stops at 14562 open arcs, killed after 300 s, as often with the
  Standalone core); seed 2 gives 76.6 and seed 3 85.3 MHz, so the stock build falls back to seed 2 there.

## How it works

- The stroke is evaluated **exactly**: per-segment perpendicular slabs
  clipped by the miter lines at each join — 24 half-plane tests
  (segments 1–5 of this row, segment 5 of the row above whose V-tip dips
  in, segment 1 of the row below whose apex pokes up).  All plane
  normals quantize to shift-add slopes, so the whole figure needs just
  **five shared x-products** (9/16, 17/32, 73/128, 19/32, 37/64 of the
  folded x) and **five 12-bit adders**; every plane is then a constant
  compare.  Hexagons: `37/64·|dx| + |dy| ≤ 169` and `|dx| ≤ 146`.
- Pipeline: R1 fold, R2 products, R3 sums, R4 compares+select, R5 paint.
  No BRAM, no line buffer, no pixel-rate multiply.  v1.1: all pattern
  coordinates carry 4 FRACTIONAL bits (edges quantize at 1/16 texel) and
  every slope product is a single wide sum with ONE final shift — both
  fixes for the ragged-edge regression (multi-truncated shift sums made
  irregular staircases).
- **Zoom DDA** (P12): u 16-bit free-wrap (tile = 1024), v 17-bit wrap
  93056 by conditional subtract.  v1.1 zoom law
  `du = (128 + t[6:0]) << t[9:7] >> 2` is CONTINUOUS across octave
  boundaries (the old 64+t[6:0] law jumped backwards ~33% at every
  octave crossing = the "random jumps"), and s_du GLIDES to the target
  through a 1/16-per-frame IIR that also swallows P12 ADC jitter.
  Screen-centre anchoring via measured W/H through the shared vblank
  multiplier; interlace doubles line step + offsets odd fields.
- Palette U/V-swapped for hardware (mondrian convention).

## v1.3 (2026-10-05) — finalization pass

**Per-line perspective engine.**  Runs during the previous line (57 steps
on the shared vblank multiplier, swapped in at active-video rise; line 0 is
recomputed on every blanking hsync before the field, idempotently).  For
frame row s' from centre (|s| under Mirror):
`D = 64*H/2 + K*s'`, `r = (H/2 << 18)/D` (16-step serial divider, Q4.12),
`du = du0*r` (6 frac bits), `u0 = ucen - du*W/2`, `v = vcen + s'*du`
(mod 93056, 9-step ladder).  K = 0 reproduces the flat carpet exactly
(r = 4096).  This is a true ground-plane homography with square texels at
the centre row; the horizon enters from the top at K = 25% and sits 3/8
down at 100%.  Beyond the horizon (D <= H/32*2) clamps and paints black.
Fog = min(depth table linear in 1/r — i.e. in screen rows — full at r <= 2;
density fade du 3072..5120).  Depth-linear fog was only 9-34 rows deep and
read as a hard horizon.  The engine also pre-fades the palette per line
(fog x Night) via a generic lerp pipeline, so the pixel path only selects.
The u accumulator gained 6 fractional bits (22-bit): integer per-line du
would jitter edges ~5 px at the screen sides.

**Contract fixes:** program_type `processing` (S9 reads data_in; synthesis
routes no input = green); outputs gated to neutral outside avid; serrated-
vsync saw-active guard (each extra edge re-ran the sequencer: drift/breathe/
glide sped up and `s_ilace` cleared itself); bottom field = field_n '0'
(was the top field — a crawling comb on every diagonal); latency 5 -> 6
(the colour was one clock behind avid); Night fades toward black 64 (was
y/4 = Y 23..46, below black).

**Control changes:** K3 Glide + S7 Glide (two controls for something you
can't see) -> fixed 1/16 glide, K3 Perspective, S7 Mirror.  Drift steps by
d*du (constant screen speed, was ~250x slower zoomed out).  Zoom law over 6
octaves (du 32..2040, tile 2048..32 px; was 8 px = aliasing).  Breathe
+-25% / 8.5 s (was +-3%).  Weave = 3-round add-mixed hash (max neighbour
correlation 0.08; the old xor-only hash made diagonal stripes), +-32 codes,
cell ~1-2 px per zoom octave, scaled by line fog.  K6 Scheme labelled
(equal fifths, v<5 = label index).  S9 Halftone replaces Video Ground:
hr = hr(K5) - 2900 + 4*(Y-64) per pixel, clamped 0..6880 (strict compare so
radius 0 draws nothing).

## v1.3.1 (2026-10-05)

S10 Breathe -> **Inverse** (Ron didn't like Breathe; picked from Inverse /
Outline / Pile relief / Blood flood).  Vblank step 30 swaps the field and
orange palette registers after every frame's fresh load (so it never
toggles cumulatively); Night factors stay by role (ground 1/4, serpentine
1/2).  Breathe and its multiply steps removed.  The Room 237 preset is now
Night + Inverse.  Categories fixed to Pattern / Film / Render (Generative
and Art are not in the firmware's 37-name list).  Build (router1): all 6 configs seed 1 — HD Analog 87.0,
HD HDMI 89.8, HD Dual 89.2 MHz (SD 83.7 / 88.1 / 84.7); 5,636–5,657 LC (74%).

## Controls

| Control | Function |
|---|---|
| K1/K2 | **Drift X/Y**: bipolar, deadbanded, constant screen speed (Y = walk the corridor) |
| K3 | **Perspective**: flat carpet -> corridor floor, horizon from the top, fogged; full resolution, 1/16 glide (v1.4.0) |
| K4 | **Weight**: serpentine stroke width |
| K5 | **Hex Size**: red hexagons ~60..140%; under S9 the halftone's gain, white fills the cell at 100% |
| K6 | **Scheme**: Classic / Gold Room / Lobby Blue / Deep Night / Mono Amber |
| S7 | **Mirror**: rows mirror about centre; with Perspective, a carpet valley |
| S8 | **Weave**: texture-anchored pile grain |
| S9 | **Halftone**: smoothed input luma sets each red hexagon's size; the camera shows above the corridor's horizon |
| S10 | **Inverse**: field and serpentine colours swap (orange ground, plum serpentines; the hexagon gaps read as orange cells) |
| S11 | **Night**: field 1/4, orange 1/2 toward black, reds full |
| P12 | **Zoom**: exponential, continuous, centre-anchored, glided |

P12 values were remapped (`P' = 1023 - 4/3*(1023-P)`) so the old default
zoom (719 -> 618) looks the same under the 6-octave law.  Presets are
hand-set placeholders; recapture from hardware.

## Build (v1.3)

2026-10-05, **build with router1**: `NEXTPNR_ROUTER="--router router1"
./build_programs.sh ron overlook`.  All 6 configs seed 1: HD Analog 85.1,
HD HDMI 85.1, HD Dual 90.8 MHz (SD Analog 91.3, SD HDMI 81.4, SD Dual 85.5);
5,745–5,764 LC (75%), 0 BRAM.  Packaged `out/rev_b/ron/overlook.vmprog`
(v1.3.0).  Not HW-tested.  (router2 on the same netlist: seeds 1 and 3
stalled, seed 2 missed, seed 4 reached 83 MHz.)  The first v1.3 build sat at
74.4 MHz, limited by the control if/elsif chain gating ~200 line-engine
clock-enables plus the raw sync pins; registered sync events + independent
ifs fixed it (see TECHNIQUES).

## Controls (v1.2, superseded)

| Control | Function |
|---|---|
| K1/K2 | **Drift X/Y** — bipolar texture drift, deadbanded at centre |
| K3 | **Glide** — zoom smoothing strength (1/2..1/256 per frame) |
| K4 | **Weight** — serpentine stroke width, ~4..20 px at spec scale |
| K5 | **Hex Size** — red hexagons ~60..140% |
| K6 | **Scheme** — five stepped palettes: Classic / Gold Room / Lobby Blue / Deep Night / Mono Amber |
| S7 | **Glide** on/off (off = raw slider tracking) |
| S8 | **Weave** — texture-anchored fibre dither on luma |
| S9 | **Video Ground** — dark field becomes dimmed input video |
| S10 | **Breathe** — slow ±3% zoom triangle, ~17 s cycle |
| S11 | **Night** — field ¼, orange ½, reds full |
| P12 | **Zoom** — exponential, continuous, centre-anchored, glided |

All control math (palette select, slab bounds, drift, breathe) runs per
frame in a 63-step vblank sequencer through one shared registered
multiplier — zero pixel-rate cost.  The miter clip lines never move;
only slab half-widths and hex bounds are per-frame registers.
Timing lessons from this rev: a smooth 9-channel palette crossfade
(double-variable palette mux into the shared multiplier) built a
17 ns sequencer cone — stepped schemes replaced it; and the glide's
variable barrel shift had to be pipelined over three sequencer steps
(diff / shift / apply) to keep it off the critical path.

## Build (2026-07-19, v1.2, superseded)

All 6 configs full clock (HD Analog seed 2, rest seed 1): 77.8–85.1 MHz
on the HD configs (SD floors trivially met), 4,576–4,593 LCs (60%),
0 BRAM.  Packaged to `out/rev_b/ron/overlook.vmprog` (v1.2.0).
Not HW-tested.

## History

Eleven geometry iterations from verbal specs and image readings (closed
hexagons, stems, eyes, channels, necks — all wrong) until the user
supplied the exact serpentine polyline vertices.  Lesson recorded in
memory: for a known GRAPHIC design, ask for exact vector geometry first.

## Ideas / next mods (discussed, not built)

- Luma-modulated stroke weight (needs slab tests rewritten as
  |plane - centre| <= hd + delta, ~+400 LC)
- Generated avid (cubist, ~25 LC) if thin coloured lines show on HW

## Resolution scaling (v1.3.3, 2026-10-17)
- Baseline: texel step per pixel (tile 2048..32 px): 720p 1.5x, SD hugely
  zoomed (and 2:1 tall: the field_n-toggle interlace test never fires on
  hardware, where field_n is tied high).
- Fix: virtual 1080-line units from the timing ID (`registers_in(8)`, steps
  decoded every clock). The measured width (Q.1) and height (Q.8), the
  perspective engine's row counter (Q.8, seeded +0.5) and its step are
  virtual, so du / D / r / v are per virtual unit; the per-pixel u step is
  the line's du times the x step (line-engine state 6). Tile, zoom, drift,
  horizon and fog follow screen height; SD is a 1440-wide 4:3 window with
  square texels. `s_ilace` / `s_fpar` and the bottom-field seed are gone.
  Weave grain stays texture-anchored (cells ~0.5-1 px at SD).
- 1080p bit-identical (sim diff 0).
- Build: `MAKE_TIMEOUT=1500 SEED=1 NEXTPNR_ROUTER="--router router1" ./build_programs.sh ron overlook`,
  all 6 seed 1: HD Analog 89.1, SD Analog 83.6, HD HDMI 79.2, SD HDMI 88.7,
  HD Dual 81.7, SD Dual 85.1 MHz; 5766-5788 LC (75%), 0 EBR.
