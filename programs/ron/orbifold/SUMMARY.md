# Orbifold — summary

## v1.1.0, 2026-12-31 (approved review items)
- **Zoom restart with the camera on** (S11-S14): level 0 and the finest drawn level get their own camera weight
  `min(luma, fade * 4) << gain` (`s_clip0`, `s_clipF`, `s13_V0`, `s13_VF`), so the weight is 0 when the ring is gone.
  480p, still source, defaults: change per frame at the restart 252 -> 54 (neighbours 62 and 74). P12 0: 241 -> 39.
  Discs: 266 -> 26. **Mixed** also jumped without the camera, because circles and stars swapped at each restart:
  `q_odd` toggles with the wrap of `zphase`, so a ring keeps its shape (289 -> 117, neighbours 106 and 119).
- **K2 Radius** (states 10/11): `K2 * tmax >> 10` on the serial multiplier. tmax 318 (Sparkle 512, Cross 448), not the
  proposed 362: at 362 every shape was black at 100 % with the camera off. The default moves from 318 to 512 (50 %) and
  the ring presets from 490 to 789, same radius (bit-exact before the smoothing). %-displays on K2 and K3.
- **Small rings**: cells end at 8 real pixels (size class 6.0 at 1080, 5.41 at 720p, 5.0 at SD: `q_szl`, `s_dvis` = finest
  level drawn), over the last half octave. Stack dims that level (luma in vblank, chroma x k/8 before S18, `s_kF`); XOR
  thins it, because a dim ring would still cut the others. No line thinner than 1.5 pixels (`q_hm`, `q_hwl`): thin
  settings used to break into dashes. [1 2 1]/4 on Y, U, V before the blanking gate, line ends are their own neighbour.
- **S11 Camera** replaces Phosphor: U/V x2 about 512, held within 64..960; luma stays the level's own.
- **Camera delay in block RAM** (`r_yram`, `r_cram`, 2 EBR) instead of a 12-deep register chain. `no_rw_check` on both:
  the read addresses trail the write address by a constant 11 and 16 of 32, so they never meet.
- **K1 / K4**: the label index counts only until the knob has shown a real position (`q_k1live`, `q_k4live`).
- Latency 20 -> 24 (all modes). Presets: Polka Bloom, Climax retuned, Phosphor Lace became Camera Lace; camera on in
  Polka Bloom, Camera Lace, Halftone, Climax. Eight presets already, so there is no Init preset.
- **Same speed at every frame rate** (1080p30 keeps its speed): `zphase`, `orb_t`, `pul_t` (states 9, 40-42) count
  eighths of a step, `q_spd` = 4 at 60 fields a second, 5 at 50, 8 at 30, 10 at 24/25. The glide `q_ag` is unchanged.
  720p60, P12 0, K6 1023: 40 new fields = 20 old ones, difference 0.
- **Slimmer** (7295 -> 7124 cells with the speed change included): radii saturate at 511 (past every corner) and the
  squares drop their 3 lowest bits (1080p30: 0.0 to 0.2 codes mean difference), one gain mux for the camera weight.
- Size: HD Analog 7124 cells / 14 RAM (was 6444 / 12), SD Standalone 7052 / 16, HD Standalone 6906 / 13. Seed 2: HD Analog
  109 MHz, HD Standalone 100 MHz.
- Checks: LZX latency test PASS (24 = 24). Power-up against 1.0.1: 0.00 before the smoothing, d 20 to 32 with it (edges only).

v0.3.0 (2026-10-04) finalization rework. Status: timing-closed, NOT yet flashed.

Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 109.25, SD Analog 105.27, HD HDMI 99.93, SD HDMI 100.14, HD Dual 81.65, SD Dual 92.10, HD Standalone 99.83, SD Standalone 98.79; HD HDMI HSYNC -2.65 ns.

## Controls
K1 Shape (Circle/Square/Diamond/Octagon/Star/Sparkle/Cross/Mixed), K2 Radius,
K3 Thickness, K4 Depth 1-6, K5 Scale (0-3 octaves, up = bigger cells),
K6 Zoom (bipolar drift, centre deadband = still, right = zoom in),
S7 Corners/Middles, S8 Rings/Discs, S9 Video Off/Weight (luma fattens rings),
S10 Overlap Stack/XOR, S11 Rainbow/Phosphor, P12 Animate (per-level orbit +
radius pulse rippling down the scales; 100% = half-cell swing, rings collapse/swell).

## v0.3 changes vs v0.2
- Zoom: exp2-table mantissa (constant zoom rate, was linear = lurch every octave);
  12-bit mantissa (was 8 -> 3-4 px steps at screen edge); coarsest/finest level
  thin out over the last quarter octave before the drift wrap (was a pop);
  hue keyed on continuous size class + screen-space gradient (no colour jumps).
- K1 Scale + old P12 manual zoom merged into continuous K5 Scale; K5 Hue removed.
- Video background (cheesy, and green on HW: program was `synthesis`) replaced by
  Video Weight halftone; program_type now `processing` + blanking gate.
- Black background Y=64 (was 0); labelled-default index fix on K1/K4;
  serrated-vsync guard on the per-field sequencer.
- Vblank sequencer (one serial 16x10 multiplier, ~700 cycles) computes per-level
  thresholds, orbit offsets, hues, zoom mantissa.

## Build
All 6 configs seed 1, router2: HD Analog 90.6, SD Analog 89.7, HD HDMI 99.4,
SD HDMI 94.4, HD Dual 90.0, SD Dual 83.3 MHz. ~7300/7680 LC (95%), 0 BRAM.
Little LC headroom left -- the per-level pipeline FFs are the bulk.
v0.2 sources backed up in .orbifold_work/.

## Community port — fit for the stock SDK (v0.3.2, 2026-10-15)
- The stock LZX SDK builds 8 configs; its SD Standalone core is ~600 LC larger
  than HD. v0.3.1 packed to 7830/7680 LC there (HD Dual 7534) and crashed
  router1 near the limit.
- v0.3.2 replaces the twelve per-pixel 8-bit squarers (6 levels x 2 axes, each
  a 4-bit-square table + h*l product + add over S11/S12, ~600 LUT + 400 FF) with
  twelve 256 x 16 square ROMs (`C_SQ8`, 12 of the 32 EBRs, all of them idle
  before). Each ROM is addressed by the registered `s10_qa`/`s10_qb`; its output
  register is the S11 stage, and S12 re-registers into fabric before the S13 add,
  so the latency is unchanged.
- Proven bit-exact against v0.3.1: GHDL side-by-side, 40 frames (403 x 201
  raster), knobs and switches changing mid-picture, 0 mismatches in 3.24 M clocks.
- Packed LC (stock SDK): SD Standalone 7830 → 7250, HD Dual 7534 → 7020.
- **Build seed (stock LZX flow): `[firmware] seed = 2`.** Seed 1 hung
  nextpnr's router1 on SD Dual (a rip-up livelock that never ends; LZX's
  build script has no timeout). Seed 2 builds all 8 configs; own HD timing
  (core without the Sync Out generator) 97.7/94.4/96.4 MHz Analog/HDMI/Dual.

## Resolution scaling (v0.3.3, 2026-10-17)
- The pixel/line counters, the late hue-gradient column counter and the
  measured width/height (zoom centre) run in virtual 1080-line units, stepped
  from the timing ID (`registers_in(8)`): x 1.0/1.5/2.0 per pixel (Q.1),
  y per field line Q.8 (480i 4.44, 720p 1.5, 1080i 2.0). Cells (32..512),
  rings and the hue gradient follow screen height; SD is a 1440-wide 4:3
  window with round rings; 720p matches 1080p. The duplicate h_cnt/v_cnt
  counters were folded into the accumulators. 1080p bit-identical (sim diff 0).
- No bottom-field half-step (field_n is tied high on hardware; inert).
- Also bit-identical: S17 chroma `512 + 3*(tri-128)` is now summed from the
  unsigned tri (`128 + tri + 2*tri`) -- the signed form added the
  sign-extension net to itself (2 SB_CARRY I0 == I1, the router1 livelock
  shape; likely what hung SD Dual seed 1 in the stock build). dupin: 0.
- Build: `SEED=2 NEXTPNR_ROUTER="--router router1" ./build_programs.sh ron orbifold`
  (MAKE_TIMEOUT=1500 under machine load), all 6 on seed 2 first try:
  HD Analog 104.3, SD Analog 98.5, HD HDMI 97.5, SD HDMI 101.1, HD Dual 103.6,
  SD Dual 109.5 MHz; 6772-6792 LC (88%), 12/32 EBR.
