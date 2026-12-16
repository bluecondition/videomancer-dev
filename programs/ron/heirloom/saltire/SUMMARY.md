# Saltire — a neon X: jagged magenta bands with white-fringed teeth, flaming at the crossing, over wavy green stripes

**v0.2.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron, 2026-12-15: no per-program review;
the calls below follow the BRIEF's bulk-run rules). Built 2026-12-16.
| Was (v0.1.3) | Now (v0.2.0) |
|---|---|
| S10 Guns RGB / BRG (default RGB) | **K5 Palette**, 10 steps: **Photo (= RGB, default)** / BRG / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| K5 Spread (knob: vertical scale of the X, gain 0.45 .. 2.2; HW default 570) | **S10 Spread Photo / Thin** (default Photo). Photo = the old knob at Ron's 570, gain 234 / 256 = 0.91. That is exactly what the hardware ran (its glide settles at 568, which gives the same gain), so **the default picture is unchanged**. Thin = the old knob at 206, the Wide Open preset's value: gain 1.61, the X 1.76x thinner and hugging the centre line, with everything still in frame. The flip is instant (K5 left the shared glide) |
| K6 Blobs (blob depth m 0.36 .. 2.8, **and** how far the camera / Osc punches holes and bends the band; default 1023) | **K6 Camera**, default 1023: the camera / Osc gain only, (k6 + 16) >> 5 / 32 on whatever feeds the line buffer (camera luma in Video, the drifting lattice in Osc), so it scales the blob holes and the band bend together; below 16 there is no camera / Osc term at all. **The blob depth is frozen at the hardware's K6-1023 value** (below) |
| S11 Source default Video | **S11 default Osc** |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the Osc lattice no longer lurches every 256 fields (same drift speed; `s_ot` has no other use) |

K1, K2, K3, K4 Speed (already Speed; no Ron note makes it hand-played), S7 Fold, S8 Teeth, S9 Twin and P12 are
unchanged. No Invert was added.

- **Displaced control (K5 Spread).** `pairs.txt` has no saltire line, so it became a two-way switch on the freed S10.
  It was not folded: nothing else scales the X vertically, and it is not a colour turn. The second setting is Thin,
  not the opened X at the old knob's other end (arms out of the frame). Thin keeps the whole X, the flames and both
  arms live and in frame, and it is the existing Wide Open preset's exact value. Both gains are constants worked
  out from v0.1.3's own arithmetic (`294 - (k5 x 147 >> 8)` through the exp2 ROM), so sequencer slots 6 and 7 are
  now free.
- **K6 (my call; look at it on hardware).** In v0.1.3, K6 set the blob depth m (thresholds T / m). It also set how
  far the camera / Osc punched and bent: the etch shift `c_ke`, and K6 <= 8 switched blobs and camera off. Under
  rule 4, K6 is now the camera gain only.
  - The exception (keep both jobs) does not apply. In Osc, the new default, the lattice feeds the same buffer, so
    K6 visibly swells and shrinks the Osc blob holes and bulges.
  - **The blob depth is frozen at what the hardware ran at the old default 1023:** e6 = 383, m = 2.82 (the
    heaviest), thresholds 78 / 82 / 87 / 92, etch shift 0. There is no `N - signed` in this path: the K6 arithmetic
    is `signed - 384` and a unary minus.
  - At K6 1023 the gain is exactly 1, so the default picture is v0.1.3's bit for bit.
  - Lost: K6 can no longer thin out or remove the photo's own lattice blobs. K6 0 used to give a field with no blobs
    and no camera; now it gives no camera, with the blobs at full depth as in the still.
  - The gain is applied on the line buffer's write side over two clocks (x c(2..0) and x c(5..3), then >> 5). The
    write follows the source 2 clocks later with its own delayed avid, so every sample lands at the same address as
    before. The beam reads it 2-3 clocks after the write (was 4-5), so the buffer stays collision-free
    (`no_rw_check`).
- **Palette steps 2..9 are keyed on saltire's own palette index** (rule 3). This saves the yolk block's 4 clocks and
  about 120 FF.
  - Stage 32 forms a 6-bit key beside the palette ROM address.
    - The X's indices 128..159 (black, yellow, red, the magenta and blue hole quarters, the neon fringe) get the exact
      warm side and tone band that yolk's stage would compute from the Photo colour (`f_sl_key`, emitted by
      `saltire.py` from the palette).
    - The stripe ground (0..127) gets band = level / 2 - level / 8 (within one band of the luma rule), on the cool
      side.
  - Stage 33 reads the same 512 x 16 `C_KPAL`, stage 34 copies it, and stage 35 (the compose) takes it on a shared
    step. It is black off the generated avid, as before. The snippet is pasted unchanged into `saltire.py` with
    `post13 = True` (the shell's 13/16 comes after), and the table is identical to yolk's.
  - BRG is the old Guns bank (`s_pal`).
  - As with the luma rule, the blue field and the black land near each ramp's ground on most steps.
- **K5 decode** as in yolk: `s_k5p` = K5 x 10, step = bits 13..10, an eighth-step hysteresis with both ends
  excepted. The BRG and shared-step flags follow the NEW step in the field it latches. The default is index 0
  (Photo), so no load-time index rule is needed.
- **Presets** (K5 set explicitly on all eight):
  - Quad Neon and Narrow Gate (old S10 BRG) -> **K5 154** (BRG); the rest K5 0.
  - Old K5 -> S10 by the nearer spread exponent: Wide Open (206) -> **Thin** (exact). Narrow Gate (885, gain 0.56:
    the X opened 1.6x, arms out of the frame) -> **Photo**, so its opened X is gone (logged for redial). The other
    six didn't set K5 and get Photo (exact).
  - Wide Open keeps K6 800. That is now gain 25/32 at full blob depth (before: depth m 1.80 and the etch at half),
    so it shows more lattice holes and about 1.5x the bend (logged).
  - No preset sets S11, so all eight now load on Osc (none is a Video / Osc twin or camera-named).
- **router1 duplicate-input shapes.** dupin found 2 LUTs of the kelp shape, both pre-existing:
  `p12_tm = toff/2 + toff/8` and `p13_vo = tn/8 + tn/32` on sign-extended operands (`p11_toff`'s bits 10..7 are one
  net). Both are rewritten bit-exactly as sign copies over the carry-out of the narrower sum. The exhaustive check
  `.heirloom_work/uniformity/rollout/saltire_work/selfadd_check.py` gives 0 mismatches over p11_toff's whole
  reachable range -128..127 and every 14-bit p12_tn. dupin on the new netlist finds none.
- **Latency 40 -> 40** in every mode (`processing_delay_clks` 40, unchanged): the shared table is read beside the
  palette ROM.
- **Cost** (standalone synthesis vs v0.1.3): LUT 3,494 -> 3,464, DFF 3,272 -> 3,235, CARRY 1,412 -> 1,423, RAM
  24 -> 26; `emulate_transparency` 0 -> 0.
- **Build** (stock flow, router1, 8 configs, all seed 1 on the first attempt, no fallback, no `[firmware] seed`):
  - HD: Analog 81.25 / HDMI 76.83 / Dual 84.13 / Standalone 78.49 MHz.
  - SD: Analog 73.64 / HDMI 77.67 / Dual 75.11 / Standalone 81.71 MHz.
  - 6,725-6,973 / 7,680 LC (88-91 %). RAMs (nextpnr): **HD Analog 26, SD Dual 30** (v0.1.3: synth 24, so about 28
    on SD Dual).
  - HD HDMI has the thinnest margin (3.5 %).
  - HD Dual printed the builder's "HD timing not met" warning. That comes from nextpnr's pre-route estimate line; the
    routed result is the 84.13 MHz PASS.
  - iceunpack OK x8; `program_config.bin` is identical to a fresh converter run.
- **HD HDMI line-risk reading** (builder seed 1, router1, same bitstream as shipped; a record only): Fmax 76.83 MHz | HDMI hs-clk
  -1.50 ns, data -2.23..-0.43 | analog hs-clk +0.77, data -2.12..+0.06.
- Output: `out/rev_b/ron/heirloom/saltire.vmprog` (618,891 bytes). v0.1.3 is archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/saltire_v0.1.3.vmprog`. The v0.1.3 hand-installed HD HDMI route
  (router1 s41, picked for skew on the old core) is gone with this rebuild.

**v0.1.0 (2026-11-04): built, NOT flashed.** Heirloom (video phase), rebuilt from the clip
`WIN_20230620_00_50_54` at 0.5 s (`photos/vid/WIN_20230620_00_50_54_t0p5.png`). The still is mirrored
top to bottom. In each half a magenta band runs from the left edge to a vertex at x ≈ 1530, where the
two halves nearly touch, and then climbs as a yellow arm to the corner: an X. Scallop teeth bite the
bands' inner edges and turn into flames at the crossing. A second yellow, red and magenta arm comes
down from the top edge. Left of it lies a blue field with soft black blobs. Behind everything run wavy
green and teal stripes that scroll down. Presets are hand-written placeholders.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_saltire/`; `notes.md` has every number.
- **Mirror.** Flip-correlation puts the mirror axis at y = 516.5 (per 240-px column, 510..522). The
  program uses v = |y − 517|. The stripe wave and the teeth follow y, not v, so they are not mirrored.
- **Three keys.** R, G and B are separate keys, one per gun:
  - R is the X bands.
  - B is the blue field plus the magenta parts.
  - G is the stripes plus the yellow parts.

  Colour adjacency counts (yel–red 1217, red–mag 1619, mag–blu 1430, blu–red 88, blu–yel 7) show a hue
  staircase yellow < red < magenta < blue, cut by keyed black.
- **Stripes.** A ramp oscillator, hard-synced to the line start and frequency-modulated by a vertical
  sine:
  - Left edges on the centre line are at 44, 265, 509, 762, 1035, 1267, 1522 and 1776. The period is
    252 px and the oscillator starts at 13 px; the first cycle starts late, at 44.
  - The wave displacement grows with x (3 px at x 40, 24 at 760, 36 at 1270, 47 at 1780), which is
    0.027·x. That makes it FM: phase = x(1 − 0.027 sin(2π(y − yw)/224))/252.
  - The vertical period is 222–227 lines (4.8 cycles per frame), with all stripes in phase.
  - Each stripe has a bright left-edge spike that decays over about 12 px, a plateau about 104 px wide
    (duty 0.41), and a combed right end.
  - Stripe by stripe: k0 is solid bright green (10,255,0); k1 is green, spike 232 to 135; k3 and k4 are
    teal with a rising ramp; k5..k7 are dark green, spike 188 to about 50. A line ripple of ±10/55 runs
    every ~15 lines.
- **The X.** One band per half, a skewed V in (x, v).
  - The inner edge, teeth removed, runs (0,266) (300,225) (450,172) (1050,165) (1250,105) (1450,70)
    to the vertex (1530,55), then rises at slope about 0.95 to (1875,380).
  - The outer edge runs (0,370) (700,280) (1050,262) (1450,205) (1530,200), then (1680,340) (1780,465).
- **Teeth.** The folded edge profile gives scallops: pointed black cusps rising into the magenta and
  rounded magenta U's hanging down. They repeat every 84 px, which is P0/3, the stripe oscillator's 3rd
  harmonic. The depth is ±24 px on the left. At the vertex the band ends in a right-pointing arrowhead
  of tongues, with horns above and below.
- **M arm.** A diagonal from the top edge (x 690..1100 at v 500) down into the arrowhead. Its right edge
  is x = 1098 + 0.79(500 − v), and it has teeth. Across its width it reads yellow (right 0.4), red, then
  magenta.
- **Blobs.** A blue field with soft black blobs (the top-left corner, and x 720..900 at v 290..460).
  The same blobs make red patches in the magenta band (150..330 and 620..800). Their edges are soft,
  about 30 px.
- **Drips.** Yellow lumps hang under the inner edge at x 250..400 and 600..700, and a small yellow ">"
  chevron sits in the left wedge at x 420..560.
- **Neon fringe.** At magenta's trailing edges (scanning right into dark), G ramps from 2 to 200 over
  the last ~12 px, giving white (211,189,222).
- **Palette** (k-means, 12 clusters):
  - black (17,15,7) 34 %
  - blue (12,2,253) 13.6 %
  - magenta (247,3,251) 12.4 %
  - yellow (230,230,6) 10.7 %
  - dark green (13,70,9) 10 %
  - green (6,193,33) 5.5 %
  - red (240,9,6) 5.4 %
  - fringe white 2.3 %

## Motion in the clip
- **Wave scroll.** The vertical wave scrolls DOWN. The displacement minimum moves 183.8 → 233.9 → 310
  → 357.5 → 415.5 rows (m0, still, m1, m2, m3; +50, +76, +48, +58 per 0.5 s). The 8-frame strip agrees
  (+52..+68 per 0.5 s). That is about 112 lines/s, one wave cycle per ~2 s.
- **Teeth and flames.** They show no steady horizontal drift (+4, −30, −60, +16, +38 … px per 0.5 s).
  They ride the wave: they are the FM'd oscillator's harmonic, so they swing ±16..48 px as it scrolls.
- **Everything else.** The band, the X, the M arm and the blobs are static over the 2.5 s (top-left
  mean frame difference 7).
- **Other looks.** The clip shows no other look of this patch, so it gives no knob ranges.
- **The program.** At the default Speed the wave phase steps 547/65536 per field: 1.87 lines per field,
  which is 112 lines/s at 60 Hz. The stripes, teeth, flames and tongues all ride it.
  - In the integer model the wave-minimum row goes 18 → 75 → 127 at 0 / 0.5 / 1.0 s; the clip's goes
    8 → 84 → 131.5.
  - In GHDL, an RTL frame captured 6 fields later shows the wave moved +11.5 lines (+11.2 expected), and
    it is bit-exact with the model at that field.

## What it does
1. **Stripes.** A Q20 phase accumulator steps by (1 − b sin)·kf/252 per virtual px. The sine is read
   once per line. The stripe index and phase address a 16 × 32 profile ROM (green or teal level). A
   per-line LFSR adds the level ripple and the combed ends.
2. **Teeth.** A second accumulator carries 3 × the stripe phase (Blade: 1×). Near the vertex its phase
   is fanned by near(x)·|v − 160|, so the flames lean outward. It addresses a scallop ROM (Blade: a saw
   ROM). The offset is amp(x)·tooth, where amp = A0 + dA·near(x) and both scale with P12 Flames.
3. **Band.** An x-ROM (512 × 4 px) holds the inner and outer edges as max(L band, R arm), the flame zone
   and the drip lumps. A pixel is in the wedge if v′ < inner + teeth, and in the band if it lies between
   that and the outer edge (+ flames near the vertex).
   - Per line, an arrowhead tip x is computed (1560 − 1.4|v′ − 160| + a tongue scallop + the wave's
     displacement). The magenta L part ends there.
   - The yellow R part starts at a split that wiggles with the wave.
4. **M arm.** A per-line diagonal, toothed by the same offset, gives yellow, red and magenta by distance.
5. **Blobs.** cos(x) + cos(v′) + 0.9 cos(x + 1.2 v′) + the top-left corner ramp + camera luma is compared
   with four thresholds (T/m). The result is quarter-step holes: blue → black in the field and magenta →
   red in the band.
6. **Colour.** Each pixel gets an 8-bit palette index. A 12-px look-ahead turns magenta into the neon
   white fringe before a dark pixel. The palette ROM has two gun banks. Then come the shell's two
   [1 2 2 2 2 2 2 2 1]/16 boxes, luma 13/16 and the gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Stripes | the stripe oscillator's frequency, ×1/3 .. ×3 (exponential, 512 = the still's 252 px); the teeth follow as its 3rd harmonic. 0 = three fat stripes and big teeth, 1023 = fine stripes and a saw-edged X |
| K2 Wave | FM depth of the vertical sine, 0 .. 6.5× (square law, 512 = the still's 0.027): straight stripes and upright teeth at 0, deep zigzag stripes and writhing flames at full |
| K3 Cross | slides the X (band, arms, blobs, drips) ±704 px; 512 = the still. 0 puts the crossing at mid-frame, 1023 pushes it off the right edge (only the magenta jaws remain) |
| K4 Speed | bipolar (±8 deadband, square law): the wave scrolls down (+) or up (−); 680 = the clip's 112 lines/s, full = ~1100 lines/s |
| K5 Spread | vertical scale of the whole X, 0.45 .. 2.2: arms hugging the centre line (a thin X) .. the still (512) .. arms out of the frame with only the vertex and the R arms left |
| K6 Blobs | blob depth m = 0.36 .. 2.8 (exponential, 512 = the still); 0 = no blobs and no camera. Also scales how far the camera / Osc punches holes and bends the band (luma >> 3..0). Sampled per field (no glide) |
| S7 Fold | Mirror (the still) / Quad: v folded twice, two mirrored X's stacked in the frame |
| S8 Teeth | Scallop (the still) / Blade: one big leaning saw per stripe at double depth (the band becomes saw blades) |
| S9 Twin | Off / On: x folded about the centre, two X's facing each other joined by the band |
| S10 Guns | RGB (the still) / BRG: the guns rotated, giving a yellow band with green patches, cyan arms, a red field and blue stripes |
| S11 Source | Video / Osc |
| P12 Flames | teeth and tongue depth: 0 = smooth bands and a blunt arrowhead; 300 = the still; 1023 = 3.4×, a shredded inferno with long tongues streaming right |

## Video
- **Video mode (the default).** Camera luma, taken as (Y >> 2) − 16 from a one-line buffer, enters at
  two points:
  - The blob sum (+15/16 luma). Bright parts of the picture become black holes in the blue field and
    red patches in the band, posterized by the same quarter-step keys as the photo's blobs.
  - The band coordinate (luma >> ke, ke set by K6; full white = 55 px at the default). The jaws and the
    X bend around bright shapes.

  The X, the stripes and the arms stay where they are, so the composition reads at the default.
  A black input is exactly the still.
- **Osc mode.** The shell's drifting 640 × 540 triangle lattice feeds the same two points. The blobs
  swell and drift, and the band edges bulge gently. K6 scales it.

## Engine
- **Per-field sequencer (vblank zone).**
  - One serial 18 × 16 shift-add multiplier runs 23 slots:
    - the stripe gain C and its exp2;
    - the FM depth (k2²);
    - the spread gain;
    - the speed step (s²);
    - the flame amplitudes;
    - the blob 1/m and its four thresholds;
    - the Cross shift;
    - the wave step per line;
    - the blob x start;
    - the Osc y step.
  - Operands are pre-muxed in two registered halves.
  - Exponents index a 256 × 16 exp2 ROM; the shifts are folded into constant operands.
  - A shared glide covers K1, K2, K3, K5 and P12. K6 is sampled per field.
- **Per-line engine.**
  - A run is kicked at each line start (or twice in the zone) and computes the NEXT line. It has four
    prep clocks, then 17 micro-ops dest = base ± (src·K >> sh) on one serial 36 × 17 multiplier, at
    21 clocks each (≈ 362 clocks, inside SD's 858). The ops produce:
    - the shear base;
    - |bs| and the stripe increment;
    - the teeth increment and the start phases;
    - the arrowhead tip (with the wave's displacement and the tongue);
    - the arm diagonal;
    - the drip chevron;
    - the blob diagonal phase;
    - the corner;
    - the split;
    - vp and the next hblank's cos(v) and tongue addresses.
  - sin θ, the tongue's tooth and cos(v′) are read in the hblank before, when the ROM ports are free.
- **Beam.** Virtual x (Q4), the stripe phase and the teeth phase (Q20), and the blob x phase as a DDA.
- **Pixel path.** 16 stages to the palette index. Only narrow differences and flags are carried:
  vv − edges saturated to ±511, the arm x saturated to 10 bits, and 1-bit tests.
  - The x-ROM (4 EBR), the stripe ROM (1), the tooth ROM (1) and two cosine ROMs (2) are each read
    with a fabric copy.
  - The index rides a 256 × 16 block-RAM ring for the 12-px fringe look-ahead. The sync and avid delay
    lines' middle taps ride the same ring.
  - Then come the 512 × 32 palette ROM (4 EBR) and the shell's output boxes, with their 8-back taps in
    six block-RAM rings and the running-sum resync.
- **Contracts.** One latency, C_LAT 40, in every mode. The generated avid. The blanking gate. Luma is
  capped at 940 before the 13/16 scale. Virtual 1080-line coordinates. Colours are in the hardware
  convention (U = Cr, `hwcolor.py`). Every collision-free RAM carries `no_rw_check`: the line buffer
  writes 4 addresses ahead of the beam's read, and yosys reports 0 transparency emulations.
- **Verified (GHDL, 720p60, decimation 1, against `imodel.py`).**
  - The default frame with a black input is 99.8 % bit-exact (excluding the 16-px box start-up at the
    left edge).
  - A frame 6 fields later is 99.8 % bit-exact at its field.
  - The camera frame is 84 % exact: the model reads the camera one line late, the RTL the current line
    4 px back.
  - Osc and camera renders are in `cmp_final.png`.
- **Integer model against the still.** Mean abs RGB 37. The 4×4 region means are within 2.5–22.5.
  Palette shares (still / model): black 34.4 / 34.6 %, blue 13.6 / 13.1 %, magenta 12.4 / 15.6 %,
  yellow 10.7 / 11.0 %, dark green 10.1 / 12.8 %.

## Status
- **v0.1.0 built 2026-11-04 with ROUTER1. NOT flashed.**
- `out/rev_b/ron/heirloom/saltire.vmprog`; iceunpack OK on all six bitstreams.
- Seeds and post-route Fmax (all seed 1):

  | Config | Fmax (MHz) | LC |
  |---|---|---|
  | HD Analog | 78.88 | 7187 |
  | SD Analog | 77.94 | 7179 |
  | HD HDMI | 76.80 | 7189 |
  | SD HDMI | 77.56 | 7183 |
  | HD Dual | **75.27 (thin)** | 7200 |
  | SD Dual | 75.47 | 7183 |

  LC is out of 7,680 (93.5–93.8 %); EBR is 24 / 32.
- **Rebuild.** `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh saltire`
- **Fit history.**
  - The first build came to 8,865 LC (115 %). The line engine's shift-add steps took ~1,000 LUTs, and
    20 stages carried wide values.
  - Moving the line engine onto micro-ops, putting the zone arithmetic on multiplier slots and
    restructuring the pixel path brought it to 7,664 (99 %).
  - Further savings brought it to ~7,190:
    - the R arm folded into the x-ROM;
    - the blob x phase as a DDA;
    - exp2 shifts as constant operands;
    - narrower carried differences;
    - Q20 phases;
    - the fringe and sync delays in a block-RAM ring;
    - the line buffer made collision-free;
    - the soft outer-edge blend dropped.
  - Timing: the v2 netlist's critical path was the zone operand mux (17.7 ns of routing, 49.9 MHz). It
    is now pre-muxed in two registered halves, and the line engine's write-back is split over two clocks.
- **HD Dual is the thin one (75.3 MHz).** If a later edit regresses it, try router1 seeds 2–3, then
  profile.
- **No pin-skew screen.** If HD HDMI shows lines on hardware, re-seed that config.

## Deviations from the photo
- **Blobs.** The blobs are a three-cosine lattice plus a corner ramp. They land the photo's main holes:
  the top-left corner, (240, v 300) and (820, v 360). Their exact outlines are rounder and more regular
  than the photo's organic shapes. The photo's extra red streak beside the M arm and the small blue
  island at (1100..1250, 150..330) are not drawn.
- **Neon fringe.** The fringe is narrower and less frequent than the photo's: 0.4 % of pixels against
  2.3 %. It fires only on pure-magenta trailing edges, not on blob-blended magenta, red or yellow. The
  red trailing smear and the yellow's B pulse are not drawn.
- **Flame zone.** The flames are a stylised version of the photo's: scallop tongues fanned by a
  per-line pivot (|v − 160|, not the band's true centre), plus a per-line arrowhead of horizontal
  tongues. The photo's crescent horns are more varied.
- **Drips.** The drips are a fixed chevron band cut by the teeth phase, plus two lumps. The photo's
  yellow pieces are more irregular.
- **Soft edges.** The band's soft magenta → blue outer edge (one quarter-step blend) was cut for
  budget. The outer edge is hard, then softened only by the output boxes.
- **R arm.** The R arm's edges come from the 4-px x-ROM, so the steep yellow arm has 4-px stair steps
  that the output blur softens.
- **Brightness.** The brightest yellow comes out at the shell's luma cap (13/16, about 777).
- **Twin and blobs.** Under Twin the blobs are not folded (their x phase is a DDA on the unfolded x).
- **Resolutions.**
  - 720p is the same picture as 1080p.
  - SD (4:3) spans the same 1920 virtual px across the narrower frame, so the X is squeezed to 3/4
    horizontally (steeper arms, narrower stripes). The vertical structure is identical. Ron should
    expect this at SD.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 now loads at 100 % (initial_value 1023), and the camera effect at the top of the knob is 25 % stronger.

Mixed: K6 sets the blob depth m (part of the drawing) and also how far the camera / Osc bends the band (luma >> ke, a shift step) and punches blob holes (15/16 luma in the blob sum).

Only the camera part changed: the camera luma is scaled x1.25 once (stage 5, luma + luma >> 2), feeding both the band etch ((1.25 luma) >> ke, 9 bits) and the blob term (1.25 x 15/16 luma; the 15/16 moved from stage 10 to stage 6). Every K6 position is x1.25; m and the thresholds are unchanged. The blobs-off threshold sentinel is 2047 (was 1023), so K6 <= 8 still punches no holes (blob + luma now peaks near 1050). Note: K6 = 100 % is also the heaviest blob depth, so with a bright source most of the frame is black holes, old and new alike.

Old against new at K6 = 100 % (bear, 720p / 4): `.heirloom_work/rb_saltire/k6b/k6b_cmp.png`.

Build: router1, seeds other than 1: HD Analog seed 2, worst HD Fmax 80.12 MHz, 7203 LC (max of 6). Fmax per config: HD Analog 85.69, SD Analog 76.97, HD HDMI 81.31, SD HDMI 74.06, HD Dual 80.12, SD Dual 77.76 MHz.

## v0.1.2: HW-captured defaults (2026-11-20)

Ron dialled the look in on hardware (v0.1.1), captured with `./capture_preset.sh --defaults`:
K1 Stripes 1023, K2 Wave 415, K3 Cross 487, K4 Speed 709, K5 Spread 456, S7 Fold On, P12 Flames 592 (K6 Blobs,
S8-S11 unchanged). K1 is continuous (glided, through the per-field multiplier), so 1023 loads as dialled. The vmprog
was repacked from the v0.1.1 bitstreams (only the settings block differs, 225 bytes), so timing and seeds are as in
v0.1.1 (HD Analog seed 2). Presets are unchanged.

## v0.1.3: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`294 - x` becomes `x - 294`); the simulator
is correct, so every sim showed the intended picture while the hardware differed.
- **Sites fixed** (same widths, now `to_signed(N, w) - x`):
  - line 677, the K5 Spread exponent `e5 = 294 - (k5 * 147 >> 8)` (spread gain gq);
  - line 702, S9 Twin: the fold `c_ftw = 30720 - shift`.
- **On hardware, before -> after.**
  - K5 ran mirrored about 512 (0 = arms out of the frame, 1023 = a thin X). Now clockwise opens the X (gq 2.2 ..
    0.45), as designed.
  - Twin: on hardware the left half read geometry 1920-2880 px left of the frame (far-out band and arms, no second
    vertex) with a hard seam at the centre. Now the left half mirrors the right, so two X's face each other joined
    by the band. The default (Twin Off) is unaffected; the Twin Blades preset (S9 on) changes.
- **Remaps (keep Ron's captured look exactly).** With P(k) = k * 147 >> 8 the hardware ran e5 = P(k) - 294, so the
  new value k' must satisfy 294 - P(k') = P(k) - 294; 1024 - k is one exponent step off here, so each value was
  solved exactly (the lower of the two exact solutions): default K5 Spread 456 -> 570 (e5 = -33 both; 568 would give
  -32); presets Wide Open K5 820 -> 206 (e5 = +176), Narrow Gate K5 140 -> 885 (e5 = -214).
- **Left as-is:** no other audited sites in this program.
- **Build:** router1. **Seeds other than 1: HD HDMI seed 3, HD Dual seed 2, SD Dual seed 2.** HD Analog 75.98,
  HD HDMI 77.77 (s3), HD Dual 74.68 (s2, thin), SD Analog 82.62, SD HDMI 80.30, SD Dual 77.17 (s2) MHz;
  7,178-7,197 / 7,680 LC (93.7 %), 24 / 32 EBR. iceunpack OK x6.
- **Skew:** the builder's HD HDMI router1 s3 sat at **+0.00** / <= -0.98 (the danger zone). This netlist is hard to
  place: router2 never closed timing on HD HDMI (37 routes, best 73.05 MHz) and router1 puts HSYNC around -0.5 ns.
  Screen hd_hdmi r1 s1-160 + r2 s1-40 (182 routed, 103 timing-clean) found one placement in the window: installed
  **HD HDMI router1 s41 (+1.31 / <= -0.65, 76.19 MHz)**. HD Analog r1 s1 (+1.13 / <= -1.02) and HD Dual r1 s2
  (-1.24 / <= -1.03) kept. Spare HD HDMI router1 s81 (+0.76 / <= -1.23, 76.85 MHz; below the window but out of the
  |hs| < 0.7 zone, with a wide data margin): `.heirloom_work/rb_saltire/skew/saltire_v013_spare_hd_hdmi_router1_s81.vmprog`.
  v0.1.3 not flashed yet.
