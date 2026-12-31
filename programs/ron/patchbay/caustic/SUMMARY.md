# Caustic: the net of light on the floor of a swimming pool

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **Light over ink** (p_pix, stages 30 and 35): the grout field's free code 3 marks the brightest light (band 5 and 6). No outline and no grout is
  drawn on it, so thin strands stay an unbroken line of light. On SD the outlines are one pixel wide and one row high instead of three and two
  (k_v33, k_s33 and the key sum drop their other terms while s_sd is on).
- **Chequered floor** (p_pe, stages 16 to 18; p_pix, stage 30): bit 16 of the bent tile column and row, xor-ed, darkens every second tile of the
  Tiles floor by one level (two on Blue's darkest navy, or it would not show; none where the camera reaches the sunlight colours). f_gl code 3
  carries it, so no new delay line. Mosaic has no chequer.
- **Sunlight** (caustic.py NET, ladder10): the two brightest steps of Blue are (1.00, 0.90, 0.55) and (1.00, 0.95, 0.75) in the net, the Mosaic
  strands and the camera's ladder. Their drawn luma is a little under the old pale cyan and white. Gold is unchanged.
- **Wind turns the short way round** (caustic.py main, HGX): a1 is now a Q32 angle and the gap is taken modulo one turn. 1000 to 20 goes through 0.
- **Top edge** (p_src, s_fln / s_fl): the first active line takes each camera cell as it is; the store no longer carries the last field's bottom
  line into the top rows. carry.py: 16 rows before, 0 now.
- **Outer columns** (p_out): the first and last pixel are their own neighbours in the luma [1 2 1].
- **Same speed in every format** (1080p30 is the reference): the engine scales its field steps (both LFOs, the wave drift) through SCL, by 4 / 5 /
  8 / 10 eighths at 60 / 50 / 30 / 24-25 fields a second; the Osc drift counts the same eighths (s_ot, 14 bits). 1080p30 keeps its steps.
- Microprogram 763 of 768 words. Size 6,371 cells, 25 RAM (HD Analog). Fmax HD Analog 85.5 MHz (seed 1), 84.0 (seed 2). Latency check PASS, 48.

Everything further down is of the versions before.

v0.1.1 built 2026-12-06, not flashed (v0.1.0 plus the left-edge fix, see Engine). Patchbay set, from concept
round 4 (Ron approved it from the concept renders; .ideas_work/out/d_caustic_*.png are the target,
d_caustic_net.png the default). Presets are hand-written.

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 85.54, SD Analog 83.74, HD HDMI 91.06, SD HDMI 92.67, HD Dual 85.06, SD Dual 85.59, HD Standalone 85.75, SD Standalone 83.86; HD HDMI HSYNC -2.23 ns.

## The patch

    sequencer (per-field microcode) -> knob glides, wind-sway and gust LFOs, the wind's cos / sin, Period, Chop,
                      Depth, Speed (each wave at its deep-water rate), tiles, the floor bend, the camera gain
    table builder (vblank) -> 8 sine tables cA_i sin (cA_i = D w_i / sum w): 4 slope, 4 curvature (a quarter on)
    four ramp VCOs (phase DDAs, in virtual 1080-line px) -> slope buses (the tables)
         -> G = sum of the slopes in the frame of wave 1 (constant shift-adds) -> each VCO's phase pushed by
            -(u_j / r_j) . G: where the light lands; twice (one pass unit, alternate clocks; odd pixels halfway)
    curvature buses at the landing phases -> squeeze det = (S - R)(S + R) (S = g - sum b / 2, R = |sum b_i
         (cos 2d_i, sin 2d_i)| / 2) -> log2 |S - R| + log2 |S + R| -> offset (follows Depth) minus that = v
    v -> seven colourizer steps (the bare net); camera level 1-4 -> four steps + 2 x level (the ladder)
    floor: tile ramp pair + the pass-2 slope x a rotated coefficient pair (0.3 tile a turn) -> fold ->
         comparators: grout core within 1 px of a joint, soft edge to 1.5 px, lifted where the light is bright
    camera luma - 16 -> 8-px cells x K6 -> vertical slew (1/4 a line) -> two horizontal slews (1/8 a px)
         -> 5 levels (kikuchi's filter-then-quantise) -> a ring read through a +-15 px tap that follows the slope
    index -> edge keyer, one row late through an index line RAM (a dark line on every step, never a single row
         of light between two lines) -> max with the grout -> colour RAM (water | darkening | index)
         -> output conditioning (chroma 9-tap, luma [1 2 1], luma 13/16, blanking gate)

## What it draws

A pool floor in navy blues under a net of light: bright white-and-cyan strands join at three- and four-way knots
around dark pools, every colour step keyed with a dark line, and thin grout lines of a tile grid bent by the water
underneath. The strands are worked out from the water (the light refracted twice through four crossing waves), so
they join, split and fold the way real caustics do. The four waves drift at their own rates (short waves outrun
long ones) and the wind sways and gusts, so the net slides, the knots travel and the tiles swim; it never repeats.

## Controls

| Control | Module | What it does |
|---|---|---|
| K1 Wind | sequencer (wave increments, floor bend) | turns the whole wave set all the way round, the short way: the cells lean and stretch with it. Default 20 deg |
| K2 Chop | sequencer (wave weight w4) | the shortest wave's weight 0.15 .. 1.45: glassy swell to a choppy surface of small bright cells. Default 40 % |
| K3 Period | sequencer (all four increments) | all wavelengths x 2.6 .. x 0.38 (exponential): big lazy cells to small busy ones. Default 50 % = the concept's |
| K4 Tiles | floor ramp pair | tile size 340 .. 30 virtual px (exponential), every second tile a shade darker; Mosaic tiles a quarter of it. Default 29 % |
| K5 Speed | sequencer (VCO phases) | bipolar, +-24-count deadband (waves stopped; the LFOs keep the net moving), either way, up to ~4 wavelengths a second. Default +21 % (~25 s a wavelength) |
| K6 Camera | camera gain | how far the picture lifts the colourizer (gain on the filtered tone before the cut). 0 % = exactly a black input. Default 100 % |
| S7 Bottom | sequencer (per-line g and offset) | Flat / Sloped: shallow at the top (soft pools) to deep at the bottom (the net, then folds) |
| S8 Waves | sequencer (wave space) | Pool / River (x 0.8 along the flow, x 2.0 across: long braided cells) |
| S9 Water | colour RAM | Blue (navy, cyan, warm sunlight) / Gold (maroon, red, amber, cream) |
| S10 Floor | floor + colourizer | Tiles / Mosaic (small straight tiles in three colours the camera picks, the two brightest steps as strands over them) |
| S11 Source | camera input | Video / Osc (the shell's drifting triangle lattice through the same camera chain: big terraced diamonds under the net) |
| P12 Depth | sequencer (D, the table amplitudes) | D = 0.9 (soft pools) .. 3.2 at 45 % (the default net) .. 8.0 at 100 % (rosettes and filigree); SD capped at 5.5 |

All knobs glide 1/8 of the gap a field (rest within 1.5 counts); the first field after loading takes them whole.
Presets: Init, Soft Pools (P12 0), Filigree (P12 100), Sunset (Gold), Mosaic, River (Wind 330 deg, River, Gold),
Chop (Chop 100 %, Period 73 %).

## Video

The camera's luma (8-bit, minus 16) is averaged over 8-px cells, slewed down the screen per cell and across by two
one-pole filters, scaled by K6 and cut into five levels (kikuchi's filter-then-quantise). Level 0 leaves the bare
net; levels 1-4 move the pixel onto the camera ladder (four net steps + 2 x level), so the subject sits in its own
stretch of the water's colours as flat tone shapes, outlined by the keyer, with the net playing over it. The tone
is read through a +-15 px tap that follows the water's slope, so the subject wobbles on the pool floor. Mosaic
holds one tone a tile (three tile colours). At low K6 most of a picture sits at level 1, the bottom of the ladder,
so the strands dim there (the concept does the same over the bear's dark fur); the subject reads from ~50 %.
camera.png: selfie.jpg and bear.png at K6 25 / 50 / 100 %, the bear in Mosaic and in Gold, Osc in Mosaic and Gold.

## Engine

- Per field: Hardline flute's microcoded engine (37-bit accumulator, 256 x 32 register file, serial 18 x 18
  multiplier, 747-word microprogram in a 1024 x 16 ROM with its tables), started at every vblank zone after the
  table builder (2,048 clocks, 2 a word, one 12 x 6 multiplier, from the field before's amplitudes); field part
  about 5,500 clocks, then one short pass a line (next line's phases, tile row, Sloped g and offset).
- Per pixel (latency 48 in every mode, generated parity-locked avid): four phase DDAs; one shared pass unit
  (pass 1 and pass 2 of the even pixels on alternate clocks, the odd pixels' landing phase halfway); eight
  table reads a clock; the squeeze, two log2s (leading one + mantissa table), band compare; floor ramps with two
  time-shared 7 x 8 bend multipliers; camera ring tap; Mosaic tile store; keyer one row late (2048 x 10 line
  RAM: index, three row steps, grout level); 256 x 30 colour RAM; output conditioning.
- Output timing (v0.1.1): the syncs leave 48 clocks after the input (processing_delay_clks 48), level with the
  conditioning filters' centre, and the output avid and the gate 4 clocks later than in v0.1.0 (av(44) / av(43)).
  The window now opens on the picture's first column. v0.1.0 (latency 40) showed a black strip about 7 px wide at
  the left: 4 columns with the gate shut and 4 of filter ramp from black. The hsync -> avid start moves by 4, an
  even count, so the U/V pairing parity of the generated avid is unchanged.
- Geometry in virtual 1080-line px from the timing ID: 720p and 1080 show the same frame; SD 4:3 shows the
  centre; interlaced timings step two virtual lines a field line.
- Integer model: .patchbay_work/rb_caustic/imodel.py (runs the same microprogram through caustic.Engine).
  RTL v0.1.1 vs model, black input: 720p (dec 1, field 3) 0 of 910,080 px differ (all but 8 columns at each end;
  in those, rows 0-1 at the line start and the picture's last column differ by up to 32 RGB over the filters'
  span: the model's edge handling); NTSC field 0 of 156,288 px; 1080p (1080p29.97 dec 1, field 3) 0 of 2,056,320.
  No column of either frame is black. v0.1.0: 1080i dec 2 field 0 px.
  Camera chain (v0.1.0, 720p, field 3): Osc 2.4 % of px differ, all short runs along the camera's level edges;
  selfie.jpg 2.7 % differ by more than 24 RGB once the model's camera input is moved 2 px left to match the RTL's
  video tap (27 % differ by any code before that, mostly small chroma steps the 9-tap filter spreads along edges).

## Status

- v0.1.1: stock LZX flow, nextpnr router1, seed 1 on all eight configs (no [firmware] seed; each config finished
  in 61-110 s, inside one nextpnr attempt). Post-route Fmax / LC / EBR:
  HD Analog 84.25 MHz 6321 / 25, SD Analog 87.97 / 6469 / 26, HD HDMI 91.32 / 6307 / 25, SD HDMI 84.02 / 6339 / 28,
  HD Dual 90.93 / 6420 / 26, SD Dual 94.03 / 6532 / 29, HD Standalone 94.04 / 6363 / 25, SD Standalone 86.78 /
  6521 / 28. (v0.1.0 at latency 40: HD Analog 92.28 MHz 6300 / 25; the moved syncs add 24 FFs and 4 avid taps.)
- Rebuild: `./build_set.sh patchbay caustic` (or .kinetic_work/tools/build_queue.sh patchbay caustic) ->
  out/rev_b/ron/patchbay/caustic.vmprog. scan.py 0 sites; dupin 0 CARRY I0==I1; emulate_transparency 0.
- HD HDMI pin skew of the shipped placement (seed 1, byte-identical re-route): HSYNC +0.90 ns, data -2.36..-0.88 ns,
  91.3 MHz; just under the usual +1.0 window but positive with a good data margin, so not swept.
- Not flashed. Untested on hardware: everything; the camera ladder's look on live video; the line-RAM keyer.

## Cut / deviations

- Refraction at half rate (the spec's first cut): one pass unit does both passes of the even pixels; the odd
  pixels' landing phase is interpolated (only band boundaries move, 0.7 % of pixels a step).
- Squeeze computed from the same 11-bit sine tables as the refraction (no separate curvature scaling).
- Camera ladder = the prototype's (four net steps under the camera), not the spec's 13-entry ladder.
- Osc at the camera's own gain (not 2-4x): the lattice already reaches the top levels.
- Mosaic is straight (no tile bend) under the swimming strands; on a black input it is the dark tile everywhere.
- Thin-line fixes (not in the concept): keyer drawn one row late with gap closing and darkest outline blocks
  around one-row bands; grout core 2 px (1 px in the plan), one level on bright floor. Residual: at Tiles 100 %
  a single row of light can sit between a grout line and an outline (one 28-px run in 5 checks at 1080p).
- SD: Depth capped at 5.5 (filigree finer than a pixel would sparkle); grout and keyed lines are pixel-scale, so
  relatively heavier at SD; the NTSC sim's 8-line vblank is shorter than the engine (picture 2 rows late in the
  sim only; the real SD vblank is ~19,000 clocks, the engine needs ~8,600).
