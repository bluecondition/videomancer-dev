# Gothic — nested gothic arches of blue leaves and wavy red lines over rolling green stripes

**v0.2.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron 2026-12-15, no per-program review):
the set's standard plus the draft's moves, decided by the BRIEF's bulk rules. Built 2026-12-16 (EBR-tight tier).
Ron's HW-dialled defaults (v0.1.4, with the v0.1.5 K5 remap) still load the same picture.
| Was (v0.1.5) | Now (v0.2.0) |
|---|---|
| S7 Stripes Green / Cyan (default Cyan, Ron's) | **K5 Palette**, 10 steps: **Photo** (= Cyan stripes, default) / **Green** (the still's green stripes) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| K5 Waves (glided knob, default 2: red line spacing 13 px at 0, 36 px at 512, 100 px at 1023) | **S7 Waves Fine / Broad**: Fine = the knob's 2 (13 px fine lines, Ron's look; default), Broad = the knob's 1023 (100 px broad looping swirls). Instant: read once per field, no glide |
| K6 Etch | **K6 Camera** (renamed only; default already 1023; its one job is the camera / Osc bend) |
| S11 Source, default Video | **S11 default Osc** |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the lattice no longer lurches every 256 fields; same drift speed (`s_ot` has no other use) |

K1 Arches, K2 Curve, K3 Ribbons, K4 Speed (already Speed), S8 Swap, S9 Tear, S10 Flip and P12 Vault are unchanged.
No Mirror or Invert was added (no free slot). The glide set lost its K5 channel and now has five (K1, K2, K3, K6,
P12), with the same 1/8 ease. Line 770 (`35 - signed(...)`, the ground stripes) is still reversed on purpose, and
no new `N - signed` form was added.

- **Displaced control.** There is no `pairs.txt` line, so K5 Waves became a two-way switch on S7 (freed by
  Stripes).
  - Fine = the TOML default 2: z = 384 - floor(3 k / 4) = 383, the value Ron's captured 1023 ran at on the
    reversed v0.1.4 hardware.
  - Broad = the knob's top end, 1023: z = -383, 100 px broad looping swirls. It is the knob's designed other
    extreme and the biggest look-flip. The still's 36 px (512) would be a milder copy of the same straight-ish
    lines.
  - Nothing is frozen or cut.
- **Palette steps 2..9 are keyed on the colouriser's zone and level (rule 3), not the yolk block.**
  - Why:
    - No stage is added, so latency stays 20. The yolk block costs 4 clocks and ~150 LC on a 94 %-LC design.
    - Under the yolk tone recolour, the blue leaves (tone band ~6), dark-green flanks (~7) and red waves (~9)
      would all fall in the bottom third of each ramp. The ribbon bodies would come out as dim tints of the
      darkest colour.
  - `C_KPAL` comes from the shared snippet, pasted unchanged into `gothic.py` (post13 = True). The generated table
    is identical to yolk's. It is read in parallel with `C_GT_PAL`: address at stage 13, block-RAM read at 14,
    fabric copy at 15, chosen in the compose at 16.
  - Address = slot (step mod 8) & warm & band.
    - Warm = the red waves: the only Photo zone with U >= 512. It follows Swap and Tear, because it keys on the
      final red / blue choice.
    - Band: red waves and blue leaves level / 4 (darkest colour to A / B); dark-green flanks level / 8; the
      stripes and the cyan edge line level / 2 (darkest to lightest).
  - The black ground (level 0) takes the darkest colour, so all four colours of every palette show. Palettes
    whose A and B are close (Ember, Gold) show red and blue in near-identical colours.
  - The off-avid black and the box snap-back are unchanged (palette black).
  - The shared steps draw over the Photo picture (cyan stripes). Step 1 only turns the cyan core off; the
    Green / Cyan stripe logic is unchanged and only its control moved.
- **K5 decode** works as in yolk: `s_k5p` = K5 x 10, and a new step is taken an eighth of a step inside it, with
  both ends excepted.
  - The step flags (cyan, shared-on) follow the new step in the same field.
  - The default is index 0 (Photo), so there is no load-time special case.
- **Presets.** K5 is now set explicitly on all eight.
  - None set S7 = Green, so all get K5 = 0. Sway's S7 = 1 (Cyan) became K5 = 0; its S7 key went, so it opens on
    Waves Fine as before.
  - No preset set K5 Waves, so no look was lost (nothing for `presets_to_redial.txt`).
  - Lattice keeps K6 600 and S11 = 1 (Osc).
  - The other seven now load on Osc. Photo follows the default (rule 3): it is not identical to Lattice, which
    has K6 600.
- **Latency** 20 -> 20 (`processing_delay_clks` 20, unchanged).
- **Router1 self-add check** (rule 6): dupin on the new netlist finds 0 duplicate-input cells.
- **Cost** (standalone synthesis, v0.1.5 HEAD -> v0.2.0):
  - LUT 4,302 -> 4,318 (+16); DFF 2,787 -> 2,807 (+20); CARRY 1,880 -> 1,872 (-8).
  - RAM 23 -> 25 (`C_KPAL`). `emulate_transparency` stays 0.
- **Build** (stock flow, router1, 8 configs, `./build_heirloom.sh gothic`):
  - Fmax, HD: Analog 87.97 / HDMI 89.57 / Dual 83.78 / Standalone 83.64 MHz.
  - Fmax, SD: Analog 86.62 / HDMI 82.39 / Dual 77.81 / Standalone 86.42 MHz.
  - Every config routed in 69-79 s, so on the first attempt with no fallback seed.
  - 6,891-7,132 / 7,680 LC (90-93 %; HD 6,891-7,032). The stock core packs well below v0.1.5's 7,205-7,226.
  - RAMs: 25/32 on HD Analog, 29/32 on SD Dual (26 SD Analog / HD Dual, 28 SD HDMI / SD Standalone).
  - iceunpack OK x8; a fresh converter run is identical to the packed `program_config.bin`.
- **Skew seeds gone.** The v0.1.5 vmprog carried hand-installed HD HDMI router1 s13 and HD Analog router1 s12
  bitstreams (see v0.1.5 below). v0.2.0 ships the builder's seeds, per the rollout BRIEF.
- **HD HDMI line-risk reading** (record only): router1 s1 89.57 MHz | HDMI hs-clk +0.02, data -2.73..-1.03 |
  analog hs-clk +1.38, data -1.06..+0.53 | same as shipped.
- Output: `out/rev_b/ron/heirloom/gothic.vmprog`. v0.1.5 is archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/gothic_v0.1.5.vmprog`. Not simulated, not flashed.

**v0.1.1 built 2026-11-10, NOT flashed.** v0.1.0 was built the same day.
v0.1.1: the camera luma is smoothed before it bends the field (8 px box plus a vertical IIR), the default camera bend
is lowered (Etch 120), and the Osc has its own x32 multiplier. This fixes the hairy per-line jaggies on cyan lines and
ribbon edges with a live camera.

Heirloom phase 3 (video clips), from clip WIN_20230817_00_06_49 at 0.5 s (`photos/vid/WIN_20230817_00_06_49_t0p5.png`).
Nested pointed arches of ribbons stand over soft green/black horizontal stripes. The ribbons carry blue leaf-shaped cores
with dark green flanks, patches of wavy red lines on black, and a thick cyan line along the edge of each gap. In the clip
the arches sink, the stripes roll down and the red patches rise. Presets are hand-written placeholders.

## v0.1.1 (2026-11-10): smoothed camera etch
The review of v0.1.0 found that at the default Etch the selfie turned the cyan lines and ribbon edges into hairy per-line
jaggies, which read as tearing on hardware.
- **Smoothing.** The camera luma, or the Osc lattice, is smoothed before it enters the arch field:
  - pair sums at half horizontal resolution;
  - an 8 px running box (the last 4 pairs, restarted every line);
  - a vertical IIR f = (prev + new) / 2 in a second half-resolution line buffer.
- **Line buffers.** The pixel path reads its own copy of the smoothed line 8 px ahead of the write. Both 1024 x 8 RAMs
  are collision-free and carry `no_rw_check`. EBR is unchanged at 23 (two half-resolution buffers replace the old
  full-width one), and the old buffer's transparency emulation is gone.
- **Default camera bend:** Etch 120 = 0.032 cycles per full luma, about 0.21x v0.1.0's 0.15. K6 at max still etches
  strongly (2.3 cycles). The etch gain slice is 2x finer.
- **Osc:** its own x32 shift of the etch product, 0.95 cycles at the default (v0.1.0: 0.9). The flip is unchanged.
- **Checks.**
  - On photos/selfie.jpg the cyan lines and ribbon edges stay clean curves (cmp_final.png, c_cam_cmp.png).
  - The GHDL 720p dec-2 selfie frame equals `imodel.py` on 100.0 % of interior pixels.
  - The black-input frame is unchanged.
- **Cost:** +~130 LC after trims (16-bit wobble line phase, the band test without a register, one smoothing pipe
  stage).

## Reading of the photo
Working files are in `.heirloom_work/rb_gothic/`: notes.md, fit1 / fit2 / fit5 (field fits), fitq2 (key fit), proto.py,
imodel.py, thincheck.py, isheet.py.
- **Arch field.** Every ribbon edge is a contour of F = -PH tri(u) + CX x + warp(x) + g(y).
  - Arch phase u = (x - XP) / PH, with PH 965.7 px and apex XP 1020.75. Horizontal ramp CX 0.2096: falling sides move
    1.6x more than rising ones in the measured row-to-row shift field.
  - g(y) = 3263 sin(2 pi (y + 2150) / 11950) - 3129 (rms 6.4 against the fitted cubic). Sides lean ~0.75 px/line at the
    top and run vertical below y ~840.
  - warp(x) is a screen-locked bend: Fourier terms k = 1..3 of up to +-34 F-px.
- **Colouriser.** It wraps every 333.8 F-px.
  - The gap band f in [0.435, 0.759) is keyed transparent, so the stripes show through. The gap-mask fit on
    bright-stripe rows is 87.9 % accurate (baseline 71.8 %, no warp 84.2 %).
  - Then a ~16 px cyan line, dark green flanks and a blue core (f 0.94-0.12).
- **Red vs blue.** This is not a function of f. It follows the arch phase and y: Q = 0.658 * 2 tri + 0.321 u + 0.905 Y
  - 1.187 Y^2 explains 0.27 of 0.69 nats. Red where frac(Q) is in [0.68, 0.17) or [0.33, 0.47).
- **Red lines.** Near-vertical wavy lines ~35 px apart, wobbling +-25-30 px with a ~117-line period, with loops where
  the wobble is deep. Patch edges carry ~8 px / 18-line teeth.
- **Stripes.** Period 173 lines, green peak at y = 152, level clip(0.596 cos + 0.556); green (0, 240, 4).
- **Palette (k-means, 12 clusters).**
  - black (9, 15, 11) 26 %
  - stripe green (0, 240, 4) 12 %
  - dark green (7, 75, 14) 10 %
  - blue (6, 16, 181) 10 %
  - dark blue (7, 33, 91) 8 %
  - dark reds (44, 17, 6) / (80, 27, 7), red (124, 21, 4) / (182, 21, 10)
  - cyan (57, 198, 191) 2.4 %
- **Class shares (still / RTL at defaults).** Black 36.8 / 39.0, gap green 18.5 / 16.4, dark green 12.5 / 12.9,
  blue 15.6 / 12.2, red 14.0 / 16.6, cyan 2.6 / 2.8 %. Gap agreement 89.2 %; 4x4 luma |diff| 7.3.

## Motion in the clip
- **Stripes** scroll down ~106 lines/s.
- **Arch field offset** -36 F-px/s, no horizontal drift: the apexes sink and the sides close in (the central arch's
  right side at y 600 goes 1159 -> 1064 px over 2 s). One colour cycle takes ~9 s.
- **Red patches** rise ~100 px/s.
- **The same patch's other stills:** straight W chevrons and a V-hold slip at 07_58 t5.0; wavy ribbons and cyan-cored
  stripes at 07_58 t0.5. These are the ends of K2, S9 and S7.
- **What the program does with it.** At the default Speed (700): field flow 36.3 F-px/s, stripe roll ~107 lines/s, key
  rise ~103 lines/s, and the red lines ripple. The GHDL frame at Speed 1023 equals the model after 2 fields.

## What it does
1. **x terms as DDAs.** All of them are per field x 1/P: R = CX x / P, and T = PH tri(u) / P as a folded DDA modulo one
   arch period. The warp table is in Q16 cycles at P0.
2. **Line term.** An interpolated sine (1024 x 16, 10-bit fraction) times Ag, plus GOFF / P, minus flow. In the tear
   bands it gets +0.37 cycle; Flip negates the sine part.
3. **Field and frame word.** F = R - T + warp + line term + Etch * smoothed luma (mod 1). f8 reads the frame word: mode,
   envelope, leaf, dark green, red body, wobble.
4. **Key.** Q = 0.656 * 2 tri + 0.320 u + 0.2405 cos(2 pi (Y - 0.381 + rise) / 2) - 0.068 plus 18-line teeth. Region
   tests give red or blue, and a taper at the key edges points the leaves.
5. **Red lines.** Phase x N / 324 plus wob(f) * sin(2 pi (y / 117 + x / 1800 + t)), through a sin^3 profile.
6. **Composition by minimum.** Stripe level / cyan / red waves / blue leaf / dark green, then a 512 x 32 palette ROM in
   hardware convention, luma pre-scaled 16/13.
7. **Output.** A [1 2 2 2 2 2 2 2 1]/16 box on Y, U and V (block-RAM ring, running-sum resync), luma 13/16, blanking
   gate.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Arches | the arches' horizontal frequency, x0.35 .. x2.8. 512 = the still's ~2 arches across. The amplitude is fixed, so more arches means steeper lancets |
| K2 Curve | the vertical sine's frequency at a fixed zero crossing, +-3 octaves: straight W chevrons (0) .. the still's gothic bow (512) .. wavy sway and lens shapes (1023) |
| K3 Ribbons | colouriser density, nested ribbons per arch, x0.35 .. x2.9. 512 = 333.8 F-px per cycle |
| K4 Speed | bipolar (+-8 deadband, curve ^1.5): the arches sink, the stripes roll down, the red patches rise, the lines ripple. 700 = the clip; 1023 ~4.7x; left of centre = reverse |
| K5 Waves | red line spacing: 13 px fine lines (0) .. 36 px, the still (512) .. 100 px broad looping swirls (1023) |
| K6 Etch | how far the smoothed camera (or the Osc) bends the arch field, square law. 120 = 0.032 cycles per full luma (a gentle bend); 1023 = 2.3 cycles (strong etch) |
| S7 Stripes | Green (the still) / Cyan: white-cyan cored stripes, as later in the same patch |
| S8 Swap | red waves <-> blue leaves |
| S9 Tear | rolling V-hold slips: alternate 512-line bands, rolling with Speed, where the arches jump 0.37 cycle, the ground goes black and red / blue swap |
| S10 Flip | the vertical term inverted: hanging arches and lens shapes |
| S11 Source | Video / Osc |
| P12 Vault | the vertical slope: straight pillars (0, 0.08x) .. the still (400) .. 3x, tight arches cascading down (1023) |

## Video
- **Video mode (the default).**
  - Camera luma, as (Y >> 2) - 16, is smoothed: pair sums at half horizontal resolution, an 8 px running box, and a
    vertical IIR f = (prev + new) / 2 in a second line buffer.
  - It is then added to the arch field times the Etch gain.
  - At the default (Etch 120) the arches bend gently around the picture while the cyan lines and ribbon edges stay clean
    curves. K6 at max etches the picture strongly into the field.
  - With no input, Video mode is the still.
- **Osc mode.**
  - A 640 x 540 virtual-px triangle lattice, drifting one step per field, takes the same smoothing.
  - It rides its own x32 shift of the etch product: 0.95 cycles at the default.
  - The arches fold into lattice loops, an obvious flip that keeps the palette, stripes and ribbons. K6 stays live.

## Engine
- **Shared serial multiplier.** The vblank-zone sequencer and the line engine share one serial shift-add multiplier
  (42-bit accumulator, b up to 24 bits).
  - Zone: 18 slots at zc 64 + 32 k. The exp2 mantissa is read just in time and shifted on the b operand; the x step is
    folded into the constants.
  - Per field: du, u0, 1/P, omega, Ag, the phase step and origin, C0, flow, the wave step, the etch gain, Kt, dv, v0
    and the ramp step.
  - Shared glide on K1, K2, K3, K5, K6 and P12; signed motion steps.
- **Line engine.** Kicked at each line start, it computes the NEXT line in ~66 clocks: the tear band, the interpolated
  sine and Ag product, the stripe level, the key term and teeth.
- **Camera smoothing** on the source side: pair sums, an 8 px box (resets each line), the IIR read-modify-write in the
  `ir` RAM, and a copy into `lb` for the pixel path.
- **Pixel path (20 stages, C_LAT 20 in every mode).** Lagged beam reads instead of carry chains, etch nibble products
  (x32 shift for the Osc), frame ROM, wobble 5 x 7, profile table, palette ROM, box filter, 13/16, gate.
- **EBR (23).** Smoothed-luma buffers 2 x 1024 x 8 (4); sine 1024 x 16 (4); wobble sine (1); warp 512 x 16 (2);
  frame 256 x 32 (2); palette 512 x 32 (4); exp2 (1); P12 vault (1); speed curve (1); box ring (2); sync ring (1).
- **Contracts.** Generated avid; one latency; virtual 1080-line coordinates (SD shows the centre 4:3); hardware colour
  convention (U = Cr); running-sum resyncs (output box, smoothing box).
- **Verification (GHDL).**
  - 720p dec 1 black: 100.00 % equal to `imodel.py`. 720p dec 2: 100.00 %. Speed 1023: 100 % after 2 fields.
  - v0.1.1 selfie at dec 2: 100.0 % with the tester's exact luma.
  - Thin-line check: 0 single-row runs >= 24 px over the default, P12, K3, K2, Tear, Flip, K1 and K5 extremes.

## Status
- **v0.1.1 built 2026-11-10 with ROUTER1, all six configs on seed 1. NOT flashed.**
  - Post-route Fmax: HD Analog 86.10, SD Analog 86.42, HD HDMI 82.72, SD HDMI 80.76, HD Dual 88.57, SD Dual 79.85 MHz.
  - 7198-7225 / 7680 LC (94 %), 23 / 32 EBR. iceunpack OK x6.
  - Output: `out/rev_b/ron/heirloom/gothic.vmprog`.
- **Rebuild:** `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh gothic`.
- **Stay on router1.** router2 stalled (overused = 2) on this design family. dupin: 0 duplicate-input cells.
- **v0.1.0 (same day):** router1, all seed 1 (HD Analog 81.69, HD HDMI 84.43, HD Dual 82.62 MHz), 7073-7083 LC.
- **Fit history.** The first RTL (an X * 1/P pixel multiplier, 28 slots) packed to ~8,100 LC. It came down through
  multiplier-free x DDAs, the shared multiplier, lagged beam reads, the just-in-time exp2, narrower etch / wobble / wave
  widths and tear bands.
- Presets are hand-written placeholders. Capture Ron's looks with `./capture_preset.sh`.

## Deviations
- **Camera is softened** (v0.1.1): half horizontal resolution, an 8 px box and a 2-line vertical blend, so fine camera
  detail no longer shows in the etch. There is a ~4-8 px horizontal offset and a 1-line lag, and the first 8 px of each
  line bend slightly while the box fills.
- **Red / blue layout** is a smooth fitted key, so the still's fragmented red patches and organic looped red lines come
  out more regular.
- **Small details not drawn:** the cyan line's white/pink fringe, the light-blue leaf glints, and the black capture
  glitch at the top left.
- **Arch geometry.** Gap mask 87.9 %: some ribbon segments sit 20-40 px off. The screen-locked bend does not scale with
  K3.
- **Osc gain is x32 the camera gain**, so its flip stays strong while the camera default is gentle.
- **Tear** is alternating 512-line bands, not one rolling band (budget).
- **Whites** are capped by the shell's 13/16 luma (~777).
- **Resolutions.** 720p matches 1080p. SD shows the centre 4:3: the outer arch sides fall off-screen.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 120 -> 512 (v0.1.2). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 now loads at 100 % (initial_value 1023, v0.1.3) and its top end is 25 % stronger. **Bend type**: K6 Etch
bends the arch field (the smoothed camera luma shifts the colouriser phase), so the whole gain went up x1.25 at every
knob position: the per-field etch gain `c_eg = 5 k^2 / 32` gains `+ z_eg0 >> 7` (one add in the vblank sequencer),
so K6 = 1023 etches 2.9 cycles per full luma (was 2.3). The Osc rides the same gain (its x32 shift), so it is +25 %
too. Widths: c_eg <= 204400, the pixel slice c_eg(17 downto 6) <= 3193 of 4095, the nibble products <= 47.9k of 65535;
the etch sum wraps mod one cycle by design. GHDL 720p dec-4 frames of bear.png at K6 = 100 %, old vs new:
`.heirloom_work/rb_gothic/k6b/k6b_cmp.png` (same picture, more colour contours through the face; no new artifacts).
**Build:** router1, seed 1 on all six; HD Analog 82.77, HD HDMI 82.64, HD Dual 81.49 MHz (worst HD 81.49); SD 75.35 /
80.61 / 79.45 MHz; 7185-7218 / 7680 LC (94 %), 23/32 EBR. `out/rev_b/ron/heirloom/gothic.vmprog`. NOT flashed.

## v0.1.4: HW-captured defaults (2026-11-19)

Ron dialled the look in on hardware (v0.1.3), captured with `./capture_preset.sh --defaults`:
K1 Arches 835, K2 Curve 343, K3 Ribbons 788, K4 Speed 717, K5 Waves 1023, S7 Stripes On, S8 Swap On, S9 Tear On,
P12 Vault 395 (K6 Etch, S10, S11 unchanged). K5 is continuous (glided, no zones), so 1023 loads as dialled. The
vmprog was repacked from the v0.1.3 bitstreams (only the settings block differs, 255 bytes), so timing, seeds and LC
are as in v0.1.3. Presets are unchanged.

## v0.1.5: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`384 - x` became `x - 384`); the simulator
is correct, so every render showed the intended picture while the hardware did not.

- **Fixed: line 638** (vblank sequencer, step 33), `z_e5n <= 384 - signed(resize(v_u, 12))` ->
  `to_signed(384, 12) - ...`. It drives the K5 Waves exponent, i.e. the red-line phase step `c_dw`.
- **On hardware before / after.** K5 ran backwards on hardware: 0 = 100 px looping swirls, 1023 = ~13 px fine red
  lines (full range, mirrored about 512). Now K5 runs as labelled: 0 = 13 px fine lines, 512 = 36 px, 1023 = 100 px
  broad swirls.
- **Default remap.** Ron's captured K5 = 1023 was the fine-line end. The default is now **K5 = 2**, which reproduces it
  exactly: the decode is `z = 384 - floor(3 k / 4)`, and k = 2 gives 383, the old hardware value at 1023 (also with
  the glide's ±2-count deadband from power-up: both settle at 381). No preset sets K5, so no preset remap.
- **Left as is (Ron's approved look): line 770**, `v_l := 35 - signed(resize(m_acc(22 downto 16), 10))` (the ground
  stripes), still built reversed on purpose; scan.py still lists it.
- **Build** v0.1.5, router1, 6/6 seed 1: HD Analog 81.12, SD Analog 81.87, HD HDMI 79.45, SD HDMI 83.64, HD Dual
  76.11, SD Dual 89.17 MHz (worst HD 76.11). 7205-7226 / 7680 LC (94 %), 23 / 32 EBR. iceunpack OK x6.
  Backups of v0.1.4 (vhd, toml, vmprog): `.heirloom_work/rb_gothic/gothic_v014.*`.
- **Skew** (`QUICK=1 .heirloom_work/skew_tools/screen.sh gothic`, then r1 + r2 s1-40, 40 HD HDMI timing-clean, 5 in
  the window): the builder's HD HDMI router1 s1 was **−0.29 / ≤ −1.00** (negative HSYNC, unsafe).
  - Installed HD HDMI **router1 s13 (+1.27 / ≤ −1.04, 77.18 MHz)**, the best balance of HSYNC and data margins.
  - HD Analog router1 s1 had data at −0.15, so it was replaced by **router1 s12 (−1.06 / ≤ −1.19, 85.19 MHz)**.
  - HD Dual router1 s1 (−1.13 / ≤ −1.17) kept.
  - Spare: HD HDMI router1 s6 (+1.59 / ≤ −0.62, 81.12 MHz), at
    `.heirloom_work/rb_gothic/skew/gothic_v015_spare_hd_hdmi_router1_s6.vmprog`.
  - The replaced builder bins are in `.heirloom_work/rb_gothic/skew/*_replaced_*.bin`.
  - **A full rebuild re-routes seed 1.** After a rebuild of the same netlist run
    `.heirloom_work/skew_tools/install.sh gothic router1 13` and `... install.sh gothic router1 12 hd_analog`.
- Not flashed.
