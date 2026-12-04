# Cabana — cyan and orange awning stripes in tiers (an arched comb, a fanning drape, a coarser lower drape) over a pastel wash, with a grey pillar and dotted seams

**v0.1.0 (Heirloom photo set 2, program 7, 2026-12-04): built, timing-closed, NOT flashed.** Redraws
photos/WIN_20220311_00_56_10_Pro.jpg (1600 x 1200, 4:3 = the centre 1440 x 1080 of the canvas; canvas x = 240 +
0.9 photo x, y = 0.9 photo y). Presets are hand-written placeholders. Design: programs/ron/heirloom/PLAN2.md,
section 2. Working files: .heirloom_work/rb_cabana/ (notes.md).

## Reading of the photo (canvas px)
- **Tiers.** Seams at y 414 and 935, drawn as dotted lines.
- **Comb.** Teeth with a period of 72.6 px, about 0.45 orange.
  - Cyan tips sit on an arch: centre x 951, 207 px high, half-width 378 (a parabola fitted to nine measured tips).
  - Orange fades in below the tips; the cyan tips glow white.
- **Drape.** Left of a front, the stripes hang vertical at a wide period (about 185 px). Right of it, they
  translate about 0.63 px per line after a fast initial ease, at a period of 83 px. Orange fraction 0.36 rising
  to 0.48.
- **Lower tier.** Period about 193 px at its top left, narrowing to the right. Orange fraction 0.37 falling to 0.27.
- **Fan law.** The plan's second-order law fits at 59 px rms. Two oscillators joined by a smooth max (knee
  1.2 cycles) with an eased slide fit at 6.06 px rms (drape) and 11.68 px rms (lower tier), in photo px.
- **Wash.** A pink field, plus:
  - a green frame ring (x 1250..1661, y 302..799, ring about 54 px) with a yellow inside;
  - a green block (x 479..760, y 119..484) with a cyan lean on its left;
  - a lime haze band along the top, with teal / red ticks on its wavy contour.
- **Pillar.** x < 402: a black-to-grey ramp whose edge bulges wider and brighter at the top and bottom.

## What it does
- **One stripe oscillator.** Each line, the machine computes the tier, the depth below the seam, the slide E,
  both phases at pixel 0, and their step difference.
  - Per pixel: phi = phR + max(dlr, 0) + knee ROM(|dlr|) + camera bend, where dlr = phiL - phiR.
  - Orange where frac(phi) < duty.
- **Comb tier.**
  - Tip height comes from an arch envelope (a second-order DDA) minus the line height.
  - A tip ROM (round sqrt, or linear pennant) gives the cyan half-width.
  - Orange fades in, tips glow, and the teeth bob in a travelling wave.
- **Wash.** The max of the frame ring, the block (with its lean) and the wavy haze, times the K4 gain, plus the
  camera TONE. It goes through a 16-level pastel palette ROM, lerped in eighths.
  - Stripes are keyed over the wash: the drapes' right envelope is soft, and the block masks the comb.
- **Layers on top.** Ticks in a narrow haze-level window, the seams, then the pillar.
- **Output.** Chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 and x 13/16, blanking gate.

## Elements
| # | Element | Here | Controls |
|---|---|---|---|
| 1 | Comb teeth | arch envelope, round tips with glow, travelling bob | K3 K1 S7 K5 K6 |
| 2 | Drape | two-oscillator fan, eased slide | P12 K1 S8 K5 K6 |
| 3 | Lower drape | same law, coarser, leans opposite under Motion | P12 K1 S8 K5 |
| 4 | Seams | dotted, 5 lines; heights from one sawtooth of y | K2 K5 |
| 5 | Pink field, frame, block | soft rounded-rect fields through the pastel palette | K4 S10 K5 K6 |
| 6 | Haze and ticks | lime band at the top, teal / red ticks on its contour (they grow in at its left end) | K4 K5 |
| 7 | Pillar | black-to-grey ramp, bulging per-line edge | S9 K5 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Stripes | Stripe frequency 0.25x .. 4x (exponential) in every tier, pitch ratios kept; thinnest stripe at 100 % = 5 px (1080p) |
| K2 | Tiers | 0: comb tier to y 820, 130-px drapes below. 512: the photo (414 / 935). 1023: first seam at 254, a tier every 130 px (six tiers). New tiers enter from the bottom edge |
| K3 | Arch | Tooth height: 0 = a flat fringe; 512 = the photo; 1023 = organ pipes to the top of the screen |
| K4 | Wash | Contour gain, square law: 0 = one flat pink; 512 = the photo; 1023 = 4x (dense contour rings) |
| K5 | Motion | 8-LFO depth, default 35 % (358); 0 = still |
| K6 | Camera | Square law, default 100 %: TONE (palette eighths plus ink shading) and BEND (stripe phase). 0 = the black-input picture |
| S7 | Teeth Round/Pennant | Long linear points on the comb, and the drape stripes taper to pennants with depth |
| S8 | Lean Fan/Tent | The fan pivots at the screen centre and leans outward on both sides; comb phase mirrored |
| S9 | Pillar Left/Pair | A mirrored pillar on the right as well |
| S10 | Palette Cabana/Candy | Magenta and white stripes on a mint / lemon wash |
| S11 | Source Video/Osc | Osc: a drifting triangle lattice as tone and bend at 2x; blobs drift 2x |
| P12 | Drape | Slide gain: 0 = straight bars in every tier; 50 % = the photo; 100 % = past horizontal into S-curves |

Switch strength (pixels changed at the defaults): S7 23.8 %, S8 21.0 %, S9 22.1 %, S10 78.3 %, S11 70.3 %.

**Presets:** Photo, Organ Pipes, Pennants, Candy Tent, Six Valances, Curl.

## Motion
- Parabolic-sine LFOs, phase 0 at power-up, so the first frame is the photo.
- Added in the knob domain and clamped. Periods are at 59.94 fields/s.

| LFO | Target | Period | At K5 358 | At K5 1023 |
|---|---|---|---|---|
| 0 | Frame figure-8 (y at twice the rate); block moves against it | 40.5 s (y 20.2 s) | frame +-52 px / +-28 lines, block +-31 / +-21 | +-150 / +-80, +-90 / +-60 |
| 1 | Drape sway (P12 domain) | 29.5 s | +-90 counts | +-256 |
| 2 | Lower-tier lean (P12 domain, opposite sign) | 24.8 s | +-90 counts | +-256 |
| 3 | Seam heights (K2 domain) | 19.2 s | +-45 counts | +-128 |
| 4 | Haze and tick band drift | 17.1 s | +-14 lines | +-40 lines |
| 5 | Pillar edge / bulge | 14.0 s | +-14 / +-21 px | +-40 / +-60 px |
| 6 | Tooth bob amplitude (travelling wave, 2.8 s phase) | 11.2 s | +-11 px | +-32 px |
| 7 | Palette phase / tick crawl | 10.4 s | +-0.7 level / +-0.35 tick | +-2 levels / +-1 tick |

## Video
- **Cells.** 8-px luma cells in a 1-EBR line store, minus the previous field's mean, scaled by K6^2 (6 bits).
  The products come from two 256-entry EBR tables, rebuilt after every field program.
- **TONE.** Vertical slew 1/4 per line, horizontal 1/8 per px, in eighths of a palette level, added to the
  wash level.
  - The stripe inks are shaded by tone / 4 toward a dark partner or white (a 16-step duotone).
  - Peak on bear.png at K6 100 %: +2.6 / -2.9 levels.
- **BEND.** Vertical slew 1/32 per line, two horizontal 1/32 poles, times K6^2 x 11/8, added to the stripe phase.
  - Peak 0.42 cycles on bear.png at K6 100 %: 30.5 virtual px at the comb period, 34.9 on the drape.
  - It changes at most 0.3 to 0.6 px per line, so stripe edges stay smooth.
- **Reading.** At K6 100 % the head, eyes and muzzle read through the stripe shading and the wash contours.
  K6 25 % is faint.
- **Thin strips** (3 px or less, held over 8 lines): none at K6 25 %; at 50 % and 100 % one 2-px tooth tip, as in
  the black-input frame. Class-map edges step at most 3 px per line at every K6 (black input: 3).
- **Osc.** A drifting triangle lattice as both signals at 2x; the blobs drift 2x.

## Engine
- **Machine.** One microcoded unit: 57-bit words, a 256 x 16 register file, a radix-4 16x16 multiply, an exp
  ROM and a restoring divide.
  - In vblank it runs the field program: 159 instructions, 2,345 clocks (glides, LFOs, every per-field constant).
  - At every line start it runs the line program, at most 703 clocks (the SD line is 858).
  - It also replaced a separate per-line engine of about 1,700 LC.
- **Pixel path.** 21 stages plus the output conditioning; C_LAT 28. The sync delay is a 4-bit EBR ring.
- **Contracts.** Generated avid (parity kept), one latency in every mode, vblank = no avid for 1024 clocks,
  field_n unused, engines started per field.

## Status
- **Build.** router1, 2026-12-04:
  `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh cabana`

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 84.70 | 1 |
  | SD Analog | 87.50 | 1 |
  | HD HDMI | 77.70 | router2 seed 37 (installed after the build; the builder's router1 seed 1 gave 90.01) |
  | SD HDMI | 85.16 | 1 |
  | HD Dual | 93.68 | router1 seed 4 (installed after the build; the builder's seed 1 gave 84.88) |
  | SD Dual | 86.90 | 1 |

  - 6,869-6,888 / 7,680 LC (90 %), 23 / 32 EBR, iceunpack OK x6.
  - out/rev_b/ron/heirloom/cabana.vmprog. scan.py: # 0 files, 0 sites.
  - dupin: 0 on the netlist just before the last small change (the Tent fix); all six configs then routed
    under router1 without a hang.
- **HD placements (orchestrator, after the build).** From the placement screen (75 HD HDMI routes, 53 timing-clean):
  - HD HDMI ships router2 seed 37 (77.70 MHz; encoder HSYNC-to-clock +2.03 ns, data <= -0.85 ns), the only
    placement inside the usual +1.0..+2.3 ns window:
    `.heirloom_work/skew_tools/install.sh cabana router2 37 hd_hdmi`. The builder's router1 seed 1 was faster
    (90.01 MHz) but sat at -0.09 ns.
  - HD Dual ships router1 seed 4 (93.68 MHz, HDMI data <= -1.05 ns; the builder's seed 1 had data up to +0.86 ns):
    `.heirloom_work/skew_tools/install.sh cabana router1 4 hd_dual`.
  - A plain rebuild gives seed 1 again: re-run the two install lines (the routed bitstreams are kept in
    .heirloom_work/rb_cabana/skew/out/; router2 does not reproduce a route exactly).
- **Model check.** imodel.py vs GHDL, 0 px on every render (720p dec 1): default, Osc, bear K6 25 / 50 / 100 %,
  S7, S8, P12 0 / 100, K5 1023 at 30 s.
  - NTSC (both fields) was 0 px on the previous revision.
  - 1080i, S9 and S10 were not rendered in GHDL (model only).
- **Bugs the GHDL diff found** (all fixed; builds and timing had passed with each): a clamp table copied from
  Keyhole that did not match the hook; two signed-slice compares (seams 2 lines too tall, the alpha envelope);
  a 16-bit negative step into a 22-bit accumulator (Tent).
- **Grow-in.** Longest thin needle 20 virtual lines over every sweep (except K1 >= 960, where every stripe is
  thin by design).
- **Hardware.** Not flashed. The microcoded machine runs a line program as well as the field program; it is
  restarted per field and per line and has only been simulated.

## Deviations and cuts
- **Fan.** Two oscillators joined by a smooth max with an eased slide, not the plan's second-order DDA (59 px rms
  against the photo).
- **Camera.** The siblings' 8-px-cell camera, not the plan's box blur. K6 25 % is faint.
- **K4.** Gain only; the palette phase moves with Motion.
- **Cuts.** None: the ticks and the block are kept. Ticks grow in at the haze's left end and cover faint ink.
- **Output.** Softer edges than the photo (required output filter); pastels about 19 % darker after the luma cap
  (pink Y 799 -> 661).
- **SD and 720p.**
  - SD shows exactly the photo area: it loses the pillar's outer black and the right wash margin.
  - Camera smoothing is 2x broader horizontally at SD and 1.5x at 720p.
  - Seam dots are about 2 px at SD. Fields are line-doubled.
- **Frame rate.** Motion is per field: 50 Hz moves 5/6 as fast.
