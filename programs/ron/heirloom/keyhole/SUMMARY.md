# Keyhole — an arch of hard colour bands around a salmon core, a grey keyhole window dripping zebra teeth, a white barred dome

**v0.3.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron, 2026-12-15: no per-program review;
the calls below follow the BRIEF's bulk-run rules). The set's standard: K4 Speed, K5 Palette, K6 Camera at 100 %,
S11 default Osc. Built 2026-12-16 (EBR-tight tier).

| Was (v0.2.1) | Now (v0.3.0) |
|---|---|
| K5 Motion (depth of the 8-LFO bank, default 358) | **K4 Motion**: same law, default (358) and glide. Name kept, not "Speed": K5 is only the depth factor of each LFO's span (`LFO x G5 >> (18 + ex)`), and the phases step by fixed increments per field, so it sets how far things move, not how fast |
| S10 Palette Photo / Neon | **K5 Palette**, 10 steps: Photo / Neon (the old switch's two banks of the palette ROM) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K4 Dome (knob, default 512) | **S10 Dome Cap / High**: Cap = the knob's default 512 (the photo's cap: dome top at line 822); High = 900, the Rising Dome preset's value (dome top at line 611, radius 1.17x: it fills most of the lower left). Through K4's old glide channel (1/8 per field, about 0.4 s), so the dome rises and falls rather than snapping; LFO 6 (dome rise) still breathes it at both settings |
| S11 Source default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits (the lattice lurched half a period every 256 fields) | **11 bits**: 2048 x 128 and 2048 x 96 are whole lattice periods; same drift speed; `s_ot` has no other use |
| K1-K3, K6 Camera (1023), S7 Core, S8 Greys, S9 Arch, P12 Arch | unchanged |

**Displaced control.** No pairs.txt line, so K4 Dome became a two-way switch on the freed S10. First setting = its
TOML default (512), so the default picture is unchanged. Second = 900, not 1023: a clearly bigger, higher dome that
is still a dome (not the half-screen cover), and it is exactly the Rising Dome preset's value, so that preset keeps
its look. 0 would push the dome below the frame (a dead setting). Nothing was frozen or cut.
**Not changed:** S9 Arch (Round / Pointed) and P12 Arch (the opening) still share the name "Arch" (left as is; a
rename such as S9 "Apex" would tell them apart, Ron's call). Keyhole has no Mirror or Invert; none added.

- **Palette steps 2..9 are keyed on keyhole's own palette index, not on luma.** The photo's bands sit at nearly one
  luma (green, teal, blue, magenta and red all at Y 0.31-0.36, olive below, orange above), so the yolk block's
  luma recolour would wash the arch into two tones. Stage 18 forms a `C_KPAL` address (slot & warm & band) from the
  same index that addresses the palette ROM, through three small logic tables generated in `keyhole.py`: `KQ` (32
  x 6) gives each photo band its own place on the shared ramps in the photo's order (orange light warm, olive dark,
  green cool middle with a gentle step, teal light cool, blue darker cool, violet / magenta / red up the warm ramp),
  `KR` (16 x 6) runs the core at the lightest colour and its rim down the warm ramp to the green band's level, `KS`
  (8 x 6) gives the eight shelf bars alternating places. Plain greys (S8 Mono: window, teeth, dome) take their luma
  on the warm ramp, as in yolk; S8 Tint sends them through the band cycle as before. The table is read beside the
  palette ROM (19 read, 20 fabric copy) and the compose stage (21) takes its colour, so **the latency is unchanged**.
  `C_KPAL` (512 x 16) is the `kpal_snippet` pasted unchanged into `keyhole.py`, emitted with `post13 = True` (the
  output scales luma 13/16 after it); its words are identical to yolk's.
- **Block RAM (EBR-tight tier).** Program block RAM (= HD Analog) 26 before, so the yolk block would have put SD Dual
  at 32. The chroma box's 8-sample delay, two 256 x 16 block-RAM rings (`cru` / `crv`, written at rc + 6, read at
  rc, RAM register + fabric register), is now 7 FF stages + the existing `s_csu8` / `s_csv8` per channel: the same
  delay and all-zero start, so bit-exact (+140 FF; the `rc` counter is gone). Those 2 EBR hold `C_KPAL`, so the
  program stays at 26. Option 1 alone could not hold the shared colours: the palette ROM (512 x 32, Photo / Neon x
  256 indices) has only ~114 spare words (the shelves' repeated entries), against 8 palettes x 64 colours.
- **K5 decode** as yolk: `s_k5p` = knob x 10 (shift-add, registered), step = bits 13..10, a new step taken an eighth
  of a step inside it, both ends excepted. Default index 0 (Photo), so no load-time rule. Neon (`s_pal`, the palette
  ROM's second bank as S10 was) and the shared-step flag follow the NEW step in the field it latches. The field
  machine's K4 load reads the S10 switch (512 / 900) and its K5 load the K4 knob, so the field program is unchanged.
- **Presets.** Neon Door: S10 Neon -> **K5 154** (step 1's centre). Rising Dome: K4 Dome 900 -> **S10 High** (exact),
  K5 Motion 700 -> **K4 700**. Photo, Cathedral, Curtain and Dense Arch set none of these. No preset set S11 and none
  is named for the camera, so all six now load on Osc (the plain Photo preset follows the default, as on the
  pilots). No look was lost; nothing in presets_to_redial.txt.
- **Latency** 28 -> 28 (`processing_delay_clks` 28, unchanged).
- **Rule 6** (dupin): no duplicate-input cells in HEAD or in v0.3.0.
- **Cost** (standalone synthesis against HEAD): LUT 3,597 -> 3,670 (+73), DFF 3,117 -> 3,290 (+173), CARRY 1,367 ->
  1,382 (+15), RAM 26 -> 26; `emulate_transparency` 0.
- **Build** (stock flow, router1, 8 configs, all seed 1, 80-94 s each, no fallback): HD Analog 76.53 / HD HDMI 88.25 /
  HD Dual 95.19 / HD Standalone 84.73 MHz; SD Analog 92.11 / SD HDMI 87.91 / SD Dual 88.35 / SD Standalone 84.63 MHz
  (SD Fmin is 27 MHz); 6,821-7,064 LC (88.8-92.0 %; HD 6,821-6,946), 26 EBR on HD Analog (27 SD Analog / HD Dual,
  29 SD HDMI / SD Standalone, 30 SD Dual). iceunpack OK x8; `program_config.bin` identical to a fresh converter run.
  HD Analog's margin is thin (+3 %): its critical path (seed 1 re-routed: the same 76.53) is the field machine's
  output-register decode (`u_o` -> the `c_*` load enables, 11.2 of 13.1 ns routing), logic v0.2.1 already had, not
  the new palette code.
- **Block RAM before / after** (nextpnr): HD Analog 26 / 26, SD Dual 30 / 30. v0.2.1 was never built on the stock
  core, so "before" is its standalone synth count (= HD Analog) and the core's usual +4 for SD Dual; icebox_stat on
  the old-core v0.2.1 bitstreams read 29 / 30 (it overstates).
- **HD HDMI line-risk record** (builder's seed 1, router1): 88.25 MHz | HDMI hs-clk +0.75 ns, data -2.37..-0.88 ns |
  analog hs-clk +0.97, data -0.92..+0.48 (same placement as the shipped bitstream).
- vmprog `out/rev_b/ron/heirloom/keyhole.vmprog` (645,432 bytes); v0.2.1 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/keyhole_v0.2.1.vmprog`.

**v0.2.1 (2026-12-05, camera rework): built, timing-closed, NOT flashed.** The camera now only reshapes the
drawing (band bend + element modulation); no camera value reaches a colour. Everything else is v0.1.0 (Heirloom
photo set 2, program 5, 2026-12-04), and the picture with a black input is bit-identical to it. Redraws
photos/WIN_20220410_15_16_18_Pro.jpg (1600 x 1200, 4:3) as the centre 1440 x 1080 of the 1920 x 1080 canvas
(X = 240 + 0.9 px, Y = 0.9 py). The band field continues into the side margins. Presets are hand-written
placeholders. Design: programs/ron/heirloom/PLAN2.md, section 4. Working files: .heirloom_work/rb_keyhole/ (notes.md).

## Reading of the photo (photo px unless noted)
- **Field.** Colour bands with gradients inside each band. Outward from the core: orange, dark olive, green (wide),
  teal (thin), blue (wide), violet (thin), magenta (thin), red, then again (two cycles at the left).
- **Fit.** Six traced contours fit concentric ellipses about (787, 1599) (canvas (948, 1439), below the frame) with
  the vertical axis halved: rms 18 px (core 7 px). So the field is a function of dx^2 + (dy / 2)^2 only.
- **Band spacing is uneven.** The first cycle is about 440 canvas px, the outer cycles 93 to 140: a warp table
  holds it. Core edge at radius 481 canvas px; the rim (salmon to orange to olive to green) spans -44 .. +90 px.
- **Window.** A bell: neck half-width 155 for y 80..240, body 210 at y 280 widening to 266 at y 520, teeth at
  560..610. Dark neck, grey body with darker slats about 28 lines apart.
- **Teeth.** Black / white diagonal zebra, 29 px period, in groups 40..95 px wide and 70..180 long.
- **Dome.** White cap with grey bars, a circle about (375, 1600), radius 687 (rms 4 px; the plan's first guess
  missed the right edge by 50 px). Coral blobs at its inner left.
- **Shelves.** Bars of about 20 lines in the lower corners: dark red, red, violet, blue, azure, green, orange.
- **Agreement.** 59 % of all pixels and 68 % of the field pixels land on the same named colour. The photo is a
  blurred scene: its left rim is wider than its right, and the right flank has lobes one field cannot hold.

## What it does
- **One scalar field.** T = dx^2 + 2 c |dx| + dy^2 by a second-order DDA per pixel (no pixel multiply), a
  square-root ROM with interpolation (quarter-px radius), f = R - core radius + camera bend.
- **Colouriser.** A warp ROM turns f into palette phase (the photo's uneven spacing), then a palette ROM. Below
  f = 0 is the rim ramp and the flat salmon core.
- **Elements beside the field** (7-stage path): window bell (profile table), slats, teeth (per-tooth length classes
  with tapered tips), dome circle and bars, shelves.
- **Output.** Chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 and x 13/16, blanking gate.

## Elements
| # | Element | Here | Controls |
|---|---|---|---|
| 1 | Arch bands | concentric ellipses through the warp and palette; density, opening, pointed option | K1 P12 S9 K5 K6 |
| 2 | Core and rim | flat salmon with the orange / olive rim, or banded to the centre; its edge bends with the bands | S7 P12 K6 |
| 3 | Window | grey bell with slats; size, drift; the camera widens it and swells the slats per line | K2 S8 K5 K6 |
| 4 | Teeth | zebra strands under the window; length, drip; the camera lengthens each tooth (held per tooth) | K3 K5 K6 |
| 5 | Dome | white circle cap with grey bars; radius and rise; the camera widens it per line | K4 S8 K5 K6 |
| 6 | Shelves | colour bar stacks in the lower corners; slide in and out; the camera pushes their ends | K1 K5 K6 |
| 7 | Flank lobes | not drawn as such: the camera bend shapes the bands instead | K6 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Bands | Band density 0.25x .. 2.82x about the core edge (exponential; the top is limited and the band widths even out above 1.38x so no band is under 4 px) |
| K2 | Window | Window size: 0 % closed, 50 % the photo, 100 % it fills the inside of the arch |
| K3 | Teeth | Tooth length: 0 % a clean edge, 50 % the photo, 100 % a zebra curtain to the bottom |
| K4 | Dome | Dome radius and rise: 0 % below the frame, 50 % the photo's cap, 100 % it covers the lower half |
| K5 | Motion | Depth of the 8-LFO bank, default 35 %; 0 = still |
| K6 | Camera | Law (K6 + K6^2) / 2, default 100 %. One smooth dark-below-mean signal (16-32 px scale) reshapes the drawing where the subject is: the bands bend around its outline (peak 14 / 34.5 / 92.5 px at 25 / 50 / 100 %), the window widens and its slats swell per line, each tooth lengthens (held per tooth), the dome widens per line, the shelf ends push in (push peak 20 / 49 / 132 px). No camera luma reaches a colour. 0 = black-input picture |
| S7 | Core Flat/Banded | The bands continue to the centre |
| S8 | Greys Mono/Tint | Window, teeth and dome coloured through the band palette |
| S9 | Arch Round/Pointed | Two offset circles meeting in a point: the core becomes a narrow lancet |
| S10 | Palette Photo/Neon | Pink, cyan and lime on black |
| S11 | Source Video/Osc | Generated soft lobes drive the same bend and pushes |
| P12 | Arch | The opening, scaled about the bottom centre (0.25x .. 1 .. 2.3x): 0 % a small door wrapped in dense bands, 50 % the photo, 100 % wider than the screen. The band pitch does not scale; the window and dome ride with it |

Switch strength (pixels changed at the defaults): S7 29.0 %, S8 18.1 %, S9 68.8 %, S10 82.9 %, S11 29.7 %.

**Presets:** Photo, Cathedral, Neon Door, Curtain, Dense Arch, Rising Dome.

## Motion
- Parabolic-sine LFOs (q (32767 - |q|) >> 13), phase 0 at power-up (the first frame is the photo).
- Added in the knob domain, clamped. Periods at 59.94 fields/s; spans at K5 100 % (35 % at the default).

| LFO | Target | Period | Span at K5 1023 (from the field program's shifts) |
|---|---|---|---|
| 0 | Palette offset | 40.5 s | about +-1/8 of a cycle |
| 1 | Arch sway (axis x) | 29.5 s | about +-128 px |
| 2 | Opening (P12 domain) | 24.8 s | +-128 counts |
| 3 | Window size (K2 domain) | 19.2 s | +-256 counts |
| 4 | Window drift | 17.1 s | about +-64 px |
| 5 | Tooth drip and length (K3 domain) | 14.0 s | +-128 counts |
| 6 | Dome rise (K4 domain) | 11.2 s | +-256 counts |
| 7 | Shelf slide | 10.4 s | about +-128 px each side |

## Video
- **Geometry only.** No camera value reaches a palette address, a luma, a chroma or a blend. A black input gives
  the v0.1.0 picture bit-exactly at any K6.
- **Signal.** 8-px luma cells (luma - 16, summed per cell). Per cell one vertical pole, m1 += (s8 - m1) / 4 per
  line. One-sided: S = 2 (previous field's mean - m1), 0 above the mean, saturating at 60 luma below it, so dark
  areas push, light areas stay as drawn, and fur-scale contrast stays out.
- **Order by slew limits.** Down the screen S falls at most BYP per line and rises at most 9/16 of that; along
  the line a stream reads S 5-16 cells ahead and steps at most BX per cell, then two horizontal one-poles of 1/16
  per px. BX and BYP scale as 1 / gain, so the bend's slope stays a fixed fraction of the band gradient at every
  K6: bands pinch, never reverse (fold ratio max 0.74 at 720p, 0.85 at 1080p).
- **K6 law.** 2L = K + K^2 / 1024; bend gain follows the band density (99 at 100 %), push gain 142 at 100 %. Two
  512-entry tables (bend, push) are rebuilt each field from the gains. Peaks on bear.png: bend 14 / 34.5 / 92.5
  virtual px, push 20 / 49 / 132 at K6 25 / 50 / 100 %.
- **What it moves.** The bend is added to f (band edges, core edge). The push sets the window half-width and slat
  thickness per line (sampled at the window axis), each tooth's length (held per tooth), the dome half-width per
  line (sampled at the dome centre) and the shelf ends (per pixel); every element keeps its floor.
- **Reading (bear.png, 640-px thumbnail).** The right cheek and ear read as a jagged seam of displaced band
  edges, the left ear as a notch, the left cheek as a soft bulge of the green band; the top of the head (inside
  the window and the wide blue band) does not read. No interior detail; the dark mass shows as a soft widening of
  the green-to-orange ramp left of the core.
- **Lag.** The poles lag 3 lines. By correlation the signal sits about 60-78 virtual px left of the subject (the
  read-ahead is sized for full-swing ramps) and 52-54 lines below it (the slower rise).
- **K6 on bear.png** (720p, pixels changed against black input): 25 % 15.1 %, 50 % 24.8 %, 100 % 31.4 %. Edge
  steps h 2 / 3 / 4, v 3 / 4 / 5 px per line (black 2 / 3); thin strips at 50 / 100 % 16 / 52 (black 0), all at
  the subject's right outline. 1080p: steps up to 5 h / 6 v, thin strips at black's level.
- **Cost.** Three 256 x 16 cell stores (m1, S, the top line's copy) plus the two tables.
- **First try (not shipped).** A bend smoothed over 96-140 lines sat 128 lines below the subject: the arch
  wobbled and the subject could not be found. The slew limits replaced the smoothing.

## Engine
- **Field machine.** The vblank work (glides, LFO bank, every per-field constant) runs on a microcoded machine:
  256 x 48 program ROM, 128 x 16 register file in block RAM, one serial 17 x 17 multiplier, exponent ROM, a
  restoring divider. It restarts from address 0 at the start of every vertical-blanking zone (never free-running
  from configuration) and takes at most about 3,520 clocks (149 instructions, 115 of 128 registers; it also
  computes the camera gains, slews, read-ahead and 1 / gain by its divider). A fixed vblank sequencer measured 8,659 LC; the machine
  brought the design to 7,256 before the other trims.
- **Per-line engine.** Line start of the field DDA, window / tooth / dome extents as one-sided distances from the axis.
- **Pixel path.** 21 stages; processing_delay_clks 28.
- **Contracts.** Generated avid (hsync parity kept), one latency, vblank = no avid for 1024 clocks, guarded vsync
  edge, field_n unused, virtual 1080-line coordinates from the timing ID.

## Status
- **Build.** router1, `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh keyhole`, 2026-12-05 (v0.2.1).

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 84.81 | 1 |
  | SD Analog | 93.62 | 1 |
  | HD HDMI | 81.71 | 1 |
  | SD HDMI | 91.21 | 1 |
  | HD Dual | 83.10 | 1 |
  | SD Dual | 85.57 | 1 |

  - 6,896-6,911 / 7,680 LC (90 %; v0.1.0 was 6,738-6,765), 26 / 32 EBR (v0.1.0: 22), latency 28, iceunpack OK x6.
  - out/rev_b/ron/heirloom/keyhole.vmprog. scan.py: # 0 files, 0 sites.
- **HD HDMI placement.** The builder's own router1 seed 1 placement is inside the usual window (encoder
  HSYNC-to-clock +1.61 ns, data <= -0.87 ns), so nothing is hand-installed in v0.2.1 and a plain rebuild reproduces
  it. (v0.1.0 needed a router2 seed 28 re-placement.)
- **FSM check.** yosys does not mark the field machine's state register as an FSM (no fsm_extract recoding).
- **Model check.** imodel.py vs GHDL, 0 px on 12 renders: 720p dec 1 black default, bear K6 25 / 50 / 100 %, Osc,
  S7 / S8 / S9 / S10 each with the bear, K5 100 % at 30 s with the bear; NTSC dec 1 and 1080i dec 2 with the bear
  (both fields).
- **Regression.** Black input against v0.1.0: 0 px over 64 model frames (720p and 1080p, default / S7-S10 / P12
  0, 100 % / K5 100 % at 30 s, K6 0 / 25 / 50 / 100 %).
- **History.** v0.1.0 (2026-12-04) also added the camera luma to every pixel, so the picture itself showed; Ron's
  rule is that the camera bends the drawing and never shows the image. The v0.1.0 vmprog is kept in
  .heirloom_work/p4/v010_vmprogs/.
- **Grow-in.** Teeth against K2: no needle (tallest stretch under 12 px wide is 22 rows at a tapered tip); shelf
  bars none.
- **Hardware.** Not flashed. The field machine is a new engine for this set and has only been simulated.

## Deviations and cuts
- **Dome.** The coral strands at its inner left are cut for fit (about 190 LC; the code is kept in
  .heirloom_work/rb_keyhole/fm/keyhole_coral.vhd).
- **Field.** One concentric field: more regular than the capture, no left / right rim difference, no flank lobes.
- **Bands.** K1 tops out at 2.82x, not 4x (thin-band rule). The thin orange and teal bands are widened from 3.7 %
  to 6 % of the cycle.
- **Camera.** Geometry only since v0.2. The outline reads on the subject's right side and ears; the top of the head
  does not. The signal leads about 60-78 px horizontally and lags about 52 lines vertically. At K2 100 % the
  camera-widened window can cover part of the dome (39 of 108 rows on bear.png). The dome bars are not modulated
  (cut for fit); the slats change thickness, not spacing.
- **P12.** Scales the opening about the bottom centre; a plain zoom would put the window off the top at 100 %.
- **Precision.** The arch constant is stored at 28 bits x 16 (its 4 lowest bits dropped); LFOs are parabolic sines.
- **SD.** Shows exactly the 4:3 photo area. The camera cells and poles count real pixels, so the bend is smoother
  at 720p and SD (same peaks); at NTSC the camera adds vertical thin strips (+6 / +27 / +52 at 25 / 50 / 100 %) to
  a black-input frame that already has many.
- **Frame rate.** Motion is per field: 5/6 as fast at 50 Hz, about 2.4x slower at 24p / 25p.
