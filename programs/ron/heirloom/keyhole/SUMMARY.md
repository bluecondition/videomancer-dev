# Keyhole — an arch of hard colour bands around a salmon core, a grey keyhole window dripping zebra teeth, a white barred dome

**v0.1.0 (Heirloom photo set 2, program 5, 2026-12-04): built, timing-closed, NOT flashed.** Redraws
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
| 2 | Core and rim | flat salmon with the orange / olive rim, or banded to the centre | S7 P12 |
| 3 | Window | grey bell with slats; size, drift; the camera shows in it | K2 S8 K5 K6 |
| 4 | Teeth | zebra strands under the window; length, drip | K3 K5 |
| 5 | Dome | white circle cap with grey bars; radius and rise | K4 S8 K5 |
| 6 | Shelves | colour bar stacks in the lower corners; slide in and out | K1 K5 |
| 7 | Flank lobes | not drawn as such: the camera bend shapes the bands instead | K6 |

## Controls
| Control | Name | Behaviour |
|---|---|---|
| K1 | Bands | Band density 0.25x .. 2.82x about the core edge (exponential; the top is limited and the band widths even out above 1.38x so no band is under 4 px) |
| K2 | Window | Window size: 0 % closed, 50 % the photo, 100 % it fills the inside of the arch |
| K3 | Teeth | Tooth length: 0 % a clean edge, 50 % the photo, 100 % a zebra curtain to the bottom |
| K4 | Dome | Dome radius and rise: 0 % below the frame, 50 % the photo's cap, 100 % it covers the lower half |
| K5 | Motion | Depth of the 8-LFO bank, default 35 %; 0 = still |
| K6 | Camera | Square law, default 100 %. BEND pushes the bands (about 34 px peak) so they contour the subject; TONE shades the luma of the whole frame. 0 = black-input picture |
| S7 | Core Flat/Banded | The bands continue to the centre |
| S8 | Greys Mono/Tint | Window, teeth and dome coloured through the band palette |
| S9 | Arch Round/Pointed | Two offset circles meeting in a point: the core becomes a narrow lancet |
| S10 | Palette Photo/Neon | Pink, cyan and lime on black |
| S11 | Source Video/Osc | Generated soft lobes as the bend and tone |
| P12 | Arch | The opening, scaled about the bottom centre (0.25x .. 1 .. 2.3x): 0 % a small door wrapped in dense bands, 50 % the photo, 100 % wider than the screen. The band pitch does not scale; the window and dome ride with it |

Switch strength (pixels changed at the defaults): S7 29.0 %, S8 18.1 %, S9 68.8 %, S10 82.9 %, S11 87.8 %.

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
- **Cells.** 8-px luma cells in a line store.
- **BEND (smooth).** Vertical pole 1/128 per line, two horizontal poles 1/64; added to f.
  - Peak on bear.png at K6 100 %: 33.8 virtual px at 720p, 36.2 at 1080p.
  - The heavy smoothing lags the bend about 128 px right and down of the subject. (The lighter 1/32 and 1/16
    setting folded and kinked the bands at the subject's edge.)
- **TONE (sharp).** Added to the luma of every pixel at the compose stage (bands, rim, greys, shelves), clamped.
  Shading only the window and dome did not carry the picture; with the whole frame shaded the head, ears and
  muzzle read at thumbnail size.
- **K6 on bear.png** (pixels changed against black input): 25 % 2.0 %, 50 % 9.0 %, 100 % 24.1 %.
- **Hairline check.** The camera frame has no more 1-3 px features than the black-input frame, at any K6. Near-
  vertical band edges show +-1 px raggedness from the bend's half-pixel steps.

## Engine
- **Field machine.** The vblank work (glides, LFO bank, every per-field constant) runs on a microcoded machine:
  256 x 48 program ROM, 128 x 16 register file in block RAM, one serial 17 x 17 multiplier, exponent ROM, a
  restoring divider. It restarts from address 0 at the start of every vertical-blanking zone (never free-running
  from configuration) and takes at most 3,133 clocks. A fixed vblank sequencer measured 8,659 LC; the machine
  brought the design to 7,256 before the other trims.
- **Per-line engine.** Line start of the field DDA, window / tooth / dome extents as one-sided distances from the axis.
- **Pixel path.** 21 stages; processing_delay_clks 28.
- **Contracts.** Generated avid (hsync parity kept), one latency, vblank = no avid for 1024 clocks, guarded vsync
  edge, field_n unused, virtual 1080-line coordinates from the timing ID.

## Status
- **Build.** router1, `nohup env MAKE_TIMEOUT=900 NEXTPNR_ROUTER="--router router1" .heirloom_work/vid/build_queue.sh keyhole`, 2026-12-04.

  | Config | Fmax (MHz) | Seed |
  |---|---|---|
  | HD Analog | 86.79 | 1 |
  | SD Analog | 93.13 | 1 |
  | HD HDMI | 87.57 | router2 seed 28 (installed after the build; the builder's router1 seed 1 gave 88.18) |
  | SD HDMI | 92.82 | 1 |
  | HD Dual | 93.13 | 1 |
  | SD Dual | 93.13 | 1 |

  - 6,738-6,765 / 7,680 LC (88 %), 22 / 32 EBR, iceunpack OK x6.
  - out/rev_b/ron/heirloom/keyhole.vmprog. scan.py: # 0 files, 0 sites.
- **HD HDMI placement (orchestrator, after the build).** The shipped HD HDMI bitstream is router2 seed 28
  (87.57 MHz; encoder HSYNC-to-clock +1.78 ns, data <= -1.13 ns), inside the usual +1.0..+2.3 ns window, installed
  with `.heirloom_work/skew_tools/install.sh keyhole router2 28 hd_hdmi`. The builder's own placement (router1
  seed 1, 88.18 MHz) sat at +0.11 ns. A plain rebuild gives seed 1 again: re-run the install line (the routed
  bitstream is kept in .heirloom_work/rb_keyhole/skew/out/; router2 does not reproduce a route exactly). Eight of
  77 routed placements were in the window.
- **FSM check.** yosys does not mark the field machine's state register as an FSM (no fsm_extract recoding).
- **Model check.** imodel.py vs GHDL, 0 px on 15 frames: 720p dec 1 black input (default, Osc, S7, S8, S9, S10,
  P12 0 / 100 %, K5 100 % at 30 s), bear K6 100 % and 50 %, NTSC and 1080i with the bear (both fields).
- **Grow-in.** Teeth against K2: no needle (tallest stretch under 12 px wide is 22 rows at a tapered tip); shelf
  bars none.
- **Hardware.** Not flashed. The field machine is a new engine for this set and has only been simulated.

## Deviations and cuts
- **Dome.** The coral strands at its inner left are cut for fit (about 190 LC; the code is kept in
  .heirloom_work/rb_keyhole/fm/keyhole_coral.vhd).
- **Field.** One concentric field: more regular than the capture, no left / right rim difference, no flank lobes.
- **Bands.** K1 tops out at 2.82x, not 4x (thin-band rule). The thin orange and teal bands are widened from 3.7 %
  to 6 % of the cycle.
- **Camera.** The tone shades the whole frame, not only the window and dome. The bend lags about 128 px right and
  down. K6 25 % is faint.
- **P12.** Scales the opening about the bottom centre; a plain zoom would put the window off the top at 100 %.
- **Precision.** The arch constant is stored at 28 bits x 16 (its 4 lowest bits dropped); LFOs are parabolic sines.
- **SD.** Shows exactly the 4:3 photo area. The camera filters work in real pixels, so the bend is smoother and
  peaks slightly lower at 720p and SD.
- **Frame rate.** Motion is per field: 5/6 as fast at 50 Hz, about 2.4x slower at 24p / 25p.
