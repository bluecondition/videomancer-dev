# Motley — a harlequin funnel of V channels and graded magenta and green rows

**Status (2026-12-04):** v0.1.0, Heirloom photo set 2 pilot 2, orchestrator review fixes in (smooth camera bends,
zone-sliver snap). Timing-closed on all six configs (router2; HD Analog seed 3, SD HDMI seed 2, HD HDMI seed 40 by hand, the rest seed 1),
never flashed. GHDL render = integer model bit-exactly at black input; model vs photo mean |RGB| 6.1.
Photo: programs/ron/heirloom/photos/WIN_20220510_23_20_26_Pro.jpg (1920 x 1080 = the whole virtual canvas).
Design: programs/ron/heirloom/PLAN2.md, section 6.
Work files: .heirloom_work/rb_motley/ (notes.md, proto.py, imodel.py, cmp_final / sheet / camera / motion PNGs).

## Reading of the photo (measured)
- Channels: V bands at 0.42 px/line (left 0.429, right 0.414) converging on x = 973.
  - Fit over 2445 edge points (median 2.1 px): u = gL/R * max(|x - 973|, 10.5) + 0.422 y, gL 0.984, gR 1.016.
  - Channel oscillator theta = (g(u) - 127.9) / 237.8 with a slow inner knee
    g = u + 0.00053 max(0, 710 - u)^2 (an even oscillator misses by +-40 px; the knee fits within +-5).
- Zones: a comparator at u = 698; type = 2 zone + parity(theta) -> A / B inside, C / D outside
  (the photo's A at u 597..698 and C at 698..841 are one channel cut by the zone).
- Tip: rounded dark-red point at y 584 = |dx| floored at 10.5 px.
- Rows: a 463.8-line triangle oscillator (rms 2.6 lines over 4 boundaries x 93 columns).
  - It is reset at the field top (phase -0.580), so the top row (0..229) is a one-way ramp: the green ramp
    extended to shade 2.4.
  - Threshold at the centre 0.386 (green share 38.6 %), bowed up 4.8e-5 per px of |dx|.
- Colour: eight near-linear ramps (family x type), m_ramps.py.
  - Magenta family: lavender->magenta, magenta->pale pink, black->dark green, green->black.
  - Green family: black->dark red->red, green->yellow-green, teal->green, purple->navy.
- Not modelled: capture texture (diagonal chroma fringes, 4.5-line stair-stepped row edges).

## What it does
The photo's mechanism as a patch, every element a parameter:
- |x| ramp + y ramp (the funnel), a channel oscillator with the knee, a zone comparator;
- a reset row oscillator through a bowed threshold;
- shade = distance past the threshold / half-row;
- eight 64-step ramps stored polar (Y, chroma, hue) so the families' hues turn.
The funnel opens, inverts, folds into diamonds, changes pitch / density / green share and weaves; the camera repaints
each cell's gradient (sharp tone) and bends the channels and rows as smooth curves (a separately smoothed copy).

## Elements
| # | Element | Photo | Controls |
|---|---|---|---|
| 1 | Funnel channels | V bands, 0.42 px/line, centre 973, inner knee | K1, P12, S7, K5 flow / slope |
| 2 | Zones | A/B to u = 698, C/D beyond | S9, K5 zone |
| 3 | Rows | 463.8-line triangle, top reset, bowed threshold | K2, K3, K5 roll / split / bow |
| 4 | Cell shading | dark edges, bright middles; one-way top row | S8, K6 |
| 5 | Families | magenta rows / green rows, 4 ramps each | S10, K5 hue, K4 |
| 6 | Tip | rounded dark-red point at y 584 | follows K1 / P12 |

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Channels | channel pitch x1/4 .. x4 (exponential; 512 = the photo's 237.8 px); knee and zone stay in screen units |
| K2 Rows | row density x1/4 .. x4 (exponential; 512 = the photo's 463.8 lines) |
| K3 Split | green share: 0 = all magenta (the reset top row stays green), 395 = the photo, 1023 = all green; the bow fades at the ends (no slivers) |
| K4 Weave | bipolar (+-8 deadband): magenta rows' channels slide one way, green rows' the other, up to half a channel (bricks) |
| K5 Motion | depth of the 8-LFO bank; 0 = still, 358 = default 35 % |
| K6 Camera | square law, default 100 %: luma key replaces each cell's gradient with the camera tone through its own ramp; a smoothed copy bends channel edges (~33 virtual px at a bright peak) and rows (~21 lines) as clean curves; black input = the photo exactly |
| S7 Fold | V (photo) / Diamond (folds again at row 540) |
| S8 Shade | Triangle (photo) / Ramp (one-way sawtooth rows) |
| S9 Zones | Two (photo) / One (the inner A/B pair everywhere) |
| S10 Palette | Photo / Harvest (magenta -> orange / blue, green -> yellow / violet) |
| S11 Source | Video / Osc (drifting triangle lattice, bends 2x) |
| P12 Funnel | channel slope, pivot row 540: 0 % = -0.42 (inverted funnel), 25 % = columns, 50 % = the photo 0.422, 100 % = 1.3 |

## Motion
Eight parabolic-sine LFOs (phase = field count x increment, 16-bit), scaled by K5. Phases start at 0, so the first
frame is the photo. Periods at 59.94 Hz; spans at K5 100 % (linear, 35 % at the default).

| LFO | Increment | Period | Span |
|---|---|---|---|
| hue (families opposite) | 32 | 34.2 s | +-39 deg |
| row roll | 44 | 24.9 s | +-1.0 row phase |
| channel flow | 52 | 21.0 s | +-2 channels |
| split (K3) | 68 | 16.1 s | +-256 counts |
| slope (P12) | 76 | 14.4 s | +-96 counts |
| zone radius | 92 | 11.9 s | +-1 octave |
| weave (K4) | 116 | 9.4 s | +-256 counts |
| bow | 124 | 8.8 s | x(1 +- 4) |

Zone snap: when the zone boundary falls within 3/32 of a channel's edge, that sliver takes its neighbour's zone (per
row family, latched from the field's first zone step, acting within 256 / 128 / 64 / 32 px of the boundary by K1's
quarter); the boundary steps by up to 3/32 of a channel when the zone LFO crosses that mark.

## Video
- Luma path: (Y >> 2) - 16, summed over 8-px cells.
- Tone L (sharp): per-cell vertical slew 1/4 per line (cell store 256 x 16), horizontal slew 1/8 per pixel.
- Key: kk = min(K6^2, 4 L) >> 2; the tone is written positive in every cell by a per-ramp polarity bit.
- Bend Lb (smooth): a second per-cell state slewed at 1/16 per line (bend store 256 x 16, read 32 px ahead, held
  past the line's end), one horizontal pole 1/32 per pixel; Lbg = Lb K6^2 >> 8.
- Bends: u + 2.5 Lbg (Q4 px), row phase + 448 Lbg (Q20); Osc gets 2x. Per-line bend change <= 1.9 px on bear.png;
  traced channel edges step <= 2 px line to line (720p). The first build fed tone and bend from one 8-px signal and
  the channel edges tore (5 px steps); that is the reason for the split.
- Alignment: tone within a few px; the bend lags ~15 source lines vertically (15 virtual lines at 1080p, 23 at
  720p, ~67 on an NTSC field), centred horizontally.

## Engine
- Vblank sequencer: glide 1/8 per field (+-2 deadband, rail snap), the LFO bank, nine per-field products on one
  16 x 16 serial multiplier.
- Line engine: next line's y term U0 +- |vy - 540| |s| (13-step serial product); the row phase steps per line.
- 27-stage pixel path:
  - |x - 973| (tip floor, left / right gains) -> u (+ camera bend) -> knee ROM 1024 x 16;
  - zone d = upx - Z - 1 (sign = zone, sign-run = snap window);
  - row fold, bowed threshold, top-row test -> family, distance -> shade = d / T (256-entry 1/T ROM);
  - channel phase (g >> 4) K12 + flow +- weave -> zone snap -> type; camera key lerp;
  - 2 x 2 dither -> ramp ROM 512 x 24 -> hue + family offset -> cos / sin ROM -> chroma (C cos + 2) >> 2.
- Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two 8-sums, block-RAM rings, blanking resync),
  luma [1 2 1] and x13/16, blanking gate.
- Generated avid; syncs through a block-RAM ring; virtual 1080-line coordinates; processing_delay_clks = 33.

## Status
| Config | Router | Seed | Post-route Fmax |
|---|---|---|---|
| HD Analog | router2 | 3 | 86.29 MHz |
| SD Analog | router2 | 1 | 73.93 MHz |
| HD HDMI | router2 | 40 (installed after the build; the builder's seed 1 gave 79.35) | 82.93 MHz |
| SD HDMI | router2 | 2 | 76.05 MHz |
| HD Dual | router1 | 9 (installed after the build; the builder's router2 seed 1 gave 75.67) | 92.23 MHz |
| SD Dual | router2 | 1 | 76.61 MHz |

- Resources: 6884-6911 / 7680 LC (90 %), 15 / 32 EBR; iceunpack OK x6.
- **HD HDMI placement (orchestrator, after the build).** The shipped HD HDMI bitstream is router2 seed 40
  (82.93 MHz; encoder HSYNC-to-clock +0.95 ns, data <= -0.77 ns), installed with
  `.heirloom_work/skew_tools/install.sh motley router2 40 hd_hdmi`. The builder's own placement (router2 seed 1,
  79.35 MHz) sat at +0.32 ns. No placement of 74 routed (router1 + router2, seeds 1-40) fell inside the usual
  +1.0..+2.3 ns window; seed 40 is the nearest with all data bits on one side. A plain rebuild gives seed 1 again:
  re-run the install line. If HD HDMI shows thin full-width colour lines, screen more seeds
  (`.setwave3_work/xscreen.sh motley 41 100`). Screen data: .heirloom_work/rb_motley/skew/.
- HD Analog seed 1 missed (73.92 MHz on the glide's register-mux path z_gc -> s_gr, seed 2 stalled); HD Dual was thin
  from the builder (+1.4 MHz), so the shipped HD Dual bitstream is router1 seed 9 from the placement screen (92.23 MHz):
  `.heirloom_work/skew_tools/install.sh motley router1 9 hd_dual` after any rebuild. Rebuild: .heirloom_work/vid/build_queue.sh motley -> out/rev_b/ron/heirloom/motley.vmprog
- GHDL vs imodel.py: 0 pixels differ (720p dec 1: defaults, K5 0, P12 0 / 100, LFO bank at 10 s (snap active) /
  30 s; S7-S10 dec 2; NTSC). Osc / camera alignment is not modelled.

## Deviations / cuts
- Capture texture not reproduced: diagonal chroma fringes, stair-stepped row edges, left/right bow asymmetry.
- Precision trimmed to fit (first RTL estimate 8020 LC): chroma 6-bit radius x 7-bit cos/sin (model vs photo
  6.09 against 6.03), shade scale 10 bits, channel gain 12 bits, key 6 bits. Osc bends 2x (was 2.5x).
- K3 at 0 keeps the reset top row green (as the photo's top row is built).
- K6 25 % is faint (square law: key <= 6 %, bends ~2 px).
- The bend lags ~15 source lines; its vertical extent is in source lines, so SD bends are ~4x softer vertically
  (720p 1.5x). After a running switch to a narrower video mode, the last 32 px of each line can use stale bend values
  until the program is reloaded.
- SD: the centre 1440 virtual px at the correct aspect (outermost channels cut); 720p = 1080p apart from the bend's
  vertical softness; 1080i fields each draw the whole picture.
