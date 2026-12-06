# Motley — a harlequin funnel of V channels and graded magenta and green rows

**Status (2026-12-05):** v0.2.0, Heirloom photo set 2 pilot 2; camera rework: the camera now only bends the
drawing and the picture itself is never shown (v0.1.0, 2026-12-04, repainted each cell's gradient with the camera
tone). Timing-closed on all six configs (router1; seeds in the Status table), never flashed. GHDL render = integer
model bit-exactly, with black input and with the test picture; model vs photo mean |RGB| 6.1.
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
The funnel opens, inverts, folds into diamonds, changes pitch / density / green share and weaves; the camera bends the
channels and rows and swells the magenta rows (geometry only: one smoothed per-cell signal, no camera tone).

## Elements
| # | Element | Photo | Controls |
|---|---|---|---|
| 1 | Funnel channels | V bands, 0.42 px/line, centre 973, inner knee | K1, P12, S7, K5 flow / slope, K6 bend |
| 2 | Zones | A/B to u = 698, C/D beyond | S9, K5 zone |
| 3 | Rows | 463.8-line triangle, top reset, bowed threshold | K2, K3, K5 roll / split / bow, K6 bend + swell |
| 4 | Cell shading | dark edges, bright middles; one-way top row | S8 |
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
| K6 Camera | linear, default 100 %: geometry only (no camera value reaches a colour, shade or ramp index). Dark parts of the picture (against the field's mean) bend the channel edges sideways (peak 19 / 37 / 74 virtual px at 25 / 50 / 100 %), push the rows down (20 / 41 / 81 lines) and swell the magenta rows into the green ones (up to 30 lines; a green row keeps at least half its height); black input = the photo exactly |
| S7 Fold | V (photo) / Diamond (folds again at row 540) |
| S8 Shade | Triangle (photo) / Ramp (one-way sawtooth rows) |
| S9 Zones | Two (photo) / One (the inner A/B pair everywhere) |
| S10 Palette | Photo / Harvest (magenta -> orange / blue, green -> yellow / violet) |
| S11 Source | Video / Osc (drifting triangle lattice through the same bend path) |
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
The camera only moves geometry. No camera value reaches a colour, a shade or a ramp index, so the picture itself
never shows, and a black input gives the v0.1.0 frame bit for bit. The rows are graded ramps, so a bent row carries
its own gradient with it: the bend can look like soft shading, but it is the drawing's ramp, displaced.
- Luma (Y >> 2) - 16 summed over 8-px cells; one cell update every 8 clocks.
- Per cell: A (Q4) += (2 sum - A) >> BV, a vertical one-pole of 1/32 per line (1080p), 1/16 (720p, 1080i, 480p,
  576p), 1/8 (480i, 576i); d = (A >> 4) - level, level = the field before's mean x 19/16, clipped +-15 (black input:
  d = 0). B (block RAM 256 x 8) slews toward +-(|d| x K6/4 >> 5), dark cells positive: up 8 a line, down 1 (1080p,
  720p, 576p), 2 (1080i, 480p), 3 (576i), 4 (480i) a line (the fall is the row fold limit).
- Pixel side: B of the line above read 4 cells ahead (8 at 1080); one horizontal pole 1/32 per px (1/64 at 1080),
  each step clipped so a channel edge moves at most 0.63 of its own slope (0.31 at SD): no folds; held over the
  line's last pixels, reloaded in the blanking.
- Bends: channels u - 5/16 hb (<= 74 virtual px); rows: phase + 24 hb x 2^(K2 octave) (<= 81 lines at any K2);
  swell: the magenta threshold drops by 9 hb x 2^(K2 octave) / 2048 (2^11 steps), at most half the plain threshold,
  swollen magenta distances capped at the plain row's largest (no new ramp steps); the top row keeps its threshold.
- Alignment (dark rectangle): within 17 virtual px horizontally at HD (the read-ahead), ~27 px right at SD; onset
  7-10 lines below a top edge at HD (31 at SD); release ~115-122 lines below a bottom edge.
- bear.png, 720p, K6 25 / 50 / 100 %: 86 / 92 / 95 % of pixels changed; no new inks; no folds outside the funnel tip
  (9-18 px there at 50 / 100 %); channel-edge steps 99.9 % <= 3 px a line (maximum 5-11 px; the black frame's own
  maximum is 8-11); no thin strips at 720p, one 22-px sliver at the tip at 1080p 100 %. Osc: 96 % changed.
- On bear.png at 100 % the top edge of the upper magenta band rises into one broad dome over the head, with
  shoulders where the ears are, and the lower band dips under the muzzle. At 50 % it is a gentle bulge of the band.

## Engine
- Vblank sequencer: glide 1/8 per field (+-2 deadband, rail snap), the LFO bank, nine per-field products on one
  16 x 16 serial multiplier.
- Line engine: next line's y term U0 +- |vy - 540| |s| (13-step serial product); the row phase steps per line.
- 25-stage pixel path:
  - |x - 973| (tip floor, left / right gains) -> u (+ camera bend) -> knee ROM 1024 x 16;
  - zone d = upx - Z - 1 (sign = zone, sign-run = snap window);
  - row fold (+ camera row push), bowed threshold (+ swell, capped magenta distance), top-row test -> family,
    distance -> shade = d / T (256-entry 1/T ROM);
  - channel phase (g >> 4) K12 + flow +- weave -> zone snap -> type;
  - 2 x 2 dither -> ramp ROM 512 x 24 -> hue + family offset -> cos / sin ROM -> chroma (C cos + 2) >> 2.
- Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two 8-sums, block-RAM rings, blanking resync),
  luma [1 2 1] and x13/16, blanking gate.
- Camera cell engine: 8-px cells, one update every 8 clocks, A store 256 x 12 and B store 256 x 8 (block RAM; B's
  one read port time-shared between the update and the pixel stream).
- Generated avid; syncs through a block-RAM ring; virtual 1080-line coordinates; processing_delay_clks = 31.

## Status
v0.2.0, router1, 2026-12-05 (`.heirloom_work/vid/build_queue.sh motley` with NEXTPNR_ROUTER="--router router1"):

| Config | Router | Seed | Post-route Fmax |
|---|---|---|---|
| HD Analog | router1 | 11 (installed after the build; the builder's seed 1 also gave 80.66) | 80.66 MHz |
| SD Analog | router1 | 1 | 76.93 MHz |
| HD HDMI | router2 | 15 (installed after the build; the builder's router1 seed 1 gave 79.85) | 76.45 MHz |
| SD HDMI | router1 | 1 | 82.29 MHz |
| HD Dual | router1 | 1 | 82.29 MHz |
| SD Dual | router1 | 1 | 81.21 MHz |

- Resources: 6922-6934 / 7680 LC (90 %; v0.1.0 was 6884-6911), 15 / 32 EBR; iceunpack OK x6. scan.py: # 0 files,
  0 sites. dupin: 0 adder cells with a repeated input (one LUT with a repeated input in o_slope, as in v0.1.0).
- out/rev_b/ron/heirloom/motley.vmprog.
- **HD placements (orchestrator, after the build).** Screen of 80 HD HDMI routes (69 timing-clean), 16 HD Analog
  and 12 HD Dual: .heirloom_work/rb_motley/skew/. The v0.1.0 installs (HD HDMI router2 seed 40, HD Dual router1
  seed 9) were for the old netlist and no longer apply.
  - HD HDMI ships router2 seed 15 (76.45 MHz; encoder HSYNC-to-clock +1.28 ns, data <= -0.98 ns), the only placement
    inside the usual +1.0..+2.3 ns window (v0.1.0 had none). Its timing margin is 2.2 MHz. The builder's router1
    seed 1 (79.85 MHz) sat at -1.26 ns; it is packed as a spare to try if HD HDMI misbehaves:
    .heirloom_work/rb_motley/skew/motley_v020_spare_hd_hdmi_router1_s1.vmprog.
  - HD Analog ships router1 seed 11 (80.66 MHz; HDMI-side HSYNC -0.90 ns, data <= -1.97 ns); seed 1 had only
    -0.43 ns of data margin.
  - HD Dual keeps the builder's seed 1 (HDMI-side HSYNC -1.41 ns, data <= -1.09 ns).
  - A plain rebuild gives seed 1 again: re-run `.heirloom_work/skew_tools/install.sh motley router2 15 hd_hdmi` and
    `.heirloom_work/skew_tools/install.sh motley router1 11 hd_analog`.
- GHDL vs imodel.py, 0 pixels differ (720p dec 1): default with black input; bear.png at K6 25 / 50 / 100 %; Osc;
  S7-S10, K2 0 / 1023 and K3 0 / 1023 with the bear; K5 100 % at 30 s with the bear; NTSC dec 1 and 1080i dec 2
  with the bear, both fields. K1, K4 and P12 with the bear are checked in the model only; no GHDL frame at 1080p.
- Regression: the black-input frames equal v0.1.0, 0 px (720p and 1080p, 12 cases each; NTSC default).
- History: v0.1.0 (2026-12-04, router2) replaced each cell's gradient with the camera tone through the cell's own
  ramp and bent the edges with a smoothed copy; its vmprog is kept in .heirloom_work/p4/v010_vmprogs/. v0.2.0
  (2026-12-05) removes the tone: the camera bends channels and rows and swells the magenta rows.

## Deviations / cuts
- Capture texture not reproduced: diagonal chroma fringes, stair-stepped row edges, left/right bow asymmetry.
- Precision trimmed to fit (first RTL estimate 8020 LC): chroma 6-bit radius x 7-bit cos/sin (model vs photo
  6.09 against 6.03), shade scale 10 bits, channel gain 12 bits.
- K3 at 0 keeps the reset top row green (as the photo's top row is built).
- The camera's release lags: a bend fades over ~115-122 virtual lines below the bottom edge of a dark area (B's
  fall per line is the row fold limit); the onset is within 10 lines at HD. Head-sized shapes read as soft domes
  (the fold guard spreads a side edge over ~70-100 px), so the subject's outline is only roughly traceable at
  100 % and not at 50 %.
- Channel-width (duty) modulation by the camera was tried and dropped: edges stepped 13-22 px a line and it made
  specks.
- SD: the centre 1440 virtual px at the correct aspect (outermost channels cut); camera bends half as steep
  horizontally (~27 px late), 16-px cells, 31-line onset; NTSC shows up to 163 px of a one-step-deeper ramp ink at
  K6 100 %. 720p = 1080p (camera cells 12 virtual px instead of 8). 1080i fields each draw the whole picture.

## v0.2.1: stock LZX SDK rebuild (2026-12-05)

- Latency 31 -> 32 clocks: 1 IO-align pad stage after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 77.50 / 79.10 / 78.84 / 80.85 MHz (analog / HDMI / dual / standalone), max 6,847 LC. Not yet flashed on the new core.
