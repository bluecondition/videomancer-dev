SHADOWBOX (Patchbay)
v0.1.0 built 2026-12-05, not flashed.

The camera rebuilt as a stack of cut-paper sheets in a deep frame. Each sheet casts a soft shadow on the sheets
below it, away from a lamp that swings slowly across the top of the frame.

THE PATCH
  camera luma -> 8-px cell averager -> vertical slew pair (K5) -> auto-range (field min / max counts, engine)
  -> gain (camera x GC + hills x GH, K6) -> torn-edge noise (S9) -> horizontal slew pair (K5) -> tone line RAM
  -> per-pixel interpolation -> comparator bank (K1: 2 .. 8 sheets, 1/32-level dithered edge)
  -> shadow line buffer (running max carried down from the line above, offset by the lamp angle, blurred by K3,
     shortened per line by P12) -> lit-edge counter -> keyline (S10) -> paper palette (K4) or back-light ramp (S8)
  -> shade x fall-off x fibre grain -> output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4, 13/16)
  -> blanking gate.
  Paper hills (7 drifting ridges, sun) and the Osc picture (sun, moon, sea swell) enter at the gain stage.

WHAT IT DRAWS
  Defaults with a camera: the subject as six flat sheets of Dusk paper. Cream is nearest, navy is deepest. Every
  sheet throws a cast shadow, dark at the cut and fading out, down and to the right. The far edge catches the lamp,
  fine grain covers the paper, and a soft fall-off darkens the frame away from the lamp.
  Defaults with no signal (black input): the paper hills, six ridges of torn-paper landscape under a cut-out sun.
  The lamp swings about +-60 degrees across the top (one sweep in about 15-20 s at the default), so every shadow
  sweeps with it. The hills drift slowly.

CONTROLS
  K1  Sheets   comparator bank: 2 .. 8 sheets (stepped, hysteresis with end exceptions), default 6
  K2  Lamp     lamp LFO: bipolar swing speed with a centre deadband (centre = still, upper left); default slow
  K3  Soft     shadow kernel: hard cut-out shadow (0 %) to a wide, light penumbra (100 %)
  K4  Paper    palette ROM: Dusk, Forest, Kraft, Pop, White, Night, Print, Pastel (with S8 Back: the lamp colour)
  K5  Smooth   cell slews: low keeps fur and hair as cut detail, high leaves big plain shapes
  K6  Camera   gain stage: paper hills alone (0 %) -> subject sinking into the hills (50 %) -> subject alone (100 %)
  S7  Order    comparator order: Light near / Dark near (which end of the tone scale is the top sheet)
  S8  Lamp     palette / shade: Front (paper lit from the front) / Back (a lightbox: sheets as filters on a lamp)
  S9  Edge     noise source: Cut / Torn (a ragged deckle on every edge)
  S10 Keyline  edge detector: Off / On (a thin dark ink line on every sheet edge, a linocut look)
  S11 Source   gain stage input: Video / Osc (sun and moon over a sea swell replaces the camera; K6 stays live)
  P12 Depth    shadow engine: 0 % flat poster (no shadows, no lit edges) -> 100 % deep box (long shadows,
               thick lit edges, strong fall-off). Headline control.

VIDEO
  The camera is used only as a tone field. Its luma is averaged into 8-px cells, slewed vertically and
  horizontally, auto-ranged to the field's min / max, and cut into sheets. No input pixel, luma or tint
  reaches the output; every output colour comes from the paper palette.
  With no signal the auto-range collapses and the paper hills show. S11 Osc replaces the camera with a slow
  oscillator picture (two cut discs over a sine swell) at full weight.
  Dark stimuli (stim_bear_black_c / _d, 58 / 74 % pure black): all 6 sheets in use. Level shares, navy first:
  c 0.68 0.06 0.04 0.05 0.08 0.09; d 0.76 0.04 0.03 0.03 0.03 0.11.
  bear.png and selfie.jpg also use 6 of 6 sheets. .rd_work/bear1080.png is used only for the hero comparison
  (hero_cmp.png, against c_shadowbox_hero.png).

ENGINE
  - Per field: kikuchi's micro-engine (37-bit ACC, 256 x 32 register file in EBR, 18 x 18 serial multiplier),
    started at every vblank zone, about 12,900 clocks. It runs the knob glides, auto-range limits, lamp LFO
    (sin / cos), shadow offset per line (tan), height loss per line, shade gain, lit rows, fall-off plane,
    hill phases and disc positions.
  - Per line: dithered shadow offset and loss, fall-off start.
  - Per 8-px cell: the source path (slews, gain, hills / Osc, noise) writes one tone per cell. A first-line store
    gives the first generated line the previous field's first line.
  - Per pixel: tone interpolation, comparator, shadow running max (2048 x 16 line buffer), lit code, keyline,
    palette, shade, fall-off and grain.
  - Latency 24 clocks in all modes. Generated avid (encoder parity), blanking gate, virtual-1080 geometry.

STATUS
  Router: router1, seed 1 on every config (no seed other than 1). router2 stalled (overused = 2) or missed
  timing on HD Analog and HD HDMI.
  Netlist: dupin reports 0 CARRY I0==I1 and 0 LUTs with duplicate inputs. Earlier netlists had LUTs with one net
  on two inputs, and router1 hung on HD HDMI on them. Those sites were rewritten as tables or offset-binary
  unsigned arithmetic (fibre grain, the slew multiply, Torn noise, the brightness factor), with the same results.
  Results per config (router1, seed 1, post-route Fmax, packed LC / 7680, EBR / 32), build 2026-12-05 16:10:
    HD Analog  76.02 MHz  7,033 LC  24 EBR
    HD HDMI    86.15 MHz  7,035 LC  24 EBR
    HD Dual    81.34 MHz  7,036 LC  24 EBR
    SD Analog  75.35 MHz  7,028 LC  24 EBR
    SD HDMI    81.76 MHz  7,054 LC  24 EBR
    SD Dual    79.28 MHz  7,036 LC  24 EBR
  All six .bin files pass iceunpack. HD Analog has the thinnest margin (+1.8 MHz).
  vmprog: out/rev_b/ron/patchbay/shadowbox.vmprog
  Rebuild: NEXTPNR_ROUTER="--router router1" ./build_set.sh patchbay shadowbox
  First standalone synthesis of the engine core (v1, before the engine rewrite): 8,635 LUT, ~4,708 FF, 20 EBR,
  about 13,400 packed LC.
  Model vs RTL (imodel.py): 0 px differ at 720p60 dec 1 for black input, Osc, selfie, bear, bear with S9 Torn and
  bear1080, and at 1080p2997 dec 1 for black input. The black-input 720p sim was rerun on the final RTL (0 px);
  the other renders come from the RTL before the duplicate-input rewrites, which compute the same values.
  Sim-only effect: the 720p stimulus's 8-line vblank ends before the engine latches the fall-off origin, so the
  model uses the previous field's value there. On hardware the engine finishes inside the vblank.
  thincheck: 0 failing (longest 1-row run 16 px). scan.py: # 0 files, 0 sites.

CUT / DEVIATIONS
  - Back light: the soft-edged deep sheets are cut (the dimming is kept).
  - Edge anti-aliasing is a dithered 1/32-level ramp, not a palette blend. Shadow offset and loss use a
    per-line dithered integer.
  - S10 Keyline replaces the concept's View Still / Sway.
  - Osc: one moon plus the sun over a sea swell.
  - K5 steps in mantissa steps. The sea comes from a single ROM profile. The keyline uses a vertical test only.
  - Shadow length runs 0 .. 36 virtual px per sheet (spec: 0 .. 24), to match the concept's ~14 px bands at the
    default depth.
  - Shade is a ramp from the cut: dark core, then a fade (gain 8 / (0.03 + 0.45 soft^2), capped at 40/64).
  - Torn noise is +-0.19 of a level: a ragged edge without confetti in flat sheets.
  - The picture runs one line behind the source. The first line comes from a first-line store, so it shows the
    previous field's first line.
  - Hills are computed at cell resolution with soft 16-line edges.
  - SD: the centre 4:3 of the virtual frame, so the hills' sun sits at the right edge, partly cut. Each interlaced
    field draws the whole picture (field_n is not used).
  - 720p: the same picture as 1080p. Grain and the edge dither are at real-pixel scale.
  - Fit: 7,028 .. 7,054 LC (budget ~7,100) and 24 EBR (budget 24). There is no headroom for more features.
  - In the sims the first ~4 px at the left edge are black. The generated avid starts a few clocks after the
    source's (the encoder-parity rule).

## Status

- HD HDMI re-placed for the encoder pin skew: router1 seed 29 (HSYNC +1.27 ns, data <= -0.83 ns, 80.98 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh shadowbox router1 29 hd_hdmi. Screen data: .heirloom_work/rb_shadowbox/skew/.
