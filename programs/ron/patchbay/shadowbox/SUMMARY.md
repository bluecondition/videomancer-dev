SHADOWBOX (Patchbay)
v1.1.0, 2026-12-31 (approved changes of the published-set review)
  - Shadows in Back (S8, the lightbox): stage 12 halves the shade there instead of leaving it out, so K3 Soft and
    P12 Depth work in Back too. The lit cut edge stays off in Back.
  - Dim pictures: the dark floor taken off the camera's luma was a fixed 64 of 255. It is now c_fl (OUT 19), from the
    microprogram: 64 while the picture's top stands 40 codes or more above it, gliding down to 16 as the whole
    picture gets dim (half a code a field, never while the auto-range is still opening; back up one code a field;
    LO and HI move with it). Normal pictures keep the published cut bit for bit. The street clip at 30 % brightness:
    floor 33, camera at full weight; at 15 %: floor 16, camera at full weight. Black or a flat card: the hills.
  - K2 is now Swing, 0 .. 100 %: speed = K2 / 2 where |K2 - 512| was used, same curve; under 5 % the lamp's phase
    eases to 0 the short way round, so it rests at the upper left. Converted: 659 -> 294, 743 -> 462, 820 -> 616.
  - K1 Sheets: the label-index decode holds only until the knob has first been at 7 or above (s_k1live).
  - Same speed in every format: 1080p30 is unchanged. IN 6 is now s_spd, the eighths of a 1080p30 step per field; SCL
    scales the lamp's and the discs' steps, the hills' offsets count eighths (Q8.11).
  - Timing: the fall-off value is registered one stage ahead of the brightness sum (p12_flu; W0 starts one pixel
    ahead to match, so the picture is the same).
  - Numbers: 6,745 cells, 24 block RAMs, HD Analog 87.0 / 79.6 / 81.2 MHz (seeds 1 / 2 / 3), HD Dual 79.5 / 84.9 MHz
    (seeds 1 / 2). 800 of 1,024 program words. At 1080p30 power-up and every preset are d = 0.00 against
    v1.0.0, except Lightbox (8.7: its new shadows). Nothing left out.

v0.1.1 built 2026-12-05 (defaults captured from Ron's hardware, K1 label-index fix), not flashed with these
defaults. v0.1.0 (same day) was flashed by Ron; he dialled in the look these defaults now hold.

CHANGES
  v0.1.1 (2026-12-05, orchestrator):
  - Defaults from the hardware: K1 Sheets 8, K2 Lamp 659, K3 Soft 0, K4 Dusk, K5 Smooth 1023, K6 100 %, all
    switches off, P12 Depth 364. Read with capture_preset's raw read while the device ran Shadowbox; the write was
    transcribed by hand because the device had moved on to another program before the guarded write.
  - The six presets are pinned to the v0.1.0 defaults wherever they omitted a knob whose default changed, so their
    looks are unchanged. A name-only "Init" preset (7th) follows the defaults.
  - K1 Sheets: a register value under 7 is taken as the label INDEX. At program load the firmware writes a labelled
    default as its index (memory labelled-default-index-trap), and the v0.1.0 zone decode read index 4 ("6") as
    zone 0, so v0.1.0 opened with 2 sheets, not 6. Power-up sheet count 8. K4 needs no fix (Dusk = index 0).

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
  Defaults with a camera: the subject as eight flat sheets of Dusk paper, with hard-edged shadows (Soft 0). Cream is nearest, navy is deepest. Every
  sheet throws a cast shadow, dark at the cut and fading out, down and to the right. The far edge catches the lamp,
  fine grain covers the paper, and a soft fall-off darkens the frame away from the lamp.
  Defaults with no signal (black input): the paper hills, eight sheets of landscape under a cut-out sun.
  The lamp swings about +-60 degrees across the top (one sweep in about 15-20 s at the default), so every shadow
  sweeps with it. The hills drift slowly.

CONTROLS
  K1  Sheets   comparator bank: 2 .. 8 sheets (stepped, hysteresis with end exceptions), default 8
  K2  Swing    lamp LFO: swing speed, 0 (rests at the upper left) .. fast; default slow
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
  Router: router1; v0.1.1 HD Analog needed seed 2, every other config seed 1. router2 stalled (overused = 2) or missed
  timing on HD Analog and HD HDMI.
  Netlist: dupin reports 0 CARRY I0==I1 and 0 LUTs with duplicate inputs. Earlier netlists had LUTs with one net
  on two inputs, and router1 hung on HD HDMI on them. Those sites were rewritten as tables or offset-binary
  unsigned arithmetic (fibre grain, the slew multiply, Torn noise, the brightness factor), with the same results.
  Results per config (v0.1.1, router1, post-route Fmax, packed LC / 7680, EBR / 32), build 2026-12-05 17:04:
    HD Analog  80.97 MHz  7,045 LC  24 EBR   (seed 2: seed 1 missed)
    HD HDMI    82.42 MHz  7,044 LC  24 EBR   (seed 1; see the pin-skew note below)
    HD Dual    79.04 MHz  7,052 LC  24 EBR   (seed 1)
    SD Analog  81.71 MHz  7,047 LC  24 EBR   (seed 1)
    SD HDMI    72.29 MHz  7,039 LC  24 EBR   (seed 1; SD Fmin 27 MHz)
    SD Dual    77.71 MHz  7,066 LC  24 EBR   (seed 1)
  v0.1.0 (router1 seed 1 x 6): HD Analog 76.02, HD HDMI 86.15, HD Dual 81.34, SD 75.35 / 81.76 / 79.28 MHz.
  All six .bin files pass iceunpack.
  vmprog: out/rev_b/ron/patchbay/shadowbox.vmprog
  Rebuild: NEXTPNR_ROUTER="--router router1" ./build_set.sh patchbay shadowbox (the builder retries seeds)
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


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 87.00, SD Analog 84.81, HD HDMI 81.79, SD HDMI 85.59, HD Dual 79.50, SD Dual 80.21, HD Standalone 81.89, SD Standalone 78.51; HD HDMI HSYNC -2.42 ns.

## Status

- HD HDMI re-placed for the encoder pin skew: router1 seed 37 (HSYNC +1.08 ns, data <= -1.06 ns, 83.33 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh shadowbox router1 37 hd_hdmi. Screen data: .heirloom_work/rb_shadowbox/skew/.
