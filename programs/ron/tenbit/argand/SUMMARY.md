# Argand: a moving rational function in domain colouring, a twelve-colour checker spiralling into every zero

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **K6 Camera prints from the bottom** (argand.vhd p_ctrl, s_g19 / s_gq): the gain is 0 while K6 is under 8 (the clean pattern), then
  20 + 19 K6 / 256 = 20 .. 95. At 20 plain white reaches the first tone step, so the brightest parts print as soon as K6 leaves 0. The top (95) is
  the old one: default and presets are unchanged. It was 3 K6 / 32, which reached the first step only at K6 200.
- **K3 Grid works in Phase** (p_col, C7: v_ad): with S10 Flat the sectors carry the rings as a soft shade, a triangle of four tones over two
  rings (81 .. 100 % of the colour), wide at 0 % and fine at 100 %. The bit it comes from also carries the camera's level, so in Enamel a level more
  shows even where the hue repeats. lv_f0 (p_fe, slot 15 c3) follows the sector spacing alone in Phase: the dots stay small at every K3.
- **K5 Zoom dives into one vortex** (p_fe): above 50 % the view glides onto the zero in term slot 4 (valid in all eight Modes). Its place before
  the zoom (fe_v4x / fe_v4y) x w (slot 15, products c4 and c5) comes off every term's X and Y before the zoom (fe_c = 1 of p4 / p7) in the next field;
  w = 1 - ((1023 - K5) / 512)^2 (c3), so that vortex moves straight to the middle and never outward first. K5 up to 50 % is unchanged.
  With P12 at 0 the zeros sit together and the whole cluster fills the screen (the README says so).
- **Knob bottom**: K1 reads its eight zones only. The default is the first choice, so the label index 0 and the position 0 are the same Mode; raw 1..7 is
  Roots now (3 gave Lattice in the first fields after load).
- **Top edge** (p_src, s_top): on the field's first line the camera cells take the line's own value.
- **Outer columns** (p_col C12, p_out): the first and the last pixel are their own neighbours in the [1 2 1]; they were a quarter too dark.
- **Same speed in every format** (f_espd, s_espd): the motion clock fe_T counts eighths of the 1080p30 step (4 at 60 fields, 5 at 50, 8 at 30, 10 at
  24 / 25), 19 bits; the angle is w x T modulo 2^19, its top three bits through the multiplier's start value. The hue and the Osc's rings the same way.
  1080p30 is bit for bit the old one.
- Old against new at 1080p30 on black: power-up and every preset d 0.07 .. 0.11 (the outer columns), Phase Eyes d 41 (its soft rings). 720p60 after 60
  fields is the old picture after 30 (d 0.08). Two stills with different bottoms: no row of the top differs.
- Size 6,752 cells, 25 RAM. HD Analog 90.6 MHz on seed 41, 89.9 on seed 1. Latency check PASS, 40.
- Build (stock LZX flow on core 1.0.3, seed 41, 8 of 8): MHz HD Analog 90.62, SD Analog 81.43, HD HDMI 88.10, SD HDMI 87.05, HD Dual 87.68, SD Dual 82.68, HD Standalone 83.23, SD Standalone 85.65; HD HDMI HSYNC -0.88 ns.

**v0.1.0 built 2026-12-06, not flashed.** Tenbit, concept round 4 (Ron approved it from the concept renders).
Mathematicians draw a complex function f by colouring each point by the angle and size of f there. Argand does that
live for a rational function whose zeros and poles wander. The result is a checker of curved squares in twelve
colours that spirals forever into every zero; the squares stay square however hard they bend (the map is
conformal), so the whole screen flows like silk. Presets are hand-written placeholders (Init, One Vortex, Scattered,
Flower, Galaxy, Enamel Lattice, Phase Eyes).

## The machine

It works out log f(z) of a rational function over the whole screen, every field:

    f(z) = prod (z - a_k) / prod (z - b_k)^s,   log f = sum log|z - a_k| - s sum log|z - b_k| + i (sum arg - sum arg)

At every 8th pixel of every 8th line (240 x 135 samples at 1080) one log-domain polar converter turns each term
z - z_k into (log2|w|, arg w), one term per two clocks, ten terms per sample. The sums give the ring coordinate
u = Grid x log2|f| and the sector coordinate v = 12 (arg f + Twist ln|f|) / 2 pi + hue. The pixels in between are
filled in with adders only (a vertical lerp per column, a DDA across each 8-px span; the differences wrap, so the
branch cuts interpolate straight across). Every pixel then picks one of twelve sector colours and a ring parity,
draws a keyline where u or v is close to a whole number, and fades into a dark pupil where the tiles get smaller
than a few pixels (the Nyquist fade). The picture is worked out afresh every field; only the term positions, the
knob glides and the camera cells carry over.

## What it draws

- **Default (Roots, Spread 60 %, Twist +0.35, Dusk):** six pinwheels (the zeros) and two counter-wound vortices (the
  poles) scattered round the centre, in indigo, rose, amber, cream and teal tiles with dark keylines. Each pinwheel
  is a staircase of shrinking squares that closes in a small dark pupil.
- **Motion:** every zero and pole runs its own small orbit at unrelated rates and the colours turn slowly (one turn
  of the twelve sectors in about 3 minutes), so the pinwheels drift and the grid streams between them. No control stops
  it.
- **P12 Spread** is the climax control: 0 % merges every zero at the centre (one clean vortex with four colour arms),
  100 % flings them across the whole screen.

## Controls

| Control | Does |
|---|---|
| K1 Mode | Roots (6 zeros, 2 poles; default), Dipoles (4 zero-pole pairs + 2 zeros), Mobius (1 zero, 1 pole: two eyes), Lattice (6 zeros on a grid, 4 poles between), Flower (6 zeros on a ring round a triple pole), Blaschke (5 zeros inside a circle, 4 poles at their mirror images), Swarm (6 zeros, 4 poles, hashed scatter), Galaxy (zeros along one spiral arm, poles along the other). 8-way stepped, end exceptions on the hysteresis, label-index default decode |
| K2 Poles | pole weight s = 0 .. 3 on the poles' log magnitude only (1.0 at 50 %, the default): shallow dimples with no rings .. deep wells of tight rings. The colours never tear |
| K3 Grid | ring spacing x0.25 .. x4 (exponential): a few broad bands .. a fine lattice of small squares |
| K4 Twist | bipolar (+-8 deadband): straight rays and round rings at the centre, spirals winding either way; default +0.35 |
| K5 Zoom | x0.25 .. x8 (exponential): the arrangement small in the middle .. one vortex filling the screen; above 50 % the view glides onto one zero |
| K6 Camera | camera levels added (0 % = the clean formula; just above it the brightest parts print; 100 %, the default, prints the subject into the checker) |
| S7 Draw | Colour / Ink: the grid alone, dark lines on paper (with Shade: the ink tone follows the camera level) |
| S8 Grid | Checker / Phase: no ring lines, twelve broad sectors with the rings as a soft shade |
| S9 Palette | Dusk / Enamel (navy, teal, cream, coral, plum and gold, twice round) |
| S10 Depth | Flat / Shade: every ring ramps darker toward its zero, so each vortex is a staircase going down |
| S11 Source | Video / Osc: slow drifting rings into the camera input, so waves of flipped tiles roll across |
| P12 Spread | 0 % = one vortex .. 100 % = the zeros spread across the screen; default 60 % |

## Video

The camera is a watermark in the checker, not a bend (Kikuchi's filter-then-quantise, as the spec asks):
- Per line, each 8-px cell sums its luma ((Y >> 2) - 16, black = 0), scales it by K6 and runs a vertical one-pole
  (1/4 per line) held in block RAM. The display takes each cell's new value as it is written, through a horizontal
  slew (1/8 per clock), and quantises it to four levels.
- Each level adds one whole ring (the ring parity flips: light tiles go dark) and two whole sectors (the colour
  steps by 2 of 12). Every tile edge stays where it was, so the subject shows as tiles flipped and recoloured.
- A black input is level 0 everywhere, so Video mode with no signal is the clean formula.
- Osc feeds rings round a point 0.3 screen heights right of the centre and 0.1 above, 256 virtual px apart,
  rolling outward (a new ring about every 4 s), into the same path.

## Engine

- **Per field (vblank zone: no avid for 1024 clocks).** A shared glide for K2..K6 and P12 (1/8 of the gap per
  field). One 16 x 20 serial shift-add multiplier, 24 clocks per product: the pole weight s, the zoom scale
  K = 270 x 2^(e/128), the z-unit shift c0 = log2(2K), the twist and ring gains, then eight products per term
  slot (the orbit angle, the radius, X and Y from the Mode ROM's affine words in Spread, plus cos / sin of the
  orbit; Blaschke's mirror poles take a serial reciprocal). The ten term positions go to the idle bank of a term RAM.
- **Per sample (one sample row ahead of the display band).** 24 clocks per sample, eleven slots through ONE
  converter: priority encode + normalise |wx|, |wy| into a 256-entry log2 table; u = L_hi - L_lo indexes a 256 x 41
  table of g(u) = 0.5 log2(1 + 4^-u) and atan(2^-u), both with 3-bit interpolation. Sums L_Z, L_P (each term's log
  shifted by c0 so the rings do not stream with Zoom), A = hue + zero angles - pole angles. Then serially
  lm = L_Z - s L_P, u = gm lm, v = A +- gv lm, and the slope D to the previous sample (through the same converter)
  for the fade. u, v go to a 1024 x 32 sample-row RAM and the fade slope to a 1024 x 8 RAM, three banks each.
- **Per pixel.** The fill-in above; the sector (v x 12) and ring parity (u bit 12); the camera's rings and sectors.
  Keylines: the distance to the nearest ring or sector edge as a log (8 log2 e) minus the log of that family's slope
  at the pixel (the span's horizontal step and the band's vertical step of u, and of v, combined as max + min / 2),
  so d = 2^(ld / 8) from a 48-entry table and coverage = clamp(d + 16 - KW) in 1/16 px: no divide. The Nyquist fade
  comes from the sample slope. a = min(coverage, 16 - 2 fade); out = base + tile x a / 16, from one 512 x 32
  palette-and-tone ROM.
- **Shell (heirloom/lozenge).** Generated parity-locked avid; the sync delay in a 256 x 4 block-RAM ring; output
  conditioning [1 2 1]/4 on Y, U and V, luma 13/16, the blanking gate; virtual 1080-line coordinates; colours in
  the hardware convention (u = Cr, v = Cb). processing_delay_clks = 40.
- **Memories (25 EBR):** term RAM 1, sample rows 8, slope rows 2, camera cells 1, sync ring 1, log2 ROM 1,
  g / theta ROM 3, field-engine ROM 4, palette ROM 4. Every RAM has no_rw_check (0 emulate_transparency).

## Resolution

- **1080p** is the reference: keylines about 2.25 px wide at half coverage (Ink 2.5), which is 2.25 virtual px.
- **720p** shows the same picture (virtual coordinates). Samples are every 8 screen px, so each covers 1.5x more of
  the picture: the smallest tiles next to each zero are a little more faceted and the pupils a little larger.
  Keylines are 2.0 px wide (+0.25 px for Ink, +0.25 for Phase) so no horizontal keyline gets one row thin; that is
  3 virtual px, about 1.3x heavier relative to the tiles than at 1080p.
- **SD** shows the centre 4:3 of the same picture (round vortices, the sides lost). Every input's field_n is tied
  high on the hardware, so interlaced timings (480i, 576i, 1080i) draw each field whole: half the vertical detail,
  the same picture in both fields one field of motion apart. The tiles near the zeros are coarser and the pupils
  larger at SD (a sample covers 16 virtual px across and ~36 down), and the keylines are relatively heavier (2.0 px,
  4 virtual px across).
- **Interlaced timings:** the keylines halve their vertical slope step, so horizontal and vertical lines keep one
  weight (a field line spans about two pixel widths).
- **1080i** is 1080p at 540 lines per field, drawn whole in each field.

## Status

- **Build** (stock LZX flow, router1, `.kinetic_work/tools/build_queue.sh tenbit argand`, 2026-12-06), with
  `[firmware] seed = 41`: 8/8 Completed, every bitstream iceunpack OK, `out/rev_b/ron/tenbit/argand.vmprog`
  (609,203 bytes).

  | Config | Fmax (routed) | Seed | LC / 7680 | EBR / 32 |
  |---|---|---|---|---|
  | HD Analog | 93.27 MHz | 41 | 6,520 | 25 |
  | SD Analog | 88.21 MHz | 41 | 6,693 | 26 |
  | HD HDMI | 85.88 MHz | 41 | 6,526 | 25 |
  | SD HDMI | 91.48 MHz | 41 | 6,559 | 28 |
  | HD Dual | 93.03 MHz | 41 | 6,614 | 26 |
  | SD Dual | 89.93 MHz | 41 | 6,755 | 29 |
  | HD Standalone | 95.09 MHz | 42 or 43 (41 hung) | 6,585 | 25 |
  | SD Standalone | 89.92 MHz | 41 | 6,721 | 28 |

- **Why seed 41.** The first build (no seed line, seed 1; SD Standalone on the fallback seed 2) placed HD HDMI's
  HSYNC at -0.85 ns (route.sh pin skew), and bauhaus at -0.48 showed sync lines on Ron's hardware. No seed of 1-41
  reached the usual window (HSYNC +1.0..+2.3 ns with data <= -0.6); this netlist centres around -0.7. Seed 41 is the
  best positive reading with a good data margin: HSYNC +0.23 ns, data -2.73..-0.75 ns, 85.9 MHz; the shipped
  hd_hdmi.bin is byte-identical to that screened route. If HD HDMI shows thin sync lines, this placement is the
  first suspect. The seed-1 vmprog is kept as .tenbit_work/rb_argand/argand_v0.1.0_seed1.vmprog.
- **Standalone stalls.** The core's standalone sync generator has two self-add carries (`u_core_top.sync_out_gen`,
  none in argand; CLAUDE.md), so one of the standalone configs usually loses a 300-s attempt to router1: SD
  Standalone on seed 1, HD Standalone on seed 41. The Makefile's fallback routes it; the stock log does not name
  the seed.
- **Size history.** The first standalone synthesis of the complete engine (v1) came out at SB_LUT4 6,584 /
  FF 4,368 / CARRY 2,009 / 24 EBR, about 11,125 LC with the core (the paper estimate was ~1.7x low). v3 restructured
  it: one converter time-shared at 24 clocks per sample (two clocks per term), serial post-multiplies, narrow
  pipeline carries and a log-domain keyline test with no multiply or divide: 6,520 .. 6,755 LC in the full builds.
- scan.py (`N - signed`): 0 files, 0 sites. check.sh clean. 0 emulate_transparency.
- **Verification (GHDL against the bit-accurate integer model imodel.py, final RTL):** every frame bit-exact, 0
  differing pixels:
  - 720p60 dec 1: the default with a black input (all 1280 columns: the picture starts on column 0), selfie.jpg
    in at K6 100 %, and S11 Osc;
  - NTSC dec 1 and 1080i59.94 dec 2, both fields each (every field drawn whole);
  - 720p60 dec 2: a motion pair (fields 2 and 6; 18.8 % of pixels change in 4 fields), K1 = 1023 (Galaxy), S7 Ink
    and S8 Phase;
  - 1080p29.97 dec 1, the default (hd_default.png): 0 of 2,073,600 pixels differ.
  K2 = 1023 was bit-exact after the per-pixel slope change (the later sync shift and interlace halving leave 720p
  values alone). S9 and S10 were bit-exact on an earlier RTL; the palette addressing they switch has not changed. imodel.py against proto.py (float) at the
  default: the same layout, ring spacing and colours; the integer model's hue is 36 / 65536 turn later and its
  positions 2 fields on (the RTL's field counter at the captured frame).
- **Not flashed.** Hardware watch list:
  - HD HDMI bars: the keylines are crisp, moving, near-full-swing edges. The damier fix ([1 2 1] on Y, U and V,
    luma 13/16) is built in; if bars still show, widen the U/V filter first (wrinkle's [1 2 2 2 2 2 2 2 1]/16).
  - The output sync fix (syncs 36 -> 40 clocks, after the orchestrator's lozenge-shell note): the GHDL frame now
    starts on the picture's first column and ends on its last. The encoders frame by hsync, so the picture should
    fill the screen with no black strip at the left; the hsync -> avid offset is the source's own (4 is even).
  - 1080i sources (computers, players): each field is drawn whole and the zeros move every field, so a weaving
    deinterlacer may comb the moving edges slightly.
  - Presets are hand-written placeholders: capture Ron's looks with `./capture_preset.sh`.

## Cut / deviations

- **No cuts.** Every Mode keeps its full term list (Dipoles, Lattice, Swarm and Galaxy use all ten converter slots;
  Flower nine, Blaschke nine, Roots eight, Mobius two), the Shade table has its full 8-step ramp, the keylines are
  anti-aliased in 1/16 steps on luma (quarter steps on chroma), and the samples stay at every 8th pixel.
- **Deviations from the spec and the prototype:**
  - Keyline slopes are per pixel and per family (u and v each from the span's horizontal step and the band's
    vertical step, max + min / 2), not one conformal slope. With K2 != 1 the map is not conformal (s weights only the
    poles' log magnitude), and one shared slope drew thick, jagged ring lines there. The sample slope still drives
    the Nyquist fade.
  - On interlaced timings the band step is halved (a field line is about two pixel widths).
  - Keyline width: 2.25 px at 1080p (Ink 2.5); 2.0 px at 720p and SD (+0.25 for Ink, +0.25 for Phase), so no
    horizontal keyline gets one row thin. A thin-line check on the model (1280 x 720, fields 2 and 90, defaults,
    P12 0 / 100, all Modes, all 16 S7..S10 combinations, Osc) finds one-row dark runs >= 24 px only in Dipoles
    (24 px) and Blaschke (27 px) at field 2.
  - The fade and the keyline combine by min (a = min(coverage, 16 - 2 fade)), so in Colour mode every pupil closes
    in the keyline colour.
  - Flower's triple pole is three pole slots at one point, not one term of weight 3.
  - Fixed-point detail: the g / theta tables interpolate with 3 bits; trig and pole angles are one's complement (one
    LSB of angle); every term's log is shifted by c0 = log2(2K) into z units, so the rings do not stream when Zoom or
    K2 moves.
  - At K2 = 100 % the far field of Roots has degree 0 (six zeros against two poles of weight 3), so lm is nearly flat
    there and a few ring edges come out faintly ragged (integer precision). Minor; visible only at the top of K2.
  - Output: [1 2 1] on U and V as well as Y (the shell's conditioning).
