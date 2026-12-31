# Astroid (Vellum)

## v1.1.0, 2026-12-31 (approved changes of the program review)

- **Presets show their own figure on a camera** (`astroid.toml`): K6 is 300 in Pure Star, 360 in Rosette, Hyperbolae and Textbook, 460 in Ink Lace (it was 1023 everywhere, where a
  bright picture turns every figure into the same round lump). Ink Lace was not named in the change, but it had the same fault. Trammel and Init keep 1023, the default.
- **Area no longer blinks** (`astroid.py`, the Area branch before `lsem`): in the family's first and last step the half-width is multiplied by s N (or (1 - s) N): log2 of it is added when
  lX or lY is below 65536. The stripe opens from nothing and closes to nothing, so the slide's wrap is not seen. Frame-to-frame change at full Drift, 480p: before 62 .. 70 with 78 .. 96 at every wrap;
  now 31 .. 38 with no peak, in both directions.
- **K4 Count is labelled 6 / 8 / 12 / 16** (default 16). A program load writes the label's number (0 .. 3): the microprogram takes it as the choice until K4 has first been 4 or more
  (register `k4x`); after that 0 .. 3 is the first step.
- **Same speed in every format** (1080p30 is the reference): `m_spd` (table C_AS_MSPD) gives 4 / 5 / 8 / 10 eighths at 60 / 50 / 30 / 24-25 fields; the microprogram reads it above XS on the XS port
  and scales the slide and the turn; the Osc drift `s_ot` counts eighths (14 bits). Times given for 60 Hz further down are now twice as long. At 720p60 the picture after 59 fields equals the
  published one after 30, bit for bit.
- Preset Init first (the defaults).
- Old against new at 1080p30: power-up, Trammel and, with their old K6, Pure Star, Rosette, Textbook, Ink Lace d = 0; Hyperbolae 2.2 (its outermost arm, asked for).
- Microcode 794 of 1024 words. Size 6,583 cells, 25 RAM (HD Analog). Fmax HD Analog 91.5 MHz (seed 25), 87.4 (seed 1). Latency check PASS, 44.
- Build (stock LZX flow on core 1.0.3, seed 25, 8 of 8): MHz HD Analog 91.46, SD Analog 87.97, HD HDMI 92.46, SD HDMI 94.67, HD Dual 87.86, SD Dual 90.76, HD Standalone 81.96, SD Standalone 80.71; HD HDMI HSYNC +0.99 ns.

**v0.1.0 built 2026-11-29, not flashed.** Flash `out/rev_b/ron/vellum/astroid.vmprog`.

## What it draws

The trammel of Archimedes, the sliding ladder: ellipses whose semi-axes add up to a constant all touch a four-cusped
astroid, the classic family of conics drawn as an envelope (Cundy and Rollett, "Mathematical Models").  Sixteen
translucent ellipses on one centre run from a thin vertical sliver through a circle to a thin horizontal sliver;
their edges crowd into the astroid star, its horizontal points at the screen edges, the vertical ones past the top
and bottom.  Grey counts the ellipses over each pixel as flat steps cycling black, dark, light, white every four:
the star is woven as a curved checkerboard of four greys, crossings everywhere, the cusps fading to flat mid-grey
where the edges crowd.  At the default Fan (about 10 %) the slivers are turned a little, so the star has a slight
pinwheel twist.  The family slides (every ellipse morphs into the next; the thinnest shrinks away into the centre
as a new one grows out the other way) and slowly turns.

    ellipse k (k < N):  s = (k + phi) / N;   Ladder  a = L s, b = L (1 - s);   Area  a b = (L / 2)^2
    turned by           theta0 + FAN pi |2 s - 1|          (pairs s, 1 - s turn together: four-fold symmetric)
    F_k               = K (u^2/a^2 + v^2/b^2 - 1) + camera,  K = 8 m / hm   (one unit = 1/16 px at the flats)
    Bold                clamp(8 - F) per ellipse; Fine  clamp(28 - |F|) (an outline 2.5 px + 1 px ramp)
    tone                Grey: summed coverage, count mod 4 as black / dark / light / white (anti-aliased);
                        Ink: the parity (anti-aliased XOR); Fine Grey: min(1, 0.6 S) (white lines, the envelope bright)
    crowd               where 3+ edges fall within 2 px the tone fades toward mid-grey (cusps, envelope): no sparkle

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | X | the centre, -100 .. 100 % = +-960 virtual px (default centred) |
| K2 | Y | the centre, +-540 virtual px (default centred) |
| K3 | Scale | L = 320 .. 2880 virtual px, exponential (960 at 50 %: the horizontal points touch the screen edges); 0 % is a small star, 100 % the inner weave filling the screen |
| K4 | Count | 6 / 8 / 12 / 16 ellipses (zones of 256 counts, default 896 = 16); a new zone latches 8 counts inside it, the first field latches unconditionally, a knob resting at either end reaches its end step |
| K5 | Drift | bipolar (Hypnos decode): +-24 counts still, else 2^-11 .. 2^-3 step per field; the family slides (phi wraps exactly one step) and turns back at 1/32 of the rate; default 680 (+33 %): one step in about 6.5 s, the star turns about 0.9 degree a second |
| K6 | Camera | box-filtered, slewed luma added to every F: every edge pulled in (at the flats) by up to 150 virtual px where white, gain (K6 / 1023)^2; default 100 % |
| S7 | Glide | On (default): X, Y, Scale, Camera and Fan ease 1/16 of the gap per field (never under half a count, landing exactly, behind a +-1-count hold), the Drift speed 1/8; Off: this field's held values, no easing |
| S8 | Law | Ladder (a + b constant: the astroid) / Area (a b constant: the envelope is four hyperbolic arms, a cross of lenses) |
| S9 | Tone | Grey (four stepped greys) / Ink (black and white parity: a curved checkerboard) |
| S10 | Weight | Bold (filled, translucent ellipses) / Fine (outlines only: the textbook drawing, the astroid as a bright envelope) |
| S11 | Source | Video (default) / Osc (the shell's drifting triangle lattice, made bipolar) |
| P12 | Fan | 0 .. 100 %: every ellipse turned by FAN pi |2 s - 1|.  0 % = the pure astroid star; rising = the points twist into a pinwheel and rotate apart; 50 % = a round rosette; 100 % = the slivers turned a full 180 degrees, a dense round lace rosette of crossing ellipses (the climax); default 100 (9.8 %) |

## Motion

Two per-field accumulators in the engine's register file, both 2^24 per period and wrapping exactly: phi (the slide,
one period = one step of the family; ellipse k at phi = 1 is exactly ellipse k + 1 at phi = 0, and the ellipse
leaving at s = 1 and the one entering at s = 0 are both zero-area slivers, so the wrap never jumps) and 2 theta0
(the turn, one period = 180 degrees of the four-fold star), which moves the other way at 1/32 of the slide rate.
Speed: Hypnos's bipolar decode, +-24 counts still, then 2^(ls/64 - 11) step per field, ls = min(512, u + u/16),
u = |v| - 24: 2^-11 just past the dead zone to 2^-3 at the ends (capped there: a quarter step per field strobes
the checkerboard).  Drift at centre is the only still state.  The slide phase powers up at half a step (no
vanishing sliver in the first frames).  The displayed field uses the engine run started at the previous zone start
(one field of knob latency).

## Camera

`program_type = "processing"`; the camera is never shown.  Luma (y >> 2) - 16 (or the Osc lattice) -> gain table
T(l) = (l gst) >> 7 (refilled at the bank swap) -> causal box of 64 px at 1080 / 32 px at 720p and SD (64 / 48 / 64
virtual px), reloaded at every line start -> vertical one-pole in a quarter-resolution line store (about 64 virtual
lines) -> interpolated per pixel -> ADDED TO EVERY ELLIPSE'S F (the spec's "luma adds to every Q") as an exact
second difference on the D adders, shared by all sixteen.  Because F is normalised per ellipse, a given luma pulls
every edge in by the same distance at the flats: 9 virtual px at white at 25 %, 37 px at 50 %, 150 px at 100 %;
the tips of thin ellipses (the star's points) move M/m times further, so bright areas round the star's points
off first.  25 % = a gentle swerve, 50 % = a bold bend, 100 % = the star gives way to the subject's silhouette woven
in the bands (bear.png: ears, snout, mouth and the face outline read; camera.png).  Black input or K6 = 0 is
exactly the clean figure.  Source = Osc puts the drifting 640 x 540 virtual px triangle lattice through the same
table minus its mean (a bipolar buckle of about +-76 virtual px at 100 %): the star bulges and pinches in drifting
lobes but keeps its size.

## Engine

- **Per field, in the background**: Hardline precess's microcoded engine (48-bit accumulator, 512 x 48 register
  file in block RAM, one adder split in two halves, serial 20 x 28 multiplier, serial shift; four clocks per
  micro-op).  astroid.py holds the program (755 words) and its emulator.  Started at every vblank-zone start, it
  writes the next field's seeds into the bank the beam is not using; at the next zone start, if it halted, the
  banks swap (with the gain step, the Osc offset and the switches it ran with).  It does the holds and glides, the
  Count zone, the camera gain, the drift and turn, and per ellipse: log2 of s and 1 - s (normalise + 128-step
  interpolated table), the semi-axes in the log domain (Ladder or Area), the minor floor and fade, K, P = K/a^2,
  R = K/b^2 (interpolated 2^x), cos / sin 2 theta (interpolated 1024-entry table), alpha, beta, gamma (Q18), the
  line-0 seeds F0, D0, E0 and EE, G (Q22), DD and the skip bit.  About 62,000 clocks per run.
- **Per line** (the line unit, about 140 clocks after each line's last pixel): LOAD gives each ellipse's beam F0,
  D0 and DD | skip in three clocks (through the adders, no load multiplexers); STEP does F0 += E, E += EE, D0 += G
  in the register file.
- **Per pixel** (latency 40 in every mode): sixteen 42-bit DDAs F += D, D += DD + V (V = the camera's second
  difference above the 19-bit DD); a fixed 7-bit window of F and its fit test; coverage 0 .. 16 and a near flag;
  sum and near count (four adder levels); crowd = clamp(n - 2, 0, 3); a 1024 x 10 tone ROM [ink, fine, crowd,
  sum]; two fabric registers; black outside pixels 0 .. W - 1; [1 2 1] / 4; 13/16 toward black (white 775);
  blanking gate.  U = V = 512 on every pixel.  No per-pixel multiplier, divider, square root or shifter.
- Chassis: the Kinetic riley shell through Hardline precess ([A] timing-ID virtual-1080 steps, vblank zone, width,
  generated avid; [D] the Osc lattice with dazzle's line-0 fix; [F] output conditioning).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 24 (HSYNC +1.76 ns, data <= -0.63 ns, 81.76 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh astroid router2 24 hd_hdmi. Screen data: .heirloom_work/rb_astroid/skew/.

- v0.1.0 built 2026-11-29 through the shared queue with **router1** (`NEXTPNR_ROUTER="--router router1"`), every
  config on **seed 1** (no retries).  Not flashed.
- Post-route Fmax (the builder's report per config): HD Analog 87.63 MHz, HD HDMI 94.23, HD Dual 93.01 (HD needs
  74.25); SD Analog 94.36, SD HDMI 89.85, SD Dual 86.48 (SD needs 27).  Router2 not tried.
- 6,890 .. 6,902 / 7,680 LC (90 %), 25 / 32 EBR.  Six bitstreams pass iceunpack.  No `emulate_transparency`;
  dupin.py on the full-top synth json: 0 carry self-adds, 0 duplicate LUT inputs (router1-safe).  scan.py: 0 sites.
- Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh vellum astroid`.
- **Model = RTL** (GHDL against `imodel.py`, which runs the engine's microcode through astroid.py's emulator; the
  capture sits 4 columns right of the program's pixel 0, the generated avid's start), every render 0 pixels
  differing:
  - 720p60 decimation 1 (921,600 px): the power-up defaults with Glide On and Drift 680, field 3
    (= rtl_default.png); Source = Osc (Glide off, Drift still); bear.png at Camera 100 % (Glide off, Drift still).
  - NTSC decimation 1 (720 x 243, the last captured field): the same picture as the centre 4:3.
  - 1080i59.94 decimation 2 (960 x 270, the last captured field; top-left quarter of the picture).
  - Motion: 720p decimation 2 at the default Drift (Glide off), fields 3 and 10: both 0 against the model at the same
    field counts; 17,419 of 230,400 pixels changed between them (the family slides on and turns).
  - Count at 0 (6 ellipses) and at 1023 (16) from power-up, 720p decimation 2: the stepped knob's two ends reach
    their end steps.
  - Rasters rendered: 720p60 (decimation 1 and 2), NTSC 480i, 1080i59.94 (decimation 2).  1080p not simulated
    (the model's 1080p frame resampled to 720p differs from its 720p frame by 0.8 / 255 on average).
- Single-row check (thin.py on the model, default, Fan 0 / 100, Fine, Ink, Area, and every second field across a
  slide wrap at Fan 0): no hard one-row horizontal runs of 24 px or more.
- Renders in `.vellum_work/rb_astroid/`: `rtl_default.png`, `cmp_final.png`, `sheet.png`, `strip.png` (Fan 0 ..
  100 %), `motion.png`, `camera.png` (integer model), `notes.md`, proto rounds `p_*.png`.
- Not sure of on hardware: nothing on this engine family has been flashed (precess, limacon unflashed); the
  background engine with its bank swap and the line unit's adder loading are precess's.  The picture is sharp,
  full-swing moving edges (a 4-grey checkerboard; Ink is pure black and white): the [1 2 1] + 13/16 conditioning
  is built in against the HD HDMI bars; Ink at Fan 50-100 % is the densest moving frame if bars appear.

## Cut / deviations

- **Count 6 / 8 / 12 / 16, not 8 / 12 / 16 / 24** (the spec's first cut: 24 ellipses did not fit; the first RTL
  with 16 packed at 6,877 LC).  Six was added at the bottom to keep four steps; it is the boldest picture.
- **Fan law theta = theta0 + FAN pi |2 s - 1|**: the spec's "index times a step" made continuous (the slide must
  never jump) and symmetric about the circle (pairs s, 1 - s turn together, so the star stays four-fold symmetric;
  a plain index ramp fanned lopsidedly along one diagonal).  At 100 % the slivers have turned 180 degrees and the
  ellipses between are fanned evenly from the circle outward.
- **Camera = a distance at the flats** (the per-ellipse normalised F), not a unitless Q: a unitless (homothetic)
  camera was gentler at 25-50 % but the bear was not recognisable at 100 % (the centre barely moves).  Consequence:
  bright light rounds the star's points off first (sliver tips move M/m times further than their flats).
- **Osc is bipolar (the lattice minus its mean), at about the camera's level, not 2-4 x**: the unipolar lattice
  shrank the whole star into a small figure-8.  The flip is unmistakable (cmp_final.png).
- Anti-aliasing is exact (1 px) at every ellipse's flats; toward the tips of thin ellipses the ramp widens by M/m
  (up to about 30 px at the thinnest slivers, inside the cusps, where the crowd fade greys them anyway).  Fine
  outlines thicken toward the tips the same way.
- Minor semi-axis floored at 4.5 output px: a thinner ellipse keeps that width and fades by a threshold bias,
  shrinking into the centre and reaching zero coverage exactly (skipped below 1/64).
- Drift top 2^-3 step per field, not 2^-2 (strobing).
- SD shows the centre 4:3 of the canvas, so the star's horizontal points are cropped at SD; the vertical
  anti-aliasing is one field line (4.5 virtual px at 480i).  720p and 1080p show the same picture.
- One field of knob latency (the engine runs in the background, as in precess).
- `field_n` is passed through one register (the core ties it high on every input).
