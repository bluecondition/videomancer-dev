BARAVELLE (Straightedge)
v0.1.1 (2027-01-02): K4 opens on the start name.
  K4 Arms opens on 2, its start name. Until now the program read that name's number (1) as a knob position and opened on 1.
  At program load the firmware writes the start name as its number, not a knob position; the program now takes it that way until the knob first reads a position. Turning the knob and the presets are as before.
  First build with the stock LZX flow: the file now has the two Standalone versions as well (it had six).
  Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 95.37, SD Analog 91.52, HD HDMI 89.51, SD HDMI 88.68, HD Dual 92.28, SD Dual 87.62, HD Standalone 83.35, SD Standalone 80.03; HD HDMI HSYNC +1.37 ns. HD Analog 5365 cells, 10 block RAM.
v0.1.0 built 2026-11-29, not flashed. Flash out/rev_b/ron/straightedge/baravelle.vmprog.

WHAT IT DRAWS
The Baravelle spiral: squares inscribed in squares, each one joining the midpoints of the one outside it (turned
45 degrees, scaled 1 / sqrt 2), the outermost far larger than the screen. Between two consecutive squares lie four
right-angled corner triangles; shading one chain of them per ring in flat greys makes pinwheel arms of triangles
that wind into the centre forever. Luma only (U = V = 512 on every pixel); every edge on the screen is a side of
one of the squares, a straight line, anti-aliased over one pixel. The square past the last ring 4 px wide is the
eye: a flat mean grey. The figure zooms in endlessly (wrapping exactly one ring, which turns it 45 degrees), so it
seems to rotate as it falls inward.
Shipped design = the FIXED t = 1/2 classic Baravelle (STATE.txt "fallback"): the spec's variable-t whirl of
squares (P12 = the pursuit fraction t, 0.08 .. 0.92) and the Triangle polygon were dropped after two engines for
them did not fit (see CUT / DEVIATIONS). P12 is instead the "Whirl" below.

CONTROLS
K1  X        The centre, +-0.73 of the width (a soft 14-count detent at the middle, no jump). Glided.
K2  Y        The centre, +-0.73 of the height (up = up). Glided.
K3  Scale    +-3 rings of zoom on top of the drift (x 2.8 / 2.8, and +-135 degrees of turn, since each ring is
             1 / sqrt 2 and 45 degrees): the figure is self-similar, so Scale is a manual zoom. Glided.
K4  Arms     1 / 2 (default) / All: one lit chain, two interleaved arms, or every triangle in four greys.
             Stepped, 8-count hysteresis, both ends reachable (RTL-checked at 0 and 1023).
K5  Drift    Endless zoom in (> 512) or out (< 512): still within 24 counts of the centre, else 2^-11 .. 2^-4.7
             ring per field (Hypnos law). Default 680: one ring every 9.3 s at 60 Hz (0.0018 ring per field).
K6  Camera   The camera's pull on the triangles' flat tones, 0 .. 100 %, default 100 %. Glided.
S7  Glide    On (default): X, Y, Scale, Camera and Whirl ease 1/16 of the gap per field (never under half a count,
             landing exactly), the Drift speed 1/8. Off: no easing. A knob must move 2 counts to register (0 and
             1023 always register).
S8  Wind     Spiral / Pinwheel: which of the two windings the shading follows outside the Whirl radius (the arms
             wind one way or the other way round the eye).
S9  Tone     Grey (flat greys, lit chains step down on alternate rings) / Ink (pure black and white).
S10 Weight   Bold (filled triangles) / Fine (the squares drawn as lines only, about 3 virtual px, over a dim fill).
S11 Source   Video (default) / Osc.
P12 Whirl    Headline. A turn-over radius sweeps out from the eye: rings inside it wind the other way, and the
             whole figure spins 0 .. 45 degrees. 0 % = the classic arms, 50 % = the outer arms one way and the
             inner arms the other, meeting on a ring, 100 % = the mirror arms (every ring turned over). Glided.

MOTION
The zoom phase (Q20 per ring, with the ring count mod 4 above it, 22 bits) is stepped once per field by the
signed speed and wraps modulo 4 rings, the shading's period, so nothing jumps. One ring of zoom = the same figure
scaled by sqrt 2 and turned 45 degrees with its labels moved on by one ring, so the figure seems to turn as it
zooms. Speed: +-24 counts still, then exponential 2^-11 .. 2^-4.7 ring per field (top about 2.3 rings per second
at 60 Hz; the brief's 2^-2 cap lowered because a zoom of this 45-degree-turning figure strobes). Default 680 zooms in. RTL motion check: see VERIFIED.

CAMERA
The luma (or Osc) never bends a line. It is averaged exactly over 32 x 32 virtual px blocks (block sums over 64
half-pixels with a straddling pixel split by weight, then a vertical one-pole per block column, 1/16 .. 1/4 per
line by mode, loaded on the field's first line), scaled by K6 x 13 / 64, quantised to 4 steps and written into a
block-RAM grid of two banks swapped every field. The next field reads the pixel's own block, so the value is
constant across the block, and it pulls the flat tone of every triangle toward that step's level (Grey: 0 / 10 /
11 / 13 sixteenths toward 0 / 80 / 160 / 240; Ink: an unlit triangle turns white when the step exceeds its rank,
a four-level triangle dither). The only new edges are straight block borders: the subject reads as a tonal
mosaic cut by the spiral's straight sides.
- 0 % or a black input: exactly the clean figure.  25 %: a faint lean in the bright areas.  50 %: the bright
  blocks clearly lit.  100 %: bear.png clearly recognisable (ears, head, muzzle; camera.png).
- Osc: the shell's drifting 640 x 540 triangle lattice at 3/4 level (two to three times the bear's mean): big
  moving diamonds of steps, an unmistakable flip.

ENGINE
- Per field: Hardline flute's microcoded engine, as in Straightedge windrose / splinter (baravelle.py assembles
  and emulates the microprogram for the integer model: 506 words, 37-bit accumulator, 256 x 32 register file,
  serial 18 x 18 multiplier). It does the knob holds and glides, Arms, the Drift's zoom phase, Scale, the eye
  radius (2^x from a 65-entry table), the Whirl's turn-over ring and spin, the frame's sin / cos (130-entry
  quarter table, interpolated), the centre, the beam's start and per-line / per-pixel steps and the camera gain,
  and writes those pixel-path registers directly with OUT. Started at every vblank zone start ("no avid for 1024
  clocks", which is also its watchdog: a stalled run cannot outlive a field); at most 2,598 clocks (knob / mode
  sweep), inside every real vblank and the image tester's 8-line one.
- Per pixel (no multiplier except the 8 x 8 constant 181 / 256): the beam (u, v) in square 0's frame by two DDAs;
  M = max(|u|, |v|) (even squares) and S = |u| + |v| (odd squares, diamonds); the ring N = a + b + 1 with
  a, b = floor(log2(rho / M)), floor(log2(rho / S)) exactly by leading one + mantissa compare; the outer / inner
  edge distances from the mantissa differences (x 2^(e - 18), the diamond's x 181 / 256); the triangle = the side
  of square N + 1 facing the pixel; three regions' tones, one-pixel anti-aliasing, the camera step; [1 2 1] / 4,
  11/16 toward black (white about 768), blanking gate. Generated avid (the shell's parity-locked start).
  Latency 24 clocks in every mode (10 norm stages, 9 tone stages, 4 output stages).
- Resolution: virtual-1080 coordinates from the timing ID (px per virtual px, field-line height): the same
  picture at SD, 720p and 1080p.

STATUS
- Built 2026-11-29 through the shared queue with router1 (NEXTPNR_ROUTER="--router router1"), every config on
  seed 1 (router2 was not tried in the build; a router2 profile of HD Analog gave 80.6 MHz). Post-route Fmax, LC
  of 7680, EBR of 32:
    HD Analog  91.40 MHz   5660 LC   10 EBR
    SD Analog  92.56 MHz   5644 LC   10 EBR
    HD HDMI    97.77 MHz   5659 LC   10 EBR
    SD HDMI    91.90 MHz   5644 LC   10 EBR
    HD Dual    93.60 MHz   5665 LC   10 EBR
    SD Dual    95.15 MHz   5662 LC   10 EBR
  (HD needs 74.25, SD 27.) All six bitstreams pass iceunpack; no emulate_transparency; dupin: no self-adds;
  scan.py: 0 files, 0 sites. Standalone yosys of the engine version: 3,392 LUT + 1,570 FF (about 5,950 LC by the
  addendum formula; the packed 5,665 is the real number).
- Rebuild: NEXTPNR_ROUTER="--router router1" ./build_set.sh straightedge baravelle
- Work dir .straightedge_work/rb_baravelle/: rtl_default.png, cmp_final.png, sheet.png, strip.png, motion.png,
  camera.png (all from the integer model except the RTL panels of cmp_final and rtl_default), sim/*.png (RTL).

VERIFIED (GHDL renders of the built sources against the integer model imodel.py; mismatching pixels)
- 720p60 decimation 1, the full frame (918,720 px): power-up defaults with Glide On and Drift 680 (moving), black
  input: 0 (= the model after 3 zoom steps; this is rtl_default.png); bear.png at Camera 100 % (Glide Off, Drift
  still; the model fed the tester's own luma): 0; Source = Osc: 0 (Osc lattice phase 3 fields in;
  re-rendered after the dazzle line-0 fix, which cannot touch the Video frames).
- NTSC decimation 1, black input: 0 on both fields (720 x 243 each); woven, the same picture as 720p (the centre
  4:3, squares square; ntsc_rtl.png).
- 1080i59.94 decimation 2, black input: 0 on both fields (960 x 270 each).
- Motion: the power-up defaults (Glide On, Drift 680) captured after 4 and after 8 fields (720p decimation 2) match
  the model after exactly 4 and 8 zoom steps (0 and 0 mismatching; 6,900 .. 7,100 against the neighbouring step
  counts), so the travel and its direction (zooming in) agree.
- K4 Arms at 0 (1 arm) and 1023 (All), 720p decimation 2: 0 and 0 (both ends reach their steps).
- Earlier, on the same pixel path before the timing pipeline: 720p decimation 2 black input 0, bear.png 0.
- Every frame: chroma 512 on every pixel, the generated-avid start 4 columns in (blank), as the model expects.
- Microprogram: 3,024 emulated runs over every knob at 0 / 1 / 255 / 511 / 512 / 513 / 767 / 1022 / 1023, six
  modes, Glide On / Off, plus 600 fields at each Drift end: no multiplier or register range violated, at most
  2,598 clocks.
- Not rendered: 1080p / 576i timing; the knob hold against real pot noise.

CUT / DEVIATIONS
- The spec's variable-t "whirl of squares" (P12 = t, 0.08 .. 0.92) and the Triangle polygon (S8) are not built.
  Two engines for them did not fit: a log-polar ring search (v1/polar_baravelle.vhd, about 12,950 LC) and a
  scanline-interval engine (per-field vertex recurrence + per-line crossing DDAs + a per-pixel walker,
  v1/scan_baravelle.vhd, about 12,220 LC after cuts). The shipped design fixes t = 1/2 (the classic Baravelle)
  and makes P12 the Whirl (turn-over radius + 0 .. 45 degree spin); S8 became Wind.
- This build re-chassised that fixed-t design: its hand-built per-field sequencer (about 7,915 LC in all) was
  replaced by the microcoded engine (standalone synth 3,392 LUT + 1,570 FF, about 5,950 LC by the addendum
  formula), and the never-built pixel path was pipelined for timing (two more norm stages, one more tone stage,
  quasi-static width thresholds): the first routing of the old pixel path gave 43.5 MHz.
- Nothing from the cut list was needed: the 0 .. 45 degree spin, Arms "All" and Fine are all in.
- Arithmetic changes against the earlier fallback model (both RTL and model): the centre in Q4 px (was Q8), the
  X / Y detent soft (no 39 px jump at its edge), K1 / K2 / K3 / P12 glided in Q6 knob units by the engine, the
  ring counter mod 4 (was mod 12; the shading only uses mod 4). Every knob acts in the field after it moves.
- The eye (inside the last ring at least 4 px wide) is one flat grey square: no rings are drawn below 4 px.
- field_n passes through one register (the core ties it high on every input).

## Status

- HD HDMI re-placed for the encoder pin skew: router2 seed 37 (HSYNC +1.68 ns, data <= -0.95 ns, 80.08 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh baravelle router2 37 hd_hdmi. Screen data: .heirloom_work/rb_baravelle/skew/.
