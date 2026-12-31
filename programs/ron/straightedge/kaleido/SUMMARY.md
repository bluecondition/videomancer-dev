KALEIDO (Straightedge)

v1.1.0, 2026-12-31 (approved changes of the program review)
- 1080p: the centre. _mode() in kaleido.py stored iu = 65536 for the progressive 1080p formats, which is 0 in the 16-bit table; now 65535.
  The mandala stands where the other formats put it (1/16 line off) and K2 moves it. 720p, 1080i and SD unchanged.
- Two wedges no longer break up. The quarter sine table is closed with 32767 at ROM word 512 (SIN interpolates toward the entry after its
  last one); everything behind it moved up by one word (modes 513, Dl 577, rc 585, camera 593). Integer model, 700 fields at the
  power-up settings: jumps of a family's angle 17 before, 0 now.
- Camera: eight levels (three grid bits) instead of four. CAM_AMT / CAM_DARK in kaleido.py: the lowest three deepen the tone by 48, 28 and
  7 %, the others lift it 12, 26, 38, 48 % of the way to white, so every part keeps at least half of the pattern's contrast (bars test:
  brightness rises from bar to bar). Fine has the same strength as Bold. s_lit / s_hold in kaleido.vhd: with a wholly black input the
  strength falls to 0 within 31 fields (half a second to a second), and the clean mandala stands as before.
- Lattice: each K4 step has its own tiling. LAT_IJ has a second row for 45-45-90 and for the two three-line chambers; the pitches are the
  same, the bars lie at other angles. Half-size chambers were not used: with P12 at 100 % and K3 at 0 they fall under 60 virtual px.
- K4 at its lowest raw values 0 .. 5 is step "2" once the knob has moved; before that the value is read as the label's number.
- Same speed in every format (1080p30 is the reference): FIELD8 in the table (word 896, by timing ID) gives the motion per field in
  eighths, 4 / 5 / 8 / 10 at 60 / 50 / 30 / 24-25 fields; the engine scales the Drift step with it at 'still', and the Osc lattice counts
  eighths (s_ot, 14 bits). Glide and s_hold stay per field.
- Done before this pass: HSYNC / VSYNC wait four clocks (latency 24), all presets store twelve controls.
- Regression, black input: power-up and all presets d = 0.00 at 720p (published source) and at 1080p30 (before / after the speed change;
  against the published source 1080p differs by the centre), 480i d = 0.00 with Drift still.  720p60: the picture after 2 n fields is today's
  after n, d = 0.00 at Drift 800.  With a picture every scene changes by the camera law (street, 480i power-up d 87).
- Size 6,051 cells, 25 RAM; Fmax HD Analog 91.8 MHz (seed 1), 90.2 (seed 2).  Latency check PASS, 24.  Engine worst case ~128k clocks.
- Not done: the mirrors do not fold the live picture (waits for Ron).
v0.1.0 built 2026-11-29, not flashed. Flash out/rev_b/ron/straightedge/kaleido.vmprog.

WHAT IT DRAWS
David Brewster's kaleidoscope (1816): mirrors at 180 / N degrees fold a tumble of glass into a 2N-fold mandala;
the three-mirror kaleidoscope's triangular chamber repeats into a tiling.  Inside the mirror wedge three families
of crisp parallel bars (the glass) cross at different angles and pitches; their stepped sum cuts the wedge into
straight-edged shards of four greys (black, dark, light, white), and the mirrors fold them into a 12-fold star of
facets that keeps re-forming as the glass turns and slides.  Luma only (U = V = 512); every edge is a straight
line (in each wedge every family is an exact affine function of the pixel).
- Form = Rosette (default): N mirrors through a centre slightly right of and above the middle; 2N wedges.
- Form = Lattice: the three-mirror chamber tiles the screen: 45-45-90 (square p4m), 60-60-60 (triangular p3m1)
  or 30-60-90 (hexagonal p6m); the bars are integer combinations of the chamber's edges (commensurate).

CONTROLS
K1  X        Rosette: the centre, +-640 virtual px (about a point 96 px right of the middle).  Lattice: pan. Glided.
K2  Y        +-360 virtual px (about a point 54 px above the middle; up = up).  Glided.
K3  Scale    bar pitch 60 .. 240 (default) .. 960 virtual px, exponential.  Lattice: the chamber size (2a = 2 P,
             3h = 4 P).  Glided.
K4  Mirrors  2, 4, 6, 8, 12 (default), 16-fold (N = 1, 2, 3, 4, 6, 8).  Lattice: pairs of steps pick 45-45-90,
             60-60-60, 30-60-90, the second of each pair with the bars at other angles.  Stepped, 8-count hysteresis, both ends reachable.
K5  Drift    the glass tumbles: each family turns (1/8 turn per cycle) and slides (one period per cycle) at 1,
             -3/4, 2/3 of the speed; the mirrors turn at -1/16.  Hypnos SPEED: still within +-24 counts of the
             centre, else 2^-12 .. 2^-4 cycle per 1080p30 field either way.  Default 650 (slides a period in ~38 s).
K6  Camera   per 32 x 32 virtual-px block, eight levels of the luma: the lowest three deepen every shard, the others
             lift it, never more than half (v1.1.0).  Default 100 %.  Glided.
S7  Glide    On (default): K1 K2 K3 K6 P12 ease 1/16 of the gap per field (never under half a count, landing
             exactly), the Drift speed 1/8.  Off: no easing.  A knob must move 2 counts to register.
S8  Form     Rosette / Lattice.
S9  Tone     Grey (the stepped sum: 1, 2, 3 bars black .. white) / Ink (pure black and white: the bars XOR).
S10 Weight   Bold (filled bars) / Fine (2-unit lines at every bar edge: a line mandala; 80 % films, crossings
             brighter).
S11 Source   Video (default) / Osc.
P12 Tumble   how much glass is in the chamber: 0 % one family (a black and white star of bars), 25 % two, 50 % three
             (default), then families 1 and 2 squeeze to 0.45 / 0.35 of their pitch (Lattice: the chamber
             shrinks to half): 100 % = a dense crystalline mandala of small facets.  Glided.

MOTION
Seven accumulators (the mirrors' turn, three family turns, three family slides) advance once per field in the
engine by the signed speed x their rate and wrap modulo 2^32 (an exact number of turns / periods), so nothing
ever jumps.  Speed 2^-12 .. 2^-4 cycle per 1080p30 field, other formats in proportion (a cycle = one bar period of slide, 1/8 turn of turn; top capped
at 2^-4: a quarter cycle per field strobes).  Default 650: a slide of 1/1140 period and 0.04 degree of turn per
field.  Only Drift at the centre stops it.  The accumulators power up where 3,000 fields of the default Drift
leave them (a mid-tumble picture, not the regular zero-phase lattice).  Lattice families slide but do not turn
(a turning bar would stop being commensurate with the chamber); the lattice itself turns with the mirrors.

CAMERA
The camera never bends a line.  Luma (or Osc) -> exact 32 x 32 virtual-px block sums -> a vertical one-pole per
block column (windrose's) -> one 3-bit level per block -> a two-bank block-RAM grid (60 x 34), read the next field at
the pixel's own block and held across it.  The level selects one of eight rows of the tone table: every shard's tone
is deepened or lifted by a flat step (v1.1.0, CAM_AMT), so the mandala's edges and tone order stay intact everywhere
and the only new edges are the straight block borders.
- 0 % or a black input: exactly the clean figure.
- 100 %: the subject reads as deeper and paler glass, with at least half of the mandala's contrast left everywhere.
- Osc: the shell's drifting 640 x 540 triangle lattice x 4 about its middle (nearly two-level): big stepped
  diamonds of pale glass.
Target choice: the spec's folded address (the subject kaleidoscoped) shows a 30-degree slice of the subject
mirrored 12 times and is not recognisable; per-block bar duty gave only a silhouette (black input must stay the
clean figure, so duty can only grow); the own-block tone lift reads best.

ENGINE
- Per field: Hardline flute's / windrose's microcoded engine (37-bit accumulator, 256 x 32 register file, serial
  18 x 18 multiplier; kaleido.py assembles the 1,117-word microprogram and emulates it for the model).  It does
  the knob holds and glides, the drift, sin / cos (256-step quarter table, 16-bit interpolation), and for each of
  32 DDAs the pixel step, line wrap and field seed; the family constants; and the 512-entry tone table.  ~117k
  clocks, started at every vblank zone, writing the inactive banks (knobs act one field late).
- Per line: no multiplier.  32 accumulators each with its own increment register (the pixel step during the line
  window, the line wrap parked in it for one add); two table RAMs feed two halves in parallel (32 clocks).
- Per pixel (no multiplier): bank of 8 raw DDAs (25 bit) along the mirror normals, running 5 pixels ahead ->
  region pipeline (Rosette: popcount of the sign bits -> wedge -> slot ROM; Lattice: reflection parities and the
  anti-diagonal (45), thirds / up-down / labelling rotation (60), up-down and the sort of the edge distances (30))
  -> per family: the slot's 24-bit DDA (one period = 2^24), 14 bits +- the drift phase, Fine doubling, two edges
  against pre-shifted half widths, clamp by bit select (the per-field AA exponent) -> summed coverage + camera
  level -> tone table -> luma [1 2 1] / 4 -> 13/16 toward black (white 776) -> blanking gate.  Generated avid (the
  shell's parity-locked start), one latency (20) in every mode, virtual-1080 coordinates from the timing ID.

STATUS
- Built 2026-11-29 through the shared queue with router1 (NEXTPNR_ROUTER="--router router1"), every config on
  seed 1.  Post-route Fmax (the builder's routed figure; HD Analog re-checked by a separate nextpnr run: 93.68 on
  its post-route line), LC of 7680, EBR of 32:
    HD Analog  93.68 MHz   6313 LC   24 EBR
    SD Analog  89.49 MHz   6316 LC   24 EBR
    HD HDMI    99.07 MHz   6313 LC   24 EBR
    SD HDMI    95.68 MHz   6317 LC   24 EBR
    HD Dual    86.74 MHz   6320 LC   24 EBR
    SD Dual    92.28 MHz   6312 LC   24 EBR
  (HD needs 74.25, SD 27.)  All six bitstreams pass iceunpack; no emulate_transparency (standalone synth);
  dupin: no carry self-adds; scan.py: 0 sites.  router2 was not tried.
- Rebuild: NEXTPNR_ROUTER="--router router1" ./build_set.sh straightedge kaleido
- The first full build missed HD timing on all six router1 seeds (59.6 MHz): an integer "/ 3" in the zone-start
  constants loader had become a divider.  Rewritten as explicit cases: 93.7 MHz.
- Fit history: the first RTL synthesised to 3,952 LUT + 3,218 FF (~7,700 LC by the addendum's formula); cuts:
  the barrel shifts replaced by bit selects against pre-shifted half widths, one-chain +- phase, 14-bit family
  values, the hex distance sort on f, the Fine mirror lines.
- Renders (work dir .straightedge_work/rb_kaleido/): cmp_final.png, sheet.png, strip.png, motion.png, camera.png
  (sheets from the integer model imodel.py, which runs the microprogram through kaleido.py's emulator),
  rtl_default.png (GHDL, 720p60 decimation 1, black input, every control at its power-up default).

VERIFIED (GHDL renders of the built sources against the integer model; mismatching pixels)
- 720p60 decimation 1 (918,720 px): the power-up defaults (Glide On, Drift 650, Mirrors at the SDK's labelled
  default 818) 0 at 3 engine steps (neither 2 nor 4 steps match: the drift's per-field step and direction);
  Source = Osc 0; bear.png at Camera 100 % 0 (the model fed the tester's own stimulus luma).
- NTSC decimation 1, bear.png at 100 %: 0 on both fields (720 x 243 each), the camera grid of each field being
  the one the other field wrote; the same picture (the centre 4:3).
- 1080i5994 decimation 2, Lattice 30-60-90: 0 on both fields (960 x 270).
- 720p60 decimation 2: defaults 0; Mirrors at 0 with Fine 0 (2-fold reached from the power-up step); Mirrors at
  1023 with Ink 0 (16-fold reached): both ends of the stepped knob.
- Motion and Glide On: power-up captures (Glide On, Drift 650) after 3 and after 6 fields (720p decimation 2)
  match the model after 3 and 6 engine steps exactly (0 and 0; 18,000+ against every other step count), so the
  travel and its direction agree.
- Not rendered: 1080p timing, 576i; real pot noise on the Mirrors hysteresis and the knob holds.
- Model checks: every lattice fold against an independent float reflection fold (< 0.001 period); the rosette
  fold for all six N against a float polar fold; no hard single-row runs >= 24 px (default, P12 0 / 100, Ink,
  Fine, Lattice, Scale 0).

CUT / DEVIATIONS
- Mirrors N = 1, 2, 3, 4, 6, 8 (2 .. 16-fold) instead of the spec's 3, 4, 5, 6, 8, 12: a family needs N DDAs
  for even N and 2N for odd N, so N = 5 (10) and N = 12 (12) do not fit beside 8 per family.  12-fold stays the
  default.
- The fourth family is cut (spec cut order #1); P12 50 .. 100 % squeezes families 1 and 2 instead.
- Fine draws the bar edges only; the mirror lines were cut to fit (~300 LC).  The lines' kinks trace every mirror.
- Lattice families slide but do not turn (commensurability); the lattice turns as a whole.
- Fine lines are 2 anti-aliasing units (2 px at 1080p and 480p, 2 rows at 720p / 1080i / 480i) so no near-
  horizontal line is ever a single hard row.
- Edges are anti-aliased over 1 unit x sigma (0.71 .. 1.41 units, the per-field exponent's rounding).
- 30-60-90 kept; the folded camera address was tested and not used.

NOT SURE OF ON HARDWARE
- Nothing on this chassis is flashed; the engine and loader are windrose's (also unflashed); the generated avid,
  zone and width logic are the heirloom shell's (hardware-validated).
- The whole screen is sharp, full-swing moving edges: the [1 2 1] + 13/16 conditioning is built in; if HD HDMI
  bars show, Ink at Scale 0 is the place to look first.
- A camera block whose filtered luma sits on a level threshold can flicker between two tone steps.
- Knobs act one field late (the engine writes the bank for the next field).
- Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 90.18, SD Analog 81.17, HD HDMI 80.12, SD HDMI 91.17, HD Dual 77.85, SD Dual 92.34, HD Standalone 87.53, SD Standalone 87.70; HD HDMI HSYNC +1.13 ns.

## Status

- HD HDMI re-placed for the encoder pin skew: router2 seed 24 (HSYNC +1.59 ns, data <= -1.05 ns, 84.93 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh kaleido router2 24 hd_hdmi. Screen data: .heirloom_work/rb_kaleido/skew/.
