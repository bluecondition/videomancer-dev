MENGER (Straightedge)

v1.1.0, 2026-12-31 (changes Ron approved on the review page; built centrally, not flashed yet; where the text below
differs it describes 1.0.0)
- camera-too-coarse: the camera windows always sit in the two finest levels, 3 and 4 (squares of 10 to 30 virtual px), with
  the weights 1 - Q and Q (c_q, the zoom phase); P12 Depth changes only the carpet. menger.vhd: s_cap is the last cascade
  stage's input, s_cd3 level 3's digit, c_ka0 / c_ka1 / c_kg1 from the cells 3 and 4 in state 15. The selection chains
  through the cascade are gone.
- ink-black-is-white: the Ink half of C_MG_CURVE (menger.py CURVEI) falls evenly from 15 at black to 0 at white; the windows
  merge only below about a quarter of white. s_any / s_pic (one flag per field: a grid write above level 0) choose
  the curve's word 0 while the whole picture is black, so a black input stays the clean lace. 16 grey bars, Ink, power-up
  (% of white): 0 0 0 0 2 10 22 44 44 44 51 32 39 82 61 87 (the dips are the carpet's own big holes); before 90 60 49 0 0 0 1
  29 46 54 56 40 47 90 64 90.
- blank-presets: Nest on in Vicsek Lace and Cantor Dust; Camera 61 % (620) in Cantor Dust and Nested Ink. The proposal said
  40 %, measured with the old Ink curve; with the even one the picture hardly showed at 40 %, and at 75 % black patches
  came back.
- scale-ramp-rewinds: K3's gap is taken modulo its travel (two generations), so Glide goes 1023 -> 0 in one step on.
- same-speed: the zoom step and the Osc lattice in eighths of a 1080p30 field (s_ospd 4 / 5 / 8 / 10 at 60 / 50 / 30 / 24-25
  fields a second; the zoom phase has 2^23 steps to a generation). 1080p30 as before, 720p60 and SD half as fast as in
  1.0.0.
- speed-margin: met by the simpler window path, no further change: seed 16 (the TOML's) HD Analog 78.2 MHz, HD HDMI 80.9,
  HD Dual 80.0; seed 1: 80.9 / 78.2 / 80.8. HD Analog 6,871 cells, 8 block RAMs.
- init-preset: "Init" = the power-up settings, first.
- Checks: 1080p30 black: power-up and all presets (published values) d = 0 against 1.0.0. Latency 24 = declared.

v0.1.0 built 2026-11-29, not flashed.  Flash out/rev_b/ron/straightedge/menger.vmprog.

WHAT IT DRAWS
An endless zoom into the Sierpinski carpet (1916), the face of the Menger sponge (1926), Vicsek's box fractal and
Cantor dust.  Luma only (U = V = 512).  The plane is tiled by a top cell; every cell is split 3 x 3 and the subcells
the rule removes are square holes, recursively (five levels).  The zoom point is a tile corner (Cross: the centre of
its plus), a self-similar point of the rule, so the zoom wraps exactly once per generation (x 3) and never jumps.
Grey: black solid, holes in flat depth greys: the largest white, each finer generation one step darker, a new
generation growing in from nothing (a square opening from its centre) and brightening as it grows.  Every edge is a
straight line, anti-aliased over the first pixel inside it.  Default: Carpet, Depth 75 %, zooming in slowly.

CONTROLS
K1  X       The zoom point across the screen, +-512 virtual px (the carpet slides with it).  Glided.
K2  Y       The zoom point, +-256 virtual px.  Glided.
K3  Scale   A zoom offset of two generations (x 9) over the travel: scrubs the zoom by hand.  Glided.
K4  Rule    Carpet (centre removed) / Vicsek (centre + corners kept) / Cross (centre + edges kept: plus signs) /
            Dust (corners kept: Cantor dust).  Stepped, 8-count hysteresis, both ends reachable.
K5  Drift   The endless zoom, in (right of centre) or out (left).  Hypnos SPEED: still within +-24 counts of the
            centre, else 2^-12 .. 2^-4 generation per field.  Default 680: one generation every 13.5 s.
K6  Camera  How far the held block luma opens the finest cells (see CAMERA).  Default 100 %.  Glided.
S7  Glide   Off: this field's knob values, no easing (+-1-count hold).  On (default): 1/16 of the gap per field
            (never slower than one count, landing exactly), the Drift speed 1/8.
S8  Nest    Flat (default): every hole one flat grey.  Nest: the carpet continues inside every hole, inverted
            (Grey: in the hole's own grey; Ink: the XOR of all levels).
S9  Tone    Grey (default): black solid, depth greys.  Ink: white solid, black holes.
S10 Weight  Bold (default): filled holes.  Fine: a 2-px line inside the edge of every hole (greys lifted halfway to
            white so the drawing reads): a line drawing of the carpet.
S11 Source  Video (default) / Osc: the shell's drifting triangle lattice x 4 about its middle replaces the luma.
P12 Depth   Headline.  The generations drawn, continuous: 0 % = one (the largest holes alone on black, the next
            generation's tiny squares opening as the zoom proceeds), 50 % = two and a half, 100 % = four (holes down
            to about 3 px at 1080p, 2 px at 720p, the full lace).  Glided.

MOTION
One accumulator, the zoom phase Q (20 bits = one generation), stepped once per field (guarded zone start) by the
signed Drift speed.  The top cell is C0min x 3^Q; Q wraps modulo exactly one generation, where the cells relabel one
level down.  Wrap-safe: the cell chain is an exact ceil(P / 3) per level, so the chain from 3 x C0min lands on
C0min's, and C0min (per rule) is the smallest top cell whose x 3 tiling keeps every level-0 subcell the screen can
reach (with the full pan); a field step across the wrap changes the frame no more than its neighbours (checked in
the integer model at every rule).  Each generation's holes grow in continuously (an inset (1 - t) P / 2 on every
side of the growing level, t = frac(Q + depth)), so the zoom and the Depth slider are continuous; holes merging
across shared sides (Vicsek, Cross, Dust) never show a seam.  Zoom in for Drift right of centre.

CAMERA
The camera never bends a line.  Luma (or the Osc lattice) -> the mean of each 32-virtual-px block of a line -> a
vertical one-pole per block column -> 4 bits into a 2 x 32 x 64 block grid in block RAM (rows of 33.75 virtual
lines), two banks swapped per field so the pixel path reads the previous field.  The pixel's own block's value,
through a curve, opens a WINDOW: a square centred in every cell of the finest whole level (weight 1 - t) and of the
growing level (weight t; the two hand over as a generation grows, so the halftone never pops), half-size up to
twice the cell half-size at K6 100 % (neighbouring windows merge in bright areas).  Grey: white windows over the
carpet; Ink: black windows that grow with the DARK (luma 0 = no change), so both tones give a positive portrait.
Every window edge is straight; the only new edges are window and block borders.
Black input or K6 0 = exactly the clean carpet.  25 %: a lean (the brightest blocks open half-size windows);
50 %: the subject reads; 100 %: bear.png is clearly recognisable (head, ears, eyes, nose, muzzle) as a halftone of
the carpet's own cells, in Grey and in Ink.  Osc: a drifting lattice of diamonds of open cells.

ENGINE
- Per field (vblank zone, "no avid for 1024 clocks", after the shared glide): a 45-state sequencer, one small
  operation per clock, one serial 20 x 16 multiplier, one add / subtract loop: the Rule latch, the zoom
  (C0 = C0min 3^Q from a 2^(i/256) table), the exact ceil chain of five cell sizes, the zoom point (a0, v0 mod C0),
  the depth (growing level, its inset), the depth greys, the two window tables (16 entries each, block RAM), the
  Drift.  About 600 clocks.
- Per line: the next line's y (Q6) is fed through the pixel cascade as one extra "y pixel" three clocks after the
  line's last pixel; every level unit and the window stage latch the line's values from it as it passes.
- Per pixel: x DDA (Q4, late wrap mod C0) -> five two-comparator stages (digit + residual per level) -> five level
  units (removed = not mask(dx, dy); the side distances from the residuals (the growing level inset), sides facing
  the cell boundary or a removed neighbour are no edge; coverage clamp(d) over one pixel / a 2-px band) -> the chain
  (first removed level, its coverage, the coverage sum) | the camera grid read, its curve, the window tables ->
  two Chebyshev window units -> tone (T c >> 4) and the window luma -> luma [1 2 1]/4, 13/16 toward black
  (white 775), blanking gate.  Generated avid (the shell's parity-locked start), one latency (20) in every mode,
  virtual 1080-line coordinates from the timing ID (SD shows the centre 4:3).  No per-pixel multiplier except the
  10 x 5 tone blend.

STATUS
- v0.1.0 built 2026-11-29 through the shared queue with router1 (NEXTPNR_ROUTER="--router router1"), every
  config on seed 1.  Not flashed.  All six bitstreams pass iceunpack.
- Post-route Fmax (the builder's routed figure): HD Analog 84.68 MHz, HD HDMI 81.31, HD Dual 82.49 (HD needs
  74.25); SD Analog 84.03, SD HDMI 79.80, SD Dual 85.11.
- 7,125 .. 7,147 / 7,680 LC (92.8 .. 93.1 %): under the 7,250 ceiling, above the 7,000 target.  8 / 32 EBR.
  dupin: no self-add carries.  No emulated read-during-write on any RAM.
- Rebuild: NEXTPNR_ROUTER="--router router1" ./build_set.sh straightedge menger
- Fit history: the first RTL (base 3 and 5, a separate line engine) was ~150 % (LUT 6,729, FF 3,903 standalone);
  its first build after the first round of cuts placed at 8,013 LC (104 %) and failed.  Cuts to the shipped 7,132:
  base 5 and Checker (the spec's cut order), five levels instead of six, the per-line y work moved into the pixel
  cascade as one extra pixel per line, splinter's per-block camera source, a Q4 cascade, growth folded into the level
  units, Dust-only edge suppression, narrower window arithmetic.
- Timing history: the first fitting build missed at 66.9 MHz (router1, six seeds): the window coverage stage had
  seven carry chains in series; it was split in two (same arithmetic, same latency).


CUT / DEVIATIONS
- Base 5 (the spec's S8) and the Checker rule were cut for fit (the spec's cut order); S8 is Nest.  Levels: five
  (the spec's 6-7): at Depth 100 % the finest holes are about 3 px at 1080p (2 px at 720p).
- Zoom point: a tile corner (Cross: its plus's centre) instead of "a hole's corner".  A hole corner is self-similar
  only with one quadrant permanently inside the hole: a flat quarter of the screen that the camera cannot reach and
  whose generation (so its grey) changes at every wrap.  The tile corner puts the whole hierarchy on screen; the
  picture is mirror-symmetric about the zoom point's axes.
- K1 / K2 move the zoom point across the screen (the carpet slides with it); moving it "over the carpet" would
  break the self-similarity that makes the zoom wrap.
- Camera target changed from "depth per block" (tested in the prototype: only holes smaller than a block act as a
  halftone, larger holes cut by block borders read as noise; the bear was not recognisable) to the cell windows.
- Greys: by a level's age (largest white, finer darker, normalised to the Depth), not a fixed four-grey cycle by
  generation (that cycle made the finest pinholes a busy white grid at some phases and the camera pulse).
- Anti-aliasing is over the first pixel inside each edge (holes sit 1/2 px smaller per side): an edge crossing a
  pixel centre then never jumps, which keeps the zoom smooth; the camera windows use a centred ramp.
- Interlaced rasters (480i, 576i, 1080i) halve every distance, so edges ramp over one field line vertically and
  two x pixels horizontally (isotropic in virtual px); Fine lines are 2 field lines tall.
- Resolution: the same picture at SD, 720p and 1080p (virtual coordinates); SD shows the centre 4:3, and the
  finest holes there are about 1.5 SD pixels (they fade in by growing, without sparkle).

VERIFICATION (GHDL renders of the built source, pixel-diffed against the integer model imodel.py)
- 720p60 decimation 1: black input 0 / 918,720 mismatching pixels; Source = Osc 0; power-up defaults (Glide On,
  Drift 680) 0 at two field steps of zoom-in from the start phase (motion runs, in the right direction, at the glided
  speed).  bear.png at K6 100 %: 0.6 % (5,423 px, window sizes in a few blocks) against the model fed bear.png
  directly: the sim's stimulus file (the exact input) is now deleted by the sim wrapper; the same comparison against
  the real stimulus at decimation 2 was 0.
- 480x270 (decimation 2): black 0, bear 0, K4 1023 (Dust) + Ink + Nest + Fine + bear 0 (stepped K4 at both ends).
- NTSC decimation 1 (480i): 0 mismatches in both fields; the centre 4:3 of the same picture, squares square.
- 1080i59.94 decimation 2: 0 mismatches in both fields.
- Glide Off (S7 0) in the Osc, bear, NTSC and 1080i renders (knob values taken at once); Glide On in the defaults one.
- Not simulated: the camera at 1080p, any vsync / blanking / block-RAM hardware behaviour (no sim can see those).
- Renders: rtl_default.png (power-up defaults, 720p), cmp_final.png (model | RTL black | RTL Osc | RTL bear),
  ntsc_1080i.png (one field each, line-doubled); sheet / strip / motion / camera from the verified model.
- Build (stock LZX flow on core 1.0.3, seed 16, 8 of 8): MHz HD Analog 78.21, SD Analog 83.35, HD HDMI 80.89, SD HDMI 80.41, HD Dual 80.03, SD Dual 79.68, HD Standalone 84.83, SD Standalone 83.01; HD HDMI HSYNC +0.30 ns.

## Status

- HD HDMI re-placed for the encoder pin skew: router2 seed 32 (HSYNC +1.60 ns, data <= -1.48 ns, 77.22 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh menger router2 32 hd_hdmi. Screen data: .heirloom_work/rb_menger/skew/.
