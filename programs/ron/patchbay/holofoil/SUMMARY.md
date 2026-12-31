# Holofoil — rainbow holographic foil lit by a moving lamp, the camera stamped in like a security hologram

v1.1.0, 2026-12-31: approved changes of the published-set review
- K3 is Grooves: it turns the grooves of every facet together, half a turn over the knob (after which grooves repeat), 512 = no
  turn; it glides the short way round (pixel stage 22, taken off the lamp angle). It was Pitch, which added into the same number
  as P12. P12 took over its top end: T = 0.42 + 1.92 tilt^1.92, the same at the power-up 55 %, 2.34 at 100 % (it was 1.67).
- The camera's plates show the pattern: the keyer's tag is the camera level and the facet's two tag bits, and each facet turns
  its plate's groove angle by 0 to 16.9 degrees. The line store keeps 4-bit tags. The stars' eight bevels now alternate between two
  tags. Brushed has no facets and stays smooth.
- Edges: the camera's cell store is not read past the last cell (the last 18 columns lost their tone), and the field's first line
  stores each new cell whole instead of slewing from the last field's bottom; the keyer draws no edge for the first two lines. The
  outermost columns are as light as their neighbours (the luma [1 2 1] took black from outside the line).
- SD: keylines are drawn from the window's centre alone, one pixel wide (k_sd), which matches three pixels at 1080.
- Presets, converted to the new P12: Gold Sunburst 716 -> 655, Ablaze stays at 1023, both with K3 at 512; Far Diamonds 700 -> 734
  and CD Rainbow 760 -> 662 with S9 on All, so both light up in colour (they were mostly dark grey).
- K4: a register under 8 counts as the label index only until the knob has first moved (s_k4_live): the bottom of the knob is
  Pinwheel, not Fish Scales.
- One speed in every format, 1080p30's: orbit, breath and Osc drift step by the field's length (f_rate); 60 Hz formats now move at
  half their old speed.
- 48 clocks as before. HD Analog 6,769 cells, 22 RAM; seed 9 91.47 MHz, seed 1 89.48 MHz. The layout moved: the HD HDMI HSYNC check
  that chose seed 9 has to be repeated.

v0.1.0 built 2026-12-06 ([firmware] seed 9), not flashed. Patchbay, concept round 4 (approved by Ron from the
concept renders).

Build (stock LZX flow on core 1.0.3, seed 9, 8 of 8): MHz HD Analog 91.47, SD Analog 83.06, HD HDMI 92.23, SD HDMI 91.46, HD Dual 86.65, SD Dual 89.40, HD Standalone 91.25, SD Standalone 80.79; HD HDMI HSYNC -0.93 ns.

## The patch
    K4 FACET SELECTOR (polar CORDIC + lattice DDAs) -> groove angle phi, facet tag, silver shade
    K1/K2 LAMP + K5 ORBIT LFO + breath LFO -> LAMP VECTOR (second CORDIC: direction psi, distance r; S7 Near/Far)
    P12 TILT -> log T,  K3 GROOVES -> phi of every facet
    COMPARATOR (log domain): log lambda1 = log(2200 nm . T) + log|w(r)| + log|cos(phi - psi)|
    -> ORDER WINDOWS + PRIORITY ENCODER (lowest m = 1..4 with 400 <= lambda1/m < 712 nm; S9 First = m 1 only)
    -> SPECTRAL COLOURIZER (14 steps x 4 order weights; S8 Silver / Gold; no order = the facet's silver shade)
    -> KEYER (dark keylines on facet borders, fine lines between colour steps, S10 Embossed lip toward the
       lamp, Near glint) -> OUTPUT CONDITIONING
    CAMERA (S11 Video) or OSC (S11 Osc) -> 8-px cells x K6 -> vertical + horizontal slews -> four tone levels;
    levels 1-3 are plates turned 22.5 deg a level, the facets showing through (they enter the facet selector).

## What it draws
A pinwheel foil: sixteen grooved sectors to a ring, alternate rings offset half a sector, every facet edged in a
dark keyline with a light lip on the lamp side. Each facet's grooves split the lamp (upper left) into rainbow
bands that curve across the facet (Near); between the bands the foil is mid metallic silver with a faint shade
per facet, and a small white glint marks the lamp. The lamp slowly circles its point (K5) and breathes up and
down, so bands sweep across the facets and whole facets flash on and off. With a camera, the lighter three tone
levels become plates (each its own groove angle, the facets showing through), outlined by the keyer: the subject shows as
plates that flash and change colour as the lamp moves.

## Controls
| Control | Module | What it does |
|---|---|---|
| K1 Lamp X | lamp | lamp across the foil, -960..+958 virtual px about the centre (default 0.32 of the width) |
| K2 Lamp Y | lamp | lamp up and down, -540..+547 px (default 0.34 of the height, where the concept's glint sat) |
| K3 Grooves | facet selector | turns the grooves of all facets together, half a turn over the knob, 512 = no turn; the ends meet |
| K4 Pattern | facet selector | Pinwheel, Sunburst, Diamonds, Fish Scales, CD, Dot Matrix, Stars, Brushed (stepped, end exceptions, label-index default) |
| K5 Orbit | lamp LFO | bipolar: still in the +-24 centre deadband, else the lamp circles its point (120 px) one way or the other, 2^-13 .. 2^-5 turn a field; default ~44 s an orbit |
| K6 Camera | camera | gain on the filtered tone before the cut (0 = plain foil); below 100 % the tone is also pulled toward 0.2 |
| S7 Lamp | lamp | Near: the direction to the lamp changes across the screen, bands curve / Far: one direction, each facet one flat colour |
| S8 Foil | colourizer | Silver / Gold (warmed silver and spectrum) |
| S9 Orders | order windows | First: order 1 alone in calm wide bands / All: orders 1-4 stacked (all presets) |
| S10 Surface | keyer | Flat: no keylines or lip / Embossed: keylines (one pixel wide in SD, three in HD) plus the light lamp-side lip |
| S11 Source | camera | Video / Osc: a slowly drifting triangle lattice stamps plates in the camera's place |
| P12 Tilt | comparator | T = 0.42 + 1.92 tilt^1.92: 0 % mostly silver with colour near the lamp, 55 % about half the facets lit, 100 % every facet ablaze, orders stacked |

## Video
The camera luma is tapped at the input ((Y >> 2) - 16), averaged over 8-pixel cells, scaled by K6 with a
serial multiply, slewed down the screen (one pole, 1/8 a line, the state in a cell store) and across (two one-pole
filters, 1/8 a pixel), then cut at 0.34 / 0.50 / 0.66 of white. Level 0 keeps the foil; levels 1-3 replace the
facet with a plate whose groove angle is 14.3 deg + 22.5 deg x level + 5.6 deg x the facet's tag and whose keyer tag is the
level and the facet's tag, so the keyer outlines the subject and the facets in it, and the lamp lights each plate differently. No input pixel reaches the output.
Osc substitutes tri(x) + tri(y) at 7/8 of full scale, a slowly drifting triangle lattice that spans every tone
level, so all three plate levels appear at once.

## Engine
- Per field (vblank sequencer, zone = no avid for 1024 clocks): glides on K1-K3, K5, K6, P12 (1/8 a field,
  +-2 deadband, the first field takes the knobs whole); the K5 orbit speed (Hypnos decode); orbit cos / sin and
  the breath sine from a quarter-wave ROM; the lamp position; c_ld = 282 + 256 log2 T + 512 + breath;
  the camera gain / offset; the sample count from the measured width.
- Per line (line engine, one sample every 16 px, 16 clocks a sample, for the row after the one shown): two
  scaled-y vectoring CORDICs (8 full + 6 y-only iterations): facet (theta, r) and lamp (psi, distance); a
  leading-one normaliser and the G ROM give log|w|; each sample word {theta, psi, log A, ring radius, lamp
  distance} goes to a 256 x 64 sample RAM, two banks by row.
- Per pixel (stages 20-40): linear interpolation of the samples, lattice DDAs (21), the facet selector (21-22),
  phi - psi folded to a quarter turn (23), -log|cos| ROM (24-25), log lambda1 (26), order / step code ROM
  (28-29), palette ROM (31-32), the keyer from a 2048 x 8 line store (31-33), blend (34-36), output
  conditioning (37-39), blanking gate (40). Generated parity-locked avid (it starts 4 clocks after the source's),
  syncs through a 64 x 4 block-RAM delay ring. The syncs leave 48 clocks after the source, level with the output
  filters' centre, and the output avid and the blanking gate follow that centre (av(44) / av(43)), so the picture
  sits exactly on the source frame: processing_delay_clks = 48 in every mode (GHDL-measured hsync and vsync 48).

## Status
Built 2026-12-06 after the output-timing fix (processing_delay_clks 48) through the stock LZX flow
(`.kinetic_work/tools/build_queue.sh patchbay holofoil`, nextpnr's default router1) with `[firmware] seed = 9`:
8 of 8 configs, no "HD timing not met", every bitstream unpacks (iceunpack). Post-route Fmax (the stock log's
last line per config):

| Config | Seed | Fmax | LC | EBR |
|---|---|---|---|---|
| HD Analog | 9 | 91.37 MHz | 6,642 / 7,680 | 22 |
| SD Analog | 9 | 84.45 MHz | 6,783 | 23 |
| HD HDMI | 9 | 91.37 MHz | 6,633 | 22 |
| SD HDMI | 9 | 89.31 MHz | 6,683 | 25 |
| HD Dual | 9 | 95.28 MHz | 6,763 | 23 |
| SD Dual | 9 | 83.65 MHz | 6,887 | 26 |
| HD Standalone | 9 | 84.95 MHz | 6,707 | 22 |
| SD Standalone | 10 or 11 (9 hung) | 86.11 MHz | 6,852 | 25 |

Why seed 9:
- SD Standalone: router1 hangs on a self-add in the CORE's standalone sync generator: two SB_CARRY cells with
  I0 == I1 in u_core_top.sync_out_gen (s_v_active_start / s_h_active_end into the s_v_field2_blank_end carry
  chain), none in the program (dupin; chromatrope's SD Standalone netlist has the same two). With no seed set it
  hung on seeds 1, 2 and 3 (each killed at 300 s: "remaining arcs" frozen within 4 s), so a [firmware] seed is
  needed. With seed 9 it hung once more and the Makefile's fallback routed it (391 s in all; the stock log does
  not name the seed, so 10 or 11).
- HD HDMI pin skew: none of seeds 1 and 4-44 reached the usual window (HSYNC +1.0..+2.3 ns with data <= -0.6 ns).
  Seed 9 is the best with a positive HSYNC and a solid data margin: HSYNC +0.40 ns, data -2.59..-0.88 ns,
  91.4 MHz; the shipped hd_hdmi.bin is byte-identical to that screened route. (hexbloom at +0.67 was clean on
  hardware.) If HD HDMI shows thin sync lines, this placement is the first suspect.

vmprog: out/rev_b/ron/patchbay/holofoil.vmprog (2026-12-06 20:40). Rebuild: `./build_set.sh patchbay holofoil`.

Size history: the spec's engine as first synthesised (standalone yosys, shell + engine core) was LUT 6,512 /
FF 3,363 / CARRY 2,087 / 23 EBR, about 10,340 packed LC; the log-domain rewrite (no multipliers, two shared
CORDICs at 1/16 of the pixel rate, ROM tables) brought it to about 6,640 LC. A first build of v0.1.0 closed at only
46.8 MHz on every config (a mod-3 divider in the pinwheel's stage 22); bit-exact table rewrites of that and of
eight other multi-carry paths (diamonds' x196, the stars' abs/add/compare chain, the keyer's popcounts, the blend's
subtract, the 13/16 luma, per-row and per-field splits) gave the numbers above (proved equal by exhaustive check,
`edits/eqcheck.py`).

## Checks (working files in .patchbay_work/rb_holofoil/)
- GHDL analyse / elaborate / synth front end clean (check.sh); scan.py (re-run on the fixed sources): "# 0 files,
  0 sites"; dupin on the rebuild's netlists: HD Analog / HD HDMI 0, SD Standalone the two core cells above only;
  no emulate_transparency (every RAM collision-free, no_rw_check).
- Output timing fix (after the first report): the syncs used to leave at 40 clocks, 8 before the filtered
  picture, so the picture sat 8 px right of the source frame (a black strip at the left, the last 8 px of each
  line cut). The chromatrope builder traced the same shell bug; the syncs now leave at 48 and the avid / gate at
  the filters' centre. Renders marked (pre-fix) below are of the same picture 8 px to the right.
- imodel.py is the bit-exact integer model (the RTL's widths, ROMs from holofoil.py). GHDL renders vs the model:
  - 720p60 dec 1, black input, defaults (rtl_default.png): 0 px differ over all 1280 columns with no window
    shift: no left strip, the right edge complete;
  - motion pair, 720p dec 2, K5 max, 3 fields apart (motion.png, pre-fix): 0 px and 0 px;
  - K4 1023 (Brushed, the zone decode's end exception), 720p dec 2 (pre-fix): 0 px; K4 0 = the label index;
  - NTSC dec 1 (rtl_ntsc.png, interlaced stimulus, the two fields stacked): both fields 0 px, all 720 columns,
    no window shift;
  - 1080i5994 dec 2 (rtl_1080i.png, pre-fix): both fields 0 px. The dec-2 raster only shows the top-centre of the frame
    (the vertical scale comes from the timing ID's 540-line fields); the model's full-raster field,
    model_1080i_field.png, shows the whole picture, the same as 720p / 1080p;
  - Osc 720p dec 1 (rtl_osc.png, pre-fix): the same plates; the RTL reads the tone two cells (16 px) ahead of the model's
    approximate camera alignment. Shifted by 16 px, 97.4 % of the picture below row 40 agrees; the rest is on
    plate edges and in the top rows, where the RTL's vertical slew starts from the previous field's state;
  - selfie.jpg 720p dec 1 (rtl_selfie.png, pre-fix): plates follow the figures with clean curved outlines; the photo's
    textured background breaks into many small plates;
  - 1080p2997 dec 1, black input, defaults (hd_default.png, the per-line engine's HD test, re-rendered after the
    fix): 0 px differ over all 1920 columns with no window shift (a 1 px shift gives 739,708). At 100 %
    (hd_crops.png) keylines, lip and glint are clean; in wide bands, where the lamp angle changes slowly, the
    fine lines between colour steps run ragged by a pixel or two (log lambda is quantised to 1/256 octave).
- thincheck (no 1-row hard runs >= 24 px): the lip no longer makes any; what is left are colour bands squeezed
  to one row where a band edge runs nearly horizontal (720p: default 60 px, P12 100 % 38, Stars 24, Pitch max 25;
  1080p: Sunburst 54, Dot Matrix 27, Stars 29, Pitch max 37).

## Cut / deviations
- Nothing from the spec's CUT ORDER was cut: glint, per-facet silver shade, emboss lip, Near's exact distance law
  (r / sqrt(r^2 + 780^2) from a table after a leading-one normalise) and orders 3-4 are all in.
- Engine: the comparison runs in the log domain (no multipliers) and both the facet polar and the lamp vector come
  from CORDICs at 1/16 of the pixel rate, interpolated; the spec's paper plan (multipliers, rsqrt tables) first
  synthesised at about 10,340 LC.
- Lamp model: the concept's lean (a = -0.25 toward the lamp) is folded into the lamp position (the default lamp
  sits where the concept's glint was), so near the lamp the bands match and far from it the band density
  differs a little.
- Silver lifted to 0.15-0.22 of white (concept 0.08-0.15), as the page allowed; the bands stay the brightest.
- Lip: one px toward the lamp in the same row (the lamp's side of the screen centre picks left or right), so
  horizontal edges get no lip (a lip above / below needs future lines and made single-row runs). The keylines sit
  one px right and down of the true facet edge (the 3 x 3 window's centre).
- Fish scales: each scale is an 8-sector fan, not a CD per scale. Dot Matrix: staggered dots, 16 groove angles
  in a slow tri-wave swirl. Stars (new): four-point stars on a 216 px lattice, each point two bevels (two thin
  diamonds) with their own groove normals.
- SD: no reduction of colourizer steps at SD (the spec suggested one); near the glint and in tight bands the
  steps come one or two pixels apart there. 4:3 loses the sides as usual.
- The camera plates sit about 16 px left of the source position (invisible: the source is never shown).

## Hardware unknowns
Hue (palette stored in the hardware U/V convention, never seen on a screen); HD HDMI bars on pixel-rate colour
steps (CD, stacked orders at Tilt 100 %; the 9-tap chroma filter is built in); the per-line engine uses 1,936 of
2,200 clocks a line at 1080p (720p 1,296 / 1,650, NTSC 736 / 858); the residual one-row band slivers could
twitter at 1080i.
