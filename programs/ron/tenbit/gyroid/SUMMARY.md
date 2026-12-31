# Gyroid — crystal lattices cut on four planes and stacked like cut paper

Tenbit set, from the concept slate (Ron: "let's do kikuchi and gyroid first"). Working files, model and renders:
`.tenbit_work/rb_gyroid/` (notes.md has the block-by-block design log). The sections from "The machine" on describe
v0.1.1; where v1.1.0 differs, the section below decides.

## v1.1.1, 2026-12-31: Ron's answers on the question page

- **Dark parts open to the bare ground.** Where the camera is darker than its own mean the gap grows x 4 in every layer (was x 1 / 1.5 / 2 / 2.5 front to back; bright
  parts keep those), and the widest gap `c_hc` is 1/16 past the last quantile point (was halfway between the last two, about 12 % solid). A gentler x 2.5 was
  tried and still left the front layer's struts standing in black areas.
- A black or flat grey input still gives the plain lattice; K6 0 likewise.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 77.66, SD Analog 80.18, HD HDMI 87.91, SD HDMI 87.91, HD Dual 87.91, SD Dual 86.90, HD Standalone 85.14, SD Standalone 77.85; HD HDMI HSYNC +0.32 ns.

## v1.1.0, 2026-12-31: approved changes from the published-set review

- **The picture carves the lattice instead of clogging it.** The gap was h0 - cf x (1 / 1.5 / 2 / 2.5 front to back)
  with cf >= 0, so any picture could only close gaps. Now cf is taken about the picture's own average (`k_d` =
  cf - `c_kmid`, p_samp; `k_off`, `k_hr`, `k_h1`, p_layer): bright parts close the gaps, dark parts open them, down to
  thin struts. The widest gap `c_hc` comes from the field engine (halfway between the last two points of the Mode's
  quantile table, about 12 % solid, never less than the Fill's own gap; engine scalar `hc`, the old unused `gmin`
  slot). A black or a flat grey input gives the plain lattice. My reading of the open question: dark areas keep thin
  struts, the deeper sheets give way to the dark ground.
- **The average is one number per field** (`k_acc`, one pole over 2^23 px, 4 fields at 1080p, about 24 at 480i;
  latched at the zone start). It was latched every line over 2^21 px, so at 1080p it ran after the picture down the
  screen, and the top of a picture depended on the bottom of the last one.
- **Light follows the crystal only.** `s7_l` = the 4-px difference of the lattice's own sum (`s6_l`, without the
  camera's shift) feeds the light; gradient, coverage and bands keep the full sum. K5 100 % with a picture is now the
  same smooth emboss as on black input: no grey blocks, no vertical streaks.
- **Bands down to 45-pixel cells** (one program word, 104 -> 88): the fade runs from 90 to 45 real pixels instead of
  180 to 90, so S8 works from the bottom of K2 at 1080p, from about 14 % at 720p and 26 % at SD (26, 43 and 55 %
  before), and the default cell has full bands at SD too. No moire seen at K2 0, 20, 35 and 40 %.
- **Turn goes the short way**: the K4 glide takes its difference modulo one turn (13 bits); 57 -> 1000 turns back 28
  degrees instead of forward 332.
- **Same speed in every format** (1080p30 is the reference, bit for bit): `s_spd` = eighths of the step per field (60
  fields 4, 50 5, 30 8, 24 and 25 10), engine input SP; drift, turn sway and axis sway carry three fraction bits. The
  drift is one cell in about 24 s everywhere (12 s at 60 fields before). The Osc counter counts eighths.
- **Top edge**: the first active line loads the camera store instead of easing from the last field's bottom
  (`l_first`, p_src), and that line itself is drawn from its own pixels, because the store still holds the last
  field's bottom. The bottom of the last picture reached 86 rows down at 480p, now none.
- **`k_off` adds only the bits below the sign copies.** Written as x + x / 2 it put the sign on both inputs of one cell
  and the router hung on seed 1 (`dupin.py` finds it).
- **First and last pixel column** (luma) repeat the picture's edge instead of mixing with the ground colour.
- One plain sentence as description.
- Numbers: 6980 cells (6792 before), 25 block RAMs, HD Analog 85.1 MHz (seed 1) / 80.7 (seed 2), latency 48 in every
  mode; field engine 974 of 1024 words, 20,300 clocks. Against v1.0.0 at 1080p30 on black input: power-up and all
  presets differ only in the first and last pixel column (mean difference 0.10 to 0.14 of 1023).
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 85.14, SD Analog 79.46, HD HDMI 84.90, SD HDMI 85.36, HD Dual 81.75, SD Dual 83.81, HD Standalone 84.50, SD Standalone 82.50; HD HDMI HSYNC -0.70 ns.

## The machine
A triply periodic surface F(P) = sum_i amp_i wave(h_i . P + phase_i) (3 .. 6 terms, the Mode's wave-vector set) is
evaluated on four parallel planes 1/6 cell apart along the view axis. Network A is F > m + h, network B is
F < m - h (the ones' complement of the same sum); the nearest covering plane wins, blended once with the next
covering plane behind it, and each plane casts a contact shadow onto the planes behind.
- **Per field** (field engine: a 16-bit-instruction accumulator machine, 944 instructions, one serial 18-bit
  multiplier, register file 256 x 32 in block RAM, ~19,800 clocks, runs during the field):
  - knob glides (1/8 a field, deadband 16 counts);
  - the cell from K2 (exponential) -> per-pixel and per-line steps by timing ID (virtual 1080-line units);
  - the view frame: K3 walks [001] -> [011] -> [111] -> [112], K4 turns it, both sway slowly;
  - per term: per-pixel steps for two plane offsets, per-line step, seed (+ the drift: one cell in ~12 s);
  - the thresholds from P12 through the Mode's 9-point quantile table (solid fraction 10 .. 94 %);
  - scalars: camera gain, light shift, band fade, line-store shift, table gain, flags (double-buffered banks).
- **Per zone** (no avid for 1024 clocks): scalar copy, the 6 wave tables refilled (512 x 8, quarter-sine or
  triangle x gain, ~4.1k clocks), line 0 loaded, the field engine started (watchdog-restarted).
- **Per line**: 6 phase accumulators loaded from the register file in the 64 clocks after each line; seeds advance.
- **Per pixel**: 6 table reads -> signed sum minus the mid = one sample of plane j = c mod 4 every pixel (each
  plane every 4 px, staggered), linearly interpolated between its samples; slopes from the 4-px difference and a
  line store; per plane e = |F| - h + |grad|/2 (covered when >= 0), resolve front / behind / shadow, coverage
  in eighths (gradient-normalised edge), contour bands, palette, then the slope light as a signed luma offset.
- **Stored**: register file, program and data ROMs, 6 wave tables, line store, camera cell store, palettes,
  chroma ring.

## What it draws
At the defaults: Gyroid, both networks, bands on, Fill 50 %, a 330-virtual-px cell seen just off the three-fold
axis. Orange/cream struts of one network and cyan/white struts of the other weave through four receding sheets,
each edged crisply and shadowed onto the sheet below, with contour bands inside the sheets, on a near-black
ground. The slice drifts along the view axis (one cell in ~12 s), so every cut morphs and shapes rise from the
deep sheets to the top; the view sways +-4 degrees (Turn) and a little in Axis. No switch stops the motion.

## Controls
| Control | What it does | Range |
|---|---|---|
| K1 Mode | the surface: Gyroid / Primitive (Schwarz P) / Diamond / I-WP / Pinwheel (chiral {210} weave, replaces Neovius) / Hex (rods) / Checker / Quasi (icosahedral, never repeats) | eighths, edge hysteresis (ends exempt) |
| K2 Scale | the cell size, exponential | 48 .. 540 virtual px (default 330) |
| K3 Axis | the view axis [001] -> [011] -> [111] -> [112] (Quasi passes a five-fold view) | thirds, default just short of 66 % |
| K4 Turn | rotates the lattice in the screen plane | a full turn, wraps exactly |
| K5 Light | flat cut paper .. every sheet embossed: lit on the side facing left (its up-slope), dark on the other, from its horizontal slope | 0 .. +-240 luma codes, spread over the travel (default 20 %: +-48) |
| K6 Camera | the picture raises the fill (x1 / 1.5 / 2 / 2.5 front to back) AND tips the balance between the two networks about the picture's mean brightness | 0 .. 100 % (default 100 %) |
| S7 Network | Double (both lattices) / Single (one lattice at the full Fill fraction) | |
| S8 Bands | On / Off (contour bands inside every sheet) | |
| S9 Wave | Sine / Facet (triangle tables: straight-edged crystals) | |
| S10 Palette | Ember+Ice / Rose+Moss | |
| S11 Source | Video / Osc (the drifting triangle lattice at 3x the camera gain) | |
| P12 Fill | the solid fraction through each surface's quantile table: scattered pieces -> struts -> two solid networks pierced by wells | 10 .. 94 % |

Presets: Gyroid (defaults), Schwarz P, Diamond Facet, Halftone (Hex at fine Scale: the camera halftone), Quasi
Rose, Pinwheel Plain, Wells, Lit Checker.

## Video
The camera luma is tapped at the input: level min(2 (Y/4 - 48), 255), summed over 8-px cells, slewed down the
screen 1/32 a line (a 12-bit cell store), then 1/16 a pixel across. Times the K6 gain it does two things:
1. it lowers each plane's gap h (x1, 1.5, 2, 2.5 front to back), so highlights close the lattice;
2. it moves the mid threshold by half of (level - the picture's running mean), added to the sample sum
   (saturating): brighter than average grows network A, darker grows network B, so the subject is drawn by the
   two networks. The mean is a one-pole average over the active picture (2^21 px), so black input gives no
   shift (the default frame is unchanged) and exposure doesn't matter.
What is recognisable (integer model, 720p): at the default Scale (330 px cells) the bear reads only as a dark
mass on a lighter surround; at fine Scale (the Halftone preset) the bear's head reads clearly. With the selfie at
K6 100 % edges stay clean (no per-line streaks); at full strength the shift tore low-gradient bands, so it runs
at half. Osc substitutes a drifting diagonal triangle lattice for the luma (3x gain): big blobs of one network in
the other, an unmistakable flip.

## Engine
- **Latency**: one sync latency in every Mode and switch state, `processing_delay_clks = 42`; generated
  parity-locked avid; blanking gate; output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16 as running 8-sums with a
  per-line resync, luma [1 2 1]/4, luma 13/16 toward black). The window shows render columns 8 .. W + 7 so every
  plane has a real sample on both sides.
- **Pixel stages**: 1 accumulators; 2 table reads; 3 signs; 4 .. 6 the sum (minus the mid, plus the camera's mid
  shift, saturated to 12 bits); 7 the 4-px difference and the line above; 8 .. 11 |grad| (max + min/2, floor 6)
  and the slope light; 8 .. 9 the plane interpolators and e per plane; 10 .. 23 resolve (front, behind, shadow,
  coverage by a 3-step divider, band stripe, palette, blend + light, shadow); then the output conditioning.
- **Light (v0.1.1)**: per plane, q = sat8((2 x slope) >> e), negatives + 1 (a one-step deadband, so the near-flat
  middle of a sheet gets no light grain), b = clamp(+-q, +-min(lmax, 15)) (sign flipped for network B, so every
  sheet is lit on its left-facing side); the front plane's b x 16 is added to the blend base and the blended luma
  is clamped to 64 .. 940 (output cap ~777 after the 13/16). The palette mix now carries only the band stripe.
  e and lmax come from K5 (Gyroid: e 7 / 3 / 2 / 1 / 1, lmax 0 / 4 / 8 / 12 / 16 at 0 / 25 / 50 / 75 / 100 %; e
  is normalised per Mode, so flatter Modes reach e = 0, a x 2 slope, at the top).
- **Word widths**: accumulators 16, seeds 24, tables 8, sample sum 12, plane value 14 (Q2), slope 13, |grad| 13,
  coverage numerator 15, palette 32 (10/10/10), behind colours 16 (6/5/5), camera cell 12, h1 16, cf 16, running
  mean 38.
- **Multipliers**: the field engine's serial 18-bit one (all per-field arithmetic); pixel path dy x cv (11 x 3),
  (y - 64) x k (11 x 3), the camera k_p (10 x 6); the table fill's radix-4 serial product.
- **Memories (25 EBR)**: register file 256 x 32, program 1024 x 16, data ROM 1024 x 16, 6 wave tables 512 x 8,
  line store 2048 x 8, camera cell store 256 x 16, front palette 256 x 32, behind palette 256 x 16, chroma ring
  256 x 16.
- **First synthesis of the engine core** (the spec's plan, v1): LUT 7,000, FF 4,928, CARRY 2,137, 24 EBR,
  ~11,939 LC estimated. It did not fit; the engine was reworked over four more standalone syntheses
  (`syn/v2` .. `syn/v5`) into the time-shared machine above, 6,964 .. 6,984 LC packed.

## Resolution
The lattice is laid out in virtual 1080-line units from the timing ID, so the cells, tilt and layout are the
same at SD, 720p and 1080p (720p is bit-exact with the integer model; a 1080p2997 frame was simulated for
`hd_default.png`). What differs:
- Sampling is 4 REAL pixels at every timing, so the finest Scale (48 virtual px) is 48 px at 1080p, 32 px at
  720p and ~21 px at 480 lines: about 5 samples a cell along an axis at SD, so below K2 ~15 % SD gets visibly
  coarser (polygonal cuts). The default (330 virtual px) is the same picture everywhere.
- Interlaced timings (480i, 576i, 1080i) are drawn per field with a 2-line step (field_n is tied high on
  hardware, so interlace comes from the timing ID). The NTSC (dec 1) and 1080i (dec 2) sims both render; the
  tester shows the two fields stacked, each the whole picture at half height.
- Edge softness: the output conditioning ([1 2 1] luma, 9-tap chroma) is a fixed pixel count, so edges are
  relatively softer at SD.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 40 (HSYNC +1.54 ns, data <= -1.27 ns, 75.95 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh gyroid router2 40 hd_hdmi. Screen data: .heirloom_work/rb_gyroid/skew/.
- **Shipped HD HDMI placement, final (orchestrator, 2026-12-04).** A wider screen (router1 + router2, seeds 1-100: 177 routes, 7 in the window) found placements with more margin; the vmprog now carries **router1 seed 43** (HSYNC +1.37 ns, data <= -0.94 ns, 85.29 MHz) in place of router2 seed 40. Other in-window choices: router1 s76 (+1.91 / -0.86, 85.14), router1 s45 (+1.00 / -0.94, 87.91). A plain rebuild gives the builder's placement again: re-run `.heirloom_work/skew_tools/install.sh gyroid router1 43 hd_hdmi`.
v0.1.1 built 2026-12-04 through `.kinetic_work/tools/build_queue.sh tenbit gyroid` (router2), NOT flashed.
| Config | Seed | Post-route Fmax | LC |
|---|---|---|---|
| HD Analog | 1 | 79.01 MHz | 7,058 |
| SD Analog | 1 | 81.36 MHz | 7,034 |
| HD HDMI | 3 (seeds 1, 2 missed) | 78.32 MHz | 7,023 |
| SD HDMI | 1 | 76.81 MHz | 7,033 |
| HD Dual | 3 (seed 1 stalled router2, seed 2 missed) | 83.96 MHz | 7,031 |
| SD Dual | 1 | 72.90 MHz | 7,044 |
7,023 .. 7,058 / 7,680 LC (91.9 % at most, +~60 over v0.1.0), 25 / 32 EBR. iceunpack OK x 6.
`out/rev_b/ron/tenbit/gyroid.vmprog` (485,923 bytes, 06:53).
(v0.1.0 for reference: HD Analog 82.91 seed 2, HD HDMI 76.13 seed 3, HD Dual 85.80 seed 3, 6,964 .. 6,984 LC. A first
v0.1.1 netlist missed HD Analog on all 6 seeds (best 70.3 MHz); splitting the light clamp from its sign flip and
precomputing the luma clamp bounds a stage early, both logic-equivalent, closed it. That netlist then built clean
(HD Analog 83.41) but speckled flat sheets at HD; the deadband light above is the final netlist.)
GHDL subtraction scan: 0 files, 0 sites.
Checks (`.tenbit_work/rb_gyroid/`): `imodel.py` is bit-exact with the RTL. v0.1.1 on the final RTL: 0 differing
pixels on GHDL 720p60 (dec 1) frames at the defaults (`rtl_default.png`) and at K5 100 % (3 fields, so mid-glide:
e = 2), and on the 1080p2997 (dec 1) default frame (`hd_default.png`, 2,073,600 px). v0.1.0 (light aside, the same
RTL) was 0 px also at Osc, the selfie at K6 100 %, each of S7 .. S10 alone, P12 0 / 1023, K1 0 / 320 / 704 /
1023 and a motion frame 4 fields later; NTSC (dec 1) and 1080i (dec 2) rendered cleanly. K5 (model, 240 x 135
tiles as on sheet.png; `k5strip.py`, `k5_strip.png`): mean |tile - K5 0 %| = 6.6 / 13.1 / 20.3 / 23.0 at
25 / 50 / 75 / 100 % (S8 Bands, for scale: 23.4); K5 0 vs 100 % per Mode: Gyroid 23.0, Primitive 19.2, Diamond
23.5, I-WP 23.8, Pinwheel 20.3, Hex 21.1, Checker 25.6, Quasi 21.0. The v0.1.1 default frame differs from v0.1.0
by 5.4 / 255 (tile mean; a little more shading). sheet.png, `imodel_osc10.png` and `imodel_selfie10.png` come
from the v0.1.1 model; strip.png and camera.png are v0.1.0 model renders (not regenerated).
Rebuild: `./build_set.sh tenbit gyroid`.

## Cut / deviations
- **Neovius -> Pinwheel** (the spec's first engine cut, the seventh sine): six terms at most; Pinwheel is a chiral
  {210} weave.
- **Gloss cut**; the light is from the horizontal slope only. v0.1.0 used it as a tint (the palette mix toward the
  next sheet's colour) and K5 read as dead; v0.1.1 makes it a signed luma bevel (+-16 codes a step, up to +-240).
- Bands in 3 levels with the fade by shifts; chroma switched at half coverage (luma blended in eighths); behind
  colours 6/5/5 bits (the plane colour x 0.5); the shadow is a max over the planes in front (not a product),
  chroma shadow by shifts; |grad| = max + min/2 with G and h one sample (4 px) behind; small-class table gain 27/32
  by shifts; the glides run in the field engine.
- **K2 floor 48 px** (spec 36): with 4-px sampling an oblique term at 36 px has too few samples a cycle.
- **K6 Camera does more than the spec**: besides raising the fill it tips the balance between the two networks
  about the picture's running mean (half strength), and the level is black-lifted (48) with contrast x 2. That
  is what makes the subject recognisable; the spec's fill-only camera only swelled regions.
- A gap thinner than about 1 px (h < |grad|) closes fully instead of leaving a half-covered seam where the two
  networks touch (the camera / Osc can close the gaps).
- The tester capture shows a 4-px black strip at the left edge: the chassis' sync-vs-avid offset, not the
  program.
- Thin-line check (integer model, runs of 1-row lines >= 24 px): 0 at the defaults, at P12 0 / 100 % in all eight
  Modes and with each switch flipped; 2 runs (<= 42 px) with Osc at P12 0 %, a band sliver where the two
  networks meet with the gap closed.

## v0.1.2: stock LZX SDK rebuild (2026-12-05)

- Latency 42 -> 44 clocks: 2 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together; nothing else changed.
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 83.06 / 87.91 / 83.37 / 85.14 MHz (analog / HDMI / dual / standalone), max 6,984 LC. Not yet flashed on the new core.
