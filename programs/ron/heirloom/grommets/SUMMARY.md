# Grommets — two black keyhole holes drifting down a purple scanline lattice, with fanning stems

**v0.2.0 (2026-12-15): uniform Heirloom controls (bulk run, built 2026-12-16), not flashed.** No per-program review:
the bulk-run rules decided each call.
| Was (v0.1.3) | Now (v0.2.0) |
|---|---|
| K2 Columns (H period), K3 Rows (V period), same law `(512 - k) / 2` Q8 octaves each, HW defaults 364 / 395 | **K2 Columns sets both** (the `pairs.txt` REAL pair, yolk pattern): the rows read K2's glide with the old Rows law at K2 + 31 counts, so **K2 364 gives exactly the old 364 / 395** (rows exponent -59, 1352 lines). Label kept: clockwise still means more columns, and "Spacing" would read backwards (clockwise makes the spacing smaller) |
| K5 Stems (default 1023) | **K3 Stems** (same law, same glide, same default) |
| S8 Palette Violet / Rainbow (default Violet) | **K5 Palette**, 10 steps: **Photo (= Violet, default)** / Rainbow / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| K6 Etch | **K6 Camera** (label only; default already 1023). K4 was already Speed |
| (S8 freed) | **S8 Rows Normal / Double (default Normal)**: Normal = today's ratio (rows at K2 + 31); Double = the rows' rate one octave up, twice the hole rows (half as tall) for the same columns. The still's own equal ratio is only 0.06 octave from today's, so it would not be a visible second setting |
| S10 Negative (default On) | **S10 Invert** (name only, default On): it inverts the zone index, i.e. the whole field (the holes coloured, black at the lattice minima), the same job as yolk's S10 Invert |
| S11 Source default Video | **S11 default Osc** (TOML) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the Osc lattice no longer lurches every 256 fields; same drift speed (no other use of `s_ot`) |

K1, K4, S7, S9 and P12 are unchanged. Rows over K2 (0 / 364 / 512 / 1023), with 1.03 / 1.68 / 2.05 / 4.1 holes
across: Normal 2212 / 1352 / 1106 / 553 lines (old K3 range 2304 .. 576); Double 1106 / 676 / 553 / 277. The rows'
exponent runs -241 .. 271 (Normal) and 15 .. 527 (Double) against the old -256 .. 255, so M = 2^24 / Py gets its own
shift select (`f_shqr`, sh -1 .. 2, the same 4-way mux as before) and INCV / DV one more bit each (19 / 20 bits; max
269.5k / 905k at Double, K2 1023, full Speed). The scroll speed in lines per field doesn't depend on the period, so
Double scrolls the holes at the same px/s. S8 is latched per field as a constant (`z_roff` = 481 / -31), so the
rows exponent stays one subtract and a shift, as before. Glide: five channels now (K1, K2, K3 Stems, K6, P12).

- **Palette steps 2..9** recolour the finished picture (the yolk block: luma band + warm side, 512 x 16 `C_KPAL`
  pasted unchanged into `grommets.py` with `post13 = True`, table identical to yolk's), stages 12-15 between the
  compose and the first output box; black (64 / 512 / 512) off the generated avid, so both boxes still snap back.
  Rainbow is the colour table's second half, as the old switch (`s_pal`).
- **K5 decode** as yolk (`s_k5p` = K5 x 10, step = bits 13..10, hysteresis an eighth of a step, both ends excepted).
  The step flags (`s_pal`, `s_kpon`) follow the step every clock, so they change in the field it latches. The
  default is index 0 (Photo), so the plain zone decode reads the firmware's load value correctly.
- **Presets**: Rainbow Rows (old S8 Rainbow) -> **K5 154**; old K5 Stems -> K3: Open Lattice 0, Negative 800. Old
  K3 Rows dropped; S8 = the ratio nearest each preset's old rows exponent: Rainbow Rows (K3 760: -> 823-line rows)
  **Double** (676 lines; Normal would be 1352), Four Across (K2 1, K3 900: 681 lines) **Double** (1103 lines; Normal
  2206), both logged in `presets_to_redial.txt`. Camera Lace gets **S11 Video** (named for the camera). The other
  seven presets (Clip included) don't set S11 and follow the new Osc default.
- **Latency 16 -> 20** in every mode (`processing_delay_clks = 20`): the sync / avid shift registers are C_LAT
  long, box A takes the palette stage's output with history `s_gav_sr(12)`, box B's input gate `s_gav_sr(14)`, the
  final gate / avid at `C_LAT` - 2 / - 1.
- **Cost** (standalone synthesis vs v0.1.3): LUT 3,715 -> 3,819 (+104), DFF 2,659 -> 2,803 (+144), CARRY
  1,373 -> 1,408, RAM 23 -> 25; `emulate_transparency` 1 -> 1 (the line buffer, read-before-write by design).
  dupin: 0 duplicate-input LUTs, 0 `CARRY I0==I1`.
- **Build** (stock flow, router1, 8 configs, `./build_heirloom.sh grommets`, every config on its first attempt, seed
  1, 81-102 s each): HD Analog 91.52 / HD HDMI 93.80 / HD Dual 96.72 / HD Standalone 97.12 MHz; SD Analog 97.01 /
  SD HDMI 88.93 / SD Dual 84.13 / SD Standalone 92.24 MHz; 6,585-6,786 / 7,680 LC (86-88 %). Block RAM (the build log's "RAMs: n/32"): HD Analog 25, HD HDMI 25, HD Dual 26, HD Standalone 25, SD Analog 26, SD HDMI 28, SD Standalone 28, **SD Dual 29 / 32** (the largest); v0.1.3 was 23 on HD Analog (its standalone synthesis and old-core build agree), so about 27 on SD Dual; +2 for C_KPAL. (icebox_stat reads 3-4 more: it counts every BRAM tile with a routed pin.) iceunpack OK x8; a fresh converter run is identical to the packed `program_config.bin`.
  Output: `out/rev_b/ron/heirloom/grommets.vmprog`; v0.1.3 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/grommets_v0.1.3.vmprog`. The v0.1.3 hand-installed HD configs
  (router2 s110 HD HDMI, router1 s6 / s2 HD Analog / Dual) are not carried over: this is the stock builder's seed 1.
- **HD HDMI line-risk reading** (seed 1, same as shipped): `router1 hd_hdmi s1 Fmax 93.80 MHz | HDMI hs-clk -0.44 data -2.59..-0.97 | analog hs-clk +1.78 data -0.28..+1.57  | same-as-shipped=yes`. A record
  only (not swept, Ron's rule).

**v0.1.0 built 2026-11-04, NOT flashed.** Heirloom from the video clips, from the still
`photos/vid/WIN_20230216_01_27_34_t2p5.png` (clip WIN_20230216_01_27_34 at 2.5 s, 11.5 s long). The still
shows two big black keyhole holes over a purple / blue / magenta lattice of contours built from 9.5-line colour
bands, a bright cyan X of contours crossing between the holes, a reddish "eye" of rings at the bottom centre,
thin black stems leaving the holes' bottom tips and fanning out going down, and a dark green rim on the left
of every black edge, dark red on the right. In the clip the holes scroll down at 224 px/s while the stems and
the bands stay put. Presets are hand-written placeholders.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_grommets/` (`notes.md` has every number).
- **Holes.** Left hole centred at x 537.5, right at 1474.5 (mirror axis x 1006); 545 px wide at the widest row
  (y 297–325), rows 70–581 (511 lines), round sides, pointed top and bottom (superellipse exponent ~1.5).
- **Lattice.** The hole outline is a level set of F = 0.805·tri(x) + cos(y): an H triangle of period 936 px with
  its trough at the centre x 1006 (peaks at 538 / 1474, troughs at 70 / 1942) plus a V cosine of period 1152
  lines with its maximum at y 319.5. Key level T = 0.860 (black where F > T). Fit to the outline: 5.3 px rms
  (`fit5.py`; a cosine H wave gives 16 px, so the H wave is a triangle). The saddles of F are the cyan X, its
  minimum (1006, 898) the eye, so the whole composition is this one field.
- **Stems.** A ridge x′ = |x − 1006| = 381.3 + 0.04223·y + 2.147e-4·y² (quadratic keystone, 1.9 px rms,
  `stemfit.py`), the same in every frame of the clip: a bump 2.10·max(0, 1 − |x′ − xs(y)|/15 px) added to F
  (stem widths 5.6 px rms, `stemw.py`). It joins the hole's upper shoulder from above and leaves the bottom tip.
- **Bands.** Horizontal colour bands of 9.49 capture lines (FFT and a dark-row fit; phase 4.0); the capture is
  line-doubled (rows 2k / 2k+1 match: 16 vs 34 mean row difference), so the band is a 4.745-line-pair sawtooth.
  Inside a band the colour sweeps dark → indigo → blue → violet → magenta → red; the sweep does NOT shift with
  the field (`dom.py`), so the ramp is not summed into the colouriser: colour = TABLE[zone(F)][phase].
- **Rim.** Scanning the rim colour around the hole by angle (`rim.py`): pure dark green (7, 56, 15) on the whole
  left half, pure dark red (41, 2, 1) on the right half, split exactly at the top and bottom; the stems show the
  same polarity (deep blue left, mauve right). That is the sign of dF/dx: a scan-order transient in the
  colouriser input. The chroma lag is only 1.5–4 px, so it is not a capture artefact.
- **Palette.** 12-colour k-means: black 32 %, blue-violet (77, 25, 237), violet (159, 28, 243), maroon
  (77, 19, 47), indigo (50, 21, 134), magenta (146, 15, 146), cyan (61, 187, 236), dark green (30, 73, 47),
  pale blue (162, 187, 239), mauve (126, 90, 108), red (177, 20, 49), green (71, 143, 90). Non-black luma
  mean 87, std 46; saturation mean 66.
- **Serration.** The hole edge moves 22–24 px across each band (widest just after the dark row): the key is
  taken from the band's colour, which the 2-D table reproduces.

## Motion in the clip
- The widest hole row sits at 183 / 297 / 410 / 516 / 630 in the frames 0.5 s apart around the still: the
  V wave scrolls DOWN at 224 px/s (3.73 lines per field), and the t = 0.5 s frame (widest row 999) gives the
  vertical period, 1152 lines (one hole row every 5.1 s). The holes' x, the stems and the bands do not move
  (the stem x per screen row is the same in every frame; the band phase is 3.8–4.5 in every frame).
- The other candidate stills of this clip (0.5, 4.0, 6.0, 8.0, 9.5 s) are phases of the same scroll, so Ron's
  hands were off the knobs during this clip. The clips 01_23_08 (4 min earlier) and 01_16_43 (11 min earlier)
  show the same patch with different colouriser settings: 01_16_43 is a rainbow ring colouriser with bigger black
  regions, which is the Rainbow palette here.
- The program scrolls the V wave at the measured 224 px/s (K4 at 764) with the period, the stems and the bands
  static; a GHDL capture at full Speed is bit-exact with the model's scroll of 14.93 virtual lines per field.

## What it does
1. **Field.** F = GH·tri(x) + GV·cos(y − vt) + stem bump + Etch·luma, in zone units (256 per zone; F = 1 is
   9362 units at Lattice = 1).
   - The H triangle is a beam DDA in half-pixel units, exact, reloaded to ∓GH at every fold (trough / peak,
     every half period).
   - The V term is per line: a 512-entry half-cosine ROM (or a triangle for Diamond) times GV on a serial
     multiplier.
   - The stem bump is GS − min(|x − XL|, |x − XR|, 30 h)·SS; XL / XR come from a second-order DDA per line.
   - The camera (or the Osc) adds ((luma >> 2) − 16)·EG.
2. **Zone and phase.** zone = clamp(F + Holes, 0..32767) >> 8 (128 zones, 95+ black), inverted by Negative;
   phase = the band accumulator (13813 per line pair, 41367 at line 0) >> 13, 8 steps.
3. **Colour.** The 2048 × 32 table (palette, zone, phase) gives Y, U (= Cr), V (= Cb) and a rim term R;
   U is moved by −R / +R according to the sign of dF/dx (the beam direction plus the stem's slope), so black
   edges get the green / red rim.
4. **Output.** Y, U and V through two [1 2 2 2 2 2 2 2 1]/16 boxes (the capture's softness and the HD HDMI
   bar fix), luma 13/16, then the blanking gate. Palette luma is pre-scaled 16/13 and capped at 940.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Lattice | the colouriser gain over the whole field, ×0.25 .. ×4 (512 = the still): flat purple with hairline stems .. black diamonds with thin contour lines |
| K2 Columns | the hole spacing (the H period): 1 .. 4 holes across (512 = the still's 2.05); the stems scale with it |
| K3 Rows | the hole row spacing (the V period): 2304 .. 576 lines (512 = the still's 1152: one row on screen .. two rows) |
| K4 Speed | the scroll of the holes: bipolar, ±8 deadband, square law; 764 = the clip's 224 px/s down, 1023 = 896 px/s, left = up |
| K5 Stems | the stems' strength 0 .. 4× (square law; 512 = the still): none .. thick stems merging into the holes |
| K6 Etch | how far the camera (or the Osc) bends the lattice: 0 .. 2 F per full luma (square law; 512 = 0.5 F) |
| S7 Bands | Fine (9.49-line bands, the still) / Bold (19-line bands) |
| S8 Palette | Violet (the still's table) / Rainbow (three hue cycles of rings, the 01_16_43 clip's colouriser) |
| S9 Shape | Round (cosine rows, the still) / Diamond (triangle rows: diamond holes, straight contours, a diamond eye) |
| S10 Negative | Off / On: the zone index inverted, black at the lattice minima (the eyes), the holes coloured |
| S11 Source | Video / Osc |
| P12 Holes | the key level (the holes' size): 0 % = no black at all, a warm core where each hole was; 40 % = the still; 100 % = black floods everything but the coloured eyes at the minima |

## Video
- **Video mode (the default).** Camera luma ((Y >> 2) − 16 from a one-line buffer) is added to the field, so
  the picture bends the contours, frays the hole edges along its bright parts and pushes the key: at the default
  Etch (0.5 F per full luma) the composition still reads; at full Etch the picture replaces the lattice. With no
  input, Video mode is the still exactly.
- **Osc mode.** A 640 × 540 virtual-px triangle lattice drifting about 75 px/s, at half amplitude, feeds the same
  path: the holes breathe and the contours wobble gently at the default Etch, and Etch scales it.

## Engine
- **Per-field sequencer (vblank zone).** One serial shift-add multiplier, 25 slots (24 clocks each, slot number
  decoded two clocks ahead, operands pre-muxed): the gain GV = 9362·2^((K1−512)/256) and GH = 0.805 GV, the
  half period HP = 936·2^((512−K2)/512) h and the slope SLP8 = 1024 GH / Px (Q8 per h), the first fold and the
  beam start value (a nine-step subtract loop finds the fold at or right of the beam origin), M = 2^24 / Py,
  INCV = M·ys / 256, the speed (Q8 lines per field) and the scroll step DV, the phase at line 0, the stem base
  L0 = 762.6·2^e h and its DDA steps, GS and SS = GS / 30, EG and the Holes offset. A shared glide (1/8 of the gap
  per field, ±2 deadband) on K1, K2, K3, K5, K6 and P12. The exp2 ROM is read four times per field.
- **Per-line engine.** Kicked at each line start (and at zone clock 700 for line 0), computes the NEXT line in
  ~20 clocks: the V phase (+INCV), the cosine ROM address (half wave, mirrored) or the triangle, |W|·GV on a
  16-step serial multiplier, the stem x′ DDA (xs += d, d += dd), the line pairs crossed (0..3 per line) and the
  band phase.
- **Beam.** P = the H triangle times the gain in Q8 h units: ±SLPX per pixel, reloaded at the fold to ∓GH ± SLP8·r
  (r = 1..4 h, four pre-multiplied values), the next fold = fold + HP; the fold event is registered a clock
  ahead. The beam starts 8 px early (the output boxes' group delay), as lozenge does.
- **Pixel path (17 stages).** 2: H + V, distances to the two stems. 3: + Holes, |d| clamped, inside / rising
  flags, luma. 4: nearest stem distance, the stem slope term, etch nibble products. 5: distance × SS, etch,
  the x slope (±SLP8 + the stem's ±SS·256). 6: bump = max(GS − product, 0), + etch, slope sign. 7: + bump.
  8: the table (EBR; the address is the clamped sum's zone, inverted for Negative, with the palette and phase
  bits). 9, 10: fabric copies. 11: compose (U ∓ R, black outside the generated avid). 12–15: the two boxes.
  16: luma 13/16. 17: the gate. C_LAT = 16.
- **ROMs.** The colour table 2048 × 32 (16 EBR), the line buffer 2048 × 8 (4), the half cosine 512 × 12 (2),
  exp2 256 × 16 (1): 23 EBR.
- **Contracts.** The generated avid (parity-locked start); one latency, C_LAT 16, in every mode; virtual
  1080-line coordinates (SD shows the centre 1440 virtual px: both holes stay on screen); the running-sum
  output boxes with the per-line resync; the blanking gate; colours in the hardware convention (U = Cr).
- **Verified (GHDL, 720p60, decimation 1).** The default Video frame with a black input is 99.99 % bit-exact
  with `imodel.py` (mean |diff| 0.00 in 10-bit Y/U/V, at the scroll of three vblank zones; the tester captures
  4 px earlier than the program's avid); a capture at full Speed is 100 % bit-exact at DV = 14.93 lines per
  field; Osc and Video (selfie.jpg) frames rendered (`cmp_final.png`). A knob sweep of every per-field value
  over the full travel of K1–K6 and P12 at every raster stays inside its RTL width.

## Status
- **v0.1.0 built 2026-11-04 with ROUTER2** (`MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh grommets`,
  i.e. `./build_heirloom.sh grommets`). **Build seeds: HD HDMI = seed 3** (seeds 1–2 missed), **HD Dual =
  seed 2** (seed 1 missed); the other four are seed 1. Post-route Fmax: HD Analog 80.03, HD HDMI 79.21,
  HD Dual 76.51, SD Analog 75.23, SD HDMI 65.71, SD Dual 83.51 MHz (SD Fmin 27). 6650–6675 / 7680 LC (87 %),
  23 / 32 EBR. Every bitstream built; `out/rev_b/ron/heirloom/grommets.vmprog` (474043 bytes). **Not flashed.**
- To rebuild from source: `MAKE_TIMEOUT=900 ./build_heirloom.sh grommets` (router2; if HD HDMI misses on
  seeds 1–2 again the builder's retry reaches seed 3).
- Presets are hand-written placeholders; capture Ron's looks with `./capture_preset.sh`.
- No pin-skew seed screening was run: if HD HDMI shows lines on hardware, re-seed that config.

## Deviations from the photo
- The still's analog shimmer (the 4.745-line sawtooth sampled per line, plus noise) is reproduced only as the
  line-pair beat of the band phase; the per-line random variation is not modelled (a jitter was tried and
  rejected: it ragged the hole edges).
- The eye at the bottom centre is a muddy magenta / maroon blob of bands; the still has fine red / blue / green
  rings there.
- The cyan X is cyan / lavender bands; the still's is whiter and hotter.
- The rim term moves Cr only (the still's rim also differs slightly in Cb and luma, mean 4 levels).
- Zone quantisation (0.027 F = 8 px at the hole edge) shows as small steps in the rim; the table's dominant
  colour per cell is a cleaner version of the still's noisy sweeps.
- The hole outline is a triangle / cosine level set (5.3 px rms); the still's hole is a touch wider in its upper
  half, where the stem joins.
- The left 8 px of each line fade in from black (the output boxes' warm-up); the picture is drawn 8 px early so
  the geometry lands in place.
- The oscillator runs at half amplitude: at full it grew the holes about 20 % at the default Etch.
- **Resolutions.** 720p shows the same geometry as 1080p. SD shows the centre 1440 virtual px (both holes stay on
  screen, the outer eyes are off), the bands become 4.2 lines (what the original SD patch had), and the stems'
  keystone is in virtual lines, so it looks the same.

## K6 top +25 % and default 100 % (2026-11-15)

**Bend type**: K6 Etch sets how far the camera (or Osc) bends the lattice field, so the gain was raised 25 %. The K6 default is now 100 % (orchestrator).
- The per-field EG = (k6^2 GV >> 23) + (k6^2 GV >> 25), at most 365 (was 292), in the existing 13-bit c_eg. Full-white etch is at most 93k, far inside the 21-bit field sum.
- Check: `.heirloom_work/rb_grommets/k6b/k6b_cmp.png` (glide bypassed in the scratch copies). At K6 = 100 % a bright camera already pushes most of the lattice into the black key. The +25 % pushes a little more: same picture, slightly blacker, no wrap.
- Build: v0.1.1, router1, all six on seed 1; worst HD 92.65 MHz (HD Analog 93.46, HD HDMI 92.65, HD Dual 95.84); 6,674 / 7,680 LC. `.kinetic_work/k6_builds.txt`: heirloom grommets OK router1 worst-HD 92.65 LC 6674.

## v0.1.2: HW-captured defaults (2026-11-20)

Ron dialled the look in on hardware (v0.1.1), captured with `./capture_preset.sh --defaults`:
K1 Lattice 347, K2 Columns 660, K3 Rows 395, K4 Speed 177, K5 Stems 1023, S10 Negative On, P12 Holes 144 (K6 Etch,
S7-S9, S11 unchanged). K5 is continuous (glided, squared), so 1023 loads as dialled. The vmprog was repacked from
the v0.1.1 bitstreams (only the settings block differs, 222 bytes), so timing, seeds and LC are as in v0.1.1.
Presets are unchanged.

## v0.1.3: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`512 - x` becomes `x - 512`); the simulator
is correct, so every sim showed the intended picture while the hardware differed.
- **Sites fixed** (same widths, now `to_signed(N, w) - x`):
  - lines 515 and 521, the K2 Columns exponent `e2 = (512 - k2) / 2` (515 is read as -e2 for the slope SLP8; 521 as
    +e2 for the half period HP and the stem base / DDA steps). Fixed together, so slope and fold stay in step;
  - line 708, S9 Shape = Diamond: the per-line triangle `2047 - |phase - 2048|`.
- **On hardware, before -> after.**
  - K2 ran mirrored about 512 (0 = 4 holes across, 1023 = 1 hole). Now clockwise gives more, closer holes
    (1 .. 4 across), as designed.
  - Diamond: on hardware the triangle came out negated, so the V term ran 0..-GV: the diamond rows sat half a
    vertical period off and the whole field was lowered by GV, putting the holes / rings at the wrong zone level.
    Now Diamond draws the intended diamond holes and straight contours. Round (the default) is unaffected; the
    Diamonds preset (S9 on) changes.
- **Remaps (keep Ron's captured look exactly).** The decode is `(512 - k2) >> 1`, so `k -> 1024 - k` gives the
  identical exponent the hardware ran (e2 = 74 at both): default K2 Columns 660 -> 364; preset Four Across K2
  1023 -> 1. Note: Four Across was hand-written for the design's direction (1023 = four holes across) but showed one
  hole across on hardware; the mirror keeps the hardware look (one across), so set it back to 1023 if the name should win.
- **Left as-is:** no other audited sites in this program.
- **Build:** router1, all six on seed 1. HD Analog 90.82, HD HDMI 87.67, HD Dual 92.45, SD Analog 93.82, SD HDMI
  93.61, SD Dual 86.29 MHz (builder seeds); 6,687-6,710 / 7,680 LC, 23 / 32 EBR. iceunpack OK x6.
- **Skew:** the builder's HD HDMI router1 s1 sat at **-0.05** / <= -0.88 (negative HSYNC). The netlist places HSYNC
  low: r1 + r2 s1-80 (104 timing-clean) had nothing in the window, so the screen ran on to s160 (198 clean, 4 in the
  window). Installed **HD HDMI router2 s110 (+2.02 / <= -0.94, 74.72 MHz: thin but passing)**; HD Analog r1 s1
  (-0.92 / <= -0.10, data too late) -> **router1 s6 (-1.86 / <= -1.51, 88.73 MHz)**; HD Dual r1 s1 (-1.31 / <= -0.29)
  -> **router1 s2 (-2.09 / <= -1.02, 93.21 MHz)**. Spare HD HDMI router1 s131 (+1.18 / <= -0.60, 95.65 MHz, for wide
  timing margin): `.heirloom_work/rb_grommets/skew/grommets_v013_spare_hd_hdmi_router1_s131.vmprog`.
  v0.1.3 not flashed yet.
