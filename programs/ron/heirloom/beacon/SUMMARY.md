# Beacon — a candle flame and a hyperbolic bell keyed into blue bars

**v0.7.0 (2026-12-16): uniform Heirloom controls, not flashed.** Bulk run (Ron 2026-12-15, no per-program review):
the set's standard plus the draft's moves, decided by the BRIEF's bulk rules. Built 2026-12-16 (EBR-tight tier); the
first build on the stock LZX core (v0.6.4's vmprog was the old core, 6 configs).

| Was (v0.6.4) | Now (v0.7.0) |
|---|---|
| S9 Palette Blue / Ember | **K5 Palette**, 10 steps: Photo (= Blue) / Crimson (= the old Ember, renamed: "Ember" is a shared step) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Beam (knob, x0.35 .. x2.83, default 512) | **S9 Beam Photo / Wide** (default Photo) |
| S11 Source, default Video | **S11 default Osc** (TOML) |

K1 Bars, K2 Columns, K3 Dusk, K4 Speed, K6 Camera (default 1023), S7 Bands, S8 Bell, S10 Halo and P12 Flame are
unchanged. No Mirror or Invert (no free slot). The Controls table further down predates this pass.
- **Displaced control.** No `pairs.txt` line, so K5 Beam became a two-way switch on the freed S9 (rule 2). **Photo** =
  the knob's default 512 (x1, the photo's bell and cone), so the default picture doesn't change. **Wide** = 700
  (x1.47 spread, the wing cone follows), the value of the Wire Beam preset: clearly wider, still the photo's
  composition. Chosen over 1023 (x2.83: the bell fills most of the stage) and a narrow setting (the photo's beam is
  already slim). The switch feeds the micro engine's K5 input port, so the engine's Beam glide (G5, 1/8 of the gap
  per field, hold band -4 .. +3) still eases the flip over ~1/2 s rather than snapping.
- **Palette.** Step 0 Photo = the blue flame / amber bars (Ron's v0.6.1 choice), step 1 Crimson = the old Ember
  (the RTL's shifts, now from K5). Steps 2..9: the shared C_KPAL (kpal_snippet pasted unchanged into `beacon.py`)
  **keyed on the finished stage-20 picture with seaweed's table** (EBR-tight option 1): address = slot & warm (U >= 512)
  & Y(9..5), a plain slice of the stage-20 registers, so the 512 x 16 read sits beside stage 20 and its colour takes
  the box input's place one clock later. **The latency is unchanged (28)**; the cost is that the shared steps show the
  picture **1 px to the right** of Photo / Crimson (invisible). Luma steps of 32 codes instead of yolk's 25.6, as
  seaweed (slightly coarser). post13 (the shell scales luma 13/16 afterwards). Black off the pixel's generated avid.
  The step's flags follow the NEW step in the field it latches. Default index 0, so no load-time decode; every preset
  sets K5.
  - To keep the latency, the box input became a register (x_u / x_v, stage 21) and the pure output register after
    the blanking gate was dropped; luma's [1 2 1] taps moved one stage on.
- **Block RAM (EBR-tight tier).** v0.6.4 synthesises to 29 (SD Dual 33: would not place). Freed bit-exactly:
  - the micro engine's line-value staging RAM (64 x 32, 2 EBR, 25 ports used) now lives in the palette table's 32
    never-read entries (luma bins 0 and 1: the picture's luma is always >= 64). It is 16 bits wide there; the one
    wider value, LF0 (port 18, 23 bits), waits in a register. The copier reads in the blanking, the palette only in
    the picture, OUT writes only staging entries: no address is read and written at once (`no_rw_check`);
  - the camera luma's 256-entry column ring (1 EBR) only ever bridged 8 or 9 clocks: it is an 8-deep register chain
    tapped by the generated avid's start parity (g_sel), as seaweed v0.2.0.
  - Net: -3 + 2 (the table) = 28 on HD Analog, 32 on SD Dual.
- **RTL check** (old and new in one GHDL bench, SD-length lines, random camera luma and chroma, random hsync -> avid
  offsets of both parities, 4 fields, every data_out bit every clock; `.heirloom_work/uniformity/rollout/beacon_work/eq/tb.vhd`):
  Photo + Beam Photo, and Crimson + Wide + Solid / Outline / Halo Close / Dusk 30 %, both in Video. Once the field
  width is measured (fields 2-3, 69,120 active pixels a run): **identical except the first and last pixel of a
  line, luma only, at most 2 codes**. The old ring re-read a stale entry outside the line (column 0 before the line,
  column W mod 256 after it), which reached the edge pixels through luma's [1 2 1]; the chain gives the blanking
  level there. Past the end of a source line shorter than the generated one (the first two fields of the bench,
  before the width latch settles; analog jitter on hardware) the old ring gave stale columns, the chain gives
  blanking. A Vega run against old Photo: every internal stage, sync and blanking sample identical, only the active
  picture recoloured, never below black.
- **Rule 4:** no `s_ot` (no Osc drift lattice).
- **Rule 6:** dupin found 2 LUTs with duplicate inputs: the sign-extended 16 dw + 2 dw (stage 5, wing-cone mask) and
  16 r8a + r8a (stage 6, bell ramp). Both are now computed on the magnitude (negative operands clip to 0 as before).
  Exhaustive GHDL check: 8,192 + 8,192 cases, 0 differ (`beacon_work/selfadd/tb.vhd`). dupin now 0.
- **Presets.** Every preset sets K5 (Red Night 154 = Crimson, its old S9 Ember; the rest 0). Beam: Wire Beam 700 ->
  **Wide** (exact); Red Night's S9 set to Photo (its old Beam was the default); the rest follow the Photo default.
  S11: Photo keeps Osc and K6 25 %; no preset is named for the camera; the rest follow the Osc default; no two presets
  (or a preset and the default load) coincide. No preset lost its look (nothing logged in presets_to_redial.txt).
- **Latency** 28 -> 28 (`processing_delay_clks` unchanged; one latency in every mode and every K5 step).
- **Cost** (standalone synthesis, v0.6.4 -> v0.7.0): LUT 4,395 -> 4,410, CARRY 1,464 -> 1,434, DFF 2,519 -> 2,580,
  RAM 29 -> 28; `emulate_transparency` 0. Packed (nextpnr pack-only): HD Analog 7,227 -> 7,275 LC, SD Dual 7,467 ->
  7,507 LC. RAMs (nextpnr): **HD Analog 29 -> 28, SD Dual 33 -> 32** (32 / 32: no block RAM left in SD Dual).
- **Build** (stock flow, router1, 8 configs, every config done in 57-67 s, so seed 1 with no fallback): HD Analog
  84.65 / HD HDMI 88.21 / HD Dual 89.76 / HD Standalone 83.36 MHz, SD Analog 91.67 / SD HDMI 85.78 / SD Dual 77.92 /
  SD Standalone 85.35. 7,189-7,507 LC (93.6-97.7 %). RAMs (nextpnr): HD Analog 28, SD Analog 29, HD HDMI 28, SD HDMI
  31, HD Dual 29, SD Dual 32, HD Standalone 28, SD Standalone 31. iceunpack OK x8; the config binary is identical to
  a fresh converter run. HD HDMI line-risk record (router1 seed 1, same as shipped): 88.21 MHz | HDMI hs-clk -0.06,
  data -2.28..-0.79 | analog hs-clk +1.62, data -0.37..+1.03.
- `out/rev_b/ron/heirloom/beacon.vmprog` (672,666 bytes, unsigned). Previous: `out/rev_b/ron/_archive/heirloom_2026-12-15/beacon_v0.6.4.vmprog`
  (old core, 6 configs).

**v0.6.3 (2026-11-15), K6 camera pass:** K6 is now Camera (gain on the camera, 25 % = the shipped
strength, default 50 % = 2×); Halo moved to S10 (Edge / Close); Tear is fixed On; the white layer's green
chroma wrap is fixed. See [K6 camera pass](#k6-camera-pass-2026-11-15).

**v0.6.1 (2026-10-30): phase 2 round 2. A blue flame and beam against amber bars, and the camera warped into
the flame; built (all six bitstreams hand-routed and packed), NOT flashed.** v0.6.0's re-seeded build was
HW-checked: the pin-skew lines are gone. See
[Phase 2](#phase-2-v060). Heirloom #26, from
`photos/WIN_20230424_23_53_49_Pro.jpg`. The v0.1.0 version (a hashed blue/black block grid with a
cone and a radial glow) was replaced. The photo is two layers KEYED together, not added: a white
layer (flame, bell, cone, side glows) crossfaded under a blue key (columns × bands, faded around the
light). Presets are hand-written placeholders.

## Phase 2 (v0.6.0)
Ron's notes on v0.5.0 (2026-10-29), and what v0.6.0 does about each:

| Note | v0.6.0 |
|---|---|
| Bars and Columns: 50–100 % more range both ways | K1 Bars x0.5..x2 → **x0.25..x4** (two octaves each way); K2 Columns 657..233 px → **1106..138 px** |
| Dusk: more range at the lower end, squeezing in closer to the tower | below 50 % the blue now closes in on the tower's silhouette: a lift of up to full blue (was +0.6) applied only outside a **squeeze radius** = the tower's half-width on that line (the bell's outer edge, or 40 + gain/2 px on flame lines) + a margin that shrinks from ~630 px at 50 % to 10 px at 0 %. Outside the radius the A-row window opens across the stage and the lift ramps in over D3/4 px (≤ 64 px). The tower itself stays clear. The upper half is unchanged (the dark deepens) |
| Beam: 50 % more range both ways | K5 x0.5..x2 → **x0.35..x2.83**; the bell is now drawn past the right window edge (it was cut at x 1646), and the left wing cone follows the beam (on where the half-width ≥ 176 px, which is y ≈ 790 at the photo's beam, instead of a fixed y 790) |
| Halo at 100 % much closer to the beacon | K6 reach −300..+300 → **−300..+723 px**; above 50 % the ramps' centre also slides from x 930 onto the tower axis (1030), and the glow is no longer confined to the wings, so at 100 % the white ramps in the black rows close to ~100 px from the tower |
| The flame should be centred on the tower (it was offset left) | the flame axis moved from the photo's x 995 onto the bell axis (1030), and the tent is symmetric (both flanks 0.55 · slope gain; the photo's were 0.6 / 0.5) |
| Make incoming video more prominent | Video: the beam interior carries the camera at full contrast (was 31 + 0.88 Y), and the camera at 3/4 shows through the white layer everywhere outside the bell, so the blue bars key over the camera picture. Osc is unchanged (the photo) |
| Speed should also make the bands grow, in sequence, like a sine whose amplitude rises with speed | K4 now also **swells the bands**: the band-table step per line is modulated by a travelling wave (triangle, wavelength 600 lines), so each band in turn grows and shrinks. Depth 0 → 0.9 of the step with \|speed\| (0.22 at the default speed), travel 2 phase units per speed unit per field (~2 lines/field at the default, ~9 at full), direction follows the roll |

Defaults still give the photo in Osc (preset Photo), apart from the centred, symmetric flame. The
default frame in Video now shows the camera in the dark areas.

**Round 2 (v0.6.1)**, from Ron's notes on the re-seeded v0.6.0 (2026-10-30). The lines were gone. In Blue mode
the bars looked magenta and the beam and flame red. The photo's violet blue (48, 48, 255) reads that way on
HDMI. He wanted more contrasting, complementary colours, and chose "blue flame, amber bars". Ember was OK.
He also asked for the incoming video to be mapped into the flame, distorted to its shape rather than 1:1.

| Note | v0.6.1 |
|---|---|
| Blue palette: blue flame and beam, amber bars | the white layer (flame, beam, halo, camera) keeps the photo's luma and is tinted dodger blue (Cb : Cr = .35 : −.186) at 90 % of the gamut-limited saturation, so the core stays white-hot and the glow goes deep blue; the key (bars) is amber, from the photo's near-black floor to (245, 118, 18) |
| Ember stays | Ember now derives from the same ROMs: the key turns crimson (amber's Y / 2, Cb / 4) and the white layer warm (Cr +L/4, Cb −L/4, without the photo's slight green). Close to v0.6.0's Ember |
| Video mapped into the flame, distorted to its shape | a 64 × 64 × 4-bit thumbnail of the camera (each texel the mean of 4 pixels, one row per 1/64 of the field) is warped into the flame: on every line the thumbnail's width spans the flame's width (32 texels per half-width; the width comes from a per-line table of the flame's half-width at gain 1 and a P12 curve), its height runs from the flame tip (ys 13) to the base (ys 440), and it follows P12's size and the sway. The flame's level is multiplied by (texel + 4) / 16, so bright parts of the picture blow out to white in the core and dark parts carve into the flame |
| (follow-on) | the camera background outside the bell dropped from 3/4 to 1/2: with the blue palette it competed with the flame |


## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. Beacon had no camera-strength control, so
K6 is new (**v0.6.3**).

- **What K6 does.** A gain on the camera luma right at the input, before the luma ring and the flame
  texture capture, so all three camera uses follow it: the bell interior, the camera background
  outside the bell (1/2) and the thumbnail warped into the flame. Three input stages: 8-bit luma above
  black, × gain (quarters, an 8 × 4 product in its own stage), back over black and clipped. The ring and
  the capture index by column, so nothing moves. In Osc, the same gain scales the photo's beam shading
  D (stage 7, one 8 × 4 product), so K6 stays live; the **Photo preset now sets K6 to 25 %**, which is the
  photo's shading exactly.
- **Gain law.** The micro engine glides K6 in its old Halo slot (G6: 1/8 of the gap per field, hold
  band −4..+3, snapped on the first field) and sends the gain in quarters on a new field port (OUT 37):
  G6 / 64 below 50 % (0 .. 1.75×), 2 + (G6 − 512) / 512 above (2 .. 2.75×).
  - 0 % = a black input: dark bell, no camera background, the flame dimmed to 5/16 by its black
    thumbnail.
  - 25 % = 1×, the shipped strength.
  - 50 % = 2× (default): the camera fills the bell and shows bright behind the bars; the flame is
    white-hot with the picture carved into it. Still reads as Beacon (the flame stays the brightest thing).
  - 100 % = 2.75×: the camera's mid-tones clip to the blue-white top of the white layer.
- **K6's old function.** Halo moved to **S10** (IN port 23, read by the field program instead of the
  glided K6): Edge = the old K6 50 % (the photo), Close = the old K6 100 % (the ramps re-centre on the
  tower and close in). Halo's lower half (−300 px of reach) did almost nothing on the sheet, so the two
  states keep what mattered. The old **S10 Tear** was the weakest control (Tear On and Off are nearly the
  same picture on the sheet) and is **fixed On** (the photo). Presets: Red Night and Night Falls had Halo
  78 % / 88 %, now Halo Close.
- **Micro program.** 509 / 512 words (+9): the CAMG block and `LD IN HALO`. ISS-checked: CAMG 0 / 4 / 8 /
  10 / 11 at K6 0 / 256 / 512 / 768 / 1023; XEC 930 (Edge) / 1029 (Close).
- **Fixed on the way: the white layer's chroma wrap.** The v0.6.1 white-layer ROM stores its chroma
  halved and the RTL carries it in 8 signed bits, but the blue tint's halved Cb reached 157 for levels
  58..110, so it wrapped negative: the camera's mid-tones and the flame's mid levels came out GREEN on the
  RTL (the integer model doesn't wrap, so the model sheets looked right; v0.6.1 / v0.6.2 were never
  simulated in RTL or flashed). `gen_hook.py` now caps the saturation at 127 / (0.35 · 448) = 0.81 of full
  scale (hue kept); no RTL change.
- **Fit.** The first cut (a fabric glide, Q.4 gains) packed to 7709 LC, over the chip. Moving the glide
  into the micro engine and using quarter-step gains: 7541 LC (pack-only, HD Analog; v0.6.2 7422).
- **Sheet:** `.heirloom_work/rb_beacon/k6/k6sheet.png` (selfie, 720p60 at decimation 1, because the line
  program needs ~715 clocks and decimation 2 gives 704).
- **Build (v0.6.3, 2026-11-15):** router1, **seed 1 on all six configs**. HD Analog 84.13, SD Analog
  87.75, HD HDMI 85.93, SD HDMI 81.01, HD Dual 80.44, SD Dual 82.45 MHz (worst HD 80.44). 7549-7580 /
  7680 LC (98.7 %), 29 / 32 EBR. The HD HDMI pin-skew placement was not screened for this netlist; if HD
  HDMI shows the hsync red lines again, re-screen router2 seeds as in v0.6.0 / v0.6.1. **Not flashed.**

## Reading of the photo (measured)
The work is in `.heirloom_work/rb_beacon/` (notes.md):
- `chan.py` / `rows.py` / `grid.py`: the layer split and the band and column structure.
- `meas_flame.py` / `meas_bell.py`: the flame and bell fits.
- `fittab.py`: the fade tables.

**Two layers.** P = (R+G)/2 is a white layer L, grey-green in the mid tones (G = R + 13..19).
Q = B − P is a blue key k. The colour is a crossfade, out = L·(1−k) + blue(k):
- at (1150, 197) a k ≈ .5 cell is (33,48,133) = half blue + half L (25,49,32);
- at (1850, 197) a black row shows white L (254,255,250) under a pure blue row (50,48,255).

**Flame.**
- Centre x 992–999, an asymmetric tent across x: left slope 2.0–2.8 (mean 2.4) and right 1.95–2.05
  per px; the left flank is steeper in x order.
- The peak profile rises 1.8 per line from the tip (y ≈ 13) to about 365 at y ≈ 250 (core ≥ 245 is
  an almond, half-width 52) and 270 at y 388.
- Neck y 395–440, then a dark rounded cap at (1030, 455–470).

**Bell.**
- The outline is a hyperbola about x = 1030.5: half-width hw(y) = 36.45 + sqrt(150² +
  (0.62(y−395))²) − 150, rms 0.97 px over y 440..792.
- A bright Gaussian line outside (peak 190–245, FWHM about 20 at the top and 12 lower, the right side
  wider) and a dark line about 22 px inside (level 70–85).
- The interior rises from 50 at y 470 to 255 at 590.

**Cone.**
- The same hyperbola continues as the right edge (1215 at y 800 to 1363 at 1060).
- It is shaded D(x) = 28 + 1.75·|x − 1176| (bright to x 1048, a valley at 1176, rising into the
  right line), independent of y.
- Inside the cones, lit cells carry blue: k .38 / .22 on the left wing, and .32 on the right column,
  ramped in over y 640..810. These are the lavender wedges.

**Edge glows.** White ramps at the screen sides, in black rows only: L = 128 + s·(|x − 930| − Wv),
with s = 2.1 on the right and 1.7 on the left. Wv follows the band cycle (843 → 1015), so the ramps
draw ")" arcs.

**Blue key.**
- **Columns.** A horizontal pulse wave of period 391 px rises at 84, 470, 862, 1253 and 1646 and stays
  high for 246 px.
- **Window.** Blue rows (class A) show blue only for x < 880 and x ≥ 1648 (the stage of the beacon
  is two periods wide). Black rows (class B) show blue in the low part of the pulse: a checker on
  the right, bars on the left.
- **Band cycle.** 742 lines: a 110-line blue band, a stripe zone with a 27.2-line period (wider at the
  zone ends), a 40-line blue band, and a 188-line black band. It restarts after a 70-line hold, so
  y 0..180 is all blue.
- **Fade.** The blue dies out around the beacon, more lower down. It is fitted as two 32 × 31 knot
  tables (64 px × 36 lines; rms .044 / .054).
- **x order.** After each cut the blue rises with an RC lag (tau 6–15 px). Before each cut it rings
  with a bright pre-shoot (+.22..+.25 for 3–6 px): the bright blue verticals at x 84, 862/880, 1646.
- **Tear.** The fade edges jitter per line (sd 22 px, lag-1 correlation .72). Sparse 1-line blue
  tracking lines cross the flame and bell.

## What it does
1. **White layer.**
   - The flame is a per-line peak and two slopes, run as a DDA from the flame axis. Below a toe
     level it falls at half slope. A flicker LFO scales the gain and a sway LFO bends the top.
   - The bell is the hyperbola half-width per line from a profile table (scaled by K5). The outline is
     a Gaussian of the distance to it: σ 15 outside on the right, 18 outside on the left, 23 inside.
   - Inside the bell: a ramp × a per-line level × the source (D shading in Osc, camera luma in
     Video). Above y 455 the neck cap (a notched arch) replaces the ramp.
   - The cone's wing key, and the edge-glow ramp in black rows outside the stage.
2. **Blue key.**
   - Raw key: the fade value in its window. Blue rows take max(fade, wing cone); black rows take the
     fade where the column wave is low.
   - Then an x-order RC lag (a one-clock IIR, 1/16 in blue rows and 1/8 in black rows), the pre-shoot
     spike before each cut, and the forced blue in the left column and on the tracking lines.
   - Where the flame is bright (above level 300) it burns through the blue.
3. **Mix.** Colour ROMs for both layers (the photo's ramps: green mid tones for L; blue for k, with
   R and G only above k ≈ .5), then out = L·(1−k) + B(k).
4. **Output.** The shell conditioning and the blanking gate on a generated avid.

## Controls
| Control | Photo element | Function |
|---|---|---|
| K1 Bars | the vertical band cycle | band-cycle frequency ×0.25 → ×4, exponential (the photo's 742 lines at 50 %) |
| K2 Columns | the 391-px blue/black columns | column period 1106 → 138 px, exponential (391 at 50 %) |
| K3 Dusk | the fade of the blue around the light | 50 % → 0 %: the blue closes in on the tower (full lift outside a squeeze radius that shrinks onto the tower outline); 50 % → 100 %: the dark deepens (−0.6) |
| K4 Speed | motion | bipolar, still in the centre ±8: the bars roll down (up below centre), 1.4 lines/field at the default, and swell in a travelling wave whose depth rises with \|speed\| (0 → 0.9); the flicker and sway rates rise with \|speed\| |
| K5 Beam | the bell and cone | hyperbola spread ×0.35 → ×2.83; the left wing cone follows it |
| K6 Camera | the camera (v0.6.3, K6 camera pass) | a gain on the camera luma (bell interior, background, flame texture) and, in Osc, on the photo's beam shading: 0 % = a black input, 25 % = the shipped strength, 50 % = 2×, 100 % = 2.75× |
| S7 Bands | the stripe zone | Stripes (photo) / Solid (the zone becomes one blue band) |
| S8 Bell | the bell interior | Solid (photo) / Outline (only the outline, the neck and the flame) |
| S9 Palette | the colours | Blue (v0.6.1: a blue flame, beam and halo against amber bars) / Ember (crimson bars, warm white) |
| S10 Halo | the white ramps at the screen sides | (v0.6.3, was K6) Edge = the old K6 50 % (the photo) / Close = the old K6 100 %: the ramps re-centre on the tower and close in on it. The old S10 Tear (ragged fade edges, tracking lines, line noise) is fixed On |
| S11 Source | the beam interior, the flame | Video (default: the camera fills the bell and cone at full contrast, shows at 1/2 through the dark outside the bell, and a 64 × 64 thumbnail of it is warped into the flame) / Osc (the photo's shading, a plain flame) |
| P12 Flame | the flame (headline) | 0 % = a small ember (gain .15, height .55); 40 % = the photo; 100 % = a towering flame (gain 2.4, height 1.8, wider glow) burning through the bars |

Defaults: K1–K3, K5, K6 at 512; K4 at 635; P12 at 410; all switches at label 0.
Presets: Photo (Source = Osc, Camera 25 % so the Osc shading is the photo's), Small Flame, Blaze, Wire
Beam (Bell Outline, wide beam), Red Night (Halo Close), Night Falls (Dusk 0, Halo Close), Swell (Speed
98 %, Bars 68 %).

## Video
The photo's beam is an oscillator shading (the D valley), so the camera replaces that shading. The
interior of the bell and cone is ramp × level × camera luma (full range since v0.6.0). Outside the
bell the camera at 1/2 (3/4 in v0.6.0) is max'ed into the white layer, so it shows wherever the key is
low (the black rows, the stage around the tower) and the bars crossfade over it. Since v0.6.1 the flame
carries a 64 × 64 × 4-bit thumbnail of the camera warped into its shape (see Phase 2, round 2). The bars, flame and outlines
stay generated, and every other control acts the same in both modes. Osc substitutes the photo's
D(x) shading and has no camera background.

## Engine
- **Micro engine.** It does the per-field and per-line maths.
  - The program is assembled by `.heirloom_work/rb_beacon/masm.py`, whose ISS is the spec.
  - A 24-bit accumulator; a 256 × 32 register file in block RAM holding the six control curves
    (33 points each) and the field state; a 512 × 32 uROM; one instruction per clock (F/D/R/E).
  - A radix-4 serial multiplier and a serial shifter (8 or 1 places per clock); MAX/MIN take one
    stall clock.
  - The assembler inserts the hazard NOPs: an ST is invisible to the next two instructions, and
    OUT acts one clock after E.
- **Field program** (vblank zone):
  - the control glides (snapped to the knobs on the first run);
  - the curve lookups;
  - the column phase, increment and spike windows;
  - the flame gain, height and slopes;
  - the LFO phases and the band roll.
- **Line program.** Kicked at each line start, it computes the NEXT line in at most about 615 clocks
  (inside SD's 720-clock active line). It produces:
  - the band class and edge-glow reach from the band table;
  - the fade knot row and weight (a knot loop lerps 32 knots into a ping-pong knot RAM);
  - the flame peak, slopes and start level;
  - the bell half-widths, interior and outline levels from the Y2 table;
  - the neck cap and notch;
  - the wing-cone ramp;
  - the AR(1) jitter, line noise and tracking line.

  The values go through a staging block RAM, and a copier moves them into the line registers in
  the blanking.
- **Pixel path.** 28 clocks, one latency in every mode:
  - 0: the DDAs (layout x, shape x, column phase, flame level, slope side);
  - 1–2: pixel units and region flags, the flame toe, the burn level, the knot address;
  - 3–7: bell distances, D shading, edge glow, neck cap, the knot lerp, Gaussian outline,
    wing cone, camera luma;
  - 8–9: Dusk, line and interior products, raw key;
  - 10–14: RC lag, pre-shoot, forced blue, burn-through, white-region max, line noise;
  - 15–20: colour ROMs, Ember, the keyed mix;
  - 21–28: the shell's chroma [1 2 2 2 2 2 2 2 1]/16 (two 8-box sums), luma [1 2 1] and 13/16,
    and the blanking gate.
- **v0.6.0 changes.**
  - Microcode (483 / 512 words; the line program ≤ 651 clocks, still inside SD's 720-clock active line):
    - field: the swell depth AMPD = 0.9 · \|speed\| / 512 · DVL and its phase SWP += 2 · speed; Dusk's
      squeeze margin MSQ = 10 + 1.2 · K3, its lift D3P (0..255, ·3/4 below 50 %) and darkening D3N;
      Halo's reach (two slopes) and the ramps' centre XEC; the flame-line radius FSQ = MSQ + 40 + G64 / 2;
    - line: the band step DVL + AMPD · tri(SWP + 109 y) (TRI subroutine shared with the LFOs); the
      squeeze radius RSQ (port 33, MSQ + HWW on bell lines, FSQ above); HW clamped at 900; one flame
      slope; the wing-cone flag and VR ramp from HW instead of y.
    - The A-row spike windows (WA3 / WA6) moved out of the microcode into the zone constants.
  - Pixel path, same 28-clock latency: shape x is now measured from the tower axis (xv0 −16480 HD /
    −12356 SD, bell offset 0, D valley 146 / 109); stage 4 `adb − RSQ`; 5 the lift ramp and the window
    flag; 6 min(ramp, D3P), the edge glow max'ed everywhere, the outside-bell flag; 7 lift + D3N;
    8 the camera background; 9 it is max'ed into the flame / glow value; 11 no A-row pre-shoot where
    the window opened. The right wing no longer replaces the bell.
- **v0.6.1 changes.**
  - Microcode (500 / 512 words, line program ≤ 715 clocks): the control curves shrank to 17 points (16
    segments) to make room for a seventh, UWF (the texture's width scale against P12); per line the flame
    half-width RW (C_PK bits 15..9) gives the texture step TDU and start TU0, and the row TV is clamped
    0..63; the tracking-line end port is gone (the lines are a fixed 512 px); the sway's SD scale (AF) is gone.
  - Texture: capture in `p_src` (column accumulator, 4-pixel sum, row accumulator, writes straight from
    the sum into a 4096 × 4 RAM = 4 EBR, `no_rw_check`); read: the u DDA (16-bit, modular) at stage 0, the
    column clamp at 1, the address at 2, the RAM at 3, fabric at 4, and the flame × (texel + 4) / 16 in
    stage 5 (Osc: × 1).
  - Palette: C_LC holds the blue white layer with its chroma stored halved (8-bit path, doubled at the
    mix); C_BC the amber key; Ember is two shifts and two muxes.
  - Fit: the first cut packed to 7531 LC (98 %) and HD Dual missed every seed. Recovered by: merging the
    micro engine's two B-operand registers into one selected in the R stage (also shortens its
    critical path, the ALU, which was routing-bound), the narrow white chroma path, the flame multiply
    folded into stage 5, the texel-row clamp in microcode, unregistered capture writes, a narrower
    capture sum, fixed-position A-row spike windows, fixed-length tracking lines, no AF. 7325–7343 LC.
- **Contracts.**
  - damier's generated avid.
  - Virtual 1080-line coordinates from the timing ID: shapes are sized to the height and the column
    layout spans the width.
  - All delay rings and the staging, knot and register RAMs carry `no_rw_check`.
- **Fit history.**
  - Hard-wired sequencers: 13053 → 11003 LC.
  - The micro engine: 9765 → 7916 LC.
  - Glides, LFOs and roll in microcode; staged line values; the serial shifter; flags in the ring's
    spare bits; narrowed products (6-bit line levels, 5-bit knot weight, 5-bit white-layer chroma
    weight): 6806 LC. Tracking lines restored: 6875 LC.
  - Timing restructures (difference-DDA slope side, fabric-registered RF read, registered advance
    flag, delayed OUT, MAX/MIN stall, split neck-cap product): from 62–69 MHz to 77–84 MHz at
    7098 LC.

## Status
- **v0.6.2 built 2026-11-01: output-filter resync fix, NOT flashed.** The output running-sum filters now take neutral input off the generated avid and snap back to neutral once the box is full of blank samples, so a glitched block-RAM / clock sample can no longer leave a permanent wrapped colour offset (fern_diag hardware capture 2026-11-01). The gate bit rides a spare bit of the chroma ring. The earlier hand-routed v0.6.1 bitstreams are gone; the builder closed all six on seed 1. Post-route Fmax: HD Analog s1 86.30, SD Analog s1 81.38, HD HDMI s1 89.34, SD HDMI s1 91.14, HD Dual s1 81.75, SD Dual s1 83.13 MHz; 7405-7422 / 7680 LC. Earlier hand-installed HD seeds are gone (new netlist).
- **v0.6.1** built 2026-10-30. **All six bitstreams were routed by hand and packed** (`vmprog_pack.py`); a plain
  `./build_heirloom.sh beacon` will NOT reproduce them, and the builder's router2 misses HD timing on most
  seeds at this fill.
  - Seeds: **HD HDMI = router2 seed 23** (79.47 MHz; HDMI HSYNC +1.94 ns, data ≤ −1.43: the most positive of
    the ~60 HD HDMI seeds screened that also met timing, none reached +2.2); **HD Analog = router1 seed 12**
    (88.24 MHz; HDMI HSYNC −1.49, data ≤ −1.11); **HD Dual = router1 seed 1** (87.14 MHz; −1.90, ≤ −1.57);
    SD Analog / SD HDMI = router2 seed 1 (70.01 / 79.72 MHz); SD Dual = router2 seed 2 at --freq 27 (60.37 MHz).
  - Router1 routes this netlist far better than router2 (HD 81–92 MHz on almost every seed, against 63–81),
    as CLAUDE.md says for engine programs; its HD HDMI placements put HSYNC at −1.3..+1.7, so HD HDMI
    stays on router2's seed 23.
  - The pin-skew picture for beacon: +1.29 showed lines (v0.6.0 s2); +2.31 (v0.6.0 s42) and +3.09 (v0.5.0) were
    clean. +1.94 is untested: **if HD HDMI shows lines again, re-pick from `skew/v063/screen*.txt`** (or screen
    more router2 seeds).
  - To rebuild: `skew/v063/<config>/bitstreams/<config>.json` are the netlists (regenerate with make if the RTL
    changes); `skew/v063/route1.sh CONFIG SEED` (router2) and `route1r1.sh` (router1) route them;
    `pack_v061/` is the staging directory (program_config.bin + bitstreams/) for `vmprog_pack.py`.
  - 7325–7343 / 7680 LC (95.6 %, FULL), 29 / 32 EBR, iceunpack OK × 6, no `emulate_transparency`, no CARRY
    I0==I1.
  - `out/rev_b/ron/heirloom/beacon.vmprog` (509,573 bytes, unsigned). **NOT flashed.**
  - Verified: GHDL analysis / elaboration / synthesis front-end; the micro program in the ISS; the integer
    model with the palettes and the flame texture (`.heirloom_work/rb_beacon/p2/sheet_v062.png`,
    `v061_flame_crop.png`). The RTL was not simulated.
  - v0.6.0 sources: `.heirloom_work/rb_beacon/beacon_v11_060.vhd`, `masm_v6_060.py`, `imodel_060.py`,
    `gen_hook_060.py`, `hook_tail_060.py`.
- **v0.6.0** built 2026-10-29 with router2, **seed 1 on all six configs** (first attempt, no retries).
  - **First flash (HD HDMI, 2026-10-30): "the hsync red lines problem"** (per-line U/V swaps from the
    HDMI TX pin placement, memory hdmi_tx_placement_skew) on HD HDMI **seed 2**, HSYNC +1.29 ns / data
    ≤ −1.24, which sits inside the usual +1.0..+2.2 window. Reference: v0.5.0's HD HDMI seed 1, which Ron
    saw without lines, re-routes byte-identical at **HSYNC +3.09** / data ≤ −0.69. So for this netlist the
    clean side is further right than the rule says.
  - **Re-seeded and hand-installed (vmprog repacked; a plain rebuild will NOT reproduce these):**
    - HD HDMI = **seed 42**: 77.94 MHz, HSYNC +2.31, data ≤ −1.38. The most positive of 46 screened seeds
      (the builder's seed 1 was +0.18; s35 +1.46 misses timing).
    - HD Analog = **seed 14**: 80.71 MHz, HDMI HSYNC −2.02, data ≤ −1.92. The builder's seed 1 (+0.80,
      data ≤ +0.08) broke the data rule. No HD Analog seed in 1–17 is positive with clean data.
    - HD Dual stays **seed 1**: −2.75, data ≤ −1.73.
    - Screens: `.heirloom_work/rb_beacon/skew/screen_hdmi.txt`, `screen2.txt`, `screen3.txt`; v0.5.0
      reference in `skew/v050/`. The line-showing build is kept in `skew/shipped_v060a/`.
    - To re-route: the HD jsons are in `.heirloom_work/rb_beacon/skew/<config>/` (regenerate with make
      if the RTL changes), then `skew/route1.sh hd_hdmi 42` etc. and `vmprog_pack.py`. Re-routes are
      byte-exact.
  - Fmax, post-route (MHz; SD needs 27):

    | Config | Fmax |
    |---|---|
    | HD Analog | 80.71 (s14) |
    | SD Analog | 65.07 |
    | HD HDMI | 77.94 (s42) |
    | SD HDMI | 77.86 |
    | HD Dual | 75.93 |
    | SD Dual | 72.72 |
  - 7100–7152 / 7680 LC (93 %; +54 over v0.5.0 after the savings), 25 / 32 EBR, iceunpack OK × 6, no
    `emulate_transparency`, no CARRY I0==I1.
  - `out/rev_b/ron/heirloom/beacon.vmprog` (499,783 bytes, unsigned, re-seeded 2026-10-30). The look is
    not yet reviewed on hardware (the first flash showed the lines).
  - Verified: GHDL analysis / elaboration / synthesis front-end; the micro program in the ISS (483
    words, line program ≤ 651 clocks); the integer model updated to v0.6 (`imodel.py`) for a control
    sheet (`.heirloom_work/rb_beacon/p2/sheet_v060.png`) and a band-class kymograph of the swell
    (`p2/kymo.png`). The v0.6 RTL was **not** simulated and not re-diffed against the model.
  - v0.5.0 sources are kept in `.heirloom_work/rb_beacon/*_050*` (`beacon_v10_050.vhd`, `masm_v5_050.py`,
    `imodel_050.py`, `beacon_050.py`).
- **v0.5.0** built 2026-10-27 with router2, seed 1 on five configs.
- **SD Dual is on SEED 2**: seed 1 stalled router2 into the 900-s make timeout.
- Fmax (MHz):

  | Config | Fmax |
  |---|---|
  | HD Analog | 77.29 |
  | SD Analog | 61.69 |
  | HD HDMI | 83.35 |
  | SD HDMI | 76.63 |
  | HD Dual | **75.34 (thin)** |
  | SD Dual | 79.09 |
- 7073–7098 / 7680 LC (92 %), 25 / 32 EBR, iceunpack OK × 6.
- `out/rev_b/ron/heirloom/beacon.vmprog` (494,442 bytes, unsigned). Not flashed.
- Router1 closes HD Analog at 82.6 / 83.7 MHz (seeds 1 / 2; no CARRY I0==I1). If HD Dual regresses,
  rebuild with `NEXTPNR_ROUTER="--router router1"`.
- **Verified in GHDL:**
  - RTL vs integer model, bit-exact (quarter frame, 720p decimation 2, Tear off, field 4: 0 pixels
    differ), re-checked after every structural change;
  - full 720p renders: Osc defaults (ragged edges, line noise, tracking lines) and Video (the selfie
    fills the beam);
  - motion (model): 24 % of pixels change over 6 fields at the default speed;
  - SD (model): the full picture.

## Deviations from the photo
- **Fade.** A fitted knot table (two classes, 64 px × 36 lines, vertically interpolated), not a
  closed formula. The ragged edges are a per-line AR(1) shift of it.
- **Tracking lines.** 1 line in 32 with Tear on (the photo has about 1 in 70), forced to blue ≥ 140
  over a random 150–660 px span.
- **Edge glow.** One slope (2.1) on both sides; the photo's left ramps are 1.7.
- **Flame (v0.6.0).** Centred on the bell axis (x 1030) with a symmetric tent, at Ron's request; the
  photo's flame sits at x 995 with a steeper left flank.
- **Top end.** Whites peak at about 777 output luma (the HD HDMI bar conditioning, 13/16) where the
  photo's flame core is full white. Edges are softer in chroma (the 9-tap box).
- **S8.** Bell Outline replaces the planned Mirror switch, which did not fit.
- **Video.** It can't be "the photo's processing of a camera", because the photo is
  oscillator-made. The camera fills the beam interior, shows through the dark at 1/2, and (v0.6.1) is warped
  into the flame as a 64 × 64 × 4-bit thumbnail, so it is blocky inside a large flame (texels ~5 px wide at the
  default P12, ~8 px at 100 %).
- **Colours (v0.6.1).** The Blue palette is no longer the photo's blue bars: Ron chose a blue flame and beam
  against amber bars. Preset Photo still gives the photo's composition, in those colours.
- **Resolution.** 720p is the 1080p picture. On SD (4:3) the column, window and fade layout spans
  the width (compressed about 25 %) and the flame and bell keep their shape, sized to the height.
  Interlaced SD fields each draw the full picture.
- **Precision.** The per-line levels (interior, outline, wing cone) are 6-bit and the white layer's
  chroma is mixed with a 5-bit weight; both are invisible after the shell filters.

## Working files
`.heirloom_work/rb_beacon/`:
- `ref.jpg`: the photo.
- `notes.md`: look, measurements, proto log, controls, model, RTL, fit, timing, build.
- `proto.py` / `proto_final.png`: the float proto. `sheet.py` / `sheet.png`: the control sheet.
- `imodel.py`: the integer model.
- `masm.py`: the micro-engine program, assembler and ISS.
- `model_tables.py`, `ftab.npz` / `ramps.npz`: the fitted tables.
- `gen_hook.py` with `hook_head.py` / `hook_tail.py`: writes `beacon.py`.
- `rtl_osc.png`, `rtl_vid.png`: GHDL 720p renders. `rtl10_q.npy` / `imq6_f4.npy`: the bit-exact
  check.
- `cmp_final.png`: photo / proto / RTL Osc / RTL Video.
- `packlc.sh` (LC count), `prof.sh` (4-route timing profile), `check_local.sh` (GHDL check).
- `beacon_v*.vhd`: earlier RTL versions.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 now loads at 100 % (initial_value 1023) so the full camera effect shows on load. This is a picture-type program (K6 sets how strongly the camera image itself shows), so its camera range is unchanged (the +25 % top boost went only to bend / element programs). The vmprog was repacked from the same bitstreams (only the settings block differs).
