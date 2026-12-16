# Chartreuse — a glossy lime surface folded into a sphere and crescents

**v0.7.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (no per-program review; the calls below
follow the BRIEF's bulk-run rules). The set's standard: K5 Palette, K4 Speed, K6 Camera at 100 %, S7 Mirror,
S11 default Osc.

| Was (v0.6.4) | Now (v0.7.0) |
|---|---|
| S10 Palette Chartreuse / Ember | **K5 Palette**, 10 steps: Photo (= Chartreuse) / **Amber** (= the old Ember ramp, renamed so it doesn't clash with the shared Ember at step 7) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Lines (knob, line half-width 0 .. 19 px, default 512 = 9.5 px) | **S10 Lines** Photo / Bold: the old default (9.5 px, the photo) / the old knob top (19 px: heavy outlines). No pair fits (pairs.txt has no chartreuse line), so bulk rule 2's two-way switch: first = the TOML default, second = the bold end (the thin end, 0, is "no lines", a dead look) |
| K6 Picture | **K6 Camera** (default 100 %, already; it is the source gain only, camera and Osc alike: one job) |
| S7 Twin, S8 Mirror | **S7 Mirror**, **S8 Twin** (swapped: S8 Mirror was the plain left/right mirror about the screen centre) |
| S11 Source, default Video | **S11 Source, default Osc** (TOML) |
| K1 Crescents, K2 Arms, K3 Sphere, K4 Speed, S9 Shade, P12 Fold | unchanged |

**K5 decode** as yolk (knob x 10, step = bits 13..10, an eighth-step hold with both ends excepted); the Amber flag
and the shared-step flag are set from the NEW step in the same field (no one-field flash). Default label index 0
(Photo), so no load-time index logic is needed. Steps 0 / 1 select the program's own C_P* palettes 0 / 1 and its
own line white, exactly as S10 did. Steps 2..9 recolour the picture from C_KPAL (512 x 16, 2 EBR, the uniform
snippet pasted unchanged into `chartreuse.py`, post13 = True). The palette stage (address, ROM, fabric copy,
select; black off the generated avid) sits between stage 15 (the blended colour) and the notch, so the notch,
the [1 2 1] / 8-box output conditioning and the box resync all run unchanged 4 clocks later (the resync history
now follows the palette stage's avid). The lime surface (U < 512) takes each shared palette's cool ramp, the white
line centres (U = 512) the warm one; the top bands of both are the lightest colour.
The old K5 slot (6) on the field multiplier is idle; S10 loads the line width directly per field.

**Presets** (K5 set explicitly on all seven): Neon Ember: S10 Ember -> **K5 154** (Amber), K5 Lines 800 -> **S10
Bold** (nearest: 19 px instead of 14.8, re-dial logged). The rest: K5 = 0. Twin Spheres S7 -> S8; Mirror Pair and
Target S8 -> S7. None set S11 or K6, so all now open on Osc at Camera 100 % ("Photo" is the still photo, not a
camera preset, so it follows the set's default; note the Osc plaid drifts at a fixed rate even with K4 at the
centre, so Photo on Osc is not frozen).

**Latency 24 -> 28** in every mode (+4 palette stages; C_LAT, the sync ring tap, the generated-avid shift and the
output gate all follow); `processing_delay_clks = 28`.
**dupin** (bulk rule 6): the v0.6.4 netlist had 2 duplicate-input LUTs in the stage-14 chroma blend,
`(v_cd >> 1) + (v_cd >> 2)` with the sign on both adder inputs (v_cd = w - c is -255 .. 255, so bits 8 and 9 are
both the sign). Rewritten as the unsigned sum of the low 8 bits' halves plus the sign's -192 (+64 at bits 6-7,
bits 8-9 = sign); bit-exact for every w, c in 0 .. 255 (65,536 cases). dupin now 0.
**Cost** (standalone synthesis vs v0.6.4): LUT 4,589 -> 4,642 (+53), FF 2,245 -> 2,382 (+137), carry 1,534 -> 1,556,
RAM 23 -> 25 (+2 C_KPAL); emulate_transparency 0.
**Build** (stock flow, router1, 8 configs, all seed 1, no fallback): HD Analog 80.39 / HD HDMI 80.39 / HD Dual
77.89 / HD Standalone 81.87 MHz; SD Analog 81.96 / SD HDMI 77.72 / SD Dual 79.01 / SD Standalone 79.04 MHz;
7,025-7,257 LC (91-94 %), 25 EBR on HD Analog (29 on SD Dual). Config binary = fresh converter run (cmp), iceunpack
OK on all 8. HD HDMI line-risk reading (record only): router1 s1 80.4 MHz | HDMI hs-clk -1.86, data -2.59..-0.78 | analog hs-clk +2.53,
data -0.06..+1.99 (same bitstream as shipped). The v0.6.4 hand-installed HD HDMI
placement (router1 s87) is gone: this is the builder's seed 1.
Vmprog `out/rev_b/ron/heirloom/chartreuse.vmprog` (v0.6.4 archived in
`out/rev_b/ron/_archive/heirloom_2026-12-15/chartreuse_v0.6.4.vmprog`).


**v0.6.1 (2026-11-02, phase 2): built, NOT flashed.** Heirloom #51, rebuilt from the photo
`photos/WIN_20231211_00_38_58_Pro.jpg`. A monochrome lime surface (dark green -> lime -> white),
mirrored about a horizontal axis 460 lines down. A big soft sphere sits on the left, then nested ")"
crescents sweep right (an hourglass neck, a white C). Their arms bend into zig-zag fins at
the top and bottom. Every band is shaded like chrome and outlined by thin white lines. The presets
are hand-written placeholders.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_chartreuse/` (notes.md has the full log).
- **One colour ramp.** Every pixel lies on one 1-D curve:
  - G 76 -> 140 with R = B = 0;
  - then R rises at 1.6x G until G saturates at 245 (167, 244, 50);
  - then R and B rise to (245, 246, 236).

  The curve is measured channel by channel and carried as a 256-entry palette (arc length t).
  The photo's top-of-ramp chroma is pale lime: Cb -48 at Y 225-235, Cb -16 above 235, Cr ~0
  (hue ~-174 .. 179 deg).
- **Mirror.** Flip correlation 0.95-1.00 on the left, 0.57-0.86 at |Y| > 240 and on the right. The
  axis that best overlays the line network is y = 460.
- **Lines.** FWHM 7..24 px. The median line profile in scan order has a dark notch (G -30) ~7 px
  before the peak, a sharp rise over 5 px and a slow ~10 px tail after it. Horizontal lines get
  the notch too, so it is a level feature, not an x-delay. Broad cream gloss ridges are NOT
  lines: only ridges <= 26 px wide on the B channel count.
- **No oscillator field explains the frame.** These were tried, and each fails somewhere:
  - a low-rank separable fold (rms 0.12) and egg-crate hypotheses;
  - FM row scaling (good only for |Y| < 130);
  - an affine row warp (outer rows r ~0.9);
  - chirped per-row phase tracking (fails beyond |Y| ~120).

  The surface is therefore carried as measured fields over the folded half plane:
  - **F**, the shading: a weighted LSQ fit with the thin-line pixels masked. Its smoothing is
    100x stronger in the fin zone (right, |Y| > ~80), so the fins come out as continuous bands;
  - **S**, the signed distance to the photo's thin-line skeleton, fitted as its own spline (4x
    smoothing in the fin zone). A level set of F alone gave wobbly lines and spurious lines along
    steep soft edges;
  - **P**, line presence: it gates out the closures that S must make at soft edges.

  F, S and P are quadratic B-splines on 16 px x 24 line knots (28 x 122 knots, 8 + 7 + 1 bits).

## What it does
1. **Per field** (one serial multiplier, 3 slots): the K1 zoom zx, the field X of pixel 0 (x0,
   centred on the virtual width), and the knot-row step zk = zy / 24. K1, K2, K3, K5 and P12
   glide (1/8 of the gap per field). The breathing LFO is a triangle that is 0 at phase 0, so
   with K4 in the centre the picture is still and is the photo.
2. **Per line** (kicked at the source avid rise, computes the NEXT line, ~490 clocks, which fits
   SD's 858):
   - Y = |y - 460| (Twin: | |y - 460| - 270 |), then Yk = Y zk (knot row + 8-bit fraction),
     reflected at the bottom of the grid;
   - the B-spline weights b0 = (1 - v)^2 / 2, b2 = v^2 / 2, b1 = 1 - b0 - b2 (two products);
   - the Sway offset q (128 - q) of the row phase (one product);
   - the MAC: 123 knot columns x 3 rows, F, S and P in parallel. It writes 121 **sample words**
     into the next line's RAM bank. Word j holds F, S and P at X = 16 j and 16 j + 8, made from
     three consecutive columns by shift-adds ((c0 + c1) / 2 and (c0 + 6 c1 + c2) / 8);
   - in the blanking, the first three words are preloaded into the pixel window.
3. **Pixel path** (24 stages):
   - 0: field X DDA, segment-change flag;
   - 1: 3-word window (shift + refill), the 4-bit fraction, |dX|;
   - 2: the two samples around the pixel; octagonal distance to the sphere centre; the source
     value (camera luma - 512, or the Osc 2-D triangle);
   - 3-4: linear interpolation of F, S and P (one small product each); the dome (cone) and source
     products;
   - 5-6: F in Q.12 + dome + source + the breathing offset. S gets the same offset x 25/64, so the
     lines ride the shading;
   - 7-8: P12 gain (mantissa x octave shift) about the line level F = 0.30, and |S|;
   - 9: triangle fold (|G| mod 2) -> palette address t; the line level from (half-width - |S|);
     the notch flag (|S| shrinking just outside the line);
   - 10-12: presence and fold lines (P12 > 50 %), palette read, smoothstep;
   - 13: tail (fast attack, x0.78 decay per pixel), Neon;
   - 14-16: white blend (luma 5-bit, chroma 4 levels), notch (-1/32 or -1/16 luma);
   - 17-23: output conditioning ([1 2 1] luma, [1 2 2 2 2 2 2 2 1]/16 chroma, luma 13/16), then
     the blanking gate on the generated avid. Stage 24 is the output register.
4. **Palette** (generated by `chartreuse.py`):
   - Luma goes through a monotone tone curve, photo Y 44.6 / 100 / 165 / 210 / 245.5 -> drawn Y
     38 / 95 / 163 / 196 / 207 (after the 13/16 output scale, white ~777). The darks and mids stay
     at the photo's levels, slightly steeper through the mids for gloss, and only the top is
     compressed smoothly into the HDMI-bar ceiling.
   - Chroma is the photo's, scaled only to stay in the RGB gamut. The top of the Chartreuse ramp
     keeps at least Cb -22 / Cr -3 (8-bit), so the capped whites read pale lime-white, not grey.
5. **Memories** (23 EBR):
   - C_FSA 2048x16 (8), C_FSB 1024x16 (4), C_FSC 512x16 (2): the knot words;
   - C_PY / C_PU / C_PV 512x8 (3): two palettes, Chartreuse and Ember;
   - the sample-word RAM, 2 banks x 128 x 56 bits (4);
   - two 256x16 delay rings (2): chroma for the 8-tap box, and the syncs.

   All written RAMs carry no_rw_check. Tables are in hardware convention (u = Cr, v = Cb).

| Control | Photo element | Function |
|---|---|---|
| P12 Fold | the chrome banding | colourizer gain about the line level: x0.25 (a soft glow) .. x1 at 50 % (the photo) .. x4 (dense chrome folds, with white lines at every new crossing) |
| K1 Crescents | the crescents | the crescents' own horizontal spacing (everything right of the sphere, field X >= 640): x0.35 (two or three wide sweeping arcs) .. x1 at 50 % (the photo) .. x2.2 (dense; the mirrored continuation shows at the right). The sphere keeps its size |
| K2 Arms | the arms and fins | bipolar arm swing: the crescent spacing changes with each line's distance from the mirror axis, so every crescent bends by its own amount (the far ones most). Left: the arms straighten into upright bars; centre: the photo; right: the arms swing out into a fan of chevrons |
| K3 Sphere | the orb | bipolar cone on the sphere (round, radius 0 .. 254 px at a fixed slope, +-1.5 F at the centre at full): left a dark crater with a ring, right a lit bump that becomes a ringed target |
| K4 Speed | motion | bipolar, still at the centre (the photo); full travel = the old -40 .. +40 %. Rate and depth both rise away from the centre: the bands breathe (+-0.19 F), the crescents pulse with them (+-37 %: the bright half spreads them, the dark half packs them), the surface sways (+-48 px travelling sine), the Osc drifts |
| K5 Lines | the white outlines | line half-width 0 (no lines) .. 9.5 px at 50 % (the photo) .. 19 px |
| K6 Picture | | how far the source bends the surface (default 200: the composition holds) |
| S7 Twin | the mirror | Off / On: a second fold, two spheres stacked |
| S8 Mirror | | Off / On: the field mirrored about the screen centre, two spheres side by side framed by the crescents (with S7: four) |
| S9 Shade | the gloss | Gloss / Neon (dark surface, glowing lines) |
| S10 Palette | the hue | Chartreuse / Ember |
| S11 Source | | Video / Osc (default Video) |

## Video
The camera's luma, minus mid-grey, is added to the surface level F (and, scaled, to the line
field S). The bands and their outlines bend around the picture: bright areas push the folds one
way and dark areas the other. The composition stays readable at the default Picture. Osc mode
feeds a slow 2-D triangle plaid through the same path.

## Engine notes
- **Contracts:** damier's generated avid; one 24-clock latency in every mode
  (processing_delay_clks 24); virtual 1080-line coordinates from the timing ID.
- **Fit history:**
  - v1 (quadratic evaluation per pixel, r^2 dome DDA, look-ahead notch) was 8,964 LC (116 %) and
    failed to place.
  - v2 (sample words + linear interpolation) was 5,544 LUT standalone and still too big.
  - v3 has a one-product engine, a cone dome, a local notch, a 4-level chroma blend and binary
    fold lines. It moves the syncs and the chroma box into EBR rings and cuts the latency from 32
    to 24. It packs to ~6,970 LC.
- router2 stalled (overused = 2) on HD Analog; router1 closes it. Rebuild with router1.

## Phase 2 (v0.6.0 2026-10-31, v0.6.1 2026-11-02)
Ron's notes on v0.5.2: K1 Crescents / K2 Arms should separate the shape into components that scale and
move differently instead of a global X / Y zoom, with more range both ways; K3 Sphere is subtle, widen it
both ways; the breathing should be much more prominent, with much more movement; S8 Sway is redundant
(Speed turns it off): repurpose it; Speed's full travel should be what the old -40 .. +40 % was.

What changed (control table above):
- **Field X map, per line.** The sphere zone (|X| < 640) keeps unit scale; beyond it the beam steps at the
  line's crescent spacing d(Y) = dce (1 + swing Y / 620), clamped to x0.15 .. x2.4 (x2.4 keeps the
  field inside one mirror period and the window refill >= 3 pixels apart at SD). The zone switch is
  taken from the previous pixel (one pixel late). The line engine computes d(Y) and, for Mirror, the
  field X of pixel 0 (-(640 + (vw/2 - 640 - sway) d) - 4) on the serial multiplier while the MAC runs.
- **K2's old vertical scale is gone**; the knot-row step is the photo's constant.
- **Dome** centred on the sphere (X 360, was 480), radius set by K3 (fixed slope 24 / px), round within
  3 % (r = max(mx, 7/8 mx + mn/2)); taken from |X| so it mirrors with S8 and, lying inside the sphere
  zone, stays round at any K1 / K2.
- **Breathing:** the triangle LFO's depth (3 x 0 .. 256) is linear in |K4 - centre|; the offset is
  +-768 Q.12 (old +-256); the same LFO pulses the crescent spacing (slot 8). The lines ride only the
  source now (not the breathing or the dome), so they hold their shape while the shading moves.
- **Sway** is always on, depth from |K4 - centre| (+-48 px at the ends, 0 at the centre).
- **Per-field slots** (one serial multiplier, 9 slots in the vblank): K1 spacing, K2 swing, K3 radius,
  K4 speed, K4 depth, K5 line width, LFO x depth, spacing x |offset|, pulsed spacing x swing.
- **Fit:** the first v0.6.0 build was 7,844 LC (102 %). Recovered by moving the knob curves into the
  slots, the dome from a multiplier to radius x 24, glides on K1 / K2 / P12 only (K3, K5 read the knob
  directly), the fold-line windows as bit decodes of t and G ([1152, 1344)), the fold-line gate straight
  from P12, the RAM output register as the window's third word, and 8-bit Osc drift phases (Osc x4,
  was x3.5).
- **v0.6.1 = v0.6.0 + the family-wide output-filter resync** (96c4a7c, applied here in the working tree):
  the chroma fed to the two running 8-sums is forced neutral off the generated avid, and both sums
  snap back to 8 x 128 once 9 blank samples are in, so one bad ring sample can no longer leave a
  permanent wrapped colour offset.
- A bug caught on the model sheet before flashing: K1's lower half ran backwards (x1 at 0, x0.35 at
  511) after the knob offsets became |k - 512|; the lower half is now 256 - product.
- Verified in GHDL (720p60, decimation 1) before the v0.6.1 resync: the default video frame matches
  v0.5.2 apart from the gentle default sway, and a K1 900 / K2 900 / K3 1000 / S8 / P12 800 Osc frame
  matches the integer model (`.heirloom_work/rb_chartreuse/p2/model060.py`) bit for bit, after the
  constant 4-px generated-avid offset.
- Defaults: K1 / K2 / K3 at the centre reproduce the v0.5.2 geometry; K4 at its default (640) moves
  gently (25 % depth: +-12 px sway, the old breathing size). Preset 0 "Photo" sets K4 to the centre: the
  still photo.

## Status
- **v0.6.1 built 2026-11-02 with ROUTER1** (`NEXTPNR_ROUTER="--router router1" ./build_heirloom.sh
  chartreuse`), NOT flashed. `out/rev_b/ron/heirloom/chartreuse.vmprog` (507,723 B):
  - HD Analog 81.80 (seed 1), HD HDMI 74.58 (seed 1, thin), HD Dual 80.03 MHz (**seed 3**);
  - SD Analog 76.07, SD HDMI 80.03, SD Dual 73.86 MHz (seed 1).
  - 7,192-7,207 LC (94 %), 23/32 EBR, iceunpack OK on all six. Builder seeds kept: the pin-skew
    screen is no longer used (the 2026-11-01 re-analysis found the tool blind).
- **v0.5.2 built 2026-10-28 with ROUTER1** (`NEXTPNR_ROUTER="--router router1" ./build_heirloom.sh
  chartreuse`). All six configs closed on seed 1:
  - HD Analog 82.77, HD HDMI 78.68, HD Dual 80.66 MHz;
  - SD Analog 82.77, SD HDMI 72.04, SD Dual 84.13 MHz.
- 6,963-6,979 LC (91 %), 23/32 EBR, iceunpack OK on all six.
- `out/rev_b/ron/heirloom/chartreuse.vmprog` (494,164 B). NOT flashed.
- Changes since v0.5.0 (built 2026-10-28, 2faf07f):
  - v0.5.1: the breathing LFO is 0 at phase 0; it was stuck at +0.061 F with K4 in the centre.
    S and P are fitted from the thin-line skeleton only (the broad gloss ridges had made scribbled
    line fragments in the fin zones). Fin-zone smoothing: F x100, S and P x4.
  - v0.5.2: palette only. Darks and mids at the photo's levels, the top compressed into the cap,
    and a pale-lime highlight floor.
- Verified in GHDL (720p60, decimation 1, hardware hues):
  - An integer model (`.heirloom_work/rb_chartreuse/imodel.py`) mirrors the RTL arithmetic; the
    Osc-default render matches it bit for bit.
  - Against the photo, the 4x4 region means and the local luma contrast (RTL/photo std ratio at
    31 / 63 / 127 px windows):

    | Render | Region means max / mean | Luma contrast 31 / 63 / 127 px |
    |---|---|---|
    | Osc, v0.5.0 | 19.3 / 7.1 | 0.93 / 0.88 / 0.80 |
    | Osc, v0.5.2 | 25.3 / 15.9 | 0.86 / 0.84 / 0.80 |
    | Video (selfie), v0.5.0 | 21.3 / 8.2 | 0.97 / 0.91 / 0.83 |
    | Video (selfie), v0.5.2 | 27.7 / 18.2 | 0.90 / 0.86 / 0.82 |

  - The highlights (top 10 % of luma) are RGB ~(200, 217, 165), hue -171 deg: the photo's
    lime-white, not grey.
  - Motion (model): K4 max changes 6 % of pixels per field; K4 centre is still.

## Deviations from the photo, and why
- The brightest areas (the sphere, the white crescent) are dimmer and pale lime-cream rather than
  the photo's near-white. The HDMI-bar luma ceiling (drawn white ~777 = 8-bit 207, against the
  photo's 245) leaves no headroom at the top. The darks and mids keep the photo's levels; overall
  the picture is ~12 darker in RGB.
- The zig-zag fins (top and bottom right) are coarser than the photo: smooth continuous bands with
  rounded corners (16 x 24 px knots), not its sharp Z-corners. A few short line fragments remain at
  the extreme right; raising the presence threshold there removed real outline pixels nearly as
  fast as stray ones, so it was left. The photo's top and bottom fins are not mirror images, and
  the mirrored field carries one averaged pattern.
- The lines wobble a few pixels about the photo's. The notch before each line comes from |S|
  shrinking, not from a look-ahead of the line itself, and is thinner than the photo's.
- Resolution: the same picture at SD, 720p and 1080p (virtual coordinates). SD (4:3) shows the
  central 1440 virtual px, so the left part of the sphere and the right-most crescent are cropped.

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 200 -> 512 (v0.6.2). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron: K6 loads at 100 % (initial_value 1023, set by the orchestrator, with the version bump), and the camera effect at the top of the knob is 25 % stronger on bend / element programs. Bend-type: K6 Picture adds the source (camera luma or Osc) to the surface level F and the line field S. The gain f_kv = 1.5 k6 >> 6 is now x1.25 (`v_s + (v_s >> 2)`, top 23 -> 29), per field in the decode. The camera and the Osc share this gain, so both are 25 % stronger. Widths checked: the source product peaks at 128 x 29 (15-bit signed), and the offset sum stays under 2900 of +-4095. The gain is computed per field (no new pixel-path multiplier, latency unchanged). Checked: a GHDL render of old against new code at K6 = 100 % (K6 is latched per field, no glide), `.heirloom_work/rb_chartreuse/k6b/k6b_cmp.png`: the same picture with a stronger camera bend, with no wrap and no new artifacts.

- Build: router1; SD Dual on seed 2 (seed 1 stalled router1, timeout), the other five on seed 1; worst HD 76.25 MHz (HD Analog; HD HDMI 78.41, HD Dual 81.41); SD 77.60-81.21; 7209-7223 LC, 23 / 32 EBR.

## v0.6.4: GHDL integer-minus-signed fix (2026-11-21)

This toolchain's GHDL synthesis builds `<integer> - <signed>` reversed (`240 - j` comes out as `j - 240`). The GHDL
simulator is right, so every render showed the intended picture, but the hardware build did not. chartreuse was
never flashed, so the fix restores the simulated design.

**Sites fixed** (rewritten as `to_signed(N, w) - x`; widths unchanged):
- line 96, `f_effw`: `-1 - j` -> the mirrored sample word left of the field (j < 0).
- line 97, `f_effw`: `240 - j` -> the mirrored sample word right of the 121 written words (j > 120).
- line 525, `f_x0n`: `960 - vw/2` -> the field X of pixel 0 in normal mode (SD start offset).

**What changes on hardware** (the bitstreams before this fix vs now):
- S8 Mirror: before, the left half showed no mirrored sphere (a dark band of never-written words beside the centre,
  then the far-right crescents reversed). Now the left half is the mirror image of the right, about X = 0.
- Right edge: before, whenever the right edge passed X = 1935 (K1 Crescents above 512, or a positive K4 sway) the
  edge jumped to the sphere-zone samples near X = 144 with 8-px jaggies. Now it continues the crescents as a mirror.
- Left edge, normal mode: the word or two of dark band that could flicker at the left edge when the K4 sway goes
  negative (on at the default K4 640) is gone.
- SD: before, SD showed X -240..1200 (shifted 480 virtual px, left 240 px garbage). Now it shows the centre 4:3,
  X 240..1680, as designed. HD and 720p were never affected by line 525.

**Remaps:** none (group 1). **Left as-is (as listed):** line 542 (`32768 - v_pq` is natural minus unsigned, which
GHDL builds correctly; scan.py still lists it).

**Build:** router1, all six on seed 1. HD Analog 74.76 (thin but passing), HD HDMI 78.91, HD Dual 76.23 MHz, SD
Analog 80.03, SD HDMI 75.55, SD Dual 76.19 MHz; 7,216-7,234 / 7,680 LC, 23 / 32 EBR. iceunpack OK on all six.

**HD HDMI skew: NO placement in the window exists for this netlist.** The builder's HD HDMI router1 s1 was
**-1.22 / data <= -1.58** (negative, never shipped). Screened hd_hdmi router1 s1-160 + router2 s1-80 (231 routed,
147 timing-clean; router2 closes timing on only ~3 % of seeds here): nothing reached +1.0. The most positive
timing-clean HSYNC was router1 s14 +0.86 (data only <= -0.19); with data <= -0.6 the best was router1 s87 +0.58.
Placer variants did not help either (`--placer sa` fails to legalise at 94 % LC; router1 `--opt-timing` s1-12 and
`--placer-heap-timingweight=20` s1-12 topped out at +0.58; files `.heirloom_work/rb_chartreuse/skew/screen_var.txt`,
`route_var.sh`). Installed **HD HDMI router1 s87 (+0.58 / <= -0.94, 79.79 MHz)**, the most positive HSYNC with
data <= -0.6. Spare HD HDMI router1 s14 (+0.86 / <= -0.19, 75.33 MHz):
`.heirloom_work/rb_chartreuse/skew/chartreuse_v064_spare_hd_hdmi_router1_s14.vmprog`. Both sit below the window
(wildfire's +0.65 showed lines on hardware), so **watch HD HDMI for the hsync lines**; if they show, try the spare,
and beyond that this netlist needs a different approach. HD Analog router1 s1 (+0.01 / <= -0.87) and HD Dual router1
s1 (-0.83 / <= -1.45) kept. **Shipped seeds: HD HDMI = router1 s87, the other five router1 s1.** The v0.6.3-era
screen is in `.heirloom_work/rb_chartreuse/skew_v063/`. Not flashed.
