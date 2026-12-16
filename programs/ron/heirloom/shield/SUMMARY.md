# Shield — twin striped shields, plaid in nested U bands, blue pillars

**v0.7.0 (2026-12-15): uniform Heirloom controls (bulk run), not flashed.** No per-program review: the bulk-run
rules decided each call.
| Was (v0.6.2) | Now (v0.7.0) |
|---|---|
| S8 Tincture Gules / Azure (default Gules) | **K5 Palette**, 10 steps: **Photo (= Gules, default)** / Azure / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold |
| K5 Pillars (knob, default 512) | **S8 Pillars Photo / Tall**: Photo = the old knob at 512 (the photo; **the default picture is unchanged**), Tall = the old knob at 768 (F1 level 410 px lower). Fitted-model coverage at K1 512: the pillars climb to the top of the frame and take ~39 % of it (Photo: 17 %, top at line ~85), with ~2 % clipped flat at F = 0 by the bottom seams. 1023 was rejected because it clips ~31 % of the frame flat; 0 only removes the pillars. The chosen value goes through the knob's own glide (slot 3, `s_g5`), so a flip eases over about half a second. Not a `pairs.txt` program, and no other control sweeps the pillars, so it became a switch (not folded in) |
| K6 Etch | **K6 Camera** (label only; default already 1023) |
| S11 Source default Video | **S11 default Osc** (TOML; no preset sets S11, and there is no Photo / Photo Osc pair, so all eight load on Osc) |
| Osc drift counter `s_ot` 8 bits | 11 bits: 2048 x 128 and 2048 x 96 are whole lattice periods, so the lattice no longer lurches every 256 fields; same drift speed (no other use of `s_ot`) |

K1 Shields, K2 Bands, K3 Stripes, K4 Speed (already Speed; no Ron note makes it hand-played), S7 Pairs, S9 Flip,
S10 Rows and P12 Depth are unchanged.

- **Palette steps 2..9** recolour the finished picture (the yolk block, luma band + warm side) at stages 21-24,
  between the compose (20) and box A. Black off the generated avid (Y 64, U / V 512, the boxes' anchor value), so the
  running sums still re-anchor in every blanking. Same 512 x 16 `C_KPAL` (snippet pasted unchanged into `shield.py`,
  `post13 = True`; table identical to yolk's). Azure is the old switch's job (`s_pal`: the palette ROM's upper half
  and the white-line colour).
- **K5 decode** as yolk (`s_k5p` = K5 x 10, step = bits 13..10, hysteresis an eighth of a step, both ends excepted).
  The flags (`s_pal`, `s_kpon`) follow the step every clock, so they change in the field it latches. The default is
  index 0 (Photo), so no label-index start-up decode is needed.
- **Presets** (K5 and S8 set explicitly on all eight): Azure Crown and Harlequin (old S8 Azure) -> **K5 154**; the
  rest K5 0. Old K5 Pillars -> S8 (nearest): Six Shields 700 -> **Tall** (768; Photo is 188 away), so its pillars sit
  a little higher than before; Brickwork 380 -> **Photo** (512; Tall is 388 away), so its pillars rise to the photo's
  height; the other six had the default 512 -> Photo (exact).
- **Latency unchanged, 32** in every mode (`processing_delay_clks` 32, same sync taps). The palette stage took four
  of the six pad stages (old 26..31, now 30..31): box A is stages 25-26, box B 27-28, luma 13/16 29, blanking gate 32.
  The boxes' generated-avid taps moved +4 (19 -> 23, 21 -> 25); the output signals were renamed to their stages
  (`s_y26`, `s_y28`, `s_y29`).
- **router1 duplicate-input shapes** (dupin: 3 LUTs, the kelp shape, in v0.6.2 too): `3 x p18_e{y,u,v}` (a
  sign-extended 2e + e) in the stage-19 white-line weight. Rewritten bit-exactly as 3 (e + 1024) - 3072 on the
  unsigned biased e; exhaustive check `.heirloom_work/uniformity/rollout/shield_work/selfadd_check.py` (0 of 2048
  differ). Now 0 LUT / 0 `CARRY I0==I1`.
- **Cost** (standalone synthesis vs v0.6.2): LUT 3,775 -> 3,899 (+124), DFF 2,762 -> 2,802 (+40), CARRY
  1,442 -> 1,466 (+24), RAM 12 -> 14; `emulate_transparency` 1 -> 1 (the line buffer, read-before-write by design).
  The packed LC count fell (HD Analog 6,667; the rollout queue lists 6,973 for v0.6.2): the four dropped pad stages
  were 120 FF-only LCs.
- **Build** (stock flow, router1, 8 configs, `./build_heirloom.sh shield`, every config on its first attempt in
  55-65 s, seed 1; the HD HDMI re-route on seed 1 reproduced its Fmax): HD Analog 83.30 / HD HDMI 83.49 / HD Dual
  84.38 / HD Standalone 87.37 MHz; SD Analog 86.16 / SD HDMI 84.63 / SD Dual 79.37 / SD Standalone 86.84 MHz;
  6,667-6,916 / 7,680 LC (87-90 %); 14 EBR on HD Analog (18 on SD Dual). iceunpack OK x8; a fresh converter run is
  identical to the packed `program_config.bin`.
- **HD HDMI line-risk reading** (seed 1, same placement as shipped; a record only): `router1 hd_hdmi s1 Fmax 83.49 MHz
  | HDMI hs-clk +0.25 data -2.28..-0.79 | analog hs-clk -0.66 data -1.28..+0.16`.
- Output: `out/rev_b/ron/heirloom/shield.vmprog`; v0.6.2 archived as
  `out/rev_b/ron/_archive/heirloom_2026-12-15/shield_v0.6.2.vmprog`.

**v0.6.2 (2026-11-19): phase 2 FINAL — Ron prefers the diag in every case, so it is merged into production** (`out/rev_b/ron/heirloom/shield.vmprog`, repacked from the diag's own v0.6.2 bitstreams, not rebuilt; this exact build not flashed). It is the phase-2 round plus the K6 camera pass; status lines below that say "diag" or "production untouched" are history. The replaced v0.5.2 vmprog is in `out/rev_b/ron/_archive/heirloom_2026-11-18/replaced_production/`.

**v0.6.0 (2026-11-03, phase 2): diag preview built, awaiting Ron's preview** (see [Phase 2](#phase-2-v060);
`Shield Diag`, `out/rev_b/ron/_diag/shield_diag_v0.6.0.vmprog`, copy in `out/rev_b/ron/heirloom/_diag/`).
Production v0.5.0 (`programs/ron/heirloom/shield/`) is untouched. Phase-2 working files: `.heirloom_work/rb_shield/p2/`.
**v0.5.0 (2026-10-27): built, NOT flashed.** Heirloom #38, rebuilt from the photo
`photos/WIN_20230529_22_56_41_Pro.jpg`. The photo shows two shields side by side. Each is a nest of
U-shaped bands, with vertical walls at the top and a V tip at the bottom centre. Horizontal stripes cut
the bands into an orange and red plaid. Each shield is ringed by a dark-red ramp, then a navy-to-blue
ramp, with a thin white line on its left arm. Below sit a red M body and bright blue triangles. Blue
pillars stand by the seams, with a column of stripes in each seam. Presets are hand-written placeholders.

## Phase 2 (v0.6.0)
No notes from Ron for shield (free hand, 2026-11-03 batch). The v0.5 knobs were already bold, each one an oscillator
or level on one module (the H ramp's frequency, the keyer gain, the stripe oscillator, the drift, the F1 level, the
video attenuator, the V parabola's depth). So the round keeps them, and spends the changes on per-shield modules and
on the two weak switches:
- **Per-shield parameter sets.** The line engine now runs twice per line, for set A (every second shield, including
  the one left of the centre seam) and set B (the others). The pixel path picks a set by the shield's parity. In
  patch terms, each shield is its own V-parabola + F1 module instead of one module multed to every shield.
- **S7 Line** (a thin white line on / off) is now **Pairs: Same / Facing**. Facing draws every set-B shield upside
  down, with its pillars, M body and triangles: upright and inverted shields interlock.
- **S10 Stripes** (on / off) duplicated K3 = 0, which also gives one stripe type. It is now **Rows: Level / Brick**:
  the stripe square wave is patched into the H ramp's phase, so orange rows slide +1/8 shield and red rows −1/8.
- **K6 Etch** bends the stripes as well as the bands, by the same luma: the plaid rows warp around the picture.
- **K1 Shields** is exponential, with the photo at the centre and about twice v0.5's range each way.
- The default frame is byte-identical to v0.5 (GHDL, see Checks).

| Was (v0.5) | Now (v0.6.0) | Full sweep, in screen terms |
|---|---|---|
| K1 Shields: linear (k + 160)/183, 0.87 .. 6.5 shields, photo 2.04 at 213 | **Shields** exponential 2.04 × 2^((k − 512)/256): **0.51 .. 8.1**, photo at **512** (new default, same picture, bit-exact) | 0 = one shield ≈ 3,780 virtual px wide: the seam column fills the middle with two shields' outer rings and pillars, and no whole shield shows; 512 = the photo's two shields (942 px tiles); 1023 = 8 narrow shields (236 px), the bands squeezed into tall chevrons |
| K6 Etch: luma bends the bands, 0 .. 320 px per full luma | **Etch**, same band bend, **plus the stripes**: the stripe phase moves 4/4096 cycle per quarter-px of etch | Default Etch, white picture: bands move ~100 px and stripes ~0.38 cycle (~56 lines at the photo's 147-line period). Full Etch: 320 px and 1.24 cycles, so rows fold into chevrons around the picture. Osc: the lattice bends the stripes into chevrons |
| S7 Line: the white / dark one-shot lines On / Off | **S7 Pairs** (renamed): **Same / Facing** | Facing turns every second shield over: the right shield's V tip goes from y ≈ 930 to y ≈ 150 (1080 lines), and its M body and blue triangles move to the top. A whole-screen change. The white and dark lines are now always on, as in the photo |
| S10 Stripes: On / Off (plain orange nested bands) | **S10 Rows** (renamed): **Level / Brick** | Orange and red rows offset ±1/8 shield (±118 px, 235 px relative = 12 % of the width at the photo's count); scales with K1 (945 px relative at K1 0, 59 px at 1023). At K3 ≈ 0 (one stripe type) the whole picture slides 1/8 shield |

Unchanged: K2 Bands, K3 Stripes, K4 Speed, K5 Pillars, S8 Tincture, S9 Flip (with Facing it swaps which shields point
up), S11 Source, P12 Depth.

**Presets:**
- Photo, Banners, Cascade and Azure Crown are as before.
- Six Shields now sets K1 to 940, which is still 6.5 shields.
- New:
  - **Facing:** S7 on, 3.4 shields, P12 480.
  - **Brickwork:** S10 on, fewer stripes, lower pillars.
  - **Harlequin:** Facing + Brick + Azure, 3.1 shields, finer bands.
- Model previews of the new controls and presets: `p2/sheet6.png`.

**Engine (new).**
- **K1.** Sequencer slot 14 (zc 366, stored at 386) computes 373·(256 + k mod 256), sliced by k div 256: a linear
  mantissa, at most 6 % off a true exponential and exact at the photo. The next field's step slot uses it, one field
  late, which is invisible under the glide. `c_step` is 18 bits wide.
- **Tile phase.** 25 bits, so the phase wraps every two shields. Parity = bit 24 xor bit 23. The phase at virtual
  x = 960 is always the photo's PH960, so the shield left of the centre seam is always set A and stays upright.
- **Line engine.** Two passes of the existing 107-clock sequence, about 215 clocks after the line start (SD's active
  line is 720 clocks).
  - Pass B flips y when Facing is on (Flip xor Facing).
  - The once-per-line work (stripe phase, wobble, start phase) runs in pass A only.
  - In pass B, Brick adds ±2^21 to the line's start phase according to the line's stripe bit.
  - The line hands over the top 12 bits of the stripe phase instead of a stripe bit.
- **Pixel path.**
  - The parity is pipelined. Stage 5 picks this shield's g, and stage 7 picks its C1.
  - Stage 10 bends the stripe phase by 4 × the etch term.
  - The keyer word grows from 8 to 10 bits and carries the parity (for the white-line fade) and the stripe bit.
  - Latency (32) and pixel depth are unchanged, so the U/V parity holds.
- **Cost.** +~250 LC (6,651–6,665 → 6,901–6,918). EBR unchanged at 12.

**Build** (router1, `NEXTPNR_ROUTER="--router router1" .heirloom_work/diag_build.sh shield`, 2026-11-03).
- All six configs closed on seed 1: HD Analog 78.97, SD Analog 85.75, HD HDMI 81.35, SD HDMI 86.48, HD Dual 81.35,
  SD Dual 85.75 MHz.
- 6,901–6,918 / 7,680 LC (90 %), 12 / 32 EBR.
- iceunpack OK ×6. The packed config carries the new labels and presets.
- No pin-skew screen; the builder's seeds are kept.

**Checks** (working files in `.heirloom_work/rb_shield/p2/`):
- **GHDL front end** (`check.sh`): analyse / elaborate / synth clean.
- **Model.** `imodel6.py` is the v0.5 integer model plus the v0.6 arithmetic. Its default frame equals v0.5's model
  on every pixel at 1080p, 720p and NTSC.
- **Sweep** (`sweep6.py`), over all 1024 K1 positions in every mode:
  - the K1 product and its slices fit, and `c_step` < 2^18;
  - the phase at x = 960 returns to PH960 (parity 0 at the centre);
  - the etch and bend widths fit.
- **GHDL renders** (`sims.sh`: 720p60, decimation 1, Speed still, black input, as v0.5's baseline):
  - **the default output is byte-identical to v0.5's `out_exact4.txt`;**
  - **Facing + Brick + K1 640 matches `imodel6.py` on 100 % of pixels.** The capture is mid-glide, at K1 = 542. This
    verifies the two-pass line engine, the parity select, Facing, Brick and the K1 path.
- **Not simulated,** reasoned from the code and the model instead: the stripe bend (it needs luma, and the input
  was black), Osc mode, SD, motion over time, and Facing + Flip.

## Open questions for Ron
1. **Seesaw.** With per-shield sets in place, P12 could drive the set-B shields inverted, so one shield deepens as
   its neighbour flattens. Want it, and on which switch (S9 Flip is the candidate)?
2. **K1 Shields** is still a count (the H oscillator's frequency). Would you rather have per-shield widths (Lens:
   centre shields swell / Fan: widths grow left to right), with the count fixed at the photo's, as on jukebox?
3. **Brick amount.** ±1/8 shield keeps the bricks readable. ±1/4 is a full counterchange: every second row shows the
   inverted shield, which is much busier.
4. **Outline ring.** Its width (the dark-red and blue ramps, hairline .. a fat ring pushing the M out) has no
   control. Worth trading a knob for it?

## Hardware watch list
- **Renamed:**
  - S7 Line → **Pairs** (Same / Facing);
  - S10 Stripes → **Rows** (Level / Brick).
- **K1's default moved** from 213 to 512 (same picture).
- **The white line can't be switched off any more.**
- **Facing** leaves a hard vertical cut at every second seam where an upright and an inverted shield meet. This is
  by design: they are two separate shields. At P12 = 0 (flat banners) Facing changes only the pillars, the same as
  v0.5's Flip.
- **Osc default.** The lattice now also bends the stripes. Video with no input is still exactly the photo.
- **Timing.** Nothing thin: the lowest HD config is 78.97 MHz. No features were cut for fit.

## Next step
On approval, run `./heirloom_diag.sh merge shield`. Then repack the previewed diag bitstreams under the production
TOML instead of re-routing:
1. Copy `build/programs/ron/shield_diag/rev_b/bitstreams/*.bin` into the production build dir.
2. Regenerate `program_config.bin` from the production TOML.
3. Run `vmprog_pack.py --no-sign --hardware rev_b`.

Then update the production SUMMARY / README / PHASE2 rows and commit only shield's files and rows.

## Reading of the photo (measured)
Working files are in `.heirloom_work/rb_shield/` (`notes.md`, `gfit.json`).
- **Tiles.** The shield period is 941.7 px (autocorrelation 943). The axes of the stripe bands are at
  x = 536.5 and 1477.5 (flip-correlation). Inside a tile, u = |x − axis| (an H triangle).
- **Field F2 = u + 5.952e-4·y² + 0.00267·y + 4.19.** This is the H triangle plus a V parabola with its
  vertex at the top of the frame.
  - Fitted as a non-parametric per-row shift, then a quadratic: rms 1.17 px over all rows.
  - The contours are horizontal translates of each other: vertical walls at the top, V tips lower down.
  - The V tips are rounded, u' = sqrt(u² + 6.6²).
- **Field F1 = 1741.4 − 2.892·u − 0.2496·(y − 700) − 1.406e-4·(y − 700)².** This is a steep inverted
  triangle plus a V ramp. Both arms fit the same.
- **F = min(F2, F1)** (a non-additive mix). F1 wins only near the seams in the lower half. That gives:
  - the vertical blue pillars;
  - the M body's vertical sides;
  - the triangles' vertical outer edges (u ≈ 291);
  - the seam column of stripes, with its upward-pointing tips.
- **Stripes.** A vertical square wave: half period 73.545 lines (7.34 cycles per 1080 lines), first
  boundary at line 56.4. The 14 boundaries fit to rms ~1 line. Orange-type rows sit above line 56.4.
- **Colouriser** (F in px):
  - **Bands**, floor(F/93.3), boundaries at 93 / 188 / 283 / 372:
    - orange rows: Ye (255,151,1), Or (255,105,1), Ye, Or (255,103,1), R1 (201,12,7);
    - red rows: OR (254,55,0), Rd (230,55,1), R1 (200,12,7), R2 (160,13,10), OR (253,54,0).
  - **The stripe zone ends at 427.7.** Then:
    - a dark-red ramp, R from 157 at 440 falling 1.5 per unit to ~22 at 530;
    - a navy-to-blue ramp, (17,12,45) to (9,29,229) over 535–630.
  - **The M body** (159,14,12) from 641.7.
  - **Bright blue** (13,9,250) from 830.5.
- **Two frames.** The band edges, the M edge and the triangle edges are symmetric about the 536.5 axes.
  The two ramps are symmetric about 526.2. So the comparator (keyer) path lags the linear ramp path by
  10.5 px. This is why the outermost band is 66 px wide on the left arm and 46 px on the right.
- **White line.** About 4 px of (235,225,230), drawn where F (keyer frame) falls through 530 in scan
  order, after having exceeded 552. On the left arm this runs from (100, 430) to the V tip at (540, 930).
  On the right arm it is a short, fading vertical line at x ≈ 963, y 440–600.
- **Dark line.** A dip of about 8–10 R levels where the scan rises out of the stripe zone (right arms).
- **Left edge.** A line-start hold: the field is held at its x = 66 value.
- **Texture.**
  - Horizontal blur, 10–90 % of 14–15 px on Y, Cr and Cb alike.
  - About 1 px of per-line edge wobble (lag-1 correlation 0.8).
  - No tearing, no noise. Horizontal edges are sharp.

## What it does
1. **Beam.** A Q24 tile-phase DDA, held through the blanking and the first 54 px (HD; 32 at 720p).
   - Triangle: u = tri × 0.9199 in quarter px, plus a 64-entry tip-rounding table.
   - The line's start phase carries a ±2 px LFSR walk (the wobble).
2. **F2 = u + g(line).** **F1 = C1(line) − 2.89·u** (as 3u − u/8 + u/64).
3. **F = min(F2, F1)**, plus luma × Etch. The result wraps every 1024 px.
4. **Keyer.**
   - Bands: (F × Bands gain) + flow, bits 10..8, into an 8-entry table per stripe type.
   - The M and triangle levels, and the white-line levels.
   - All of these are delayed 10 / 7 / 5 px (HD / 720p / SD) behind the ramp path.
5. **One-shots.**
   - White line: armed above 552, fires below 530, 4 px wide. On the F1 side it fades in quarters by the
     line's crease peak.
   - Dark line: 3 px at ×0.69, where the ramp starts.
6. **Palette ROM** (2 tinctures × 256 entries): the ramp in 2 px steps, the 16 band colours, the M body,
   bright blue, the white line.
7. **Output.** Y, U and V go through a 17-tap [1 2 … 2 1]/32 box and a 9-tap box. Together they give
   σ ≈ 5.2 px, which matches the photo's softness and doubles as the HD HDMI bar fix. Luma is then scaled
   13/16, then the blanking gate. Drawn whites come out ≈ 776.
8. **Motion.** At default Speed the bands stream out of the tips at about one band per 4 s, and the stripes
   roll down about 9 lines/s.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Shields | number of shields across, (k + 160)/183: 0.87 .. 6.5; 213 = the photo's 2.04. The band amplitude stays fixed, so the shields narrow. |
| K2 Bands | the nested V bands inside the shields, gain ((k + 64)/576)²: 0 = plain stripes, 512 = the photo, 1023 = ×3.6 fine nested V's |
| K3 Stripes | the horizontal stripes, ((k + 64)/576)² × 7.34 per frame: 0 = one stripe type (nested bands only), 1023 = 26 cycles |
| K4 Speed | bipolar (±8 deadband, square law): the bands stream out of (+) or into (−) the tips (2 bands/s at full) and the stripes roll (0.5 cycles/s at full); 700 = the default drift |
| K5 Pillars | how far the blue pillars, the M body's sides and the seam stripes climb (the F1 level ±820 px): 0 = no pillars (zig-zag bands at the bottom), 1023 = pillars taking over the shields |
| K6 Etch | camera (or Osc) luma added to the field, 0 .. 320 px per full luma; 320 = 100 px |
| S7 Line | On (the photo's white and dark edge lines) / Off |
| S8 Tincture | Gules (the photo) / Azure (chroma inverted: light-blue plaid, teal M, olive triangles) |
| S9 Flip | Off / On: shields upside down (the stripes are not flipped) |
| S10 Stripes | On (the photo) / Off: plain nested orange bands |
| S11 Source | Video / Osc |
| P12 Depth | V-parabola depth, p/365: 0 = flat vertical plaid banners, 365 = the photo, 100 % = ×2.8 deep V's; the palette wraps into a second cycle of stripes, outline and M cascading at the bottom |

## Video
- **Video mode (the default).** Camera luma, as (Y >> 2) − 16 from a one-line buffer, is added to the field.
  - The bands, outlines and pillars bend and fray around the picture.
  - The white line follows the bent contours.
  - Bright pictures shrink the shields.
  - With no input, Video mode is the photo.
- **Osc mode.** A drifting 2-D triangle lattice (640 × 540 virtual px) feeds the same path, so the
  shields wobble gently. Etch scales it.

## Engine
- **Per-field sequencer (vblank zone).**
  - One serial shift-add multiplier, 14 slots. The slot is decoded two clocks ahead and the operands
    are pre-muxed.
  - A shared glide for K1, K2, K3, K5, K6 and P12 (1/8 of the gap per field).
  - It computes: the tile step and the line-start phase; the band gain; the stripe frequency and the
    phase at line 0 (from the timing ID's lines per 540 virtual lines); speed², the flow and roll steps;
    the F1 offset; the etch gain; the depth.
- **Per-line engine.** Kicked at each line start, it computes the NEXT line on its own serial multiplier
  in about 107 clocks, so it fits SD's 858-clock line:
  - G = ((yq² >> 14)·9986 >> 16) + 17, then g = G·depth >> 10;
  - C1 = A1 ∓ |dy|·4089 >> 16 − ((dy² >> 12)·590 >> 16);
  - the crease peak (0.742 g + 0.258 C1), which sets the white-line fade;
  - the stripe bit, the LFSR wobble and the start phase.

  The results are handed to the pixel path in the horizontal blanking, after the previous line has drained.
- **Pixel path.** Latency 32 clocks (C_LAT = processing_delay_clks = 32) in every mode, with the syncs
  delayed to match. The keyer path is a 10-deep shift register with a per-mode tap.
- **Memories (12 EBR).**
  - Palette ROM, 512 × 32 (4 EBR). Its two low lanes carry real flags (dark / white line allowed), so the
    word maps at full width.
  - Luma line buffer, 2048 × 8 (4 EBR).
  - Two 256 × 32 box delay-line rings (2 EBR each), `no_rw_check`. They store {Y, U, V, avid, avid}.
    The running sums re-anchor in every horizontal blanking, so a bad block-RAM read can never leave a
    lasting offset.
- **Contracts.**
  - Generated avid, parity-locked.
  - One latency in every mode.
  - Virtual 1080-line coordinates (SD shows the centre 4:3).
  - Colours in the hardware convention (U = Cr, V = Cb).
  - Luma pre-scaled 16/13.
- **Verified (GHDL, 720p real timing ID, against the integer model `imodel.py`).**
  - Still frame with black input: bit-exact.
  - Video mode with the selfie: 99.97 % of pixels identical.
  - Osc frames 3 and 9: 99.4 %. They match the model's field 2 and field 8, so the flow runs exactly as
    modelled.
  - Integer model vs the photo at defaults: mean error 4.94 RGB levels; 4×4 region means within 4.0 levels
    (median 1.9); 64-px block luma std 17.1 vs the photo's 17.1.

## Status
- **v0.5.0 (2026-10-27), built with ROUTER1.**
  - Build command: `NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=900 ./build_heirloom.sh shield`.
  - All six configs on seed 1. Fmax (post-route): HD Analog 78.36, HD HDMI 87.37, HD Dual 84.63,
    SD Analog 87.37, SD HDMI 83.49, SD Dual 82.91 MHz.
  - 6651–6665 / 7680 LC (87 %), 12 / 32 EBR. Every bitstream passed iceunpack.
  - Output: `out/rev_b/ron/heirloom/shield.vmprog`. **Not flashed.**
- **History.**
  - The first build used FF box delay lines: 7240 LC (94 %). Moving them into EBR rings brought it to 6650.
  - router2 also builds 6/6 on seed 1, but HD HDMI came in at only 74.29 MHz. Stay on router1.

## Deviations from the photo
- **Resolutions.** 720p shows the same picture as 1080p. SD shows the centre 4:3: the seam column in the
  middle, with a shield to either side. The left-edge hold is not visible at SD, and SD is softer, because
  the boxes run per output pixel.
- **Left edge.** The picture fades in from black over about 12–16 px (box warm-up plus the generated
  avid's 4 px offset). The photo's capture border is about 3 px.
- **Right-arm white line.** It is modelled as a fade by the line's crease peak. It sits about 9 px right of
  the photo's line and ends a little earlier.
- **Dark line.** An approximation of a small measured dip.
- **Wobble.** A static ±2 px per-line pattern, the same every field.
- **M body corners.** The photo's corners are slightly rounded; the min() gives sharp ones.
- **Palette wrap.** The palette wraps every 1024 px of field. This shows only at high Depth or Bands, and
  is the designed P12 climax.
- **Osc mode.** At default Etch the lattice's positive mean shrinks the shields by about 45 px.

## K6 top +25 % and default 100 % (2026-11-15)

- **Bend-type:** K6 Etch bends the bands and the stripes by the camera's (or the lattice's) luma.
- **Change:** the same as the main program. The per-field etch gain constant 86 -> 108, so c_eg is 0 .. 107 (was
  0 .. 85; x1.26 at 1023).
  - The pixel path already had room: the products stay under 12 bits, the etch sum is ≤ 27,285 and the etch term
    ≤ 1,705.
  - The field + etch wraps at 1024 px and the stripe phase wraps, both by design.
  - Full Etch is now ~400 px per full luma (was 320).
  - The K6 default of 100 % and the version (v0.6.2) were set by the orchestrator.
- **Build:** router1, all six on seed 1. HD Analog 87.11, HD HDMI 78.36, HD Dual 82.39 MHz (worst HD 78.36);
  6,908-6,924 LC, 12 EBR. `out/rev_b/ron/_diag/shield_diag_v0.6.2.vmprog`.
