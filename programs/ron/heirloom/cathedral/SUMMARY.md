# Cathedral — teal egg-crate arches around a pink diamond

**v0.7.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron, 2026-12-15: no per-program review;
the calls below follow the BRIEF's bulk-run rules). The set's standard: K4 Speed, K5 Palette, K6 Camera at 100 %,
S10 Invert, S11 default Osc. S7 stays Wedges (Cathedral is always mirrored and has no Mirror switch; the draft keeps it).
| Was (v0.6.3) | Now (v0.7.0) |
|---|---|
| S10 Palette Jewel / Night (default Jewel) | **K5 Palette**, 10 steps: Photo (= the old Jewel) / **Night** (= the old Night, R G B -> B R G) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Spill (knob, default 512) | **S9 Spill Photo / Wide**: Photo = the old knob at 512 (spill x1, the photo; the default picture is unchanged), Wide = the old knob at 1023 (x2.8, the knob's own top: the warm stripes and spikes fan out from the pink shapes over most of the green ramp, about 65 % of the frame warm against 34 % at Photo). The chosen value goes through the knob's own glide (slot 3, `g_k5`), so a flip eases over about half a second; default Photo |
| S9 Invert | **S10 Invert** (moved; behaviour unchanged) |
| K6 Picture, default 1023 | **K6 Camera** (renamed; it was already the camera depth only, default 1023) |
| K4 Speed | unchanged (already Speed; no Ron note makes it hand-played) |
| S11 Source, default Video | **S11 Source, default Osc** (TOML) |
| (no `s_ot`) | the Osc plaid drifts on the LFO phase `f_lm`; there is no 8-bit drift counter, so the s_ot fix doesn't apply |

**Displaced control.** Cathedral has no pair in `pairs.txt`, so K5 Spill became a two-way switch on the slot the
draft names (S9, freed when Invert moved to S10): first setting = the knob's TOML default (512), second = 1023.
The low end (x0.35) only thins the halo (about 13 % of the frame warm, a quieter Photo), so the top end is the
clearly different look. Coverage figures are from the key formulas (`.heirloom_work/uniformity/rollout/cathedral_work/spill_cov.py`).
Spill is not swept by any other control and is not a colour turn, so nothing was frozen or cut.

**Presets.** Night Nave: S10 Night -> **K5 154** (Night, step 1's centre). Lead Glass: S9 Invert -> **S10 Invert
On**. No preset set K5 Spill, so all five sit on S9 Photo (their old 512). No preset sets S11 and none pairs a Video
preset with an Osc one, so all five load on Osc.

**The shared palette steps (2..9)** are the same block as yolk v0.4.0: `C_KPAL` (512 x 16, 2 EBR) from the
`kpal_snippet` pasted unchanged into `cathedral.py`, emitted with `post13` (the output conditioning scales luma 13/16
after it; table identical to spine's). They are read between the luma knee / chroma gate (stage 46) and the output box
as stages 47..50 (address, table, fabric copy, select), and recolour the finished picture. Off the generated avid
the stage gives black (Y 64, U/V 512), what the box snaps back to. K5 is decoded as in yolk (`s_k5p` = knob x 10,
step = bits 13..10, an eighth-step hysteresis with both ends excepted; the default label is index 0, so no load-time
index rule is needed), except that Night (`s_night`) and the shared-step flag follow the NEW step in the field it
latches. On the shared steps the picture underneath is Photo (Jewel). **Latency 56 -> 60** in every mode (`C_LAT` 60
for the sync rings and the generated avid; palette gate and box history `s_gav_sr(49)`, final gate
`s_gav_sr(C_LAT - 4)`; `processing_delay_clks` 60).

**Router1 self-adds** (BRIEF rule 6): dupin on the standalone netlist reported 2 LUT duplicate-input cells, both
sign-extended `x + x/4` / `x + 2x` shapes in code v0.6.3 already had. Both were rewritten bit-exactly, checked
exhaustively (`cathedral_work/dupfix_check.py`):
- `p6_svk = sv + floor(sv / 4)` is now `w + w/4 - 320` on `w = sv + 256` (sign bit flipped), sv = -256 .. 255.
- The Osc plaid's `3 (a + b - 127) / 8 + 110` is now `(3 (a + b) + 499) / 8`, unsigned, a, b = 0 .. 127.

dupin now reports 0.

Cost (standalone synthesis against HEAD): LUT 3667 -> 3735 (+68), DFF 2875 -> 3044 (+169), CARRY 1309 -> 1329 (+20),
EBR 20 -> 22. `emulate_transparency` 0 -> 0.
Build (stock flow, router1, 8 configs, `./build_heirloom.sh cathedral`, every config on its first attempt, seed 1,
57-77 s each, no fallback): HD Analog 75.99 / HD HDMI 81.12 / HD Dual 79.10 / HD Standalone 80.12 MHz, SD Analog
81.12 / SD HDMI 81.12 / SD Dual 80.76 / SD Standalone 81.12 MHz; 6,902-7,128 / 7,680 LC (90-93 %), 22 EBR on HD
Analog (26 on SD Dual). HD Analog's margin is thin (+1.7 MHz). iceunpack OK x8; `program_config.bin` identical to a
fresh converter run. vmprog `out/rev_b/ron/heirloom/cathedral.vmprog` (629,378 bytes); v0.6.3 archived as
`out/rev_b/ron/_archive/heirloom_2026-12-15/cathedral_v0.6.3.vmprog`.
**HD HDMI line-risk reading** (builder seed 1, router1, same bitstream as shipped): Fmax 81.12 MHz | HDMI HSYNC-clk
-0.37 ns, data -2.73..-0.83 ns (analog HSYNC +0.53, data -0.98..+1.13). Record only (Ron's rule: not swept).
**v0.6.0 (phase 2, 2026-10-30): K2 Arch and K3 Diamond ranges widened; built, NOT flashed.** Heirloom #41, from `photos/WIN_20230602_01_30_58_Pro.jpg`
(the same patch session as facet, four minutes later). v0.1.0 drew parabola arches over a rainbow and Ron judged it
too abstract. This version is rebuilt from a numeric reading of the photo: a float prototype iterated to a
near-replica, then an integer model, then the RTL. Work files are in `.heirloom_work/rb_cathedral/`.

## Reading of the photo (measured)
- **An RGB colourizer.** The channels separate cleanly:
  - **G** is one vertical ramp, 246 at the top → 143 mid-frame → 0 at the bottom (a 4th-order fit, rms 2.4/255).
    The green ground runs ~12 above it.
  - **R** is a hard key: the warm stripes plus the pink shapes (R ≈ 236 → 254 going down the frame).
  - **B** carries the pink layer and the teal bands.
  - So the ground is (0, G, 0) green → black, warm is (R, G, 0) yellow → orange → red, pink is (R, G, B)
    white / peach / pink / magenta, and the bands are (0, ~100, ~120).
- **Mirror axes.** Flip-correlation puts them at x 997 and y 518 (B channel; R gives 1003 / 520).
- **Teal bands.** Every band edge is a contour of one egg-crate field, F = h(|Y|) − g(x′).
  - x′ is the distance to the nearest saddle column: x 527 / 1467, period 940.
  - g ≈ 0.88 sin(πx′/840), flat from 420 to 470. h ≈ g(0.91|Y|), flattening at 0.85 near the frame edge, which is
    what turns the arms of the V's and teardrops vertical at the top and bottom.
  - A nonparametric separable fit over 2,400 edge points from the folded quarter lands within 1–3 px rms.
  - Contour levels: −0.258 (the lens arc), −0.049, 0.212, 0.424, 0.689. Bands are a periodic fold of F: period
    0.473, duty 0.445, keyed off inside the lenses.
  - That one field gives the lens rings, the X crossings, the V with its tip at (527, 440), the teardrop with its
    tip at (527, 215), the M shapes and the blue frame-corner regions.
- **Band colour** goes from blue (0, 82, 150) at |Y| 0 and 480 to teal-green (0, 147, 78) at the wedge rows.
- **Pink shapes.**
  - Diamond: |Y| + 0.82u < 227, centred at (987, 518).
  - Triangles: |Y| − 0.86u > 293.
  - Wedges: ||Y| − 261| < 0.09(u − 122), tips at x 878 / 1123.
  - Their B is a base level (166 → 190 going down) plus half the band's B where a band lies under the shape. That
    is the white core of the top triangle and the lavender-versus-peach split of the wedges.
  - B is soft in x-order, with a ~30 px edge.
- **Warm stripes and spikes** are the same pink distances compared against a vertical triangle wave of period 68
  lines: warm where min(dD/250, dE/300, dW/80) < 0.2 + 0.8·tri(y). This matches 93.1 % of pixels (a sawtooth gave
  89.9 %, all-cool 61 %). It produces the spikes along the lens arc and the patches in the band gaps.
- **Band edges** (x-order):
  - The rising edge is soft: G over −9 … +6 px, B from −14 to +40 px.
  - The true key is the fitted contour widened 5 px on the left and 11 px on the right.
  - The trailing end darkens: G × 0.48 and B → 0 over the last ~30 / 24 px.
  - After the end, G holds at ~0.57 × the ground for ~9 px and recovers over 18 px; R ramps back over 1 … 18 px.
- **Texture.**
  - Band-edge jitter is 0.6 px rms (lag-1 0.7).
  - Field-noise streaks appear only where a contour runs flat (the frame corners).
  - Soft camera blur.

## What it does
1. **Band field.** A folded phase DDA gives x′, and a 512-entry ROM gives g. A per-line ROM gives h(|Y|·ky).
   The source (luma × K6) and a ±0.004 per-line noise are added to F. Then phase = (F − c1)·M + flow, and the band
   is where F > c1 and frac(phase) < 0.445 (S9 inverts this).
2. **Pink and warm keys.**
   - u = |X − 990|, and per-line terms give dD, dE, dW. The source bends them too.
   - Pink where any of them is below 0; warm where any is below spill × (250, 300, 80) × (0.2 + 0.8 tri).
   - The stripe triangle comes from a per-line DDA.
3. **Edges.** The band key passes through a 20-pixel look-ahead window. Groups-of-four priority encoders give the
   first rise and first fall ahead, and run counters give the widened true key and the signed distances to its
   rising edge (dr) and true end (e). Those distances address two curve ROMs: the rising curves, the trailing
   shade, and the post-band curves (weights in 1/16).
4. **Colour** is mixed in 8-bit RGB:
   - the ground is warm, cool or pink;
   - the band target is blended in by aG / aB and shaded;
   - after the band, R and G ramp back;
   - pink B is the base plus half the band's B, through two 1/8 x-order poles, and the larger of that and the band
     B wins.
5. **RGB → YUV** uses three contribution ROMs (luma pre-boosted ×16/13), with a luma knee above 848 so drawn
   whites stay at or below ~777. Night rotates R G B → B R G. Then the output conditioning and the blanking gate.

## Controls
| Control | Photo element | Function |
|---|---|---|
| K1 Vaults | lenses / saddles | lens period: ×0.41 … ×2.46 lenses (the photo at 50 %) |
| K2 Arch | V's, teardrops, arch height | vertical scale of h, ×0.5 … ×4, exponential (×1 = the photo at 33 %, the old ×2 maximum at 67 %) |
| K3 Diamond | pink diamond | radius 10 … 569 lines, quadratic (226 = the photo at 50 %); the diamond's warm halo scales by min(RD, 226) / 226 |
| K4 Speed | motion | bipolar, ±24 deadband. Bands stream out of (or into) the lenses at 1 band period per 5.4 s at the default; the stripes roll; the diamond (±6 %) and the wedges (±15 %) breathe; one master phase |
| K5 Spill | warm stripes and spikes | reach of the keyed ramps around the pink shapes, ×0.35 … ×2.8 |
| K6 Picture | the whole field | source depth into F and the pink distances (default 20 %) |
| S7 Wedges | horizontal pink wedges | on / off (On) |
| S8 Shade | band shading | Soft (rising blend, dark trailing ramp, dark-green line) / Flat |
| S9 Invert | bands | bands and gaps swap |
| S10 Palette | all colours | Jewel (the photo) / Night (R G B → B R G) |
| S11 Source | — | Video / Osc |
| **P12 Tracery** | the teal bands | band period 1.89 … 0.118 in F (exponential): one bold vault ring → the photo (50 %) → dense filigree |

K1, K2, K3, K5 and P12 glide 1/8 of the gap per field and snap on the first fields.

## Phase 2 (v0.6.0, 2026-10-30)
Ron's notes on v0.5.0: he loves the colours, shapes and blending and asked only for range tweaks.
- **K2 Arch: keep going ~50 % past the old 100 %.** The KJ curve is now one exponential over 3 octaves, ×0.5 … ×4
  (was 2 octaves, ×0.5 … ×2). The old maximum sits at 67 %, and the last third carries on: the X crossings
  narrow into a thin band and the arches stretch into tall U columns. KJ moved to Q.15 (×4 overflowed the 16-bit
  KT entry), and job 16 takes `v_r(22 downto 15)`. The table is floored, so ×1 is bit-exact with v0.5. The photo
  moved to 33 % (default 341).
- **K3 Diamond: 0–70 % didn't change the size.** The pink diamond did grow, but its warm striped halo always
  filled the central lens out to the band ring. The outline (pink plus orange) only moved once the pink overran the
  bands, at about 70 %. Two changes:
  - **Radius** `RD = 10 + K3 (19456 + 16 K3) / 2^16`: 10 lines at 0 % (a speck), 102 at 25 %, 226 (the photo) at 50 %,
    347 at 70 %, 569 at 100 % (+24 % over the old 460). Job 3 now multiplies by a registered `19456 + 16 K3`.
  - **Halo:** the diamond's warm reach (TD) uses `spill × min(RD, 226) / 226`, computed in the job-9 slot, which
    was free. The halo shrinks with the diamond below the photo size and is unchanged above it. The triangles' and
    wedges' halos (TE, TW) are untouched.
- The default frame is bit-identical to v0.5 in the integer model (720p, Osc and Video).

## Video
The camera's luma is added to the egg-crate field and to the pink and warm distances. The band contours bend around
the picture, and the keyed ramps (stripes, spikes, wedge and diamond edges) swell on bright areas. At the default
20 % the photo's composition reads clearly. Osc substitutes a slow drifting triangle plaid (±48/255) through the same
path, so every video-path control stays live in Osc.

## Engine
- **Serial multiplier** (27 × 16, 16 steps).
  - **Per field (zone):** 11 jobs in 24-clock slots: pixels left of the axis; the phase increment × xs; the start
    phase; RD; flow, stripe roll and LFO phases; diamond breathing; the stripe-phase increment; the diamond-halo spill (v0.6); the wedge offset.
    The knob curves come from a 1024 × 16 KT ROM (lens increment, h-index scale, spill, band gain M).
  - **Per line:** kicked at each g_start, it computes the next line: |Y|, the stripe triangle and threshold,
    j = |Y|·KJ → h ROM, TD / TE / TW = spill × threshold × (250, 300, 80), the ROM colours, the pink-line terms and
    the LFSR noise. The results are copied at line end + 14 (field stages) and + 48 (composite stages).
- **Pixel path, 56 stages:**
  - 1–11: fields and keys.
  - 12–32: the window (the key 20 px ahead).
  - 33–37: counters, distances, curve ROMs.
  - 37–41: blends.
  - 41–47: matrix ROMs and the luma knee.
  - 48–56: conditioning (chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1], 13/16) and the gate.
- **ROMs (20 EBR):** g 512×16, h, band colour, curves ×2 (256×16 each), ground 512×16, KT 1024×16,
  matrix 3 × 256×32, source line buffer 1024×8 (`no_rw_check`). The tables are generated by `cathedral.py`.
- **Shell:** the heirloom v0.2.0 shell — timing-ID virtual-1080 steps, generated avid, one latency in every mode
  (C_LAT 56), colours in hardware convention.

## Status
- **v0.6.1 built 2026-11-01: output-filter resync fix, NOT flashed.** The output running-sum filters now take neutral input off the generated avid and snap back to neutral once the box is full of blank samples, so a glitched block-RAM / clock sample can no longer leave a permanent wrapped colour offset (fern_diag hardware capture 2026-11-01). Post-route Fmax: HD Analog s1 78.54, SD Analog s2 79.59, HD HDMI s1 81.12, SD HDMI s1 78.75, HD Dual s1 76.68, SD Dual s1 76.85 MHz; 6974-6991 / 7680 LC. Earlier hand-installed HD seeds are gone (new netlist).
**v0.6.0** built 2026-10-30 with router2. NOT flashed. The three HD seeds were screened for HDMI TX pin skew
(memory hdmi_tx_placement_skew, `tools/hdmi_pin_skew.py`), and two are hand-installed.

**The vmprog is repacked, so a plain rebuild will NOT reproduce it.**

| Config | Seed | Fmax (MHz) | HDMI HSYNC / closest data (ns) | Note |
|---|---|---|---|---|
| HD Analog | **3** (hand-installed) | 80.71 | −1.51 / ≤ −1.73 | builder's s1: +0.45, data −1.14 … +1.79 (both sides) |
| HD HDMI | **61** (hand-installed) | 85.03 | +2.21 / ≤ −0.69 | builder's s1: +0.90 / ≤ −0.43; the most positive passing seed of 1–61 |
| HD Dual | 1 | 80.30 | −2.27 / ≤ −1.56 | |
| SD Analog | 3 | 82.24 | | builder retry: seeds 1–2 stalled the router |
| SD HDMI | 1 | 77.77 | | |
| SD Dual | 1 | 67.87 | | |

- SD Fmin is 27 MHz. 6956–6994 / 7680 LC (91 %), 20 / 32 EBR. iceunpack OK on all six.
- **Screens and re-routing:**
  - The screens are in `.heirloom_work/rb_cathedral/skew/`: `screen1.txt`, `screen2.txt` and `ship.txt`. The
    seed-1 vmprog is kept there as `cathedral_v060_s1.vmprog`.
  - To re-route, regenerate the HD jsons with
    `make -C videomancer-sdk/fpga PROGRAM=cathedral PROJECT_ROOT=<abs>/programs/ron/heirloom/cathedral/
    BUILD_ROOT=<skew>/<config> CONFIG=<config> HARDWARE=rev_b <skew>/<config>/bitstreams/<config>.json`.
  - Then run `skew/route1.sh hd_hdmi 61` (or `hd_analog 3`), copy the `.bin` into
    `build/programs/ron/cathedral/rev_b/bitstreams/` and repack with `vmprog_pack.py`.
  - Re-routes are byte-exact: all three seed-1 HD builds re-routed identical to the builder's.
- **Model check:** the default frame (K2 341, K3 512) is bit-identical to v0.5's default in the integer model, at
  720p in both Osc and Video.

v0.5.0 (2026-10-27): router2, seed 1 on every config, 6851–6864 LC, HD 81.12 / 77.85 / 75.10 MHz.

## Deviations from the photo
- **Luma cap.** Whites and yellows (top triangle, top wedges, yellow stripes) sit 50–85 codes below the photo, to
  keep drawn luma at or below ~777 after the 13/16 scale. The greys are untouched.
- **Outer half-lenses** are periodic copies, so the blue frame-corner regions are ~30 px shorter left of x ≈ 57.
- **Stripes.** The photo's ±10-line phase irregularity is not reproduced; the stripes are a clean 68-line wave.
- **Jitter and noise.** The 0.6 px band-edge jitter is left out (invisible after the conditioning). The corner
  streaks are a different noise realisation.
- **Shape centre.** The diamond, triangles and wedges share x = 990 (photo: 987 / 988 / 1000), so the wedge tips
  are ~10 px off.
- **Camera blur** is not reproduced beyond the output conditioning.
- **SD** shows the central 1440 virtual px, with the frame-corner half-lens regions cut. Every field renders the
  full picture (line-doubled).

## K6 camera pass (2026-11-15)

Ron: K6 is the camera strength in every program, default 50 %. K6 here already was the camera strength, so only its default changed: initial value 205 -> 512 (v0.6.2). The vmprog was repacked from the same bitstreams (verified: only the 150-byte settings block differs), so timing, seeds and LC are as above. Presets keep their own K6 values. The pre-pass vmprog is in out/rev_b/ron/_pre_k6/heirloom/.

## K6 top +25 % and default 100 % (2026-11-15)

Ron (renders of fern and kiln at K6 = 100 %): bend / element programs get a 25 % stronger camera effect at the top of K6; the K6 default is now 100 % (1023, set with the version bump).

- **Class:** BEND: K6 (Picture) is the source depth added to the egg-crate field F and the pink / warm distances (the bands bend around the camera; the camera image itself is never shown).
- **Change:** **Found and fixed a wrap:** the depth product `src x depth` was summed in a 14-bit variable (`shift_left(p4_svhi, 4)` kept 14 bits), so it wrapped once |src x depth| passed 8191, i.e. on bright and dark areas above K6 ~30 % (the old 20 % default was clear of it). Every frame at the 50 % / 100 % defaults was hit. The sum is now 17 bits. Then x1.25: the per-field decode is `depth = 1.25 K6 / 8` (0 .. 159) in Q7 instead of `K6 / 4` (0 .. 255) in Q8, so the source term tops out at +-137 (was +-108 intended, +-32 wrapped). The fixed 100 % is a much stronger bend than the wrapped build showed. Render (480p, bear): `.heirloom_work/rb_cathedral/k6b/k6b_cmp.png` (HEAD wrapped / wrap fixed only / new).
- **Build:** Built with router1: all six seed 1; worst HD 78.93 MHz (HD Analog 81.12, HD HDMI 78.93, HD Dual 81.12); max 7021 / 7680 LC.
