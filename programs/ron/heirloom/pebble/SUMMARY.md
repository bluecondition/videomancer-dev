# Pebble — red ripples dotted by rows, each crest a window onto a mirrored figure

**v0.2.0 (2026-12-15): uniform Heirloom controls, not flashed.** Bulk run (Ron, 2026-12-15: no per-program review;
the calls below follow the BRIEF's bulk-run rules). The set's standard: K4 Speed, K5 Palette, K6 Camera at 100 %,
S11 default Osc.
| Was (v0.1.3) | Now (v0.2.0) |
|---|---|
| S8 Palette Fire / Ice (default Fire) | **K5 Palette**, 10 steps: Photo (= the old Fire) / **Ice** (= the old Ice, Cb <-> Cr) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold; default Photo |
| K5 Inlay (knob, default 586) | **S8 Inlay Narrow / Wide**: Narrow = the old knob at 586 (Ron's HW-captured default; the default picture is unchanged: windows 37 % of a ripple on A rows, 15 % on B rows), Wide = the old knob at 800 (the "Twin Inlay" preset's value: 66 % / 44 %, the figure layer, and with it the camera's false colour, through two thirds of every ripple and wide windows in the dotted rows). The chosen value goes through the knob's own glide (slot 3, `s_g5`), so a flip eases over about half a second; default Narrow |
| K4 Speed | unchanged (already Speed; no Ron note makes it hand-played) |
| K6 Camera, default 1023 | unchanged |
| S11 Source, default Video | **S11 Source, default Osc** (TOML) |
| Osc drift: `s_ot` 8 bits (the lattice lurched every 256 fields) | `s_ot` 11 bits (2048 x 128 and 2048 x 96 are whole lattice periods); drift speed unchanged, `s_ot` has no other use |

**Displaced control.** Pebble has no pair in `pairs.txt`, so K5 Inlay became a two-way switch on the slot the draft
names (S8, freed by the palette): first setting = the knob's TOML default, second = the existing "Twin Inlay"
preset's 800, a clearly wider-window look (the other direction, 0, deletes the windows and with them the main place
the camera shows). Nothing was frozen or cut.

**Presets.** Ice Zigzag: S8 Ice -> **K5 154** (Ice, step 1's centre). Loops: K5 Inlay 640 -> **S8 Narrow** (586 is
the nearer setting). Twin Inlay: K5 Inlay 800 -> **S8 Wide** (exact). The other five set none of these and follow
the new defaults (Palette Photo, Inlay Narrow, Camera 100 %, Source **Osc**: no preset sets S11 and none pairs a
Video preset with an Osc one, so all eight load on Osc).

**The shared palette steps (2..9)** are the same block as yolk v0.4.0: `C_KPAL` (512 x 16, 2 EBR) from the
`kpal_snippet` pasted unchanged into `pebble.py`, emitted with `post13` (the shell scales luma 13/16 after it; table
identical to grotto's), read between the Ice swap / copy (stage 15) and the first output box as stages 16..19
(address, table, fabric copy, select). Off the generated avid the stage gives black (Y 64, U/V 512), what the boxes
snap back to. K5 is decoded as in yolk (`s_k5p` = knob x 10, step = bits 13..10, an eighth-step hysteresis with
both ends excepted; the default label is index 0, so no load-time index rule is needed), except that the Ice
(`s_ice`) and shared-step flags follow the NEW step in the field it latches. On the shared steps the picture
underneath is Photo (Fire). **Latency 20 -> 24** in every mode (`C_LAT` 24 for the sync ring and the generated
avid, box gates `s_gav_sr(18)`, `processing_delay_clks` 24); the pixel path is now 25 stages.

**Router1 self-add fix** (BRIEF rule 6). dupin on the v0.1.3 netlist found one LUT and one CARRY with duplicate
inputs, both present before this pass:
- the 720p DDA step `3 g` (`2g + g` on the sign-extended line gain `e_g`, the kelp shape), now `3 (g + 2^18) - 3 x 2^18`
  on the sign-flipped unsigned gain;
- the figure's triangle term `3 t1 >> 10`: `t1`'s bits 1 and 0 are always equal (`p5_m1` is even), so yosys merged
  the two FFs and `2 t1 + t1` put one net on both inputs of a carry. Now `4 t1 - t1`.

Both are bit-exact over every input (2^19 and 2^16 values, `.heirloom_work/uniformity/rollout/pebble_work/selfadd_check.py`).
dupin on the v0.2.0 netlist: 0 duplicate-input cells.

Cost (standalone synthesis against HEAD): LUT 4006 -> 4088 (+82), DFF 2621 -> 2786 (+165), CARRY 1504 -> 1529 (+25),
EBR 21 -> 23. `emulate_transparency` 1 -> 1 (the line buffer's, unchanged; collisions are possible there).
Build (stock flow, router1, 8 configs, `./build_heirloom.sh pebble`, every config on its first attempt, seed 1,
58-72 s each, no fallback): HD Analog 90.10 / HD HDMI 98.97 / HD Dual 90.70 / HD Standalone 91.87 MHz, SD Analog
84.23 / SD HDMI 94.11 / SD Dual 89.96 / SD Standalone 92.52 MHz; 6,762-7,010 / 7,680 LC (88-91 %), 23 EBR on HD
Analog (27 on SD Dual). iceunpack OK x8; `program_config.bin` identical to a fresh converter run. vmprog
`out/rev_b/ron/heirloom/pebble.vmprog` (634,384 bytes); v0.1.3 archived as
`out/rev_b/ron/_archive/heirloom_2026-12-15/pebble_v0.1.3.vmprog`.
**HD HDMI line-risk reading** (builder seed 1, router1, same bitstream as shipped): Fmax 98.97 MHz | HDMI HSYNC-clk
-1.78 ns, data -3.15..-0.93 ns (analog HSYNC +1.81, data -0.68..+1.17). Record only (Ron's rule: not swept).

**v0.1.1 (2026-11-15, K6 camera pass: K6 = Camera, Rows on K3, Origin fixed) built, not flashed; v0.1.0 built 2026-11-04.** Heirloom phase 3 (video clips), from the clip `WIN_20230731_01_19_22`
at 0.5 s (`photos/vid/WIN_20230731_01_19_22_t0p5.png`). The same clip at 4.5 s and 14.0 s shows the far ends of
Ron's knob.

The still shows:
- five red "(" ripples about 337 px apart, each ramping orange to yellow into a window that shows a
  blue / magenta / green layer;
- a 64-line square wave that turns every other band of 32 rows into navy-to-green ramps (the "dotted" look);
- a mirrored two-copy figure with a yellow-outlined crown of tongues, hanging in from the top.

In the clip the ripples' bulge scrolls down, and Ron lowers the figure by hand until it nearly fills the screen.
Presets are hand-written placeholders. Working files are in `.heirloom_work/rb_pebble/`.

## Reading of the photo (measured)
- **The ripples are not circles.** On every row the red centres are equally spaced (std about 1 px).
  - The spacing is 336.4 px at y = 540, 387 at y = 105 and 395 at y = 1067.
  - Each row's offset follows x0 = Xc + c P(y), so every row shares one ramp origin.
- **Field fit.** `fitfield.py` / `m7.py`, 194 rows, rms 1.2 px. It is a horizontal ramp multiplied by DC plus a
  vertical cosine, into a sawtooth colouriser:
  - u = frac((x − Xc) g(y) + φ0), with g(y) = a + b cos(2π (y − yv) / 1750);
  - a = 0.0026148 per px, b / a = 0.144, yv = 558, Xc = −193 px, φ0 = 0.770;
  - u = 0 on the red flats.
- **Rows.** A vertical square wave of 63.75 lines (32 + 32), with the B rows starting at line 38. The transitions
  run 38 → 1058 in 32 half-periods. Two 2-line phase slips in the still are not modelled.
- **Colouriser** (median RGB per 1/256 of a ripple):
  - **A rows:**
    - red (254, 7, 0) from u 0.9 to 0.1;
    - G rising with a soft knee to 168 by u 0.36;
    - the window from 0.387 to 0.656;
    - G at 134, falling to 7 by u 0.95.
  - **B rows:**
    - red keyed off at u ≈ 0.03 (a hard 25 px edge at the sawtooth's wrap);
    - navy (0, 12, 50) ramping linearly to green (0, 254, 33) by u 0.45;
    - yellow from 0.50 to 0.55;
    - a narrow window from 0.555 to 0.605;
    - yellow-orange, then as the A rows from 0.66.
  - **Shares** (k-means, 12): red 29 %, green 13 %, navy 12 %, oranges 22 %, yellow 10 %, blue 7 %, magenta 5 %.
- **Figure layer** (the window contents):
  - It is mirrored about x = 525 + 960 k.
  - Within |x − axis| < 340 it is blue / violet / magenta / red: blue 18 %, magenta 15 %, violet 15 %, azure 13 %,
    red 11 %, purple 10 %, pink 9 %, plum 5 %.
  - Beyond about 360 px it is green / cyan: green 42 %, mid green 16 %, cyan 15 %, blue 13 %.
  - At 4.5 s the hanging figure shows the same palette: magenta 29 %, blue 18 %, violets 35 %, red 5 %.
  - The figure's yellow side outline sits at |x − axis| 250..330 and wobbles ±25 px.
  - The figure is stepped by the 32-line rows.
- **Crown** (top 0..50 lines): rounded tongues hanging down, about 115 px apart, deepest at |x − axis| ≈ 120 and
  235. The cusps between them reach the top. The outline is about 10 px of yellow.
- **Texture.** Hard row edges, crisp window edges (about 8 px), smooth ramps, no tearing or noise.

## Motion in the clip
- **The bulge scrolls down.** The cosine's vertex moves 506 (t 0.0) → 558 (0.5) → 594 (1.0) → 642 (1.5) → 672
  (2.0) → 826 (4.0) → 862 (4.5) → 954 (6.0) → 1292 (14.0).
  - That is 64–100 lines/s, about 75 lines/s (1.25 lines per field) over the first 2 s.
- **The ripples never flow.** Xc and φ0 stay within −177..−193 and 0.77..0.82 through the whole clip.
- **The rows never roll.**
- **The figure descends.** Its bottom edge is at:
  - 16 lines at 0.5 s, 36 at 1.0 s, 168 at 1.5 s, 168 at 2.0 s;
  - about 350 at 3.0 s, 524 at 4.0 s, 676 at 5.0 s;
  - about 820 at 6.5 s, when its top leaves the frame at 76;
  - gone off the bottom by 14.0 s.

  That averages about 135 lines/s, with stalls and jumps: Ron's hand on a knob, not an LFO.
- **The ramp gain changes.** By 13.5 s Ron had also lowered the ramp gain by 14 % (spacing 390 px). The cosine's
  trough was then mid-screen, so the ripples read ")".
- **In the program:**
  - K4's default is the measured 1.25 lines per field.
  - Nothing flows at the defaults, as in the clip.
  - The figure's descent is the headline P12.

## What it does
1. **Ripples.**
   - u = (x − Xc) g(y) + φ0, plus 0.08 ripple × source luma.
   - g = a + b · wave(y), where the wave is the cosine, or a 4× triangle under Zigzag.
   - g is computed once per line; u runs as a DDA across the line.
   - Under Twin the DDA runs back after the centre pixel.
2. **Rows.** A phase accumulator gives each line's type (A or B). Weave adds half a ripple to the B rows.
3. **Colour.** The FIRE palette is read at {row type, u}. It is replaced by the figure layer inside the window:
   |u − 0.5215| < hwA on A rows, |u − 0.58| < hwB on B rows.
4. **Figure layer.**
   - Mirrored distance m = |((x − 525) mod 960) − 480|, with B rows shifted by 24 px.
   - Palette index p = (y − veil − 0.7 m)/600 + 0.2 tri(m/300) + 0.125 tri((y − veil − 0.8 m)/90)
     + 0.75 · luma + flow.
   - COOL palette for m < side + 90, GREEN beyond, with side = 255 + 22 sin(2π (y − veil)/420).
5. **Veil.**
   - The figure layer covers the frame where y < veil − A (1 − scallop(m)) + 64 · luma and m < side + 60.
   - The scallop is a parabola per 115 px (rounded tongues, pointed cusps); A = 45 + 0.15 (veil − 50).
   - Yellow outline within 11 lines of the edge and on the sides (m ≥ side).
6. **Output.**
   - Y, U and V go through two [1 2 2 2 2 2 2 2 1]/16 boxes, then luma 13/16, then the blanking gate.
   - Ice swaps Cb and Cr before the boxes.

## Controls
| Control | Photo element it drives |
|---|---|
| K1 Ripples | the ripples' count: ring gain ×1/4 .. ×4, exponential. 512 = the photo's 337 px spacing; 0 = one fat ripple; 1023 = about 20 hairline ripples |
| K2 Bend | the ripples' bow: the vertical cosine's depth, b/a = 1.6 s·\|s\|, ±8 deadband. 0 = reversed and folded into horizontal streaks and lenses; 512 = straight vertical bands; 671 = the photo's "(" (0.144); 1023 = folded into nested closed loops |
| K3 Rows | (K6 before v0.1.1) period of the dotted rows: 8 .. 63.75 (512, the photo) .. 510 lines (±3 octaves). Also steps the figure |
| K4 Speed | the bulge's scroll, bipolar (±8 deadband, square law). 682 = the clip's 1.25 lines per field downward; full travel = 12 lines per field either way. Also sets the figure's chevron flow |
| K5 Inlay | width of the window at each crest. 0 = none (pure fire ripples); 512 = the photo (27 % of a ripple on A rows, 5 % on B rows); 1023 = 96 % / 74 % (the figure layer through nearly the whole ripple, thin fire lines left) |
| K6 Camera | the camera's (or Osc's) strength into all three patch points (ripple phase, figure palette, crown drip): 0 = none (the black-input picture), 25 % = the v0.1.0 gain, 50 % = ×2 (default), 100 % = ×4. See "K6 camera pass" |
| S7 Twin | Off / On: the ripples mirrored about the screen centre (two arc systems meeting in a lens) |
| S8 Palette | Fire (the photo) / Ice (Cb ↔ Cr: deep-blue ripples with cyan crests, maroon-green rows, a red figure) |
| S9 Weave | Off / On: the B rows shifted half a ripple (bricks of red and green) |
| S10 Bend | Arc (the photo's cosine) / Zigzag (a triangle at 4× the rate: zigzag ripples, about 2.5 zigs down the frame) |
| S11 Source | Video / Osc |
| P12 Veil | the figure's descent, glided 1/8 per field. 0 = no figure; 314 = the photo's crown peeking in at the top (50 lines); ~512 = the clip at 1.0..1.5 s (~250 lines); ~800 = the clip at 4.5 s (figures to ~700 lines, tongues 140 deep); 1023 = two full-height figures with wavy yellow outlines, ripples only in the gaps |

Every switch is a whole-frame look flip at the default state of every other control. Every knob stays visible at
P12 = 100 %, in the gaps between the figures and in the figures' row stepping (`sheet_p12max.png`).

## Video
- **Video mode (the default).** The camera's luma enters the patch in three places, as patch cords would. It is
  Y>>2 − 16, through a 4-pixel box and a one-line buffer.
  - **Ripple phase:** added at 0.08 ripple per full luma, so the ripple edges bend and fray around the picture.
  - **Figure palette index:** added at 0.75 cycle, so the camera shows in false colour through every crest window,
    and fills the two figures when P12 is up.
  - **Crown edge:** added at 64 lines, so bright parts of the picture drip further down.
  - With no input, Video mode is the photo: the RTL is bit-exact with the integer model.
- **Osc mode.** The shell's 640 × 540 virtual-px triangle lattice, drifting about 75 px/s, feeds the same three
  inputs. The ripples wobble gently, and the windows and crown shift with it. Every source-path control stays
  live.

## Engine
- **Per-field sequencer** (vblank zone):
  - one serial shift-add multiplier (20-bit b operand, 12 slots);
  - the shared glide on K1 / K2 / K3 / K5 / K6 / P12;
  - a 256-entry exp2 ROM for the exponential controls.

  It computes per field:
  - the ring gain a = 21935 · 2^(e/256) per half virtual px (2^24 per ripple), and b = ((a d² >> 16) · 27160) >> 16;
  - the scroll step d4² · 29801 >> 12 (Q28 per field) and the cosine step ys · 599;
  - the rows' krow = 263172 · 2^(−1.5 e/256), with its line step and start phase;
  - veil = (p² · 1174 >> 20) − 60 and the crown depth;
  - the window half-widths, the ramp origin and the figure counter starts.
- **Per-line engine.** Kicked at each line start, it computes the NEXT line in about 60 clocks, so it fits SD's
  858-clock line.
  - The cosine comes from a 1024 × 16 ROM, linearly interpolated with an 8-bit fraction. This keeps the bends
    stair-free at full Bend. Under Zigzag it is the triangle instead.
  - On one 16-iteration serial multiplier: g = a ± (b |wave|) >> 15, the DDA step g · xs, and the DDA start
    φ0 ± |g| |x0 − Xc|.
  - It also computes the row type, the side wobble (from the same ROM) and the figure's line terms.
- **Pixel path** (21 stages):
  - the ripple DDA, and the figure counter (mod 1920 half-px) giving m;
  - the m and luma products as two-stage shift-adds, giving the etched phase, the triangles and the crown phase;
  - the window distances and the palette index;
  - the window test, and the crown ROM × depth (9 × 8);
  - the fire and figure ROMs, with their addresses issued late and one fabric register each;
  - the veil flags → compose → Ice swap → two boxes (8-back taps from block-RAM rings) → luma 13/16 → gate.
- **ROMs and RAMs** (21 EBR):
  - fire 512 × 32 and figure 256 × 32: Y, U, V in the hardware convention, luma pre-scaled 16/13, capped at 940;
  - cos 1024 × 16, exp2 256 × 16, crown 256 × 8;
  - the 2048 × 8 line buffer;
  - two 256 × 32 box rings and a 256 × 4 sync ring, all `no_rw_check`.

  All tables come from `pebble.py`.
- **Contracts.**
  - The generated avid.
  - One latency, C_LAT 20, in every mode (syncs through the ring).
  - The blanking gate.
  - The HD HDMI output conditioning, with the running-sum resync (neutral snap after 8 blank samples).
  - Virtual 1080-line coordinates.
  - U = Cr.
- **Verified.**
  - `check_pkg.sh` is clean.
  - GHDL 720p60, decimation 1, with a black input: **bit-exact with `imodel.py`** (100 % of pixels). The frame
    follows 3 vblank zones of scroll and carries the shell's +4 px output offset.
  - A capture 3 fields later is bit-exact at 6 zones. This confirms the default scroll: the bulge moves down, the
    arcs at the top move right and those at the bottom move left.
  - A frame with Twin + Ice + Weave + Zigzag on, P12 = 800 and K5 = 700 (both mid-glide) is bit-exact with the
    glide modelled.
  - The RTL's palette shares match the still within 1 % per colour.
  - Osc and camera frames are shown in `cmp_final.png`.
  - `dupin.py`: 0 `CARRY I0==I1`.
  - Standalone yosys: one transparency emulation, the line buffer's, as in every shell.

## K6 camera pass (2026-11-15), v0.1.1
- **K6 is now Camera:** the camera's (or Osc's) strength into all three patch points, 0..100 %, default 50 %.
  Neither K2 Bend nor S10 Bend is a camera control (they are the cosine's depth and its waveform), so nothing was
  swapped. One gain was added instead.
- **Gain law.** s' = s · G / 64 on the line-buffer luma s (camera 0..239, Osc 0..222), with G = k / 4:
  - 0 at 0 %;
  - 64 = v0.1.0 at 25 %;
  - 128 = ×2 at 50 %;
  - 255 ≈ ×4 at 100 %.

  s' (0..1016) feeds the three products:
  - the ripple phase, s' · 6144 (0.088 ripple per full luma at ×1);
  - the figure palette index, s' · 3.5, modulo 1024 (one palette cycle);
  - the crown drip, s' · 72 / 256 lines. This was · 75; it is now 4 % less, to keep it one add.
- **The points (selfie, `.heirloom_work/rb_pebble/k6/k6sheet.png`):**
  - 0 %: the black-input picture (clean ripples, the crown at the top).
  - 25 %: v0.1.0.
  - 50 %: the ripple edges fray further around the picture, the windows show the camera in false colour, and bright
    areas drip the crown well down the frame.
  - 100 %: the crown drips to mid-frame in camera false colour, and the ripple edges are strongly frayed (per-line
    streaks), but the ripples and rows still read.
  - Osc at 50 %: smooth wobbling ripples and a wavy crown, twice v0.1.0's.
- **How.**
  - K6 rides the shared glide in Origin's old channel (±4 deadband) and is decoded at zone slot 41.
  - Pixel stage 4 is the multiply (it replaces the old shift-add partials). Stage 5 forms the three products, one add
    each.
  - The latency is unchanged (C_LAT 20).
- **Frozen: K3 Origin at 512** (the photo's ramp origin, Xc = −193 px).
  - It was the weakest knob: in `sheet.png` it only slides the arcs' origin, while Ripples, Bend, Inlay and Rows
    redraw the picture.
  - K4 Speed, the only motion control, was kept.
- **K6's old function, Rows, moved to K3** with its range and default; the presets' Rows values moved with it.
  - Splash lost its Origin 800 (the mid-screen ")(" splash). It gains S7 Twin, the mirrored lens, instead.
- **Build (v0.1.1, 2026-11-15):** router1, all six configs on seed 1 (`.kinetic_work/tools/k6build.sh heirloom
  pebble`).
  - Post-route Fmax: HD Analog 97.51, HD HDMI 96.98, HD Dual 96.26 (worst HD), SD Analog 95.24, SD HDMI 96.33,
    SD Dual 100.60 MHz.
  - Fit: 6838–6858 / 7680 LC (89 %), 21 / 32 EBR.
  - Output: `out/rev_b/ron/heirloom/pebble.vmprog`. Not flashed.

## Status
- **v0.1.0 built 2026-11-04**, builder default router2, **all six configs on seed 1**. Post-route Fmax (the last
  line per config):

  | Config | Fmax |
  |---|---|
  | HD Analog | 93.18 MHz |
  | HD HDMI | 79.85 MHz |
  | HD Dual | 90.50 MHz |
  | SD Analog | 83.00 MHz |
  | SD HDMI | 78.88 MHz |
  | SD Dual | 92.63 MHz |

  6696–6766 / 7680 LC (87–88 %), 21 / 32 EBR. Every bitstream passed iceunpack.
- Output: `out/rev_b/ron/heirloom/pebble.vmprog`. **Not flashed.** No pin-skew seed screen was run.
- Rebuild: `MAKE_TIMEOUT=900 .heirloom_work/vid/build_queue.sh pebble`.
- An earlier netlist, with FF delay lines in the output boxes, came to 7239 LC (94 %). Moving the box taps and the
  syncs into block-RAM rings, and issuing the ROM addresses late, brought it to 6.7 k.

## Deviations
- **The figure layer is a synthetic stand-in.** It is a chevron field through 8-colour cycles fitted to the
  windows' k-means. In the clip it is real material, most likely a mirrored, colourised camera image. Its
  statistics match; its pixels do not. In Video mode the camera drives it.
- **The crown is regular**: a row of rounded tongues, 115 px apart and 45 deep at the photo. The clip's crown is
  irregular and asymmetric. The figure's sides wobble on a single sine.
- **Row edges are exact rows.** The still has 1–2 line blends and two 2-line phase slips.
- **The colouriser is the median over u**, so per-ripple irregularities average out. The window edges are hard and
  get the shell's 9 px blur, where the still's are about 8 px.
- **The brightest yellows clip** at the shell's white cap, about 776 output luma. These are the B-row crests and
  the outline.
- **The picture sits 4 px right of the model** (the shell's convention), and the left 8 px fade in from black.
  The capture borders are not drawn.
- **Video mode frays the ripple edges** at the defaults: the camera's fine texture moves the phase up to 0.04 of a
  ripple around its mean. The picture itself reads through the windows and, with P12 up, inside the figures.
- **Resolutions.** 720p shows the same picture as 1080p. SD shows the centre 4:3 (virtual x 240..1680), so it
  crops the leftmost ripple's outer part and the right figure's outer tongues.

## K6 top +25 % and default 100 % (2026-11-15)

- **Ron:** the camera effect at K6 = 100 % 25 % stronger (bend / element programs); the orchestrator set K6's default to 100 % (initial value 1023) and the version to v0.1.2.
- **Classification.** **BEND / ELEMENT**: K6 Camera feeds the camera luma into the ripple phase (a bend), the figure palette index (recolours the drawing by luma) and the crown drip (a displacement).
- **Change.** Zone slot 41: G = 1.25 k / 4, 9 bits, 0 .. 318 (was 0 .. 255). 100 % is now x5 the v0.1.0 gain (was x4). s' is 11 bits (0 .. 1267); the palette's 3.5 s' uses s'(10 .. 1); the crown drip reaches 356 lines. The Osc shares the gain. Per-field arithmetic only; the latency is unchanged.
- **Look.** Old against new at K6 = 100 % (bear, 720p / 4, K6 glide bypassed in the scratch copies): `.heirloom_work/rb_pebble/k6b/k6b_cmp.png`. The same picture with a stronger camera bend; no wrap or garbage.
- **Build (v0.1.2):** router1, all six configs on seed 1 (`.kinetic_work/tools/k6build.sh heirloom pebble`). Post-route Fmax: HD Analog 98.79, HD HDMI 98.73, HD Dual 97.51 (worst HD 97.51), SD Analog 89.29, SD HDMI 95.88, SD Dual 100.89 MHz. Up to 6912 / 7680 LC.

## v0.1.3: HW-captured defaults (2026-11-20)

Ron dialled the look in on hardware (v0.1.2), captured with `./capture_preset.sh --defaults`:
K1 Ripples 567, K2 Bend 823, K3 Rows 657, K4 Speed 782, K5 Inlay 586, P12 Veil 861 (K6 Camera and S7-S11
unchanged). The vmprog was repacked from the v0.1.2 bitstreams (only the settings block differs, 193 bytes), so
timing, seeds and LC are as in v0.1.2. Presets are unchanged.
