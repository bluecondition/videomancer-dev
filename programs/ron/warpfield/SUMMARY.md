# Warpfield — radial starfield: stars fly at you (or away)

## What it does
Starfield's radial sibling. Instead of 8 sideways parallax layers, 6 zoom
*shells* stream stars out of (or into) a vanishing point: each star spawns
far, a pinpoint, and grows eightfold into a big flare as its shell
approaches, sweeping radially outward with speed proportional to its distance
from centre, the classic warp/hyperspace field. The stars themselves (a
white-hot point in a coloured glow, long thin rays), twinkle, the shimmer
palettes, B&W mode, the Deep Space nebula background and Luma Mode (the
picture's brightness sets the light of the stars in front of it) are shared with starfield. The vanishing
point can wander in a slow Lissajous (K6 Drift), scaled to the measured
picture so it never leaves the frame. Direction reverses the flow: stars
recede and vanish into the deep.

## How it works
Per shell, scaled coordinates S = BIAS + (pixel − centre)·k are pure
accumulators (+k per pixel, +k per active line); k is a 1.15 zoom step swept
three octaves (1 → 1/8) per cycle from a 256-entry one-octave exp2 EBR table
(linearly interpolated via the shared multiplier — raw 256-step zoom would
judder ~2 px radially at slow warp — then shifted by the octave), so cells are
32–256 px on screen and the kernel magnifies 1×–8× for free. Shell phases sit
⅙ apart on a global 24-bit phase accumulator; bits 19:16 of the per-shell sum
form a re-seed epoch XOR-folded into the hash seed, so a wrapping shell
respawns a fresh population exactly while its fade envelope passes through
zero. Each shell has its own look (six kernel ROMs); a star gets brighter with
depth through the envelope. Twinkle × shell-fade × size gain form the
envelope multiply; the tail (max tree, Brightness, tone ROM, palette) is
starfield's. The nebula is read twice from one ROM (4x and turned 8x
stretch, two drifts), as in starfield. All frame set-up (quadratic Warp speed curve, Lissajous
parabola-sine, amplitude and half-dimension scaling, centre×k line origins)
runs through ONE shared serial 13×16 multiplier in a 256-step vblank sequencer
(8 clocks a step, power-of-2 slot layout). Raster width/height are measured
cascade-style (avid run / active-line count). Total latency 20 clocks.

Six shells (not starfield's 8) is the HX4K fit budget: 8 shells synthesized to
115%.

## Controls
- **K1 Layers** — 1..6 active zoom shells
- **K2 Density** — star density (in both modes)
- **K3 Brightness** — works like an exposure: less light = smaller cores and shorter halos
- **K4 Palette** — 8 colour sets (Ron's spec 2026-10-07): Silver (white, silver, blue), Candle (white with yellow/orange), Twilight (blue/purple/pink), Neon (green and magenta), Ember (red/pink/orange), Honey (all yellow hues), Rainbow (R/G/B, ±45° shimmer), B&W. Entries carry a per-entry luma dim (×1, 7/8, 3/4, 1/2) for silver/gold/amber, applied to star pixels only.
- **K5 Size** — how far the stars shine: a gain on the star's light, 0..3 levels, dithered per star
- **K6 Drift** — vanishing-point Lissajous amplitude (0 = locked centre)
- **T7 Direction** — Toward / Away
- **T8 Video** — Off / On: the stars shine over the input picture: their luma is added, the video's colour under them is hidden by the star's weight (a quarter from weight 24, all from 64), so a star keeps its own colour. Deep Space = faint blue-violet cast on the video. Lively mood rides the Warp slider at >= 50%.
- **T9 Luma Mode** — K2 places the stars as in manual mode; their light is at most twice the softened video tone in front of them, so dark areas are empty and no star is cut at an edge
- **T10 Background** — Off / Deep Space (nebula + gradient)
- **T11 Gate** — Luma Mode: steeper tone ((luma−256)×4), dark greys stay empty; manual mode: thins the field to the two bold magnitude classes
- **Slider Warp** — flow speed, quadratic: a shell takes ~2.4 min from far to
  near at 10 %, ~5.7 s at 50 %, ~1.4 s at full (three octaves of zoom), the same
  in every format; at 0 it creeps on, an octave in ~2 min — the headline
  performance control

## Presets
Init (power-up), Cruise, Hyperspace, Star Portrait (Luma Mode + Gate), Star
Drift (Video on), Retreat (Away, nebula), Tunnel Weave. Set from pictures, not
yet captured on hardware.

## v1.3.0, 2026-12-31: approved changes of the published-set review
- **Nebula without rows**: starfield 3.3.0's cure (same ROM read on alternate
  clocks, the second reading twice as large, turned, at half the drift; scaled
  to the old mean and contrast, without the tile's two lowest bits). No block RAM. The blue at power-up is
  otherwise as before.
- **Luma Mode shows the picture** (`hit_thr_r`, `lbright_r`, `x0_ram`): the
  camera no longer decides where a star may stand, only its light. K2 places
  the stars as in manual mode (up to 75 % of the cells at any tone; 1.2.0 had
  70 % at white and half of that at mid grey, 1.1.5 12 % at white), and each star gets at most 2 x (tone - black), with Gate 4 x (tone - 256). The
  tone is softened along the line and down the lines (8-unit columns, 1/8 a
  line). The column words share the line-origin RAM (`x0_ram`, now 256 x 32),
  so SD Dual keeps its last block RAM. The luma size boost is gone.
- **Warp 0 creeps** (sequencer step 5): 6 - (P12 / 32) is added to the step
  while that is above 0. From P12 19 % up unchanged.
- **Same speed in every format** (`step15`, `ph27`, `dphx`, `dphy`): flow,
  drift, nebula, twinkle, fade and shimmer step 4 (60 fields), 5 (50), 8 (30) or
  10 (24, 25) eighths per field, by the timing ID. 1080p30 is unchanged.
- **Presets**: each its own scene; Star Portrait replaces Nebula Dive; Init
  added. Star Drift has the Luma switch off (the review's start values had it
  on: the stars then sat only on the bright parts of the live picture).
- **Free room**: `no_rw_check` on `vdly_ram` (its pointers are always 13 apart).
- Checks: at 1080p30 power-up without the nebula, and Direction Away at P12
  900, are identical to 1.2.0 (d 0.00). LZX latency check PASS (20 = 20).
- Size and speed: HD Analog 7329 cells, 27 RAM, 91.25 MHz (seed 1), 90.50 (seed 2); SD
  Dual 7575 cells, 31 RAM, 80.55 MHz (27 needed).
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 91.25, SD Analog 87.61, HD HDMI 87.32, SD HDMI 87.70, HD Dual 83.27, SD Dual 80.55, HD Standalone 86.39, SD Standalone 84.90; HD HDMI HSYNC -0.57 ns.

## v1.1.0 (2026-10-06) — finalization pass
- `program_type` → `processing`: Luma Mode reads input luma, and `synthesis`
  routes no input (T9/T11 were dead on hardware).
- Blanking gate: neutral black (Y 64, U=V 512) outside the latency-aligned
  avid (accumulators freeze in blanking and repeated the last star).
- Saw-active vsync guard: per-field steps (phase, drift, twinkle, nebula,
  height capture) run once per field under serrated analog vsync.
- Levels: Y = 64 + 11/16·product capped at 768 (was 0-based, peaks 1019+
  killed star chroma on hardware).
- K2 Density live in Luma Mode as the gain; T11 Gate has a manual-mode
  meaning (bold stars only).
- Shell fade over 32 phase counts (16 = one field at full Warp → pops).
- Hash `× 0x9E37` in canonical signed-digit form (6 terms): −384 LUT4
  standalone, bit-identical hash. Net LUT4 4389 → 4100 standalone.
- Build with `NEXTPNR_ROUTER="--router router1"`.
- HW feedback 2026-10-07 (colours approved): big stars were sliced FLAT at
  cell edges — kernel reach 7 units vs offsets 2..13 in a 16-unit cell, and
  the neighbouring cell draws only its own star. Fix: offsets 4..11 and
  every kernel invisible beyond 4 units (window 2.5→4.0, sigmas scaled;
  level-3 gauss 2.8 → 1.8), spike offset clamp removed. Top glow level is
  ~65% of before, which also answers "largest stars too big"; Size knob
  scaled ×3/4 (at +4 levels everything sat at max level all cycle).
- Video overlay (T8, 2026-10-07, Ron's request): first built ADDITIVE (star luma
  added, chroma shifted) — Ron: 'blends with the video too much'. Rebuilt as an
  alpha OVER composite: 5a star colour, 5b under-layer + differences, 5c mix
  (f_mix shift-adds) + blanking gate; Brightness pre-scaled ×11/16 free-running
  so no 12-bit scaling adds in the pixel path; LATENCY 15 → 17 for all modes. Mood moved off the switch onto Warp.
  Video sample comes through a 16-deep EBR delay line (2 EBR): reading
  pipe(14).u/v un-pruned ~450 FFs of the FF pipe and overflowed to 7722 LC.
- Palettes: K4's upper four positions were the same four colour sets with
  Lively on, and Warm/Cool were one hue at three saturations. Now 8 distinct
  palettes on K4 (B&W is position 8), Lively moved to T8. Entries authored
  as sRGB hues → BT.601 → hardware U/V-swapped (red = U 960 / V 360), scaled
  to chroma magnitude 300–360; 512-entry shimmer ROM.

## Build (v1.1.0, 2026-10-07, router1, alpha-over video + luma boost)
All 6 configs seed 1, first try. HD Analog 80.5 MHz / 7595 LC, HD HDMI
78.2 / 7588, HD Dual 80.1 / 7611; SD Analog 75.8 / 7582, SD HDMI 74.0 /
7597 (SD Fmin is 27 MHz), SD Dual 82.8 / 7600. 24/32 EBR. **99% LC -- the
chip is full.** Any further feature must remove something first (candidates:
manual-mode Gate, palette luma dim, Deep Space video cast). No non-1 seeds.

## Status
**v1.1.0 FINAL except presets — Ron signed off 2026-10-07** ("I think we can
finalize Warpfield"). HW-validated across the session: palettes ("colors look
good"), cell-safe kernels ("looks really good now"), alpha-over Video. Presets
are hand-written; capture from hardware with `./capture_preset.sh`.
Identity fixed 2026-10-11 (Ron): `program_id` `com.lzxindustries.warpfield` →
`com.ron.warpfield`, `author` "ron", url → bluecondition/videomancer-dev
(TOML-only; vmprog repacked from the same bitstreams). Starfield got the
same cell-edge kernel fix in its v3.1.0 pass.

## Community port — fit for the stock SDK (v1.1.2, 2026-10-14)
- The stock LZX SDK builds 8 configs, and its SD Standalone core is ~600 LC
  larger than HD. v1.1.1 packed to 8190/7680 LC there (HD Dual 7902).
- v1.1.2: six bit-exact changes.
  1. **Serial multiplier.** The shared 13x13 multiplier is now serial (13
     shift-add steps, started by `s_mgo` when a step writes `s_ma`/`s_mb`). The
     vblank sequencer steps every 4th clock (256 steps = 1024 clocks, still long
     before the first active line). Every product is read exactly 4 steps after
     its operands are written, with no write in between.
  2. **Line origins in EBR.** `x0` (6 x 24 FF, feeding nothing but the hsync
     reload) lives in a 8 x 32 EBR. It is read back one shell per clock after
     each hsync.
  3. **Dropped no-op reload.** Tick 18's `s_mb <= k16(v_li)` reloaded the value
     tick 14 had just written.
  4. **Cheaper distance test.** `|sub - offset|` is one signed subtract plus a
     conditional negate (it was two subtracts and a mux).
  5. **Envelope multiply.** env is 0..16, and 16 passes w unchanged, so
     the rest is an 8x4 multiply.
  6. **Split star hash.** The hash input is (x cell, y cell), so
     `(hx*256 + hy) * 0x9E37 mod 2^16 = ((hx*0x37 + Y_hi) mod 256) & Y_lo` with
     `Y = hy * 0x9E37 mod 2^16`. Y is computed once per line per shell in the
     hsync walk, which leaves an 8-bit multiply-add per pixel.
- Proven bit-exact against v1.1.1: GHDL side-by-side, 40 frames (403 x 201
  raster), knobs and switches changing mid-picture, 0 mismatches in 3.24 M clocks.
- Packed LC (stock SDK): SD Standalone 8190 → 7502, HD Dual 7902 → 7219.
  EBR 24 → 26 (HD Dual 27).
- Tried and dropped (no gain): one shared write port for `sy_acc` (+90 LC: the
  per-shell adders already absorb the seed mux), and `sy_acc` in EBR with a
  per-line snapshot (-30 LC only: FF-only snapshot registers each take an LC).

## v1.1.3 (2026-10-17) — K1/K4 labelled defaults (community fix, folded in)
The firmware loads a labelled default as its label INDEX: Layers "5" loaded
as 4 (below 171 = 1 shell) and Palette "Twilight" as 2 (bits 9:7 = 0 =
Silver). K1 below 6 and K4 with bits 9:3 = 0 are now taken as the label.

## v1.1.4 (2026-10-17) — resolution scaling
- The shell coordinates run in virtual 1080-line units, stepped from the video
  timing ID (`registers_in(8)`). Two more ticks in each shell's sequencer slot
  run the shared serial multiplier: `ky = k * y step` (tick 22 -> 26, Q.4 per
  FIELD line: 1.0 / 1.5 / 2.0 (1080i) / 4.4375 (480i) / 3.75 (576i)) and
  `k16 = k * x step` (tick 26 -> 30, 1.0 / 1.5 / 2.0 per pixel at 1080 / 720p
  / SD). The width and height measurements (centre, drift) count the same
  units (`s_xcnt` Q.1, `s_lcnt` Q.4), and so does the nebula raster
  (`s_xcnt` replaces the duplicate `pixel_x`, `pix_ya` Q.4). At 1080p every
  step is exactly 1 (bit-identical); at 720p and SD the cells, stars and
  nebula keep their size relative to the screen height, stars stay round on
  4:3 and SD is a 1440-unit window of the 1080 canvas.
- Cost: six 15-bit `ky` registers + a 14th `k16` bit; standalone LUT4
  3694 -> 3733, DFF 2605 -> 2711 (incl. the v1.1.3 label fix).
- The width counter `s_xcnt` also replaces the duplicate `pixel_x` for the
  nebula, so it resets at hsync (not at avid fall): the nebula path runs ~7
  pixels early and samples the frozen end-of-line count at the right edge.
- Build (router1, `NEXTPNR_ROUTER="--router router1"`): **HD HDMI seed 2**
  (seed 1 = 70.66 MHz: the vblank sequencer's tick decode -> `s_mb` enable,
  10.6 of 14.2 ns routing; an earlier build of the same logic, before the
  `s_xcnt` reset moved, got 77.84 on seed 1 -- placement noise), all others
  seed 1: HD Analog 78.97 MHz / 7133 LC, HD HDMI 78.00 / 7126, HD Dual
  87.06 / 7125; SD Analog 83.81 / 7126, SD HDMI 86.94 / 7128, SD Dual
  84.35 / 7130. 26/32 EBR, 93% LC. (v1.1.2 in this SDK, same router/seed: 75.87 / 6979, 82.30 /
  6987, 78.78 / 6985; 79.11 / 6999, 79.59 / 6991, 84.09 / 7002 -- 91%; the
  chip is no longer full since the v1.1.2 serial multiplier.)

## v1.2.0 (2026-12-29) — shiny stars
Ron sent a Shadertoy starfield ("extract some of the techniques to incorporate
into my starfield and warpfield programs - these stars look a lot nicer and
shinier than mine"). Taken from it: the 1/d glow, the |x*y| rays, the weaker
45-degree set (two of the six looks), and the long zoom from pinpoint to
flare. Not taken: its mirror fold. Controls, palettes, presets and defaults
are unchanged. The star, the tone ROM and the video overlay are starfield
v3.2.0's; see its SUMMARY and TECHNIQUES "Shiny stars".
- Three octaves of zoom instead of one: stars grow eightfold (was twofold).
- Offsets: along a row the star used only 2 of 16 places, and side-by-side
  twins (same height and colour) were common. Each place bit is now an xor of
  up to three hash bits, picked by a search over all shells and epochs.
- Motion checked on a film of one shell at full Warp: each field is the last
  one 1.050 times larger (1.0498 expected), over the octave changes too; the
  shell is empty for two fields where it starts again.
- The shared multiplier went from 13x13 to 13x16. One slice of the old width
  was left in it, and the first simulation showed specks one line high; mended
  (0 wrong of 20,000 random products).
- Build (stock LZX flow, seed 1, 8 of 8): HD Analog 90.96 MHz / 6882 LC, HD
  HDMI 84.80 / 6880, HD Dual 89.98 / 6992, HD Standalone 84.98 / 6699; SD
  Analog 90.38 / 7038, SD HDMI 85.82 / 6979, SD Dual 84.80 / 7135, SD
  Standalone 79.85 / 6880. 27 EBR on HD Analog, 31 on SD Dual (one left). HD
  HDMI pin reading: HSYNC 2.37 ns before the clock.
- Final code seen in simulation at 1080p; the film, nebula and video frames are
  from earlier passes of this version (the later change: star places). SD,
  1080i, Luma Mode, Away and Drift were not simulated. Hardware verdict
  pending.
