# Matrix Rain

**Status: v1.0.0 FINAL except presets** (Ron signed off 2026-10-05; HW-validated). The 8 presets are hand-written placeholders — recapture on the device with `./capture_preset.sh`. HW history: v0.3 Reveal masked the rain into a block and static vertical colour blocks covered the screen (most likely Reveal's video-lit glyph field) → v0.4 Luma Size + Black/Video background, Rainbow dropped → v0.4 too subtle (shrink-only, lit rain only, invisible at low density) → v0.5 Image (size both ways + tail persistence) → v0.5.1 slower K1 range, K5 0% = green → v0.6 brighter fade (hot rows, glow 520) + vertical glitches.

## v1.1.1, 2026-12-31: Ron's answers on the question page

- **Every rain colour is the one the knob names.** Both chroma values were written `512 - signed(...)`, which GHDL synthesis builds reversed, so blue drew as
  its opposite, and so on. Now `to_signed(512, 13) - ...`. The default green came out of that fault and Ron keeps it: K5 0 to 79 of 1023 (`s_neon`)
  draws today's green bit for bit, white at the top likewise.
- **Presets set again** for the true wheel: Heavy Downpour K5 264 (blue), Toxic Lime 904 (lime), Rising Code 776 (amber). The K5 840 note below is void.
- Checked at 1080p30 against v1.1.0: K5 0 and 79, white, Glitch Signal and Matrix Vision d = 0.00.
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 88.35, SD Analog 90.70, HD HDMI 90.13, SD HDMI 91.11, HD Dual 89.96, SD Dual 87.48, HD Standalone 84.68, SD Standalone 84.88; HD HDMI HSYNC -1.17 ns.

## v1.1.0, 2026-12-31: approved changes of the published-set review

- **Image lights the rain** above 50 % of P12: per luma level l the param RAM's
  top 5 bits hold a light g = 16 - dep*(15-l)/16 (dep = 0 at half travel, 15 at
  full; so 2..16 of 16), heads never below 8/16; the fade scale loses 1/8, 1/4
  or 1/2 under bright levels, so tails stay lit there. g is applied to the
  finished pixel (S14 multiply, S15 + black x (16 - g)), after the colour
  stage, so the published hues are untouched. The two stages replace the
  output register and one IO pad: latency unchanged. At P12 <= 50 % g = 16
  everywhere and the picture is the same bit for bit.
- **K6 shows its four real sizes** (16 / 32 / 64 / 128 px). The default loads
  as the label index 1; positions above 3 use the top two bits as before.
- **Presets**: Heavy Downpour blue, Sparse Drift white with 128 px glyphs, Rising
  Code amber with 64 px glyphs, Glitch Signal violet, Toxic Lime moved to the
  spot of the wheel that draws lime (K5 840; at 904 it is the default green).
  The hues were chosen by eye on the colours the program draws today: the green
  chroma terms are pinned by a reversed subtraction (left as it is), and if
  that is ever corrected Toxic Lime has to be set again.
- **Same speed in every format**: mutation, frame count and glitch timing count in
  eighths of a 1080p30 frame; drops take 0, 1 or 2 whole 1080p30 steps per field,
  the columns staggered. 1080p30 is unchanged bit for bit.

Checks: 1080p30 with the published settings unchanged bit for bit in every scene
with P12 at 50 % or below (power-up and six presets); at 60 fields the new
program after 60 fields shows the drops where the old one had them after 30.
Latency 24, HSYNC in step. HD Analog 6,740 cells, 21 block RAMs, 88.1 MHz on
seed 1 (86.2 on seed 2); HD Standalone 6,631 cells, 84.9 MHz on seed 1 (78.4 on
seed 2).

Classic "Matrix" digital rain for Videomancer. A black field is divided into
square glyph cells (16<<zoom px). Every column carries **three independent
falling drops**: each advances once per frame at its own speed (re-rolled at
every respawn), draws a hot white-green head glyph and a green tail that fades
smoothly into black over the tail length, then waits a random gap above the top
before falling again. Glyphs are a static random field the rain reveals: the
head glyph shimmers, 1 cell in 8 flickers fast, the rest re-roll slowly.
**Image** (P12) is the strength of the input picture's hold on the rain. The
rain keeps falling across the whole screen; under bright parts of the picture
glyphs grow (up to 2× wide, bold) and tails stretch (up to ~3.8×, so even
sparse rain fills bright areas and lingers there); under dark parts glyphs
shrink to 0.4× with normal tails. 0% = plain rain. **Background** (S10)
is black or the input video; nothing else ever colours the background.

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 88.13, SD Analog 87.86, HD HDMI 93.25, SD HDMI 87.91, HD Dual 88.68, SD Dual 88.62, HD Standalone 84.88, SD Standalone 84.68; HD HDMI HSYNC -1.52 ns.

## Controls

| Ctl | Reg | Name | Effect |
|-----|-----|------|--------|
| K1 | 0x00 | Fall Speed | base fall rate 0.125–1.3 rows/frame (= v0.5.0's 0–30%; each drop runs 1.0–1.875× of it); default 25% |
| K2 | 0x01 | Density | upper half: respawn gap long → zero; lower half also thins how many respawned drops are visible |
| K3 | 0x02 | Tail Length | 2–33 trail rows; the fade curve always spans the whole tail |
| K4 | 0x03 | Mutation | glyph re-roll speed |
| K5 | 0x04 | Colour | 0% = phosphor green, then cyan→blue→violet→red→orange→amber→lime (64-step wheel); top step = white |
| K6 | 0x05 | Glyph Size | cell size = 16<<zoom px, four named steps (16 / 32 / 64 / 128 px) |
| S7 | 0x06 b0 | Head Glow | 1-glyph-px horizontal bloom on the head glyph |
| S8 | 0x06 b1 | Mirror | mirror glyphs horizontally (authentic look) |
| S9 | 0x06 b2 | Rise | drops travel upward (glyph field unchanged) |
| S10 | 0x06 b3 | Background | Black / Video (rain drawn over the input) |
| S11 | 0x06 b4 | Glitch | every 0.5–2.5 s a band of 1–4 rows (torn sideways) **or** 1–4 columns (torn vertically), 50/50, lights and scrambles for 2–17 frames; whole field mutation-bursts |
| P12 | 0x07 | Image | input luma → glyph size (0.4×…2× wide) + tail persistence (1×…3.8×); above 50% also rain brightness (1/8 under black … full under white); 0% = plain rain |

## Implementation notes

- **Grid:** the 16×16 glyph bitmap is drawn into a cell of `16<<zoom` px.
  `col = x>>(4+zoom)`, glyph pixel `(x>>zoom) mod 16` — pure bit-slicing.
  Column count is rounded UP so a partial right-hand column still rains.
- **Drops:** three 128×16 head BRAMs (one per drop, read in parallel by the
  renderer) hold signed 11.5 fixed-point row positions (negative = waiting above
  the top), plus a drop-info BRAM with 4 bits per drop (alive, speed factor j).
  Once per frame a vblank FSM walks the columns (9 clocks/column, all drops in
  parallel): `pos += base*(8+j)/8`; off the bottom → respawn at `-(gap)` with
  fresh j and alive bit. Gap = `rnd8 * (255-density) >> (6+zoom)` rows; a drop
  waiting further up than the current longest gap is respawned at once, so
  raising Density responds within a frame. Density never pops a column mid-fall.
- **Render:** per drop, distance below head → lit/head flags; the nearest lit
  drop wins. Fade index = `dist * round(512/tail) >> 5` (constant 32-entry k
  table) into a 16-entry level curve `500*(1-i/16)^1.5`.
- **Colour:** every lit pixel is a level L above black: `Y = 64 + L·k`,
  `U/V = 512 ± L·k·|c|/512` (chroma scales with luma, so the tail truly fades
  to black). c (signed chroma per level) and k (scale8 luma gain) come from the
  palette ROM `C_PAL` generated by `genpal.py`: 64-entry hue wheel + white,
  stored U/V-swapped (U = Cr); k keeps dim hues (blue, red ×½) from sitting
  clipped. Fade curve (v0.6, brighter): two "hot" leading rows at L 620/580
  drawn with ¾ chroma (pale bright green — saturated green tops out near
  L≈520), then `520·(1−(i/16)²)`, holding near full for the first half of the
  tail. Head L=704 (Y=768 cap) and glow L=520, both half chroma. Chroma mode
  (full / ¾ / ½) applied in its own stage (S12c). Palette word read once per frame.
- **Image:** a luma map (8192×4 EBR, two frame-parity banks of 64×64) holds
  the luma level l (0..15) per luma cell (the glyph cell; 2×2 cells at 16 px),
  sampled at each cell's centre (4-px average) into this frame's bank; the
  renderer reads last frame's (no collision, no mid-glyph change). A per-frame
  sequencer (`p_pseq`, 5 clocks × 16 levels in vblank) fills a 16-entry param
  RAM: with b = r·l, d = r·(15−l): scale `s = 1 + b/256 − 0.6·d/256` (→ 16/s
  via `C_INV16`; growth widens only, shrink is both axes), tail stretch
  `m = 1 + (b>>8)/5` (stretched tail `tail·m`, fade scale `4096/(tail·m)` via
  `C_KF12`·`C_RM`). Per pixel the param word is looked up by l: lit test
  `dist < stretched tail`, fade index `dist·scale >> 8`, glyph pixel = centre
  offset × 16/s >> (4+zoom) (outside −8..7 = off-glyph). The drop respawn limit
  is rows + longest stretched tail so bright-area trails finish.
- **Video background:** input y/u/v written to a 256×32 EBR ring every clock,
  read 17 behind (output trails M by 16, M trails the source by 4–5). Dry path,
  no U/V swap.
- **Hardware contracts:** generated avid (cubist pattern: parity-locked start
  2–3 clocks after the source avid, fixed per-field pixel count = the field's
  longest source line); frame start = first vsync edge after active video
  (serration-safe); height from the generated avid's line count; output gated to
  Y=64 / U=V=512 outside the generated avid.
- **Pipeline:** M → S0 coords + centre offset + RAM addresses → S1 align / Rise
  flip → S2 per-drop distance, luma level → S3 param RAM → S4 params → S5 lit /
  head vs stretched tail → S6 glyph index, nearest drop → S7 offset × 16/s, fade
  product → S8 glyph pixel + inside, fade level → S9 glyph ROM → S10 bit/glow →
  S11 select × colour gain → S12 Y + chroma partials → S12b recombine → S13
  chroma, background, gate → S14 pixel × image light → S15 + black, output regs
  (17 clocks from M). `C_SYNCD` = 13.
- **Resolution scaling (v1.0.2, 2026-10-18):** the glyph grid, luma map and
  glitch bands run in virtual 1080-line units: Q.1 x accumulators (`m_xa` /
  `m_xsa`, step 1 / 1.5 / 2 per pixel) beside the real `m_x` (which still ends
  the generated avid), a Q.8 per-line `m_ya` (step 1080/active lines per field
  line), the timing ID `registers_in(8)` decoded free-running.  Column count
  uses the virtual width (`s_Wvm1`); the luma-map centre triggers became
  "centre bit rose" flags (a 1.5 / 4.44 step jumps over the exact centre).
  720p now matches 1080p; SD shows the left 1440 units of the 1080p layout
  with square glyphs.  At the smallest Glyph Size (K6 < 25%, 16 units) an SD
  glyph is only ~3.6 field lines tall, so it reads as dashes, not katakana.

## v1.0.3 (2026-10-18): fit, same picture

v1.0.2's scaling pushed the stock LZX SDK's SD Standalone config (its core is
~500 LC bigger than the HD ones) to 7821/7680 LC, so nextpnr could not place
it. v1.0.3 removes logic only. The picture is unchanged bit for bit:
- **`no_rw_check` on the 7 written RAMs** (3 head RAMs, drop info, luma map,
  param RAM, video ring). None of them ever needs a read and a write to the
  same address. The vring read trails its write by `C_VDLY`. The update
  walk's one same-address read falls in vblank and is never used. The luma
  map writes one bank and reads the other while video is active. The param
  RAM is written in vblank. This drops yosys's read-before-write emulation
  (−285 LC).
- **Respawn draws share one hash and one multiplier.** `mix16` is linear over
  GF(2), so the six per-drop `mix16(lfsr xor K)` draws equal `s_rnd xor
  mix16(5A3C xor K)`. `s_rnd` is held in `u_um` the clock after `U_W1`, so it
  sees the same lfsr value. The three `rnd8 * sparse` products now run through
  one multiplier on consecutive walk clocks (`U_LAT`/`U_SPD1`/`U_SPD2`). The
  gap slices land by `U_ADD`, so the column period and lfsr timing are
  unchanged (−361 LC).

| | before (v1.0.2) | after (v1.0.3) |
|---|---|---|
| stock SDK SD Standalone (packed) | 7821 / 7680, does not place | **7175 (93%)**, routed, 49.3 MHz (Fmin 27) |
| dev 6 configs | 7317–7341 (95.5%) | 6619–6636 (86.3%) |

Bit-exact proof: a GHDL side-by-side (`.scaling_work/matrix_rain_fit/equiv/`).
It runs v1.0.2 and v1.0.3 on the same stimulus and compares the full
`data_out` record every clock. It also compares every drop-RAM write (address,
head words, info word). Runs: 1080p, 720p and 480i at real rasters and
blanking, plus knob-sweep runs (all 8 controls re-rolled every field) at
1080p, 720p and 480i timing IDs. That is ~36 M clocks and 3.7 k drop-RAM writes, with 0 mismatches. A deliberately
wrong constant was caught by the write check.

## Build seeds

v1.0.3 (2026-10-18, fit): `./build_programs.sh ron matrix_rain` (router2), 21 EBR, machine heavily loaded:

| Config | Seed | Fmax (MHz) | LC |
|---|---|---|---|
| HD Analog | 1 | 82.15 | 6623 |
| SD Analog | 1 | 86.96 | 6636 |
| HD HDMI | 1 | 77.94 | 6619 |
| SD HDMI | 1 | 82.20 | 6636 |
| HD Dual | **3** (seed 1 missed, seed 2 stalled the router) | 88.35 | 6631 |
| SD Dual | 1 | 86.11 | 6624 |

v1.0.2 (2026-10-18, resolution scaling): `./build_programs.sh ron matrix_rain` (router2), all six
configs pass on seed 1 — HD Analog 80.30, SD Analog 70.30, HD HDMI 80.16, SD HDMI 82.64,
HD Dual 76.92, SD Dual 77.42 MHz; 7317–7341 LC (95.3–95.6%), 21 EBR.

v0.6.0 / v1.0.0 (same bitstreams): all six configs pass on seed 1 — HD Analog 82.0, HD HDMI 82.3,
HD Dual 76.4, SD 76.1 / 86.3 / 78.5 MHz; 7120 LC (93%), 21 EBR. Near the fit
ceiling: new features need logic removed first. (v0.5.1 needed seed 2 on both
Analog configs after a router2 stall.)

## Glyph set / font

Half-width katakana **U+FF66–U+FF9D** (the authentic Matrix characters), digits
**0–9**, and a few Latin/symbols (`A Z : = * + - .`) — 74 glyphs total.

Font: **GNU Unifont 15.1.05** (`unifont_jp.hex`), a native 16-px bitmap font,
dual-licensed GNU GPL-2.0-or-later (with the font embedding exception) and SIL
OFL 1.1 — both compatible with this program's GPL-3.0. The vendored `.hex` is a
verbatim subset of the upstream data (the glyph rows for the codepoints we use,
in ROM order); `matrix_rain.py` only re-packs it into VHDL. Each half-width glyph
is 8×16 and is centred in its 16×16 cell, so the **Mirror** switch is meaningful.

## Build / verify

```
./build_programs.sh ron matrix_rain          # runs the py hook, synth, packs .vmprog
# -> out/rev_b/ron/matrix_rain.vmprog
```
