KILIM (programs/ron root)
v0.1.0 built 2026-12-11, not flashed. Concept round 10, DEFAULT frame j_kilim_two (two steps, 48-px tiles, Alike).
Started from latent v0.3.0 (static generator, soft picture, block-grid hold, sequencer, output stage).

What it does
  One sheet of latent's black/white static. Square tiles (a corner at the screen centre) fold the static's read
  position: plain in the dark, then one mirror / two mirrors / eight-fold where the picture is bright. The
  thresholds sit inside the picture's own tone range, measured every field. The sheet slides under the folds:
  plain areas drift, folded tiles turn.

Controls
  K1 Grain (45 %)  K2 Tile 24..96 px, 1080-line units (48)  K3 Steps 2/3/4, label index decoded (2)
  K4 Turn: static offset round a circle a tile across, works at Speed 0 (0)  K5 Speed bipolar, still +-20 (+34 %)
  K6 Camera (100 %): 0 folds nothing; turning it up, the brightest fold first and the folded area grows
  S7 Drift/Rock  S8 Alike/Each its own  S9 Blind/Tinted (dots at 256/704 over camera chroma)  S10 Fore/Back
  S11 Video/Osc  P12 Order (50 %): the share of the picture's range that folds, 6 % at 0 .. 84 % at 100 %.
  Grain/Steps hold +-3 counts (free for 15 fields); Tile/Turn/Camera/Order glide 1/8 a field.

Fold table (once a field, vertical blanking)
  The soft picture's darkest and brightest level (boxes inside the source's line) eased a quarter a field, the
  first reading whole. range = max(brightest - darkest, 40); base = darkest (Back: 255 - brightest, table
  written from white down). share = (16 + P12 x 200/1024)/256, x Camera. First threshold = base + range x
  (1 - share); the n-1 thresholds split the folded part into equal bands. Five serial multiplies, then 256
  table entries (two clocks each).

Engine (processing_delay_clks 40; own avid, parity-locked, 4 clocks after the source's; cN after that avid)
  c1-c2 input latch, Osc | c3-c6 box 4 px (2 SD; a box past the source's line end repeats the last one),
  one-pole down-screen average (r_pic 512x8), field darkest/brightest, fold table r_lut 256x2 |
  c14-c19 fold latched per dash block, held down the block row (r_hold 2048x2) |
  c18 x fold: accumulator min(u,T-1-u) in dash units, forward/hold/back, reset at the tile edge; y the same per
  line (tests registered a clock ahead) | c19-c21 eight-fold swap, choice of position and base, dash position |
  c22-c31 latent's hash chain | c32-c36 four flip layers, level, [1 2 1] luma, white 768, blanking gate.

Block RAM 16 (HD Analog): r_pic 1, r_lut 1, r_hold 1, sync 1, chroma 2, hash 3, fine 3, row starts 1, scales 2,
  sine 1. All no_rw_check, emulate_transparency 0.

Build (stock LZX, router1, builder seed 1, no [firmware] seed)
  HD Analog 81.79 MHz 4773 LC 16 | HD HDMI 83.89 4774 16 | HD Dual 84.98 4879 17 | HD Standalone 88.07 4769 16
  SD Analog 84.88 4924 17 | SD HDMI 86.66 4828 19 | SD Dual 81.39 4996 20 | SD Standalone 86.97 4906 19
  SD Standalone: seed 1 route killed at 300 s (the core's sync_out_gen self-add), built by the stock fallback.
  History: first build HD HDMI 72.57 (row tests into the 24-bit row-fold add); fixed by registering the tests.
  Camera fix: +156 LUT (standalone 2,467 LUT, 1,082 carry, 16 EBR); dupin clean.
  HD HDMI pin-skew reading at seed 1 (one route): HSYNC -0.22 ns, data -2.33 .. -0.62. No sweep.

Verification
  Whole-number model .kilim_work/model.py, run from power-up (each field's measured range feeds the next field's
  table). GHDL vs model, Y U V, 0 differing pixels: 720p default, black, bear, Osc, 1080p dec 1, NTSC dec 1 (both
  fields), 1080i dec 2, K3 512/1023, motion pair, Back + selfie + K6 68 %. Mirrors: 0 breaks in 128 tiles.
  Thin lines: none >= 24 px. Camera noise +-6 (per-field ranges): 0.12 % pixels, 0.13 % folds change.
  Folded share at K6 0/25/50/75/100 %: test 0/9.7/17.5/21.4/24.7, bear 0/7.6/25.1/35.6/47.6,
  selfie 0/0.6/3.5/8.4/18.3. Default frame vs the concept's fold map: 93 % of tiles agree.
  Black and flat pictures stay plain at any Order (Fore and Back).

Differences from the concept page
  - Square dashes (2:1 turned tall in half of each eight-fold tile).
  - Carpet white share moves with time (mean 49.5 %, sd 16 %; plain 50.6 %): Alike tiles read one piece of the
    sheet. Counterchange fixes it but draws bowties, so not used. Ron to judge on hardware.
  - Order is a share of the picture's own range (auto-ranged), not fixed tone levels.
  - One mirror always "each its own". White 768, luma [1 2 1]. Generated avid.

Resolution
  Sizes in 1080-line units from the timing ID; row step = column step exactly at 1080p/720p. SD/interlaced step
  per field line; tiles round to whole pixels/lines (48 -> 24 px x 11 field lines at 480i, up to half a line off
  square). Box 2 px at SD. Motion in real time.

Not yet known (needs hardware)
  - HD HDMI bars on moving static (damier conditioning built in; next: wider filter, lower white, larger smallest
    dash).
  - selfie-type pictures (saturated figures at mid luma on a mid-grey ground) separate only by their brightest
    parts; Order ~70 % shows the bodies as plain silhouettes.
  - After a cut to a flat bright picture (or at power-up) the bright area folds for ~10 fields while the range
    eases in.
  - Whether the carpet's light/dark swings read as flicker; whether camera noise boils the outline.
