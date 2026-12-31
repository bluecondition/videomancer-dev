
## v1.1.0, 2026-12-31 (approved changes of the program review)

- **K2 Wave only grows.** Stages 5 and 6 are one octave now (`s_wfrac`): wave height 128 from K2 640, 160 from 700, 192 from 768, 240 from
  832, 256 from 896 (before: 240 at 767, then 128). The step to 160 sits at 700, not 704, so Solar Split keeps its stored K2. The teeth
  (`s_jbase`, now 0..6) have one strength in between for 64 counts around K2 256, 512 and 768, where they used to jump.
- **K6 Fringe is an even fade** from black-and-white static to full rainbow static: tint = band colour * `s_frt` / 256, `s_frt` = K6 / 4,
  glided once a field (`k6g`). Two partial products at s11, their sum at s12; no extra clock. Stored values moved to keep the pictures:
  default 408 -> 64, Thermal Scan 620 -> 128, Solar Split 800 -> 512, Still Negative 200 -> 16; Vertical Rain stays 1023.
- **P12 Flip has no dead stretches at a low Wave** (`s_fill`, `v_dith` in s5). Wobble/4 spans half the wave height of the 128-wide slot of
  the class wheel, the dither 64; below K2 640 the rest stood still. The luma inside each of the 8 levels now fills the slot, with less
  dither: 7/8 luma with +-4 below K2 256, 3/4 with +-8 below 384, 1/2 with +-16 below 544, 3/8 with +-16 below 608, 1/4 with +-16 below
  640; from 640 up the old +-32 dither. Never more than +-64 in all, or the levels split at both ends of the slider. The border travels
  through an area by brightness. Measured in 32-count steps of P12 (street, 720p): every step moves something at K2 0 to 860, where up to
  three in eight moved nothing before; solid black in mid-change below K2 640 is at most 4 % of the picture
  (before: 14 to 18 %); from 640 up 4 to 7 %, as before.
  The review's wider random dither was tried first: with the Thick outline every speckle grows a black border, and whole areas went solid
  black. Vertical Rain P12 300 -> 256, the middle of the old dead stretch, so it shows the same picture.
- **K4 Static Size** stays on Fine at the very bottom of the knob (`s_live4`: values 0..3 are label numbers only until the knob has moved).
- **Same speed in every format** (1080p30 unchanged): drift (`scroll_acc` Q15.3), wave crawl (`wobt` Q10.3) and boil (`bacc` Q13.3) step in
  eighths, 4 per 30-field step at 60 fields, 5 at 50, 10 at 24 / 25. 720p60 after 2 N fields = the 30-field stepping after N, d = 0.00.
  At most one new grain pattern per field.
- **Presets**: Init first.
- Regression at 1080p30, settled, old against new: power-up, Thermal Scan, Solar Split and Still Negative d = 0.00, Vertical Rain 0.05.
- Size 4,398 cells, 4 RAM (HD Analog). Latency 16 as before. Fmax HD Analog 83.5 MHz (seed 3, the TOML's), 97.2 (seed 1).
- Build (stock LZX flow on core 1.0.3, seed 3, 8 of 8): MHz HD Analog 83.51, SD Analog 95.43, HD HDMI 88.59, SD HDMI 81.42, HD Dual 87.45, SD Dual 87.13, HD Standalone 80.03, SD Standalone 81.79; HD HDMI HSYNC -1.54 ns.

## v0.10.3 resolution scaling (2026-10-17, dev repo)

Band, wobble, static-cell, patch and outline geometry now run in virtual 1080-line units stepped from the
timing ID (`f_vstep_x` / `f_vstep_y`, as in mondrian v1.0.2), so 720p and SD show the 1080p picture scaled
by screen height (SD = a 1440-unit 4:3 window; the band zoom stays centred on the measured W/2 or H/2).
- K1 band step per pixel = vstep * xs/2 (`s_hstep`); per field line = vstep * ys/256 (`s_lstep`, vblank serial multiply).
- K2 wobble step per pixel = wstep * xs (Q.1 `wob_ha`); per field line = wstep * ys (Q.8 `wob_va`, same multiplier).
- Medium/Coarse/Chunky static cells (2/4/8 units) and the 128-unit Patchwork tiles key on `vx_a` / `vy_a`.
- Outline width is a per-mode table (`f_outline`): 1080p Thin 2 px x 2 lines / Thick 6 x 6 (unchanged); 720p 1x1 / 4x4;
  1080i 2x1 / 6x3 field lines; 480i/576i 1x1 / 3x2; 480p/576p 1x1 / 3x3.
- Pixel scale kept: Fine static, the 1px band-fuzz/class-dither hash, the per-line/column serration, the line buffer.
- 1080p bit-identical to v0.10.2 (diff1080 = 0).
- Build (dev flow, router2 default): `./build_programs.sh ron cleave`, 6/6 seed 1. HD Analog 78.80, HD HDMI 86.96,
  HD Dual 86.15 MHz; SD 83.13 / 82.69 / 90.38 MHz; ~4030/7680 LC (52%), 4 EBR.

## Build seeds — community port (stock LZX SDK 0a65d53, router1, all 8 configs)

v0.10.2 (2026-10-15): **seed 3**, set as `[firmware] seed = 3` in cleave.toml. LZX's stock build uses one seed for all 8 configs.
- **Why:** v0.10.2 adds the labelled-default decode for K4 Static Size. With it, seed 1 stalls router1 on SD HDMI (overuse stuck at 4147 for 20 min). v0.10.1 had built on seed 1.
- **Sweep:** seed 2 built 7/8 (HD HDMI stalled); seed 3 built 8/8.
- **Own HD timing** on seed 3 (scratch core without LZX's Sync Out generator): 91.4 / 88.8 / 93.5 MHz (Analog / HDMI / Dual).
- The dev flow (router2) is unchanged.
