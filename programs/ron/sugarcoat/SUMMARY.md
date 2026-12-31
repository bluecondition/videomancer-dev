# SUGARCOAT

## v2.2.0, 2026-12-31 (approved changes of the program review)

- **The darkest candy keeps its pattern** (`cf35` / `cf36` / `ps37` in p_h, floors in `tables.py` `shade_floor`): every candy has a lowest Shade offset, 60 codes above
  black minus its own mean luma, in the free upper byte of colour word 1. K4 Shade adds the picture's light and dark as before but stops there. At power-up the plain
  black quarter of the faces clip is now dim chocolate bar; candies that never reached black are unchanged.
- **K2 Sprinkles buries the candy** (rod tables `C_RODL` / `C_RODW`, second layer `c_two`): rods grow from 24 x 6 to 44 x 12 positions with K2, and from K2 = 16 up a second layer
  half a cell further on both axes shares the hardware (the layers take turns pixel by pixel). Cover: 2.9 / 8.7 / 18 / 25 % at 25 / 50 / 75 / 100 % (was 3.5 % at most). K2 0 is
  unchanged; Birthday Cake is bolder (d 100).
- **Chroma map keeps people in shape** (`f_cls`, `C_TROM` now 512 words, 5 class bits): a coloured region takes its hue AND its level's step, so each hue has a dark, a
  middle and a light candy. 18 new candies (ids 96 to 113: twists, icings, gingham, macarons, sherbet, black cherry drops) fill the missing dark and light ones. Up to 32 candies.
- **Scale zooms about the middle of the screen** (p_geo: `gz`, `x0`; p_ctl: signed steps): in vertical blanking the two accumulators walk back from 0 in steps of one
  virtual pixel (960, SD 720, and 540 of them), counted by the free-running pixel counter. No multiply. The candy sits differently on the picture at every Scale.
- **Pastel and Gummy, both banks, re-dealt** (`tables.py` TS lines): neighbours are at least 57 codes of mean luma apart at every Variety (were 8 to 40), each set has one
  truly dark candy, no two white grounds side by side. Gummy Bias and Cut Paper use these sets and change with them.
- **No black strip along the top** (`C_TOPG` gone; `s_top4`, `s_top2`): the picture's first four lines feed their own newest row into the vertical clean-up instead of
  the bottom of the field before, and the first two get no relief. (Approved in Applique's review, which says that Sugarcoat gets the same cure.)
- **Picture edges** (p_out `ov1` .. `ovg`; `C_RING_RD` 81; the valid chain skips stage 16): the first and last pixel are their own neighbours in the output's [1 2 1]. And the
  syncs left 2 clocks before the picture (82 against 84), so every line began with two columns of a wrong candy from the blanking and lost its last two. Picture
  and syncs now both take the declared 84.
- **K1 at the bottom is Candy Shop** (p_ctl): the label-index decode is gone (the default is the first theme anyway); both ends of the knob are exempt from the hysteresis.
- One register stage more after the clean-up (the class compare left the theme map's address path) and one less after the tone filter: `C_NH` 38, latency unchanged.
- Preset Init first (the defaults).
- Against the published version with the zoom pinned at the old corner and Shade off, the unchanged sets are bit-identical inside the picture (rows 8 and down, columns 3 and up).
  With the new centre every pattern moves: power-up d 166, Chocolate Box 78, Bakery Case 152, Birthday Cake 100, Gummy Bias 211 (720p faces clip).
  The centre stays put from K3 0 to 1023 at 720p and 480i. Looked at in 1080p30, 720p60 and 480i. No motion of its own, so nothing for the same-speed change.
- Size 7,151 cells, 17 RAM (HD Analog; was 6,978). Fmax HD Analog 95.3 MHz (seed 14), 93.3 (seed 1). Latency check PASS, 84.
- Bar risk on HD HDMI: K2 above half and Birthday Cake put many small bright pieces on the picture; look there first.
- Build (stock LZX flow on core 1.0.3, seed 14, 8 of 8): MHz HD Analog 95.30, SD Analog 93.31, HD HDMI 93.98, SD HDMI 88.18, HD Dual 86.47, SD Dual 88.00, HD Standalone 87.16, SD Standalone 93.07; HD HDMI HSYNC -0.93 ns.

**STATUS: v2.1.0 built 2026-12-05 (router1, seed 1 on all six configs), not yet flashed as Sugarcoat.** Its picture
is Sugarcoat Diag3's, which Ron approved on hardware ("diag3 is better than I thought, maybe it was
just settings throwing it off before"), with his dialled-in look captured as the defaults. Design
notes: [DESIGN.md](DESIGN.md). Controls: [CONTROLS.md](CONTROLS.md).

**Kept:** v2.0.0 as `out/rev_b/ron/sugarcoat_v2.0.0.vmprog` (source in git at `b1abbc4`);
v1.2.2 (signed off 2026-10-07) as `out/rev_b/ron/sugarcoat_v1.2.2.vmprog` (git `1fc2fc5`, copy in
`.sugarcoat_work/v1.2.2/`). The diag folders `programs/ron/sugarcoat_diag`, `_diag2`, `_diag3` stay,
with their SUMMARY.md files and vmprogs.

## v2.1.0 (2026-12-05) — Diag3 merged

History, 2026-12-04 / 05: Ron asked for "cleaner / less noisy layers to apply textures to" after
seeing kikuchi. Diag (tone filter): smoother, but "lost some of its levels". Diag2 (256-bin
placement, Range switch default On): "only 2 levels"; the equal-population rule stacked thresholds
on a dark backdrop, Range crushed it to black, and 16-bit bins wrapped. Diag3 (capped population,
saturating bins, Range Off): fixed that. On 12-05 Ron was still unhappy ("only 2 or 3 candy layers
... none of them look like a good combination"); the analysis (`.sugarcoat_work/analysis_2026_12_05/`)
found the cap in the default **Map Chroma**: any region with even a slight tint gets one candy
per hue group, whatever its brightness (a synth picture is 95–100 % coloured: at most 4 candies
at Variety 5 and its light / dark gone). Diag3's placement fix only shows in Map Luma. Ron re-tried
Diag3 and approved it; his settings were captured with `./capture_preset.sh --defaults`.

What v2.1.0 is:

- `sugarcoat.vhd` = `sugarcoat_diag3.vhd` with the S10 Range switch removed (it was a pass-through
  when Off; the register stage stays, latency 84) and S10 Angle restored (`registers_in(6)(3)`,
  as v2.0.0). Header rewritten; the `DIAG` / `DIAG2` / `DIAG3` code markers stay.
- Defaults (captured on hardware): Scale 256, Shade 1023, Level 459, Map Luma, Variety 569
  (5 levels; 16 counts inside the zone, so it latches at load). Unchanged: Candy Shop,
  Sprinkles 0, Gloss 600, Lines On, Split Adaptive, Bank A, Angle Straight.
- Presets: Candy Shop = the captured defaults; Birthday Cake, Gummy Bias and Cut Paper switch to
  Map Luma (Bakery Case and Chocolate Box already were); S10 values are v2.0.0's (Gummy Bias = Bias).
- `tables.py` still stamps `sugarcoat.vhd` (the TABLES block is identical). `model.py`'s
  `mattes()` still models the v2.0.0 smoother, not the tone filter; for the tone filter use
  `.inkdiag_work/sugarcoat/model/sugarmodel.py` (and `.sugarcoat_work/analysis_2026_12_05/`).

Open (not asked for yet): the theme ladders are uneven and neighbouring layers often look alike
(Pastel at Variety 5: four layers within 75 brightness codes; Candy Shop: three 8-colour
assortments); a v3 idea is luma always choosing the layer with chroma tinting the pieces. See
the analysis folder.

### Build

`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=1500 ./build_programs.sh ron sugarcoat`

router1, **seed 1 on all 6 configs**, zero retries; 17 / 32 block RAMs; latency 84 clocks.
Figures are the builder's, which take the last (post-route) "Max frequency" line; all six
bitstreams unpack. vmprog: `out/rev_b/ron/sugarcoat.vmprog` (456,909 bytes, unsigned).

| Config | Seed | Fmax (MHz, routed) | Target | LC |
|---|---|---|---|---|
| HD Analog | 1 | 88.43 | 74.25 | 7,286 / 7,680 (95 %) |
| HD HDMI | 1 | 92.64 | 74.25 | 7,298 (95 %) |
| HD Dual | 1 | 96.47 | 74.25 | 7,334 (95 %) |
| SD Analog | 1 | 90.04 | 27 | 7,319 (95 %) |
| SD HDMI | 1 | 91.46 | 27 | 7,307 (95 %) |
| SD Dual | 1 | 95.75 | 27 | 7,317 (95 %) |

Diag3 built at 7,346–7,368 LC; dropping Range saved about 40.

## v2.0.0 (2026-11-14) — APPLIQUE's mattes, drawn candy

Ron's brief: take the techniques learned in APPLIQUE and use them to improve Sugarcoat; make
the candy / cookie textures more realistic and varied ("I want it to look like real candy and
cookies"; frosting and anything else for variety); include APPLIQUE's thin line / just matte
options.

What changed, in one paragraph: the per-pixel classifier and its Clean filter are replaced by
APPLIQUE's matte pipeline (clean flat regions, optional thin line where the candy changes), and
the 16 flat two-colour textures by a candy generator: 96 candies from 22 shapes, scattered per
cell by a hash (position, size, silhouette, colour, quarter turn), shaded as domes / sticks /
ramps with a specular highlight, embossed with a lit rim and a contact shadow, with crumb /
sugar / nonpareil grain and a sprinkle overlay; 16 themes (8 x Bank) of 8 luma + 8 hue candies.
`sugarcoat.vhd` is a fork of `applique.vhd` v0.1.1 (DESIGN.md section 1); `tables.py` holds
palette, candies and themes and stamps the ROMs; `model.py` is the integer model.

Controls: K1 Theme, K2 Sprinkles, K3 Scale (continuous), K4 Shade, K5 Level, K6 Gloss; S7
Lines, S8 Split, S9 Bank, S10 Angle, S11 Map; P12 Variety. Theme / Scale / Level / Gloss / Bank /
Map are where v1 had them.

### Build

`NEXTPNR_ROUTER="--router router1" MAKE_TIMEOUT=1500 ./build_programs.sh ron sugarcoat`

router1, **seed 1 on all 6 configs**, zero retries; 7052–7080 / 7680 LC (92%), 24 / 32 EBR;
latency 84 clocks:

| Config | Fmax (MHz, routed) | Target |
|---|---|---|
| HD Analog | 84.03 | 74.25 |
| HD HDMI | 85.59 | 74.25 |
| HD Dual | 86.63 | 74.25 |
| SD Analog | 83.25 | 27 |
| SD HDMI | 83.08 | 27 |
| SD Dual | 85.24 | 27 |

Standalone yosys (program + core): 3873 LUT4 + 1043 carry + 2615 FF, `emulate_transparency` 0.
The first synthesis had 1363 carry cells: every `x < constant` in the shape stage had become a
carry chain. Written as gates (`f_lt`) they cost 320 fewer cells. router2 was not tried
(APPLIQUE and VENEER INK both stall on it).

### Verification done

- **RTL against `model.py`**: a 16-class card (8 grey levels + 8 hue sectors; Fixed, Variety 8)
  and a sim copy whose theme ROM maps (bank, theme, class) straight to candy ids put 16 candies
  on screen per sim. Six GHDL renders at 960 x 540 cover all 96 candies: **every cell interior
  identical to the model** (mean difference 0.00), shading, relief, grain, Shade and Gloss
  included, once the model is shifted 2 pixels right and 1 line up (the same constant offset of
  the sheet APPLIQUE has). A seventh render with Sprinkles 68% and Angle Bias is identical too.
  Scripts: `.sugarcoat_work/{mkcard,mksim,compare}.py`, `sim.sh`.
- **Pictures**: 27 GHDL renders at 960 x 540 on the Sugarcoat Previews page (runner and page
  generator in `.sugarcoat_work/previews/`).
- Not simulated: interlaced timings, 720p, SD (the steps for those are APPLIQUE's table).

### First hardware checks

1. Default look on HD HDMI (Candy Shop, Chroma, 5 levels, lines on). Hue candies should land as
   on the previews: violet gumdrops, pink bubblegum, red hearts, yellow butterscotch, lime
   slices, green starlights, aqua rock candy, blue rings.
2. **Thick bright bars** on HD HDMI. The output has APPLIQUE's [1 2 1] conditioning, but the
   candy has small saturated features (sprinkles, nonpareils, grain) that switch chroma every
   2–3 pixels. If bars show (try Frosting with Sprinkles up, or Scale low), widen the chroma
   filter first (CLAUDE.md, wrinkle).
3. Region-edge boil on live video (inherited: temporal vote off, 1-code hysteresis). A region
   that flips level swaps its whole candy, so it shows more than in VENEER.
4. K3 Scale sweep: smooth glide, no shimmer at rest. At 0% the grain is under a pixel.
5. K5 Level: centre = exactly the same picture as before; both ends keep a picture.
6. K1 and P12 at full scale select the last theme / 8 levels (the zone-latch fix).
7. K6 Gloss 0%: flat colours, no highlights. Lit rims on the upper left of every piece.
8. 720p / SD source: candy the same size relative to the screen (DESIGN.md section 4 lists what
   differs).

### Open choices (made without asking; easy to change)

- **Replaced in place** rather than as a second program; v1.2.2 stays flashable from its own
  vmprog file. Both carry program_id `com.czartroniks.sugarcoat`.
- **Chroma map uses any saturation** (the matte path's lowest class, about 8%), like v1 at Ron's
  captured Strength. A brown bear therefore becomes "red candy". Vivid colours only would keep
  more of the picture's light and dark; it is one compare in `f_cls`.
- **Whites are about 81%** on screen (APPLIQUE's luma-toward-black conditioning, kept).
- No Drift (v1's rule: nothing moves on its own). No Contrast knob (Adaptive split replaces it).
- Presets are hand-written placeholders.
- The community repo copy (`~/videomancer-community`) is still v1.2.2.

### Changing candies

Edit `tables.py` (a candy is one `K(...)` line; themes are at the end), look at it with
`python3 model.py --sheet out.png`, then `python3 model.py --stats && python3 tables.py` and
rebuild. ROM-only changes do not move timing (the two builds of 2026-11-14 differed only in a
ground colour and routed to identical figures).

---

## v1 history (v1.2.2 and earlier)

**STATUS: v1.2.0 FINAL except presets (Ron signed off 2026-10-07: "Sugarcoat
can be finalized for now").  Presets are placeholders — capture on hardware
with `./capture_preset.sh` when looks are dialled in, then rebuild (HD HDMI
needs SEED 2).**

**v1.2.2 (2026-10-17) — resolution scaling.** Every screen-space
coordinate (centred projections: stripes, bands, grooves, scallops; the K3
cell engine: chips, beans, dots, checks, waffle; the garnish cells) runs in
**virtual 1080-line units** stepped from the timing ID (`registers_in(8)`):
x 1.0/1.5/2.0 per pixel at 1080p/720p/SD (SD = a 1440-wide 4:3 window), y
1080/active lines per field line (interlace included); the centre is measured
in virtual units. Stripes and cells keep their size relative to the screen
height and stay square at SD (they were 2x wide and, on field lines, ~4x
tall). 1080p is bit-identical. Thin features: the chocolate grooves widen to
2 units at the 8 px scale on 720p/SD, and the garnish (jimmie / glint) rows
widen to 5 units where a field line spans more than 2 (SD), so they still
land on a line. The gloss / outline gradient and the K2 Clean run length are
pixel-scale filters and stay in pixels. The field_n interlace detector (dead
on hardware, which ties field_n high) is gone. It also caused a start-up
transient: on the first field_n='1' it flagged interlace once, so for about
two frames after load the height read 2x and the pattern centre sat 540
lines low (the 3-warmup sim captured that frame). v1.2.2 has no transient;
its 1080p output equals the old code's steady state bit for bit (0 pixels).
K3's labels are the 1080p sizes. Build (router2): **all 6 configs seed 1** this time (HD HDMI closed at
seed 1) — HD Analog 82.1 / HD HDMI 77.6 / HD Dual 77.5 MHz; SD 80.6 / 84.0 /
79.9 MHz; 4508–4531 LC (59%), 7 EBR.

---

**v1.2.0 (2026-10-07) — logical THEME maps replace the arithmetic K1
permutations (Ron: v1.1 "feels like a regression in other ways"; wanted the
64 maps separated by density / colour / style so dark dense textures land in
dark areas, mid in grey, bright in white, and hues map to hue-matched
candies).**

Build: 6/6 — HD Analog 79.54 (seed 1) / **HD HDMI 76.52 (SEED 2)** / HD Dual
77.14 (seed 1); SD 78-85; ~4495 LC (58%), 7 EBR.  C_LATENCY = 32.

Design:
- **16 classes**: 0-7 = luma band (Luma map, AND neutral pixels in the Chroma
  map, so grey reads identically in both modes); 8-15 = hue octant (green,
  teal, cyan, blue, red, amber, pink, violet).  P12 Strength: Luma mode masks
  the band to 2/4/8 varieties; Chroma mode sweeps the saturation floor.
- **Theme ROM** (`C_TMAP`, 16 x 16 x 4 bits, LUT ROM): per theme a luma ramp
  of 8 textures SORTED by the texture's mean brightness (verified in the
  generator) and a hue map chosen by colour.  Bank A themes (K1 top 3 bits):
  Classic, Bakery, Liquorice, Sweet Shop, Cocoa, Stripes, Pastel, Bits.  Bank
  B (S9): Classic B, Bakery B, Dark, Bright, Mono, Multi, Bakery Dark,
  Stripes B.  K1 bit 6 = pair SWAP (adjacent luma bands / adjacent hues),
  bit 5 = TONE (luma ramp one step brighter; hues untouched) — both keep the
  ordering.  8 x 2 x 2 x 2 banks = 64 maps, every one logical.
- MAP is 3 stages: class adjust (26) -> ROM read (27) -> register (28);
  PH1 29, PH2 30, CO 31, out 32.  Gloss/outline/shade taps moved +2.
- Texture brightness used for sorting: choc 170, twist 200, nonpareils 250,
  cream 300, allsorts 400, cookie 480, taffy 510, gingerbread 550, waffle 560,
  cane 680, Battenberg 750, beans 750, white choc 780, mint 845, icing 900,
  frosting 950.

Everything else as v1.1.0 (K2 Clean, K4 Contrast, K5 Level, S7 Outline, S8
Shade, S10 Sprinkles, S11 Map, big chips, blanking gate, line-RAM fixes).
K1 is labelled "Theme" (0-63).  Presets still placeholders.

---

**v1.1.0 (2026-10-06) — rework from Ron's first hardware look at v1.0.0
("looking very good"; wanted more texture combinations, no Palette/Warp,
Density + Melt invisible, a contrast knob or cleaner textures, 2-3 more
candies, bigger chips).**  Not yet flashed.

Build: all 6 configs **seed 1, zero retries** — HD Analog 86.16 / HD HDMI
80.66 / HD Dual 76.15 MHz (builder figures; netlists not kept, so not
independently re-routed this round — the v1.0.0 builder figures matched the
independent re-route exactly), SD 75-82 MHz; **~4265 LC (56%)**, 7 EBR.
C_LATENCY = 30.

Design:
- **16-texture bank**: 0 dark chocolate, 1 cookies & cream, 2 choc-chip
  cookie (chips now ~14x11 px of a 16 px cell, density 28%), 3 candy cane
  (red/white diagonal), 4 mint (green/white other diagonal), 5 piped icing,
  6 rainbow taffy (now HORIZONTAL fixed-rainbow stripes so it never reads as
  cane), 7 frosting + confetti, 8 Battenberg (pink/yellow checks), 9 liquorice
  allsorts (black/pink/black/yellow bands), 10 waffle cone (tan + brown grid),
  11 jelly beans (4-colour capsules on white), 12 gingerbread (brown + white
  icing scallops), 13 liquorice twist (black/grey diagonal), 14 nonpareils
  (4-colour dots on dark chocolate), 15 white chocolate (cream bar + grooves).
- **K1 Texture** = 64 class->texture maps: texture = (class*a + r) mod 16 with
  a in {1,3,5,7} (K1 bits 9:8) and r = K1 bits 7:4.  K1 = 0 is the identity
  (the designed assignment).  Each map shows 8 of the 16; **S9 Bank** (A/B)
  xors 8 = the complementary 8.
- **K2 Clean** = run-length speck filter on the class stream: a class is
  accepted after N = 1..16 consecutive pixels (K2 bits 9:6), or immediately
  when it matches the clean class on the line above (class line RAM 2048x4,
  2 EBR); otherwise the last accepted class holds.  The accepted stream is
  read back through a variable tap (17 - N) so the total class delay is fixed
  at 24 and genuine edges do not shift.  0% = raw.
- **K4 Contrast** (steps 0.375 .. 3, 50% = unity) and **K5 Level** (bipolar
  luma offset, centre deadband = exact unity) form a proc-amp on the
  classifier input (G1 two shifted terms -> G2 add -> G3 recentre+clamp).
- **Removed**: K4 Palette (56-entry ROMs -> one fixed 8-stop rainbow), K5
  Warp (W1/W2 stages), K2 Density (stripe pitch fixed at bit 4 of the
  pre-scaled projection), S10 Melt.  **S10 is now Sprinkles** (Off/On).
- Pattern stage is sampled ~26 px ahead of the class stream (a constant,
  invisible texture offset) instead of delaying 4 projections by 16 taps;
  dx / xrun therefore keep counting through blanking and the cell engine
  uses the line count latched at avid rise (s_lrun), so the overrun never
  sees the next line's values.
- Kept from v1.0.0: blanking gate, line-RAM write-behind, vsync-serration
  guard, S7 Outline, S8 Shade, K3 Scale labels + index-trap decode.
- Presets (placeholders, re-capture on HW): Candy Shop, Sweet Shelf (Bank B),
  Big Bites, Bakeshop, Cel Candy.

HW check list: 16 textures all legible at 1080p, chips big enough, Clean
sweep removes speckle without eating thin features, Contrast/Level centre =
unchanged, K1 sweep gives distinct looks, Bank flip, no blanking cast.

---

**v1.0.0 (2026-10-06) — finalization pass on the v3.4 candy-map design.**
Not yet flashed; HW check pending (see below).

Build 2026-10-06: all 6 configs **seed 1, zero retries**; routed Fmax
(independently re-routed, last post-route line) HD Analog 78.19 / HD HDMI
82.05 / HD Dual 82.53 MHz; SD 77-87 MHz; **3748 LC (49%)**, 5 EBR.  Packed to
`out/rev_b/ron/sugarcoat.vmprog`.

Contract fixes:
- **Blanking gate** added: a final registered stage drives Y 64 / U,V 512
  outside latency-aligned avid (`p_out`, `s_avid_sr(C_LATENCY-2)`).  The old
  build ran candy texture through blanking (mix was pinned at 100%).
- **Gloss line RAM** no longer reads and writes the same address in one cycle
  (undefined on iCE40 EBR): the write is registered one clock behind the read.
- **Interlace detect** ignores repeat vsync edges (analog serration): field
  parity / `s_ilace` only update on a vsync that followed real active lines.

Optimisation:
- The SUGAR RUSH dry/wet mixer (3 multipliers, 13-deep dry delay line, 3
  pipeline stages) was dead weight at a fixed 100% and still bled 1/64 of the
  source into every candy colour.  Removed.  **C_LATENCY 16 -> 14** (all
  modes).  The source-luma delay line is kept to depth 9 (Melt tap 8, Shade
  tap 9).

Controls:
- **S7 Outline** (Off/On): dark cocoa contour wherever |gx|+|gy| of the source
  luma exceeds 96, reusing the gloss gradient; drawn over everything, no gloss
  or shade on the line.  Flag computed at L2, delayed in `ol_sr` (read 7).
- **S8 Shade** (Flat/Shaded): source luma shades the candy colour,
  `(y-512)>>1` added into the gloss term at PH2, so the picture reads through
  the texture.
- **K4 Palette** now also colours frosting confetti and the jimmies (stops
  1/3/4/6 of the active ramp) through the same single PH1 palette read,
  index-muxed on the class; **S9 Bakery** therefore recolours the sprinkles to
  cocoa/caramel tones as well as the taffy.
- **K3 Scale** is a labelled param (8/16/32/64 px) with the labelled-default
  index-trap decode (`s_k3 < 4` = label index).
- Presets renamed for the candy-map look (Candy Shop, Fine Print, Big Bites,
  Bakeshop, Melted, Cel Candy) — **placeholder values**, to be re-captured
  from hardware with `./capture_preset.sh`.

HW check list: cookie reads amber (not blue); all 8 hue octants land on the
right candy (hue-sweep source); P12 sweep in both Map modes; gloss visible;
Outline / Shade flips; no green/magenta blanking corruption.

---

**v3 (current): a pure 1:1 colour -> candy-texture map.**  Each pixel is
classified by its chroma (hue octant vs. saturation threshold) or, when
neutral, by its luma; the class picks one of 8 flat screen-space candy
materials.  No generated geometry, nothing animates on its own — the video
alone decides where each candy appears and how it moves.

| class | candy |
|---|---|
| neutral dark | dark chocolate bar (quilted grooves) |
| neutral dim | cookies & cream (cream dot grid on black) |
| neutral light | piped icing (pink scallop piping) |
| neutral bright | frosting + rainbow confetti |
| red | candy cane stripes |
| yellow/orange | chocolate-chip cookie |
| green | mint stripes (opposite diagonal) |
| blue/cyan/magenta | rainbow taffy (palette-ramp stripes, K4) |

Controls: K1 **Texture** (rotates the class -> candy map), K2 **Density**
(stripe pitch), K3 **Scale** (one global texture size, 4 steps: 8/16/32/64 px
cells with matching stripe/groove pitches), K4 **Palette** (taffy ramp), K5
**Warp** (static bend), K6 **Gloss**; S9 Bakery, S10 Melt (luma stripe-shear),
S11 **Map** (Chroma / Luma); P12 **Strength** — how hard the active map is
read (chroma: saturation floor; luma: 2/4/8 varieties).  Sugar Rush is fixed
at 100% (always fully candied).  Gloss emboss + garnish ride on top; jimmies
land only on icing/frosting, and sprinkles stay a fixed size by design.

All 6 configs close at **seed 1 with zero retries** (HD 79.4 / 87.7 / 89.0
MHz, 57% LC) — the CORDIC/polar engine and both shared multipliers of the
earlier motif/texture designs were deleted outright.

**Timing note for future edits:** a per-frame size/scale control must not
widen the pixel-path muxes.  Apply scale ONCE as a pre-shift at the projection
shift-register input (p_geo), keep every downstream slice/shift at its
original narrow width, and register the cell-size mux ahead of the cookie hash
— doing either inline in the MP stage costs 5-8 MHz on HD.

---

## v1/v2 history (superseded)

Video re-rendered as **candy** (a material, not just "candy colored"): the
image is posterized into flat palette bands, then dressed with candy motifs,
gloss and garnish. `SUGAR RUSH` (P12) dips the raw image into the confection.

Structural re-render (per feedback: no field-overlay/mask genre) — the picture
is rebuilt from candy primitives, every control restructures it.

## Status — building incrementally (visual-feedback per stage)

- **Stage 1 ✓** Conditioning + palette map. Posterize luma into N bands
  (K3, 2..16) → map onto a 7-palette candy ramp (K4). SUGAR RUSH crossfades
  raw → confection (inline 3-clock dry/wet lerp). Sim-verified candy colour.
- **Stage 2 ✓** Peppermint pinwheel + the **angle engine**. Pipelined CORDIC
  vectoring (lifted from hypnos, 4 stages/8 iters) turns each pixel's (dx,dy)
  about the measured screen centre into polar (radius, angle).
- **Stage 3 ✓** Domain warp — cross-axis drifting sine displaces (dx,dy) before
  the CORDIC, so the whole motif field swirls/melts like taffy. WARP=K5,
  FREEZE=S11. Sim-verified: WARP=0 clean, WARP up = swirling melt, no lattice.
- **Stage 4 ✓** Gloss — one line RAM gives the previous line's luma; a 2D
  luma-gradient emboss (heightfield normal, light upper-left) adds a specular
  sheen / rim shadow at compose. GLOSS=K6. Sim-verified wet sheen on shoulders.
- **Stage 5a ✓** Motif selector (K1) + polar motifs sharing two multipliers
  (one angle, one radius): Pinwheel, Lollipop Spiral, Jawbreaker Rings.
- **Stage 5b ✓** Candy-cane **stripes** (4th motif, cartesian projection of the
  warped coords reusing the angle multiplier), **BAKERY** (S9, Bakery palette +
  cocoa lights), **OUTLINE** (S7, dark contour on strong band edges), **MELT**
  (S10, luma shears the motif phase), **FLOW** (S8, gradient-octant bend on the
  radial motifs). All sim-verified.
- **Stage 6 ✓** Garnish — scattered jimmie capsules + fine sugar-dust twinkle,
  density riding the SUGAR RUSH ramp (hash-placed, dot-shaped in 8px cells).
- **Stage 7** SUGAR RUSH staged weighting (warp fades in early-mid, gloss mid,
  sprinkles top half; mix floored so P12=0 is a flat poster), 5 presets, and
  the HX4K **timing-close campaign** (see below).

## Timing close (HX4K, no DSP)

First full build: 99% LC, HD Analog **50 MHz** vs the 74.25 required (SD passes
at 27). Closing HD needed removing ~15% of logic AND fixing several ~18-20ns
combinational cones, found by profiling the nextpnr critical path each time
(`--timing-allow-fail -l log`, read "Critical path report"). The sequence:
warp & gloss gain mult->shift; CORDIC 4->3 stages + 20b->17b datapath (angle
kept, radius coarse); split the SUGAR RUSH warp-weight ladder across vblank
cycles (a vblank cone was capping Fmax!); shrink the compose phase-add to 15b
+ move the garnish hash out of the compose cone; **PH pipeline stage** so the
palette-ROM read isn't in series with the phase adder (the big one, +6 MHz);
warp sine-ROM -> folded triangle (removes the ROM from the warp path).
Result so far: HD ~**70 MHz**, LC **84%**. (Sweeping seeds / final trims to
clear 74.25.)  Lesson: when Fmax is flat across big area changes, it's a fixed
LOGIC cone -- PROFILE, don't guess; and vblank/per-frame logic is timed at the
pixel clock too.

### CLOSED (2026-07-27) — all 6 configs pass, genuinely routed
Three targeted fixes cleared HD (C_LATENCY now 16, ~81% LC):
1. **band->pidx LUT** — the per-pixel `band*pscale` E3 multiply was the critical
   carry chain; replaced with a 16-entry lookup filled by accumulation during
   vblank (pixel path = a mux).  +~10 MHz all configs.
2. **Compose retime (+1 stage)** — the output-feeding CO stage stacked tone-mux
   + garnish-mux + gloss-add + clamp.  Split into PH1 (phase add + ring ROM) ->
   PH2 (tone select + garnish) -> CO (2:1 ring mux + gloss add + clamp).  Fixed
   HD Dual.  (First try merged phase-add and tone-mux into one cycle and
   regressed HDMI 80->70 -- keep them in separate cycles.)
3. **Gloss L3 split** — the gloss sheen (barrel-shift + spec-add + clamp) was the
   HDMI limiter; split shift (L3) from add+clamp (L4), absorbed by reading the
   gloss delay SR one tap earlier (no net latency change).  HDMI ~74->80.

Genuine **routed-worst** Fmax (verify the WORST nextpnr freq line, not the
builder's pre-route estimate): HD Analog **76.99** (all seeds pass), HD HDMI
**80.21**, HD Dual **75.15** (tightest, ~1-in-8 seeds); SD all >=69 (need 27).
Image sim-verified intact after the pipeline changes.  Not yet HW-tested.

### Deferred to v0.2
Rock-candy (Voronoi facets), chocolate mould / wafer (rectilinear), caramel
marble; true MOTIF crossfade between neighbours (currently a discrete 4-zone
K1 select); FLOW's full smoothed content-orientation (v0.1 uses a coarse
per-pixel gradient octant, radial motifs only).

## Architecture (current, C_LATENCY = 15, 1 EBR = line RAM)

Streaming, no per-frame random access.
- Raster measurement (interlace-aware) → screen centre cx=W/2, cy=H/2.
- Coordinate accumulators: dx per pixel, dy per active line (interlace-safe).
- Colour path: E1 in → E2 posterize band → E3 palette stop → E4 palette YUV
  (→ delayed to compose).
- Geometry path: W1/W2 warp → R1 |.|,signs → R2 max/min → CORDIC ×4 → RU polar.
- Gloss path: line RAM → gx/gy → lit → g_add (→ delayed to compose).
- MP: two shared multiplies (angle·amul, radius·rmul) per the selected motif.
- CO compose: motif tone (family A white/colour+pinstripe, family B multi-hue
  rings) + gloss sheen.
- SUGAR RUSH inline lerp (M1..M3), then sync-aligned output.
- ~10 multiplies (band, pidx, warp×2, motif×2, gloss, mix×3). Watch at timing.

## Control surface (6 knobs / 5 switches / 1 slider)

- P12 **Sugar Rush** — raw → fully candied (signature performance gesture)
- K1 Motif · K2 Size · K3 Bands · K4 Palette/Hue · K5 Warp · K6 Gloss
- S7 Outline · S8 Flow · S9 Bakery · S10 Melt · S11 Freeze
- Sprinkle density rides the Sugar Rush ramp; Speed is a fixed rate + Freeze.

## Notes

- Palettes authored standard BT.601 (genpal.py). Sim renders standard U/V so
  hues are trustworthy in sim; confirm a possible global U/V swap on hardware.
- The image-tester sim feeds a **decimated 480×270** stream to the VHDL, so the
  screen centre MUST come from measured s_W/s_H — never hardcode pixel coords.
