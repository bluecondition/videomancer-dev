# Heirloom photo set 2: analysis and program plan (2026-12-03)

Eight new captures from the old modular video synth, all from 2022, added to programs/ron/heirloom/photos/ on 2026-12-03. Each was viewed whole and in native-resolution crops, then measured in numpy (k-means palettes, edge positions, periods, mirror axes, slopes, level sequences). This is the breakdown and the program design for each. Nothing has been built yet.

Annotated photos (numbers match the element tables): `.heirloom_work/p4/page/img/<name>.jpg`. Measurement scripts and crop sheets: `.heirloom_work/p4/`. Generator: `.heirloom_work/p4/gen.py` (edit `content.py`, rerun, never edit this file by hand).

| # | Photo | Size | Program | What it shows |
|---|-------|------|---------|---------------|
| 1 | WIN_20220225_23_32_13 | 1600 x 1200 | **coronet** | A hot-pink three-point crown on orange, a grey four-point star across it, a yellow diamond at the centre and rainbow fishbone bars running down the star's lower arm. |
| 2 | WIN_20220311_00_56_10 | 1600 x 1200 | **cabana** | Cyan and orange awning stripes in three tiers (a comb of teeth, a fanning drape, a second drape) over a soft pastel blur, with a grey pillar at the left. |
| 3 | WIN_20220409_02_13_40 | 1600 x 1200 | **citadel** | A glitching hot-pink and orange pyramid of nested diamond rings built from brick-like blocks, a wall of vertical bars at the left, scan bars at the right and clouds of zigzag stripes. |
| 4 | WIN_20220410_15_16_18 | 1600 x 1200 | **keyhole** | A rainbow arch of hard colour bands around a flat salmon core, with a monochrome camera window at the top of the arch that drips zebra teeth, and a white dome rising at the lower left. |
| 5 | WIN_20220428_23_47_04 | 1600 x 1200 | **steeple** | A magenta spire inside nested roof-shaped bands, every other band cut into horizontal bars, on a cyan and green gradient. |
| 6 | WIN_20220510_23_20_26 | 1920 x 1080 | **motley** | A harlequin funnel: V-shaped channels crossing horizontal rows, green rows and magenta rows swapping colours in every channel, each cell shaded by a vertical gradient. |
| 7 | WIN_20221124_23_13_07 | 1920 x 1080 | **bobbin** | Soft black lathe-turned bulbs, pointed eye shapes and ladders of dashes in maroon, blue, yellow and magenta on cream, tiled twice across and mirrored top to bottom. |
| 8 | WIN_20221124_23_23_55 | 1920 x 1080 | **chicane** | White, grey, black, cyan, magenta and yellow bands: wide diagonals crossed by thin-banded ribbons that run in a stepped track, concentric rings at the lower left and a yellow disc with a lens at the lower right. |

All eight names pass `.heirloom_work/vid/namecheck.sh`.

## Rules for this set

- **No static foreground.** Every foreground element gets three handles: a size or shape, a position or phase, and a colour. Each handle is reachable two ways: from one of the 12 controls where it earns one, and from an internal modulator regardless. A background stays plain only where the photo has one (the orange ground in Coronet, the black in Citadel).
- **Internal modulator bank on K5 Motion.** Each element parameter has its own triangle LFO at a detuned rate (periods 6 to 40 s, ratios such as 8 : 11 : 13 : 17 so the picture never repeats exactly). The LFO adds to the parameter around its photo value and is bounded, so the photo is the mean pose and the picture keeps returning to it. K5 scales every depth: 0 % is hands only, the default about 35 % is a gentle breathing, 100 % sweeps each parameter over about half its knob range. No knob sets an animation speed.
- **Every motion is also a performance control.** Ron's preview notes asked five times for a Speed-type knob to become a direct control (nesting, staircase, starline, brazier, tilework). So the headline scrolls and sweeps here are positions on P12 or a knob, and the modulators only add to them.
- **Fixed slots.** K5 Motion, K6 Camera (default 100 %, square law, scales the Osc too), S10 Palette (a second colour family), S11 Source Video / Osc (default Video, Osc fed at 2 to 4 times the camera level), P12 the headline with a designed 0 % and 100 %. K1 to K4 and S7 to S9 belong to the photo's elements.
- **Ranges and curves.** Element knobs run 0.25x to 4x on an exponential curve with the photo at 50 %, or bipolar through zero where direction matters. No stepped zones, no flip at 50 %, no jump anywhere in the travel (cupola, aureole, brushfire notes). A size knob scales the element on its own axis; it does not slide a squashed copy (temple note). Elements that close should meet in the middle and leave the screen at the far end (tunnel note).
- **Camera bends, never shows.** The camera only moves and reshapes the drawing: edges, phases, widths and sizes follow the subject, so the picture is an abstraction of the camera and the camera picture itself is never visible. No camera value reaches a colour, a shade, a blend or a dither. The first builds (v0.1) broke this: the plan put the camera inside the hero element (crown grain, pyramid bricks, steeple band, keyhole window, bobbin eye). Seven programs were reworked to the rule on 2026-12-05 (v0.2). The element notes further down are the original plan, so where one says the camera shows inside something, the Built box is what ships.
- **Replica first.** The method is REBUILD.md steps 1 to 9 at the VIDEO.md standard: measure, float prototype against the photo, control sheet, integer model, RTL, GHDL render in hardware hues, build. The default frame with a black input must read as the photo. Versions start at v0.1.0.

## Lessons carried over from the earlier phases

- The default camera level must bend the drawing, not shred it: 8-pixel luma box plus a vertical IIR, square-law K6.
- Every switch must be an obvious look-flip at the default state of every other control.
- No single-row hard lines; every horizontal edge is at least 2 virtual rows tall or soft. Band tears move whole bands, counted in virtual lines.
- No knob washes the picture out at its maximum, and P12 at 100 % is a designed climax.
- Generated avid, one latency in every mode, blanking gate, chroma [1 2 2 2 2 2 2 2 1]/16 and luma [1 2 1] conditioning with the per-line resync, virtual 1080-line coordinates, hardware colour convention (U = Cr).
- Budget the engine at about 2,500 LC-equivalent on the lozenge shell (measured, Tenbit 2026-11-26); paper estimates ran 2x low. Run a full-design pack before writing the whole RTL.
- Router1 first for engine programs, dupin check for self-adds, record seeds, and screen HD HDMI seeds for pin skew: seven phase-3 builds showed thin full-width colour lines on hardware (lentil, placard, wildfire, tapers, harlequin, seaweed, yolk).
- Whites come out near 777 after the HD HDMI conditioning. Five of these photos are high-key (Cabana, Keyhole, Bobbin, Chicane, part of Steeple), so they will read a little darker than the captures.

## Decisions (Ron, 2026-12-04)

1. **4:3 photos on a 16:9 screen.** Decided: true shapes, and the patch continues to the sides. The photo's frame is the centre 1440 x 1080 of the 1080-line canvas (canvas x = 240 + 0.9 x photo x, canvas y = 0.9 x photo y), so SD 4:3 shows exactly the photo and HD shows a wider view.
2. **K5 as Motion in all eight.** Decided: K5 is Motion (the depth of the internal modulator bank) in every program.
3. **Zoned knobs.** Decided: not used. Ron is not sure he likes the feel of the lantern / ocelot stretch builds, so every knob here has one continuous job.
4. **Build order.** Decided: lowest risk first. Steeple and Motley are the pilots, then Chicane and Coronet, then Keyhole and Bobbin, then Cabana and Citadel.

## 1. coronet (WIN_20220225_23_32_13, 1600 x 1200)

A hot-pink three-point crown on orange, a grey four-point star across it, a yellow diamond at the centre and rainbow fishbone bars running down the star's lower arm.

**Built: v0.2.0, 2026-12-05 (camera rework), not flashed.** All six configs built and timing-closed, 89 % of the logic and 22 of 32 block RAMs. The simulated frames match the integer model exactly; the crown, skirt, star and diamond sit within a few pixels of the photo. Flash from out/rev_b/ron/heirloom/coronet.vmprog. Details: [coronet/SUMMARY.md](coronet/SUMMARY.md).

**Reading.** Everything is built on one centre fold at (790, 595), 49 % across and 50 % down. The pink silhouette is a folded parabola compared against the height above the axis: a flat-topped centre dome, a notch, then a shark fin on each side with a vertical inner edge and a curved outer edge. Below the axis the same shape runs at a higher gain and becomes a wide bell with two teardrop notches. A grey star with concave sides lies across the axis, a yellow diamond sits at the centre, and saturated green / magenta / blue bars form nested V's under the diamond. The pink is not flat: it is a two-tone grain, and below 77 % of the height the grain turns into fine vertical lines.

**How the patch made it.** Horizontal and vertical ramps folded about the centre (|x|, |y|). Crown: a parabola of |x| through a wrapping fold, keyed against |y|. Star: the sum of square-root-shaped |x| and |y| ramps through a soft key. Diamond: |x| + |y| through a key. Fishbone: a hue oscillator at about 20 cycles per field, visible only inside the star's vertical arms and bent by |x|. Grain: noise through a comparator.

**Measured** (native photo pixels):

- Palette: orange ground (253,128,6), pinks (230,40,92) / (234,25,121) / (198,34,82), red-orange grain (222,68,63), star grey (89,95,90), diamond yellow (197,184,5), top bar (196,190,2).
- Crown profile, height above the axis against |dx| from the centre: dome clipped flat at 528 lines out to |dx| = 210; inner parabola h = 683 - 0.0032 dx^2; notch bottom about 180 at |dx| = 405; fin peak 463 at |dx| = 450, falling as 470 - 0.0055 (|dx| - 440)^2 to the axis at |dx| = 735.
- Skirt: boundary runs from the cusp (|dx| 725, axis) in to |dx| 525 at 65 lines below, then out to the picture edge (|dx| 762) at 385 lines below; teardrop notches at |dx| = 390, 105 to 215 lines below the axis.
- Star: tips at |dx| = 745 on the axis and about 480 lines above it; half-height 10 / 30 / 70 / 115 / 212 lines at |dx| = 590 / 490 / 390 / 290 / 190. Fits sqrt|dx| + 0.94 sqrt|dy| = 27.3 (an astroid, exponent near 0.5).
- Diamond: centre (790, 598), half-width about 233 px, half-height about 160 lines, soft rim and glow.
- Fishbone: bar pitch 60 lines (5 % of the height); bars from under the diamond down to y = 1062; a faint column of the same bars in the upper arm.
- Grain: blobby two-tone above y = 920; below it vertical lines with a 9.5 px period (168 cycles per width). Top bar 22 lines tall.

**Elements** (nothing static: each has a size, a position and a colour handle)

| # | Element | In the photo | How it moves and changes | Controls |
|---|---------|--------------|--------------------------|----------|
| 1 | Ground | Flat orange with sparse yellow flecks. | Stays the background. Fleck density and hue breathe slowly with Motion. | S10, K5 |
| 2 | Top bar | Yellow-green bar 22 lines tall with a glitch block. | Becomes a roll bar: it travels down the frame with Motion and is hidden at K5 = 0. | K5 |
| 3 | Crown | Folded-parabola silhouette: dome plus two fins. | Fold gain sets the number of points (1, 3, 5, 7), sliding in continuously from the sides. Height and spread breathe; the outline bends with the camera. | P12, S7, K6 |
| 4 | Skirt | The same profile below the axis at a higher gain, with teardrop notches. | Its own gain: no skirt, the photo's bell, or long fingers. Sways against the crown. | K4 |
| 5 | Grain | Two-tone pink grain; vertical-line comb below 77 %. | The grain threshold is the camera, so the picture shows inside the pink. The seam between grain and comb rides Motion. | K6, S8 |
| 6 | Star | Grey concave four-point star, soft edges. | Reach and pinch on one knob, from a small diamond to cross-hair arms. Can turn into a window on the source. | K1, S9 |
| 7 | Diamond | Yellow diamond with an orange rim and glow. | Size from nothing to the star's whole body; pulses with Motion; hue rolls yellow to green. | K2 |
| 8 | Fishbone | Rainbow V bars under the diamond, 60-line pitch. | Floods from nothing to the whole star interior; the bars travel outward along the arms and the hue rolls. | K3 |

**Controls**

| Control | Name | What it does |
|---------|------|--------------|
| K1 | Star | Reach and pinch of the grey star. 0 %: a small soft diamond. 50 %: the photo's astroid, tips at the crown's cusps. 100 %: thin arms that leave the screen. |
| K2 | Diamond | Size of the yellow diamond with its glow. 0 %: gone. 50 %: the photo. 100 %: it fills the star's body. |
| K3 | Fishbone | How far the rainbow bars flood the star. 0 %: none. 50 %: the lower arm and wing spots. 100 %: the whole star interior, bars tightening toward the tips. |
| K4 | Skirt | The lower half's gain against the crown. 0 %: no skirt, the crown sits on a flat base. 50 %: the photo's bell. 100 %: the notches open into long fingers. |
| K5 | Motion | Depth of the internal modulators: crown height and spread, star pinch, diamond pulse, fishbone travel, roll bar, ground hue. |
| K6 | Camera | The camera bends the whole drawing sideways about its centre and pushes the crown and skirt edges. As built (v0.2) it no longer sets the grain. |
| S7 | Points: Fin / Petal | Sawtooth fold (the photo's shark fins) or triangle fold (symmetric petals, a tulip). |
| S8 | Grain: Split / Comb | Grain above and comb below the seam (photo), or the vertical-line comb everywhere. |
| S9 | Star: Solid / Window | Grey star (photo), or the star becomes a monochrome window onto the source. |
| S10 | Palette: Photo / Night | Orange and pink, or a deep-blue ground with a cyan crown. |
| S11 | Source: Video / Osc | Camera, or an internal oscillator lattice through the same paths. |
| P12 | Crown | Fold gain. 0 %: one low dome. 50 %: the photo's dome and two fins. 100 %: a seven-point crown reaching the top of the frame. |

**Engine.** Symmetric in |dx| and |dy|, so no multiplier is needed in the pixel path: the parabola is a second-order DDA along the line with the fold gain worked into its per-field increments, the star is two square-root ROM lookups and an add, the diamond is two adds. One block RAM for the profile and square-root tables. Middle of the set for size.

**Risks and open points.**

- The skirt is not a plain mirror of the crown. Its exact curve needs the fitting step before the prototype.
- The grain has to look like analog comparator noise, not LFSR static: blob low-pass on the noise first.

## 2. cabana (WIN_20220311_00_56_10, 1600 x 1200)

Cyan and orange awning stripes in three tiers (a comb of teeth, a fanning drape, a second drape) over a soft pastel blur, with a grey pillar at the left.

**Built: v0.2.0, 2026-12-05 (camera rework), not flashed.** All six configs built and timing-closed, 87 % of the logic and 21 of 32 block RAMs. The simulated frames match the integer model exactly. The drape stripes sit within about 6 px of the photo's. Flash from out/rev_b/ron/heirloom/cabana.vmprog. Details: [cabana/SUMMARY.md](cabana/SUMMARY.md).

**Reading.** One cyan / orange stripe oscillator shows in three tiers. The top tier is a comb of straight teeth under an arch-shaped envelope with soft glowing tips. At the first seam the stripes restart wider and fan: the left ones stay vertical, the right ones lean over to about 40 degrees, like cloth hanging from a rail. At the second seam they restart again, coarser. Behind is a heavy blur coloured pink, lime and green by contour, with a green rounded frame at the right. A black-to-grey pillar closes the left edge, and a row of small teal and red ticks rides a wavy contour at the top right at the comb's pitch.

**How the patch made it.** A horizontal square oscillator whose phase is modulated by a smooth field (a low-passed camera or feedback image) times a vertical sawtooth, which restarts it at each seam and makes the fan. It is keyed over the same blurred image run through a pastel colouriser. The ticks are the oscillator leaking through at one contour of the blur.

**Measured** (native photo pixels):

- Palette: cyan (26,240,253), orange (250,154,27), pink (238,207,232), lime (216,247,37), green (55,255,3), pale green (153,214,154), pillar greys.
- Comb: period 81.5 px (19.6 teeth per 4:3 width), orange one third of the period; teeth from the seam up to y = 231 at x = 820, falling to the seam at x = 480 and 1150 (an arch).
- Seams at y = 460 (38 %) and y = 1039 (87 %), each a dotted line.
- Drape: stripe starts at y = 520 are 126 / 113 / 103 / 94 / 90 px apart left to right; at y = 1000 they are 144 / 209 / 214 / 201 / 139 / 112 px. The stripe at x = 526 does not move; stripes to its right swing out by 1.3 to 1.4 times their distance from it between y = 700 and 1000.
- Lower tier: period about 213 px at its top, narrowing to the right.
- Pillar: x below 180 (11 % of the width), luma 13 to 96 across 150 px, wider at the top and bottom.
- Green frame: x 1122 to 1579, y 335 to 888, ring about 60 px thick. Green block: x 265 to 578, y 132 to 538.

**Elements** (nothing static: each has a size, a position and a colour handle)

| # | Element | In the photo | How it moves and changes | Controls |
|---|---------|--------------|--------------------------|----------|
| 1 | Comb | Straight teeth, 81.5 px period, under an arch. | Arch height and width; teeth bob in a travelling wave; tips round or pointed. | K3, S7 |
| 2 | Drape | The stripes fanning to the right in the middle tier. | Fan amount from straight bars to stripes curling past horizontal; sways like cloth; the camera pushes it. | P12, S8, K6 |
| 3 | Lower drape | A third tier, coarser. | Follows the tier control; leans opposite to the middle tier with Motion. | K2 |
| 4 | Seams | Dotted lines at 38 % and 87 %. | Tier heights and count, from one tall tier to six stacked valances. | K2 |
| 5 | Pastel wash | Blur coloured pink / lime / green by contour. | It is the camera in Video mode. Contour count and palette phase on a knob; blobs drift in Osc. | K4, K6 |
| 6 | Frame | Green rounded frame with a yellow inside. | An Osc-field element: floats, grows and shrinks. In Video the camera's own shapes replace it. | K5, S11 |
| 7 | Block | Green block with a cyan edge and a white panel above. | Second Osc blob; drifts against the frame. | K5 |
| 8 | Pillar | Black-to-grey ramp with a bulging edge. | Width and bulge breathe; one pillar or a pair. | S9 |
| 9 | Ticks | Teal / red ticks along a wavy contour. | Crawl along their contour; the contour level follows the wash control. | K4 |

**Controls**

| Control | Name | What it does |
|---------|------|--------------|
| K1 | Stripes | Oscillator pitch, 0.25x to 4x with the photo at 50 %. The three tiers keep their ratios. |
| K2 | Tiers | Seam heights and count. Left: the comb grows and the drapes squash to the bottom. Centre: the photo. Right: up to six stacked tiers. |
| K3 | Arch | The comb's envelope. 0 %: a flat fringe at the seam. 50 %: the photo. 100 %: organ-pipe teeth to the top of the screen. |
| K4 | Wash | The pastel colouriser: contour count and palette phase. 0 %: one flat pink. 50 %: the photo. 100 %: a dense contour map. |
| K5 | Motion | Depth of the modulators: drape sway, tooth bob, seam heights, blob and frame drift, pillar bulge, tick crawl. |
| K6 | Camera | The camera warps the stripes sideways, sets each tooth's height and the share of orange. As built (v0.2) it no longer shades the inks. |
| S7 | Teeth: Round / Pennant | Soft round tips (photo), or pointed pennant tips. |
| S8 | Lean: Fan / Tent | Stripes fan to the right (photo), or fan outward from the centre on both sides. |
| S9 | Pillar: Left / Pair | One grey pillar at the left (photo), or one on each side. |
| S10 | Palette: Cabana / Candy | Cyan and orange on pastels, or magenta and white stripes on a mint / lemon wash. |
| S11 | Source: Video / Osc | Camera, or three drifting soft blobs including the green frame. |
| P12 | Drape | Fan amount. 0 %: every tier is straight bars. 50 %: the photo. 100 %: the stripes sweep past horizontal and curl into S-curves. |

**Engine.** The fan is a second-order DDA (the stripe frequency falls linearly along the line, with a per-line slope), so the stripes need no pixel multiplier. The cost is the blur: a wide horizontal box (32 to 64 px running sum with a block-RAM delay and resync) plus a vertical IIR through the line buffer, and three r-squared blob DDAs for Osc. Heaviest of the set with Bobbin; it may need the lighter shell.

**Risks and open points.**

- The fan in the photo is a measured displacement, not a clean law. The prototype has to find a two-parameter form that matches it before the RTL.
- High-key pastels (luma above 800) come out darker after the 777 cap.
- A heavy blur that still follows the camera at field rate is the main budget item.

## 3. citadel (WIN_20220409_02_13_40, 1600 x 1200)

A glitching hot-pink and orange pyramid of nested diamond rings built from brick-like blocks, a wall of vertical bars at the left, scan bars at the right and clouds of zigzag stripes.

**Built: v0.2.0, 2026-12-05 (camera rework), not flashed.** All six configs built and timing-closed, 86 % of the logic and 24 of 32 block RAMs. The simulated frames match the integer model exactly. The pyramid outline is within a pixel or two of the photo and 73 % of the frame lands in the same kind of region. Flash from out/rev_b/ron/heirloom/citadel.vmprog. Details: [citadel/SUMMARY.md](citadel/SUMMARY.md).

**Reading.** The hero is a large diamond: apex near the top centre, widest just past mid-height, with a lower set of nested V outlines pointing down. It is filled with a brick mosaic in orange-red, pink and purple, and a grey glow lies along its upper flanks against black. One stripe oscillator supplies everything else: a wall of straight bars down the left side, the same bars bent into herringbone zigzags inside cloud-shaped blobs at the top left and lower right, and a short comb along the bottom. The upper right is horizontal pink scan bars of random thickness, some dragging left across the pyramid as smear streaks.

**How the patch made it.** A diamond ramp (|x| + |y|) through a ring key, bit-crushed by a sample-and-hold into bricks. A horizontal oscillator at 59 cycles per line, gated by luma keys (the clouds), its phase slipping in bands of lines (the zigzag). Line-rate sample-and-hold noise keyed into the upper right (the scan bars).

**Measured** (native photo pixels):

- Palette: black (32,24,30), hot pink (245,47,90), magenta (218,13,127), purple (150,7,152), orange-red about (255,70,50), violet fringes (111,69,118).
- Pyramid: apex about (800, 80); widest at y = 640 with x from 227 to 1373 (half-width 36 % of the frame); lower apex about (800, 1067); nested outlines about 70 px apart.
- Bricks: about 30 x 10 px (horizontal correlation gone by 8 px, vertical halved by 5 to 6 lines).
- Stripe period 27 px in the wall, the clouds and the bottom comb alike (59 cycles per width).
- Zigzag: phase slips up to +/-10 px, in bands of 16 to 20 lines.
- Scan bars: 4 to 21 lines thick, irregular spacing, x above 1040 and y below 470.
- Wall: x 0 to 200 at the top, widening to about 400 at the bottom.

**Elements** (nothing static: each has a size, a position and a colour handle)

| # | Element | In the photo | How it moves and changes | Controls |
|---|---------|--------------|--------------------------|----------|
| 1 | Pyramid | Nested diamond rings, apex up, widest at 53 % of the height. | Size from a small jewel to rings streaming past the screen edge; breathes; rings travel outward. | P12, S7 |
| 2 | Bricks | 30 x 10 px mosaic in the hot palette. | Cell size on a knob. The cells are the camera, sampled and posterized, so the picture sits inside the hero. | K2, K6 |
| 3 | Glow | Grey gradient along the upper flanks. | Follows the pyramid edge; width breathes with Motion. | K5 |
| 4 | Wall | Vertical pink / black bars, 27 px period. | Width from nothing to walls closing on the pyramid from both sides; bars crawl sideways. | K3, S9 |
| 5 | Scan bars | Random horizontal pink bars, upper right. | Roll vertically; as bars, or as smear streaks dragging the pyramid's colours. | S8 |
| 6 | Clouds | Blobs filled with zigzag stripes. | Zigzag depth and band height on a knob; the blobs drift, and in Video they sit on the camera's highlights. | K4, K6 |
| 7 | Holes | Black blots with purple halos. | Drift with the clouds; size breathes. | K5 |
| 8 | Bottom comb | Short bars along the bottom edge. | Height rides the wall control. | K3 |

**Controls**

| Control | Name | What it does |
|---------|------|--------------|
| K1 | Rings | Pitch of the nested outlines, 0.25x to 4x: two heavy rings to a dozen fine ones. |
| K2 | Bricks | Mosaic cell size, 0.25x to 4x (8 x 3 px to 120 x 40 px), photo at 50 %. |
| K3 | Wall | Wall width. 0 %: no wall. 50 %: the photo. 100 %: bars from both sides meet the pyramid. |
| K4 | Zigzag | Herringbone depth and band height in the clouds. 0 %: straight bars. 50 %: the photo. 100 %: deep chevrons a full period wide. |
| K5 | Motion | Depth of the modulators: pyramid breath, ring travel, brick reshuffle, bar crawl, zigzag run, scan-bar roll, cloud drift. |
| K6 | Camera | The camera bends the diamond field, the rings and the walls, waves the scan bars and sets the blob sizes. As built (v0.2) it no longer shades the bricks. |
| S7 | Rings: Diamond / Terrace | Diamond rings (photo), or squared rings that step like terraces. |
| S8 | Scan: Bars / Smear | Scan bars on black (photo), or streaks that drag the pyramid's colours to the right edge. |
| S9 | Mirror: Off / On | The photo's lopsided layout, or mirrored left to right into a temple front. |
| S10 | Palette: Hot / Cold | Pink, orange and purple, or cyan, blue and violet. |
| S11 | Source: Video / Osc | Camera, or an oscillator lattice for the bricks and three drifting blobs for the clouds. |
| P12 | Pyramid | Size. 0 %: a small jewel at the centre. 50 %: the photo. 100 %: the rings pass the screen edge and the frame is a tunnel of bricks. |

**Engine.** Diamond field from adds, ring index from a wrap counter, bricks from a sample-and-hold on the camera with a row hold through the line buffer, one stripe accumulator with a per-band phase offset from a small hash, three blob DDAs. Middle of the set.

**Risks and open points.**

- This is the glitch photo, and crucible was skipped as 'glitchy and not fun'. The design keeps the glitches as clean, steerable elements (whole-band zigzags, rolling bars) and leaves the pyramid outline untouched.
- The photo's fine detail is noisy; a replica will be tidier than the capture. Flag at review.

## 4. keyhole (WIN_20220410_15_16_18, 1600 x 1200)

A rainbow arch of hard colour bands around a flat salmon core, with a monochrome camera window at the top of the arch that drips zebra teeth, and a white dome rising at the lower left.

**Built: v0.2.1, 2026-12-05 (camera rework), not flashed.** All six configs built and timing-closed, 90 % of the logic and 26 of 32 block RAMs. The simulated frames match the integer model exactly. The replica is a clean arch where the photo is a blurred scene: 68 % of the band pixels land on the same colour. Flash from out/rev_b/ron/heirloom/keyhole.vmprog. Details: [keyhole/SUMMARY.md](keyhole/SUMMARY.md).

**Reading.** A colouriser runs over a soft arch-shaped field. From outside in, the bands go green, red, magenta, violet, blue, teal, green, twice over at the left, then a thin orange rim and a flat salmon core. At the top of the arch a bell-shaped window shows the camera in black and white (horizontal slats), and its lower edge breaks into diagonal black-and-white zebra teeth that hang into the salmon. A white dome with grey bars and coral blobs rises from the lower left. Stacks of thin horizontal rainbow bars sit in both lower corners, and the right flank is smooth blue and violet lobes.

**How the patch made it.** A colouriser with hard steps over a blurred field, with the black-and-white source keyed through at one level (the window and the dome). The zebra teeth are comparator chatter where the key is marginal: a fast oscillator leaking along the key edge.

**Measured** (native photo pixels):

- Palette: green (6,144,6), red about (230,20,20), magenta (174,4,232), violet (78,10,250), blue (2,88,247), teal (2,134,102), orange (190,93,6), salmon (251,98,86), window greys, white (234,237,235).
- Band order outside to inside: green, red, magenta, violet, blue, teal, green (repeat), orange, salmon.
- Band widths along y = 150: red 36 to 44, magenta 12 to 17, violet 11 to 12, blue 66 to 82, teal 8 to 36, green 65 to 200 px.
- Salmon core: x 440 to 1157 at y = 800 (45 % of the width), from y = 620 down; orange and green rim 75 to 105 px.
- Window: about x 650 to 950 at y = 400 (19 % of the width), y 50 to 610; teeth period about 25 px, 40 to 150 px long.
- Dome: circle centre about (470, 1400), radius about 520; the visible cap spans x 250 to 920, y 890 to 1200.
- Shelves: rainbow bar stacks of about 20 lines per bar at x below 240 and x above 1340, below y = 1010.

**Elements** (nothing static: each has a size, a position and a colour handle)

| # | Element | In the photo | How it moves and changes | Controls |
|---|---------|--------------|--------------------------|----------|
| 1 | Arch bands | Hard colour bands following an arch, two cycles at the left. | Arch opening on the slider; band pitch on a knob; the palette cycles through the bands with Motion. | P12, K1, S9 |
| 2 | Core | Flat salmon with an orange and green rim. | Flat, or the bands continue to the centre; hue breathes. | S7 |
| 3 | Window | Monochrome camera in a bell-shaped opening. | Size from closed to filling the arch; drifts inside the arch; mono or run through the palette. | K2, S8, K6 |
| 4 | Teeth | Zebra icicles under the window, 25 px pitch. | Length from none to a curtain reaching the bottom; they drip downward. | K3 |
| 5 | Dome | White cap of a large circle with grey bars and coral blobs. | Radius and rise, like a sun: below the horizon to covering the lower half; slides sideways. | K4 |
| 6 | Shelves | Stacks of thin rainbow bars in the lower corners. | Slide in and out from the edges; share the band pitch. | K1, K5 |
| 7 | Flank lobes | Smooth blue / violet lobes at the right. | Part of the field: they shift with the camera and the band pitch. | K6 |

**Controls**

| Control | Name | What it does |
|---------|------|--------------|
| K1 | Bands | Palette cycles across the field, 0.25x to 4x: a few broad bands to a dense contour set. The shelves follow. |
| K2 | Window | Size of the camera window. 0 %: closed. 50 %: the photo. 100 %: it fills the inside of the arch. |
| K3 | Teeth | Length of the zebra teeth. 0 %: a clean edge. 50 %: the photo. 100 %: a zebra curtain to the bottom of the frame. |
| K4 | Dome | Radius and rise of the white dome. 0 %: below the horizon. 50 %: the photo's cap. 100 %: it covers the lower half. |
| K5 | Motion | Depth of the modulators: palette cycling, arch sway, window drift, tooth drip, dome rise, shelf slide. |
| K6 | Camera | The camera bends the bands and reshapes the window, the teeth, the dome and the shelves. As built (v0.2) it no longer shows in the window or the dome. |
| S7 | Core: Flat / Banded | Flat salmon core (photo), or the bands run all the way in. |
| S8 | Window: Mono / Tint | Black-and-white camera (photo), or the camera coloured through the band palette. |
| S9 | Arch: Round / Pointed | Round arch (photo), or a pointed gothic arch. |
| S10 | Palette: Primaries / Neon | The photo's red, blue and green, or pink, cyan and lime on black. |
| S11 | Source: Video / Osc | Camera, or a generated slat pattern in the window and soft lobes in the field. |
| P12 | Arch | Opening. 0 %: a small door at the bottom centre, wrapped in dense bands. 50 %: the photo. 100 %: the arch opens past the screen and the bands stream outward. |

**Engine.** Arch field from an r-squared DDA above the spring line and |dx| below it, taken through a square-root ROM so the bands keep an even pitch (precision near the centre does not matter: the core is flat). A second r-squared DDA for the dome. Teeth: a diagonal stripe gated by distance below the window edge with a per-column length hash. Middle of the set.

**Risks and open points.**

- The photo's field is a blur of a real scene, not an arch. The replica treats it as an arch plus lobes and will be more regular than the capture.
- Hard steps between saturated primaries at pixel rate are the HD HDMI bar trigger; the wide chroma filter is required and will soften the band edges a little.

## 5. steeple (WIN_20220428_23_47_04, 1600 x 1200)

A magenta spire inside nested roof-shaped bands, every other band cut into horizontal bars, on a cyan and green gradient.

**Built: v0.2.0, 2026-12-05 (camera rework), not flashed.** All six configs built and timing-closed, 89 % of the logic and 22 of 32 block RAMs. The simulated default frame matches the integer model exactly, and its centre 4:3 matches the photo. Flash from out/rev_b/ron/heirloom/steeple.vmprog. Details: [steeple/SUMMARY.md](steeple/SUMMARY.md).

**Reading.** The cleanest of the eight: no noise and no video. One roof-shaped ramp, the height minus the distance from the centre line, is cut into nested bands about half a screen deep. Every edge in the picture has the same slope. A horizontal bar oscillator runs across everything at eight bars per screen with a thin rule between bars. The bands alternate: plain, barred, plain, barred. From the outside in: olive corners, a cyan band with thin rules, a band of lavender bar segments, the solid magenta spire, and a small barred coral triangle at its foot. A smooth hue wash runs under all of it, cyan at the top centre to green at the lower corners.

**How the patch made it.** |x| ramp plus y ramp into a window comparator (the nested bands), a square bar oscillator at 8x field rate, and a colouriser fed by both plus slow x and y ramps for the wash. A pure ramp-and-comparator patch.

**Measured** (native photo pixels):

- Palette: cyan (25,192,235), magenta (243,28,156), periwinkle (101,145,242), mint (49,227,174), light green (123,245,125), purple (95,32,140), lavender (181,95,213), olive (141,134,14), navy teal (28,80,120).
- Bars: period 149.7 lines (12.5 % of the height, eight per screen); the thin rule is 19 lines (one eighth of the period), first at y = 111.
- Centre line x = 803. Every slanted edge runs at 0.45 to 0.47 px per line.
- Band edges in D = y - |dx| / 0.46: -1125 (outer trapezoid), -560 (inner trapezoid), +30 (spire, apex at (803, 30)), +580 (small triangle, apex about y = 580). Band depth about 570 lines, 47.5 % of the height.
- Bar segments in the barred bands cover about 60 % of each bar period.

**Elements** (nothing static: each has a size, a position and a colour handle)

| # | Element | In the photo | How it moves and changes | Controls |
|---|---------|--------------|--------------------------|----------|
| 1 | Bars and rules | Eight bars per screen with a thin rule between. | Pitch and rule weight on a knob; alternate bands scroll their bars in opposite directions. | K3, S8 |
| 2 | Corners | Olive and green outside the outermost band. | Shrink and grow as the bands ascend; hue from the wash. | P12 |
| 3 | Cyan band | Plain band with thin rules. | Its own apex offset (it slides sideways against its neighbours). | K4 |
| 4 | Lavender band | Barred band: lavender segments over cyan. | Own apex offset and bar phase. | K4 |
| 5 | Spire | Solid magenta triangle, lit down the centre. | The slider moves every band up through the frame. The camera shades the inside of the spire. | P12, K1, K6 |
| 6 | Foot triangle | Barred coral triangle at the foot of the spire. | The next band entering; more of them arrive as the slider rises. | P12, K2 |
| 7 | Hue wash | Smooth cyan-to-green gradient. | Rotates slowly with Motion; second family on the palette switch. | S10, K5 |

**Controls**

| Control | Name | What it does |
|---------|------|--------------|
| K1 | Pitch | Roof slope, bipolar. Left: wide low gables, down to flat bands. Centre: the photo. Right: needle spires. |
| K2 | Nest | Band depth, 0.25x to 4x: one huge spire to eight nested ones. |
| K3 | Bars | Bar pitch, 0.25x to 4x (two to thirty-two bars per screen); the rule keeps one eighth of the period. |
| K4 | Split | Per-band apex offset, bipolar: alternate bands slide left and right, so the spire shears apart band by band. |
| K5 | Motion | Depth of the modulators: band ascent, opposed bar scroll, apex sway, slope breath, hue rotation. |
| K6 | Camera | The camera pushes the band edges, sags the bars and swells them where it is dark. As built (v0.2) it no longer shades the bands. |
| S7 | Point: Up / Down | Spires point up (photo), or the whole field flips into V's. |
| S8 | Rungs: Level / Raked | Horizontal bars (photo), or bars parallel to the roof on each side, turning the barred bands into diamonds. |
| S9 | Count: One / Two | One spire (photo), or two side by side. |
| S10 | Palette: Photo / Dusk | Cyan, magenta and green, or the corners' olive and orange family with violet. |
| S11 | Source: Video / Osc | Camera, or an oscillator lattice. |
| P12 | Ascend | Band phase, a direct scroll. 0 %: the spire's apex is below the frame. 50 %: the photo. 100 %: four bands further up, with new triangles entering from the bottom. |

**Engine.** All accumulators. The roof ramp is a per-pixel add of the slope, the band index is counted from the ramp's wraps along the line, and the bars are a line accumulator. A small RAM holds per-band apex offset, bar phase and palette entry, written by the sequencer each field. Lightest of the set, with room to spare.

**Risks and open points.**

- None of note. This is the recommended pilot.

## 6. motley (WIN_20220510_23_20_26, 1920 x 1080)

A harlequin funnel: V-shaped channels crossing horizontal rows, green rows and magenta rows swapping colours in every channel, each cell shaded by a vertical gradient.

**Built: v0.2.0, 2026-12-05 (camera rework), not flashed.** All six configs built and timing-closed, 90 % of the logic and 15 of 32 block RAMs. The simulated frames match the integer model exactly, and the default frame matches the photo closely. Flash from out/rev_b/ron/heirloom/motley.vmprog. Details: [motley/SUMMARY.md](motley/SUMMARY.md).

**Reading.** Two signals make the whole picture. Slanted channels follow u = |x - 962| + 0.42 y, so they form nested V's that converge on the centre line. Rows come from a vertical triangle wave against a threshold, giving tall magenta rows and shorter green rows. In each row the channels alternate between two colours, and past a certain distance from the centre they switch to a second pair. Every cell is shaded by how far the row wave is past its threshold, so each colour runs from a dark edge to a bright middle, or the reverse. The row edges bow by a few lines and the diagonals carry a thin chroma fringe.

**How the patch made it.** |x| ramp plus y ramp into two comparators (fine channels, coarse zone), a vertical triangle oscillator into a comparator (rows), its rectified remainder as the gradient, and a colouriser with eight ramps (row family x channel).

**Measured** (native photo pixels):

- Centre line x = 962; channel slope 0.42 px per line on both sides.
- Channel edges at u = 250, 590, 700, 845, 1075, 1320. Inside u = 700 the channels alternate A / B (widths 250, 340, 110); outside they alternate C / D (145, 230, 245).
- Rows: magenta rows 275 lines tall centred at y = 366 and 830; green rows 190 lines centred at 134, 598 and 1062; period 465 lines (43 % of the height). Edges bow by about 7 lines.
- Magenta rows: A lavender (169,141,196) at the edges to magenta (208,33,197) mid-row; B magenta (176,15,198) to pale pink (203,116,195); C black to dark green (0,112,3); D green (0,145,1) to near black.
- Green rows: A black to dark red (115,7,25); B green (25,193,0) to yellow-green (101,200,18); C teal (103,194,168) to green (23,198,126); D purple (115,4,170) to navy (40,9,130).
- The top row is a plain ramp (red 213 at y = 0 to black at y = 230): the row oscillator restarts at the top of the field.
- The innermost channel closes at (962, 595), leaving a small dark-red tip.

**Elements** (nothing static: each has a size, a position and a colour handle)

| # | Element | In the photo | How it moves and changes | Controls |
|---|---------|--------------|--------------------------|----------|
| 1 | Channels | V-shaped channels, slope 0.42. | Slope on the slider, through vertical columns to an inverted funnel; channels flow down the funnel. | P12, K1, S7 |
| 2 | Rows | Tall magenta rows and shorter green rows. | Period and the tall / short split on two knobs; rows roll vertically. | K2, K3 |
| 3 | Cell shading | Each cell graded from its edges to its middle. | Triangle or ramp shading; in Video the camera supplies the gradient, so every cell is a duotone picture. | S8, K6 |
| 4 | Funnel tip | Where the innermost channel closes. | Moves up and down the centre line with the slope and the flow. | P12 |
| 5 | Outer zone | Second colour pair beyond u = 700. | Its boundary breathes; one zone or two. | S9 |
| 6 | Row offset | Rows share one channel phase in the photo. | Alternate rows slide their channels apart, from checker to brickwork to stripes. | K4 |

**Controls**

| Control | Name | What it does |
|---------|------|--------------|
| K1 | Channels | Channel pitch, 0.25x to 4x: three broad chutes to a fine fan. |
| K2 | Rows | Row period, 0.25x to 4x (the photo has 2.3 row pairs per screen). |
| K3 | Split | The row threshold: the share of green rows against magenta rows, 0 to 100 %, photo at 41 %. The shading depth follows it. |
| K4 | Weave | Per-row channel offset, bipolar: alternate rows slide their channels left and right, up to half a channel. |
| K5 | Motion | Depth of the modulators: channel flow, row roll, threshold breath, slope sway, hue rotation of the families. |
| K6 | Camera | The camera bends the channel edges, pushes the rows down and swells the magenta rows. As built (v0.2) it no longer replaces the row gradient. |
| S7 | Fold: V / Diamond | A single fold about the centre (photo), or a double fold that closes the V's into diamonds. |
| S8 | Shade: Triangle / Ramp | Cells bright in the middle (photo), or every row a one-way ramp like the photo's top row. |
| S9 | Zones: Two / One | Inner and outer colour pairs (photo), or one pair across the whole frame. |
| S10 | Palette: Photo / Harvest | Green and magenta families, or orange / blue and yellow / violet. |
| S11 | Source: Video / Osc | Camera, or an oscillator lattice. |
| P12 | Funnel | Channel slope. 0 %: an inverted funnel. 25 %: vertical columns. 50 %: the photo. 100 %: a steep, deep funnel. |

**Engine.** All accumulators again: u is a per-pixel add, the rows a line accumulator, the gradient the rectified row phase. One block RAM holds the eight colour ramps. A per-row offset RAM for Weave. Light, close to Steeple.

**Risks and open points.**

- None of note. Second pilot. Photo is 16:9, so SD crops the sides.

## 7. bobbin (WIN_20221124_23_13_07, 1920 x 1080)

Soft black lathe-turned bulbs, pointed eye shapes and ladders of dashes in maroon, blue, yellow and magenta on cream, tiled twice across and mirrored top to bottom.

**Built: v0.2.0, 2026-12-05 (camera rework), not flashed.** All six configs built and timing-closed, 90 % of the logic and 16 of 32 block RAMs. The simulated frames match the integer model exactly. Over one tile 79 % of pixels land on the same ink as the photo (64 % over the whole frame, because the photo is only partly periodic). Flash from out/rev_b/ron/heirloom/bobbin.vmprog. Details: [bobbin/SUMMARY.md](bobbin/SUMMARY.md).

**Reading.** The frame is a 2 x 2 tiling: the pattern repeats every 948 px across, and down the screen it mirrors every 261 lines. On the mirror lines that carry bulbs sit soft black ellipses with blue necks between them. On the alternate mirror lines sit pointed eyes cut into vertical colour slices: yellow, olive with a dark pupil, magenta, cream. Between and around them run vertical columns, each with its own pattern: solid bars, or ladders of horizontal dashes at 24, 48 and 96 lines. The dash pitch doubles inside the eye rows. Thin coloured bands at the left bow in to a pinch point on each eye row, and a stepped zigzag rail bends toward the eyes. One tile at the lower left carries a different stack: a black block, a magenta band, a red mound and a blue slab.

**How the patch made it.** Binary divider patterns (the ladder pitches are exact octaves, so they are counter bits), combined by logic, with analog shape keys choosing between them: an ellipse key for the bulbs, a lens key for the eyes, a rectified sine for the pinch. The bulbs are low-passed, the logic is sharp.

**Measured** (native photo pixels):

- Palette: cream (242,216,215), maroon (115,29,58), black-olive (39,33,17), blue (40,29,221), olive (77,70,19), yellow (248,215,17), magenta (245,29,184), red (235,25,16).
- Horizontal period 948 px (2.03 tiles). Vertical period 522 lines; mirror axes at y = 268, 529, 790.
- Bulbs: ellipses centred x = 520 (and 1468), y = 529 (and 7, 1051); half-width 137 px, half-height 175 lines; edge blur about 30 px. Half-widths 137 / 135 / 120 / 93 / 55 at 0 / 40 / 80 / 120 / 160 lines from the centre.
- Eye: centre (982, 268), half-length 270 px, half-height 76 lines, parabolic lids, pointed tips.
- Ladders: dash periods 24, 48 and 96 lines; the 48 ladder drops to 24 within +/-72 lines of an eye row.
- Zigzag rail at x 650 to 720, amplitude about 40 px. Pinched bands at x 233 to 357, pinching to x = 300.
- Base stack, lower-left tile only: black block x 331 to 575, y 700 to 840; magenta to 870; red mound to about 1000.

**Elements** (nothing static: each has a size, a position and a colour handle)

| # | Element | In the photo | How it moves and changes | Controls |
|---|---------|--------------|--------------------------|----------|
| 1 | Bulbs | Soft black ellipses, 137 x 175. | Profile depth on the slider, from straight posts to a deep-waisted baluster; the beads travel up the column; the camera reshapes the profile. | P12, K6 |
| 2 | Necks | Blue fill between the bulbs. | Width follows the bulb profile; colour from the palette. | P12 |
| 3 | Base stack | Black block, magenta band, red mound, blue slab. | The red mound rises and falls like a level; the stack appears in one tile and moves to the next. | K5 |
| 4 | Eye | Pointed lens in colour slices with a dark pupil. | Opening from a closed slit to round; blinks; the pupil tracks side to side; the camera shows inside. | K1, S8, K6 |
| 5 | Ladders | Dash columns at 24 / 48 / 96 lines. | Pitch glides smoothly; neighbouring ladders run in opposite directions. | K2, S9 |
| 6 | Zigzag rail | Stepped edge bending toward the eye rows. | Amplitude with the pinch control; steps run along the rail. | K3 |
| 7 | Pinched bands | Thin bands bowing in to a point. | Pinch depth bipolar: bow out or pinch in. | K3 |
| 8 | Bars | Solid maroon, cream and blue vertical bars. | Column edges slide toward or away from the eye axis. | K4 |

**Controls**

| Control | Name | What it does |
|---------|------|--------------|
| K1 | Eye | Lid opening. 0 %: a closed slit. 50 %: the photo. 100 %: round eyes touching the bulbs. The pupil scales with it. |
| K2 | Ladders | Dash pitch, 0.25x to 4x, as a smooth glide (a phase accumulator, not counter bits, so it never steps). |
| K3 | Pinch | Depth of the pinch in the curved bands and the zigzag rail, bipolar: bowed out, straight, pinched in. |
| K4 | Columns | Spread of the column edges about the eye axis, bipolar. The tile count stays at the photo's. |
| K5 | Motion | Depth of the modulators: bead travel, opposed ladder runs, blink, pupil tracking, pinch breath, mound level. |
| K6 | Camera | The camera sets the bulb widths (the picture turned on a lathe), slides every element sideways and opens and closes the eyes. As built (v0.2) it no longer shows inside the eye. |
| S7 | Tiling: Mirror / Run | Mirrored top to bottom (photo), or a plain repeat with every bulb a teardrop. |
| S8 | Eye: Lens / Diamond | Pointed lens (photo), or a straight-sided diamond. |
| S9 | Ladders: Rungs / Barber | Horizontal dashes (photo), or diagonal barber-pole dashes. |
| S10 | Palette: Cream / Night | Cream ground, or a black ground with the cream and the dark inks swapped. |
| S11 | Source: Video / Osc | Camera, or an oscillator lattice. |
| P12 | Lathe | Bulb profile depth. 0 %: straight black posts. 50 %: the photo's ellipses. 100 %: the bulbs swell into the eyes, one deep-waisted baluster. |

**Engine.** A per-line engine computes eight column edges (each with its own pinch weight, one product each on the shared serial multiplier), the bulb half-width from a square-root ROM and the lid half-height from a parabola DDA. The pixel path compares x against the edges for a region number and looks the pattern up. Soft bulb edges are a clamped ramp of the distance to the edge. Heavy: about the whole engine budget.

**Risks and open points.**

- The most parts of any design here. The base stack may have to be cut for fit; it is the least visible element.
- The photo is only partly periodic and partly mirrored (correlation 0.4 to 0.7). The replica will be more regular than the capture.
- Sharp yellow / blue / magenta dashes in motion are an HD HDMI bar trigger; conditioning is required.

## 8. chicane (WIN_20221124_23_23_55, 1920 x 1080)

White, grey, black, cyan, magenta and yellow bands: wide diagonals crossed by thin-banded ribbons that run in a stepped track, concentric rings at the lower left and a yellow disc with a lens at the lower right.

**Built: v0.1.0, 2026-12-04, not flashed.** All six configs built and timing-closed, 88 % of the logic and 9 of 32 block RAMs. The simulated frames match the integer model exactly, and 83 % of pixels land on the same ink as the photo. Flash from out/rev_b/ron/heirloom/chicane.vmprog. Details: [chicane/SUMMARY.md](chicane/SUMMARY.md).

**Reading.** The whole picture is one field read through an eight-step staircase of colours in a fixed cyclic order: white, cyan, magenta, yellow, black, dark grey, mid grey, light grey, and round again. The field is the sum of three ramps. A plain diagonal ramp gives the wide bands. A second ramp follows a stepped track (a shallow climb, a steep diagonal drop, and the same again) and rises steeply along it by about one full cycle, which shows as a ribbon of seven to ten thin bands; because the rise is one whole cycle, the colours on either side of a ribbon match. A third ramp is elliptical and gives the rings and the yellow disc. Wherever two ramps step across each other the sum makes a checkerboard. Steep vertical edges carry a fine sawtooth jitter.

**How the patch made it.** Three ramps into a summing node and then a staircase colouriser that wraps: a linear diagonal ramp, a y + trapezoid(x) ramp through a soft staircase shaper (the cliffs), and a radial ramp through the same kind of shaper.

**Measured** (native photo pixels):

- Level order (cyclic): white (251,254,248), cyan (21,254,254), magenta (253,27,253), yellow (254,253,13), black (46,41,21), dark grey (78,76,57), mid grey (151,152,141), light grey (216,222,211).
- Diagonal bands: 265 px wide along a row, 85 to 92 lines along a column (slope 0.33); one full cycle is 2120 px or about 700 lines.
- Ribbon at x = 1850: after five 85-line bands the field climbs seven levels in 110 lines (bands of 8 to 23 lines), then holds for 95 and 438 lines.
- Track (ribbon centre traced every 80 px): it climbs about 0.13 lines per px for 480 px, then drops about 0.53 lines per px for 480 px; bends at x = 520, 1000 and 1480, so the track repeats every 960 px, twice across the frame. The two ribbons run about 245 lines apart.
- Lower plateau bands at x = 1100: 98 / 104 / 103 / 115 / 136 lines.
- Rings: three nested tall ellipses centred about (330, 760), aspect about 1 : 2.3. Lens at (1440, 760), 110 x 290.

**Elements** (nothing static: each has a size, a position and a colour handle)

| # | Element | In the photo | How it moves and changes | Controls |
|---|---------|--------------|--------------------------|----------|
| 1 | Diagonal bands | Wide bands, 265 px by 88 lines. | Pitch and tilt on two knobs; the bands slide along their normal. | K1, K2 |
| 2 | Ribbons | Thin-banded cliffs along a stepped track. | Cliff height on the slider: no ribbons, the photo's one cycle, three cycles of thin bands. The track runs sideways. | P12, K3, S7 |
| 3 | Rings | Nested tall ellipses. | Radius from a point to the whole screen; the centre wanders; ellipse or diamond. | K4, S8 |
| 4 | Disc | Yellow plateau inside the outer ring. | It is the ring field's centre plateau, so it grows and shifts colour with the rings and the cliff height. | K4, P12 |
| 5 | Lens | Tall lens quartered in magenta, yellow and black. | Drifts across the disc; its quarters change as bands pass under it. | K5 |
| 6 | Checker zones | Checkerboards where two stepped ramps cross. | They appear and dissolve as the fields slide; the palette offset rotates every colour through the cycle. | K5, S9 |

**Controls**

| Control | Name | What it does |
|---------|------|--------------|
| K1 | Bands | Diagonal band pitch, 0.25x to 4x. |
| K2 | Tilt | Diagonal angle, bipolar through horizontal: about -45 to +45 degrees. |
| K3 | Steps | The track's step height. 0 %: straight ribbons. 50 %: the photo's chicane. 100 %: a tall zigzag. |
| K4 | Rings | Ring radius. 0 %: collapsed to a point. 50 %: the photo. 100 %: the rings cover the screen. |
| K5 | Motion | Depth of the modulators: palette rotation, band slide, track run, ring pulse and wander, lens drift. |
| K6 | Camera | Camera luma adds to the field in levels, so the picture becomes posterized contours woven through the ribbons. |
| S7 | Track: Chicane / Wave | Stepped track (photo), or a smooth triangle wave for S-curves. |
| S8 | Rings: Ellipse / Diamond | Elliptical rings (photo), or diamond rings. |
| S9 | Stairs: Cycle / Bounce | The staircase wraps round (photo), or folds back, so every ribbon mirrors about its middle. |
| S10 | Inks: CMYK / Mono | White, greys, black with cyan, magenta and yellow (photo), or eight greys. |
| S11 | Source: Video / Osc | Camera, or an oscillator lattice. |
| P12 | Cliff | Height of every cliff in levels. 0 %: plain diagonal bands. 50 %: one full cycle, the photo. 100 %: three cycles, thick bundles and checkerboards across the frame. |

**Engine.** Three field terms summed at 12 bits, the top three bits index the palette. The diagonal is a DDA, the track a two-slope accumulator that turns at each bend, the rings an r-squared DDA through a square-root ROM. Each cliff shaper needs one small multiply (gain) in its own stage. Middle of the set.

**Risks and open points.**

- Pixel-sharp steps between saturated cyan, magenta and yellow, moving, are exactly the HD HDMI bar trigger. The wide chroma filter is required, so the thinnest bands and the checker edges will be softer than the capture.
- The cliff model (one full cycle per ribbon) is inferred from level sequences along six columns and six rows; the prototype should confirm it against the whole frame before the RTL.
