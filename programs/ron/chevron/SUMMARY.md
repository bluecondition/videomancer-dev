CHEVRON (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Palette has 8 named settings (Gold Blue, White, Rose Teal, Amber Violet, Lime Magenta, Ice, Fire, Phosphor) instead of numbers; it starts on Gold Blue as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-18, not flashed. Concept round 15 (five more concepts in the vein of Quartz and Lightcone),
approved by Ron on the page 2026-12-17 ("Let's do the approved ones, and also Threads").
Concept page: https://claude.ai/artifact/7MsqeBBELLUT629FwrDewK

What it does
  One stored line of cells that can fire, and every scan line is its next instant. A cell's clock runs at the
  brightness of the picture under it; when the clock is full the cell fires, and a firing spreads to both
  neighbours one pixel a line, so every firing draws a chevron down the screen. A cell that has fired must rest
  before it can fire again, so two firings that meet both stop. The brightest place in each neighbourhood fires
  first and most often and its waves take the slower cells around it: stacks of nested chevrons hang from every
  bright thing, fine where it is bright and broad where it is dim, with seams down the dark valleys. Firings that
  began at a bright place are gold, from a dim place blue. The camera picture itself is never shown. No frame
  memory: the line starts again at the top of every field, so a still camera gives a still picture.

Controls
  K1 Rest     how long a cell must rest after firing, the least spacing between lines: 2 .. 40 lines at 1080
              (default 5, 11 %). It bites where the clocks are faster than it; at the top every stack has the same
              spacing (level blinds) and the picture reads by colour only.
  K2 Floor    clock rate added everywhere, picture or not (default 24 %). At 0 dark areas never fire on their own
              and are taken over completely.
  K3 Shade    how much the picture's own brightness dims the pleats: none (pure pattern) .. strongly (default 70 %)
  K4 Speed    the pleats roll down the stacks, up to 3.7 periods a second. At zero they run on to the next whole
              period and stop there, so a still picture always has its crests on the firings (default 0).
  K5 Palette  1 gold / blue, 2 white, 3 rose / teal, 4 amber / violet, 5 lime / magenta, 6 ice, 7 fire, 8 phosphor
              (bright-led stacks take the first colour, dim-led the second)
  K6 Camera   camera strength: draws the level toward mid grey. At 0 the picture is one grey and the screen is
              level pleats (default 100 %).
  S7 Look     Pleats / Lines (Pleats: each band shaded light to dark. Lines: a crest with a tail a quarter of the
              period long, black between)
  S8 Tone     Shaded / Two-tone (in Pleats: half bright, half dark, no shading. In Lines: only the firing itself,
              a flat line 3 lines thick on black)
  S9 Seeds    Bright / Dark (Dark: the shadows fire fastest, a negative)
  S10 Spread  Both / One Way (One Way: a firing spreads only to the right, so the stacks become slanted hatching)
  S11 Source  Video / Osc (two sets of slow diagonal bands)
  P12 Rate    how fast the clocks run, three octaves: a few broad chevrons from the brightest places (0 %) ..
              fine stacks everywhere, where the picture reads most clearly (100 %; headline, default 57 %).
  Presets: Init, Fine Stacks, Broad, Blinds, Ridge Plot, Op Art, Negative, Slash.

Engine (one latency in every mode: processing_delay_clks 32)
  "tN" = the register that holds a pixel N clocks after data_in. The avid is generated (parity-locked start,
  fixed-width end, the aurora / cubist block): g_avid is t4.
  t1-t4     input latch (luma only) and its wait for the generated avid; Osc
  t5        the level sample: luma above black, or below white (Seeds); nothing outside the line
  t6-t7     a running box of 24 pixels (16 at 720p, 8 at SD): sum += sample - the sample that leaves (a 256 x 16
            delay memory); the sum is emptied in every horizontal blanking. Mean = / 24 as (sum / 8) x 85 / 256
  t8-t9     8 bits (x 1.156 / 4), averaged with the line above (r_lv)
  t10-t11   Camera: level = 128 + ((level - 128) x g + 128) >> 8, g = 0 .. 256
  t12-t14   the clock's step inc = (R x (level + Floor)) >> 8. R = 60 .. 480 over the slider's three octaves at
            1080 (a clock is 2048), x 1.5 / 1.875 / 2.25 at 720 / 576 / 480 lines
  t11-t14   the cells r_c (2048 x 32: clock 12, bit 11 = full | age 7 | per 7 | src 6), read 8 pixels ahead of
            the write. On a field's first line every cell starts rested with its clock at a fixed scatter of
            0 .. 1/4 (a 16-bit shift register restarted every field).
  t14-t16   first step (interlaced timings only), a window of three cells:
                clock += inc until bit 11 is set
                fire   = rested (age >= Rest) and (full or a neighbour fired on the step before)
                on firing: per = age, age = 0, clock = 0, src = own level / 4 (own clock) or the larger src of
                the neighbours that fired; otherwise age + 1 (held at 127)
            no neighbours beyond the two ends of the line; One Way ignores the right-hand neighbour.
            On progressive timings this step passes the stored cell through and the second does the work.
  t17-t19   second step on the first step's stream; the result is written back
  t20-t23   the pleat's phase = age x (16384 / per): a 128-entry table (1 block RAM) and one 7 x 14 multiply
  t24       held at 16383 when the cell is overdue, then less the Speed phase, mod 16384 (a plain 14-bit subtract)
  t25       the value from the phase: Pleats 255 - (d - d/8 - d/32), d = phase / 64 (255 down to 38); Lines
            255 - min(245, phase / 16); Two-tone half and half (242 / 15) or the flat line (255 / 10). The crest
            (phase < 2 lines' worth, or a two-tone line's 2 .. 4) is 255.
  t24-t27   the picture's level dims it: g8 = 255 - ((255 - min(255, 2 x level)) x Shade >> 8), B = value x g8 >> 8
  t25-t27   colour: t = 2 x src - 24 held to 0 .. 63; Y, U, V each = dim end + ((bright end - dim end) x t + 32) >> 6
  t28-t29   x B >> 8; black / neutral outside the line
  t30-t32   [1 2 1] / 4 on Y, U and V, blanking gate. The palette's luma is already x 13/16 (white 776).
  Rest is never under 2 steps: at 1 a firing bounces between two neighbours for ever and the screen turns into
  the dimmed camera picture (found in the 720p sim at Rest 0).
  No automatic level: a statistic of the whole picture would make every stack shift when one corner of the
  picture changed.
  Controls are taken once a field in vertical blanking (five small steps); Rate, Rest, Floor, Palette and Camera
  hold until the knob moves 4 counts. Speed only moves the drawn phase; nothing it does can stop a cell.

Block RAM (23 on the HD Analog line, every written one no_rw_check, emulate_transparency 0)
  cells 2048 x 32 (16), level line 2048 x 8 (4), sync ring (1), box delay (1), 1 / per table (1).

Build (stock LZX flow, router1, builder seed 1, no [firmware] seed line)
  config          Fmax (routed)   LC            block RAM
  HD Analog       96.92 MHz       4500 (59 %)   23
  HD HDMI         93.80 MHz       4498          23
  HD Dual         97.85 MHz       4618          24
  HD Standalone   98.25 MHz       4515          23     seed 3 (stock fallback)
  SD Analog       95.11 MHz       4643          24
  SD HDMI         101.78 MHz      4532          26
  SD Dual         97.78 MHz       4728 (62 %)   27
  SD Standalone   100.04 MHz      4652          26
  Seven configs on seed 1, about 35 s each. HD Standalone stalled in routing on seeds 1 and 2 (two 300-s kills;
  the core's own sync generator, the known Standalone stall) and passed on the stock fallback's seed 3: 633 s for
  that config. Not pinned: seed 3 for every config reads HD HDMI HSYNC -0.50 ns.
  Standalone probe before the build: 2,439 LUT, 1,690 FF, 23 block RAM, no duplicate-input cells. No restructure.
  HD HDMI pin-skew reading at seed 1 (one route, 93.80 MHz): HSYNC +0.04 ns, data -2.59 .. -1.11.

Verification
  Whole-number model .chevron_work/model.py (the RTL's arithmetic, step by step). GHDL sims at each format's full
  raster against it, all three channels, 0 differing pixels in every one. On the final source:
    1080p defaults; 1080i Lines + Two-tone + Dark seeds with Palette, Camera, Shade, Floor and Rest moved;
    720p Rest 100 % + Rate 100 %; NTSC 480i defaults; NTSC Lines + Two-tone + One Way with Speed running
    (the phase after 5 and 6 fields), Rest, Rate and Palette moved.
  Earlier in the session, on the source before Rest was made linear (the same arithmetic at these settings):
    NTSC Rest 0 + Rate 100 % + Floor 100 % + Dark; PAL 576i Camera 0 + Shade 0 with Speed running;
    720p Lines + Rest 0 + Floor 0; 1080i Two-tone Pleats + Dark.
  Sync latency measured 32 / 32. Osc source checked by one sim (it draws; not modelled).
  Steadiness (model, 1920 x 1080, two frames of the same scene with different camera noise of about 7 levels of
  10-bit luma; share of pixels whose colour changes by more than 0.12 / 0.30 of full scale): faces indoors
  3.0 % / 0.7 %, daylight 6.5 % / 1.8 %, dim room 2.1 % / 0.4 %. The concept sketch by the same measure:
  2.5 / 1.5, 2.3 / 1.2, 2.3 / 1.1. The seams are the part that moves. Longer boxes, a slower average down the
  screen and a wider top scatter were tried and did not move it consistently.

Differences from the concept page
  - Speed. The page moved the clocks' starting points a little every field. With the top line's scatter a quarter
    of a clock wide, the cells whose start wraps fire on the first line and take everything, so the pattern jumps
    3/4 of a period and gets a new set of leaders each field. The build leaves the cells alone and rolls the
    drawn phase of every pleat instead: the chevrons flow down the stacks and the firings stay put. Between whole
    periods a pleat's edge can show one-line teeth where neighbouring columns' periods differ by a line.
  - No automatic level. The sketch stretched every frame to its own range; the build takes luma above black
    x 1.156. A dim source gives slower clocks: Rate and Floor are the answer. The dimming (Shade) uses
    2 x level, not the sketch's 1.3 x, and the colour index is (level - 0.19) / 0.5, to match the page's pictures
    without the stretch.
  - Lines. The page's Lines picture (a flat thin line on black) is Lines + Two-tone. Lines + Shaded adds a tail
    a quarter of the period long under each crest.
  - Two-tone keeps Shade and Palette working. The page's op-art picture (white, none of the picture's
    brightness) is the Op Art preset: Two-tone, Palette 2, Shade 0.
  - K1 Rest runs to 40 lines (the sketch tried 3 .. 10): the top half of the knob is where it shows at the
    default Rate. At the default Rate the first fifth of the knob changes nothing, as on the page (Rest only
    bites where clocks are faster than it); at high Rate all of it does.
  - Floor is relative to Rate (inc = R x (level + Floor)), so the slider moves bright and dark together. Same as
    the sketch at the defaults.
  - Added: S10 Spread (Both / One Way), eight palettes, K6 Camera (toward mid grey).
  - Whole numbers: age and period stop at 127 steps, so at 1080 lines a pleat longer than 127 lines (black areas
    left to themselves at Rate under about 37 %) ramps over its first 127 lines and then holds.

Resolution
  Same picture at the same scale on every format (.chevron_work/out/res_sheet.jpg): clock rates and rest times
  are in fractions of the screen's height, the box in fractions of its width. Mean period at the defaults:
  23.1 lines at 1080p, 16.2 at 720p, 13.0 at 576p, 11.5 at 480p; 1080i and 480i the same as their progressive
  forms (two steps a line keep the 45-degree spread). The exact place of each firing does not match: a line
  sampled on a coarser grid takes its own course.
  SD and 720p compromises:
  - Rest cannot go under 2 steps, so the bottom of K1 is one value for longer: the first 9 % of the knob at
    720p, 13 % at 576 and 480 lines (3 % at 1080).
  - A two-tone line is 2 real lines at 720p and SD (3 at 1080p, 2 field lines at 1080i), 1 field line at 480i / 576i.
  - The top scatter, the output [1 2 1] and the 45-degree spread are in real pixels.

Not yet known (needs hardware)
  - Whether real camera noise makes the seams flick more than the model's 2 - 7 % (levers: a longer box, 1 more
    block RAM for a slower average down the screen, a hold on the level).
  - Whether Lines + Two-tone (flat full-swing lines 3 lines thick, moving) or the fine gold / blue alternation
    bars on HD HDMI; the [1 2 1] conditioning and the 13/16 luma are built in, a wider chroma filter is next.
  - HD HDMI HSYNC is +0.04 ns at seed 1: positive, with no margin to speak of.
  - HD Standalone depends on the stock fallback's third seed; any change to the source re-rolls it.
  - How the Speed roll reads in motion (the one-line teeth), and whether 3.7 periods a second is the right top.
  - The palettes' hues (authored in BT.601 and swapped at the output; judged only in sim colours).
