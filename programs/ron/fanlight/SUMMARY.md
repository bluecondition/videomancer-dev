FANLIGHT (programs/ron root)
v0.1.0 built 2026-12-18, not flashed. Concept round 15 ("five more down the screen"), approved by Ron on the page
2026-12-17 ("Let's do the approved ones, and also Threads"). Concept page:
https://claude.ai/artifact/7MsqeBBELLUT629FwrDewK. A sibling of Etalon, built from its source; Etalon is unchanged.

What it does
  The picture is the lamp. One stored line holds light as a strength and a phase for every pixel. Wherever the
  picture's brightness changes from the line above (or, on the switch, wherever it is bright), light is put into
  that line, and its phase is the picture's own colour there. On every scan line the stored light spreads
  sideways as a wave, fades a little and is drawn. So every edge in the picture hangs a fan of fringes below
  itself, in the colour of the thing the edge belongs to; where two fans cross they make interference bands. The
  camera picture itself is never shown: the screen is only the light. There is no frame memory.

Controls
  K1 Feed     how weak an edge still gives light: only the hardest edges (0 %) .. everything, camera noise
              included (100 %); default 62 %
  K2 Spread   how far the light walks sideways on every line: none (straight curtains, under 20 %), then four
              widths; default the third
  K3 Threads  strong light turns its own phase, so a fan breaks into bright threads and its colours scatter;
              off at 0 (default), 15 strengths, a quarter octave apart
  K4 Spin     the colour turns as the light is made, line after line, so the trails come out in rainbow bands,
              and the bands walk down the screen; still at 0 (default); a full cycle every 64 lines at the top
  K5 Hue      every colour moves round the wheel together (0 .. 360 degrees)
  K6 Camera   camera strength: how much light an edge gives, in 16 steps (default 100 %; at 0 % one sixteenth,
              a nearly dark screen)
  S7 Lamp     Edges / Bright (Bright: every bright area pours light all the way down it, not only its edges)
  S8 Colour   Picture / One (One: all the light starts in one colour, set by Hue; with Spin, a rainbow)
  S9 Fall     Straight / Slanted (Slanted: the light moves one pixel to the left every line, two on
              interlaced timings, so every fan leans like rain in wind)
  S10 Look    Glow / Ink (Ink: the same picture as ink on white paper; luma turned over, colours kept)
  S11 Source  Video / Osc (two sets of hard diagonal bands that drift, coloured by where they are)
  P12 Reach   how long the light lasts: dies within a few lines .. never fades (headline; default 67 %)
  Reach's fade per line halves every 12.5 % of the slider. Weak light halves in 3 lines at 0 %, 14 at 25 %,
  59 at 50 %, 142 at the default, 236 at 75 %, 710 at 94 %, and never from 97 % up (1080-line units). Strong
  light always fades faster (see the ceiling below), so the screen cannot fill with white.
  Presets: Init, Embers, Rainbow, Threads, Rain, Curtains, Ink Wash, Floodlight.

Engine (one latency in every mode: processing_delay_clks 52)
  "cN" = the register N clocks after the program's own generated avid, which is 4 clocks after data_in.
  line      r_w 2048 x 32: R and I, 15-bit signed in 16 bits each, unit strength 4096.
            r_c 2048 x 6: that light's strength as a code, an eighth of an octave a step (0 under 64, 63 from two
            units), written from the display's own strength.
  c0-c3     read: the pixel's own place, or 1 further right (2 on interlaced timings) when Slanted
  c4-c9     Threads, a real self-phase turn done as two shears: R -= (I x tm) >> ts, I += (R x tm) >> ts,
            tm = 4 .. 7, ts = 23 - (code + Threads + 1) / 4, so the angle is strength squared x Threads in
            quarter-octave steps; no turn when Threads is 0 or the shift is 12 or more
  c10-c12   fade: v -= (v x gm) >> gs, gm 4 .. 7, gs 5 .. 12 from Reach and the timing's lines. The ceiling:
            light over half a unit fades by 1/32 a line at least, light over 1.5 units and light under 1/64 of
            a unit by 1/8
  c2-c8     source: luma boxed over 4 pixels (2 below 1080 lines), one 8-bit value a pixel pair, the line
            above kept in r_lp (1024 x 8). Edges: |this line - the line above| - threshold, 0 .. 31, the
            threshold 1 .. 16 levels x what a line is worth on this timing. Bright: (level - threshold) / 2,
            0 .. 31, then shifted down by the timing. Then x Camera / 16
  c3-c10    phase: chroma (V, U) summed over 2 pixels, shifted until the larger is under 64, strength x a
            12-entry table that evens out the vector's size; turned by Hue + Spin x line + the Spin phase
            (16 bits): a shear of 16 fine steps (no zero step, so half a 45-degree step is added to the hue),
            a 45-degree step, a quarter turn. One colour = the vector (45, 0)
  c11-c13   inject: light += vector x strength, held at 15 bits
  c14-c27   spread: one leapfrog step, I += lap(R) >> n, then R -= lap(I) >> n, lap(v) = left + right - 2 v at
            reach 1, 2 or 4 pixels; no light beyond the line's ends. Shifts round to nearest, and the tie goes
            up on even lines and down on odd lines (a fixed tie direction leaves a blue haze in dark areas)
  c28       store: held at 15 bits; a field's first line stays dark
  c29-c39   display, Etalon's: strength (the larger half, or 7/8 of it + half the smaller, whichever is more;
            octaves 5 .. 12 with five more bits) into a 256 x 16 ROM of luma and a chroma scale (the page's glow look: gain 1.6, a knee at 1,
            gamma 0.7, a floor of one tenth, luma at most 768); the two halves over the strength are the two
            chroma signals. Ink: luma = 896 - luma
  c40-c48   output: [1 2 1] on Y, [1 2 2 2 2 2 2 2 1] on U and V, blanking gate
  The chroma that feeds R leaves on the same output it came in on, and so does the one that feeds I, so with
  Hue and Spin at 0 a trail has the picture's colour whichever way the hardware has U and V.
  Per timing (1080p, 1080i, 720p, 576p, 576i, 480p, 480i) a small table scales what one line is worth: the Edges
  threshold, the fade, the Spin step, the Bright shift and the Spread width, so a trail covers the same share of
  the screen and a fan has the same angle on every format. Spread widths as (reach, shift): 1080p (1, 2), (2, 3),
  (2, 2), (4, 3); the others one or two entries along the list (1, 4), (1, 3), (1, 2), (2, 3), (2, 2), (4, 3),
  (4, 2).
  Controls are taken once a field in vertical blanking, each knob held until it moves 4 counts. The Spin phase
  steps once a field (twice on 24-, 25- and 30-frame timings). Generated parity-locked avid (Etalon's).

Block RAM (23 on the HD Analog line, every one no_rw_check, emulate_transparency 0)
  light line 2048 x 32 (16), strength code line 2048 x 6 (3), previous line's level 1024 x 8 (2), sync ring (1),
  display ROM (1).

Build (stock LZX flow, router1, builder seed 1, no [firmware] seed line; every config on seed 1)
  config          Fmax (routed)   LC            block RAM
  HD Analog       90.19 MHz       6172 (80 %)   23
  HD HDMI         83.26 MHz       6166          23
  HD Dual         90.19 MHz       6284          24
  HD Standalone   89.73 MHz       5999          23
  SD Analog       89.96 MHz       6300          24
  SD HDMI         90.42 MHz       6204          26
  SD Dual         90.65 MHz       6384 (83 %)   27
  SD Standalone   87.91 MHz       6116          26
  Standalone probe before the build: 3,107 LUT, 3,003 FF (sum 6,110), 1,170 carry, 23 block RAM, no
  duplicate-input carries. No restructure was needed; the first build passed.
  HD HDMI pin-skew reading at seed 1 (one route, 83.3 MHz): HSYNC +0.45 ns, data -2.27 .. -1.16. No sweep.

Verification
  Whole-number model .fanlight_work/model.py (the RTL's arithmetic, line by line). GHDL sims against it at full
  raster (decimation 1), all three channels, 0 differing pixels in every one:
    480p  defaults
    480p  every knob moved, Slanted, Ink
    480p  Bright, One colour, Spin, Threads / Spread / Reach at the top
    480p  Osc
    720p  defaults
    720p  Bright, Threads, Spread and Reach moved
    480i  (two fields) Slanted, Threads
    1080i (two fields) Slanted, Threads
    1080p (30-frame timing) Threads and Spin, 2,073,600 pixels
  Sync latency measured 52 / 52 (.sdk_switch_work/tools/measure.sh).
  Extremes: 64 corner settings and 24 random ones on three timings; the largest stored half was 11,747 (the
  store holds 16,383), no runaway at "never fades".
  Steadiness: two frames of each test scene with different camera noise (sigma 0.012 in RGB), share of pixels
  that change by more than 0.12: 0.05 %, 2.52 % and 0.02 % on the page's three scenes (the page's float sketch:
  3.1 %).
  Model renders of every control on the page's scenes: .fanlight_work/out/s_final.jpg; other timings s_v.jpg.
  Tools: .fanlight_work/look.py (model renders), steady.py, scan.py (extremes), cmp.py (sim against model),
  sim.sh, synth.sh, gen.py (the ROM).

Differences from the concept page
  - New controls, not on the page: K6 Camera, S9 Fall (Straight / Slanted), S10 Look (Glow / Ink), S11 Source.
    Every control on the page is kept (Reach, Feed, Spread, Threads, Spin, Hue, Lamp, Colour).
  - The "threads" look is kept as a real self-phase turn (the sketch's Kerr term), with the angle in
    quarter-octave steps from a stored strength code. The page's setting is about Threads 44 %.
  - Spread is one leapfrog step a line at reach 1, 2 or 4 pixels (the sketch: four small steps at reach 1). The
    default is reach 2 at 1/4, which fans at 1 pixel a line; the sketch's fan was about 2 pixels a line, and
    that is the top zone here. No soften stage (no visible difference in the model).
  - The soft ceiling is a faster fade for strong light, in three bands taken from the strength code, not a
    smooth curve.
  - Spin also works in Picture colour (the page had it for One colour only), and the bands walk down the screen
    over time; the page's stills were one frame.
  - Feed's threshold runs 1 .. 16 levels. Camera has 16 steps. Hue and Spin turn in 128 fine steps a turn.
  - The source level is boxed over 4 pixels and kept one value a pixel pair, so the finest edge that gives light
    is 2 pixels wide.
  - Size: 6,172 cells and 23 block RAMs on HD Analog.

Resolution
  Same picture on every format by construction (see Engine). Known differences: the level box is 4 pixels at 1080
  lines and 2 below; Spread's reach and the output filters are in real pixels, so the finest fringes are wider
  on the screen at SD and 720p; Bright with Spin at SD has broader colour bands; 480i is a little sparser than
  480p (a line there is worth four 1080 lines and the scale tables are whole numbers).

Not yet known (needs hardware)
  - Analog sources: Edges compares each pixel pair with the one above it. A line that sits one pixel to the side
    of the line above (line-length jitter) is a false edge along every vertical edge in the picture, so an
    analog camera may light more than the sims show. Feed is the lever; a wider level box the next one.
  - Camera noise at high Feed: the steadiness figure is from added noise of sigma 0.012; a noisier camera will
    sparkle. Feed down, or Bright.
  - Whether fine moving fringes bar on HD HDMI. The conditioning that fixed damier and wrinkle is built in
    ([1 2 1] luma, nine-tap chroma, luma at most 768).
  - Hue's direction and One colour's starting hue are right only on hardware (U/V order). Picture colours do
    not depend on it.
  - Camera at 0 % is a nearly dark screen, since the picture is the only light. If that reads as a broken
    build, raise the knob's floor.
  - HD HDMI HSYNC margin +0.45 ns at seed 1.
