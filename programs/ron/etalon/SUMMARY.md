ETALON (programs/ron root)
v0.1.0 built 2026-12-18, not flashed. Concept round 15 ("five more down the screen"), approved by Ron on the page
2026-12-17 ("Let's do the approved ones, and also Threads"). Concept page:
https://claude.ai/artifact/7MsqeBBELLUT629FwrDewK. The first program on the complex-line engine; Fanlight and
Threads are built from this source.

What it does
  The picture is a sheet of glass of uneven thickness and the screen is the light trapped inside it. One stored
  line holds that light as two numbers a pixel, a strength and a phase. Each scan line the light takes one more
  trip through the glass: its phase turns by an amount set by the picture's brightness there, it spreads a little
  sideways, and a lamp tops it up. Where the trips stay in step (the brightness Tune picks) the light builds and
  that tone glows solid; everywhere else it beats against the lamp, in fringes whose spacing follows the
  brightness, so every shape is ringed by bands that pack tighter the further its tone is from the tuned one.
  Strength is drawn as brightness and phase as hue. There is no frame memory.

Controls
  K1 Tune       the brightness whose light stays in step (default 50 %)
  K2 Finesse    how long light stays in the glass, 20 steps: a soft two-colour picture (0 %) .. thin bright
                fringes on black (100 %); default 77 % (the lamp gives 1/64 a line at 1080p)
  K3 Spread     how far the light walks sideways each line: none, then four widths (default the middle one)
  K4 Drift      the lamp's phase turns by itself, so the colours cycle: still at 0, about once a second at 100 %
  K5 Hue        the lamp's phase: every colour moves round the wheel together
  K6 Camera     camera strength (scales Thickness; default 100 %; 0 % = one flat colour)
  S7 Colour     Colour / White
  S8 Lamp       Even / Slits (the lamp shines through a comb of slits, three times as hard: with a high Finesse
                the slits diffract into a woven carpet; with a low one they stay as vertical lines)
  S9 Glass      Bright / Dark (which end of the picture is the thick glass)
  S10 Sweep     Off / On (Tune swings slowly to and fro by itself, +- 14 %, about 17 s a cycle: the fringes run)
  S11 Source    Video / Osc (two sets of slow diagonal bands)
  P12 Thickness the glass's thickness (headline; default 30 %): broad washes of colour at 0 % .. fine fringes
                packed against every edge at 100 %
  Presets: Init, Soap Film, Two Tone, Contour Lines, White Light, Slit Lamp, Shadow Glass, Tide.

Engine (one latency in every mode: processing_delay_clks 84, measured 84 / 84)
  "cN" = N clocks after the generated avid, which is 4 clocks after data_in. ONE = 4096; angles are 12 bits a
  turn; every shift right rounds to nearest unless it says floor.
  c1-c2     the source (Osc from virtual 1080-line coordinates); black outside the line
  c3-c15    level: luma boxed over 16 pixels (8 below 1080 lines), 0 .. 876 above black (Dark: below white)
  c16-c18   angle = ((level - Tune) x thickness) >> 7 (floor), thickness 0 .. 511 = (low + span x P12) x Camera
  c16-c18   the stored line r_w (2048 x 32: R & I, 16-bit signed), one read, one write (no_rw_check)
  c19-c29   turn by the angle: quadrant swap, seven shift-and-add steps, then x (1 - 1/8 - 1/64 - 1/2048)
            (one subtraction a stage; unit strength comes back as 4096 +- 2, angle within 0.6 degrees)
  c30-c50   spread: one symmetric step at reach 1, 2 or 4 pixels and strength 1/16 or 1/8,
              I += lap(R) >> a ; R -= lap(I) >> (a - 1) ; I += lap(R) >> a        (a = 5 or 4)
            three half steps of seven clocks each; a neighbour past the line's end counts as the pixel itself
  c51-c54   soften: R += lap(R) >> 5, I += lap(I) >> 5 (reach 1)
  c55-c59   lamp: R += ((lamp - R) x gm) >> gs, gm 4 .. 7, gs 3 .. 10 (quarter-octave steps of Finesse)
  c60       store, held at 16 bits; a field's first line is the lamp itself
  c61-c71   display: strength = larger + max(smaller / 2 - larger / 8, 0); its octave (6 .. 13) and the five bits
            below the leading one address a 256 x 16 ROM (luma on a six-octave log curve, 64 .. 768, and a chroma
            scale); each half >> octave, x the scale, is one chroma signal (at most +- 408)
  c72-c80   [1 2 1] / 4 on Y; [1 2 2 2 2 2 2 2 1] / 16 on U and V as sums of two, four, eight (no running sum);
            U / V swapped at the gate; black / neutral outside the generated avid
  The lamp (its two halves for this field's Hue + Drift) is made in vertical blanking by sending 4096 (Slits:
  3 x 4096) through the same rotator. Controls are taken once a field; Tune, Finesse, Spread, Camera and Thickness
  hold until the knob moves 4 counts (one count of Tune noise would otherwise shift the fringes at the bottom of
  the screen by a fifth of a turn).
  Why the symmetric step: the plain two-part leapfrog (I += a lap R, R -= a lap I) grows by up to 1.52 a line
  when a large turn angle sits between steps, which is what whitened the float sketch at high Thickness. With
  half-strength first and last parts it is stable at every angle for strength <= 1/8 and any soften >= 1/128.
  Generated parity-locked avid (the colour is saturated everywhere).

Per timing (so the picture is the same at every format)
  1080p  thickness 24 .. 320, Finesse offset 0, Spread 1/4, 1/2, 1, 2, level box 16, slits 4 in 32
  1080i  48 .. 511, + 4 steps, Spread 1/2, 1, 2, 2, box 16, slits 4 in 32
  720p   36 .. 480, + 2, Spread 1/8 .. 1, box 8, slits 3 in 21
  576p   45 .. 511, + 4, Spread 1/16 .. 1/2, box 8, slits 2 in 12       576i  90 .. 511, + 8, Spread 1/8 .. 1
  480p   54 .. 511, + 5, Spread 1/16 .. 1/2, box 8, slits 2 in 12       480i  108 .. 511, + 9, Spread 1/8 .. 1

Verification
  Whole-number model .etalon_work/model.py (+ cx.py, the arithmetic shared with Fanlight and Threads).
  GHDL image sims at full raster against the model, Y, U and V, 0 differing pixels in every one:
    480p defaults; 720p defaults; 720p with every knob moved + Slits + Dark; 480i (NTSC) White, soft, thick;
    1080i sharp; 1080p defaults; 480p with Sweep and Drift on (field counters matched at 3 fields).
  Osc source: one 576p sim, it draws (not modelled).
  Decimated sims are not comparable: the generated avid runs to hsync when the line is shorter than the timing's
  width, so use --decimation 1.
  Steadiness (model, two noise frames of one still, 1080p): under 0.01 % of the screen changes by more than 0.12
  at defaults, at full Thickness and at full Finesse (three scenes). The 16-pixel box and the lamp's pull hold it.

Build (stock LZX flow, router1, builder seed 1, no [firmware] seed, no fallback)
  Config          Fmax (routed)   LC             EBR
  HD Analog       92.89 MHz       6,855 (89 %)   20
  HD HDMI         89.01           6,851          20
  HD Dual         78.92           6,969          21
  HD Standalone   88.46           6,865          20
  SD Analog       93.79           6,990          21
  SD HDMI         97.05           6,882          23
  SD Dual         90.88           7,059 (92 %)   24
  SD Standalone   88.53           6,993          23
  Standalone probe: 3,534 LUT, 3,690 FF, 1,738 carry, 20 EBR, no duplicate-input carries, emulate_transparency 0.
  The probe's cells barely pair (many delay-only FFs, many LUTs that feed no FF), so LUT + FF (7,224) is the
  honest predictor of LC here, not the larger of the two. No restructure was needed.
  HD HDMI pin skew (one route a seed): HSYNC is negative on every seed tried, seed 1 -0.91 ns (data -2.44 .. -1.01),
  seed 2 -0.48, 3 -1.37, 4 -0.45, 5 -1.63, 6 -0.72, 7 -2.11, 8 -0.91. Shipped on the builder's seed: negative
  readings were clean on hardware on this core (memory hdmi_tx_placement_skew, 2026-12-10), and no seed here
  reads positive. If thin coloured lines show on HD HDMI, seeds 5 (-1.63, 99.9 MHz) and 7 (-2.11) sit furthest
  from the clock edge.

Where it differs from the page
  - Spread is five settings (off and four widths), not a smooth knob, and Finesse is 20 steps.
  - No level stretch and no averaging with the line above (the sketch had both): a dim or flat scene makes
    fewer fringes until Thickness is raised or Tune moved.
  - S10 Sweep is an addition: the page's Drift (colours cycle) is K4, and Sweep moves the fringes themselves.
  - Size: about 6,900 cells and 20 block RAMs, against the page's "Tight" guess of about 4,200 and 18.

SD / 720p
  Same picture by construction (thickness, Finesse and Spread are scaled by the lines in a field). Limits:
  thickness tops out at 511, so above about 70 % of P12 the SD and 1080i timings cannot go as fine as 1080p;
  on 1080i the top Spread setting equals the one below it; interlaced SD (480i, 576i) draws about half as many,
  thicker fringes, because a field has only 240 / 288 lines.

Hardware risks (not flashed)
  - Colour: hue is the lamp's phase, so the U / V order only mirrors the wheel; K5 covers it.
  - Fringes are fine horizontal bands in saturated colour: the wide chroma filter and the [1 2 1] are in from the
    start against HD HDMI bars; Slits + high Finesse (pixel-rate texture) is the setting to test first.
  - Knob noise: the holds are 4 counts; if the bottom of the screen still shimmers with a hand off the knobs,
    widen them.
  - The first line of every field is the lamp's flat colour, one line tall.
