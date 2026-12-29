PELAGIC (programs/ron root)
v0.1.0 built 2026-12-29. Ron: "Can we also try to make a procedural ocean program from this", with the Shadertoy shader "very fast procedural
ocean" by afl_ext, 2017-2024 (MIT License; credited in the header, the README and here). The sea, its mirror, the sun and the moving hour are the
shader's. The name, every control, the clouds, the night and its moon, the eight palettes, the camera as the sky and the presets are the
builder's, not things Ron approved. He has not seen it yet. Work dir .ocean_work.

What it does
  A sea to the horizon, seen from just above it: sixteen trains of waves of the shader's form exp(sin - 1), the large ones carry the small ones.
  The water mirrors the sky, more the flatter one looks at it; sun and moon break up in it into glitter. Osc: clouds drift over a clear sky and
  stand in the mirror. Video: the live picture is the sky, cut off by the horizon, and is mirrored (coarsely) in the waves.

Controls
  K1 Heading     the direction the waves run in, a full circle (default 0). Sun and clouds' speed stay
  K2 Hour        a full circle, shown as hours after sunrise: 0 sunrise at the left, 6 noon, 12 sunset at the right, 18 moonlit midnight (default 4.6)
  K3 View        horizon at 47 .. 35.5 .. 8 % of the height from the top, eye at 1.25 .. 2.1 .. 5.5 (default 50 %)
  K4 Speed       1/12 .. 1.06 .. 4 x the shader's (default 50 %)
  K5 Palette     Natural, Tropic, Arctic, Ember, Ultraviolet, Jade, Gold, Silver: each four hours x zenith, horizon, glow, water
  K6 Camera      Video: the camera's share in the sky and in the mirror, 36 steps. Osc: cloud cover, a clear sky at 0 % (default 100 %)
  S7 Day         Held / Passing: the hour goes on from K2 by itself, 64 s a day at Speed 50 %; back at Held it returns to K2
  S8 Glide       Off / On: at once, or an eighth of the way each field; the two circles take the short way (default On)
  S9 Sun         Small / Large: radius 117 / 234 lines of 1080
  S10 Water      Sea / Mercury: Mercury halves the water's own colour, so the mirror shows everywhere
  S11 Source     Video / Osc (default Osc)
  P12 Sea        heights .15 .. .87 .. 2.6, waves up to twice as long, small ones grow more than large ones (default 50 %) (headline)
  Presets: Init, Golden Hour, Moonlight, Storm, Ultraviolet, Quicksilver, Passing Day, Camera Horizon.

Engine (one latency in every mode: processing_delay_clks 60). Everything in lines of a 1080-line picture
  march      a scan line of water is one step of the ray's march. Where a line meets the still sea, rho = eye / slope; the height the waves had one line
             further up moves that place nearer or further, and the new height is the mean of the two. One table of heights (every second column)
             replaces the shader's 12 steps a pixel. The shift is held at rho 2047 / 128: beyond it steep waves overshoot from line to line
  columns    one every 4 pixels (1080p), straight lines between them for light and colour; 180 columns on SD
  units      four, each four waves in a column's four clocks: phase ring, shift by the height (exactly along the ray for the eight long waves,
             toward the horizon for the short ones), one 256-word table of a wave and its slope, small weights
  between    in the gap of 280 (138 on SD) clocks and while the line runs, for the next line: 1 / slope by a 25-step divider, its logarithm, and for
             each wave how far it has faded, weights x fade, phase and step. 670 clocks
  mirror     one multiplier, four products a column: where the mirrored ray points and how far that is from the sun; Fresnel table; sun, glow
  the sky    stands in 16 x 32 cells as a difference from the clear sky, written while it is drawn, read at four dithered places for the water
  colour     one formula for sky and water: own + (other - own) x share, then toward the sun's colour; Y, U, V in turns on two multipliers
  processor  1,024 words: 706 of program (it runs on into the upper half) and 305 of numbers; 46,000 / 64,000 clocks a field in turns (colour tables
             of the sky in one field, of water, clouds and glow in the other). The palettes stand in the unused part of a small table memory and
             are read between the pictures. The clock is 31 bits and everything that moves is clock x a whole number: nothing jumps when it wraps
  RAM 27     waves 4, the line's wave numbers 8, the field's 2, heights 1, sky cells 2, colour tables 3, mirror and glow 1, picture and columns on
             their way 2, processor 4

Learned here
  - The first program ran at 480i without finishing: words for tables that the picture reads wait for the gap between two lines, 78 clocks on SD, and
    the loop needed 102 a word. The last wave numbers were never written and the water was wrong at 480i only. 72 clocks a word give two words a gap.
    .ocean_work/budget.py works out the run at every timing; the worst is 480i, 52 % of the field.
  - Combs at the far waves in a storm are the march overshooting (one line high, the next low). Lower waves do not mend it, a limit on the shift does.
  - Straight lines between columns of 4 pixels do what an output filter would: the largest light step a pixel is 155 of 1,023 over the presets.
  - A height that picks a colour from 64 steps drew contours in dark water; 3 bits of dither before the steps took them out.
  - Between sunset and midnight a straight blend is brown for hours. The middle half of the night is now the midnight colour alone.
  - The sun must be fully under the horizon when it changes sides at sunset and sunrise, and its glow out: K2's two joins.

How it differs from the shader
  16 waves in all instead of 12 for the march and 36 for the slopes: less fine ripple close by. No scattering model for the sky (colours by hour), no
  tone curve. Waves keep their size when the sea is rough far off, but do not stand over the horizon: it is a straight line.

Sizes
  1080p, 1080i and 720p show the same picture. SD shows its 4:3 middle; glitter and the mirrored camera are coarser there (a column is 8 units wide), and
  480i a line of glitter is thick. At 50 and 25 Hz everything runs 5/6 as fast, at 24 Hz 4/5; 30 Hz frames count double.

Checked in simulation (the whole circuit in the fast simulator)
  - Circuit with its program against the emulated program + the integer model, pixel for pixel, 0 off at nine settings: 1080p Init and Storm; 720p
    camera with Mercury at 68 %; 1080i night, large moon, Glide on; 480p storm, low, no clouds; 480i camera with Passing at full speed, and storm, clear
    sky, Jade; 576p and 576i with knobs at their ends. Latency 60 in all of them.
  - Each count of K1, K2, K3, P12, K6 at three to nine places (model, before the storm was made larger): both circles close; one small step out of
    line, P12 from 30.0 to 30.1 % (mean 3.9 of 703 against 0.8 beside it, where the calm sea's weights change their scale), under a field's own motion (9).
  - Power-up at 480i, 720p, 1080p: the first field has the wrong size's horizon (except 1080p), from the second on the picture is right.
  - Camera with fresh noise on a held frame, sea nearly still: the sky changes by 6.9 of 1,023 a field as the input does, the water by 2.2 (1.0 without).
  - By eye, from the model: every palette at ten hours, every knob in five steps, the switches, six kinds of footage, six sizes, a day in twelve moments.

Not checked
  - switches in combination beyond those above; 24 / 25 / 50 Hz; several minutes of running; the camera moving in front of the mirror as a film.

Only hardware can tell
  - the hue; bars or thin lines on HD HDMI; whether the glitter twinkles too hard; how the camera reads as a sky.

Weak
  - K6 does two things (camera, clouds). Sun and clouds do not turn with Heading. In Mercury the mirrored clouds are soft blocks close by. In a storm the
    short waves can cross into a net on the near side of a large one. In Video only the part of the camera above the horizon is seen: View at 0 % shows
    the upper 47 % of it.

Build (stock)
  8 of 8, no timing miss, default seed on all configs. One build. No restructure.
  config           Fmax MHz   LC     RAM
  HD Analog         83.74      5,889  27
  HD HDMI           85.85      5,893  27
  HD Dual           83.93      6,011  28
  HD Standalone     93.55      5,820  27
  SD Analog         84.13      6,044  28
  SD HDMI           84.33      5,932  30
  SD Dual           77.43      6,116  31
  SD Standalone     85.81      5,948  30
  HD HDMI pin reading on seed 1 (.r31_work/tools/hs.sh): "hs-clk +0.71 data -2.33..-0.84": HSYNC 0.71 ns after the clock.
  Deliverable: out/rev_b/ron/pelagic.vmprog (592,559 bytes, 02:48 on 12-29).
  About 1,100 logic cells are free under the gate of 7,000; block RAM is full (SD Dual has one left); the processor has 13 words left.
  To change it: .ocean_work/prog.py (the program and palettes), pelagic_t.vhd (the circuit), gen.py prog/pelagic real, mktoml.py, cmpr.py to compare.
