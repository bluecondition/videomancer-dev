FUNHOUSE (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  A row of one to six bent mirrors. Every one of them pulls the picture wide in one place and narrow in another and leans it over, and the bends
  wander. Long shines follow the bends, dark lies where a mirror turns away. The mirrors can stand in gilt frames, be of coloured glass, show the
  whole picture each, or bulge in the middle. Every line keeps its full sharpness: it is only read faster, slower or backwards.

Controls
  K1 Mirrors          one to six mirrors, in equal steps, with a hold (default 40 %)
  K2 Wobble Speed     the bends wander at 0.15 to 3 radians a second, square law (default 32 %)
  K3 Curves           0.55 to 2.9 waves from top to bottom; a smaller wave 1.73 times as fine and a lean 0.62 times as fine go
                      with it (default 32 %)
  K4 Tints            under 2 % clear glass; above it every mirror has a hue of its own, 0.17 of a turn from the next one, and
                      the knob turns them all by 0.9 of a turn (default 0 %)
  K5 Sheen            the shines and the shade, none to full (default 55 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Each Shows       Its Part / All: every mirror shows its own part of the picture, or the whole of it
  S8 Every Other      Alike / Reversed: every other mirror shows left and right the other way round
  S9 Frames           Plain / Gilt: gilt frames, 26 units wide
  S10 Middle          Flat / Bulging: every mirror also bulges in the middle, more with the slider
  S11 Source          Video / Osc (the test sheet)
  P12 Bend            how much the mirrors are bent: at 100 % up to 8 times narrower or wider, and pushed sideways by up to 0.8
                      of half a mirror (default 48 %)
  Presets: Init, Hall of Mirrors, One Big Mirror, Coloured Glass, Melted, Nearly Flat

Engine (one latency in every mode: processing_delay_clks 64)
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour and a softer brightness by groups of four pixels;
             the softer one takes over where the picture is squeezed. The picture goes on mirrored beyond its ends. Its top line has no line before it and stays black
  mirrors    for every mirror and every fourth line two numbers: how much of the picture lies in its width (a power of 2 of two sines) and how far it is pushed. The processor works them out one
             knot ahead, in turns; the pipeline reads two knots of the table by turns and goes from one to the other in four steps
  light      a wide shine and a thin one, from a table, at a place that follows the bend; thin where the picture is squeezed. Shade from the distance to the middle
  frames     distance to the mirror's edge: gap, gilt moulding (a table with a carved rope), shadow beside it
  processor  955 of 1,024 words. A line needs 514 clocks, 734 at most, of 858 at NTSC

Learned here
  - Straight lines between knots belong in the pipeline, not in the processor: adding eighteen numbers on every line cost 170 words and a third of
    its time. Two knots of one table read by turns cost about 150 cells.
  - A number that is steady across a whole mirror needs no delay line to be used again later in the pipeline: hold it until the later counter gets
    to the next mirror.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      90.70    6,318   26
  SD Analog      84.88    6,495   27
  HD HDMI        88.84    6,317   26
  SD HDMI        93.55    6,367   29
  HD Dual        85.59    6,437   27
  SD Dual        89.51    6,569   30
  HD Standalone  91.99    6,235   26
  SD Standalone  89.29    6,415   29
  HD HDMI pin reading: HSYNC 1.23 ns before the clock, data 3.53 ns before to 1.78 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The six mirrors' waves are quarter turns apart (sketch: 109 degrees from one to the next).
  - The faint third shine near the right edge of a mirror is left out.
  - Coloured glass keeps three eighths of the picture's own colours under its hue.
  - The picture's top line is black.

Checked in simulation
  Six presets beside the sketch's six looks in the exact simulation; every control at 0 / 50 / 100 % and six sizes from 1080p to NTSC and PAL in
  numbers; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC and two at 1080p (0 differences); the syncs
  clock by clock. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 9.5 in the picture; averaged over 4 x 4 pixels 5.7
  becomes 4.0 to 4.1. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - The upright edges of the gilt frames and the thin shine are sharp and light.
