STREAMER (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  The picture on a curtain of hanging strips. The wind turns every strip about its own middle, more towards its lower end: it grows narrow, turns
  over, shows its foil back and comes round again, and light flashes on it as it turns. The strips also swing to the side and lie over each other.
  Every line keeps its full sharpness: it is only squeezed, turned over and moved sideways.

Controls
  K1 Strips           7 to 52 strips across the picture, square law, with a hold (default 50 %)
  K2 Wind Speed       the waves of the wind run at 0.15 to 4.2 radians a second, square law (default 35 %)
  K3 Sway             the strips swing by up to 1.1 of their width and 26 units (a picture is 1,920 wide) (default 45 %)
  K4 Foil             under 2 % the back is a darker print of the picture; above it foil, the hue turns once round (default 12
                      %)
  K5 Shine            the flash where a strip stands at 43 degrees to the light (default 45 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Back             Foil / Negative: the back is coloured foil, or the picture's negative
  S8 Every Other      Alike / Turned: every other strip turns the other way and shows its back first
  S9 Held             Above / Both Ends: the strips hang from above, or are also held below
  S10 Behind          Dark / Picture: dark behind the strips, or the still picture at 42 %
  S11 Source          Video / Osc (the test sheet)
  P12 Twist           how far the wind turns them: at 100 % 1.7 turns from top to bottom, and two waves of 0.49 and 0.27 turns
                      on top (default 42 %)
  Presets: Init, Tinsel, Three Metres, Negative Back, Held Both Ends, Just a Draught

Engine (one latency in every mode: processing_delay_clks 40)
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour by groups of four pixels.
             The top line of the picture has no line before it and stays black
  strips     while a line is shown, a second pipeline works out one strip after the other for the next line: two waves for the turn and two for the sway by turns through one sine (a folded square)
             and one product, a table with the cosine and one over it, a table with the flash, then the strip's two ends
  painter    writes a strip's number over the pixels between its ends, eight pixels a clock, into a bank of two lines (8 block RAM). Even strips first, then the odd ones over them.
             The emptying of a line and up to 56 strips need 401 clocks at NTSC, 657 to 700 at 1080p
  pixels     the number of the strip on top picks three words (its middle, its place in the picture, squeeze, light, flash, back), also written by the strips' pipeline
  processor  586 of 768 words. A line needs 350 clocks at most, of 858 at NTSC

Learned here
  - Objects that overlap need no comparison at every pixel: paint their numbers into a line bank while the line before is shown, eight pixels a
    clock, and let every pixel look up the words of the number it finds. The cost does not grow with how many objects there are, only the time
    does.
  - The end of a long pipeline can have a second pair of counters that starts when the run gets there; that saved about 250 flip-flops of delay.
  - What the output's filter needs beside the first and the last pixel must be there too: a pixel counter that goes back to 0 at the right edge
    mixed a quarter of the left edge into the last column.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      97.38    5,991   28
  SD Analog      85.90    6,178   29
  HD HDMI        96.14    5,991   28
  SD HDMI        94.03    6,059   31
  HD Dual        96.20    6,107   29
  SD Dual        86.32    6,252   32
  HD Standalone  92.76    5,926   28
  SD Standalone  93.98    6,087   31
  HD HDMI pin reading: HSYNC 0.76 ns after the clock, data 2.36 ns before to 0.36 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - Odd strips always lie over even ones (sketch: which one is in front changes on the way down).
  - The rail along the top is left out.
  - The light on a strip is the same on both of its sides, less for the flash.
  - The picture's top line is black.

Checked in simulation
  Six presets beside the sketch's six looks, every control at 0 / 50 / 100 %, six sizes from 1080p to NTSC and PAL and a film strip in numbers; the
  numbers against the exact simulation of the chip, five whole pictures at five sizes: every pixel the same; the processor on the simulated chip
  against its emulator, word by word, in all presets at NTSC and two at 1080p (0 differences). Camera noise (the same moment with two different
  grains, 17 of 1,023 a pixel): 7.3 to 7.4 in the picture; averaged over 4 x 4 pixels 5.7 becomes 2.9 to 3.0. Long runs: 1,500 fields of the processor
  in the emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - The strips' edges are sharp and stand against black; the output is smoothed as in all programs of the set.
