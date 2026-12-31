SHOCKWAVE (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  Blasts run out through the picture. Where a front passes, everything is thrown aside, squeezed in front of it and torn open behind it, and falls
  back into place. Four blasts are on their way at any time; where they meet they add up. Between the waves the camera's own picture stands, in full
  sharpness. Light and shade lie on the waves, and a bright line runs along every front.

Controls
  K1 Tempo            a blast goes off every 2.3 to 0.31 seconds, square law (default 45 %)
  K2 Speed            how the front runs: evenly at 0; off like a shot and then slower and slower at 100 % (default 40 %)
  K3 Width            width of the wave, 38 to 230 units (a picture is 1,080 units high); it grows on the way out (default 45 %)
  K4 Colour Fringes   how far the colours come apart in the wave; also the hue of the bright line, green over blue to violet
                      (default 45 %)
  K5 Light            light and shade on the waves, and the bright line (default 45 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Blasts           Middle / Anywhere
  S8 Shape            Round / Square
  S9 Way              Outwards / Inwards: the fronts run to the middle and pull the picture along
  S10 Aftershocks     Off / On: two smaller waves follow every front
  S11 Source          Video / Osc (the test sheet)
  P12 Force           how far everything is thrown, up to three and a half widths of the wave (default 60 %)
  Presets: Init, Blast Site, Hail, Square Bang, Implosion, Distant Thunder

Engine (one latency in every mode: processing_delay_clks 76)
  picture    stored whole at 128 x 128 points of 4 bits (a point 15 x 8.4 units), sharpened and dithered when written, straight lines between the points; colour 64 x 32 points. Where nothing
             moves the live picture stands in its place; it waits in a ring of 256 pixels in block RAM
  blasts     every pixel looks at one of the four, at its own true place: its way from the blast's middle, two squares, a square root (one block RAM, right to 1 in 4,000), how many widths from
             the front, a table with the shape of the wave (and one with the two aftershocks), times the throw, times the way from the middle again
  together   the four throws of a block of four pixels are added up, and from block to block it goes on a straight line. That comes 8 pixels late, so the counters of the place run 8 pixels ahead
  rings      what the processor says about the four blasts lies in rings of four registers that turn with the pixels: wherever the pipeline needs a blast's number, one of the four just holds it
  colours    Cr and Cb are read at other distances than the brightness, by turns on even and odd pixels
  processor  763 of 768 words. The field part needs about 8,400 clocks, a line 60

Learned here
  - Things that act on the whole picture can be seen by turns, one a pixel, and joined by straight lines every four pixels: it looks like all four
    on every pixel, at a quarter of the logic.
  - Numbers that go round in rings: a second reader further down the pipeline needs neither a delay nor a switch. With counters whose step is
    chosen once, in a register of its own, that took the program from 7,408 to 6,870 cells.
  - The delay of the live picture gave the outermost colour pair on each side the wrong one of the two colours. The pictures did not show it;
    comparing single registers of the simulated chip with the model did (tools/probe.py).
  - Exactly on the front the throw is nothing, so the sharp live picture showed there as a hairline. The curve of the bright line now also keeps
    the stored picture in.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      89.94    6,868   28
  SD Analog      91.32    7,047   29
  HD HDMI        91.89    6,867   28
  SD HDMI        94.42    6,938   31
  HD Dual        79.53    6,989   29
  SD Dual        87.65    7,134   32
  HD Standalone  91.34    6,807   28
  SD Standalone  85.19    6,957   31
  HD HDMI pin reading: HSYNC 0.75 ns before the clock, data 3.60 ns before to 1.90 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - Colour fringes are the two colour signals coming apart (sketch: red, green and blue): green and violet edges rather than red and blue ones.
  - Light and shade come from the sum of all throws, as if the light stood above on the left (sketch: worked out for every wave by itself). The
    slight shadow over a whole wave at low Light is left out.
  - The bright line has one hue; in the sketch it shifts a little where two lines cross.

Checked in simulation
  Six presets beside the sketch's looks, every control at 0 / 50 / 100 %, nine extreme settings and six sizes from 1080p to NTSC and PAL in numbers;
  the numbers against the exact simulation of the chip, seven whole pictures at 1080p, 720p, 1080i and 480p: the same but for 1 to 6 pixels in a
  thousand, on the lines where the store is being written (there a point that is read and written at once is taken from its neighbour, on purpose);
  the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Camera noise (the same moment with
  two different grains, 17 of 1,023 a pixel): 7.7 to 9.3 in the picture; averaged over 4 x 4 pixels 5.7 becomes 5.6 to 6.7. Long runs: 1,500 fields of
  the processor in the emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - How the step from the sharp live picture to the softer stored one looks at the edge of a wave when the camera is noisy.
