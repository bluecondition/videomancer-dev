WHIPLASH (programs/ron/putty)
v0.1.1 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

v0.1.1 (the same day): the last pixel column took a quarter of the left edge's brightness and colour, because the pixel counter went back to 0 too
early. Nothing else changed.

What it does
  The picture cracked like a whip. The hand at its top jerks to one side, again and again, and the bend runs down the picture as a wave that swings
  and dies away. Red and blue run down at speeds of their own, the bend catches the light, and every other band of the picture can swing the other
  way. Every line keeps its full sharpness: it is only moved sideways.

Controls
  K1 Tempo            0.24 to 2.2 cracks a second, square law; each one to a side and with a strength (62 to 100 %) of its own
                      (default 58 %)
  K2 Wave Speed       the wave runs down at 0.42 to 3.2 picture heights a second, square law (default 56 %)
  K3 Ringing          1.3 to 4.8 swings a second; the swing dies away with a time of 0.19 to 0.9 s (default 50 %)
  K4 Colour Split     red runs up to 16 % slower than the rest, blue is read as far to the other side (default 45 %)
  K5 Loose End        from the same swing everywhere to 30 % at the hand and 180 % at the far end (default 30 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Hand             Above / Below: the hand holds the top or the bottom
  S8 Bands            One Strip / Crosswise: bands of 20 units, every other one the other way, a shadow along their upper edges
  S9 Follow           Cracks Only / Movement: how much moves in the picture shakes the hand at 2.7 swings a second
  S10 Shiver          Off / On: the hand trembles all the time (2.3 and 4.1 times a second)
  S11 Source          Video / Osc (the test sheet)
  P12 Crack           3 to 833 units (a picture is 1,920 wide), held back softly where the wave is too short for it (default 52
                      %)
  Presets: Init, Bullwhip, Torn Apart, Jelly, From Below, Loose Film

Engine (one latency in every mode: processing_delay_clks 32)
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour and a softer brightness by groups of four pixels.
             The top line of the picture has no line before it and stays black
  whip       the hand is a spring: two numbers turned and damped 30 times a second, a blow for every crack. Its last 128 places are kept in the processor's memory. A line lies where the hand was
             a moment ago, the further down the longer ago; between the samples runs a smooth curve (quadratic B-spline), whose slope also gives the light on the bend
  split      red (even pixels) and blue (odd ones) are read at places of their own from the softer brightness
  movement   means of 16 pixels in 30 places on 8 lines against those of two fields before (one block RAM)
  processor  956 of 1,024 words. A line needs 510 clocks, 562 at most, of 858 at NTSC

Learned here
  - A wave that runs down the picture needs no wave equation: it is the history of the hand, read at an age that grows with the distance. The knob
    for the speed only changes how fast the lines go back in time.
  - The first version kept the history at 60 samples a second and worked out red, green and blue each on its own: 1,546 words. Half as many
    samples with a smoother curve and a mirrored blue brought it to 956.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog     104.43    3,803   20
  SD Analog     112.84    3,978   21
  HD HDMI       103.00    3,807   20
  SD HDMI       102.26    3,869   23
  HD Dual       100.79    3,929   21
  SD Dual        97.68    4,069   24
  HD Standalone  97.65    3,730   20
  SD Standalone 102.26    3,893   23
  HD HDMI pin reading: HSYNC 0.86 ns after the clock, data 2.73 ns before to 1.11 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - Blue is read as far to one side as red lies to the other (sketch: a wave of its own, faster than the rest).
  - The shiver travels at the speed of the whip (sketch: at slow speeds of its own).
  - The limit for short waves is a softer curve: a little less swing in the middle of the slider, up to 30 % more at its end.
  - The bands have a shadow along their upper edge only.
  - The picture's top line is black.

Checked in simulation
  Six presets beside the sketch's six looks in the exact simulation; every control at 0 / 50 / 100 % and six sizes from 1080p to NTSC and PAL in
  numbers; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC and two at 1080p (0 differences); the syncs
  clock by clock. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 10.4 to 10.7 in the picture; averaged over 4 x 4
  pixels 5.7 becomes 4.1 to 4.3. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole
  period. Not checked: how strongly a real camera's movement shakes the hand (S9).
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - Colour Split at high settings makes many hard colour edges in motion.
