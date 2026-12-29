SINKHOLE (programs/ron root)
v0.1.0 built 2026-12-29. Ron pasted in a small shader (titled "// 1998") and asked: "Can you take this shader and turn it into a
Videomancer program and apply as many variables to parameters as you can to fill up the controls on the Videomancer". The scene at Init is
the shader's; the name, which variable went to which control, their ranges, the presets and everything the shader does not have (Video,
Lit gaps, the colour band, the fading to white) are the builder's, not things Ron approved.
The shader's author and licence are not known. Shadertoy's default licence is non-commercial, share-alike. The circuit is new, but the
scene and its numbers are the shader's: find the author and ask before this goes into a release.

What it does
  A neon checkerboard on a surface of revolution, W(r) = .55 + c x 1.4 / (r^2 + .45) + .22 x ripple: a well for c below 0, a peak above.
  Each lit tile has a hue by chance, a white core, a glow beyond its edge, and the light of its depth and of the ripple's slope; one in
  twenty flickers. The camera goes round it once in 29 seconds and sways. The tiles run inward. Every five seconds a ripple runs in from
  the edge, and the surface turns over from well to peak or back in the next second and a half.

Controls (the shader's variable; ranges)
  K1 Distance     the camera's distance: 3.2 to 9.5 units (default 35 %: the shader's 4.6)
  K2 Tilt         the camera's height angle: 23 to 86 degrees, straight down into it at 100 % (default 11 %: 30 degrees). The sway fades
                  out toward 100 %
  K3 Cells        8 steps: 14 to 112 tiles round, the rings in proportion (default step 4: the shader's 56)
  K4 Flow         the rings' speed, both ways, by the square of the way from the middle; the middle is still (default +59 %: the shader's)
  K5 Colour       both ends: all hues, as in the shader. In between a band of 3/16 of the colour circle that goes round once. The first
                  build narrowed the band in 16 steps near both ends, which would hop under a ramp; now 128
  K6 Camera       Source = Video: how much of a tile is the camera's picture (default 100 %; an eighth of the neon light and a quarter of
                  its colour stay). Source = Osc: the neon's strength, white checkerboard at 0 % (the shader's saturation)
  S7 Flip         Off / On (default On): the turn-over every five seconds. Off: the surface stays as P12 has it
  S8 Ripple       Off / On (default On)
  S9 Flicker      Off / On (default On): the faulty tubes
  S10 Gaps        Dark / Lit (default Dark): the black squares, or every tile lit with a dark seam between
  S11 Source      Video / Osc (default Osc)
  P12 Depth       the shader's c: 0 % the deepest well (-1.28), 50 % flat, 100 % the highest peak (+1.1) (headline; default 11 %: -1.0).
                  With Flip on it sets how far the surface goes, and which way first
  Presets: Init, Slow Drain, Peak, From Above, Big Tiles, Ice Board (white), Camera Well, Camera Flip (Video).

Engine (one latency in every mode: processing_delay_clks 44; no frame store)
  why it can be done    the surface is round about its axis, so a scan line crosses each ring of it at a place that can be written down.
                        With den, E, G linear down the picture: R = r den, V = W E - G, x^2 = (R + V)(R - V) (scale / (Hc - W))^2. Going
                        through the rings from the middle out (a peak) or from the edge in (a well), what is nearer to the eye comes
                        first, so the visible parts are a running maximum (minimum) of x: they lie side by side, none is drawn twice
  line engine           128 rings (64 at SD), 8 clocks each, on the line before: two serial products (two bits a clock), one shifter for
                        three logarithms, x^2 as a power of two
  writer                one entry a clock into one of two line buffers, one entry for two pixels of half a line (the picture is a mirror
                        image about its middle, but for the angle's sign): u, the place between two rings (15 bits), and the angle round
                        the axis (13 bits). The angle by half-angle: tan(a / 2) = x / (R + V) in front of the axis, or its counterpart
                        with R - V behind it, in logarithms; the logarithm runs straight between two rings to a hair, the angle does not
  pixel path            place and size of a pixel in the pattern (across from the neighbouring entries, down from the other line buffer),
                        the tile, the distance to its nearest edge in pixels as a logarithm (three subtractions, no division), light by a
                        table of that distance (edge, glow), hue and flicker by a table of 256 tiles
  processor             a 16-bit accumulator machine, 507 words of 512, at most 149,000 clocks a field: camera, flip, ripple, and three
                        tables of 128 rings (height, scale, light) in two banks
  output                [1 2 1] on Y, U and V, white at 767, a generated active-video flag with the hsync parity vote, the blanking gate

Against the shader (compared as floating point pictures at four moments)
  rings lie within .04 of a tile in the picture's middle third, spokes within .01. The glow is the shader's two rings of light as one table.
  Not the same: hues, flicker and core come from tables (another random draw); beyond ring 40 the far floor is one plain colour.

Sizes and timing (stock build, default seed 1, all 8 configs)
  HD Analog      79.37 MHz  6,649 cells  27 block RAM   (needs 74.25)
  SD Analog      80.53 MHz  6,811 cells  28 block RAM   (needs 27)
  HD HDMI        80.53 MHz  6,652 cells  27 block RAM   (needs 74.25)
  SD HDMI        84.03 MHz  6,689 cells  30 block RAM   (needs 27)
  HD Dual        80.48 MHz  6,777 cells  28 block RAM   (needs 74.25)
  SD Dual        83.17 MHz  6,881 cells  31 block RAM   (needs 27)
  HD Standalone  79.99 MHz  6,555 cells  26 block RAM   (needs 74.25)
  SD Standalone  79.37 MHz  6,696 cells  29 block RAM   (needs 27)
  HD HDMI pin reading on seed 1: HSYNC 2.20 ns after the clock, data 2.14 to 0.34 ns before it.
  (The first build, before K5's band was made finer: 77.10 MHz on HD Analog, 6,619 cells.)
  No restructure, no cut.

What the picture does at other sizes
  1080p, 1080i and 720p show the same picture. SD shows the 4:3 middle of it at the same height; it is computed from every second ring,
  and the tiles in the well's bottom run together. Beyond step 6 of Cells the far tiles are finer than SD's pixels.
  At 50 and 25 Hz everything runs 5/6 as fast (by design, not simulated).

Checked (in simulation only)
  the integer model against the shader; the processor against floating point (160 random settings); the circuit against the model at 31
  settings (Init at seven timings, 24 random settings of all twelve controls, 1080p to SD): 0 pixels off with the step from line to line
  left out of a pixel's size in both. With it in, .02 to .37 % of the pixels match neither the line before nor the line after: they lie
  where the writer passes the reading beam, a few a line; at Init .0012 % differ by 64 of 1,023 or more. Every control at
  several settings, every switch, all presets, the camera on three clips, six timings, 24 stills over four seconds of motion, the
  passage from well to peak, power-up (the first field is drawn with 1080p's start values), hsync wandering by a clock, 700 fields of
  the processor for hops.
Not checked
  24 / 25 / 50 Hz, slowly crept knobs in the circuit, flicker of the finest tiles in motion, a pixel-by-pixel comparison with the shader.
Waiting for the hardware
  the hues, thick bars or thin lines on HD HDMI (light steps up to 220 of 1,023 a pixel, colour up to 270; [1 2 1] and white at 767 are
  in, the wide colour smoothing is not), how the finest tiles in the well's bottom shimmer.
Weak
  K6 does two things. Flicker is a small effect. Ripple only shows while the ring crosses the picture, two or three seconds in five.
  With Source on Video and Gaps on Dark half of the camera's picture is black; Gaps on Lit is the setting for a camera.
  The camera's picture lies flat behind the tiles, it does not bend with the surface.
