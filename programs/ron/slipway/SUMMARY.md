SLIPWAY (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Colours has 5 named settings (Own, Rainbow, Ice, Fire, Black And White) instead of numbers; it starts on Rainbow as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  At program load the firmware writes the start name as its number, not a knob position; the program takes it that way until the knob first reads a position.
  Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 88.57, SD Analog 78.96, HD HDMI 85.89, SD HDMI 75.31, HD Dual 81.35, SD Dual 91.63, HD Standalone 86.63, SD Standalone 78.35; HD HDMI HSYNC -0.86 ns. HD Analog 6669 cells, 27 block RAM.
v0.1.0 built 2026-12-23. Concept round 28, picked by Ron from one still.

What it does
  A slit-scan corridor, as at the end of the old space film. Two walls of streaked coloured light rush past on both sides of a glowing white
  seam. A slit takes one upright line of the live picture after another and draws it out along the walls. In front stands the live scene in
  false colours; its dark parts are open to the corridor, and a soft dark line cuts it out. No frame memory: the scene is the arriving
  picture, the walls are a memory of 15 lines of light.

Controls
  K1 Length      0 % endless rays and a thin seam .. 100 % short dashes and a wide one (default 40 %)
  K2 Rays        broad beams .. fine needles (default 25 %); it spreads the fan at once, without waiting for new lines
  K3 Tilt        50 % upright walls, 0 and 100 % floor and ceiling (default 50 %). A slow sway of 3 degrees is always there
  K4 Scene       how much of the picture stands in front: 0 % only its brightest lights .. 100 % all but its blackest parts (default 55 %)
  K5 Colours     1 the picture's own, 2 Rainbow, 3 Ice, 4 Fire, 5 Black and White (default 2)
  K6 Camera      camera strength (default 100 %). At 0 % a lit sphere drifts over a horizon in front of the corridor
  S7 View        Scene / Corridor: the corridor alone
  S8 Walls       Two / Four: a square tunnel
  S9 Roll        Held / Turning: once round in 18 s. Switched off it swings back upright in about a second, the shorter way
  S10 Flight     Forward / Backward: the light falls away
  S11 Source     Video / Osc. The corridor fills anew
  P12 Speed      0 % almost still, dim and deep .. 100 % a white-hot rush (default 55 %, headline)
  Presets: Init, Own Colours, Four Walls (S7, S8), Floor + Ceiling, Heat, Black and White (S8), Embers (P12 at 0), Falling Away (S8, S9, S10).

Engine (one latency in every mode: processing_delay_clks 52)
  The shell of Shonen: timing, input, Osc, columns, levels, CORDIC, small processor, output with [1 2 1] on Y, U and V and white at 767.
  Everything is measured in units of a 1080-line picture.
  place      the pixel's distance from the middle, turned and scaled, by two running sums a pixel and two a line
  angle      a CORDIC of ten decisions, 1,024 steps a radian, for the ray (256 a wall, spread by K2) and the height (64 down the screen)
  depth      1 / distance from a table indexed like a floating-point number (3 bits of octave, 5 of place) with a slope to go straight between.
             The same index gives the seam's light and the contrast of the rays
  walls      brightness: 256 rays x 16 moments, four banks of block RAM (even / odd ray, even / odd moment), so all four neighbours come at once,
             straight between them both ways. Light and colour: 64 heights x 16 moments (light 6 bits, colour 5 + 5), the same way
  flow       the depth less the clock inside its moment; when a new line moves in, every old one goes on by one while the clock falls back by one.
             The clock has 9 bits; its last two are a dither over four pixels
  heat       (brightness x gain)^2 + the seam's light, then one table: how much light, how much white. Rays and seam go from dark through colour
             to white in one law
  colours    64 steps of light in a table for wall and scene, one look a pixel: the dark line between the two hides the change
  scene      where the live light, smoothed over about seven units both ways, is above K4's level; its own colour by the sharp light; some light
             of the ray behind it falls on it
  writer     the processor. Once a field knobs, levels, clock, tilt, steps: 4,532 clocks (the shortest vertical blanking has 18,000). Then it follows
             the picture down the slit, 64 bands, and writes the next line: .62 of the slit's light and .95 of a noise that drifts; the colour x 5.5,
             softly limited; 256 rays = .55 of the line before + .45 fresh, one in 22 a needle. The line moves in only when it is complete
  Block RAM  27: brightness 8, heights 4, processor 4 (867 of 896 words, the last 128 hold the rays' state), rings 3, columns 3, depth 2, colours 2,
             heat 1.

Learned here
  - A clock with 7 bits inside a moment moved the walls 9 steps in one field and 10 in the next, which can be seen. Quarters of a step, on so many of
    every four pixels, made it even: the walls move .057 to .064 moments in every field at P12 55 %, also in the field a new line moves in.
  - Dither for a picture that is smoothed by [1 2 1]: ((x xor y), x) has the same mean over any two neighbours in a line, so nothing of it is left. A
    pattern that changes from line to line shows as rows on interlaced sources.
  - Rays get thinner than a pixel near the middle. Contrast has to fade there by the size of the pixel as well as by the distance: 30 units at 1080p,
    39 at 720p, 46 at SD, more with K2.
  - What comes from two memories by two ways has to arrive at the same pixel. In Four Walls the colour was 5 to 8 pixels ahead of the
    light: a yellow strip along the corners, nothing to see anywhere else.
  - Averages that run down the screen still hold the last field's bottom at the top. One line with the whole step cures it.
  - 1080p has lines above 1,023: a test of the line number has to take all eleven bits. Without bit 10 the first-lines rule came back at line 1,024 and
    drew a step across the picture. Shonen has the same test (shonen.vhd, s_ln(9 downto 3) = 0): not changed there, and nothing of it is to be
    seen in three of its pictures at 1080p.
  - Noise for the walls is judged by numbers against the law: mean, spread and the likeness of neighbours, along the rays and across.

How it differs from the stills on the page
  - The rays are random and the slit stands elsewhere, so colours lie in other places: Init has more violet than red, Four Walls more red and
    yellow than violet, Own Colours more green, Floor + Ceiling darker blue; the walls of Black and White are a little darker.
  - The automatic levels put the middle lights of the scene a little lower: the face of Init has more olive and less green.
  - Brightness and light in the walls have 6 bits, with a dither. No steps are left to see at 1080p.
  - Near the middle the rays fade a little further out than on the page.
  - Own Colours with Four Walls: light is held for two pixels and colour for four, so the corners have small stairs there. The other colours don't.
  - The own scene's sky has half its light; at full light its lower edge drew a hard line through the corridor.
  - Rainbow goes on by one step of its colours from left to right and from top to bottom (page: four sides, four steps).

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle: same corridor, same angles, the rays fade a little further from the middle.
  The speed is the same at 60 and 30 fields a second, a sixth slower at 50 and 25, a fifth at 24.

Checked in simulation (the real circuit after synthesis, random data where a block RAM is read while it is written)
  - all eight looks beside the approved stills at 1080p, same clip and moment, with the final program; every knob at 0 / 50 / 100 % and every
    switch; the street clip in motion; Four Walls at 1080p30, 1080p25, 1080p24, 720p60, 720p50, 1080i60, 1080i50, 480i, 576i, 480p, 576p, Floor + Ceiling
    at six of them
  - the flow (corridor alone, 720p60), the largest change from field to field against the usual one: 1.14 at P12 55 %, 1.08 backward, 1.17 at 100 %, 1.17
    with K1 at 100 % too, 1.30 at 0 % (where it is 1.5 of 1,023). No field stands out when a new line moves in
  - camera noise on a still scene, P12 at 0, 720p (mean of 1,023 / % of the picture over 16 / over 64; the camera's own noise is 11.4 / 24.6 / .001):
      Init on the man 4.8 / 8.1 / .11            Init on the faces 6.1 / 10.0 / .27
      Init with K4 at 100 % 5.5 / 8.6 / .02      Own Colours on the faces with K4 at 100 % 8.1 / 14.8 / .05
      Black and White on the kiss 5.0 / 5.7 / .02   Embers on the street 4.5 / 4.0 / .01
      the corridor alone 1.5 / .2 / .003
    Most of it is the camera's own grain in the scene. Where the scene's light lies close to K4's level the dark line breathes by 25 to 40 of 1,023
  - K1, K2, K3 and P12 turned slowly from end to end: no jumps. K4 glides
  - power-up, a cut, from black, from white, a change of source, S9 switched off: nothing stays stuck. The corridor is full after 16 fields. After
    black or white the levels need about 40 fields to find the picture
  - the first and last columns and lines: the first and last pixel of a line are a quarter darker (the output smoothing against the black outside, as in
    every program on this base); lines are clean, the seam is even on both sides
  - the first 60 lines on moving clips at 1080p, 720p and 480i: no torn line (only a hidden line of the walls is ever written, and only at a field
    start does it come in)
  - line starts that wander by a clock: the picture stays right
  - the processor in an emulator at seven rasters: places right to 35 units at the corners at most (that is a fixed error of the tilt, not a movement),
    speeds within 10 %, noise like the law's; the last band leaves 2,900 clocks at 480i

Not checked
  - HD HDMI input windows (rx_capture): there is no known good build of this program to compare with
  - long runs (more than about 130 fields) in the full simulator; the tilt's clock ran over in the emulator without a jump

Only hardware can tell
  - the camera's colours with this HD HDMI placement (Own Colours shows them). The other colours of the program could turn round with it as well
  - thick HD HDMI bars: white needles that rush at P12 100 %. The output smoothing is in and white is at 767
  - how much the dark line breathes with a real, noisy camera
  - whether the rush is as strong on a big screen as it looks on stills

Build (stock)
  8 of 8, seed 1 on every config, no fallback, no timing miss.
  config           Fmax MHz   LC     RAM
  HD Analog         83.98      6,658  27
  HD HDMI           81.82      6,648  27
  HD Dual           81.82      6,769  28
  HD Standalone     83.98      6,608  27
  SD Analog         82.47      6,808  28
  SD HDMI           85.19      6,692  30
  SD Dual           85.03      6,886  31
  SD Standalone     77.83      6,749  30
  HD Analog on other seeds: 89.90 (2), 85.65 (3).
  HD HDMI HSYNC pin skew -0.78 ns (good is above about -1.1).
