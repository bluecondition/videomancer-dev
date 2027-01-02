VIGIL (programs/ron/sideshow)
v0.1.1 (2027-01-02): named settings.
  K2 Iris has 6 named settings (Own, Blue, Amber, Green, Grey, Red) instead of numbers; it starts on Blue as before.
  K3 Pupil has 4 named settings (Round, Cat, Goat, Star) instead of numbers; it starts on Round as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  At program load the firmware writes the start name as its number, not a knob position; the program takes it that way until the knob first reads a position.
  [firmware] seed = 3 (was 1): on seed 1 HD Standalone missed (74.04 MHz).
  Build (stock LZX flow on core 1.0.3, seed 3, 8 of 8): MHz HD Analog 86.11, SD Analog 80.80, HD HDMI 83.69, SD HDMI 84.68, HD Dual 86.37, SD Dual 76.31, HD Standalone 78.57, SD Standalone 80.57; HD HDMI HSYNC -0.54 ns. HD Analog 7068 cells, 28 block RAM.
v0.1.0 built 2026-12-26. Concept round 33, approved by Ron from six stills ("a single giant eye fills the screen ... as crisp and high resolution
and detailed as possible"). The controls are the page's.

What it does
  One eye, 1,920 units wide (a unit = a pixel of a 1080-line picture), iris 888 units across. Everything in it is computed for every pixel at
  full resolution. It looks at the middle of whatever moves in front of the camera, in jumps of 3 to 8 fields with rests between them; the room
  is mirrored in it, live. It blinks, widens its pupil in the dark, dozes off when nothing moves and starts awake at the first movement.

Controls
  K1 Pupil Size   50 % = by the light; the knob adds to or takes from that
  K2 Iris         1 the scene's own colour made strong, 2 blue, 3 amber, 4 green, 5 grey, 6 red (default 2)
  K3 Pupil        1 round, 2 cat, 3 goat, 4 star (default 1). K2 and K3 change four knob counts past a border, so a noisy knob doesn't flicker
  K4 Nerves       veins 2 .. 26 units of width at the eye's corners, 10 at 60 % (it grows with the square of the knob); how small a movement makes it jump; a tiny jump at rest every 2.7 .. 0.6 s;
                  a blink every 3 .. 9 s at 0 %, 1.1 .. 3.3 s at 100 % (default 60 %: 1.9 .. 5.6 s)
  K5 Reflection   the room's strength in the eye; at 0 % a trace of it is left (default 55 %)
  K6 Camera       camera strength (default 100 %). At 0 % no room, only the window, and the eye looks about by itself
  S7 Shy          looks to the other side, lids x 0.8
  S8 Around It    Skin / Scene. With the skin the eye is a mirror (left and right swapped in gaze and reflection), with the scene it isn't
  S9 Gaze         Follows / Wanders (doesn't doze)
  S10 Black Eye   black white, the iris glows into it
  S11 Source      Video / Osc
  P12 Wakefulness 0 % shut with the lashes hanging, 4 % a slit, 32 % drowsy, 72 % awake, 100 % startled (default 72 %) (headline)
  Presets: Init, Startled, Dozing, In The Scene (S8), Night Creature (S10), Star, Scene Colour, Avoids You (S7).

Engine (one latency in every mode: processing_delay_clks 68)
  polar      every 16 pixels the point's angle and distance in the iris (CORDIC, 14 turns, one a clock), straight lines between
  fibres     1,024 round the iris x 4 rings, bent by two waves that run with and against the distance, four neighbours blended
  light      everything inside the eye adds up in steps of 1/50 octave (fibres, light over the radius, shade of the lids, of the mirrored lashes,
             the pupil's edge); one table turns the sum into light and into how much colour is left. Four materials: iris, half, ruff, white
  lids       both edges at 81 knots across, 24 units apart; skin is a list over the distance from the edge
  lashes     about 160 strokes above, 40 below, painted a line at a time in quarter pixels, tapered and curled; they shorten as the lid falls, turn
             over and hang. Their mirror image is painted in the same pass, a bit for every pixel, softened over 8 pixels
  room       128 x 60 cells of 4 bits, 32 x 15 of colour, read barrel shaped with four neighbours blended. A cell stays until the new value
             is clearly another
  veins      13 broad and 29 fine ones, along the fibres' waves; they grow with the distance from the iris
             and get paler as they thin out. In the white only the slow one of the two waves bends them
  wet line   8 units of light added along the lower lid, strongest at the lid, brighter at a dozen places; it uses the mirrored room's multiplier
  white      a little red toward the corners, by the light table like all colour, with a grain between the steps
  processor  1,275 of 1,280 words, four clocks an instruction: gaze, blink, lids, pupil, doze, the tables; by interrupt the numbers of each line
  RAM        processor 5, fibres 4, room 9, picture and sync ring 1, waves and outline 1, light over the radius 1, light table 1, skin 1, lids 1,
             lash records 1, line of lashes 2, sums 1 = 28

Build (stock flow, seed 1 for all eight configs)
  HD Analog 7,036 cells, 28 RAM, 83.8 MHz; HD HDMI 7,041 cells, 84.0; HD Dual 7,152 cells, 86.0; HD Standalone 7,012 cells, 84.2. SD Analog 7,185
  cells, SD HDMI 7,071, SD Dual 7,273 cells and 32 of 32 RAM, SD Standalone 7,144; all SD configs at 79 MHz or more. HD Analog on seeds 1 2 3:
  83.8 / 79.6 / 80.9. HD HDMI pin skew: HSYNC +0.5 ns.
  Nothing can be added without taking something out: SD Dual uses every block RAM.

The finishing round (after a look at 1:1): the wet line was a grey strip with a jagged edge, now light with a soft end; the veins half as wide, paler,
  without corners; no colour edges in the white; the mirrored lashes begin at the lid. Before and after: .r33_work/view/vigil_detail.png.
  The version before it: .vigil_work/vigil_before_finish.vhd and .vmprog.

Learned here
  - Within 8 pixels of the lid a painted stroke marks both the lash and its mirror image, and the lid's own line decides which one shows. Choosing
    one of the two for each stroke gave a staircase, a step for every root.
  - A glint whose width changes has a ragged edge. Keep the width, change the brightness: fall-off times brightness, in a multiplier that is idle there.
  - A tint added after the light table glows in the shade. Sent through the table's colour factor it dims with the light, and needs no adder.
  - Light added in octaves instead of multiplied: shade, vignette, fibres and glow are one sum and one table, no multipliers in the pixel's path.
  - The even pixel grain between table steps is chosen so that the output's [1 2 1] turns it into steps between the steps.
  - Straight lines between points overshoot after a jump. Where the eye looks far to the side a line begins far from where the last one ended;
    the distance wrapped and drew stripes of iris on the white. One more bit, and one clock of rest before the line begins, cured it. Only
    pictures with the gaze forced to its limits showed it.
  - GHDL's synthesis cuts an integer to the width of the signed slice it is compared with (8 bits > 159 was always true). Compare as unsigned.
  - 1 / length for very short lashes ran out of bits below 1080 lines. Twice the height and half the number gave the same picture at every size.

How it differs from the stills on the page
  - No fine creases and no pores in the skin, no soft glow round the window. (They were first in the order of things to leave out.)
  - The ruff's rim is less ragged, and the room's colours are a little weaker.
  - The star stands upright and its rays end in points; on the page it is tilted and rounder.
  - With Black Eye the iris keeps a dark rim, and its glow on the black is narrower.
  - The veins lie in other places and run in longer, calmer curves.
  - The still "Dozing" shows the eye held half shut; here it also sinks further when nothing moves.
  - One field of the mirrored room is torn where the beam meets the row being taken in, near the middle of the picture; seen only on fast movement.
    To cure it the rows of the upper half must wait until the beam has passed them: two more block RAM at the least, and SD Dual has none left.

SD and 720p
  Compared at all 15 timings: the same picture. SD shows the middle 1,440 units, so the eye's corners are outside, and its room is 4:3 (96 of 128
  columns). In interlaced SD the thin lines (wet line along the lower lid, fine veins) are dashed within a field. The finest lashes and fibres
  are thinner than a pixel at 720p and SD and look softer there.

Checked in simulation
  The six stills at 1080p 1:1 against the drawing model; every control at 0 / 50 / 100 %; gaze forced to both corners; blink field by field;
  following, shy and wandering, 300 fields each;
  a doze of 8 seconds and the first movement after it (it reacts within two fields, the lids are up after about 20); a still noisy scene for 900 fields (gaze and pupil steady, 0.03 % of the pixels change by more than 16 of 1,023 in a field); start-up (the first
  field has half of the room, then complete); a source whose lines wander by a clock.

What only the hardware can tell
  - Whether the gaze feels alive on a real, noisy camera: the threshold for movement was set on clips with added noise.
  - Colours of the irises and the skin on a real display; how strongly the reflection reads at K5 = 55 %.
  - Whether the fine fibres and lashes are calm on HD HDMI. Lashes are near black on mid grey skin, white is held at 767, and the output is
    smoothed [1 2 1] on Y, U and V.
