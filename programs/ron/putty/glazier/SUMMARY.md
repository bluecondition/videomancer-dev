GLAZIER (programs/ron/putty)
v0.1.0 built 2026-12-31. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  A sheet of patterned glass slides past in front of the picture. There are eight kinds of glass: ribbed, hammered, pyramids, bullseyes, raindrops,
  basket weave, wavy and cracked. Every rib, dimple, drop or shard bends the piece of picture behind it, throws a shadow and catches a small bright
  spot of light. The glass can be stained, a second sheet can slide past behind the first, and the whole thing can be a door that slides to and fro in
  front of the untouched picture.

Controls
  K1 Pattern          eight kinds, an eighth of the knob each, in this order: ribbed, hammered, pyramids, bullseye, raindrops,
                      basket weave, wavy, cracked (default 5 %)
  K2 Size             how big the pattern is: a rib 44 to 206 units wide, a shard 88 to 412, a bullseye 167 to 786 (a picture is
                      1,080 units high) (default 45 %)
  K3 Slide            how fast the glass slides: 6 to 266 units a second, square law (default 30 %)
  K4 Stain            clear glass below 3 %, then once round the colour wheel: red, yellow, green, cyan, blue, magenta, red.
                      Every shard, pyramid and bullseye has a hue of its own near the knob's (default 0 %)
  K5 Light            how deep the shadows are and how bright the glints; also how strong the white line of a crack is (default
                      45 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Second Pane      Off / On: another sheet of the same glass behind it, turned by 24 degrees, sliding the other way at 0.6 of
                      the pace. (Raindrops: the small drops lie on it, and bend what the big ones show)
  S8 Glass Is         Everywhere / Sliding Door: the glass covers the picture, or it is a door with a wooden frame, 1,024 units
                      wide, that slides to and fro in front of it
  S9 Fringes          Off / On: red is bent half as far, blue half as far again, so every bend gets coloured edges
  S10 Turned          Straight / 45 Degrees: the pattern lies straight, or on its corner
  S11 Source          Video / Osc (the test sheet)
  P12 Thickness       how thick the glass is, so how far it bends the picture: the bend grows a little faster than the slider
                      and also with the size of the pattern (default 34 %)
  Presets: Init, Shattered, Rain On Window, Old Pub Door, Pyramids, Two Panes

Engine (one latency in every mode: processing_delay_clks 68)
  picture    the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened and dithered when written), straight lines between the points; colour 60 x 30 for the whole picture. A
             pixel is fetched from up to 1,024 units to the side and 37 units up or down. So the picture on the screen stands 15 rows lower than the camera's
  points     dimples, drops and shards belong to 16 scattered points. A map of 32 x 32 places names the two points that can be the nearest there; the pixel measures the way to both,
             squares it and takes the nearer one. Where both are equally far lies a crack. The other patterns have their point in the middle of every cell
  slope      how steep the glass is = the way to the point times a factor that depends on the squared distance: one table of 256 words (straight lines between them) with a part for ribs,
             dimples, bullseyes, big and middle drops and waves. No root and no division anywhere. Pyramids and shards have a fixed slope for each face
  panes      with a second pane (and always with drops and waves) two pixels side by side look at two layers, and their slopes are added
  light      shadow from the slope along the lamp's direction, a small bright spot where the slope is the lamp's mirror angle; the lamp swings slowly. The stain is a small colour wheel
  processor  760 of 768 words. The field part needs 1,600 clocks, a line about 390 of 858

Learned here
  - The nearest of many scattered points costs two distances a pixel when a small map names the two that matter. 0.18 % of the pixels take the
    wrong one, all of them where three cracks meet.
  - Round glass needs no root: slope = way to the middle x F(distance squared), and F comes from a table.
  - Two layers on alternate pixels, with their slopes added, look like two layers: glass bends the picture smoothly enough.
  - A place with one fraction bit where the store wanted two showed the picture at twice its size with a dark first column. The store's function
    now refuses it.
  - The processor's compiler took == for >=. That gave the second pane half its size here, and SD the wrong widths in Latex (put right in its
    v0.1.1).

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      86.36    6,911   28
  SD Analog      87.37    7,077   29
  HD HDMI        84.69    6,892   28
  SD HDMI        77.78    6,967   31
  HD Dual        90.16    7,012   29
  SD Dual        86.93    7,165   32
  HD Standalone  81.36    6,836   28
  SD Standalone  86.82    7,002   31
  HD HDMI pin reading: HSYNC 0.59 ns before the clock, data 4.12 ns before to 2.32 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - Dimples, drops and shards repeat after four cells (sketch: never).
  - Raindrops come in three sizes on two layers (sketch: any size).
  - Wavy glass is two crossing waves that wind to and fro (sketch: random hills). With a second pane both bend the picture sideways only.
  - The second pane is turned by 24 degrees and 0.8 as strong (sketch: 31 degrees, 0.7).
  - Up and down the picture moves up to 37 units (sketch: 48).
  - The door is 1,024 units wide (sketch: 960). In SD it covers more of the picture, because that is only 1,440 units wide.
  - Sixteen hues, mixed by neighbouring pixels (sketch: any hue). A bullseye has one hue all over.
  - Shadows never go below a quarter of the picture's brightness; the lamp swings less far.
  - At some places where three cracks meet a small chip of the line is missing.

Checked in simulation
  Six presets on moving clips in the exact simulation of the chip, beside the sketch's; every control at 0 / 50 / 100 %, sixteen extreme settings (all
  eight patterns at full thickness, smallest and largest size, all switches) and six sizes from 1080p to NTSC and PAL in numbers; the numbers against
  the exact simulation of the chip, seven whole pictures at 1080p, 720p, 1080i, 480p and NTSC: the same but for 0 to 3 pixels in a thousand; the
  processor on the simulated chip against its emulator, word by word, in all six presets at NTSC (0 differences). Camera noise (the same moment with
  two different grains, 17 of 1,023 a pixel): 7.7 to 8.5 in the picture; averaged over 4 x 4 pixels 5.7 becomes 5.7 to 6.9. Long runs: 1,500 fields of
  the processor in the emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - Raindrops, bullseyes and cracks have hard edges, one pixel wide; whether they shimmer while the glass slides slowly.
  - The first 29 rows of the screen show the first 14 rows of the picture at twice their height, because the store needs a few rows before it can
    reach up and down.
