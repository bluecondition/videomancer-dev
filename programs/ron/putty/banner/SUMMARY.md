BANNER (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  The picture is printed on a big flag. One to six folds run through the cloth from the pole to its free end and grow on the way; smaller waves cross
  them, more of them the harder it blows. The picture is stretched and squeezed with the cloth. Light from the left lies on one side of every fold and
  the other side falls into shadow; satin has short bright glints. The cloth can also hang as a stage curtain with deep upright folds, or stand
  against the sun and glow.

Controls
  K1 Folds            1.2 to 6.5 folds across the picture (curtain: half as many again) (default 40 %)
  K2 Wind Speed       how fast they run: 0.3 to 7.5 radians a second, square law (default 35 %)
  K3 Slant            how the folds lean: 0 % to the right on their way down, 50 % upright, 100 % to the left on their way down
                      (default 68 %)
  K4 Satin            how sharp and how strong the shine is: from linen, without any, to satin (default 70 %)
  K5 Depth Of Light   how deep the shadows are: 0 % almost none, 100 % black. It also makes the slopes steeper for the light
                      (default 68 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Pole             Left / Right: the end of the cloth that is held. The folds start there, small, and run away from it
  S8 Sun              In Front / Behind: light falls on the cloth, or shines through it: brighter where the cloth turns away,
                      and warmer
  S9 Threads          Off / On: the weave of the cloth, threads over and under, bent with it
  S10 Hangs As        Flag / Curtain: a flag in the wind, or a stage curtain with deep upright folds that move slowly and are as
                      big at one end as at the other
  S11 Source          Video / Osc (the test sheet)
  P12 Wind            how far the cloth stands out: the picture moves up to 20 units to the side at 0 %, up to 300 at 100 % (a
                      picture is 1,920 wide), and the more, the more small waves run through the folds (default 66 %)
  Presets: Init, Satin, Sun Behind, Curtain, Storm, Hardly Any Wind

Engine (one latency in every mode: processing_delay_clks 48)
  picture    the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened and dithered when written), straight lines between the points; colour 60 x 30 for the whole picture. A
             pixel can be fetched from any distance to the side and from about 13 rows (40 units) up or down. So the picture on the screen stands 15 rows lower than the camera's
  cloth      the sum of four waves: the big fold, its first overtone (they make it lean like a real fold), a wave that crosses it and a small one that the crossing one pushes to and fro.
             Two block RAMs hold a sine and its slope; each is read twice for every pair of pixels. An envelope makes the waves grow from the pole on
  light      the slopes of the four waves, added up the same way, are the address in a table that the processor writes: for every slope how bright the cloth is and how much it shines, from
             the sketch's own formula (one step of Newton's method an entry for the length of the normal). 96 of its 256 words are new in every field (SD: 40)
  glints     where the cross wave tilts the cloth sideways the shine goes out: the lines of light along the folds break up into short glints
  threads    from the place in the stored picture that a pixel shows, so the weave bends with the cloth
  processor  761 of 768 words. The field part needs 32,500 clocks (SD 14,200), a line about 505 of 858

Learned here
  - A sine and its slope in one word of 16 bits: the slope serves twice, for the straight line to the next entry and for the light.
  - The processor's multiplier can be one or two too low for negative numbers: an address made with a shift of a negative number missed entries.
    Count addresses, do not compute them.
  - At NTSC a line's numbers must be ready before the line before ends: after wait() only loads and stores.
  - Checking against the sketch's formula at the same phases found a slope at half its size, which the eye had taken for a matter of taste.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      97.18    5,564   28
  SD Analog     102.55    5,737   29
  HD HDMI       102.41    5,561   28
  SD HDMI        94.31    5,626   31
  HD Dual       100.22    5,684   29
  SD Dual        94.54    5,821   32
  HD Standalone  92.26    5,496   28
  SD Standalone  96.03    5,659   31
  HD HDMI pin reading: HSYNC 0.57 ns after the clock, data 2.36 ns before to 1.03 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The lamp always stands across the folds, so light and shadow are strong at every slant (sketch: a fixed lamp, folds along its direction had
    almost none).
  - The glints lie where the cross wave has its highest and lowest points; in the sketch the exact angle decides.
  - The curtain has no small waves in it and can lean too (sketch: broad weak waves, always upright).
  - The small waves run at twice the pace of the big fold (sketch: 1.9 times).
  - Up and down the picture moves up to 37 units (sketch: 48).
  - Satin works with the sun behind the cloth as well (sketch: no shine there).

Checked in simulation
  Six presets on moving clips in the exact simulation of the chip, beside the sketch's; the waves and the light against the sketch's formula at the
  same phases; every control at 0 / 50 / 100 %, twelve extreme settings and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the
  exact simulation of the chip, six whole pictures at 1080p, 720p, 1080i, 480p and NTSC: the same but for 0 to 3 pixels in a thousand, on the lines
  where the store is being written; the processor on the simulated chip against its emulator, word by word, in three settings at NTSC (0 differences).
  Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 8.9 to 11.2 in the picture; averaged over 4 x 4 pixels 5.7 becomes
  7.3 to 8.9. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - Whether the cloth's fine grain (the stored picture's dither, magnified) shows on a big screen.
  - The first 29 rows of the screen show the first 14 rows of the picture at twice their height, because the store needs a few rows before it can
    reach up and down.
