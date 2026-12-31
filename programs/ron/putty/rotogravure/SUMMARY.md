ROTOGRAVURE (programs/ron/putty)
v0.1.0 built 2026-12-30. Concept round 38 (thirty warps). Ron marked it Approve on 2026-12-30 and wrote "Build the approved and maybe".
The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under
"Differs from the sketch", are the builder's own decisions.

What it does
  The picture runs over one to eight printing cylinders that lie across the screen, one above the other. On the crown of each the paper is flat and
  near; towards the nip where two cylinders meet it is crowded, dark and further away (narrower). A long shine lies on the steel. The paper runs all
  the time.

Controls
  K1 Cylinders        1 to 8 cylinders, with a dead band; both ends reach their number (default 44 %)
  K2 Speed            0.05 to 3.9 picture heights in 10 s, square law (default 34 %)
  K3 Perspective      how much wider the view is in the nips than on the crowns, 0 to 1.2 with the slider (default 45 %)
  K4 Uneven Sizes     0 = all alike, 100 % = each edge moved by up to 0.95 of a cylinder's half height (default 45 %)
  K5 Chrome           the shine (a broad and a narrow band) and the darkness between the crowns (default 55 %)
  K6 Camera           the camera over the printed test sheet, in 16 steps (default 100 %)
  S7 Side             Outside / Hollow: the paper runs over the cylinders, or inside hollow ones
  S8 Direction        All Alike / Alternate: every other cylinder turns the other way
  S9 Gears            One Speed / Own Speeds: each cylinder at its own speed
  S10 Shift           Straight / Sideways: neighbouring cylinders slide apart sideways
  S11 Source          Video / Osc (the test sheet)
  P12 Curl            the paper goes 14 to 87 degrees round each side of a cylinder; perspective, light and shine grow with it.
                      Below 8 % it stays at 8 %, so the controls of the cylinders still act (default 66 %)
  Presets: Init, Newspaper Run, Single Drum, Corrugated, Out of Step, Rolling Flat

Engine (one latency in every mode: processing_delay_clks 28)
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points.
             Four neighbours are read at once and blended. Even and odd pixels read a quarter of a point apart, so the blend needs few levels
  processor  1,023 of 1,024 words. A field: glides, cylinder edges, centres, one division a cylinder. A line (640 clocks on average, 926 at most, of 858 at NTSC; it catches up):
             arc sine by a search in a 33-entry sine table, picture line, width, light and two shines
  pixels     one counter along the line, the store, light, shine: latency 28

Learned here
  - A processor of 2 clocks an instruction with a serial product can do an arc sine, two squares and three light sums on every line of NTSC. Each
    word it hands over must come before the next line starts: the picture's words first, the test sheet's last.
  - The processor must stand still until the first field starts. Running from power-up it can write into its own program.
  - A line that takes longer than a line is fine now and then: the next ones catch up, because the start of a line is only a flag that waits.

Sizes and speed (stock build, default seed, 8 of 8 configs)
                 MHz    cells   block RAM
  HD Analog      99.48    3,968   27
  SD Analog      96.46    4,149   28
  HD HDMI        96.14    3,974   27
  SD HDMI        91.81    4,027   30
  HD Dual        97.71    4,085   28
  SD Dual        93.37    4,232   31
  HD Standalone  83.10    3,852   27
  SD Standalone  91.63    4,022   30
  HD HDMI pin reading: HSYNC 1.31 ns after the clock, data 2.27 ns before to 1.15 ns before it (one reading, no sweep).

Timings
  The same picture at all of them; every size is a share of the picture's height.

Differs from the sketch
  - The picture comes from a store of 128 x 128 points (sketch: 160 x 90).
  - Cylinder sizes come from a fixed table (the sketch's random numbers), so they are the same every time.

Checked in simulation
  Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; the processor on the simulated
  chip against its emulator, word by word, in all presets at NTSC (0 differences); no overflow in any preset. Camera noise (the same moment with two
  different grains, 17 of 1,023 a pixel): 7.3 in the picture; averaged over 4 x 4 pixels 5.7 becomes 6.9. Long runs: 1,500 fields of the processor in
  the emulator, two presets; every phase that goes round does so at a whole period. Not checked: a full-size 1080p picture by eye.
What only the hardware can show
  - The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.
  - Whether the picture is sharp enough: it is the softest kind of warp in the set.
Weak
  - The nips are only a few lines high with eight cylinders; the picture in them is a smear (as on real rollers).
