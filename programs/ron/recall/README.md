# Recall

The dark parts of the scene are holes, and in them stands the scene of a moment ago: smaller, as a flat shape in one colour. Its own dark parts are holes too, onto the moment before that, and so on into the depth, toward a place that wanders slowly over the screen. Every moment goes steadily back from hole to hole, changing its colour on the way, and the newest one grows out of its lights behind the live picture. What moved a moment ago is still there, a little further off.

**P12 (Opening):** 0% = almost no holes, the plain picture; 50% = the darker half of the scene is open; 100% = only the lights of the scene and of every moment are left, a string of them into the depth.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Distance | 0-100% | How much smaller each moment is than the one before it, from a little to nearly half the size |
| K2 | Twist | -100..100% | Each moment is turned against the one before it, either way; the middle is straight |
| K3 | Shading | 0-100% | From flat colour through a smooth relief (middle) to three flat steps |
| K4 | Speed | 0-100% | How often a moment is kept, and how fast the moments go back: never, up to one every 0.9 seconds |
| K5 | Colours | Spectrum, Bone, Ice, Two Inks, White | The colours the kept moments are drawn in |
| K6 | Camera | 0-100% | Camera strength; at 0% a soft ball in a ring that drifts takes the camera's place |
| S7 | Endless | Off / On | Beyond its border a moment is a hole, or it goes on mirrored and fills the screen |
| S8 | Holes | Dark / Bright | The dark parts are the holes, or the bright ones |
| S9 | Travel | Moving / Held | Held: no new moment is kept, the ones in the holes stay; the live picture and the wandering go on |
| S10 | Front | Moments / Real Picture | In front stands the live picture, or the present drawn like the moments |
| S11 | Source | Video / Osc | The camera, or built-in moving waves |
| P12 | Opening | 0-100% | How much of the scene is hole |

## Presets

Init, Two Inks, Whirl, Bones, Only Moments, Slow Light.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`). The live picture is live; the shapes in the holes are small pictures of 40 x 23 cells, kept six deep. Behind the sixth moment the oldest one is shown again.
- After power-up the holes fill with the present within a second; the real moments then take their places one by one.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle; outlines far down in the depth are coarser there.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
