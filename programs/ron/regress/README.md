# Regress

Behind your camera picture is the picture, again and again. The dark parts of the scene are holes. Through them you see the scene once more, smaller, turned a little and in another colour, and through its holes again, up to twelve deep, like paper scenery that goes on for ever. All of it travels slowly into the depth, toward a place that wanders over the screen. The live picture stands in front, in its own colours.

**P12 (Opening):** 0% = nearly nothing is open, the plain scene; 50% = the dark half of the picture opens; 100% = nearly all of it is hole and only the brightest parts float in space.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Distance | 0-100% | From copies close together to copies far apart |
| K2 | Twist | -100 to 100% | How much every copy is turned against the one before it, and which way; in the middle they stand straight |
| K3 | Shading | 0-100% | From flat colours over a smooth relief (50%) to three flat steps (100%) |
| K4 | Speed | 0-100% | How fast the copies travel; at 0% everything stands still |
| K5 | Colours | Spectrum, Bone, Ice, Two Inks, White | The colours the copies are drawn in |
| K6 | Camera | 0-100% | Camera strength; at 0% a soft ball in a ring that drifts takes the camera's place |
| S7 | Endless | Off / On | Copies end at their borders with black around them, or go on mirrored without end |
| S8 | Holes | Dark / Bright | Which parts of the scene are open |
| S9 | Travel | Moving / Held | Stops the travel where it is |
| S10 | Front | Copies / Real Picture | What stands in front: a coloured copy, or the live picture |
| S11 | Source | Video / Osc | The camera, or built-in moving lights |
| P12 | Opening | 0-100% | How much of the scene is hole |

## Presets

Init, Lit Side, Two Inks, Cold, Bones, Only Copies, White Masks, Whirl.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`). The picture in front is live. The copies follow one field later.
- The copies are drawn from a soft map of the scene's light, so small detail is gone in them and their outlines are smooth. Camera noise does not move them.
- How bright and dark the scene is as a whole is measured all the time: after a cut to a much brighter or darker scene the openings settle within about a second.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, with slightly coarser outlines far down in the depth.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
