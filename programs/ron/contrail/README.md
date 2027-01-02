# Contrail

The outline of what the camera sees now is white. Behind it stand the outlines of the last moments, each in its own colour, so that every movement draws the path it took. The scene itself stays in view, dimly, behind the lines. Turned up, the old outlines blow away to the right, and even a scene that stands still leaves a trail.

**P12 (Trail):** 0% = a single outline; 50% = the outlines of the last 0.7 seconds of a movement, side by side; 100% = the last 1.6 seconds, blown away across a quarter of the picture.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Moments | 3-8 | How many outlines there are, the white one included |
| K2 | Line Width | 0-100% | From fine lines to broad, glowing tubes |
| K3 | Outlines | 1-3 | How many levels of the picture's light get an outline in each moment |
| K4 | Dim Scene | 0-100% | How far the picture behind the lines is darkened: from three quarters of its light to black |
| K5 | Colours | Spectrum, Fire, Ice, Pink And Green, White | The colours of the trail, from young to old |
| K6 | Camera | 0-100% | Camera strength; at 0% two soft discs of light that circle each other take the camera's place |
| S7 | Scene | On / Lines Only | The picture behind the lines |
| S8 | Scene Colour | Off / On | The picture behind the lines in grey, or in its own colours |
| S9 | Fill | Off / Filled | The dark shapes inside the outlines as sheets of colour, the newest in front |
| S10 | Paper | Black / Negative | Glowing lines on black, or dark ones on white |
| S11 | Source | Video / Osc | The camera, or built-in moving light |
| P12 | Trail | 0-100% | How much time lies between the first outline and the last, and how far they blow away |

## Presets

Init, Spectrum, Sheets, Pink and Green, Ink, Camera Moves, In Colour, Ice Map.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 96 clocks (`processing_delay_clks`). The picture behind the lines is live. The white outline is one field behind it.
- The outlines are drawn from small pictures of 60 x 32 cells, smoothed: large shapes, not hairs and wrinkles. Camera noise doesn't move them.
- The time between the outlines is measured in seconds, whatever the input's rate.
- After a cut the outlines of the old scene stay in the trail until they have aged away.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, with softer lines.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
