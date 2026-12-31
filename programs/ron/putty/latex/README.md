# Latex

The picture is printed on a sheet of rubber. Up to five fingers take hold of it, pull, and let go: the sheet snaps back and trembles. Stretched rubber turns pale, squeezed rubber dark, and light from above on the left lies on the dents and bumps.

**P12 (Pull):** how far the fingers pull.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Fingers | 0-100% | One finger to five; the next one comes in little by little |
| K2 | Speed | 0-100% | How fast they pull and let go |
| K3 | Printed Grid | 0-100% | A grid printed on the sheet: none, fine, broad |
| K4 | Rubber Colour | 0-100% | 0 %: clear rubber. Then once round the colour wheel |
| K5 | Reach | 0-100% | How much of the sheet a finger takes along |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Touch | Pull / Poke | They pull the sheet along, or press into it from behind |
| S8 | Let Go | Snap / Slowly | The sheet snaps back and trembles, or goes back slowly |
| S9 | Grid Ink | White / Black | The ink of the grid and the rings |
| S10 | Stretch Rings | Off / On | A line for every step the sheet has been moved, like on a map |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Pull | 0-100% | See above |

## Presets

Init, Balloon Skin, Chewing Gum, Graph Paper, Slow Hands, All Fingers.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 76 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
