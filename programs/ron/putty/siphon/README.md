# Siphon

The picture pours out of one point of the screen and disappears into another. Between the two it is bent along the lines of force of a magnet: copy follows copy, tiny at the source, large in the open, tiny again at the drain. The source shines, the drain is black.

**P12 (Pull):** from the straight picture to two whirlpools close together.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Copies | 0-100% | How many copies fit round a point: one to four |
| K2 | Flow | 0-100% | How fast the picture pours |
| K3 | Spiral | 0-100% | The lines of force wind up into spirals |
| K4 | Colour Drift | 0-100% | Every copy in its own colour; how strong, and which |
| K5 | Frames | 0-100% | The frame round every copy, none to very thick |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Direction | Onwards / Other Way | The light point gives and the dark one takes, or the other way round |
| S8 | Points | Stand Still / Circle | The two points go round each other |
| S9 | Frame Colour | White / Black | The colour of the frames |
| S10 | Copies | All Alike / Negative | Every other copy is a negative |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Pull | 0-100% | See above |

## Presets

Init, Spiral Stair, Dipole, Black Frames, Every Second, Leaning In.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
