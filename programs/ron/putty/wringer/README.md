# Wringer

The picture wrapped round upright columns with flat sides, and wrung like a wet towel. The columns turn, and the further up or down, the further they have turned: the sides run round them like the stripes of a barber's pole. A warm lamp stands on one side, a cold one on the other. Every line keeps its full sharpness: it is only squeezed, turned over and moved sideways.

**P12 (Wring):** how far the columns are wrung.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Columns | 0-100% | One thick column to seven thin ones |
| K2 | Turn Speed | 0-100% | How fast the columns turn |
| K3 | Tight | 0-100% | Wrung evenly from top to bottom, or all of it in the middle |
| K4 | Sides | 0-100% | Two (a flat strip) to six on every column |
| K5 | Lamps | 0-100% | White light, or a warm lamp on one side and a cold one on the other |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Picture | In Strips / On Each | A column shows its own strip of the picture, or the whole picture on each side |
| S8 | Neighbours | Alike / Opposed | Every other column turns and is wrung the other way |
| S9 | Waist | Off / On | The columns grow thin where they are wrung |
| S10 | Surface | Solid / See-through | The back of the column shines through |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Wring | 0-100% | See above |

## Presets

Init, One Big Towel, Barber's Poles, Foil Strips, Wrung Dry, Six Sides.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Every line is drawn from the line before it, read at any place: at the camera's full sharpness and only a line late. The picture moves sideways only.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
