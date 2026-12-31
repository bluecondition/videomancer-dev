# Barley

The picture printed on a field of stalks. Each stalk carries its own narrow strip of it. Gusts run through the field: the stalks lean over, more towards their tips, lie across each other and swing back, and light runs over them where they bend. Every line keeps its full sharpness: it is only moved sideways.

**P12 (Wind):** how hard it blows.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Stalks | 0-100% | 28 thick ones to 120 thin ones |
| K2 | Wind Speed | 0-100% | How fast the gusts run through the field |
| K3 | Gust Size | 0-100% | One long swell, or many short gusts |
| K4 | Sunlight | 0-100% | White light, or light of any colour |
| K5 | Thickness | 0-100% | Thin stalks with dark between them, or thick ones that cover each other |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Field | Standing / Hanging | Stalks that stand, or strings that hang from above |
| S8 | Wind From | Left / Right | Where the wind comes from |
| S9 | Second Row | Off / On | A second row behind the first |
| S10 | Ears | Off / On | Rows of grains towards the tips |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Wind | 0-100% | See above |

## Presets

Init, Storm Coming, Bead Curtain, Seaweed, Harvest, Light Air.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Every line is drawn from the line before it, read at any place: at the camera's full sharpness and only a line late. The picture moves sideways only.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
