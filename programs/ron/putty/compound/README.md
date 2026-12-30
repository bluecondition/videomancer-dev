# Compound

The picture through the eye of a fly: rows of lenses, from four to twenty-two of them down the screen. Each lens shows its own piece of the picture, and the further the slider goes the more every one takes in, until each holds the whole picture. A wave of zooming runs over the eye all the time.

**P12 (Zoom Out):** from a picture that only shows the rims of the lenses to the whole picture in every lens.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Lenses | 0-100% | From four rows of big lenses to twenty-two rows of small ones |
| K2 | Wave | 0-100% | How much the wave of zooming that runs over the eye changes the lenses |
| K3 | Lens Curve | 0-100% | Flat glass to fisheyes |
| K4 | Beetle Colours | 0-100% | The shimmer of a beetle's back |
| K5 | Rims | 0-100% | How thick the rims are, how round the light makes the lenses, how bright their spot is |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Lens Shape | Six-Sided / Square | A honeycomb, or a wall of squares |
| S8 | Picture | Upright / Upside Down | As real lenses show it: upside down |
| S9 | Strengths | All Alike / Three | Every lens is one of three strengths, thrown together |
| S10 | Rim | Black / Silver | Dark rims or a silver net |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Zoom Out | 0-100% | See above |

## Presets

Init, Beetle, Whole Picture, Television Wall, Silver Net, First Facets.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 52 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
