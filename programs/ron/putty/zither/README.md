# Zither

The picture strung on upright strings. A hand goes across and plucks one after the other: they swing out to both sides, cross each other and come to rest again. Whatever moves in the picture plucks the strings it is on. Every line keeps its full sharpness: a string only carries its strip of it sideways.

**P12 (Pluck):** how far the strings swing.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Strings | 0-100% | 18 thick ones to 96 thin ones |
| K2 | Tension | 0-100% | How fast they swing, and how often the hand comes by |
| K3 | Ring | 0-100% | How long a string goes on after it was plucked |
| K4 | Glow | 0-100% | A plucked string lights up: off, then the light's hue |
| K5 | Thickness | 0-100% | Wires with dark between them, or a closed curtain |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Plucked By | Hand / Movement | A hand that goes across, or only what moves in the picture |
| S8 | Fan | Off / On | The strings run together towards the bottom, as on a harp |
| S9 | Octave | Off / Up | They swing twice as fast, with a still point in the middle |
| S10 | Blur | Off / On | A swinging string leaves a blurred picture where it was |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Pluck | 0-100% | See above |

## Presets

Init, Piano Wire, Harp, Bass, Fast Passage, Barely Touched.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Every line is drawn from the line before it, read at any place: at the camera's full sharpness and only a line late. The picture moves sideways only.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
