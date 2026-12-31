# Funhouse

A row of one to six bent mirrors. Every one of them pulls the picture wide in one place and narrow in another, and leans it over; the bends wander. Light lies in long shines on them. Every line keeps its full sharpness: it is only read faster, slower or backwards.

**P12 (Bend):** how much the mirrors are bent.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Mirrors | 0-100% | One to six of them |
| K2 | Wobble Speed | 0-100% | How fast the bends wander |
| K3 | Curves | 0-100% | Half a bend from top to bottom, or three |
| K4 | Tints | 0-100% | Clear glass, or coloured glass: another colour for every mirror, the knob turns them |
| K5 | Sheen | 0-100% | Light and shade on the bends |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Each Shows | Its Part / All | Every mirror shows its own part of the picture, or the whole of it |
| S8 | Every Other | Alike / Reversed | Every other mirror shows left and right the other way round |
| S9 | Frames | Plain / Gilt | Gilt frames |
| S10 | Middle | Flat / Bulging | Every mirror also bulges in the middle |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Bend | 0-100% | See above |

## Presets

Init, Hall of Mirrors, One Big Mirror, Coloured Glass, Melted, Nearly Flat.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 64 clocks (`processing_delay_clks`).
- Every line is drawn from the line before it, read at any place: at the camera's full sharpness and only a line late. The picture moves sideways only.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
