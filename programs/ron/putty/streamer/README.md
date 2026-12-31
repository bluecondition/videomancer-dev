# Streamer

The picture on a curtain of hanging strips. The wind turns every strip about its own middle, more towards its lower end: it grows narrow, turns over, shows its back and comes round again. Light flashes on it as it turns. Every line keeps its full sharpness: it is only squeezed, turned over and moved sideways.

**P12 (Twist):** how far the wind turns them.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Strips | 0-100% | Seven wide ones to fifty-two narrow ones |
| K2 | Wind Speed | 0-100% | How fast the wind turns them |
| K3 | Sway | 0-100% | They only turn, or they also swing to the side and lie over each other |
| K4 | Foil | 0-100% | The colour of the back: a darker print, then foil of every hue |
| K5 | Shine | 0-100% | The flash of light on a strip as it turns |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Back | Foil / Negative | What is on the back: coloured foil, or the picture's negative |
| S8 | Every Other | Alike / Turned | Every other strip shows its back and turns the other way |
| S9 | Held | Above / Both Ends | They hang from above, or are also held below |
| S10 | Behind | Dark / Picture | Dark behind the strips, or the still picture |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Twist | 0-100% | See above |

## Presets

Init, Tinsel, Three Metres, Negative Back, Held Both Ends, Just a Draught.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Every line is drawn from the line before it, read at any place: at the camera's full sharpness and only a line late. The picture moves sideways only.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
