# Sinkhole

A neon checkerboard on a surface that sinks into a well, seen from a camera that slowly circles it. A ripple runs in from the edge, and when it reaches the middle the whole surface turns inside out: the well comes up as a peak, five seconds later the peak goes down as a well. Every tile has its own neon colour and a glow round it, and a few faulty ones flicker.

**P12 (Depth):** 0% = the deepest well; 50% = a flat board; 100% = the highest peak. With Flip on it sets how far the surface goes each way.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Distance | 0-100% | The camera's distance: close above the rim to far away |
| K2 | Tilt | 0-100% | The camera's height: low over the board to straight down into it |
| K3 | Cells | 1-8 | How many tiles: 14, 28, 42 ... 112 round, and as many more rings |
| K4 | Flow | -100-100% | The rings run inward or outward; the middle is still, the ends are fast |
| K5 | Colour | 0-360° | Both ends: every hue. In between: a narrow band of hues that travels once round the colour circle |
| K6 | Camera | 0-100% | Source = Video: how much of the tiles is the camera's picture. Source = Osc: the neon colours, down to a white checkerboard at 0% |
| S7 | Flip | Off / On | The well and the peak change places every five seconds |
| S8 | Ripple | Off / On | The ring that runs in from the edge |
| S9 | Flicker | Off / On | The faulty tiles |
| S10 | Gaps | Dark / Lit | The black squares; or every tile lit, with a dark seam between them |
| S11 | Source | Video / Osc | The camera's picture in the tiles, or the neon colours alone |
| P12 | Depth | -100-100% | Well, flat board, peak |

## Presets

Init, Slow Drain, Peak, From Above, Big Tiles, Ice Board, Camera Well, Camera Flip.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`). There is no frame store: every line is worked out while the line before it is shown.
- The same picture at 1080p, 1080i and 720p. SD shows the middle of it, with tiles as wide as they are high.
- Motion is 5/6 as fast at 50 and 25 Hz.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks. The idea and the numbers of the scene come from a shader of unknown author ("// 1998"); see SUMMARY.md before releasing.
