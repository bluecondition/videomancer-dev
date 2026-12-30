# Wormhole

A tunnel opens in the picture and one falls into it. Its walls are the picture, copy behind copy, and at the far end hangs the picture itself. The tunnel bends and winds; it can be round, a triangle, a square, a honeycomb cell or a star.

**P12 (Plunge):** from a porthole at the edge of the screen to a long tunnel with a tiny end.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Copies | 0-100% | How many times the picture goes round the wall, one to four (each time with its mirror image) |
| K2 | Speed | 0-100% | How fast one falls |
| K3 | Twist | 0-100% | The wall winds round like the thread of a screw |
| K4 | Shape | 0-100% | Round, triangle, square, honeycomb cell, star |
| K5 | Bend | 0-100% | How far the tunnel bends to the sides |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | End | Picture / Light | The picture hangs at the far end, or bright light comes in |
| S8 | Ribs | Off / On | Frames across the wall, every half picture |
| S9 | Rainbow | Off / On | The wall in colours that change with the depth |
| S10 | Direction | Forwards / Backwards | Falling in, or being pulled out |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Plunge | 0-100% | See above |

## Presets

Init, Square Shaft, Light at End, Starfish, Honeycomb Pipe, Porthole.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 76 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
