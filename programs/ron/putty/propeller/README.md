# Propeller

A slow camera films a picture that swings on a pivot. It reads one line after the other, and by the time it gets to the next line the picture has turned on: every line shows it at another angle. The three colours are read one after the other as well, so their edges come apart.

**P12 (Swing):** from a loose tripod to a propeller: how far it turns, and how much of it while one picture is read.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Colour Lag | 0-100% | How far the colours are read after one another |
| K2 | Speed | 0-100% | How fast the picture swings |
| K3 | Centre | 0-100% | The pivot, from the left to the right |
| K4 | Zoom | 0-100% | From far to near |
| K5 | Scan Lines | 0-100% | The lines the camera reads, thin to coarse; their thickness is the brightness |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Motion | Swing / Spin | The picture swings to and fro, or spins right round |
| S8 | Read | Downwards / Sideways | The camera reads line by line, or column by column |
| S9 | Order | Through / Bow Tie | From one side to the other, or from both ends to the middle |
| S10 | Blades | Smooth / Eighteen | The angle changes with every line, or in eighteen steps |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Swing | 0-100% | See above |

## Presets

Init, Helicopter, Bow Tie, Eighteen Blades, Sideways, Loose Tripod.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 60 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
