# Wobbulator

The picture on an old television tube, and somebody holds magnets to it. Two waves push the beam up and down and from side to side, and the lines it draws, thicker where the picture is light, show how it bends. The slider curls the whole raster from a sheet into a fan, a ring, and at last a ring in the middle of the screen.

**P12 (Curl):** from a flat sheet through a fan to a closed ring of two mirrored pictures.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Side Wave | 0-100% | How far the lines are pushed to the sides, in long S-curves |
| K2 | Speed | 0-100% | How fast the waves run |
| K3 | Upright Wave | 0-100% | How far they are pushed up and down |
| K4 | Phosphor | 0-100% | Colour of the tube. At 0 a colour tube, then once round the wheel |
| K5 | Beam Lines | 0-100% | From no lines at all, through many fine ones, to a few thick ones |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Turn | Still / Turning | The whole raster turns |
| S8 | Magnet | Off / On | A magnet wanders over the tube and drags the picture round |
| S9 | Ripple | Off / On | A second wave, three times as fine |
| S10 | Raster | Endless / Edges | The picture goes on in mirror images, or the raster ends and the dark tube shows |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Curl | 0-100% | See above |

## Presets

Init, Closed Ring, Green Tube, Two Magnets, Flower, Hum Bars.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
