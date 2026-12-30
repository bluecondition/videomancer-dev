# Planetoid

The camera lifts off, looks down, and the picture bends round until it is the surface of a small world, with a glowing sky and stars. The other way round it is a tunnel, with the sky at the end.

**P12 (Lift Off):** from a hand's width above the picture to high over the world.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Copies | 0-100% | How many times the picture goes round the world, one to five (each time with its mirror image) |
| K2 | Spin | 0-100% | How fast the world turns |
| K3 | Closeness | 0-100% | From a small world far away to one that fills the screen |
| K4 | Sky | 0-100% | Colour of the sky and the glow of the horizon. At 0 a pale grey-blue |
| K5 | Height | 0-100% | How high the picture reaches up into the sky |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | View | Look Down / Look Up | The world below, or a tunnel with the sky at its end |
| S8 | Tumble | Steady / Tumble | The camera sways and rolls |
| S9 | Corkscrew | Off / On | The world is wound up like a screw |
| S10 | Sun | Day / Night Side | Daylight everywhere, or a sun that goes round |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Lift Off | 0-100% | See above |

## Presets

Init, Tunnel of Trees, Night Side, Corkscrew World, Taking Off, Two Feet Up.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 60 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
