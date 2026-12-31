# Banner

The picture is printed on a big flag. Folds run through the cloth from the pole to its free end and grow on the way; with more wind smaller waves cross them.

**P12 (Wind):** how strong: from hardly any to a storm.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Folds | 0-100% | How many folds from the pole to the free end |
| K2 | Wind Speed | 0-100% | How fast they run |
| K3 | Slant | 0-100% | How the folds lean: to one side, upright (50 %), to the other |
| K4 | Satin | 0-100% | From linen to satin: a sharper and stronger shine |
| K5 | Depth Of Light | 0-100% | How deep light and shadow are |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Pole | Left / Right | Which end of the cloth is held |
| S8 | Sun | In Front / Behind | Light falls on the cloth, or shines through it |
| S9 | Threads | Off / On | The weave of the cloth |
| S10 | Hangs As | Flag / Curtain | A flag in the wind, or a stage curtain with deep upright folds |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Wind | 0-100% | See above |

## Presets

Init, Satin, Sun Behind, Curtain, Storm, Hardly Any Wind.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 48 clocks (`processing_delay_clks`).
- The picture is drawn from its own last 32 rows (480 x 360 points a picture), about twice as fine as a small stored copy: any distance sideways, about 40 units (of 1,080) up or down. It stands 45 units lower than the camera's; the top edge is spread out to fill that gap.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
