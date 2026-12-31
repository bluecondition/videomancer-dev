# Aura

Waves run along the shapes in the picture and bend it as they go. Glowing lines ride on them, like the height lines of a map whose hills are the bright parts.

**P12 (Strength):** how strongly the waves bend the picture and light it.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Lines | 0-100% | How many waves lie between black and white: 3 to 17 |
| K2 | Speed | 0-100% | How fast the waves run |
| K3 | Reach | 0-100% | How far a wave pulls the picture to and fro |
| K4 | Colour | 0-100% | The colour of the lines: white at 0 %, then round the colour wheel |
| K5 | Glow | 0-100% | How bright the lines and their halo are |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Other Way | Off / On | The waves run out of the light instead of into it |
| S8 | Negative Bands | Off / On | Every other half wave shows the picture as a negative |
| S9 | Colour By Height | Off / On | The lines change colour from dark to light, nearly once round the wheel |
| S10 | Lines Only | Off / On | The picture goes dark between the lines |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Strength | 0-100% | See above |

## Presets

Init, Saint, Rainbow Skin, Neon Wire, Zebra, Faint Halo.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 48 clocks (`processing_delay_clks`).
- The picture is drawn from its own last 32 rows (480 x 360 points a picture), about twice as fine as a small stored copy: any distance sideways, about 40 units (of 1,080) up or down. It stands 45 units lower than the camera's; the top edge is spread out to fill that gap.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
