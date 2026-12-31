# Safecracker

The picture is cut into rings like the dials of a safe. Every ring turns to a stop of its own, clicks into place, waits and goes on to the next. With Solves Itself they all come home from time to time and the picture is whole for a moment. The edges of the rings are bevelled metal, and they can carry a scale.

**P12 (Scramble):** how far the rings turn: from a hair to all the way round.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Rings | 0-100% | How many rings, three to twenty-four |
| K2 | Speed | 0-100% | How often a ring moves on |
| K3 | Click | 0-100% | From rings that glide all the time to rings that snap to their stop and tremble |
| K4 | Tint | 0-100% | Every other ring in a colour |
| K5 | Metal Edge | 0-100% | The bevel of the rings and its light, thin to broad |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Lock | Scrambled / Solves Itself | The rings stay out of place, or all come home from time to time |
| S8 | Motion | Own Stops / Swing | Every ring to stops of its own, or neighbours swing against each other |
| S9 | Dial Marks | Off / On | A scale on every ring |
| S10 | Shape | Rings / One Spiral | Separate rings, or one long spiral like a clock spring |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Scramble | 0-100% | See above |

## Presets

Init, Combination, Vinyl, Clock Spring, Bank Vault, One Click Off.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 72 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
