# Shockwave

Blasts run out through the picture. Where a front passes, everything is thrown aside, squeezed in front of it and torn open behind it, and falls back into place. Four blasts are on their way at any time; where they meet they add up.

**P12 (Force):** how far everything is thrown aside.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Tempo | 0-100% | How often there is a blast: one in two seconds to three a second |
| K2 | Speed | 0-100% | How the front runs: evenly, or off like a shot and then slower and slower |
| K3 | Width | 0-100% | The width of the wave, a thin ring to half the picture |
| K4 | Colour Fringes | 0-100% | How far the colours come apart in the wave |
| K5 | Light | 0-100% | Light and shade on the wave, and a bright line along the front |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Blasts | Middle / Anywhere | All in the middle of the picture, or each one somewhere else |
| S8 | Shape | Round / Square | Round waves or square ones |
| S9 | Way | Outwards / Inwards | The front runs out, or in to the middle |
| S10 | Aftershocks | Off / On | Two smaller waves follow every front |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Force | 0-100% | See above |

## Presets

Init, Blast Site, Hail, Square Bang, Implosion, Distant Thunder.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 76 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
