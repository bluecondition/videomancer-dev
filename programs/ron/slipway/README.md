# Slipway

A corridor of light, as at the end of the old space film. Two walls of streaked colour rush past on both sides of a glowing white seam, and the light is your own picture: a slit takes one upright line of it after another and draws it out along the walls. In front stands the live scene in false colours. Its dark parts are open to the corridor, cut out by a soft dark line.

**P12 (Speed):** 0% = embers, almost still, dim and deep; 55% = an even rush; 100% = white-hot, with streaks that shoot past.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Length | 0-100% | From endless rays and a thin seam to short dashes and a wide seam |
| K2 | Rays | 0-100% | From broad beams to fine needles |
| K3 | Tilt | 0-100% | Turns the corridor: in the middle the walls stand upright, at both ends they are floor and ceiling |
| K4 | Scene | 0-100% | How much of the picture stands in front: at 0% only its brightest lights, at 100% all but its blackest parts |
| K5 | Colours | Own, Rainbow, Ice, Fire, Black And White | The colours of the walls; Own = the picture's own |
| K6 | Camera | 0-100% | Camera strength; at 0% a lit sphere that drifts over a horizon takes the camera's place |
| S7 | View | Scene / Corridor | The scene in front, or the corridor alone |
| S8 | Walls | Two / Four | Two walls and a seam, or a square tunnel with four |
| S9 | Roll | Held / Turning | The corridor turns round slowly, once in 18 seconds; switched off, it swings back |
| S10 | Flight | Forward / Backward | The light rushes toward you, or falls away |
| S11 | Source | Video / Osc | The camera, or built-in moving colours |
| P12 | Speed | 0-100% | How fast and how hot |

## Presets

Init, Own Colours, Four Walls, Floor + Ceiling, Heat, Black and White, Embers, Falling Away.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 52 clocks (`processing_delay_clks`). The scene in front is live. The walls show what the slit has seen, from about a second (Speed at 100%) to twenty seconds (at 0%) back.
- The slit wanders slowly across the picture, there and back. Colourful pictures and strong light and dark give the liveliest walls; over a plain wall the program adds variation of its own.
- After power-up, and after a change of source, the corridor needs a quarter of a second to fill.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
