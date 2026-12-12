# Runoff

Rain runs down the picture toward its dark side, joining into rivers; bright parts are dry ground.

**P12 (Rain):** how much rain falls, from a few thin streams to a downpour of rivers.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Shelter | 0–100% | How much the bright parts of the picture shelter: rain stops falling on them and water that reaches them dries up, so the subject stays dry. At 0% the rain falls everywhere and only the picture's tones route it. |
| K2 | Wander | 0–100% | How far the streams wander off the downhill path, from straight runs to meandering, braided streams. |
| K3 | Rivers | 0–100% | How much water a stream needs before it is drawn: a fine mesh of rivulets at 0%, only the big rivers at the top. |
| K4 | Width | 0–100% | Thin lines at 0%; turning it up draws the bigger rivers wider, up to seven cells across. |
| K5 | Flow | 0–100% | Drops running down the streams: still at 0%, a slow pulse about every two seconds at the default, faster to the top. |
| K6 | Camera | 0–100% | Camera strength: how strongly the picture's tones steer the water. At 0% you see a full-screen river network with no picture. |
| S7 | Ink | Glow / Ink | Glow draws light streams on black; Ink draws dark streams on pale paper. |
| S8 | Rule | Shelter / Seek | Shelter runs the water toward the dark side of things; Seek runs it toward the bright side. |
| S9 | Colour | White / Water | White draws the streams in grey; Water tints them cool blue, with the biggest rivers whitening. |
| S10 | Rain | Even / Shaded | Even rains the same everywhere; Shaded rains more on the dark parts of the picture and little on the bright. |
| S11 | Source | Video / Osc | Video steers the rain by the live input; Osc uses a built-in pattern of slow diagonal bands instead. |
| P12 | Rain | 0–100% | How much rain falls, from a few thin streams to a downpour of rivers. |

## Presets

Init, Downpour, Drizzle, Delta, Ink Map, Rain Shadow.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
