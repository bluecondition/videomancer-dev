# Burst

A zoom blur in which each colour flies at its own speed. Red goes a short way, blue the farthest, so every bright edge of the live picture opens into a rainbow, as if the scene were bursting apart. The beams of colour are big and soft. The sharp black-and-white detail of the live picture lies on top of them, so the scene is never lost.

**P12 (Distance):** 0% = the plain, sharp picture; up to about 12% it glides into the effect; 100% = light right across the screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Colours Apart | 0-100% | How far the colours fly from each other; at 0% they stay together, a plain white zoom blur |
| K2 | Blur Detail | 0-100% | From crisp detail on top to nothing but light |
| K3 | Lights Only | 0-100% | From everything flies to only what is bright |
| K4 | Centre Wander | 0-100% | How far the middle of the burst wanders from the middle of the picture |
| K5 | Saturation | 0-100% | From soft colours to very strong ones |
| K6 | Camera | 0-100% | Camera strength; at 0% four white lights that drift about on black take the camera's place |
| S7 | Motion | Fly / Turn | The light flies straight out, or swirls round the middle |
| S8 | Keep Scene | Off / On | Where the live picture is brighter than the light it stays as it is |
| S9 | Direction | Outward / Inward | Away from the middle, or toward it |
| S10 | Picture | Normal / Negative | Light and colours turned over |
| S11 | Source | Video / Osc | The camera, or built-in moving waves |
| P12 | Distance | 0-100% | How far the light flies |

## Presets

Init, Inward, Turn, Close-up, Lamps, Lights Only, Keep The Scene, Negative.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`). The sharp detail is live; the light is one field behind it. With 480i and 576i each of the three colours is worked out every third field, so after a hard cut it takes three fields until they agree.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
