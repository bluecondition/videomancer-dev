# Nave

The live picture becomes the stained glass of a church. You look at a dark stone wall with pointed windows in it. The picture is in the glass, cut into small leaded panes, each pane one colour of the scene with the live detail drawn on it. The sun stands behind the wall: shafts of the glass's own colours fall through the dusty air and lie on the floor. The dust drifts slowly, so the shafts are never quite still.

**P12 (Sun):** 0% = dusk, dim glass and faint shafts; 100% = a blazing sun, the glass burns and the shafts fill the room.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Windows | 1-5 | How many windows stand side by side: two, three, four, five or six |
| K2 | Pane Size | 0-100% | From a fine mosaic to large pieces of glass |
| K3 | Dust | 0-100% | How much dust is in the air: at 0% no shafts, only the glass and its light on the floor |
| K4 | Sun's Place | 0-100% | Which way the shafts lean, and the light on the floor with them; at 50% they fall straight down |
| K5 | Glass | Own, Blue And Red, Green And Gold, Clear | The glass; Own = the scene's own colours, Clear = clear glass without leading |
| K6 | Camera | 0-100% | Camera strength; toward 0% the panes take jewel colours of their own and the picture goes |
| S7 | Shafts Only | Off / On | The room goes dark and the shafts stand out |
| S8 | Colour | Colour / Grey | Colour, or black and white |
| S9 | Building | Building / Wall To Wall | Windows in a wall, or glass over the whole screen |
| S10 | Picture | Normal / Negative | Light and colours turned over |
| S11 | Source | Video / Osc | The camera, or a built-in moving picture of blue and gold |
| P12 | Sun | 0-100% | How strong the sun is |

## Presets

Init, Evening Sun, Deep Blue, Five Windows, Clear Glass, Wall To Wall, Shafts Only, Jewel Glass.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`). The detail in the glass is live; a pane's colour and the shafts follow the scene one field later.
- The same picture at 1080p, 1080i and 720p. SD keeps the number of windows and makes them narrower, so that they fit its 4:3 picture.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
