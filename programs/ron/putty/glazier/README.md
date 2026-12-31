# Glazier

Patterned glass slides past in front of the picture. Eight kinds: ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy and cracked.

**P12 (Thickness):** how far the glass bends the picture.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pattern | 0-100% | Ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy, cracked: an eighth of the knob each |
| K2 | Size | 0-100% | How big the pattern is |
| K3 | Slide | 0-100% | How fast the glass moves past |
| K4 | Stain | 0-100% | The colour of the glass: clear at 0 %, then round the colour wheel |
| K5 | Light | 0-100% | How deep the shadows are and how bright the glints |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Second Pane | Off / On | Another sheet of the same glass behind it, turned, sliding the other way |
| S8 | Glass Is | Everywhere / Sliding Door | All over the picture, or a door that slides to and fro in front of it |
| S9 | Fringes | Off / On | Red is bent less, blue more |
| S10 | Turned | Straight / 45 Degrees | The pattern lies straight, or on its corner |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Thickness | 0-100% | See above |

## Presets

Init, Shattered, Rain On Window, Old Pub Door, Pyramids, Two Panes.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 68 clocks (`processing_delay_clks`).
- The picture is drawn from its own last 32 rows (480 x 360 points a picture), about twice as fine as a small stored copy: any distance sideways, about 40 units (of 1,080) up or down. It stands 45 units lower than the camera's; the top edge is spread out to fill that gap.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
