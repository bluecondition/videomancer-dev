# Orbifold

An iterated ring fractal: rosette and flower-of-life rings in 8 shapes nested across up to 6 scales, with a seamless endless zoom, an orbit-and-pulse animation that ripples down the scales, and a video halftone that fattens the rings where the picture is bright. The rings can also take the camera's own colours.

**P12 (Animate):** Each scale orbits around its cell while the ring radius pulses, rippling down through the levels. 100% = half-cell swing, rings collapse and swell.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Shape | Circle / Square / Diamond / Octagon / Star / Sparkle / Cross / Mixed | Ring shape at every level |
| K2 | Radius | 0–100% | Ring radius within each cell; at 100% only the corners of the cells still catch a piece of the ring |
| K3 | Thickness | 0–100% | Ring line thickness (never thinner than a clean hairline) |
| K4 | Depth | 1 / 2 / 3 / 4 / 5 / 6 | How many nested scales are drawn; rings smaller than about 8 pixels dim away |
| K5 | Scale | 0–100% | Cell size, over 3 octaves (up = bigger) |
| K6 | Zoom | -100–100% | Endless zoom drift; centre still, right zooms in; the same speed in every video format |
| S7 | Centres | Corners / Middles | Rings centred on cell corners (fish scales) or middles (rosettes) |
| S8 | Fill | Rings / Discs | Outline rings or filled discs |
| S9 | Video | Off / Weight | Input brightness fattens the rings (halftone) |
| S10 | Overlap | Stack / XOR | Overlapping levels stack or cancel |
| S11 | Palette | Rainbow / Camera | Rainbow, or every ring in the colour the camera has at that spot, made stronger |
| P12 | Animate | 0–100% | Orbit and radius pulse rippling down the scales |

## Presets

- **Rosette Wall:** a still wall of nested rings.
- **Infinite Zoom:** fish scales, zooming in without end.
- **Polka Bloom:** dots that grow where the camera is bright.
- **Camera Lace:** the camera picture woven from fine rings in its own colours.
- **Halftone:** rainbow rings that fatten with the camera's light.
- **Tile Works:** nested squares.
- **Star Garden:** stars and crosses.
- **Climax:** big discs and stars cutting through each other, full animation, fast zoom, camera on.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
