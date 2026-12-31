# Globule

Two to eight blobs of glass float over the picture, melt together and part again like the wax in a lava lamp. In each of them the picture stands magnified and bent; light runs round the rim, a highlight sits at the top left, and each one throws a shadow on the picture behind it.

**P12 (Size):** how big they are: from drops to blobs that fill the picture.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Blobs | 0-100% | Two to eight; the next one drifts in from the right |
| K2 | Heat | 0-100% | How fast they rise, sink and wobble |
| K3 | Bend | 0-100% | How the glass bends the picture: 0 % makes it smaller, 33 % leaves it, 100 % magnifies most |
| K4 | Glass Colour | 0-100% | 0 %: clear glass. Then once round the colour wheel |
| K5 | Shine | 0-100% | Light on the rim, the highlights and the glow at the bottom |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Blobs Are | Lenses / Mirrors | They bend what is behind them, or each one mirrors the whole picture like a ball of mercury |
| S8 | Room | Light / Dark | The picture behind them is there, or nearly dark |
| S9 | Skin | Glass / Soap | Solid glass, or thin soap bubbles with rainbow skins that bend nothing |
| S10 | Colour Fringes | Off / On | Red is bent more than blue |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Size | 0-100% | See above |

## Presets

Init, Lava Lamp, Mercury, Upside Down, Gin Fizz, Two Big Ones.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 68 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
