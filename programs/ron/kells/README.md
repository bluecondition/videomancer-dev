# Kells

A page of Celtic knotwork without an end. Broad ribbons run over and under each other and turn back in loops. Inside every ribbon runs a second knot, and inside the strands of that one a third. The slider goes from the whole page into a single ribbon: what was a fine ornament on the way becomes a page of its own.

Nothing is stored. Every pixel works out which ribbon it lies on, how far across it and how far along it, and then asks the same question again for the knot inside. The page drifts slowly, and the colours run along the ribbons.

The camera shapes the ribbons. Where the scene is bright they swell and fill with knots, where it is dark they thin out to single threads.

**P12 (Closer):** 0% = the whole page, its ribbons about 75 pixels wide; 25% = the second knot can be followed by eye; a little further on the third one appears; 100% = inside a single ribbon that is wider than the screen is tall.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Knot | Iona, Durrow, Tara, Ardagh, Lichfield, Armagh, Kells, Cashel, Skellig, Lindisfarne, Echternach, Clonmacnoise | Twelve designs: where the ribbons cross and where they turn, and how the colours run |
| K2 | Breaks | 0-100% | How many crossings are cut open into two bends: from a plain weave to nothing but loops and rings. The knot inside the ribbons breaks open with it |
| K3 | Inner Strands | Two, Four, Six, Eight | How many strands the second knot has |
| K4 | Ribbon | 0-100% | How wide the ribbons are. Wider ribbons carry slimmer strands |
| K5 | Colours | Vellum, Jewel, Gold, Peacock, Rose, Moonlight | The set of colours: six for the strands, one for the rims, one for the page |
| K6 | Camera | 0-100% | How far the scene's light swells and thins the ribbons; 0% = all ribbons the same |
| S7 | Upright | Off / On | Ribbons on the diagonal, or level and upright |
| S8 | Cloth | Off / On | The page waves like a cloth |
| S9 | Enamel | Rich / Flat | Rounded ribbons with rims and shades, or flat colours without rims |
| S10 | Colour Flow | Drift / Run | How fast the colours run along the ribbons |
| S11 | Source | Video / Osc | The camera, or built-in slow waves of light |
| P12 | Closer | 0-100% | From the whole page into a single ribbon |

## Presets

Init, Inside a Ribbon, Gold Ropes, Peacock Mat, Rings & Threads, Face in Knots. The last one uses the camera.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`).
- The same page at 1080p, 1080i and 720p. SD shows its 4:3 middle, with round rings.
- The camera is used as light only; its colours are not.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
