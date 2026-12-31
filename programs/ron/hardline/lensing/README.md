# Lensing

A checkerboard seen through a gravitational lens: an Einstein ring of arcs, an inverted image inside, video sets the cells.

**P12 (Mass):** the mass of the lens: at 0% it is a small dimple in the checkerboard, at 50% an Einstein ring half a screen high with an inverted image of the board inside, and at 100% the ring is wider than the screen is tall, the inverted image fills the frame and the arcs sweep the edges. The middle of the lens, where the cells would get too fine to draw, is a clean black disc that grows with the mass and with a finer Period.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Moves the invisible mass left and right, sliding the lens over the checkerboard, almost to the screen edge at either end. It clicks into place at the centre. |
| K2 | Y | -100–100% | Moves the invisible mass up and down. It clicks into place at the centre. |
| K3 | Period | 0–100% | Size of the checkerboard cells; turning it clockwise makes them finer and the black disc larger. |
| K4 | Shear | -100–100% | Stretches the cells into bricks one way or the other and pulls the ring out of round. The centre leaves them square. |
| K5 | Drift | -100–100% | Slides the checkerboard diagonally behind the lens so the lensed arcs stream round the ring. The centre holds it still; either side slides it one way or the other, faster toward the ends. The speed is the same in every video format. |
| K6 | Camera | 0–100% | How strongly the input picture changes the cell widths: brighter than average grows the white cells, darker shrinks them to a thin net, evenly about their middle, so the subject's silhouette appears. At 0% you see the clean figure. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the picture follows the knobs immediately. |
| S8 | Target | Checker / Stripes | Checker lenses a checkerboard; Stripes lenses plain vertical bars. |
| S9 | Lens | Normal / Negative | Normal shows the Einstein ring with an inverted image inside; Negative reverses the pull, so there is no ring and the pattern pours into a vanishing funnel. |
| S10 | Weight | Bold / Fine | Bold draws equal black and white bands; Fine draws thin lines, a lensed net. |
| S11 | Source | Video / Osc | Video sets the cells from the live input; Osc uses a slow built-in drifting wave instead. |
| P12 | Mass | 0–100% | The strength of the lens, from a small dimple to an Einstein ring wider than the screen is tall. |

## Presets

Init, Einstein Ring, Wormhole, Lensed Bands, Graph Paper, Shear Cross, Horseshoe.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
