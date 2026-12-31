# Cairo

The Cairo pentagon paving in flat greys. The slider reshapes every pentagon, squares to basketweave; video tones them.

**P12 (Form):** reshapes every pentagon in one continuous sweep: at 0% the paving is an argyle of squares turned 45 degrees, at 50% it is the classic Cairo pentagon paving, and at 100% it becomes a rectangular basketweave. Every position in between is a gap-free paving.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Slides the paving sideways along its own grid, by exactly one repeat of the pattern (two cells) over the knob's travel. Both ends show the same picture, so a ramp on X slides it for ever. |
| K2 | Y | -100–100% | The same along the paving's other grid axis. |
| K3 | Scale | 0–100% | Size of the pentagons, from a fine paving of hundreds of small tiles to a few large ones. |
| K4 | Rotate | -180–180deg | Turns the whole paving through a full circle. Both ends show the same picture. |
| K5 | Drift | -100–100% | Slides the paving diagonally while every pentagon gently breathes; the centre position holds it still, and either side moves it one way or the other, faster toward the ends. The speed is the same in every video format. |
| K6 | Camera | 0–100% | How strongly the input picture sets each pentagon's grey. At 0% you see the clean pattern; at 100% the subject reads as a mosaic of flat pentagons. A pentagon keeps its grey until the picture under it really changes, so camera grain does not make the tiles twinkle. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the pattern follows the knobs immediately. |
| S8 | Colour | Four / Two | Four gives each pentagon orientation its own grey; Two splits the paving into two families, the woven basket: one shows the picture as it is, the other in negative, so light and dark swap along every outline in the picture. |
| S9 | Tone | Grey / Ink | Grey draws flat grey pentagons; Ink makes it pure black and white, with white pentagons solid and dark ones drawn as white outlines. |
| S10 | Weight | Bold / Fine | Bold draws filled pentagons with thin black seams; Fine draws only each pentagon's outline, like a line drawing. |
| S11 | Source | Video / Osc | Video shapes the greys from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Form | 0–100% | Reshapes every pentagon, from squares turned 45 degrees through the classic Cairo paving (centre) to a rectangular basketweave. |

## Presets

Init (the power-up settings), Cairo, Basketweave, Argyle, Woodcut, Lattice, Mosaic (the smallest tiles, upright).

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
