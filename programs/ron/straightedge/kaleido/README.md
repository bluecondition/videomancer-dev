# Kaleido

A kaleidoscope: crossing bars tumble in a mirror wedge, folded into a 2-16 fold mandala or a 3-mirror tiling.

**P12 (Tumble):** how much glass tumbles in the chamber: at 0% a single family of bars makes a simple black and white star, at 50% three families cross into a faceted mandala, and toward 100% the bars squeeze together into a dense crystalline pattern of small facets.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | X | -100–100% | Rosette: moves the mandala's centre left and right. Lattice: pans the tiling sideways. |
| K2 | Y | -100–100% | Rosette: moves the mandala's centre up and down. Lattice: pans the tiling vertically. |
| K3 | Scale | 0–100% | Size of the glass bars, from fine slivers to broad bands; in Lattice it also sets the size of the mirror chamber. |
| K4 | Mirrors | 2 / 4 / 6 / 8 / 12 / 16 | How many times the wedge is mirrored: a 2, 4, 6, 8, 12 or 16-fold mandala. In Lattice the six positions are six different tilings: two with square, two with triangular and two with hexagonal chambers, the second of each pair with the bars at other angles. |
| K5 | Drift | -100–100% | Tumbles the glass: the bars turn and slide and the mirrors slowly rotate. The centre position holds everything still; either side runs it in opposite directions, faster toward the ends. |
| K6 | Camera | 0–100% | How much the input picture shades the shards, block by block: dark parts deepen them, bright parts lift them, and the pattern always keeps at least half of its contrast. At 0%, or with a black input, you see the clean mandala. |
| S7 | Glide | Off / On | On: knob moves ease smoothly into place. Off: the picture follows the knobs immediately. |
| S8 | Form | Rosette / Lattice | Rosette folds the glass into a round mandala around one centre; Lattice repeats a three-mirror chamber across the whole screen as a tiling. |
| S9 | Tone | Grey / Ink | Grey shades the overlapping bars in four steps from black to white; Ink makes it pure black and white. |
| S10 | Weight | Bold / Fine | Bold draws filled bars; Fine draws only the bar edges as thin lines, a line mandala. |
| S11 | Source | Video / Osc | Video shades the shards with the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Tumble | 0–100% | How much glass is in the chamber, from a single family of bars to a dense crystalline mandala of small facets. |

## Presets

Init, Brewster, Star of Bars, Crystal, Three Mirrors, Hex Ink, Line Mandala.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- The motion runs at the same speed in every video format.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
