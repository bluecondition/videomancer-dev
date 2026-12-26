# Millefleur

An endless garden. Flowers lie between flowers that lie between flowers, seven sizes deep, from one that is wider than the screen down to buds of a dozen pixels. The view dives into it without ever arriving: the largest flowers open in the middle and the garden behind them comes through, while new buds sprout in the gaps. Every flower is its own: petal count, petal shape, number of whorls, colours and turn all differ, and each one slowly turns.

Nothing is stored. Every pixel works out which flower it belongs to and where on that flower's petals it lies.

**P12 (Bloom):** 0% = tight buds on stems in a dark meadow; 75% = full flowers; 100% = every flower as large as its place allows, edge to edge.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Garden | Mixed, Simple, Daisy, Rose, Lotus, Dahlia, Star, Wild | Which sixteen kinds of flower grow |
| K2 | Density | 0-100% | How many of the places hold a flower, from one in six to all |
| K3 | Drift | 0-100% | How fast the view pans and turns |
| K4 | Speed | 0-100% | How fast the view dives, and how fast the flowers turn |
| K5 | Palette | Garden, Rose, Sunset, Ocean, Neon, Gold, Frost, Night | The set of colours |
| K6 | Camera | 0-100% | How much the camera lights the garden: where the camera's picture is dark the flowers close and dim |
| S7 | Mirror | Off / On | Four mirrored quarters about the middle of the screen |
| S8 | Greenery | Off / On | Leaves round the flowers, green flowers and bulbs among them, stems under them |
| S9 | Travel | In / Out | Dive in, or pull back |
| S10 | Invert | Off / On | Light and colours turned over |
| S11 | Source | Video / Osc | The camera, or built-in soft shadows that wander over the garden |
| P12 | Bloom | 0-100% | The size of the flowers |

## Presets

Init, Rose Window, Night Lotus, Dahlia Dive, Daisy Meadow, Frost Stars, Neon Wild, Camera Garden.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`).
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, with round flowers.
- The camera is used as light only; its colours are not.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
