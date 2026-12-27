# Millefleur

An endless garden. Flowers lie between flowers that lie between flowers, seven sizes deep, from one three quarters as tall as the screen down to buds of a dozen pixels. Every flower is cut out along its own petals: between its petals you see the flower behind it, and behind that one the stems and the dark ground. The view dives into the garden without ever arriving: the largest flowers draw back and the garden behind them comes through, while new buds sprout in the gaps. Every flower is its own: petal count, petal shape, number of whorls, colours and turn all differ, and with Spin on each one slowly turns.

Nothing is stored. Every pixel works out which flowers reach it and where on their petals it lies.

**P12 (Bloom):** 0% = small flowers on stems in a dark meadow; 65% = a full garden; 100% = every flower as large as its place allows, one over the other.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Garden | Mixed, Simple, Daisy, Rose, Lotus, Dahlia, Star, Wild | Which sixteen kinds of flower grow |
| K2 | Density | 0-100% | How many of the places hold a flower, from one in six to all |
| K3 | Drift | 0-100% | How fast the view pans and turns |
| K4 | Speed | 0-100% | How fast the view dives, and how fast the flowers spin |
| K5 | Palette | Garden, Rose, Sunset, Ocean, Neon, Gold, Frost, Night | The set of colours |
| K6 | Camera | 0-100% | How much the camera (or the built-in light) lights the garden: the flowers shine where the camera's picture is bright and dim where it is dark |
| S7 | Spin | Off / On | Every flower turns about its own middle, or stands still |
| S8 | Greenery | Off / On | Green tips between the outer petals, green plants among the flowers, stems under them |
| S9 | Travel | In / Out | Dive in, or pull back |
| S10 | Invert | Off / On | Light and colours turned over |
| S11 | Source | Video / Osc | The camera, or a built-in light: shade that wanders over the garden and falls on whole flowers, never across one |
| P12 | Bloom | 0-100% | The size of the flowers |

## Presets

Init, Rose Window, Night Lotus, Dahlia Dive, Daisy Meadow, Frost Stars, Neon Wild, Camera Garden.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, with round flowers.
- The camera is used as light only; its colours are not.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
