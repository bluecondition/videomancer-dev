# Ardabil

A knotted silk carpet that fills the screen. One rule makes all of it: a rectangle with four border colours gets a cross through its middle, the colour of the cross is the sum of the four borders plus a number, counted round a ring of colours, and the four quarters are rectangles again. From three or four numbers comes a whole Persian carpet, down to the single knot of silk.

Nothing is stored. Every row of knots is worked out anew while the row above it is on the screen, and a slow shine travels over the pile.

The camera bends the rule. The picture is cut into blocks of eight by eight knots, and the brightness of the scene in a block is added to its number: the carpet is knotted differently where the scene is bright, and the scene lights the silk.

**P12 (Depth):** 0% = one bold cross in four quarters; on the way up finer and finer crosses fade in; 100% = down to the single knot.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Rule | 0-100% | The number that is added at every cross: another carpet at every step |
| K2 | Colours | 3-16 | How many colours the ring has |
| K3 | Drift | 0-100% | A number that is added once more at every depth: the pattern changes as it gets finer |
| K4 | Knot Size | 0-100% | The size of a knot; larger knots make a simpler carpet with single knots you can count |
| K5 | Palette | Ardabil, Indigo, Garden, Night, Neon, Peacock | The set of colours |
| K6 | Camera | 0-100% | How much the scene changes the knots and lights the silk |
| S7 | Borders | One / Four | One colour all round the field, or another colour on every side, so that the four quarters differ |
| S8 | Frame | Off / On | A wide border of squares between two stripes round the field |
| S9 | Silk | Off / On | Every knot raised, with a shine that wanders over the whole carpet, or flat knots |
| S10 | Colour Flow | Slow / Run | How fast the colours move round the ring |
| S11 | Source | Video / Osc | The camera, or built-in: a dark room with one or two soft lights that wander over the carpet |
| P12 | Depth | 0-100% | How many times the rule calls itself |

## Presets

Init, Indigo, Garden, Neon, Night, Peacock, Kilim (flat knots, four borders, few colours), Big Knots. The last four use the camera.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 76 clocks (`processing_delay_clks`).
- The same carpet at 1080p, 1080i and 720p. SD shows its 4:3 middle, with square knots.
- The camera is used as light only; its colours are not.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
